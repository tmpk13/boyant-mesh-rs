//! Host tools for the cc1200-balloon firmware: read what the board wrote
//! about itself, write it a config or a key, decode its telemetry, and
//! measure its CW carrier and its packets from RTL-SDR captures.
//! The mise tasks wrap these; `boyant help` lists them.

use std::fmt::Write as _;
use std::fs;
use std::process::ExitCode;

use boyant_proto::cfgstore::{self, Store, CONFIG_MAGIC, KEY_MAGIC};
use boyant_proto::config::{self, Config, KeyRecord, ProblemKind, BINARY_MAX};
use boyant_proto::crumb::{Crumb, FLAG_BURNING, FLAG_UTC, WORDS};
use boyant_proto::evlog::{Kind, Record, Ring, RECORD_LEN};
use boyant_proto::flashmap::{page_addr, CONFIG_PAGES, KEY_PAGES, PAGE_LEN};
use boyant_proto::health::Fault;
use boyant_proto::mode::Mode;
use boyant_proto::optbytes;
use boyant_proto::reset::Cause;
use boyant_proto::supervise::{Phase, Task};

mod bursts;
mod carrier;
mod sign;
mod telem;

const USAGE: &str = "\
usage: boyant <command> [args]

  log <dump>                          print the event log from an SWD dump of its pages
  crumb <dump>                        print the crumb from an SWD dump of the backup registers
  config-example                      print CONFIG.example.toml
  config-image <toml> <dump> <bin> <addr>
                                      build the next config page from <toml> and the two
                                      current pages in <dump>; write it and its address
  key-image <keyfile> <dump> <bin> <addr>
                                      the same for the cutdown key, keeping the counter
  optbytes                            print the command that sets the option bytes
  budget [<toml>]                     the energy model's mAh per day for each mode
  size <elf>                          flash and RAM use of a firmware image
  telem <capture>                     decode the TELEM lines a TeleDongle or TeleBT printed
  sign <keyfile> <serial> <counter> <command> [arg] [value]
                                      a signed command frame, in hex, for a mesh node or a
                                      CC1200 transmitter to send; commands: ping, arm, fire,
                                      disarm, reset, mode <wire>, set <key> <value>
  carrier-tune [<toml>]               the RTL-SDR tuning, Hz, for measuring the CW carrier
  carrier <capture> <rate_hz> [<toml>]
                                      measure the CW carrier in an rtl_sdr capture tuned there
                                      and print the cc1200_cal that corrects it; both take
                                      --freq-khz <khz> in place of the config's frequency
  bursts <capture> <rate_hz> [<toml>]
                                      find the telemetry packets in an rtl_sdr capture tuned
                                      like carrier-tune and measure each one

A dump is either probe-rs read's text output (hex words) or raw bytes.";

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let arg = |i: usize| args.get(i).map(String::as_str);
    let r = match arg(0) {
        Some("log") => arg(1).ok_or("log needs a dump file".into()).and_then(cmd_log),
        Some("crumb") => arg(1).ok_or("crumb needs a dump file".into()).and_then(cmd_crumb),
        Some("config-example") => cmd_config_example(),
        Some("config-image") => match (arg(1), arg(2), arg(3), arg(4)) {
            (Some(t), Some(d), Some(b), Some(a)) => cmd_config_image(t, d, b, a),
            _ => Err("config-image needs <toml> <dump> <bin> <addr>".into()),
        },
        Some("key-image") => match (arg(1), arg(2), arg(3), arg(4)) {
            (Some(k), Some(d), Some(b), Some(a)) => cmd_key_image(k, d, b, a),
            _ => Err("key-image needs <keyfile> <dump> <bin> <addr>".into()),
        },
        Some("optbytes") => {
            println!("expected FLASH_OPTR: {:#010x}", optbytes::EXPECTED);
            println!("ST-LINK:   STM32_Programmer_CLI -c port=SWD mode=UR {}", optbytes::PROGRAMMER_ARGS);
            println!(
                "CMSIS-DAP: openocd -f interface/cmsis-dap.cfg -f target/stm32wlx.cfg -c \"init; reset halt; stm32l4x option_write 0 0x20 {:#010x} {:#010x}; stm32l4x option_load 0; shutdown\"",
                optbytes::OPENOCD_VALUE,
                optbytes::OPENOCD_MASK
            );
            Ok(())
        }
        Some("budget") => cmd_budget(arg(1)),
        Some("size") => arg(1).ok_or("size needs an ELF file".into()).and_then(cmd_size),
        Some("telem") => arg(1).ok_or("telem needs a capture file".into()).and_then(telem::run),
        Some("sign") => sign::run(&args[1..]),
        Some("carrier-tune") => carrier::run_tune(&args[1..]),
        Some("carrier") => carrier::run(&args[1..]),
        Some("bursts") => bursts::run(&args[1..]),
        _ => {
            eprintln!("{USAGE}");
            return ExitCode::from(2);
        }
    };
    match r {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("boyant: {e}");
            ExitCode::FAILURE
        }
    }
}

type R = Result<(), String>;

/// Bytes from a dump: probe-rs's text output of 32-bit hex words (each
/// little-endian in memory), or the raw bytes if the file is not that.
pub fn read_dump(path: &str) -> Result<Vec<u8>, String> {
    let raw = fs::read(path).map_err(|e| format!("{path}: {e}"))?;
    if let Ok(text) = std::str::from_utf8(&raw) {
        let words: Option<Vec<u32>> = text
            .split_whitespace()
            .map(|t| u32::from_str_radix(t.trim_start_matches("0x"), 16).ok())
            .collect();
        if let Some(words) = words.filter(|w| !w.is_empty()) {
            return Ok(words.iter().flat_map(|w| w.to_le_bytes()).collect());
        }
    }
    Ok(raw)
}

fn cmd_log(path: &str) -> R {
    let bytes = read_dump(path)?;
    let ring = Ring::LOG;
    let mut records: Vec<Record> = Vec::new();
    let mut junk = 0;
    for slot in 0..ring.slots {
        let off = ring.offset(slot) as usize;
        let Some(b) = bytes.get(off..off + RECORD_LEN) else { break };
        if b.iter().all(|&x| x == 0xFF) {
            continue;
        }
        match Record::decode(b) {
            Some(r) => records.push(r),
            None => junk += 1,
        }
    }
    records.sort_by_key(|r| r.seq);
    for r in &records {
        println!("{}", describe(r));
    }
    println!("-- {} records, {} torn or foreign slots", records.len(), junk);
    Ok(())
}

fn task_name(v: u32) -> &'static str {
    Task::from_wire(v as u8).map_or("?", |t| t.as_str())
}

fn phase_name(v: u32) -> &'static str {
    Phase::from_wire(v as u8).map_or("?", |p| p.as_str())
}

fn mode_name(v: u32) -> &'static str {
    Mode::from_wire(v as u8).map_or("?", |m| m.as_str())
}

/// One record as a line.
fn describe(r: &Record) -> String {
    let e = &r.event;
    let a = e.args;
    let mut s = format!("#{:<6} boot {:<4} {:>8}s  {:<12} ", r.seq, r.boot, r.uptime_s, e.kind.as_str());
    let _ = match e.kind {
        Kind::Boot => write!(
            s,
            "cause {} | crumb {} | boots {} | mode {} | csr {:#010x}",
            Cause::from_wire(e.code as u8).map_or("?", |c| c.as_str()),
            boyant_proto::crumb::Reason::from_wire(a[0] as u8).map_or("none", |c| c.as_str()),
            a[1],
            mode_name(a[2]),
            a[3]
        ),
        Kind::Panic => write!(s, "{}:{}", e.text(), a[0]),
        Kind::Stall => write!(s, "{} stopped in {}, {} s past its bound", task_name(u32::from(e.code)), phase_name(a[0]), a[1]),
        Kind::Warning => write!(s, "monitor stopped; oldest {} in {}, {} s late", task_name(u32::from(e.code)), phase_name(a[0]), a[1]),
        Kind::Fault => write!(
            s,
            "{} (count {}, detail {:#x})",
            Fault::from_wire(e.code).map_or("?", |f| f.as_str()),
            a[0],
            a[1]
        ),
        Kind::Mode => write!(s, "{} -> {} at {} m", mode_name(a[0]), mode_name(u32::from(e.code)), a[2] as i32),
        Kind::Cutdown => write!(s, "event {} args {:?} {}", e.code, a, e.text()),
        Kind::Config => write!(s, "config {} seq {} ({} problems / key {})", if e.code == 0 { "adopted" } else { "written" }, a[0], a[1], e.text()),
        Kind::OptionBytes => write!(s, "FLASH_OPTR {:#010x}, expected {:#010x}, differing {:#010x}", a[0], a[1], a[2]),
        Kind::Power => write!(s, "shedding level {} at {} mV", e.code, a[0]),
        Kind::Note => write!(s, "{} {:?}", e.text(), a),
    };
    s
}

fn cmd_crumb(path: &str) -> R {
    let bytes = read_dump(path)?;
    if bytes.len() < WORDS * 4 {
        return Err(format!("{path}: {} bytes, a crumb is {}", bytes.len(), WORDS * 4));
    }
    let mut w = [0u32; WORDS];
    for (i, word) in w.iter_mut().enumerate() {
        *word = u32::from_le_bytes([bytes[i * 4], bytes[i * 4 + 1], bytes[i * 4 + 2], bytes[i * 4 + 3]]);
    }
    let Some(c) = Crumb::decode(&w) else {
        println!("no valid crumb (magic {:#010x})", w[0]);
        return Ok(());
    };
    println!("boots since power-up: {}", c.boots);
    println!("mode: {}", mode_name(u32::from(c.mode)));
    println!("reason: {}", c.reason.as_str());
    println!("  task {} phase {} detail {}", task_name(u32::from(c.task)), phase_name(u32::from(c.phase)), c.detail);
    println!("uptime: {} s", c.uptime_s);
    for (i, t) in c.tasks.iter().enumerate() {
        println!(
            "  {:<10} {:<12} {:>+8.1} s against its deadline",
            Task::ALL[i].as_str(),
            t.phase.as_str(),
            f64::from(t.late_ds) / 10.0
        );
    }
    if c.panic_line != 0 {
        println!("panic: {}:{}", c.panic_file(), c.panic_line);
    }
    println!("burn attempts: {}{}", c.burn_attempts, if c.flags & FLAG_BURNING != 0 { " (a burn was on)" } else { "" });
    if c.flags & FLAG_UTC != 0 {
        println!("utc: {} (unix s)", c.utc_s);
    }
    Ok(())
}

fn cmd_config_example() -> R {
    let mut out = String::new();
    config::write_example(&mut out).map_err(|e| e.to_string())?;
    print!("{out}");
    Ok(())
}

/// Two pages of a two-copy store from a dump of both.
fn pages(path: &str) -> Result<[Vec<u8>; 2], String> {
    let b = read_dump(path)?;
    let n = PAGE_LEN as usize;
    if b.len() < 2 * n {
        return Err(format!("{path}: {} bytes, two pages are {}", b.len(), 2 * n));
    }
    Ok([b[..n].to_vec(), b[n..2 * n].to_vec()])
}

fn write_page(store: &Store, pages_dump: &[Vec<u8>; 2], page_numbers: [u32; 2], payload: &[u8], bin: &str, addr: &str) -> R {
    let copies = [store.decode(&pages_dump[0]), store.decode(&pages_dump[1])];
    let t = cfgstore::target(copies);
    let mut image = vec![0xFFu8; PAGE_LEN as usize];
    store.encode(t.seq, payload, &mut image).ok_or("payload too long for a page")?;
    fs::write(bin, &image).map_err(|e| format!("{bin}: {e}"))?;
    let address = page_addr(page_numbers[t.page]);
    fs::write(addr, format!("{address:#010x}\n")).map_err(|e| format!("{addr}: {e}"))?;
    eprintln!("copy {} goes to page {} at {address:#010x}", t.seq, page_numbers[t.page]);
    Ok(())
}

fn cmd_config_image(toml: &str, dump: &str, bin: &str, addr: &str) -> R {
    let text = fs::read_to_string(toml).map_err(|e| format!("{toml}: {e}"))?;
    let (cfg, problems) = Config::parse(&text);
    if !problems.is_empty() {
        for p in problems.first.iter().flatten() {
            let what = match p.what {
                ProblemKind::Refused(r) => format!("{r:?}"),
                other => format!("{other:?}"),
            };
            eprintln!("{toml}:{}: {what}", p.line);
        }
        return Err(format!("{} problems; nothing written", problems.count));
    }
    if cfg.callsign.is_empty() {
        eprintln!("warning: no callsign: the CC1200 stays silent");
    }
    let mut buf = [0u8; BINARY_MAX];
    let n = cfg.encode(&mut buf);
    let store = Store::new(CONFIG_MAGIC, config::VERSION);
    write_page(&store, &pages(dump)?, CONFIG_PAGES, &buf[..n], bin, addr)
}

fn cmd_key_image(keyfile: &str, dump: &str, bin: &str, addr: &str) -> R {
    let text = fs::read_to_string(keyfile).map_err(|e| format!("{keyfile}: {e}"))?;
    let hex: String = text.chars().filter(|c| c.is_ascii_hexdigit()).collect();
    if hex.len() != 32 {
        return Err(format!("{keyfile}: want 32 hex digits, found {}", hex.len()));
    }
    let mut key = [0u8; 16];
    for (i, k) in key.iter_mut().enumerate() {
        *k = u8::from_str_radix(&hex[i * 2..i * 2 + 2], 16).map_err(|e| e.to_string())?;
    }
    let store = Store::new(KEY_MAGIC, config::KEY_VERSION);
    let p = pages(dump)?;
    // Keep the counter: a new key must not reopen old counters for replay
    // under the old key, and under a new key the ground starts above it.
    let counter = [store.decode(&p[0]), store.decode(&p[1])]
        .iter()
        .enumerate()
        .filter_map(|(i, c)| c.map(|c| (c, i)))
        .max_by_key(|(c, _)| c.seq)
        .and_then(|(c, i)| KeyRecord::decode(store.payload(&p[i], &c)))
        .map_or(0, |k| k.counter);
    eprintln!("keeping command counter {counter}");
    let rec = KeyRecord { key, counter };
    write_page(&store, &p, KEY_PAGES, &rec.encode(), bin, addr)
}

fn cmd_budget(toml: Option<&str>) -> R {
    use boyant_proto::energy::{day_uc, mah_x10, mesh_phy, CELL_USABLE_MAH};
    let cfg = match toml.and_then(|t| fs::read_to_string(t).ok()) {
        Some(text) => Config::parse(&text).0,
        None => Config::default(),
    };
    println!("{:<8} {:>10} {:>12}", "mode", "mAh/day", "days on cell");
    for m in Mode::ALL {
        let x10 = mah_x10(day_uc(&cfg, m, &mesh_phy(&cfg)));
        let days = (CELL_USABLE_MAH * 10).checked_div(x10).unwrap_or(0);
        println!("{:<8} {:>10.1} {:>12}", m.as_str(), x10 as f64 / 10.0, days);
    }
    println!("(cell: {CELL_USABLE_MAH} mAh usable, assumed; boyant_proto::energy)");
    Ok(())
}

/// Flash and RAM use from an ELF32 image's section headers: flash is
/// everything allocated and loaded from flash (.vector_table, .text,
/// .rodata, .data's load image), RAM .data, .bss and .uninit.
fn cmd_size(path: &str) -> R {
    let b = fs::read(path).map_err(|e| format!("{path}: {e}"))?;
    if b.len() < 52 || &b[..4] != b"\x7fELF" || b[4] != 1 {
        return Err(format!("{path}: not a 32-bit ELF"));
    }
    let u16_at = |o: usize| u16::from_le_bytes([b[o], b[o + 1]]) as usize;
    let u32_at = |o: usize| u32::from_le_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]]) as usize;
    let shoff = u32_at(32);
    let shentsize = u16_at(46);
    let shnum = u16_at(48);
    let shstrndx = u16_at(50);
    let name_base = u32_at(shoff + shstrndx * shentsize + 16);
    let mut flash = 0usize;
    let mut ram = 0usize;
    for i in 0..shnum {
        let h = shoff + i * shentsize;
        let name_off = u32_at(h);
        let flags = u32_at(h + 8);
        let addr = u32_at(h + 12);
        let size = u32_at(h + 20);
        let name: String = b[name_base + name_off..].iter().take_while(|&&c| c != 0).map(|&c| c as char).collect();
        const ALLOC: usize = 2;
        if flags & ALLOC == 0 || size == 0 {
            continue;
        }
        if (0x0800_0000..0x0804_0000).contains(&addr) {
            flash += size;
        } else if (0x2000_0000..0x2001_0000).contains(&addr) {
            ram += size;
            if name == ".data" {
                flash += size;
            }
        }
    }
    let flash_max = (boyant_proto::flashmap::APP_PAGES * PAGE_LEN) as usize;
    println!("flash {flash} of {flash_max} bytes ({}%)", flash * 100 / flash_max);
    // 64 KB less the ground role's 256-byte mailbox at the top (memory.x).
    println!("ram   {ram} of 65280 bytes ({}%), the rest is stack", ram * 100 / 65280);
    if flash > flash_max {
        return Err("the image does not fit the application pages".into());
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use boyant_proto::evlog::Event;

    #[test]
    fn a_probe_rs_dump_reads_as_little_endian_words() {
        let dir = std::env::temp_dir().join(format!("boyant-tools-{}", std::process::id()));
        fs::create_dir_all(&dir).expect("temp dir");
        let p = dir.join("dump.txt");
        fs::write(&p, "04030201 08070605\n0c0b0a09\n").expect("write");
        let b = read_dump(p.to_str().expect("utf-8")).expect("reads");
        assert_eq!(b, (1..=12).collect::<Vec<u8>>());
        let raw = dir.join("dump.bin");
        fs::write(&raw, [0xFFu8, 0x00, 0x7F]).expect("write");
        assert_eq!(read_dump(raw.to_str().expect("utf-8")).expect("reads"), [0xFF, 0x00, 0x7F]);
        let _ = fs::remove_dir_all(dir);
    }

    #[test]
    fn records_describe_themselves() {
        let r = Record {
            event: Event::new(Kind::Stall, Task::Sensors.as_wire().into(), [u32::from(Phase::Scd40.as_wire()), 12, 0, 0]),
            seq: 7,
            uptime_s: 3_600,
            boot: 2,
        };
        let line = describe(&r);
        assert!(line.contains("sensors stopped in scd40, 12 s"), "{line}");
    }
}
