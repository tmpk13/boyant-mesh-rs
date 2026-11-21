//! Decode a capture of AltOS telemetry: the `TELEM` lines a TeleDongle or
//! TeleBT prints in monitor mode (format: `boyant_proto::altos::line`),
//! one packet per line, with the companion channels named as the balloon
//! fills them (`boyant_proto::health::companion_channels`).

use std::fs;

use boyant_proto::altos::{parse_monitor_line, MonitorLine, Telemetry};
use boyant_proto::health::{Fault, COMPANION_BOARD_ID};
use boyant_proto::mode::Mode;

pub fn run(path: &str) -> Result<(), String> {
    let text = fs::read_to_string(path).map_err(|e| format!("{path}: {e}"))?;
    let mut good = 0;
    let mut bad = 0;
    for line in text.lines() {
        match parse_monitor_line(line) {
            Ok(MonitorLine::Telem(t)) if t.crc_ok => {
                good += 1;
                println!("{:>4} dBm  {}", t.rssi_dbm, describe(&Telemetry::decode(&t.packet)));
            }
            Ok(_) => bad += 1,
            Err(_) => {}
        }
    }
    println!("-- {good} packets, {bad} with a bad CRC");
    Ok(())
}

fn none_or<T: std::fmt::Display>(raw: u16, f: impl Fn(u16) -> T) -> String {
    if raw == 0xFFFF { "-".into() } else { f(raw).to_string() }
}

pub fn describe(t: &Telemetry) -> String {
    match t {
        Telemetry::Location(l) => format!(
            "serial {} location {}{:.7} {:.7} {} m, {} sats, {:02}:{:02}:{:02}, {} cm/s up",
            l.header.serial,
            if l.valid { "" } else { "(no fix) " },
            f64::from(l.latitude) / 1e7,
            f64::from(l.longitude) / 1e7,
            l.altitude_m,
            l.nsat,
            l.hour,
            l.minute,
            l.second,
            l.climb_rate_cm_s
        ),
        Telemetry::Satellites(s) => {
            let sats: Vec<String> = s.reported().iter().map(|x| format!("{}:{}", x.svid, x.c_n_1)).collect();
            format!("serial {} satellites {}", s.header.serial, sats.join(" "))
        }
        Telemetry::Configuration(c) => format!(
            "serial {} config: device {:#04x} flight {} callsign {} version {} battery {} mV",
            c.header.serial,
            c.device,
            c.flight,
            String::from_utf8_lossy(&c.callsign).trim_end_matches('\0'),
            String::from_utf8_lossy(&c.version).trim_end_matches('\0'),
            c.battery_mv().unwrap_or(0)
        ),
        Telemetry::Companion(c) if c.board_id == COMPANION_BOARD_ID => {
            let v = c.values();
            let at = |i: usize| v.get(i).copied().unwrap_or(0xFFFF);
            format!(
                "serial {} batt {} mV | {} C {} Pa {} %RH {} ohm | CO2 {} ppm {} C | strikes {} last {} km | PM2.5 {} | {} shed {} | worst fault {}",
                c.header.serial,
                none_or(at(0), |x| x),
                none_or(at(1), |x| f64::from(x as i16) / 100.0),
                none_or(at(2), |x| u32::from(x) * 10),
                none_or(at(3), |x| f64::from(x) / 100.0),
                none_or(at(4), |x| u32::from(x) * 100),
                none_or(at(5), |x| x),
                none_or(at(6), |x| f64::from(x as i16) / 100.0),
                at(7),
                none_or(at(8), |x| x),
                none_or(at(9), |x| f64::from(x) / 10.0),
                Mode::from_wire((at(10) & 0xFF) as u8).map_or("?", |m| m.as_str()),
                at(10) >> 8,
                if at(11) == 0 {
                    "none".to_string()
                } else {
                    format!(
                        "{} x{}",
                        Fault::from_wire(at(11) >> 8).map_or("?", |f| f.as_str()),
                        at(11) & 0xFF
                    )
                }
            )
        }
        Telemetry::Companion(c) => format!("serial {} companion board {:#04x}: {:?}", c.header.serial, c.board_id, c.values()),
        Telemetry::Other { header, kind } => format!("serial {} packet type {kind:#04x}", header.serial),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use boyant_proto::altos::{format_telem_line, Header, Location};

    #[test]
    fn a_formatted_line_decodes_back() {
        let loc = Location {
            header: Header { serial: 7, tick: 100 },
            nsat: 9,
            valid: true,
            running: true,
            date_valid: true,
            course_valid: true,
            altitude_m: 31_234,
            latitude: 455_000_000,
            longitude: -1_225_000_000,
            year: 26,
            month: 11,
            day: 20,
            hour: 18,
            minute: 30,
            second: 5,
            pdop_x10: 12,
            hdop_x10: 9,
            vdop_x10: 15,
            ground_speed_cm_s: 1_200,
            climb_rate_cm_s: 500,
            course_2deg: 45,
        };
        let line = format_telem_line(&loc.encode(), -80, 50, true);
        let text = std::str::from_utf8(&line).expect("ascii");
        match parse_monitor_line(text).expect("parses") {
            MonitorLine::Telem(t) => {
                let s = describe(&Telemetry::decode(&t.packet));
                assert!(s.contains("31234 m"), "{s}");
                assert!(s.contains("45.5000000"), "{s}");
            }
            other => panic!("{other:?}"),
        }
    }
}
