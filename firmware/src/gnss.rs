//! The GNSS task: the AT6558R on USART2 (formats and configuration policy:
//! `boyant_proto::gnss`).
//!
//! USART2 runs at 9600 baud, the rate AT6558R modules ship at (its data
//! sheet gives none; notes/sensors.md, GNSS). Reception goes through a DMA ring
//! buffer created for each session and dropped after it: while it exists
//! the UART holds the chip out of Stop2. `GNSS_ONOFF` (PC0) high runs the
//! receiver; low puts it in its backup state, which keeps the ephemeris
//! for a hot start. Every session also runs the configuration plan when
//! the receiver has (re)started - the output set, the 1 s rate and the
//! airborne dynamic model, each resent until acknowledged, then the model
//! read back.
//!
//! PPS reaches PA10, TIM1_CH3 (AF1, DS13105 table 20); EXTI10 belongs to
//! the CC1200 (notes/radio.md, EXTI line 10). The input capture flag says
//! whether a pulse arrived during the session.

use boyant_proto::evlog::{Event, Kind as LogKind};
use boyant_proto::gnss::config::{Action, Configurator, ModelCheck, Plan};
use boyant_proto::gnss::epoch::FixAccumulator;
use boyant_proto::gnss::nmea::{self, Sentence};
use boyant_proto::gnss::stream::{Item, Splitter};
use boyant_proto::gnss::{Fix, Satellites};
use boyant_proto::health::Fault;
use boyant_proto::schedule::Gnss;
use boyant_proto::supervise::{Phase, Task};
use embassy_stm32::gpio::{Output, Pull};
use embassy_stm32::pac;
use embassy_stm32::peripherals::{DMA1_CH7, DMA2_CH1, PA2, PA3, USART2};
use embassy_stm32::usart::{self, Uart};
use embassy_stm32::Peri;
use embassy_time::{Duration, Instant, Timer, with_timeout};

use crate::monitor::{beat, beat_wait, now_ms, uptime_s};
use crate::shared::{self, FixInfo, SatList, GNSS_DONE, GNSS_JOB};

pub struct Pins {
    pub usart: Peri<'static, USART2>,
    pub rx: Peri<'static, PA3>,
    pub tx: Peri<'static, PA2>,
    pub tx_dma: Peri<'static, DMA1_CH7>,
    pub rx_dma: Peri<'static, DMA2_CH1>,
    pub on_off: Output<'static>,
}

/// Baud rates tried until the receiver's NMEA reads: AT6558R modules ship
/// at 9600, the chip itself documents none (DS-AT6558-R section 5.3 gives
/// only the 256000 maximum and auto-baud).
const RATES: [u32; 7] = [9_600, 115_200, 38_400, 57_600, 19_200, 4_800, 230_400];

/// The receive line idles high; pulled up, a receiver that is asleep, off
/// or absent leaves it idle instead of floating into framing errors and
/// stray bytes. The pull (about 40k, DS13105) does not load a driven line.
const RX_PULL: Pull = Pull::Up;

/// What survives between sessions.
struct State {
    baud: u32,
    /// Sessions in a row that heard bytes but no NMEA line: a wrong rate.
    garbled_sessions: u8,
    splitter: Splitter,
    epochs: FixAccumulator,
    conf: Configurator,
    reported: bool,
    last: Option<(u32, i32)>,
    silent_sessions: u8,
}

/// TIM1 channel 3 as an input capture on PA10's rising edge: the flag is
/// the PPS.
fn pps_setup() {
    use pac::gpio::vals::Moder;
    pac::RCC.apb2enr().modify(|w| w.set_tim1en(true));
    pac::GPIOA.afr(1).modify(|w| w.set_afr(10 - 8, 1));
    pac::GPIOA.moder().modify(|w| w.set_moder(10, Moder::ALTERNATE));
    // PPS idles low: pulled down, an absent receiver captures no edges.
    pac::GPIOA.pupdr().modify(|w| w.set_pupdr(10, pac::gpio::vals::Pupdr::PULL_DOWN));
    let t = pac::TIM1;
    // CC3S = 01: IC3 on TI3 (RM0461, TIM1_CCMR2 bits 1:0).
    t.ccmr_input(1).modify(|w| w.0 = (w.0 & !0b11) | 0b01);
    t.ccer().modify(|w| w.set_cce(2, true));
    t.cr1().modify(|w| w.set_cen(true));
}

/// Whether a PPS edge was captured since the last call.
fn pps_seen() -> bool {
    let t = pac::TIM1;
    let seen = t.sr().read().ccif(2);
    if seen {
        t.sr().modify(|w| w.set_ccif(2, false));
    }
    seen
}

fn to_info(f: &Fix, climb_cms: i16, at_s: u32) -> FixInfo {
    let utc = f.time.map(|t| (t.year, t.month, t.day, t.hour, t.minute, t.second));
    FixInfo {
        valid: f.valid,
        three_d: f.three_d,
        sats_used: f.sats_used,
        lat_e7: f.lat_e7,
        lon_e7: f.lon_e7,
        alt_cm: f.alt_cm,
        ground_speed_cms: f.ground_speed_cms,
        course_cdeg: f.course_cdeg,
        climb_cms,
        pdop_c: f.pdop_c,
        hdop_c: f.hdop_c,
        vdop_c: f.vdop_c,
        utc: if f.date_valid { utc } else { None },
        unix_s: f.time.filter(|_| f.date_valid).and_then(|t| t.unix_seconds()),
        at_s,
    }
}

fn to_sats(s: &Satellites) -> SatList {
    let mut out = SatList::default();
    for (dst, src) in out.sats.iter_mut().zip(s.as_slice()) {
        *dst = (src.svid, src.cn0);
    }
    out.count = s.as_slice().len().min(12) as u8;
    out
}

/// Read the receiver until `until`, or until a valid fix when `want_fix`.
/// Returns whether a valid fix arrived.
async fn session(pins: &mut Pins, st: &mut State, until: Instant, want_fix: bool) -> bool {
    let mut cfg = usart::Config::default();
    cfg.baudrate = st.baud;
    cfg.rx_pull = RX_PULL;
    let lines_before = st.splitter.stats().lines;
    let Ok(uart) = Uart::new(
        pins.usart.reborrow(),
        pins.rx.reborrow(),
        pins.tx.reborrow(),
        pins.tx_dma.reborrow(),
        pins.rx_dma.reborrow(),
        crate::Irqs,
        cfg,
    ) else {
        shared::fault(Fault::GnssSilent);
        return false;
    };
    let (mut tx, rx) = uart.split();
    let mut dma_buf = [0u8; 512];
    let mut rx = rx.into_ring_buffered(&mut dma_buf);
    let mut chunk = [0u8; 64];
    let mut got_fix = false;
    let mut heard = false;
    loop {
        // The configuration plan, when one is running.
        if let Action::Send(cmd) = st.conf.poll(now_ms()) {
            beat(Task::Gnss, Phase::GnssConfig);
            let _ = with_timeout(Duration::from_millis(500), tx.write(cmd.as_bytes())).await;
        }
        let now = Instant::now();
        if now >= until || (got_fix && st.conf.is_done()) {
            break;
        }
        let left = until - now;
        let wait = left.min(Duration::from_millis(1_500));
        beat_wait(Task::Gnss, Phase::GnssFix, wait.as_millis() as u32);
        let n = match with_timeout(wait, rx.read(&mut chunk)).await {
            Ok(Ok(n)) => n,
            // An overrun or a framing error: the ring restarts itself on
            // the next read; the splitter resyncs on the next '$'.
            Ok(Err(_)) => {
                st.splitter.reset();
                continue;
            }
            Err(_) => continue,
        };
        heard |= n > 0;
        let at_s = uptime_s();
        let mut epochs: heapless::Vec<boyant_proto::gnss::epoch::Epoch, 2> = heapless::Vec::new();
        let mut restarted = false;
        let (splitter, acc, conf) = (&mut st.splitter, &mut st.epochs, &mut st.conf);
        splitter.feed(&chunk[..n], |item| match item {
            Item::Nmea(line) => {
                if let Ok(sentence) = nmea::parse(line) {
                    if let Sentence::Txt(t) = &sentence {
                        restarted |= t.is_boot_banner();
                    }
                    if let Some(e) = acc.push(&sentence) {
                        let _ = epochs.push(e);
                    }
                }
            }
            Item::Casic(frame) => conf.on_frame(&frame),
        });
        if restarted {
            st.conf.restart(now_ms());
            st.reported = false;
        }
        for e in epochs {
            let climb = match (st.last, e.fix.three_d) {
                (Some((t, alt)), true) if at_s > t => {
                    ((i64::from(e.fix.alt_cm) - i64::from(alt)) / i64::from(at_s - t)).clamp(-32_000, 32_000) as i16
                }
                _ => 0,
            };
            if e.fix.valid && e.fix.three_d {
                st.last = Some((at_s, e.fix.alt_cm));
            }
            let info = to_info(&e.fix, climb, at_s);
            shared::with(|s| {
                s.fix = Some(info);
                if let Some(sats) = &e.satellites {
                    s.sats = to_sats(sats);
                }
            });
            if e.fix.valid {
                got_fix = true;
                if let Some(u) = info.unix_s {
                    crate::crumb::update(|c| {
                        c.utc_s = u;
                        c.flags |= boyant_proto::crumb::FLAG_UTC;
                    });
                }
            }
            if !want_fix && got_fix {
                // Continuous: one fix a wake is all the scheduler asks.
                break;
            }
        }
    }
    let stats = st.splitter.stats();
    defmt::info!(
        "gnss: heard {}, fix {}, splitter {}, conf done {}",
        heard,
        got_fix,
        stats,
        st.conf.is_done()
    );
    if !st.reported && st.conf.is_done() {
        st.reported = true;
        let r = st.conf.report();
        let model = match st.conf.model_check() {
            ModelCheck::Matches => 1,
            ModelCheck::Differs { .. } => 2,
            _ => 0,
        };
        crate::log::post(
            Event::new(LogKind::Note, 5, [r.failures() as u32, model, u32::from(pps_seen()), 0]).with_text("gnss configured"),
        );
        if r.failures() > 0 {
            shared::fault_detail(Fault::GnssConfig, r.failures() as u32);
        }
    }
    if heard && st.splitter.stats().lines == lines_before {
        st.garbled_sessions = st.garbled_sessions.saturating_add(1);
    } else if heard {
        st.garbled_sessions = 0;
    }
    if heard {
        st.silent_sessions = 0;
    } else {
        st.silent_sessions = st.silent_sessions.saturating_add(1);
        shared::fault(Fault::GnssSilent);
    }
    got_fix
}

/// Listen at each rate in turn until NMEA lines come through; the rate that
/// gives at least two wins. `None` when none does (the receiver silent, or
/// at a rate not in the list).
async fn scan(pins: &mut Pins) -> Option<u32> {
    for &rate in &RATES {
        beat(Task::Gnss, Phase::GnssConfig);
        let mut cfg = usart::Config::default();
        cfg.baudrate = rate;
        cfg.rx_pull = RX_PULL;
        let Ok(uart) = Uart::new(
            pins.usart.reborrow(),
            pins.rx.reborrow(),
            pins.tx.reborrow(),
            pins.tx_dma.reborrow(),
            pins.rx_dma.reborrow(),
            crate::Irqs,
            cfg,
        ) else {
            continue;
        };
        let (_tx, rx) = uart.split();
        let mut dma_buf = [0u8; 512];
        let mut rx = rx.into_ring_buffered(&mut dma_buf);
        let mut splitter = Splitter::new();
        let mut chunk = [0u8; 64];
        let until = Instant::now() + Duration::from_millis(2_200);
        let mut lines = 0u32;
        while Instant::now() < until && lines < 2 {
            let left = until - Instant::now();
            if let Ok(Ok(n)) = with_timeout(left, rx.read(&mut chunk)).await {
                splitter.feed(&chunk[..n], |item| {
                    if matches!(item, Item::Nmea(_)) {
                        lines += 1;
                    }
                });
            }
        }
        defmt::info!("gnss: {} baud gives {} lines", rate, lines);
        if lines >= 2 {
            return Some(rate);
        }
    }
    None
}

#[embassy_executor::task]
pub async fn gnss_task(mut pins: Pins) {
    pps_setup();
    // The receiver starts with the board; half a second lets it boot
    // before listening for its rate.
    Timer::after_millis(500).await;
    let baud = scan(&mut pins).await;
    if baud.is_none() {
        shared::fault(Fault::GnssSilent);
    }
    let mut st = State {
        baud: baud.unwrap_or(RATES[0]),
        garbled_sessions: 0,
        splitter: Splitter::new(),
        epochs: FixAccumulator::new(),
        conf: Configurator::new(Plan::BALLOON),
        reported: false,
        last: None,
        silent_sessions: 0,
    };
    // The receiver starts with the board: run the plan once it speaks.
    st.conf.restart(now_ms());
    loop {
        let (id, job) = shared::next_job(Task::Gnss, &GNSS_JOB).await;
        match job {
            Gnss::Off => {
                beat(Task::Gnss, Phase::GnssSleep);
                pins.on_off.set_low();
            }
            Gnss::Fix { timeout_s } => {
                beat(Task::Gnss, Phase::GnssWake);
                pins.on_off.set_high();
                let until = Instant::now() + Duration::from_secs(u64::from(timeout_s));
                let got = session(&mut pins, &mut st, until, true).await;
                if !got {
                    shared::fault(Fault::GnssNoFix);
                }
                beat(Task::Gnss, Phase::GnssSleep);
                pins.on_off.set_low();
                GNSS_DONE.signal((id, got));
            }
            Gnss::Continuous => {
                beat(Task::Gnss, Phase::GnssWake);
                pins.on_off.set_high();
                // A running receiver prints an epoch a second.
                let until = Instant::now() + Duration::from_secs(3);
                let got = session(&mut pins, &mut st, until, false).await;
                GNSS_DONE.signal((id, got));
            }
        }
        // Bytes but no lines for three sessions: the rate changed (a
        // receiver reset to its default); look for it again.
        if st.garbled_sessions >= 3 {
            let on = pins.on_off.is_set_high();
            pins.on_off.set_high();
            if let Some(b) = scan(&mut pins).await {
                st.baud = b;
            }
            if !on {
                pins.on_off.set_low();
            }
            st.garbled_sessions = 0;
        }
        // A receiver that said nothing for three sessions gets a power
        // cycle through its ON_OFF line.
        if st.silent_sessions >= 3 {
            let was_on = matches!(job, Gnss::Continuous);
            pins.on_off.set_low();
            Timer::after_millis(1_000).await;
            pins.on_off.set_high();
            st.conf.restart(now_ms());
            st.silent_sessions = 0;
            // Back to the state the job left it in: a receiver that runs
            // but is not heard must not run for a whole flight wake.
            if !was_on {
                Timer::after_millis(100).await;
                pins.on_off.set_low();
            }
        }
    }
}
