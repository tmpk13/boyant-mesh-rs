//! The downlink task: AltOS telemetry on the CC1200, the command window
//! after it, and the RDF tone (driver: `boyant_cc1200`; packets:
//! `boyant_proto::altos`).
//!
//! The CC1200 is on SPI1 at 6 MHz (AltOS caps extended-register reads at
//! 7.7 MHz, `ao_cc1200.c:56`), chip select on PB14, RADIO_RST on PB15, GPIO2
//! on PB10 through EXTI10. Each wake sends the plan's packets as one TeleGPS
//! would - location, satellites, configuration, companion - holding the
//! radio token, then listens for a signed command. The driver bounds every
//! wait and leaves the chip asleep; an error is a counted fault, and the
//! chip is re-initialized before the next job.

use boyant_cc1200::{Cc1200, Error as RadioError, Gpio2, Power, RadioConfig, Rate};
use boyant_proto::altos::packets::{COMPANION_MAX_CHANNELS, SATELLITE_MAX};
use boyant_proto::altos::{self, Companion, Configuration, Header, Location, Satellite, Satellites};
use boyant_proto::health::{self, Fault, COMPANION_BOARD_ID};
use boyant_proto::schedule::Downlink;
use boyant_proto::supervise::{Phase, Task};
use boyant_proto::token::Radio;
use embassy_stm32::exti::ExtiInput;
use embassy_stm32::gpio::Output;
use embassy_stm32::mode::Async;
use embassy_stm32::spi::Spi;
use embassy_stm32::spi::mode::Master;
use embassy_time::{Delay, Duration, with_timeout};
use embedded_hal_bus::spi::ExclusiveDevice;

use crate::monitor::{beat, beat_wait, now_ms};
use crate::shared::{self, DOWNLINK_DONE, DOWNLINK_JOB};

/// GPIO2 through EXTI10.
pub struct Irq(pub ExtiInput<'static, Async>);

impl Gpio2 for Irq {
    async fn wait_falling(&mut self, timeout_ms: u32) -> bool {
        with_timeout(Duration::from_millis(u64::from(timeout_ms)), self.0.wait_for_falling_edge())
            .await
            .is_ok()
    }

    fn is_high(&mut self) -> bool {
        self.0.is_high()
    }
}

type Bus = ExclusiveDevice<Spi<'static, Async, Master>, Output<'static>, Delay>;
type Radio1 = Cc1200<Bus, Output<'static>, Irq, Delay>;

/// The firmware version AltosUI shows: 8 bytes.
const VERSION: [u8; 8] = altos::text_field::<8>(b"boyant01");

/// The bench carrier of the `cw-2m` build: the US 2 m APRS frequency.
#[cfg(feature = "cw-2m")]
const CW_2M_KHZ: u32 = 144_390;

fn radio_config(cfg: &boyant_proto::config::Config) -> RadioConfig {
    #[cfg(feature = "cw-2m")]
    let freq_khz = CW_2M_KHZ;
    #[cfg(not(feature = "cw-2m"))]
    let freq_khz = cfg.cc1200_freq_khz;
    RadioConfig {
        freq_khz,
        cal: cfg.cc1200_cal,
        power: Power::from_pa_cfg1(cfg.cc1200_power).unwrap_or(Power::FULL),
        rate: Rate::from_altos(cfg.cc1200_rate).unwrap_or(Rate::Baud38400),
    }
}

/// The packets a full downlink sends, built from the shared state.
fn packets(which: Downlink) -> heapless::Vec<altos::Packet, 4> {
    let mut out = heapless::Vec::new();
    let (cfg, fix, sats, readings, mode, shed, health_counts, wake_s, last_counter) = shared::with(|s| {
        (s.cfg, s.fix, s.sats, s.readings, s.mode, s.shed, s.health, u32::from(s.cfg.wake_flight_s), s.last_counter)
    });
    let header = Header {
        serial: cfg.serial,
        tick: altos::tick_from_ms(now_ms()),
    };
    // A fix older than two flight wakes (or a minute, whichever is longer)
    // goes down as no fix: a silent receiver must not repeat the last
    // position as current. The coordinates stay, for whoever is looking.
    let max_age_s = (wake_s * 2).max(60);
    let mut f = fix.unwrap_or_default();
    if crate::monitor::uptime_s().saturating_sub(f.at_s) > max_age_s {
        f.valid = false;
        f.sats_used = 0;
    }
    let (year, month, day, hour, minute, second) = f.utc.unwrap_or((2000, 0, 0, 0, 0, 0));
    let loc = Location {
        header,
        nsat: f.sats_used.min(15),
        valid: f.valid,
        running: true,
        date_valid: f.utc.is_some(),
        course_valid: f.valid,
        altitude_m: f.alt_cm / 100,
        latitude: f.lat_e7,
        longitude: f.lon_e7,
        year: year.saturating_sub(2000).min(255) as u8,
        month,
        day,
        hour,
        minute,
        second,
        pdop_x10: (f.pdop_c / 10).min(255) as u8,
        hdop_x10: (f.hdop_c / 10).min(255) as u8,
        vdop_x10: (f.vdop_c / 10).min(255) as u8,
        ground_speed_cm_s: f.ground_speed_cms.min(u32::from(u16::MAX)) as u16,
        climb_rate_cm_s: f.climb_cms,
        course_2deg: (f.course_cdeg / 200).min(179) as u8,
    };
    let _ = out.push(loc.encode());
    if which == Downlink::Full {
        let mut s = [Satellite { svid: 0, c_n_1: 0 }; SATELLITE_MAX];
        for (dst, &(svid, cn0)) in s.iter_mut().zip(sats.sats.iter().take(usize::from(sats.count))) {
            *dst = Satellite { svid, c_n_1: cn0 };
        }
        let _ = out.push(
            Satellites {
                header,
                channels: sats.count.min(SATELLITE_MAX as u8),
                sats: s,
            }
            .encode(),
        );
    }
    let mut conf = Configuration::telegps(
        header,
        cfg.flight,
        u32::from(readings.battery_mv.unwrap_or(0)),
        cfg.callsign.bytes(),
        VERSION,
    );
    // A TeleGPS has no flight log size to report; the field carries the
    // last accepted command counter instead, which AltosUI shows, so the
    // ground knows a command arrived and which counter comes next.
    conf.flight_log_max = (last_counter & 0xFFFF) as u16;
    let _ = out.push(conf.encode());
    if which == Downlink::Full {
        let data = health::companion_channels(&readings, mode.as_wire(), shed as u8, &health_counts);
        let _ = out.push(
            Companion {
                header,
                board_id: COMPANION_BOARD_ID,
                update_period: wake_s.min(255) as u8,
                channels: COMPANION_MAX_CHANNELS as u8,
                data,
            }
            .encode(),
        );
    }
    out
}

fn count(e: &RadioError) {
    let f = match e {
        RadioError::PartNumber(_) => Fault::Cc1200Absent,
        RadioError::Readback(_) => Fault::Cc1200Readback,
        _ => Fault::Cc1200Timeout,
    };
    shared::fault(f);
}

async fn bring_up(radio: &mut Radio1) -> bool {
    beat(Task::Downlink, Phase::RadioInit);
    let cfg = shared::with(|s| radio_config(&s.cfg));
    if radio.set_config(cfg).is_err() {
        shared::fault(Fault::Cc1200Readback);
        return false;
    }
    match radio.init().await {
        Ok(part) => {
            defmt::info!("cc1200: {}", part);
            true
        }
        Err(e) => {
            count(&e);
            false
        }
    }
}

/// A CW carrier for the frequency calibration (`mise run cw`): measure it
/// on a spectrum analyzer, then set `cc1200_cal` (AltOS's method,
/// `ao_cc1200.c:541-558`). A bare carrier carries no callsign, so it stops
/// after nine minutes, inside the ten minutes between identifications the
/// amateur rules allow (47 CFR 97.119); reset the board to run it again.
#[cfg(feature = "cw-test")]
async fn cw_then_idle(radio: &mut Radio1) -> ! {
    let callsign = shared::with(|s| s.cfg.callsign);
    if callsign.is_empty() {
        defmt::warn!("cw test: no callsign, not transmitting");
    } else {
        for _ in 0..9 {
            beat_wait(Task::Downlink, Phase::Transmit, 65_000);
            // The carrier holds the radio token like any transmission.
            if !shared::take_token(Radio::Cc1200, 5_000).await {
                continue;
            }
            if let Err(e) = radio.cw_test(55_000).await {
                count(&e);
            }
            shared::release_token(Radio::Cc1200);
        }
        defmt::info!("cw test: done");
    }
    loop {
        let (id, _) = shared::next_job(Task::Downlink, &DOWNLINK_JOB).await;
        DOWNLINK_DONE.signal((id, ()));
    }
}

#[embassy_executor::task]
#[cfg_attr(feature = "cw-test", allow(unreachable_code))]
pub async fn downlink_task(spi: Bus, rst: Output<'static>, irq: Irq) {
    let mut cfg = shared::with(|s| radio_config(&s.cfg));
    if cfg.freq_word().is_none() {
        // The config's range check keeps this from happening; if it does,
        // AltOS's defaults are a known-good setting.
        shared::fault(Fault::Cc1200Readback);
        cfg = RadioConfig::DEFAULT;
    }
    let Ok(mut radio) = Cc1200::new(spi, rst, irq, Delay, cfg) else {
        // Unreachable with a valid config: answer every job so the
        // scheduler moves on.
        loop {
            let (id, _) = shared::next_job(Task::Downlink, &DOWNLINK_JOB).await;
            DOWNLINK_DONE.signal((id, ()));
        }
    };
    let mut up = bring_up(&mut radio).await;
    #[cfg(feature = "cw-test")]
    cw_then_idle(&mut radio).await;

    loop {
        let (id, job) = shared::next_job(Task::Downlink, &DOWNLINK_JOB).await;
        if !up || shared::with(|s| radio_config(&s.cfg)) != radio.config() {
            up = bring_up(&mut radio).await;
        }
        if up && job.downlink != Downlink::None {
            let pkts = packets(job.downlink);
            beat_wait(Task::Downlink, Phase::Wait, 5_000);
            if shared::take_token(Radio::Cc1200, 5_000).await {
                for p in &pkts {
                    beat(Task::Downlink, Phase::Transmit);
                    if let Err(e) = radio.transmit(p).await {
                        count(&e);
                        up = false;
                        break;
                    }
                }
                if job.rdf && up {
                    beat(Task::Downlink, Phase::Rdf);
                    if let Err(e) = radio.rdf(boyant_cc1200::RDF_MAX_MS).await {
                        count(&e);
                        up = false;
                    }
                }
                shared::release_token(Radio::Cc1200);
            }
        }
        if up && job.listen_ms != 0 {
            // The whole window: another station's packet on the channel
            // must not take the wake's only chance at a command.
            let end = embassy_time::Instant::now() + Duration::from_millis(u64::from(job.listen_ms));
            loop {
                let left = end.saturating_duration_since(embassy_time::Instant::now()).as_millis() as u32;
                if left < 20 {
                    break;
                }
                beat_wait(Task::Downlink, Phase::Receive, left);
                match radio.receive(left).await {
                    Ok(Some(pkt)) if pkt.crc_ok => crate::cutdown::check_frame(&pkt.data),
                    Ok(Some(_)) => {}
                    Ok(None) => break,
                    Err(e) => {
                        count(&e);
                        up = false;
                        break;
                    }
                }
            }
        }
        DOWNLINK_DONE.signal((id, ()));
    }
}
