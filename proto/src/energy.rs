//! The energy model: what a schedule costs the cell per day.
//!
//! Charges and currents are the hardware repo's POWER_OPTIONS.md figures
//! for the board as built (data sheet typicals), in microcoulombs per event
//! (1 uC = 1 mA for 1 ms) and microamps for what runs continuously. A test
//! reproduces that document's per-day table from them, and another checks
//! the default flight schedule against the cell. Phase 5's soak measures
//! the real numbers; this model is what they are compared with.

use crate::config::Config;
use crate::lora::Phy;
use crate::mode::Mode;
use crate::schedule::{Context, Downlink, Gnss, Plan, plan};
use crate::power::Shed;
use crate::supervise::MONITOR_PERIOD_MS;

/// The sleep floor as built: Stop2, the CC1200 asleep, the GNSS in ON_OFF
/// sleep, the SCD40's 200 uA idle (it has no power-down), the BMV080, the
/// battery divider.
pub const SLEEP_UA: u64 = 271;
/// The monitor's wake every period: about 1 ms at 4 mA.
pub const MONITOR_WAKE_UC: u64 = 4;
/// A GNSS hot fix: 23 mA for 5 s.
pub const GNSS_FIX_UC: u64 = 115_000;
/// The GNSS running.
pub const GNSS_ON_UA: u64 = 23_000;
/// One SCD40 reading: start, the first result at 5 s, stop.
pub const SCD40_UC: u64 = 77_000;
/// One BME688 forced measurement with its gas heater.
pub const BME688_UC: u64 = 2_600;
/// One BMV080 duty cycle: up to 68 mA for 11.2 s.
pub const BMV080_UC: u64 = 760_000;
/// The CC1200 transmitting at +14 dBm: 46 mA, a quarter second for four
/// packets at 38400 baud with the wake and calibration around them.
pub const CC1200_TX_UC_PER_PACKET: u64 = 46 * 250 / 4;

/// The CC1200's charge per packet at a downlink rate (`cc1200_rate`: 0 is
/// 38400 baud, 1 is 9600, 2 is 2400): the packet's 624 symbols on air
/// (16.25, 65 or 260 ms; the cc1200 crate's `timing`) plus the 46 ms of wake
/// and calibration the 38400-baud figure above leaves around each.
pub const fn cc1200_tx_uc_per_packet(rate: u8) -> u64 {
    let airtime_us: u64 = match rate {
        0 => 16_250,
        1 => 65_000,
        _ => 260_000,
    };
    46 * (airtime_us + 46_250) / 1_000
}
/// The CC1200 receiving. Assumed: the data sheet's RX current near 23 mA
/// at this rate; not in POWER_OPTIONS.md.
pub const CC1200_RX_UA: u64 = 23_000;
/// AltOS's direction-finding tone: the transmitter for 500 ms.
pub const RDF_UC: u64 = 46 * 500;
/// The MCU awake.
pub const MCU_UA: u64 = 4_000;
/// How long a wake keeps the MCU up: 5 s for a fix or an SCD40 reading,
/// 11.4 s when the BMV080 runs, and otherwise its windows plus 300 ms.
pub const AWAKE_MS: u64 = 5_000;
pub const AWAKE_BMV080_MS: u64 = 11_400;
pub const AWAKE_BASE_MS: u64 = 300;
/// The STM32WL's radio transmitting at +22 dBm (assumed: the SX1262
/// figure, 118 mA) and receiving (about 5 mA with the SMPS).
pub const LORA_TX_UA: u64 = 118_000;
pub const LORA_RX_UA: u64 = 5_000;
/// An embedded-nano-mesh frame on air: 3 start bytes and a 40-byte packet.
pub const MESH_FRAME_LEN: usize = crate::mesh::FRAME_LEN;

/// The cell, assumed: no cell is named in the hardware repo; an AA bobbin
/// LiSOCl2 (ER14505 class) holds about 2400 mAh at low drain, and the
/// model counts half of it for the cold and the pulses.
pub const CELL_USABLE_MAH: u64 = 1_200;

/// Charge of one wake carried out to `p`, microcoulombs, with the mesh at
/// `phy` (one frame sent, and the listen).
pub fn wake_uc(cfg: &Config, p: &Plan, phy: &Phy) -> u64 {
    let mut uc = 0;
    let mut awake_ms = AWAKE_BASE_MS + u64::from(p.listen_ms);
    if p.mesh {
        awake_ms += u64::from(cfg.mesh_listen_ms);
    }
    if matches!(p.gnss, Gnss::Fix { .. }) || p.scd40 {
        awake_ms = awake_ms.max(AWAKE_MS);
    }
    if p.bmv080 {
        awake_ms = awake_ms.max(AWAKE_BMV080_MS);
    }
    match p.gnss {
        Gnss::Off => {}
        Gnss::Fix { .. } => uc += GNSS_FIX_UC,
        // Continuous: charged per second of the period below.
        Gnss::Continuous => uc += GNSS_ON_UA * u64::from(p.next_wake_s),
    }
    if p.bme688 {
        uc += BME688_UC;
    }
    if p.scd40 {
        uc += SCD40_UC;
    }
    if p.bmv080 {
        uc += BMV080_UC;
    }
    let packets = u64::from(p.downlink.packets());
    uc += packets * cc1200_tx_uc_per_packet(cfg.cc1200_rate);
    if p.downlink != Downlink::None || p.listen_ms != 0 {
        uc += CC1200_RX_UA * u64::from(p.listen_ms) / 1_000;
    }
    if p.rdf {
        uc += RDF_UC;
    }
    if p.mesh {
        uc += LORA_TX_UA * u64::from(phy.airtime_us(MESH_FRAME_LEN)) / 1_000_000;
        uc += LORA_RX_UA * u64::from(cfg.mesh_listen_ms) / 1_000;
    }
    // A short period cannot be awake longer than itself.
    let awake_ms = awake_ms.min(u64::from(p.next_wake_s) * 1_000);
    uc + MCU_UA * awake_ms / 1_000
}

/// Charge of a day spent in `mode`, microcoulombs: every wake the schedule
/// plans, the sleep floor and the monitor's wakes.
pub fn day_uc(cfg: &Config, mode: Mode, phy: &Phy) -> u64 {
    let mut now_s = 0u32;
    let mut uc = 0u64;
    let mut last_bmv080: Option<u32> = None;
    let mut wake = 1u32;
    while now_s < 86_400 {
        let cx = Context {
            mode,
            pending: false,
            armed: false,
            wake,
            now_s,
            last_bmv080_s: last_bmv080,
            shed: Shed::None,
            bmv080_present: true,
        };
        let p = plan(cfg, &cx);
        uc += wake_uc(cfg, &p, phy);
        if p.bmv080 {
            last_bmv080 = Some(now_s);
        }
        now_s = now_s.saturating_add(p.next_wake_s);
        wake += 1;
    }
    let monitor = 86_400_000 / u64::from(MONITOR_PERIOD_MS) * MONITOR_WAKE_UC;
    uc + SLEEP_UA * 86_400 + monitor
}

/// Microcoulombs to milliampere-hours, times ten for one decimal.
pub const fn mah_x10(uc: u64) -> u64 {
    (uc + 180_000) / 360_000
}

/// The mesh PHY from the config.
pub fn mesh_phy(cfg: &Config) -> Phy {
    Phy {
        sf: cfg.lora_sf,
        bw_khz: cfg.lora_bw_khz,
        cr: cfg.lora_cr,
        preamble: 8,
        crc: true,
        explicit_header: true,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::Callsign;

    /// One POWER_OPTIONS.md scenario: a wake every `period_s` with the GNSS
    /// fix, the SCD4x, the BME688 and the downlink, the BMV080 every
    /// `bmv080_every` wakes, and nothing else.
    fn scenario_mah_x10(period_s: u64, bmv080_every: Option<u64>) -> u64 {
        let wakes = 86_400 / period_s;
        let base = GNSS_FIX_UC + SCD40_UC + BME688_UC + 4 * CC1200_TX_UC_PER_PACKET + MCU_UA * AWAKE_MS / 1_000;
        let extra = BMV080_UC + MCU_UA * (AWAKE_BMV080_MS - AWAKE_MS) / 1_000;
        let bmv = bmv080_every.map_or(0, |n| wakes / n);
        mah_x10(wakes * base + bmv * extra + SLEEP_UA * 86_400)
    }

    #[test]
    fn the_model_reproduces_the_power_options_table() {
        // POWER_OPTIONS.md, "Per day", column A (as built), mAh/day.
        assert_eq!(scenario_mah_x10(600, Some(1)), 470);
        assert_eq!(scenario_mah_x10(600, Some(6)), 208);
        assert_eq!(scenario_mah_x10(3_600, Some(1)), 132, "the document rounds 13.25 up");
        assert_eq!(scenario_mah_x10(3_600, None), 80);
    }

    fn cfg() -> Config {
        Config {
            callsign: Callsign::new("N0CALL").expect("valid"),
            mesh_address: 3,
            ..Config::default()
        }
    }

    #[test]
    fn the_rate_aware_charge_matches_the_document_at_38400() {
        assert_eq!(cc1200_tx_uc_per_packet(0), CC1200_TX_UC_PER_PACKET);
        // 2400 baud: 306 ms a packet.
        assert_eq!(cc1200_tx_uc_per_packet(2), 46 * 306_250 / 1_000);
    }

    #[test]
    fn the_default_flight_lasts_a_month_on_the_cell() {
        let c = cfg();
        let per_day = mah_x10(day_uc(&c, Mode::Flight, &mesh_phy(&c)));
        // About 21 mAh/day: the 10-minute scenario plus the mesh slot.
        assert!((200..260).contains(&per_day), "{per_day}");
        let days = CELL_USABLE_MAH * 10 / per_day;
        assert!(days >= 30, "{days} days");
    }

    #[test]
    fn ground_mode_is_for_hours_not_weeks() {
        // The pre-launch check keeps the GNSS on and transmits every 5 s:
        // a day of it costs as much as a month of flight. Store the board
        // rather than leave it in ground mode.
        let c = cfg();
        let ground = mah_x10(day_uc(&c, Mode::Ground, &mesh_phy(&c)));
        let flight = mah_x10(day_uc(&c, Mode::Flight, &mesh_phy(&c)));
        assert!(ground > 20 * flight, "{ground} vs {flight}");
        assert!(CELL_USABLE_MAH * 10 / ground >= 1, "a day of ground mode must fit");
    }

    #[test]
    fn stored_costs_little_more_than_the_floor() {
        let c = cfg();
        let stored = mah_x10(day_uc(&c, Mode::Stored, &mesh_phy(&c)));
        let floor = mah_x10(SLEEP_UA * 86_400);
        // The listen every ten minutes adds under a fifth to the floor.
        assert!(stored * 5 <= floor * 6, "{stored} vs {floor}");
    }
}
