//! The supply: the battery voltage from VREFINT, and what to stop doing as
//! the cell runs down.
//!
//! There is no regulator: the MCU, both radios and the sensors run straight
//! off the cell, so the ADC's reference is the cell too and a reading of
//! the battery divider is a ratio, not a voltage. The voltage comes from
//! VREFINT instead (notes/sensors.md, Battery voltage): ST measures each part's
//! VREFINT at VDDA = 3.0 V and stores the 12-bit code at 0x1FFF_75AA
//! (DS13105 section 3.16.2), so VDDA = 3.0 V * VREFINT_CAL / VREFINT_DATA.
//!
//! Shedding goes in a fixed order as the voltage falls - the BMV080 (68 mA
//! for 11 s), then the SCD40 (peaks of 205 mA), then a slower schedule - and
//! comes back with 100 mV of hysteresis, so a cell sagging under a transmit
//! does not flap between levels.

/// Where ST keeps the VREFINT calibration code (DS13105 table 13).
pub const VREFINT_CAL_ADDR: u32 = 0x1FFF_75AA;

/// VDDA when VREFINT_CAL was measured, mV.
pub const VREFINT_CAL_MV: u32 = 3_000;

/// Hysteresis on the way back up, mV.
pub const HYSTERESIS_MV: u16 = 100;

/// VDDA in mV from the calibration code and a 12-bit VREFINT reading.
/// `None` for a reading of zero or a result outside 1.0 to 5.0 V, which is
/// a broken conversion rather than a cell.
pub fn vdda_mv(vrefint_cal: u16, vrefint_data: u16) -> Option<u16> {
    if vrefint_data == 0 {
        return None;
    }
    let mv = VREFINT_CAL_MV * u32::from(vrefint_cal) / u32::from(vrefint_data);
    (1_000..=5_000).contains(&mv).then_some(mv as u16)
}

/// The voltage at a pin read by the 12-bit ADC with VDDA as reference.
pub fn pin_mv(vdda_mv: u16, raw: u16) -> u16 {
    (u32::from(vdda_mv) * u32::from(raw.min(4095)) / 4095) as u16
}

/// What is being shed, in the order it goes.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum Shed {
    #[default]
    None = 0,
    /// No BMV080 readings.
    Bmv080 = 1,
    /// No SCD40 readings either.
    Scd40 = 2,
    /// And every wake period doubled.
    Slow = 3,
}

/// The shedding thresholds, from the config.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct Thresholds {
    pub bmv080_mv: u16,
    pub scd40_mv: u16,
    pub slow_mv: u16,
}

impl Shed {
    /// The level for `mv`, starting from `current`: down as soon as the
    /// voltage is under a threshold, up only once it is a hysteresis above.
    pub fn next(current: Shed, mv: u16, th: &Thresholds) -> Shed {
        let level_at = |v: u16| {
            if v < th.slow_mv {
                Shed::Slow
            } else if v < th.scd40_mv {
                Shed::Scd40
            } else if v < th.bmv080_mv {
                Shed::Bmv080
            } else {
                Shed::None
            }
        };
        let down = level_at(mv);
        if down >= current {
            return down;
        }
        // Coming back: the level the voltage would give if it were the
        // hysteresis lower.
        level_at(mv.saturating_sub(HYSTERESIS_MV)).max(down)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const TH: Thresholds = Thresholds {
        bmv080_mv: 3_300,
        scd40_mv: 3_100,
        slow_mv: 2_900,
    };

    #[test]
    fn vdda_from_vrefint() {
        // A typical part: VREFINT_CAL near 1655 at 3.0 V.
        assert_eq!(vdda_mv(1655, 1655), Some(3_000));
        assert_eq!(vdda_mv(1655, 1379), Some(3_600));
        assert_eq!(vdda_mv(1655, 1839), Some(2_699));
        assert_eq!(vdda_mv(1655, 0), None);
        assert_eq!(vdda_mv(1655, 4095), Some(1_212));
        assert_eq!(vdda_mv(1655, 900), None, "5.5 V is a broken conversion");
    }

    #[test]
    fn pin_voltage_scales_with_vdda() {
        assert_eq!(pin_mv(3_600, 2048), 1_800);
        assert_eq!(pin_mv(3_000, 4095), 3_000);
        assert_eq!(pin_mv(3_000, 9_999), 3_000);
    }

    #[test]
    fn shedding_goes_down_at_once_and_up_with_hysteresis() {
        let mut s = Shed::None;
        s = Shed::next(s, 3_250, &TH);
        assert_eq!(s, Shed::Bmv080);
        s = Shed::next(s, 3_350, &TH);
        assert_eq!(s, Shed::Bmv080, "50 mV above is inside the hysteresis");
        s = Shed::next(s, 3_400, &TH);
        assert_eq!(s, Shed::None);
        s = Shed::next(s, 2_800, &TH);
        assert_eq!(s, Shed::Slow);
        s = Shed::next(s, 2_950, &TH);
        assert_eq!(s, Shed::Slow);
        s = Shed::next(s, 3_050, &TH);
        assert_eq!(s, Shed::Scd40);
    }
}
