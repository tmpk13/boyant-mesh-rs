//! The board's own health: a counter per fault, and the twelve channels of
//! the AltOS companion packet that carry the sensors and the health down.
//!
//! Every peripheral is optional at run time: a sensor that stops
//! answering, a GNSS without a fix, a CC1200 that fails its checks are each
//! counted here and logged, and the rest keeps running. The counters go
//! down in the companion packet, so the ground sees a failing part before
//! the flight depends on it.

/// A fault that can happen in flight.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum Fault {
    /// A CC1200 operation ran past its bound and the chip was reset.
    Cc1200Timeout = 1,
    /// The CC1200's registers read back different from what was written.
    Cc1200Readback = 2,
    /// The CC1200 answered with another part number, or none.
    Cc1200Absent = 3,
    /// The GNSS sent nothing for a whole wake.
    GnssSilent = 4,
    /// A GNSS configuration command was never acknowledged.
    GnssConfig = 5,
    /// No fix within the timeout.
    GnssNoFix = 6,
    /// An I2C transaction timed out or the bus was stuck; recovered.
    I2cBus = 7,
    Scd40 = 8,
    Bme688 = 9,
    As3935 = 10,
    Bmv080 = 11,
    /// The LoRa radio did not finish a transmit or answer a command.
    Lora = 12,
    /// A flash double word failed its ECC on read.
    FlashEcc = 13,
    /// A flash erase or program reported an error.
    FlashWrite = 14,
    /// The RTC did not take the warning stage's countdown.
    Rtc = 15,
    /// The option bytes differ from the expected set.
    OptionBytes = 16,
    /// The AES peripheral did not finish.
    Aes = 17,
    /// A received command was refused (bad tag, replay, another board).
    CommandRefused = 18,
}

impl Fault {
    pub const ALL: [Fault; 18] = [
        Fault::Cc1200Timeout,
        Fault::Cc1200Readback,
        Fault::Cc1200Absent,
        Fault::GnssSilent,
        Fault::GnssConfig,
        Fault::GnssNoFix,
        Fault::I2cBus,
        Fault::Scd40,
        Fault::Bme688,
        Fault::As3935,
        Fault::Bmv080,
        Fault::Lora,
        Fault::FlashEcc,
        Fault::FlashWrite,
        Fault::Rtc,
        Fault::OptionBytes,
        Fault::Aes,
        Fault::CommandRefused,
    ];

    pub const COUNT: usize = Self::ALL.len();

    pub const fn index(self) -> usize {
        self as usize - 1
    }

    pub const fn as_str(self) -> &'static str {
        match self {
            Fault::Cc1200Timeout => "cc1200 timeout",
            Fault::Cc1200Readback => "cc1200 readback",
            Fault::Cc1200Absent => "cc1200 absent",
            Fault::GnssSilent => "gnss silent",
            Fault::GnssConfig => "gnss config",
            Fault::GnssNoFix => "gnss no fix",
            Fault::I2cBus => "i2c bus",
            Fault::Scd40 => "scd40",
            Fault::Bme688 => "bme688",
            Fault::As3935 => "as3935",
            Fault::Bmv080 => "bmv080",
            Fault::Lora => "lora",
            Fault::FlashEcc => "flash ecc",
            Fault::FlashWrite => "flash write",
            Fault::Rtc => "rtc",
            Fault::OptionBytes => "option bytes",
            Fault::Aes => "aes",
            Fault::CommandRefused => "command refused",
        }
    }

    pub const fn from_wire(v: u16) -> Option<Self> {
        if v == 0 || v as usize > Self::COUNT {
            return None;
        }
        Some(Self::ALL[v as usize - 1])
    }
}

/// The fault counters since boot.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub struct Health {
    counts: [u16; Fault::COUNT],
}

impl Health {
    /// Count one; returns the new count.
    pub fn count(&mut self, f: Fault) -> u16 {
        let c = &mut self.counts[f.index()];
        *c = c.saturating_add(1);
        *c
    }

    pub fn get(&self, f: Fault) -> u16 {
        self.counts[f.index()]
    }

    pub fn total(&self) -> u16 {
        self.counts.iter().fold(0u16, |a, &c| a.saturating_add(c))
    }

    /// The fault counted most, for the one channel the companion packet has
    /// room for: its id in the high byte and its count (capped) in the low.
    pub fn worst(&self) -> u16 {
        let mut best = (0usize, 0u16);
        for (i, &c) in self.counts.iter().enumerate() {
            if c > best.1 {
                best = (i, c);
            }
        }
        if best.1 == 0 {
            0
        } else {
            ((best.0 as u16 + 1) << 8) | best.1.min(255)
        }
    }
}

/// The latest readings, as the companion packet carries them. `None` is a
/// sensor not read since boot (or absent); it goes down as 0xFFFF.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub struct Readings {
    pub battery_mv: Option<u16>,
    pub temp_cc: Option<i16>,
    pub pressure_pa: Option<u32>,
    pub rh_cpct: Option<u16>,
    pub gas_ohm: Option<u32>,
    pub co2_ppm: Option<u16>,
    pub scd40_temp_cc: Option<i16>,
    pub strikes: u16,
    pub last_strike_km: Option<u8>,
    pub pm2_5_dug: Option<u16>,
}

/// The companion board id the balloon reports. AltosUI knows one id,
/// TeleScience's 0x0a (altoslib/AltosCompanion.java); any other is shown as
/// raw channels, which is what these are.
pub const COMPANION_BOARD_ID: u8 = 0x42;

/// Channel layout of the companion packet:
///
/// | ch | value |
/// |-|-|
/// | 0 | battery, mV |
/// | 1 | BME688 temperature, centi-degrees C, two's complement |
/// | 2 | BME688 pressure, decapascals |
/// | 3 | BME688 humidity, centi-percent |
/// | 4 | BME688 gas resistance, hundreds of ohms |
/// | 5 | SCD40 CO2, ppm |
/// | 6 | SCD40 temperature, centi-degrees C, two's complement |
/// | 7 | lightning strikes since boot |
/// | 8 | last strike distance, km (0x3F out of range) |
/// | 9 | BMV080 PM2.5, tenths of ug/m3 |
/// | 10 | mode (low byte), shedding level (high byte) |
/// | 11 | worst fault: id (high byte), count (low byte) |
pub fn companion_channels(r: &Readings, mode: u8, shed: u8, health: &Health) -> [u16; 12] {
    const NONE: u16 = 0xFFFF;
    let sat = |v: u32| v.min(0xFFFE) as u16;
    [
        r.battery_mv.unwrap_or(NONE),
        r.temp_cc.map_or(NONE, |t| t as u16),
        r.pressure_pa.map_or(NONE, |p| sat(p / 10)),
        r.rh_cpct.unwrap_or(NONE),
        r.gas_ohm.map_or(NONE, |g| sat(g / 100)),
        r.co2_ppm.unwrap_or(NONE),
        r.scd40_temp_cc.map_or(NONE, |t| t as u16),
        r.strikes,
        r.last_strike_km.map_or(NONE, u16::from),
        r.pm2_5_dug.unwrap_or(NONE),
        u16::from(mode) | u16::from(shed) << 8,
        health.worst(),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn counters_saturate_and_the_worst_is_reported() {
        let mut h = Health::default();
        assert_eq!(h.worst(), 0);
        for _ in 0..300 {
            h.count(Fault::I2cBus);
        }
        h.count(Fault::Lora);
        assert_eq!(h.get(Fault::I2cBus), 300);
        assert_eq!(h.worst(), (Fault::I2cBus as u16) << 8 | 255);
        assert_eq!(h.total(), 301);
        let mut h = Health::default();
        for _ in 0..70_000 {
            h.count(Fault::Aes);
        }
        assert_eq!(h.get(Fault::Aes), u16::MAX);
    }

    #[test]
    fn faults_round_trip_the_wire() {
        for f in Fault::ALL {
            assert_eq!(Fault::from_wire(f as u16), Some(f));
            assert_eq!(Fault::ALL[f.index()], f);
        }
        assert_eq!(Fault::from_wire(0), None);
        assert_eq!(Fault::from_wire(Fault::COUNT as u16 + 1), None);
    }

    #[test]
    fn channels_mark_missing_readings() {
        let r = Readings {
            battery_mv: Some(3_550),
            temp_cc: Some(-4_250),
            pressure_pa: Some(1_197),
            ..Default::default()
        };
        let ch = companion_channels(&r, 3, 1, &Health::default());
        assert_eq!(ch[0], 3_550);
        assert_eq!(ch[1] as i16, -4_250);
        assert_eq!(ch[2], 119);
        assert_eq!(ch[5], 0xFFFF);
        assert_eq!(ch[10], 0x0103);
        assert_eq!(ch[11], 0);
    }
}
