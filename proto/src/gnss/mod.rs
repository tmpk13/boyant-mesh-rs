//! The GNSS receiver: its output read into fixes, and its configuration.
//!
//! The receiver is an AT6558R (Hangzhou Zhongke Microelectronics, a CASIC
//! chipset) on USART2. It speaks two protocols on the same line at once:
//! NMEA 0183 text, which carries the fixes, and CASIC binary frames, which
//! carry configuration commands and their acknowledgments. The pieces, in
//! the order the bytes flow through them:
//!
//! - [`stream::Splitter`] takes the UART bytes as they come out of the DMA
//!   ring and hands out whole NMEA lines and whole CASIC frames, each with
//!   a good checksum, counting everything it throws away.
//! - [`nmea::parse`] reads a line into a [`nmea::Sentence`].
//! - [`epoch::FixAccumulator`] collects the sentences of one navigation
//!   epoch and returns an [`epoch::Epoch`] when the epoch is complete: the
//!   [`Fix`], and the strongest [`Satellites`] when the epoch carried them.
//! - [`casic`] builds the configuration commands and reads the replies.
//!   [`config::Configurator`] decides what to send at power-up, sends each
//!   command again while its acknowledgment is missing, and reads the
//!   dynamic model back to compare it with the one it set.
//!
//! In the firmware that is one loop over the receive ring:
//!
//! ```ignore
//! splitter.feed(bytes, |item| match item {
//!     Item::Nmea(line) => {
//!         if let Ok(sentence) = nmea::parse(line) {
//!             if let Sentence::Txt(txt) = &sentence {
//!                 if txt.is_boot_banner() {
//!                     configurator.restart(now_ms); // the receiver rebooted
//!                 }
//!             }
//!             if let Some(epoch) = fixes.push(&sentence) {
//!                 publish(epoch);
//!             }
//!         }
//!     }
//!     Item::Casic(frame) => configurator.on_frame(&frame),
//! });
//! match configurator.poll(now_ms) {
//!     Action::Send(command) => uart.write(command.as_bytes()),
//!     Action::Wait { until_ms } => { /* read the ring until then */ }
//!     Action::Done => { /* configurator.report() */ }
//! }
//! ```
//!
//! Everything here is integer arithmetic: the STM32WLE5 has no FPU, so
//! positions are in 1e-7 degree, altitudes in centimeters, speeds in cm/s
//! and angles in centidegrees, each unit in the field's name. Altitude is
//! an `i32` of centimeters because the balloon flies to 35 km; the parser
//! this replaces kept decimeters in an `i16` and wrapped above 3.2 km.
//!
//! The documents behind it: the CASIC Multimode Satellite Navigation
//! Receiver Protocol Specification V4.2.0.3 (Hangzhou Zhongke, 2020-01-06,
//! the protocol of the URANUS5 firmware the AT6558R runs; "CASIC V4.2.0.3"
//! below) and its earlier V3.6, the later BDS/GNSS receiver interface
//! protocol specification V6.3.2 (2025-06-24, for newer firmware), the
//! Quectel L76K GNSS Protocol Specification V1.1 (an AT6558R module, with
//! worked binary frames), and NMEA 0183 V4.10.

pub mod casic;
pub mod config;
pub mod epoch;
pub mod nmea;
pub mod stream;
pub mod svid;

/// A DOP the receiver did not report. The largest value, so that a check
/// like `hdop_c <= limit` treats a missing DOP as a bad one.
pub const DOP_UNKNOWN: u16 = u16::MAX;

/// A UTC date and time of day.
///
/// The date fields are 0 when the receiver has not sent a date yet; [`Fix`]
/// says so in `date_valid`, and [`UtcTime::unix_seconds`] returns `None`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct UtcTime {
    pub year: u16,
    /// 1 to 12.
    pub month: u8,
    /// 1 to 31.
    pub day: u8,
    pub hour: u8,
    pub minute: u8,
    /// 0 to 60: a leap second is the 60th.
    pub second: u8,
    pub millis: u16,
}

impl UtcTime {
    /// Seconds since 1970-01-01 00:00:00 UTC, as the mesh packets' `epoch`
    /// field carries them. `None` for a date that is missing or impossible,
    /// before 1970, or past the `u32` range (2106-02-07 06:28:15). A leap
    /// second reads as the first second of the next minute, as POSIX time
    /// has no 60th second. The milliseconds are dropped.
    pub const fn unix_seconds(&self) -> Option<u32> {
        if self.month < 1 || self.month > 12 {
            return None;
        }
        if self.day < 1 || self.day > days_in_month(self.year, self.month) {
            return None;
        }
        if self.hour > 23 || self.minute > 59 || self.second > 60 || self.year < 1970 {
            return None;
        }
        let days = days_from_civil(self.year as i64, self.month as i64, self.day as i64);
        let seconds =
            days * 86_400 + self.hour as i64 * 3600 + self.minute as i64 * 60 + self.second as i64;
        if seconds < 0 || seconds > u32::MAX as i64 {
            return None;
        }
        Some(seconds as u32)
    }
}

/// Days from 1970-01-01 to the given proleptic Gregorian date: Howard
/// Hinnant's `days_from_civil`, all integer. The year is shifted to start
/// in March so the leap day is the last day of its year; then a 400-year
/// era holds exactly 146097 days.
const fn days_from_civil(year: i64, month: i64, day: i64) -> i64 {
    let y = if month <= 2 { year - 1 } else { year };
    let era = if y >= 0 { y } else { y - 399 } / 400;
    let year_of_era = y - era * 400;
    let month_from_march = (month + 9) % 12;
    let day_of_year = (153 * month_from_march + 2) / 5 + day - 1;
    let day_of_era = year_of_era * 365 + year_of_era / 4 - year_of_era / 100 + day_of_year;
    era * 146_097 + day_of_era - 719_468
}

const fn is_leap_year(year: u16) -> bool {
    (year.is_multiple_of(4) && !year.is_multiple_of(100)) || year.is_multiple_of(400)
}

const fn days_in_month(year: u16, month: u8) -> u8 {
    match month {
        2 if is_leap_year(year) => 29,
        2 => 28,
        4 | 6 | 9 | 11 => 30,
        _ => 31,
    }
}

/// One epoch's navigation solution, as the rest of the firmware sees it.
///
/// Position, altitude, speed and course are what the receiver printed even
/// when `valid` is false (a dead-reckoned guess, or 0 when the field was
/// empty), so every consumer checks `valid` first, and `three_d` before it
/// trusts the altitude.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Fix {
    /// A 2D or 3D fix: GGA's quality is 1 to 5 (not 0, no fix; 6, dead
    /// reckoning; 7, manual; 8, simulated), RMC's status is A and its mode,
    /// when printed, is not N, E, M or S (the same four), GSA, when the
    /// epoch has one, says 2D or 3D, and there is a position.
    pub valid: bool,
    /// A 3D fix: `valid`, the epoch's GSA says 3D, and GGA has an altitude.
    pub three_d: bool,
    /// Satellites used in the solution (GGA), or counted from GSA when GGA
    /// left the field empty.
    pub sats_used: u8,
    /// Latitude in 1e-7 degree, north positive.
    pub lat_e7: i32,
    /// Longitude in 1e-7 degree, east positive.
    pub lon_e7: i32,
    /// Altitude above mean sea level (the geoid), in cm.
    pub alt_cm: i32,
    /// Speed over ground, in cm/s.
    pub ground_speed_cms: u32,
    /// Course over ground from true north, in centidegrees, 0 to 35999.
    pub course_cdeg: u16,
    /// Position, horizontal and vertical dilution of precision, times 100;
    /// [`DOP_UNKNOWN`] when not reported.
    pub pdop_c: u16,
    pub hdop_c: u16,
    pub vdop_c: u16,
    /// UTC of the epoch, `None` until the receiver knows the time of day.
    pub time: Option<UtcTime>,
    /// Whether `time` carries a date (RMC's date field was filled).
    pub date_valid: bool,
}

/// One satellite for AltOS's satellite telemetry packet (type 0x06): its
/// number in the numbering [`svid::altos_svid`] describes, and its carrier
/// to noise density.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct SatInfo {
    pub svid: u8,
    /// C/N0 in dB-Hz.
    pub cn0: u8,
}

/// The strongest satellites of an epoch, strongest first, as AltOS's
/// satellite packet carries them: at most 12, the packet's
/// `AO_TELEMETRY_SATELLITE_MAX_SAT` (AltOS `src/kernel/ao_telemetry.h`).
/// Only satellites with a C/N0 (being tracked) are listed.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Satellites {
    /// How many entries of `sats` are filled.
    pub count: u8,
    pub sats: [SatInfo; 12],
}

impl Satellites {
    /// The filled entries.
    pub fn as_slice(&self) -> &[SatInfo] {
        let n = (self.count as usize).min(self.sats.len());
        &self.sats[..n]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn at(year: u16, month: u8, day: u8, hour: u8, minute: u8, second: u8) -> UtcTime {
        UtcTime {
            year,
            month,
            day,
            hour,
            minute,
            second,
            millis: 0,
        }
    }

    #[test]
    fn unix_seconds_matches_known_instants() {
        assert_eq!(at(1970, 1, 1, 0, 0, 0).unix_seconds(), Some(0));
        assert_eq!(at(2000, 3, 1, 0, 0, 0).unix_seconds(), Some(951_868_800));
        assert_eq!(
            at(2024, 2, 29, 12, 0, 0).unix_seconds(),
            Some(1_709_208_000)
        );
        assert_eq!(at(2025, 1, 1, 0, 0, 1).unix_seconds(), Some(1_735_689_601));
        assert_eq!(at(2106, 2, 7, 6, 28, 15).unix_seconds(), Some(u32::MAX));
    }

    #[test]
    fn unix_seconds_refuses_what_it_cannot_say() {
        assert_eq!(at(2106, 2, 7, 6, 28, 16).unix_seconds(), None);
        assert_eq!(at(1969, 12, 31, 23, 59, 59).unix_seconds(), None);
        assert_eq!(at(0, 0, 0, 12, 0, 0).unix_seconds(), None);
        assert_eq!(at(2025, 2, 29, 0, 0, 0).unix_seconds(), None);
        assert_eq!(at(2025, 4, 31, 0, 0, 0).unix_seconds(), None);
        assert_eq!(at(2025, 13, 1, 0, 0, 0).unix_seconds(), None);
        assert_eq!(at(2025, 1, 1, 24, 0, 0).unix_seconds(), None);
    }

    #[test]
    fn a_leap_second_reads_as_the_next_minute() {
        let leap = at(2016, 12, 31, 23, 59, 60).unix_seconds();
        assert_eq!(leap, at(2017, 1, 1, 0, 0, 0).unix_seconds());
    }

    #[test]
    fn century_leap_years_follow_the_gregorian_rule() {
        assert!(is_leap_year(2000));
        assert!(!is_leap_year(2100));
        assert!(is_leap_year(2024));
        assert_eq!(
            at(2100, 3, 1, 0, 0, 0).unix_seconds().unwrap()
                - at(2100, 2, 28, 0, 0, 0).unix_seconds().unwrap(),
            86_400
        );
    }
}
