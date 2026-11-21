//! Sensirion SCD40: photoacoustic NDIR CO2 sensor with its own temperature
//! and humidity sensor.
//!
//! Commands, sequences, conversions and execution times follow the
//! Sensirion SCD4x datasheet, version 1.7 (April 2025); section and table
//! numbers below refer to it.
//!
//! Power: the SCD40 has no power-down command (`power_down` exists on the
//! SCD41 and SCD43 only, section 3.11.3), so between readings it idles,
//! drawing about 200 uA. A reading is one window of periodic measurement:
//! start, the first result after the 5 s signal update interval, read,
//! stop ([`Scd40::measure_once`]). Periodic measurement averages 15 mA at
//! 3.3 V (Table 4), which is why every path out of the window sends the
//! stop, and why the driver remembers when a stop may not have arrived.
//!
//! Every data word on the wire is big-endian and followed by a CRC-8
//! (section 3.3): checked on reads, sent on writes.

use embedded_hal_async::delay::DelayNs;
use embedded_hal_async::i2c::I2c;

use crate::bus::{Classify, I2cFault};

/// The SCD4x's only I2C address (Table 8).
pub const ADDRESS: u8 = 0x62;

/// Command codes (Table 9).
pub mod command {
    pub const START_PERIODIC_MEASUREMENT: u16 = 0x21B1;
    pub const READ_MEASUREMENT: u16 = 0xEC05;
    pub const STOP_PERIODIC_MEASUREMENT: u16 = 0x3F86;
    pub const SET_AMBIENT_PRESSURE: u16 = 0xE000;
    pub const GET_DATA_READY_STATUS: u16 = 0xE4B8;
    pub const GET_SERIAL_NUMBER: u16 = 0x3682;
    pub const REINIT: u16 = 0x3646;
    pub const GET_SENSOR_VARIANT: u16 = 0x202F;
}

/// Execution time of read_measurement, get_data_ready_status,
/// get_serial_number, get_sensor_variant and set_ambient_pressure (Table
/// 9), milliseconds. A read waits this long between its command and the
/// read header (section 3.4), and nothing else may be sent meanwhile.
pub const COMMAND_MS: u32 = 1;

/// The sensor answers nothing for this long after
/// stop_periodic_measurement (section 3.6.3), milliseconds.
pub const STOP_MS: u32 = 500;

/// Execution time of reinit (Table 9, section 3.10.5), milliseconds.
pub const REINIT_MS: u32 = 30;

/// Signal update interval of periodic measurement (section 3.6.1),
/// milliseconds: the first result is ready this long after the start.
pub const UPDATE_INTERVAL_MS: u32 = 5_000;

/// Lowest ambient pressure set_ambient_pressure accepts, hPa (section
/// 3.7.5: valid inputs are 70 000 to 120 000 Pa).
pub const AMBIENT_PRESSURE_MIN_HPA: u16 = 700;

/// Highest ambient pressure set_ambient_pressure accepts, hPa.
pub const AMBIENT_PRESSURE_MAX_HPA: u16 = 1_200;

/// Sensirion's CRC-8 over a data word (section 3.12, Table 40): polynomial
/// 0x31, initial value 0xFF, no reflection, no final XOR.
/// `crc8(&[0xBE, 0xEF])` is 0x92.
pub fn crc8(data: &[u8]) -> u8 {
    let mut crc: u8 = 0xFF;
    for &byte in data {
        crc ^= byte;
        for _ in 0..8 {
            crc = if crc & 0x80 != 0 {
                (crc << 1) ^ 0x31
            } else {
                crc << 1
            };
        }
    }
    crc
}

/// Check one received word and its CRC.
fn check_word(bytes: [u8; 3]) -> Option<u16> {
    let [hi, lo, crc] = bytes;
    (crc8(&[hi, lo]) == crc).then_some(u16::from_be_bytes([hi, lo]))
}

/// Temperature from read_measurement's word 1 (section 3.6.2):
/// T = -45 + 175 * raw / 65535 deg C, in hundredths of a degree, rounded
/// to nearest. The numerator 17500 * raw is never an odd multiple of
/// 65535 / 2 (65535 is odd and 35000 * raw is even), so no value sits on a
/// half and adding 32767 before the division rounds exactly.
pub fn temp_cc_from_raw(raw: u16) -> i16 {
    let hundredths_above = (17_500 * u32::from(raw) + 32_767) / 65_535;
    // 0..=17500, so the subtraction lands in -4500..=13000.
    hundredths_above as i16 - 4_500
}

/// Relative humidity from read_measurement's word 2 (section 3.6.2):
/// RH = 100 * raw / 65535 percent, in hundredths of a percent, rounded to
/// nearest as in [`temp_cc_from_raw`].
pub fn rh_cpct_from_raw(raw: u16) -> u16 {
    // At most 10000.
    ((10_000 * u32::from(raw) + 32_767) / 65_535) as u16
}

/// The word set_ambient_pressure sends: hPa, rounded to nearest, clamped
/// to the accepted 700..=1200 hPa (section 3.7.5). A balloon climbs far
/// below 700 hPa; there the sensor compensates as for 700 hPa, and its CO2
/// figure is outside what Sensirion specifies.
pub fn pressure_hpa_from_pa(pressure_pa: u32) -> u16 {
    let hpa = pressure_pa.saturating_add(50) / 100;
    hpa.clamp(
        u32::from(AMBIENT_PRESSURE_MIN_HPA),
        u32::from(AMBIENT_PRESSURE_MAX_HPA),
    ) as u16
}

/// One reading.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Measurement {
    /// CO2 concentration, ppm.
    pub co2_ppm: u16,
    /// Temperature, hundredths of a degree C.
    pub temp_cc: i16,
    /// Relative humidity, hundredths of a percent.
    pub rh_cpct: u16,
}

impl Measurement {
    /// Convert read_measurement's three words.
    pub fn from_words(words: [u16; 3]) -> Self {
        let [co2, t, rh] = words;
        Self {
            co2_ppm: co2,
            temp_cc: temp_cc_from_raw(t),
            rh_cpct: rh_cpct_from_raw(rh),
        }
    }
}

/// The chip in the SCD4x package, from get_sensor_variant (section 3.10.6,
/// Table 31): bits 15..12 of the word.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Variant {
    Scd40,
    /// Has power_down, wake_up and single-shot measurement.
    Scd41,
    Scd43,
    /// A code the datasheet does not list.
    Unknown(u8),
}

impl Variant {
    pub fn from_word(word: u16) -> Self {
        match word >> 12 {
            0b0000 => Variant::Scd40,
            0b0001 => Variant::Scd41,
            0b0101 => Variant::Scd43,
            other => Variant::Unknown(other as u8),
        }
    }
}

/// Whether get_data_ready_status's word says a result waits: any of the
/// low 11 bits set (section 3.9.2).
pub fn data_ready_from_word(word: u16) -> bool {
    word & 0x07FF != 0
}

/// The 48-bit serial number from get_serial_number's words, the first word
/// most significant (section 3.10.2).
pub fn serial_from_words(words: [u16; 3]) -> u64 {
    let [a, b, c] = words;
    (u64::from(a) << 32) | (u64::from(b) << 16) | u64::from(c)
}

/// What went wrong.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error<E> {
    /// The bus transaction failed; the bus manager's error, unchanged.
    I2c(E),
    /// A received word's CRC did not match.
    Crc,
    /// No result became ready within the poll bound.
    NotReady,
}

impl<E: Classify> Classify for Error<E> {
    fn fault(&self) -> I2cFault {
        match self {
            Error::I2c(e) => e.fault(),
            Error::Crc => I2cFault::Integrity,
            Error::NotReady => I2cFault::Stalled,
        }
    }
}

/// How [`Scd40::measure_once`] waits for its result.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Timing {
    /// Wait between the start and the first readiness poll, milliseconds.
    pub first_poll_ms: u32,
    /// Wait between readiness polls, milliseconds.
    pub poll_interval_ms: u32,
    /// Readiness polls before giving up; zero counts as one.
    pub max_polls: u16,
}

impl Timing {
    /// Poll first at the 5 s signal update interval, then every 100 ms, 30
    /// polls in all: the last poll comes about 7.9 s after the start, and
    /// with the read and the 500 ms stop the window ends within 8.5 s (9 s
    /// when a stop left over from before has to come first), bus time
    /// aside.
    pub const DEFAULT: Timing = Timing {
        first_poll_ms: UPDATE_INTERVAL_MS,
        poll_interval_ms: 100,
        max_polls: 30,
    };
}

impl Default for Timing {
    fn default() -> Self {
        Self::DEFAULT
    }
}

/// The SCD40 on a bus.
pub struct Scd40<I2C, D> {
    i2c: I2C,
    delay: D,
    maybe_measuring: bool,
}

impl<I2C: I2c, D: DelayNs> Scd40<I2C, D> {
    /// Take the bus and a delay. No I/O. The sensor sits on the battery
    /// rail and does not reset with the MCU, so it may still be in periodic
    /// measurement from before a reset; the driver assumes it might be
    /// until a stop succeeds.
    pub fn new(i2c: I2C, delay: D) -> Self {
        Self {
            i2c,
            delay,
            maybe_measuring: true,
        }
    }

    /// Give the bus and the delay back.
    pub fn release(self) -> (I2C, D) {
        (self.i2c, self.delay)
    }

    /// Whether the sensor may be in periodic measurement: a start was sent
    /// and no stop has succeeded since. [`Scd40::measure_once`] stops it
    /// first when so; a caller about to sleep for long can stop it with
    /// [`Scd40::stop_periodic_measurement`].
    pub fn maybe_measuring(&self) -> bool {
        self.maybe_measuring
    }

    async fn send(&mut self, cmd: u16) -> Result<(), Error<I2C::Error>> {
        self.i2c
            .write(ADDRESS, &cmd.to_be_bytes())
            .await
            .map_err(Error::I2c)
    }

    /// A "read" sequence (section 3.4): the command, its execution time,
    /// then a separate read transaction.
    async fn command_then_read(
        &mut self,
        cmd: u16,
        buf: &mut [u8],
    ) -> Result<(), Error<I2C::Error>> {
        self.send(cmd).await?;
        self.delay.delay_ms(COMMAND_MS).await;
        self.i2c.read(ADDRESS, buf).await.map_err(Error::I2c)
    }

    async fn read_one(&mut self, cmd: u16) -> Result<u16, Error<I2C::Error>> {
        let mut buf = [0u8; 3];
        self.command_then_read(cmd, &mut buf).await?;
        check_word(buf).ok_or(Error::Crc)
    }

    async fn read_three(&mut self, cmd: u16) -> Result<[u16; 3], Error<I2C::Error>> {
        let mut buf = [0u8; 9];
        self.command_then_read(cmd, &mut buf).await?;
        let [a0, a1, a2, b0, b1, b2, c0, c1, c2] = buf;
        match (
            check_word([a0, a1, a2]),
            check_word([b0, b1, b2]),
            check_word([c0, c1, c2]),
        ) {
            (Some(a), Some(b), Some(c)) => Ok([a, b, c]),
            _ => Err(Error::Crc),
        }
    }

    /// start_periodic_measurement (section 3.6.1). The flag goes up before
    /// the command: a command that timed out may still have arrived.
    pub async fn start_periodic_measurement(&mut self) -> Result<(), Error<I2C::Error>> {
        self.maybe_measuring = true;
        self.send(command::START_PERIODIC_MEASUREMENT).await
    }

    /// stop_periodic_measurement (section 3.6.3), then the 500 ms during
    /// which the sensor answers nothing.
    pub async fn stop_periodic_measurement(&mut self) -> Result<(), Error<I2C::Error>> {
        self.send(command::STOP_PERIODIC_MEASUREMENT).await?;
        self.maybe_measuring = false;
        self.delay.delay_ms(STOP_MS).await;
        Ok(())
    }

    /// get_data_ready_status (section 3.9.2): whether a result waits.
    pub async fn data_ready(&mut self) -> Result<bool, Error<I2C::Error>> {
        let word = self.read_one(command::GET_DATA_READY_STATUS).await?;
        Ok(data_ready_from_word(word))
    }

    /// read_measurement (section 3.6.2). Reading empties the sensor's
    /// buffer; with nothing in it the sensor NACKs, so poll
    /// [`Scd40::data_ready`] first.
    pub async fn read_measurement(&mut self) -> Result<Measurement, Error<I2C::Error>> {
        let words = self.read_three(command::READ_MEASUREMENT).await?;
        Ok(Measurement::from_words(words))
    }

    /// set_ambient_pressure (section 3.7.5), from pascal. Allowed in idle
    /// and during periodic measurement. Returns the hPa sent, after the
    /// rounding and clamping of [`pressure_hpa_from_pa`].
    pub async fn set_ambient_pressure(
        &mut self,
        pressure_pa: u32,
    ) -> Result<u16, Error<I2C::Error>> {
        let hpa = pressure_hpa_from_pa(pressure_pa);
        let [c0, c1] = command::SET_AMBIENT_PRESSURE.to_be_bytes();
        let [p0, p1] = hpa.to_be_bytes();
        let frame = [c0, c1, p0, p1, crc8(&[p0, p1])];
        self.i2c.write(ADDRESS, &frame).await.map_err(Error::I2c)?;
        self.delay.delay_ms(COMMAND_MS).await;
        Ok(hpa)
    }

    /// get_serial_number (section 3.10.2): the 48-bit serial. Idle only.
    pub async fn serial_number(&mut self) -> Result<u64, Error<I2C::Error>> {
        let words = self.read_three(command::GET_SERIAL_NUMBER).await?;
        Ok(serial_from_words(words))
    }

    /// get_sensor_variant (section 3.10.6). The command appears in
    /// datasheet versions from 1.6 on; an older sensor may refuse it.
    pub async fn sensor_variant(&mut self) -> Result<Variant, Error<I2C::Error>> {
        let word = self.read_one(command::GET_SENSOR_VARIANT).await?;
        Ok(Variant::from_word(word))
    }

    /// reinit (section 3.10.5): reload the settings from EEPROM. Idle only.
    pub async fn reinit(&mut self) -> Result<(), Error<I2C::Error>> {
        self.send(command::REINIT).await?;
        self.delay.delay_ms(REINIT_MS).await;
        Ok(())
    }

    /// Bring the sensor to a known idle state and identify it: stop any
    /// periodic measurement left from before an MCU reset, reinit, and read
    /// the serial number. Returns the serial. About 0.53 s.
    pub async fn init(&mut self) -> Result<u64, Error<I2C::Error>> {
        self.stop_periodic_measurement().await?;
        self.reinit().await?;
        self.serial_number().await
    }

    /// One reading: stop a measurement possibly left running, set the
    /// ambient pressure if given (the sensor compensates CO2 for it), start
    /// periodic measurement, wait for and read the first result, stop.
    ///
    /// The stop is sent whatever happens after the start. The first error
    /// is returned; if the reading succeeded but the stop failed, the stop's
    /// error is returned, [`Scd40::maybe_measuring`] stays true and the next
    /// call stops the sensor first. Bounded: the waits of `timing`, one
    /// command per poll, and the 500 ms of each stop.
    pub async fn measure_once(
        &mut self,
        ambient_pressure_pa: Option<u32>,
        timing: &Timing,
    ) -> Result<Measurement, Error<I2C::Error>> {
        if self.maybe_measuring {
            self.stop_periodic_measurement().await?;
        }
        if let Some(pa) = ambient_pressure_pa {
            self.set_ambient_pressure(pa).await?;
        }
        let reading = self.window(timing).await;
        let stopped = self.stop_periodic_measurement().await;
        let measurement = reading?;
        stopped?;
        Ok(measurement)
    }

    /// Start, wait, poll, read: the part of [`Scd40::measure_once`] inside
    /// the stop.
    async fn window(&mut self, timing: &Timing) -> Result<Measurement, Error<I2C::Error>> {
        self.start_periodic_measurement().await?;
        self.delay.delay_ms(timing.first_poll_ms).await;
        let polls = timing.max_polls.max(1);
        for poll in 1..=polls {
            if self.data_ready().await? {
                return self.read_measurement().await;
            }
            if poll < polls {
                self.delay.delay_ms(timing.poll_interval_ms).await;
            }
        }
        Err(Error::NotReady)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn crc_matches_the_datasheet_examples() {
        // Section 3.12 and the examples in Tables 11, 17, 25 and 27.
        assert_eq!(crc8(&[0xBE, 0xEF]), 0x92);
        assert_eq!(crc8(&[0x01, 0xF4]), 0x33);
        assert_eq!(crc8(&[0x66, 0x67]), 0xA2);
        assert_eq!(crc8(&[0x5E, 0xB9]), 0x3C);
        assert_eq!(crc8(&[0x03, 0xDB]), 0x42);
        assert_eq!(crc8(&[0x80, 0x00]), 0xA2);
        assert_eq!(crc8(&[0xF8, 0x96]), 0x31);
        assert_eq!(crc8(&[0x9F, 0x07]), 0xC2);
        assert_eq!(crc8(&[0x3B, 0xBE]), 0x89);
        assert_eq!(crc8(&[0x00, 0x00]), 0x81);
        // Table 31.
        assert_eq!(crc8(&[0x14, 0x40]), 0x51);
        assert_eq!(crc8(&[0x04, 0x40]), 0x3F);
        assert_eq!(crc8(&[0x54, 0x41]), 0xE9);
    }

    #[test]
    fn check_word_rejects_any_flipped_bit() {
        assert_eq!(check_word([0xBE, 0xEF, 0x92]), Some(0xBEEF));
        for bit in 0..24 {
            let mut w = [0xBE, 0xEF, 0x92];
            w[bit / 8] ^= 1 << (bit % 8);
            assert_eq!(check_word(w), None, "bit {bit}");
        }
    }

    #[test]
    fn read_measurement_example_converts() {
        // Table 11: 500 ppm, 25 deg C, 37 %RH.
        let m = Measurement::from_words([0x01F4, 0x6667, 0x5EB9]);
        assert_eq!(
            m,
            Measurement {
                co2_ppm: 500,
                temp_cc: 2500,
                rh_cpct: 3700
            }
        );
    }

    #[test]
    fn temperature_and_humidity_ends() {
        assert_eq!(temp_cc_from_raw(0), -4500);
        assert_eq!(temp_cc_from_raw(u16::MAX), 13_000);
        assert_eq!(rh_cpct_from_raw(0), 0);
        assert_eq!(rh_cpct_from_raw(u16::MAX), 10_000);
    }

    #[test]
    fn conversions_are_exactly_rounded_for_every_raw_value() {
        // Against rounding of the exact rational: |2 * (65535 * result - x)|
        // stays below 65535 for x = 17500 * raw (or 10000 * raw).
        for raw in 0..=u16::MAX {
            let x = 17_500 * i64::from(raw);
            let t = i64::from(temp_cc_from_raw(raw)) + 4_500;
            assert!(
                (2 * (65_535 * t - x)).abs() < 65_535,
                "temperature raw {raw}"
            );
            let x = 10_000 * i64::from(raw);
            let h = i64::from(rh_cpct_from_raw(raw));
            assert!((2 * (65_535 * h - x)).abs() < 65_535, "humidity raw {raw}");
        }
    }

    #[test]
    fn pressure_word_rounds_and_clamps() {
        assert_eq!(pressure_hpa_from_pa(98_700), 987); // Table 17's example
        assert_eq!(pressure_hpa_from_pa(98_749), 987);
        assert_eq!(pressure_hpa_from_pa(98_750), 988);
        assert_eq!(pressure_hpa_from_pa(101_325), 1013);
        assert_eq!(pressure_hpa_from_pa(70_000), 700);
        assert_eq!(pressure_hpa_from_pa(69_000), 700);
        assert_eq!(pressure_hpa_from_pa(1_000), 700);
        assert_eq!(pressure_hpa_from_pa(0), 700);
        assert_eq!(pressure_hpa_from_pa(120_000), 1200);
        assert_eq!(pressure_hpa_from_pa(130_000), 1200);
        assert_eq!(pressure_hpa_from_pa(u32::MAX), 1200);
    }

    #[test]
    fn variant_serial_and_ready_words() {
        assert_eq!(Variant::from_word(0x0440), Variant::Scd40);
        assert_eq!(Variant::from_word(0x1440), Variant::Scd41);
        assert_eq!(Variant::from_word(0x5441), Variant::Scd43);
        assert_eq!(Variant::from_word(0x2000), Variant::Unknown(2));
        // Table 27: 0xF896 0x9F07 0x3BBE is 273 325 796 834 238.
        assert_eq!(
            serial_from_words([0xF896, 0x9F07, 0x3BBE]),
            273_325_796_834_238
        );
        // Table 25: 0x8000 means not ready; any of the low 11 bits means ready.
        assert!(!data_ready_from_word(0x8000));
        assert!(!data_ready_from_word(0xF800));
        assert!(data_ready_from_word(0x0001));
        assert!(data_ready_from_word(0x8400));
    }

    #[test]
    fn errors_classify() {
        assert_eq!(Error::I2c(I2cFault::Timeout).fault(), I2cFault::Timeout);
        assert_eq!(Error::<I2cFault>::Crc.fault(), I2cFault::Integrity);
        assert_eq!(Error::<I2cFault>::NotReady.fault(), I2cFault::Stalled);
    }
}
