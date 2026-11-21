//! AS3935 lightning sensor (ams, now ScioSense) on I2C.
//!
//! Registers, commands and timings follow the AS3935 datasheet, version
//! 1-05 (ScioSense, August 2026), which keeps the register map and
//! procedures of ams's 1-04 (January 2016); figure numbers below refer to
//! 1-05.
//!
//! The chip listens for the 500 kHz component of lightning's magnetic
//! field on a tuned loop antenna, rejects man-made disturbers, and raises
//! IRQ for each event. The firmware wakes on IRQ (it can wake the MCU from
//! Stop2), calls [`As3935::read_event`] and counts strikes; the distance is
//! the chip's statistical estimate of the storm's leading edge, not of the
//! last strike.
//!
//! Register reads write the address and then read after a repeated START
//! (Figure 37). Writes from this driver always come from its own copies of
//! the writable registers, never from a read-modify-write: reading register
//! 0x03 clears the pending interrupt (section "Interrupt Management"), and
//! a read-modify-write there would lose a strike.
//!
//! Antenna tuning is split. The chip can put its LC oscillator, divided by
//! 16, 32, 64 or 128, on the IRQ pin ([`As3935::display_lco`]); the
//! firmware counts it (on the board, a timer's external clock input on the
//! same pin) for each TUN_CAP setting 0..=15 and hands the frequencies to
//! [`choose_tun_cap`], which picks the setting. While the IRQ pin carries
//! an oscillator, the firmware must keep its IRQ interrupt masked; the same
//! holds for the 2 ms of [`As3935::calibrate_rco`].

use embedded_hal::i2c::{Error as _, ErrorKind, NoAcknowledgeSource};
use embedded_hal_async::delay::DelayNs;
use embedded_hal_async::i2c::I2c;

use crate::bus::{Classify, I2cFault};

/// The board's address: ADD0 and ADD1 both high. The device address is
/// 0b00000_a1_a0 and a1 = a0 = 0 is not allowed (section "I2C").
pub const ADDRESS: u8 = 0x03;

/// Register addresses (Figures 22 and 23).
pub mod reg {
    /// AFE_GB, bits 5:1; PWD, bit 0.
    pub const AFE: u8 = 0x00;
    /// NF_LEV, bits 6:4; WDTH, bits 3:0.
    pub const THRESHOLD: u8 = 0x01;
    /// Reserved, bit 7 (reads 1); CL_STAT, bit 6; MIN_NUM_LIGH, bits 5:4;
    /// SREJ, bits 3:0.
    pub const LIGHTNING: u8 = 0x02;
    /// LCO_FDIV, bits 7:6; MASK_DIST, bit 5; INT, bits 3:0 (read-only;
    /// reading clears it and lowers IRQ).
    pub const INT: u8 = 0x03;
    /// Energy of the last strike: bits 7:0.
    pub const ENERGY_L: u8 = 0x04;
    /// Energy, bits 15:8.
    pub const ENERGY_M: u8 = 0x05;
    /// Energy, bits 20:16, in bits 4:0.
    pub const ENERGY_MM: u8 = 0x06;
    /// DISTANCE, bits 5:0.
    pub const DISTANCE: u8 = 0x07;
    /// DISP_LCO, bit 7; DISP_SRCO, bit 6; DISP_TRCO, bit 5; TUN_CAP,
    /// bits 3:0.
    pub const TUNE: u8 = 0x08;
    /// TRCO_CALIB_DONE, bit 7; TRCO_CALIB_NOK, bit 6.
    pub const TRCO_CALIB: u8 = 0x3A;
    /// SRCO_CALIB_DONE, bit 7; SRCO_CALIB_NOK, bit 6.
    pub const SRCO_CALIB: u8 = 0x3B;
    /// Direct command PRESET_DEFAULT: write [`super::DIRECT_COMMAND`] here
    /// to set every register to its default.
    pub const PRESET_DEFAULT: u8 = 0x3C;
    /// Direct command CALIB_RCO: write [`super::DIRECT_COMMAND`] here to
    /// calibrate both RC oscillators.
    pub const CALIB_RCO: u8 = 0x3D;
}

/// The value that triggers a direct command (Figure 38).
pub const DIRECT_COMMAND: u8 = 0x96;

/// Defaults after power-on or PRESET_DEFAULT (Figure 23): AFE_GB 10010
/// (indoor), PWD 0.
pub const DEFAULT_AFE: u8 = 0x24;
/// NF_LEV 010, WDTH 0010.
pub const DEFAULT_THRESHOLD: u8 = 0x22;
/// Reserved bit 7 at 1, CL_STAT 1, MIN_NUM_LIGH 00, SREJ 0010.
pub const DEFAULT_LIGHTNING: u8 = 0xC2;

/// Wait after IRQ rises before reading INT (section "Interrupt
/// Management"), milliseconds.
pub const IRQ_TO_READ_MS: u32 = 2;

/// LCO start-up time, at most 2 ms (Electrical Characteristics, LCOSUT).
pub const LCO_STARTUP_MS: u32 = 2;

/// Wait after PRESET_DEFAULT before using the chip, milliseconds. The
/// datasheet gives none; 2 ms is the LCO start-up, the longest internal
/// settling it lists.
pub const PRESET_MS: u32 = 2;

/// How long DISP_SRCO stays set during the RCO calibration (section "Clock
/// Generation", step 3), milliseconds.
pub const CALIB_DISPLAY_MS: u32 = 2;

/// Polls of the calibration status, 1 ms apart, after the RCO calibration.
/// The calibration takes at most 2 ms once the LCO has settled, itself at
/// most 2 ms (TRCOCAL, LCOSUT): ten polls leave a wide margin.
pub const CALIB_POLLS: u8 = 10;

const PWD: u8 = 0x01;
const MASK_DIST: u8 = 0x20;
const LCO_FDIV_MSK: u8 = 0xC0;
const DISP_LCO: u8 = 0x80;
const DISP_SRCO: u8 = 0x40;
const DISP_MSK: u8 = 0xE0;
const TUN_CAP_MSK: u8 = 0x0F;
const CL_STAT: u8 = 0x40;
const LIGHTNING_RESERVED: u8 = 0x80;
const CALIB_DONE: u8 = 0x80;
const CALIB_NOK: u8 = 0x40;

/// AFE gain (Figure 39), set for the antenna's surroundings.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum AfeGain {
    /// AFE_GB 10010, the power-on default: more gain, to make up for a
    /// building's walls between the storm and the antenna.
    Indoor,
    /// AFE_GB 01110: the antenna sees the storm's field directly.
    Outdoor,
}

impl AfeGain {
    /// The AFE_GB field, bits 5:1 of register 0x00.
    pub const fn code(self) -> u8 {
        match self {
            AfeGain::Indoor => 0b10010,
            AfeGain::Outdoor => 0b01110,
        }
    }
}

/// Lightning events needed within 15 minutes before the first lightning
/// interrupt (Figure 45).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum MinLightning {
    One,
    Five,
    Nine,
    Sixteen,
}

impl MinLightning {
    /// The MIN_NUM_LIGH field, bits 5:4 of register 0x02.
    pub const fn code(self) -> u8 {
        match self {
            MinLightning::One => 0,
            MinLightning::Five => 1,
            MinLightning::Nine => 2,
            MinLightning::Sixteen => 3,
        }
    }
}

/// Division of the LC oscillator on the IRQ pin during tuning (Figure 46).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum LcoDivider {
    Div16,
    Div32,
    Div64,
    Div128,
}

impl LcoDivider {
    /// The LCO_FDIV field, bits 7:6 of register 0x03.
    pub const fn code(self) -> u8 {
        match self {
            LcoDivider::Div16 => 0,
            LcoDivider::Div32 => 1,
            LcoDivider::Div64 => 2,
            LcoDivider::Div128 => 3,
        }
    }

    /// The division ratio.
    pub const fn ratio(self) -> u32 {
        match self {
            LcoDivider::Div16 => 16,
            LcoDivider::Div32 => 32,
            LcoDivider::Div64 => 64,
            LcoDivider::Div128 => 128,
        }
    }
}

/// How the chip listens.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Config {
    pub afe: AfeGain,
    /// NF_LEV, 0..=7 (Figure 41); larger values clamp to 7. Above this
    /// noise floor the chip raises INT_NH and cannot detect.
    pub noise_floor: u8,
    /// WDTH, 0..=15 (Figure 40); larger values clamp to 15. Higher rejects
    /// more disturbers and hears fewer distant strikes.
    pub watchdog: u8,
    /// SREJ, 0..=15 (Figure 42); larger values clamp to 15. The same trade
    /// as the watchdog threshold, on the signal's shape.
    pub spike_rejection: u8,
    pub min_lightning: MinLightning,
    /// MASK_DIST: no IRQ for disturbers.
    pub mask_disturber: bool,
    /// TUN_CAP, 0..=15: 8 pF steps across the antenna (Figure 23); larger
    /// values clamp to 15. From [`choose_tun_cap`].
    pub tun_cap: u8,
}

impl Config {
    /// Settings for a balloon.
    ///
    /// Outdoor gain. The indoor setting raises the gain to make up for the
    /// attenuation of a building; a balloon payload's foam and plastic do
    /// not attenuate a 500 kHz magnetic field, so the antenna sees a storm
    /// as an outdoor antenna does. The gain matters beyond sensitivity:
    /// the chip's statistical distance estimate correlates strike energy
    /// with distance, so the indoor gain would make storms read closer
    /// than they are, and it would put the board's own noise (its
    /// switching regulator, its radios' transients) nearer the noise-floor
    /// and watchdog thresholds. The datasheet calls the gain matching the
    /// environment of paramount importance (section "Analog Front-End").
    ///
    /// Disturbers masked: each IRQ wakes the MCU, and a disturber carries
    /// nothing the telemetry reports. Noise floor, watchdog and spike
    /// rejection at their defaults (2 each) until flight data says
    /// otherwise; one strike is enough for an interrupt.
    pub const BALLOON: Config = Config {
        afe: AfeGain::Outdoor,
        noise_floor: 2,
        watchdog: 2,
        spike_rejection: 2,
        min_lightning: MinLightning::One,
        mask_disturber: true,
        tun_cap: 0,
    };
}

impl Default for Config {
    fn default() -> Self {
        Self::BALLOON
    }
}

/// What raised IRQ: the INT field of register 0x03 (Figure 44).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Interrupt {
    /// INT 0000 after an IRQ: the distance estimate changed because old
    /// events were purged from the statistics. Without an IRQ, nothing.
    DistanceChanged,
    /// INT_NH, 0001: noise above the noise floor threshold; the chip cannot
    /// detect while it lasts.
    NoiseHigh,
    /// INT_D, 0100: a disturber was rejected.
    Disturber,
    /// INT_L, 1000: lightning.
    Lightning,
    /// A combination the datasheet does not list.
    Unknown(u8),
}

impl Interrupt {
    /// Decode register 0x03; only bits 3:0 count.
    pub fn from_register(value: u8) -> Self {
        match value & 0x0F {
            0x00 => Interrupt::DistanceChanged,
            0x01 => Interrupt::NoiseHigh,
            0x04 => Interrupt::Disturber,
            0x08 => Interrupt::Lightning,
            other => Interrupt::Unknown(other),
        }
    }
}

/// The distance estimate: the DISTANCE field of register 0x07 (Figure 43).
/// The listed codes are the distance in km itself.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Distance {
    /// 0x3F: no storm in range.
    OutOfRange,
    /// 0x01: the storm is overhead.
    Overhead,
    /// One of the listed distances: 5, 6, 8, 10, 12, 14, 17, 20, 24, 27,
    /// 31, 34, 37 or 40 km.
    Km(u8),
    /// A code the table does not list, the power-on 0 among them.
    Unlisted(u8),
}

impl Distance {
    /// Decode register 0x07; only bits 5:0 count.
    pub fn from_register(value: u8) -> Self {
        match value & 0x3F {
            0x3F => Distance::OutOfRange,
            0x01 => Distance::Overhead,
            km @ (5 | 6 | 8 | 10 | 12 | 14 | 17 | 20 | 24 | 27 | 31 | 34 | 37 | 40) => {
                Distance::Km(km)
            }
            other => Distance::Unlisted(other),
        }
    }

    /// Kilometers for telemetry: 0 overhead, the listed distance, or none.
    pub fn km(self) -> Option<u8> {
        match self {
            Distance::Overhead => Some(0),
            Distance::Km(km) => Some(km),
            Distance::OutOfRange | Distance::Unlisted(_) => None,
        }
    }
}

/// Energy of the last strike from registers 0x04..=0x06: 21 bits, "a pure
/// number with no physical meaning" (section "Energy Calculation").
pub fn energy_from_registers(l: u8, m: u8, mm: u8) -> u32 {
    (u32::from(mm & 0x1F) << 16) | (u32::from(m) << 8) | u32::from(l)
}

/// One interrupt's worth of registers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Event {
    pub interrupt: Interrupt,
    /// Energy of the last strike; new only when `interrupt` is lightning.
    pub energy: u32,
    /// The current distance estimate.
    pub distance: Distance,
}

/// The antenna's target resonance (section "Antenna Tuning"), Hz.
pub const LCO_TARGET_HZ: u32 = 500_000;

/// The tuning tolerance, +-3.5 % of 500 kHz (section "Antenna Tuning"), Hz.
pub const LCO_TOLERANCE_HZ: u32 = 17_500;

/// The LC oscillator frequency from a count of the divided signal on IRQ
/// over a gate time, Hz, saturating. A zero gate gives 0.
pub fn lco_hz_from_count(count: u32, divider: LcoDivider, gate_ms: u32) -> u32 {
    if gate_ms == 0 {
        return 0;
    }
    let hz = u64::from(count) * u64::from(divider.ratio()) * 1000 / u64::from(gate_ms);
    u32::try_from(hz).unwrap_or(u32::MAX)
}

/// The chosen tuning.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Tuning {
    /// The TUN_CAP setting, 0..=15.
    pub tun_cap: u8,
    /// Its measured LC oscillator frequency, Hz.
    pub lco_hz: u32,
    /// `lco_hz` minus 500 kHz, saturating.
    pub error_hz: i32,
    /// Within +-3.5 % of 500 kHz, as the datasheet requires for the signal
    /// validation and distance estimation to work as specified.
    pub within_tolerance: bool,
}

/// Choose TUN_CAP from the LC oscillator frequency measured at each
/// setting, Hz, indexed by the setting; `None` where no measurement was
/// taken. Picks the frequency closest to 500 kHz, the lower setting on a
/// tie, and says whether it is within +-3.5 %. `None` when nothing was
/// measured.
pub fn choose_tun_cap(measured_hz: &[Option<u32>; 16]) -> Option<Tuning> {
    let mut best: Option<Tuning> = None;
    for (cap, hz) in measured_hz.iter().enumerate() {
        let Some(hz) = *hz else { continue };
        // 16 settings: the index fits a u8.
        let cap = cap as u8;
        let error = i64::from(hz) - i64::from(LCO_TARGET_HZ);
        let better = match best {
            None => true,
            Some(b) => {
                error.unsigned_abs()
                    < (i64::from(b.lco_hz) - i64::from(LCO_TARGET_HZ)).unsigned_abs()
            }
        };
        if better {
            best = Some(Tuning {
                tun_cap: cap,
                lco_hz: hz,
                error_hz: error.clamp(i64::from(i32::MIN), i64::from(i32::MAX)) as i32,
                within_tolerance: error.unsigned_abs() <= u64::from(LCO_TOLERANCE_HZ),
            });
        }
    }
    best
}

/// What went wrong.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error<E> {
    /// The bus transaction failed; the bus manager's error, unchanged.
    I2c(E),
    /// A register did not read back what was written (compared over the
    /// fields this driver sets).
    Verify {
        register: u8,
        expected: u8,
        read: u8,
    },
    /// The RCO calibration reported failure for the TRCO, the SRCO or both.
    /// The calibration runs from the LC oscillator, so a failure points at
    /// the antenna.
    CalibrationFailed { trco: bool, srco: bool },
    /// The RCO calibration reported neither done nor failed within
    /// [`CALIB_POLLS`].
    CalibrationTimeout,
}

impl<E: Classify> Classify for Error<E> {
    fn fault(&self) -> I2cFault {
        match self {
            Error::I2c(e) => e.fault(),
            Error::Verify { .. } | Error::CalibrationFailed { .. } => I2cFault::Integrity,
            Error::CalibrationTimeout => I2cFault::Stalled,
        }
    }
}

/// The driver's copies of the writable registers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Shadow {
    afe: u8,
    threshold: u8,
    lightning: u8,
    /// LCO_FDIV and MASK_DIST only; INT is read-only.
    int: u8,
    tune: u8,
}

impl Shadow {
    const DEFAULT: Shadow = Shadow {
        afe: DEFAULT_AFE,
        threshold: DEFAULT_THRESHOLD,
        lightning: DEFAULT_LIGHTNING,
        int: 0,
        tune: 0,
    };
}

/// The AS3935 on a bus.
pub struct As3935<I2C, D> {
    i2c: I2C,
    delay: D,
    shadow: Shadow,
}

impl<I2C: I2c, D: DelayNs> As3935<I2C, D> {
    /// Take the bus and a delay. No I/O. The driver's register copies start
    /// at the power-on defaults, and every write comes from them: until
    /// [`As3935::configure`] runs, a method that writes one field writes
    /// the defaults back into the others. So build the driver once, and
    /// run [`As3935::preset_default`] (the chip then matches the copies
    /// whatever it held before) and [`As3935::configure`] first.
    pub fn new(i2c: I2C, delay: D) -> Self {
        Self {
            i2c,
            delay,
            shadow: Shadow::DEFAULT,
        }
    }

    /// Give the bus and the delay back.
    pub fn release(self) -> (I2C, D) {
        (self.i2c, self.delay)
    }

    /// Read registers from `start` on: the address, a repeated START, the
    /// data (Figure 37). Reading 0x03 clears the pending interrupt.
    pub async fn read_registers(
        &mut self,
        start: u8,
        buf: &mut [u8],
    ) -> Result<(), Error<I2C::Error>> {
        self.i2c
            .write_read(ADDRESS, &[start], buf)
            .await
            .map_err(Error::I2c)
    }

    /// Read one register.
    pub async fn read_register(&mut self, reg: u8) -> Result<u8, Error<I2C::Error>> {
        let mut b = [0u8];
        self.read_registers(reg, &mut b).await?;
        let [v] = b;
        Ok(v)
    }

    async fn write_register(&mut self, reg: u8, value: u8) -> Result<(), Error<I2C::Error>> {
        self.i2c
            .write(ADDRESS, &[reg, value])
            .await
            .map_err(Error::I2c)
    }

    /// Write 0x96 to a direct-command register. A NACK of the data byte
    /// (or a NACK the peripheral cannot place) is tolerated: the command
    /// can take effect as the byte arrives, and each caller checks the
    /// outcome by reading registers back. Unverified on this chip; the
    /// read-back makes it harmless either way.
    async fn direct_command(&mut self, reg: u8) -> Result<(), Error<I2C::Error>> {
        match self.i2c.write(ADDRESS, &[reg, DIRECT_COMMAND]).await {
            Ok(()) => Ok(()),
            Err(e)
                if matches!(
                    e.kind(),
                    ErrorKind::NoAcknowledge(
                        NoAcknowledgeSource::Data | NoAcknowledgeSource::Unknown
                    )
                ) =>
            {
                Ok(())
            }
            Err(e) => Err(Error::I2c(e)),
        }
    }

    /// Compare registers from `start` on with expected values over masks.
    async fn verify<const N: usize>(
        &mut self,
        start: u8,
        expected: [(u8, u8); N],
    ) -> Result<(), Error<I2C::Error>> {
        let mut read = [0u8; N];
        self.read_registers(start, &mut read).await?;
        for (i, ((value, mask), got)) in expected.into_iter().zip(read).enumerate() {
            // N is a handful of registers, so `i` fits a u8.
            let register = start.wrapping_add(i as u8);
            if got & mask != value & mask {
                return Err(Error::Verify {
                    register,
                    expected: value & mask,
                    read: got & mask,
                });
            }
        }
        Ok(())
    }

    /// PRESET_DEFAULT: every register to its default, checked by reading
    /// registers 0x00..=0x02 back.
    pub async fn preset_default(&mut self) -> Result<(), Error<I2C::Error>> {
        self.direct_command(reg::PRESET_DEFAULT).await?;
        self.delay.delay_ms(PRESET_MS).await;
        self.shadow = Shadow::DEFAULT;
        self.verify(
            reg::AFE,
            [
                (DEFAULT_AFE, 0x3F),
                (DEFAULT_THRESHOLD, 0x7F),
                (DEFAULT_LIGHTNING, 0x7F),
            ],
        )
        .await
    }

    /// Write the listening configuration and read it back. The read-back
    /// includes register 0x03, which clears any pending interrupt:
    /// configure before relying on IRQ. Turns the display outputs off and
    /// leaves the chip powered (PWD 0).
    pub async fn configure(&mut self, cfg: &Config) -> Result<(), Error<I2C::Error>> {
        let afe = cfg.afe.code() << 1;
        let threshold = (cfg.noise_floor.min(7) << 4) | cfg.watchdog.min(15);
        let lightning = LIGHTNING_RESERVED
            | CL_STAT
            | (cfg.min_lightning.code() << 4)
            | cfg.spike_rejection.min(15);
        let int = (self.shadow.int & LCO_FDIV_MSK) | if cfg.mask_disturber { MASK_DIST } else { 0 };
        let tune = cfg.tun_cap.min(15);
        // Page write: the address increments after each byte (Figure 35).
        self.i2c
            .write(ADDRESS, &[reg::AFE, afe, threshold, lightning, int])
            .await
            .map_err(Error::I2c)?;
        self.write_register(reg::TUNE, tune).await?;
        self.shadow = Shadow {
            afe,
            threshold,
            lightning,
            int,
            tune,
        };
        self.verify(
            reg::AFE,
            [
                (afe, 0x3F),
                (threshold, 0x7F),
                (lightning, 0x7F),
                (int, LCO_FDIV_MSK | MASK_DIST),
            ],
        )
        .await?;
        self.verify(reg::TUNE, [(tune, DISP_MSK | TUN_CAP_MSK)])
            .await
    }

    /// Calibrate the TRCO and SRCO (section "Clock Generation"): CALIB_RCO,
    /// DISP_SRCO set for 2 ms and cleared, then the status bits of 0x3A
    /// and 0x3B polled. Needed after every power-on and every power-down;
    /// tune the antenna first, since the calibration runs from it. IRQ
    /// carries the SRCO, about 1.1 MHz, for the 2 ms: keep its interrupt
    /// masked.
    pub async fn calibrate_rco(&mut self) -> Result<(), Error<I2C::Error>> {
        self.direct_command(reg::CALIB_RCO).await?;
        let tune = self.shadow.tune & !DISP_MSK;
        self.write_register(reg::TUNE, tune | DISP_SRCO).await?;
        self.delay.delay_ms(CALIB_DISPLAY_MS).await;
        self.write_register(reg::TUNE, tune).await?;
        self.shadow.tune = tune;
        for attempt in 1..=CALIB_POLLS {
            let mut status = [0u8; 2];
            self.read_registers(reg::TRCO_CALIB, &mut status).await?;
            let [trco, srco] = status;
            let (trco_nok, srco_nok) = (trco & CALIB_NOK != 0, srco & CALIB_NOK != 0);
            if trco_nok || srco_nok {
                return Err(Error::CalibrationFailed {
                    trco: trco_nok,
                    srco: srco_nok,
                });
            }
            if trco & CALIB_DONE != 0 && srco & CALIB_DONE != 0 {
                return Ok(());
            }
            if attempt < CALIB_POLLS {
                self.delay.delay_ms(1).await;
            }
        }
        Err(Error::CalibrationTimeout)
    }

    /// Put the LC oscillator, divided, on IRQ with `tun_cap` across the
    /// antenna, and wait out its start-up: the firmware counts it next.
    /// [`As3935::stop_display`] ends it.
    pub async fn display_lco(
        &mut self,
        tun_cap: u8,
        divider: LcoDivider,
    ) -> Result<(), Error<I2C::Error>> {
        let int = (self.shadow.int & !LCO_FDIV_MSK) | (divider.code() << 6);
        self.write_register(reg::INT, int).await?;
        self.shadow.int = int;
        let tune = DISP_LCO | tun_cap.min(15);
        self.write_register(reg::TUNE, tune).await?;
        self.shadow.tune = tune;
        self.delay.delay_ms(LCO_STARTUP_MS).await;
        Ok(())
    }

    /// Take every oscillator off IRQ, keeping TUN_CAP.
    pub async fn stop_display(&mut self) -> Result<(), Error<I2C::Error>> {
        let tune = self.shadow.tune & TUN_CAP_MSK;
        self.write_register(reg::TUNE, tune).await?;
        self.shadow.tune = tune;
        Ok(())
    }

    /// Set TUN_CAP, 0..=15 (larger values clamp), with the displays off,
    /// and read it back.
    pub async fn set_tun_cap(&mut self, tun_cap: u8) -> Result<(), Error<I2C::Error>> {
        let tune = tun_cap.min(15);
        self.write_register(reg::TUNE, tune).await?;
        self.shadow.tune = tune;
        self.verify(reg::TUNE, [(tune, DISP_MSK | TUN_CAP_MSK)])
            .await
    }

    /// After IRQ rises: wait the 2 ms the datasheet asks, then read INT,
    /// the energy and the distance in one burst from 0x03. Reading INT
    /// lowers IRQ.
    pub async fn read_event(&mut self) -> Result<Event, Error<I2C::Error>> {
        self.delay.delay_ms(IRQ_TO_READ_MS).await;
        let mut b = [0u8; 5];
        self.read_registers(reg::INT, &mut b).await?;
        let [int, l, m, mm, distance] = b;
        Ok(Event {
            interrupt: Interrupt::from_register(int),
            energy: energy_from_registers(l, m, mm),
            distance: Distance::from_register(distance),
        })
    }

    /// The current distance estimate, without touching INT.
    pub async fn distance(&mut self) -> Result<Distance, Error<I2C::Error>> {
        Ok(Distance::from_register(
            self.read_register(reg::DISTANCE).await?,
        ))
    }

    /// Clear the lightning statistics behind the distance estimate: CL_STAT
    /// high, low, high (section "Interrupt Management").
    pub async fn clear_statistics(&mut self) -> Result<(), Error<I2C::Error>> {
        let high = self.shadow.lightning | CL_STAT;
        self.write_register(reg::LIGHTNING, high).await?;
        self.write_register(reg::LIGHTNING, high & !CL_STAT).await?;
        self.write_register(reg::LIGHTNING, high).await?;
        self.shadow.lightning = high;
        Ok(())
    }

    /// Power down: about 1 uA instead of 60 uA listening (Electrical
    /// Characteristics). The interface stays up.
    pub async fn power_down(&mut self) -> Result<(), Error<I2C::Error>> {
        let afe = self.shadow.afe | PWD;
        self.write_register(reg::AFE, afe).await?;
        self.shadow.afe = afe;
        Ok(())
    }

    /// Power up and recalibrate the RC oscillators, which the datasheet
    /// requires after a power-down (section "Clock Generation").
    pub async fn power_up(&mut self) -> Result<(), Error<I2C::Error>> {
        let afe = self.shadow.afe & !PWD;
        self.write_register(reg::AFE, afe).await?;
        self.shadow.afe = afe;
        self.calibrate_rco().await
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn afe_codes_and_register_images() {
        assert_eq!(AfeGain::Indoor.code() << 1, DEFAULT_AFE);
        assert_eq!(AfeGain::Outdoor.code() << 1, 0x1C);
    }

    #[test]
    fn interrupt_decodes_figure_44() {
        assert_eq!(Interrupt::from_register(0x01), Interrupt::NoiseHigh);
        assert_eq!(Interrupt::from_register(0x04), Interrupt::Disturber);
        assert_eq!(Interrupt::from_register(0x08), Interrupt::Lightning);
        assert_eq!(Interrupt::from_register(0x00), Interrupt::DistanceChanged);
        // LCO_FDIV and MASK_DIST in the upper bits do not change the decode.
        assert_eq!(Interrupt::from_register(0xE8), Interrupt::Lightning);
        // Combinations are not codes.
        assert_eq!(Interrupt::from_register(0x0C), Interrupt::Unknown(0x0C));
        assert_eq!(Interrupt::from_register(0x05), Interrupt::Unknown(0x05));
        assert_eq!(Interrupt::from_register(0x02), Interrupt::Unknown(0x02));
    }

    #[test]
    fn distance_decodes_figure_43() {
        let table = [
            (0b111111, Distance::OutOfRange),
            (0b101000, Distance::Km(40)),
            (0b100101, Distance::Km(37)),
            (0b100010, Distance::Km(34)),
            (0b011111, Distance::Km(31)),
            (0b011011, Distance::Km(27)),
            (0b011000, Distance::Km(24)),
            (0b010100, Distance::Km(20)),
            (0b010001, Distance::Km(17)),
            (0b001110, Distance::Km(14)),
            (0b001100, Distance::Km(12)),
            (0b001010, Distance::Km(10)),
            (0b001000, Distance::Km(8)),
            (0b000110, Distance::Km(6)),
            (0b000101, Distance::Km(5)),
            (0b000001, Distance::Overhead),
        ];
        for (code, want) in table {
            assert_eq!(Distance::from_register(code), want, "{code:#04x}");
            assert_eq!(
                Distance::from_register(code | 0xC0),
                want,
                "reserved bits ignored"
            );
        }
        let listed: std::vec::Vec<u8> = table.iter().map(|(c, _)| *c).collect();
        for code in 0..64u8 {
            if !listed.contains(&code) {
                assert_eq!(Distance::from_register(code), Distance::Unlisted(code));
            }
        }
        assert_eq!(Distance::Overhead.km(), Some(0));
        assert_eq!(Distance::Km(14).km(), Some(14));
        assert_eq!(Distance::OutOfRange.km(), None);
        assert_eq!(Distance::Unlisted(0).km(), None);
    }

    #[test]
    fn energy_is_21_bits() {
        assert_eq!(energy_from_registers(0x34, 0x12, 0x05), 0x05_1234);
        assert_eq!(energy_from_registers(0xFF, 0xFF, 0xFF), 0x1F_FFFF);
        assert_eq!(energy_from_registers(0, 0, 0), 0);
    }

    #[test]
    fn lco_frequency_from_count() {
        // 500 kHz / 16 = 31250 Hz; 3125 edges in 100 ms.
        assert_eq!(lco_hz_from_count(3125, LcoDivider::Div16, 100), 500_000);
        assert_eq!(lco_hz_from_count(390, LcoDivider::Div128, 100), 499_200);
        assert_eq!(lco_hz_from_count(1, LcoDivider::Div32, 0), 0);
        assert_eq!(lco_hz_from_count(u32::MAX, LcoDivider::Div128, 1), u32::MAX);
    }

    #[test]
    fn tuning_picks_the_closest_and_checks_the_tolerance() {
        // A loop that resonates at 540 kHz with no internal capacitance and
        // drops about 6 kHz per step.
        let mut m = [None; 16];
        for (cap, slot) in m.iter_mut().enumerate() {
            *slot = Some(540_000 - 6_000 * cap as u32);
        }
        let t = choose_tun_cap(&m).unwrap();
        assert_eq!(t.tun_cap, 7);
        assert_eq!(t.lco_hz, 498_000);
        assert_eq!(t.error_hz, -2_000);
        assert!(t.within_tolerance);
    }

    #[test]
    fn tuning_reports_out_of_tolerance_at_the_end_of_the_range() {
        // Even the full 120 pF leaves the loop high.
        let mut m = [None; 16];
        for (cap, slot) in m.iter_mut().enumerate() {
            *slot = Some(600_000 - 4_000 * cap as u32);
        }
        let t = choose_tun_cap(&m).unwrap();
        assert_eq!(t.tun_cap, 15);
        assert_eq!(t.error_hz, 40_000);
        assert!(!t.within_tolerance);
    }

    #[test]
    fn tuning_tolerance_edges_ties_and_gaps() {
        let mut m = [None; 16];
        m[3] = Some(517_500);
        let t = choose_tun_cap(&m).unwrap();
        assert!(t.within_tolerance, "exactly +3.5 % is within");
        m[3] = Some(517_501);
        assert!(!choose_tun_cap(&m).unwrap().within_tolerance);
        m[3] = Some(482_500);
        assert!(
            choose_tun_cap(&m).unwrap().within_tolerance,
            "exactly -3.5 % is within"
        );
        // A tie between 505 kHz and 495 kHz goes to the lower setting.
        let mut m = [None; 16];
        m[9] = Some(495_000);
        m[4] = Some(505_000);
        assert_eq!(choose_tun_cap(&m).unwrap().tun_cap, 4);
        // Nothing measured.
        assert_eq!(choose_tun_cap(&[None; 16]), None);
        // Extremes do not overflow.
        let mut m = [None; 16];
        m[0] = Some(u32::MAX);
        let t = choose_tun_cap(&m).unwrap();
        assert_eq!(t.error_hz, i32::MAX);
        m[1] = Some(0);
        let t = choose_tun_cap(&m).unwrap();
        assert_eq!((t.tun_cap, t.error_hz), (1, -500_000));
    }

    #[test]
    fn balloon_config_is_outdoor_with_disturbers_masked() {
        let c = Config::default();
        assert_eq!(c.afe, AfeGain::Outdoor);
        assert!(c.mask_disturber);
        assert_eq!(c.min_lightning, MinLightning::One);
    }

    #[test]
    fn errors_classify() {
        assert_eq!(Error::I2c(I2cFault::Bus).fault(), I2cFault::Bus);
        let v = Error::<I2cFault>::Verify {
            register: 0,
            expected: 1,
            read: 2,
        };
        assert_eq!(v.fault(), I2cFault::Integrity);
        let c = Error::<I2cFault>::CalibrationFailed {
            trco: true,
            srco: false,
        };
        assert_eq!(c.fault(), I2cFault::Integrity);
        assert_eq!(
            Error::<I2cFault>::CalibrationTimeout.fault(),
            I2cFault::Stalled
        );
    }
}
