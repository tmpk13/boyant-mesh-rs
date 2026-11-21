//! Why the board reset, from the reset flags in RCC_CSR.
//!
//! The flags accumulate until software clears them (RMVF), so the boot reads
//! them once, clears them, and keeps the decoded cause. Several are set at
//! once in the common cases: every internal reset also drives NRST low, so
//! the pin flag comes with the watchdog's, the software's and the BOR's.
//! The decode takes the most specific one present.

/// RCC_CSR bits (RM0461 section 6.4.31).
pub mod csr {
    pub const LPWRRSTF: u32 = 1 << 31;
    pub const WWDGRSTF: u32 = 1 << 30;
    pub const IWDGRSTF: u32 = 1 << 29;
    pub const SFTRSTF: u32 = 1 << 28;
    pub const BORRSTF: u32 = 1 << 27;
    pub const PINRSTF: u32 = 1 << 26;
    pub const OBLRSTF: u32 = 1 << 25;
    pub const RFILARSTF: u32 = 1 << 24;
    /// Writing it clears the eight flags above.
    pub const RMVF: u32 = 1 << 23;
}

/// The cause of the last reset.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum Cause {
    /// No flag set: the flags were cleared and nothing set them since, which
    /// is a debugger's reset through the core rather than the pin.
    Unknown = 0,
    /// Power on, or the supply fell below the BOR level and came back.
    PowerOn = 1,
    /// The NRST pin, alone: the reset button or a debug probe.
    Pin = 2,
    /// The firmware asked for it (SYSRESETREQ): a stall the monitor caught,
    /// a panic, the watchdog's warning stage, or a commanded reset. The
    /// crumb says which.
    Software = 3,
    /// The independent watchdog: nothing fed it in time, and nothing wrote
    /// a better reason first.
    Watchdog = 4,
    /// The window watchdog, which this firmware never starts.
    WindowWatchdog = 5,
    /// Entering Stop, Standby or Shutdown with the matching nRST option bit
    /// at 0. The option-byte check at boot exists to keep this from
    /// happening on every sleep.
    LowPower = 6,
    /// The option bytes were reloaded (OBL_LAUNCH).
    OptionBytes = 7,
    /// The sub-GHz radio saw an illegal command.
    RadioIllegal = 8,
}

impl Cause {
    /// The cause from the raw RCC_CSR value, most specific flag first.
    pub const fn from_csr(csr: u32) -> Self {
        if csr & csr::LPWRRSTF != 0 {
            Cause::LowPower
        } else if csr & csr::IWDGRSTF != 0 {
            Cause::Watchdog
        } else if csr & csr::WWDGRSTF != 0 {
            Cause::WindowWatchdog
        } else if csr & csr::SFTRSTF != 0 {
            Cause::Software
        } else if csr & csr::OBLRSTF != 0 {
            Cause::OptionBytes
        } else if csr & csr::RFILARSTF != 0 {
            Cause::RadioIllegal
        } else if csr & csr::BORRSTF != 0 {
            Cause::PowerOn
        } else if csr & csr::PINRSTF != 0 {
            Cause::Pin
        } else {
            Cause::Unknown
        }
    }

    /// A reset that lost the supply: RAM, the backup registers' contents
    /// and the RTC can no longer be trusted, and the mode starts over.
    pub const fn is_cold(self) -> bool {
        matches!(self, Cause::PowerOn)
    }

    pub const fn as_str(self) -> &'static str {
        match self {
            Cause::Unknown => "unknown",
            Cause::PowerOn => "power on",
            Cause::Pin => "pin",
            Cause::Software => "software",
            Cause::Watchdog => "watchdog",
            Cause::WindowWatchdog => "window watchdog",
            Cause::LowPower => "low-power entry",
            Cause::OptionBytes => "option bytes",
            Cause::RadioIllegal => "radio illegal command",
        }
    }

    pub const fn as_wire(self) -> u8 {
        self as u8
    }

    pub const fn from_wire(v: u8) -> Option<Self> {
        Some(match v {
            0 => Cause::Unknown,
            1 => Cause::PowerOn,
            2 => Cause::Pin,
            3 => Cause::Software,
            4 => Cause::Watchdog,
            5 => Cause::WindowWatchdog,
            6 => Cause::LowPower,
            7 => Cause::OptionBytes,
            8 => Cause::RadioIllegal,
            _ => return None,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_pin_flag_alone_is_the_pin() {
        assert_eq!(Cause::from_csr(csr::PINRSTF), Cause::Pin);
    }

    #[test]
    fn an_internal_reset_wins_over_the_pin_flag_it_drags_along() {
        assert_eq!(Cause::from_csr(csr::PINRSTF | csr::IWDGRSTF), Cause::Watchdog);
        assert_eq!(Cause::from_csr(csr::PINRSTF | csr::SFTRSTF), Cause::Software);
        assert_eq!(Cause::from_csr(csr::PINRSTF | csr::BORRSTF), Cause::PowerOn);
    }

    #[test]
    fn a_watchdog_during_a_software_reset_is_the_watchdog() {
        assert_eq!(Cause::from_csr(csr::SFTRSTF | csr::IWDGRSTF), Cause::Watchdog);
    }

    #[test]
    fn unrelated_bits_are_ignored() {
        // MSISRANGE and LSI bits share the register.
        assert_eq!(Cause::from_csr(0x0000_0F13), Cause::Unknown);
        assert_eq!(Cause::from_csr(0x0000_0F13 | csr::BORRSTF), Cause::PowerOn);
    }

    #[test]
    fn only_power_on_is_cold() {
        for v in 0..=8 {
            let c = Cause::from_wire(v).expect("wire value");
            assert_eq!(c.as_wire(), v);
            assert_eq!(c.is_cold(), c == Cause::PowerOn);
        }
        assert_eq!(Cause::from_wire(9), None);
    }
}
