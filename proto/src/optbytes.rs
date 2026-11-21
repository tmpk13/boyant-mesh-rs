//! The option bytes this firmware expects, and the check the boot runs.
//!
//! FLASH_OPTR (RM0461 section 3.8.7) holds settings that outlive any
//! firmware: read protection, the brownout level, whether the watchdog
//! starts by itself, whether entering Stop resets the chip. A module that
//! arrives from the factory or from another project may have any of them,
//! and some fail silently (nRST_STOP = 0 turns every sleep into a reset).
//! They are set once over SWD (`mise run optbytes` prints the command) and
//! compared at every boot; a difference is logged and reported, not fixed
//! by the firmware, since a wrong write to RDP can lock the part.

/// FLASH_OPTR bits (RM0461 section 3.8.7).
pub mod bits {
    pub const RDP_MASK: u32 = 0xFF;
    pub const BOR_LEV_SHIFT: u32 = 9;
    pub const BOR_LEV_MASK: u32 = 0x7 << BOR_LEV_SHIFT;
    pub const NRST_STOP: u32 = 1 << 12;
    pub const NRST_STDBY: u32 = 1 << 13;
    pub const NRST_SHDW: u32 = 1 << 14;
    pub const IWDG_SW: u32 = 1 << 16;
    pub const IWDG_STOP: u32 = 1 << 17;
    pub const IWDG_STDBY: u32 = 1 << 18;
    pub const WWDG_SW: u32 = 1 << 19;
    pub const NBOOT1: u32 = 1 << 23;
    pub const SRAM2_PE: u32 = 1 << 24;
    pub const SRAM_RST: u32 = 1 << 25;
    pub const NSWBOOT0: u32 = 1 << 26;
    pub const NBOOT0: u32 = 1 << 27;
    pub const BOOT_LOCK: u32 = 1 << 30;
}

/// RDP level 0: SWD can read the flash, which `mise run log` needs. The
/// board holds no secret but the cutdown key, and a recovered board's key
/// is replaced anyway.
pub const RDP_LEVEL0: u32 = 0xAA;

/// BOR level 1: reset below about 2.0 V falling (DS13105 table 33). The
/// CC1200 runs down to 2.0 V and the MCU to 1.8 V; a higher level would
/// reset the board on every sag under a burn or a transmit in the cold,
/// and the GNSS, which stops near 2.7 V, is optional anyway.
pub const BOR_LEVEL: u32 = 1;

/// The expected FLASH_OPTR. From the reset value 0x3FFF_F0AA:
/// - IWDG_SW = 0: the watchdog starts in hardware at reset, so nothing
///   between the reset and the firmware's own start can hang unwatched;
/// - nSWBOOT0 = 0 with nBOOT0 = 1: always boot from flash, whatever the
///   BOOT0 pin does;
/// - BOR_LEV = 1;
/// - and kept from the reset value: nRST_STOP/STDBY/SHDW = 1 (no reset on
///   entering low power), IWDG_STOP = 1 and IWDG_STDBY = 1 (the watchdog
///   counts through Stop: a wake that never comes still resets), RDP 0xAA.
pub const EXPECTED: u32 = (0x3FFF_F0AA & !bits::IWDG_SW & !bits::NSWBOOT0 & !bits::BOR_LEV_MASK)
    | BOR_LEVEL << bits::BOR_LEV_SHIFT;

/// The bits the check compares: everything this firmware depends on.
/// SRAM2 parity and SRAM_RST are left out (the crumb is not in SRAM).
pub const CHECKED: u32 = bits::RDP_MASK
    | bits::BOR_LEV_MASK
    | bits::NRST_STOP
    | bits::NRST_STDBY
    | bits::NRST_SHDW
    | bits::IWDG_SW
    | bits::IWDG_STOP
    | bits::IWDG_STDBY
    | bits::NBOOT1
    | bits::NSWBOOT0
    | bits::NBOOT0
    | bits::BOOT_LOCK;

/// The bits of `optr` that differ from what this firmware expects; zero
/// when everything matches.
pub const fn drift(optr: u32) -> u32 {
    (optr ^ EXPECTED) & CHECKED
}

/// STM32CubeProgrammer's option-byte arguments for the expected set.
pub const PROGRAMMER_ARGS: &str =
    "-ob RDP=0xAA BOR_LEV=1 nRST_STOP=1 nRST_STDBY=1 nRST_SHDW=1 IWDG_SW=0 IWDG_STOP=1 IWDG_STDBY=1 nBOOT1=1 nSWBOOT0=0 nBOOT0=1 BOOT_LOCK=0";

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_expected_value_is_the_reset_value_with_three_changes() {
        assert_eq!(EXPECTED, 0x3BFE_F2AA);
        assert_eq!(drift(EXPECTED), 0);
        assert_eq!(drift(0x3FFF_F0AA), bits::IWDG_SW | bits::NSWBOOT0 | bits::BOR_LEV_MASK & (1 << 9));
    }

    #[test]
    fn a_stop_that_resets_is_drift() {
        assert_eq!(drift(EXPECTED & !bits::NRST_STOP), bits::NRST_STOP);
    }

    #[test]
    fn parity_and_sram_reset_are_not_checked() {
        assert_eq!(drift(EXPECTED ^ bits::SRAM2_PE ^ bits::SRAM_RST), 0);
    }

    #[test]
    fn the_programmer_arguments_say_what_expected_says() {
        let a = PROGRAMMER_ARGS;
        assert!(a.contains("IWDG_SW=0") && a.contains("nSWBOOT0=0") && a.contains("BOR_LEV=1"));
        assert!(a.contains("RDP=0xAA"));
    }
}
