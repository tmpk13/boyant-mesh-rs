//! The board before Embassy: what has to happen in the first milliseconds,
//! and the clock tree.
//!
//! `early` runs before `embassy_stm32::init`, on the 4 MHz MSI the chip
//! resets to, touching registers directly:
//!
//! 1. The burn gate (PA15) is driven high, FET off. The 100k pull-up holds
//!    it off through the reset; from here the pin does.
//! 2. The IWDG starts, with its long timeout: `IWDG_SW` stays 1, a
//!    software-started watchdog (`boyant_proto::optbytes`).
//! 3. The reset flags are read and cleared.
//! 4. The crumb is read from the backup registers: Embassy's clock setup
//!    resets the backup domain when the RTC clock it is given differs from
//!    the one running, and that would erase it.
//!
//! Every low-speed clock is the LSI: the IWDG's, the RTC's (the warning
//! stage) and LPTIM1's (Embassy's time). The LSE stays off. On a crystal
//! that stops, LPTIM1 stops, and Embassy's `set_alarm` then spins on
//! CMPOK inside a critical section: interrupts masked, the warning stage
//! silenced, and only the IWDG ends it, with a stale crumb. The LSI cannot
//! stop while the IWDG runs, and its 29.5 to 34 kHz (DS13105 table 58) is
//! close enough for every wait in this firmware.

use boyant_proto::crumb::{Crumb, WORDS};
use boyant_proto::reset::{csr, Cause};
use embassy_stm32::pac;
use embassy_stm32::rcc::{self, LsConfig, MSIRange, Sysclk};

/// What the boot learned before Embassy started.
#[derive(Clone, Copy, defmt::Format)]
pub struct Early {
    pub cause: Cause,
    pub csr: u32,
    pub crumb: Option<Crumb>,
    pub optr: u32,
}

pub fn early() -> Early {
    // 1. Burn gate off: GPIOA clock on, PA15 output high, push-pull.
    pac::RCC.ahb2enr().modify(|w| w.set_gpioaen(true));
    pac::GPIOA.bsrr().write(|w| w.set_bs(15, true));
    pac::GPIOA.moder().modify(|w| w.set_moder(15, pac::gpio::vals::Moder::OUTPUT));

    // 2. The IWDG's long timeout.
    crate::watchdog::configure_early();

    // 3. Reset flags.
    let csr_value = pac::RCC.csr().read().0;
    pac::RCC.csr().modify(|w| w.set_rmvf(true));
    let cause = Cause::from_csr(csr_value);

    // 4. The crumb. The backup registers need the RTC APB clock and write
    // access to the backup domain. The warning stage's RTC countdown, which
    // runs through a system reset, is stopped until the monitor arms it.
    pac::RCC.apb1enr1().modify(|w| w.set_rtcapben(true));
    pac::PWR.cr1().modify(|w| w.set_dbp(true));
    crate::watchdog::disarm_early();
    let crumb = crate::crumb::read();

    Early {
        cause,
        csr: csr_value,
        crumb,
        optr: pac::FLASH.optr().read().0,
    }
}

/// After Embassy's clock setup, which may have reset the backup domain and
/// the TAMP with it: no tamper event may erase the backup registers that
/// hold the crumb. TAMP_CR1 resets to 0xFFFF0000, every internal tamper
/// enabled, and an internal tamper erases the backup registers unless its
/// ITAMPxNOER bit says otherwise (RM0461 31.6.1 and 31.6.2). All go off,
/// and any pending tamper flag is cleared.
pub fn after_init() {
    pac::TAMP.cr1().write_value(pac::tamp::regs::Cr1(0));
    pac::TAMP.scr().write_value(pac::tamp::regs::Scr(0xFFFF_FFFF));
}

/// Embassy's configuration: MSI at 48 MHz for the core; HSI16 for the UART
/// kernel clocks (started here explicitly: the earlier Wio-E5 firmware hung
/// on a UART whose HSI16 kernel clock was selected but never turned on);
/// the LSI for the RTC and for LPTIM1, which is Embassy's time driver and
/// the only timer that runs in Stop2.
pub fn config() -> embassy_stm32::Config {
    let mut c = embassy_stm32::Config::default();
    c.rcc.msi = Some(MSIRange::RANGE48M);
    c.rcc.sys = Sysclk::MSI;
    c.rcc.hsi = true;
    c.rcc.ls = LsConfig::default_lsi();
    c.rcc.mux.lptim1sel = rcc::mux::Lptimsel::LSI;
    c.rcc.mux.usart2sel = rcc::mux::Usart2sel::HSI;
    c.rcc.mux.lpuart1sel = rcc::mux::Lpuart1sel::HSI;
    c.rcc.mux.i2c1sel = rcc::mux::I2c1sel::HSI;
    c.rcc.mux.adcsel = rcc::mux::Adcsel::HSI;
    // Debug in Stop costs about 1 mA; the flight build turns it off. The
    // bench build also never enters Stop (main holds a wake guard).
    c.enable_debug_during_sleep = cfg!(feature = "debug-sleep");
    c
}

/// Read the crumb words straight from the registers, for `crumb::read`.
pub fn read_backup_words() -> [u32; WORDS] {
    let mut w = [0u32; WORDS];
    for (i, word) in w.iter_mut().enumerate() {
        *word = pac::TAMP.bkpr(i).read().bkp();
    }
    w
}

/// Bits from RCC_CSR worth printing beside the cause.
pub fn csr_flags(v: u32) -> u32 {
    v & (csr::LPWRRSTF
        | csr::WWDGRSTF
        | csr::IWDGRSTF
        | csr::SFTRSTF
        | csr::BORRSTF
        | csr::PINRSTF
        | csr::OBLRSTF
        | csr::RFILARSTF)
}
