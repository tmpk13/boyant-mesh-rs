//! The board before Embassy: what has to happen in the first milliseconds,
//! and the clock tree.
//!
//! `early` runs before `embassy_stm32::init`, on the 4 MHz MSI the chip
//! resets to, touching registers directly:
//!
//! 1. The burn gate (PA15) is driven high, FET off. The 100k pull-up holds
//!    it off through the reset; from here the pin does.
//! 2. The IWDG, which the option bytes start in hardware at reset with a
//!    timeout of about half a second, gets its long timeout.
//! 3. The reset flags are read and cleared.
//! 4. The crumb is read from the backup registers: Embassy's clock setup
//!    resets the backup domain when the RTC clock it is given differs from
//!    the one running, and that would erase it.
//! 5. The LSE is started and given three seconds. Embassy waits for it
//!    without a bound, so a crystal that never starts would hang the boot;
//!    here a dead crystal is a logged fault and the LSI takes over.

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
    pub lse: bool,
    pub optr: u32,
}

/// Busy-wait cycles at the reset clock (4 MHz MSI): one millisecond.
const MS_AT_4MHZ: u32 = 4_000;

/// How long the LSE gets to start: DS13105's LSE oscillator
/// characteristics give tSU(LSE) as 2 s typical, with no maximum, so half
/// as long again.
const LSE_START_MS: u32 = 3_000;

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
    // access to the backup domain.
    pac::RCC.apb1enr1().modify(|w| w.set_rtcapben(true));
    pac::PWR.cr1().modify(|w| w.set_dbp(true));
    let crumb = crate::crumb::read();

    // 5. The LSE, bounded.
    let lse = start_lse();

    Early {
        cause,
        csr: csr_value,
        crumb,
        lse,
        optr: pac::FLASH.optr().read().0,
    }
}

fn start_lse() -> bool {
    let bdcr = pac::RCC.bdcr();
    if bdcr.read().lserdy() {
        return true;
    }
    bdcr.modify(|w| {
        w.set_lsedrv(pac::rcc::vals::Lsedrv::MEDIUM_HIGH);
        w.set_lseon(true);
    });
    for ms in 0..LSE_START_MS {
        if bdcr.read().lserdy() {
            return true;
        }
        if ms % 500 == 0 {
            crate::watchdog::feed();
        }
        cortex_m::asm::delay(MS_AT_4MHZ);
    }
    // Leave it off: a half-started oscillator draws current and gives no
    // clock.
    bdcr.modify(|w| w.set_lseon(false));
    false
}

/// Embassy's configuration: MSI at 48 MHz for the core; HSI16 for the UART
/// kernel clocks (started here explicitly: the earlier Wio-E5 firmware hung
/// on a UART whose HSI16 kernel clock was selected but never turned on);
/// the LSE, or the LSI without it, for the RTC and LPTIM1, which is
/// Embassy's time driver and the only timer that runs in Stop2.
pub fn config(e: &Early) -> embassy_stm32::Config {
    let mut c = embassy_stm32::Config::default();
    c.rcc.msi = Some(MSIRange::RANGE48M);
    c.rcc.sys = Sysclk::MSI;
    c.rcc.hsi = true;
    c.rcc.ls = if e.lse {
        let mut ls = LsConfig::default_lse();
        if let Some(lse) = ls.lse.as_mut() {
            // LPTIM1 runs on it, not only the RTC.
            lse.peripherals_clocked = true;
        }
        ls
    } else {
        LsConfig::default_lsi()
    };
    c.rcc.mux.lptim1sel = if e.lse {
        rcc::mux::Lptimsel::LSE
    } else {
        rcc::mux::Lptimsel::LSI
    };
    c.rcc.mux.usart2sel = rcc::mux::Usart2sel::HSI;
    c.rcc.mux.lpuart1sel = rcc::mux::Lpuart1sel::HSI;
    c.rcc.mux.i2c1sel = rcc::mux::I2c1sel::HSI;
    c.rcc.mux.adcsel = rcc::mux::Adcsel::HSI;
    // Debug in Stop2 costs about 1 mA; the flight build turns it off.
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
