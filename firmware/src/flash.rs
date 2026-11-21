//! Flash erase, program and an ECC-checked read, for the log ring and the
//! two-copy stores.
//!
//! The STM32WL programs 64-bit double words, each with 8 ECC bits (RM0461
//! section 3.3.3). A power cut mid-program can leave a double word whose
//! ECC no longer matches; reading it sets ECCD in FLASH_ECCR and raises the
//! NMI (RM0461 section 3.8.6). The NMI handler here clears ECCD and records
//! that it happened; `read` checks the record after each read and reports
//! the range as torn. Without it, one torn log record is a boot loop.
//!
//! Every wait on BSY is bounded: a page erase is 22 ms typical, 24.5 ms at
//! most, a double word 82 to 91 us (DS13105 table 60).

use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};

use boyant_proto::flashmap::{DOUBLE_WORD, FLASH_BASE, PAGE_LEN};
use embassy_stm32::pac;

#[derive(Clone, Copy, Debug, PartialEq, Eq, defmt::Format)]
pub enum FlashError {
    /// BSY never cleared within the bound.
    Busy,
    /// The status register reported an error; its bits.
    Status(u32),
    /// A double word in the range failed its ECC.
    Ecc(u32),
    /// An address or length the hardware cannot program.
    Alignment,
}

static ECC_SEEN: AtomicBool = AtomicBool::new(false);
static ECC_ADDR: AtomicU32 = AtomicU32::new(0);

/// The NMI: on this board only the flash's ECC double error raises it.
#[cortex_m_rt::exception]
#[allow(non_snake_case)]
unsafe fn NonMaskableInt() {
    let eccr = pac::FLASH.eccr().read();
    if eccr.eccd() {
        ECC_ADDR.store(eccr.addr_ecc(), Ordering::Relaxed);
        ECC_SEEN.store(true, Ordering::Relaxed);
        // Writing 1 clears it; until then the NMI would fire again.
        pac::FLASH.eccr().modify(|w| w.set_eccd(true));
    }
}

/// Error bits of FLASH_SR (RM0461 section 3.8.4): OPERR, PROGERR, WRPERR,
/// PGAERR, SIZERR, PGSERR, MISSERR, FASTERR, RDERR, OPTVERR.
const SR_ERRORS: u32 = 0x0000_C3FA;

/// About 100 ms at 48 MHz; four times the longest erase.
const BUSY_BOUND: u32 = 1_000_000;

fn wait_idle() -> Result<(), FlashError> {
    for _ in 0..BUSY_BOUND {
        let sr = pac::FLASH.sr().read();
        // PESD: a program or erase is suspended (the other core's, on a
        // dual-core part); nothing may start until it clears (RM0461 3.3.6).
        if !sr.bsy() && !sr.cfgbsy() && !sr.pesd() {
            let errors = sr.0 & SR_ERRORS;
            if errors != 0 {
                pac::FLASH.sr().write_value(pac::flash::regs::Sr(errors));
                return Err(FlashError::Status(errors));
            }
            return Ok(());
        }
    }
    Err(FlashError::Busy)
}

fn unlock() {
    if pac::FLASH.cr().read().lock() {
        pac::FLASH.keyr().write_value(0x4567_0123);
        pac::FLASH.keyr().write_value(0xCDEF_89AB);
    }
}

fn lock() {
    pac::FLASH.cr().modify(|w| w.set_lock(true));
}

fn clear_errors() {
    pac::FLASH.sr().write_value(pac::flash::regs::Sr(SR_ERRORS | 1));
}

/// Erase one 2 KB page.
pub fn erase_page(page: u32) -> Result<(), FlashError> {
    critical_section::with(|_| {
        unlock();
        let r = (|| {
            wait_idle()?;
            clear_errors();
            pac::FLASH.cr().modify(|w| {
                w.set_per(true);
                w.set_pnb(page as u8);
            });
            pac::FLASH.cr().modify(|w| w.set_strt(true));
            let r = wait_idle();
            pac::FLASH.cr().modify(|w| w.set_per(false));
            flush_data_cache();
            r
        })();
        lock();
        r
    })
}

/// Reset the flash data cache after an erase, as ST's HAL does: lines it
/// holds from before the erase would read back stale (RM0461 3.3.5).
fn flush_data_cache() {
    let acr = pac::FLASH.acr();
    if acr.read().dcen() {
        acr.modify(|w| w.set_dcen(false));
        acr.modify(|w| w.set_dcrst(true));
        acr.modify(|w| w.set_dcrst(false));
        acr.modify(|w| w.set_dcen(true));
    }
}

/// Program `data` at `addr`, a double word at a time. `addr` must be
/// double-word aligned and `data` a whole number of double words, each
/// still erased.
pub fn program(addr: u32, data: &[u8]) -> Result<(), FlashError> {
    if !addr.is_multiple_of(DOUBLE_WORD as u32) || !data.len().is_multiple_of(DOUBLE_WORD) {
        return Err(FlashError::Alignment);
    }
    let (dws, _) = data.as_chunks::<DOUBLE_WORD>();
    for (i, dw) in dws.iter().enumerate() {
        let a = addr + (i * DOUBLE_WORD) as u32;
        critical_section::with(|_| {
            unlock();
            let r = (|| {
                wait_idle()?;
                clear_errors();
                pac::FLASH.cr().modify(|w| w.set_pg(true));
                let lo = u32::from_le_bytes([dw[0], dw[1], dw[2], dw[3]]);
                let hi = u32::from_le_bytes([dw[4], dw[5], dw[6], dw[7]]);
                // SAFETY: an aligned address inside the flash, written as
                // the programming sequence of RM0461 section 3.3.8 asks: the
                // lower word, then the upper one.
                unsafe {
                    core::ptr::write_volatile(a as *mut u32, lo);
                    core::ptr::write_volatile((a + 4) as *mut u32, hi);
                }
                let r = wait_idle();
                pac::FLASH.cr().modify(|w| w.set_pg(false));
                r
            })();
            lock();
            r
        })?;
    }
    Ok(())
}

/// Read `out.len()` bytes at `addr`. A double word that fails its ECC on
/// the way is reported as `Ecc` with its address, and `out` holds whatever
/// the bus returned.
pub fn read(addr: u32, out: &mut [u8]) -> Result<(), FlashError> {
    // A single-error flag left set keeps FLASH_ECCR from recording a later
    // error's address (RM0461 3.3.3): clear both flags first.
    pac::FLASH.eccr().modify(|w| {
        w.set_eccc(true);
        w.set_eccd(true);
    });
    ECC_SEEN.store(false, Ordering::Relaxed);
    for (i, b) in out.iter_mut().enumerate() {
        // SAFETY: the caller reads inside the flash, which is always mapped.
        *b = unsafe { core::ptr::read_volatile((addr as usize + i) as *const u8) };
    }
    if ECC_SEEN.swap(false, Ordering::Relaxed) {
        return Err(FlashError::Ecc(ECC_ADDR.load(Ordering::Relaxed)));
    }
    Ok(())
}

pub const fn page_addr(page: u32) -> u32 {
    FLASH_BASE + page * PAGE_LEN
}
