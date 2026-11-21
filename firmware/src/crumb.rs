//! The crumb in the TAMP backup registers (format: `boyant_proto::crumb`).
//!
//! A RAM copy is the working state; every change writes all 20 registers,
//! inside a critical section, so the panic handler and the watchdog's
//! warning interrupt can update it from anywhere. The copy is a `Cell` of a
//! `Copy` type: no borrow to fail in a panic that interrupted an update.

use core::cell::Cell;

use boyant_proto::crumb::{Crumb, WORDS};
use embassy_stm32::pac;
use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;

static CRUMB: Mutex<CriticalSectionRawMutex, Cell<Crumb>> = Mutex::new(Cell::new(Crumb {
    boots: 0,
    mode: 0,
    reason: boyant_proto::crumb::Reason::Snapshot,
    burn_attempts: 0,
    task: 0,
    phase: 0,
    detail: 0,
    uptime_s: 0,
    tasks: [boyant_proto::crumb::TaskSnap {
        phase: boyant_proto::supervise::Phase::Boot,
        late_ds: 0,
    }; boyant_proto::supervise::Task::COUNT],
    panic_line: 0,
    panic_file: [0; 16],
    utc_s: 0,
    flags: 0,
}));

/// The crumb the last boot left, if the registers hold one.
pub fn read() -> Option<Crumb> {
    Crumb::decode(&crate::board::read_backup_words())
}

fn write_out(c: &Crumb) {
    // The backup domain is write-protected until DBP is set; the boot sets
    // it and nothing clears it, but a register write is cheap insurance.
    pac::PWR.cr1().modify(|w| w.set_dbp(true));
    let words: [u32; WORDS] = c.encode();
    for (i, w) in words.iter().enumerate() {
        pac::TAMP.bkpr(i).write(|r| r.set_bkp(*w));
    }
}

/// Start this boot's crumb and write it out before any task runs.
pub fn init(c: Crumb) {
    critical_section::with(|cs| {
        CRUMB.borrow(cs).set(c);
        write_out(&c);
    });
}

/// Change the crumb and write it out.
pub fn update(f: impl FnOnce(&mut Crumb)) {
    critical_section::with(|cs| {
        let cell = CRUMB.borrow(cs);
        let mut c = cell.get();
        f(&mut c);
        cell.set(c);
        write_out(&c);
    });
}
