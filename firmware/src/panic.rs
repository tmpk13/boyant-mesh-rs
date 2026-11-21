//! The panic handler and the fault handlers: the burn gate off, write down
//! where, reset.
//!
//! Interrupts go off first, so nothing else runs on top of a broken state;
//! the crumb gets the reason, the line and the end of the file path; the
//! board resets. The next boot writes it into the event log, so a panic in
//! the air reads back on the ground as a file and a line. A HardFault or an
//! interrupt with no handler does the same, with the faulting PC or the
//! interrupt number in place of the line: cortex-m-rt's defaults loop
//! forever, which would leave the burn gate as it was until the IWDG.

use boyant_proto::crumb::Reason;

#[panic_handler]
fn panic(info: &core::panic::PanicInfo) -> ! {
    cortex_m::interrupt::disable();
    // The burn gate off, whatever was going on: the reset would do it too,
    // through the pull-up, but not before the crumb is written.
    crate::cutdown::gate_off();
    crate::crumb::update(|c| {
        c.reason = Reason::Panic;
        if let Some(loc) = info.location() {
            c.panic_line = loc.line();
            c.set_panic_file(loc.file());
        }
        c.flags &= !boyant_proto::crumb::FLAG_BURNING;
    });
    if let Some(loc) = info.location() {
        defmt::error!("panic at {}:{}", loc.file(), loc.line());
    }
    cortex_m::peripheral::SCB::sys_reset()
}

/// The gate off, the crumb written, the board reset.
fn fault_reset(word: u32, what: &str) -> ! {
    cortex_m::interrupt::disable();
    crate::cutdown::gate_off();
    crate::crumb::update(|c| {
        c.reason = Reason::Fault;
        c.panic_line = word;
        c.set_panic_file(what);
        c.flags &= !boyant_proto::crumb::FLAG_BURNING;
    });
    cortex_m::peripheral::SCB::sys_reset()
}

#[cortex_m_rt::exception]
unsafe fn HardFault(ef: &cortex_m_rt::ExceptionFrame) -> ! {
    fault_reset(ef.pc(), "hardfault")
}

#[cortex_m_rt::exception]
unsafe fn DefaultHandler(irqn: i16) {
    fault_reset(irqn as u32, "unhandled irq")
}
