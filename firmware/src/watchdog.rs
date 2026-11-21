//! The IWDG and its warning stage.
//!
//! The option bytes start the IWDG in hardware at reset (IWDG_SW = 0), so
//! nothing between the reset and this firmware's own start runs unwatched;
//! `configure_early` stretches its timeout to the longest the 12-bit reload
//! allows (notes/reliability.md, Watchdog). Only the monitor feeds it, and only while
//! every task is inside its bound.
//!
//! RM0461 gives this IWDG no early-warning interrupt, so the warning stage
//! is the RTC wakeup timer, re-armed with every feed to fire
//! `WARNING_AFTER_MS` later: before the IWDG at its fastest. It runs in
//! Stop2 like the IWDG. When it fires, the monitor has stopped feeding:
//! the interrupt writes the crumb from the heartbeats and resets the board
//! itself. With interrupts masked it cannot run, and the IWDG's reset
//! still comes, with the monitor's last snapshot in the crumb.

use boyant_proto::crumb::Reason;
use boyant_proto::supervise::WARNING_AFTER_MS;
use embassy_stm32::interrupt;
use embassy_stm32::interrupt::InterruptExt;
use embassy_stm32::pac;

const KEY_ENABLE: u16 = 0x5555;
const KEY_RELOAD: u16 = 0xAAAA;
const KEY_START: u16 = 0xCCCC;

fn key(k: u16) {
    pac::IWDG.kr().write(|w| w.set_key(pac::iwdg::vals::Key::from_bits(k)));
}

/// Prescaler 256 and the full 12-bit reload: 30.8 to 35.5 s over the LSI's
/// range (DS13105 table 58).
pub fn configure_early() {
    key(KEY_ENABLE);
    pac::IWDG.pr().write(|w| w.set_pr(pac::iwdg::vals::Pr::DIVIDE_BY256));
    pac::IWDG.rlr().write(|w| w.set_rl(0x0FFF));
    // The prescaler and reload take a few LSI cycles to land; bounded.
    for _ in 0..100_000 {
        if pac::IWDG.sr().read().0 & 0b111 == 0 {
            break;
        }
    }
    key(KEY_START);
    feed();
}

/// Reload the IWDG.
pub fn feed() {
    key(KEY_RELOAD);
}

/// Stop a countdown the previous boot left running: the RTC runs through a
/// system reset, and its wakeup timer with it. Called before Embassy, with
/// the backup domain writable.
pub fn disarm_early() {
    let rtc = pac::RTC;
    rtc.wpr().write_value(pac::rtc::regs::Wpr(0xCA));
    rtc.wpr().write_value(pac::rtc::regs::Wpr(0x53));
    rtc.cr().modify(|w| {
        w.set_wute(false);
        w.set_wutie(false);
    });
    rtc.scr().write(|w| w.set_cwutf(pac::rtc::vals::Calrf::CLEAR));
    rtc.wpr().write_value(pac::rtc::regs::Wpr(0xFF));
}

/// Start the warning stage: the RTC wakeup timer on the 1 Hz ck_spre clock,
/// with its interrupt on EXTI direct line 20 (RM0461 section 14.3.1,
/// table 81) at the highest priority. Returns whether the timer took its
/// settings.
pub fn start_warning() -> bool {
    pac::EXTI.imr(0).modify(|w| w.set_line(20, true));
    let ok = arm_warning();
    let irq = interrupt::RTC_WKUP;
    irq.set_priority(interrupt::Priority::P0);
    // SAFETY: the handler below is defined and touches only registers and
    // the crumb, under a critical section.
    unsafe { irq.enable() };
    ok
}

/// Feed the IWDG and push the warning stage out again. Returns whether the
/// RTC took the new countdown.
pub fn feed_and_rearm() -> bool {
    feed();
    arm_warning()
}

/// Restart the wakeup countdown. RM0461 section 30.3.9: with WUTE cleared,
/// WUTWF says WUTR and WUCKSEL can be written, up to one ck_apre and one
/// RTCCLK cycle later - about 4 ms with the reset prescalers. The wait is
/// bounded at 10 ms on the core clock; the settings go in while the timer
/// is stopped and the enable in a write of its own; both are read back.
fn arm_warning() -> bool {
    let rtc = pac::RTC;
    let seconds = (WARNING_AFTER_MS / 1_000).saturating_sub(1) as u16;
    rtc.wpr().write_value(pac::rtc::regs::Wpr(0xCA));
    rtc.wpr().write_value(pac::rtc::regs::Wpr(0x53));
    rtc.cr().modify(|w| {
        w.set_wute(false);
        w.set_wutie(false);
    });
    let mut writable = false;
    for _ in 0..1_000 {
        if rtc.icsr().read().wutwf() {
            writable = true;
            break;
        }
        // 10 us at 48 MHz.
        cortex_m::asm::delay(480);
    }
    if writable {
        rtc.wutr().write(|w| w.set_wut(seconds));
        rtc.cr().modify(|w| w.set_wucksel(pac::rtc::vals::Wucksel::CLOCK_SPARE));
    }
    rtc.scr().write(|w| w.set_cwutf(pac::rtc::vals::Calrf::CLEAR));
    rtc.cr().modify(|w| {
        w.set_wute(true);
        w.set_wutie(true);
    });
    rtc.wpr().write_value(pac::rtc::regs::Wpr(0xFF));
    writable
        && rtc.wutr().read().wut() == seconds
        && rtc.cr().read().wucksel() == pac::rtc::vals::Wucksel::CLOCK_SPARE
}

#[allow(non_snake_case)]
#[interrupt]
fn RTC_WKUP() {
    // The monitor has not fed the watchdog for the warning time: it is
    // stopped, or something keeps it from running. Write down the oldest
    // heartbeat and reset before the IWDG does it with less to go on.
    crate::cutdown::gate_off();
    critical_section::with(|_| {
        let sup = crate::monitor::snapshot();
        let now = crate::monitor::now_ms();
        let (task, phase, late) = sup.oldest(now);
        crate::crumb::update(|c| {
            c.reason = Reason::Warning;
            c.task = task.as_wire();
            c.phase = phase.as_wire();
            c.detail = (late.max(0) as u32 / 1_000).min(u16::MAX as u32) as u16;
            crate::monitor::fill_tasks(c, &sup, now);
        });
    });
    cortex_m::peripheral::SCB::sys_reset();
}
