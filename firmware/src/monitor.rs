//! Heartbeats and the monitor (policy: `boyant_proto::supervise`).
//!
//! A heartbeat is two relaxed atomic stores: the phase and the deadline of
//! the next beat. The monitor wakes every `MONITOR_PERIOD_MS`, reads them,
//! and asks the policy. Every task in bound: feed the IWDG, re-arm the
//! warning stage, rewrite the crumb's snapshot, write a few queued log
//! records. A task past its bound: the crumb first (no lock, a few register
//! writes), then the log record, then the reset. If writing the record
//! hangs, the IWDG it stopped feeding resets the board with the crumb
//! already written.

use core::sync::atomic::{AtomicU32, AtomicU8, Ordering};

use boyant_proto::crumb::{Crumb, Reason, TaskSnap};
use boyant_proto::evlog::{Event, Kind};
use boyant_proto::supervise::{
    Beat, Phase, Supervisor, Task, Verdict, MONITOR_PERIOD_MS, due, due_after_wait,
};
use embassy_time::{Instant, Timer};

use crate::log::{LogRing, PER_PERIOD};

static PHASE: [AtomicU8; Task::COUNT] = [const { AtomicU8::new(0) }; Task::COUNT];
static DUE: [AtomicU32; Task::COUNT] = [const { AtomicU32::new(0) }; Task::COUNT];

/// Milliseconds since boot, wrapping at 49.7 days, as the policy counts.
pub fn now_ms() -> u32 {
    Instant::now().as_millis() as u32
}

pub fn uptime_s() -> u32 {
    Instant::now().as_secs() as u32
}

/// Every task alive as of now, in the boot phase.
pub fn start() {
    let now = now_ms();
    for t in Task::ALL {
        PHASE[t.index()].store(Phase::Boot.as_wire(), Ordering::Relaxed);
        DUE[t.index()].store(due(now, Phase::Boot), Ordering::Relaxed);
    }
}

/// `task` is alive, in `phase`, bounded by the phase's own bound.
pub fn beat(task: Task, phase: Phase) {
    DUE[task.index()].store(due(now_ms(), phase), Ordering::Relaxed);
    PHASE[task.index()].store(phase.as_wire(), Ordering::Relaxed);
}

/// `task` is alive and about to wait up to `wait_ms` in `phase`.
pub fn beat_wait(task: Task, phase: Phase, wait_ms: u32) {
    DUE[task.index()].store(due_after_wait(now_ms(), wait_ms), Ordering::Relaxed);
    PHASE[task.index()].store(phase.as_wire(), Ordering::Relaxed);
}

/// The heartbeats as the policy reads them.
pub fn snapshot() -> Supervisor {
    let mut beats = [Beat {
        phase: Phase::Boot,
        due_ms: 0,
    }; Task::COUNT];
    for (i, b) in beats.iter_mut().enumerate() {
        b.phase = Phase::from_wire(PHASE[i].load(Ordering::Relaxed)).unwrap_or_default();
        b.due_ms = DUE[i].load(Ordering::Relaxed);
    }
    Supervisor::from_beats(beats)
}

/// Copy the heartbeats into the crumb.
pub fn fill_tasks(c: &mut Crumb, sup: &Supervisor, now: u32) {
    for (i, b) in sup.beats().iter().enumerate() {
        let late_ms = now.wrapping_sub(b.due_ms) as i32;
        c.tasks[i] = TaskSnap {
            phase: b.phase,
            late_ds: late_ms / 100,
        };
    }
    c.uptime_s = uptime_s();
}

#[embassy_executor::task]
pub async fn monitor(mut ring: LogRing) {
    let mut rtc_ok = crate::watchdog::start_warning();
    if !rtc_ok {
        crate::shared::fault_detail(boyant_proto::health::Fault::Rtc, 0x10);
    }
    loop {
        Timer::after_millis(u64::from(MONITOR_PERIOD_MS)).await;
        let now = now_ms();
        let sup = snapshot();
        match sup.check(now) {
            Verdict::Alive => {
                // A countdown the RTC did not take is a warning stage that
                // may fire on a healthy board, or not at all: count it once.
                let armed = crate::watchdog::feed_and_rearm();
                if armed != rtc_ok {
                    rtc_ok = armed;
                    if !armed {
                        crate::shared::fault_detail(boyant_proto::health::Fault::Rtc, 0x11);
                    }
                }
                // The snapshot keeps a reason written for a reset that is on
                // its way (a commanded one): only a plain snapshot is
                // refreshed.
                crate::crumb::update(|c| fill_tasks(c, &sup, now));
                ring.drain(uptime_s(), PER_PERIOD);
            }
            Verdict::Stalled(st) => {
                defmt::error!("stall: {} in {} ({} ms over)", st.task, st.phase, st.overdue_ms);
                crate::crumb::update(|c| {
                    c.reason = Reason::Stall;
                    c.task = st.task.as_wire();
                    c.phase = st.phase.as_wire();
                    c.detail = (st.overdue_ms / 1_000).min(u32::from(u16::MAX)) as u16;
                    fill_tasks(c, &sup, now);
                });
                let e = Event::new(
                    Kind::Stall,
                    u16::from(st.task.as_wire()),
                    [u32::from(st.phase.as_wire()), st.overdue_ms / 1_000, 0, 0],
                )
                .with_text(st.phase.as_str());
                // Best effort: the crumb already holds it for the next boot.
                let _ = ring.append(e, uptime_s());
                cortex_m::peripheral::SCB::sys_reset();
            }
        }
    }
}
