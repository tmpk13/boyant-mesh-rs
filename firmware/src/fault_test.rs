//! Phase 1's exit test (`--features fault-test`, `mise run fault-test`):
//! the board stops on purpose a minute after each boot, one way per boot
//! in turn, so the bench can check that each resets the board and that
//! `mise run log` names what stopped.
//!
//! - boot count 1 mod 3: the cutdown task stops beating (an await that
//!   never ends): the monitor names "cutdown", phase "command";
//! - 2 mod 3: a task spins without yielding, holding the executor: the
//!   monitor cannot run, and the RTC warning stage writes the crumb;
//! - 0 mod 3: a panic, written down with its file and line.
//!
//! The burn gate is never touched.

use boyant_proto::supervise::{Phase, Task};
use embassy_time::Timer;

use crate::monitor::{beat, beat_wait};

#[embassy_executor::task]
pub async fn fault_test(boots: u32) {
    beat_wait(Task::Cutdown, Phase::Wait, 70_000);
    Timer::after_secs(60).await;
    match boots % 3 {
        1 => {
            defmt::warn!("fault test: the cutdown task stops beating");
            beat(Task::Cutdown, Phase::Command);
            core::future::pending::<()>().await;
        }
        2 => {
            defmt::warn!("fault test: spinning, the executor is held");
            loop {
                cortex_m::asm::nop();
            }
        }
        _ => {
            defmt::warn!("fault test: panic");
            #[allow(clippy::panic)]
            {
                panic!("fault test");
            }
        }
    }
}
