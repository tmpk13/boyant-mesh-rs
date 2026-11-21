//! The ground role (`--features ground`): a second board that stays on the
//! mesh, prints what it hears on `DBG_TX`, and sends what the operator
//! hands it - phase 8's ground side for the mesh.
//!
//! It runs mesh slots back to back instead of the flight schedule; the
//! GNSS, the sensors, the downlink and the cutdown stay idle. A command
//! goes up through a 256-byte mailbox at the top of RAM (`memory.x`, the
//! MAILBOX region): `mise run uplink` writes a flag byte and a signed frame
//! there over SWD, and the next slot sends it as a mesh broadcast.

use boyant_proto::command::FRAME_LEN;
use boyant_proto::supervise::{Phase, Task};

use crate::monitor::{beat, beat_wait};
use crate::shared::{self, MESH_DONE, MESH_JOB};

/// The flag `mise run uplink` writes before the frame.
pub const MAILBOX_FULL: u8 = 0xA5;

/// The MAILBOX region of `memory.x`: the 256 bytes above the stack, which
/// the linker gives nothing.
const MAILBOX: usize = 0x2000_FF00;

/// A frame the operator left, if any; the mailbox is emptied.
fn take_mailbox() -> Option<[u8; FRAME_LEN]> {
    // SAFETY: MAILBOX is RAM no Rust object occupies (memory.x ends RAM
    // below it); the debugger writes it, and this is the only code that
    // reads or clears it. Volatile, since the writer is outside the
    // program.
    unsafe {
        let base = MAILBOX as *mut u8;
        if core::ptr::read_volatile(base) != MAILBOX_FULL {
            return None;
        }
        let mut frame = [0u8; FRAME_LEN];
        for (i, b) in frame.iter_mut().enumerate() {
            *b = core::ptr::read_volatile(base.add(1 + i));
        }
        core::ptr::write_volatile(base, 0);
        Some(frame)
    }
}

#[embassy_executor::task]
pub async fn ground_task() {
    loop {
        beat(Task::Scheduler, Phase::Plan);
        if let Some(frame) = take_mailbox() {
            shared::with(|s| s.uplink = Some(frame));
            crate::status::line(format_args!("uplink queued")).await;
        }
        let listen = shared::with(|s| s.cfg.mesh_listen_ms).max(1_000);
        let id = shared::new_job_id();
        MESH_JOB.signal((id, listen));
        beat_wait(Task::Scheduler, Phase::Wait, u32::from(listen) + 15_000);
        let deadline = embassy_time::Instant::now() + embassy_time::Duration::from_millis(u64::from(listen) + 15_000);
        loop {
            let left = deadline.saturating_duration_since(embassy_time::Instant::now());
            match embassy_time::with_timeout(left, MESH_DONE.wait()).await {
                Ok((got, ())) if got == id => break,
                Ok(_) => continue,
                Err(_) => break,
            }
        }
    }
}
