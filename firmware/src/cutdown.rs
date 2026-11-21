//! The burn gate, the burn task, and the command check (policy:
//! `boyant_proto::cutdown` and `boyant_proto::command`).
//!
//! PA15 drives the burn FET's gate: high is off, and the 100k pull-up holds
//! it off through a reset. The gate is only ever turned on here, by a
//! `Decision::Burn` the policy made, for a bounded time, with the crumb
//! written first.
//!
//! The CMAC runs on RustCrypto's software AES, the code the host tests
//! check against RFC 4493, rather than the AES peripheral, whose key and
//! word order only the bench could confirm (notes/radio.md, Commands).

use aes::cipher::{BlockEncrypt, KeyInit};
use boyant_proto::cmac::BlockCipher;
use boyant_proto::command::{Command, Refusal};
use boyant_proto::crumb::FLAG_BURNING;
use boyant_proto::cutdown::{BURN_MAX_MS, Decision};
use boyant_proto::evlog::{Event, Kind};
use boyant_proto::health::Fault;
use boyant_proto::supervise::{Phase, Task};
use embassy_stm32::pac;
use embassy_time::Timer;

use crate::monitor::{beat, beat_wait};
use crate::shared::{self, BURN_DONE, BURN_JOB};

/// Gate off: PA15 high. Callable from the panic handler.
pub fn gate_off() {
    pac::GPIOA.bsrr().write(|w| w.set_bs(15, true));
}

fn gate_on() {
    pac::GPIOA.bsrr().write(|w| w.set_br(15, true));
}

struct SoftAes(aes::Aes128);

impl BlockCipher for SoftAes {
    type Error = core::convert::Infallible;
    fn encrypt_block(&mut self, block: &mut [u8; 16]) -> Result<(), Self::Error> {
        self.0.encrypt_block(block.into());
        Ok(())
    }
}

/// Check a received frame and file it if it is a valid command for this
/// board. Frames that are not commands, or are for another board, are
/// ignored; a bad tag or a replay counts as a refused command.
pub fn check_frame(frame: &[u8]) {
    let (key, serial, last) = shared::with(|s| (s.key, s.cfg.serial, s.last_counter));
    let Some(key) = key else {
        return;
    };
    let mut aes = SoftAes(aes::Aes128::new(&key.key.into()));
    match Command::verify(frame, serial, last, &mut aes) {
        Ok(cmd) => {
            // Filed first: a command its queue has no room for is refused
            // with its counter unspent, so the ground can send it again.
            if shared::file_command(cmd.kind, cmd.counter) {
                shared::with(|s| s.last_counter = s.last_counter.max(cmd.counter));
                crate::log::post(Event::new(Kind::Note, 2, [cmd.counter, 0, 0, 0]).with_text("command accepted"));
            } else {
                shared::fault_detail(Fault::CommandRefused, 5);
            }
        }
        Err(Refusal::NotACommand | Refusal::NotForUs) => {}
        Err(r) => {
            let detail = match r {
                Refusal::BadTag => 1,
                Refusal::Replayed => 2,
                Refusal::Unknown => 3,
                _ => 4,
            };
            shared::fault_detail(Fault::CommandRefused, detail);
        }
    }
}

/// Busy-wait `ms` milliseconds on the core clock (MSI, 48 MHz), not on
/// Embassy's time: the burn's length must not depend on the LSE, whose
/// failure would freeze every Embassy timer with the gate on.
fn spin_ms(ms: u32) {
    for _ in 0..ms {
        cortex_m::asm::delay(48_000);
    }
}

#[embassy_executor::task]
pub async fn cutdown_task() {
    loop {
        let (id, d) = shared::next_job(Task::Cutdown, &BURN_JOB).await;
        let Decision::Burn { ms, rule, attempt } = d else {
            BURN_DONE.signal((id, ()));
            continue;
        };
        let ms = ms.min(BURN_MAX_MS);
        beat(Task::Cutdown, Phase::Command);
        // The count and the flag go into the crumb before the gate turns
        // on: a burn that browns the board out still counts, and the next
        // boot knows not to resume it.
        crate::crumb::update(|c| {
            c.burn_attempts = attempt;
            c.flags |= FLAG_BURNING;
        });
        shared::with(|s| s.burn_attempts = attempt);
        let before = crate::battery::read_mv().await;
        crate::log::post(Event::new(
            Kind::Cutdown,
            boyant_proto::cutdown::Event::Burn as u16,
            [u32::from(attempt), rule as u32, u32::from(ms), u32::from(before.unwrap_or(0))],
        ));
        beat_wait(Task::Cutdown, Phase::Burn, u32::from(ms));
        // The burn holds the executor: nothing else should draw from the
        // cell meanwhile anyway, and its length is counted in core cycles.
        gate_on();
        spin_ms(u32::from(ms) / 2);
        // The rail under load, halfway through.
        let during = crate::battery::read_mv_now();
        spin_ms(u32::from(ms) - u32::from(ms) / 2);
        gate_off();
        crate::crumb::update(|c| c.flags &= !FLAG_BURNING);
        crate::log::post(Event::new(
            Kind::Cutdown,
            boyant_proto::cutdown::Event::BurnDone as u16,
            [u32::from(attempt), u32::from(during.unwrap_or(0)), 0, 0],
        ));
        BURN_DONE.signal((id, ()));
        Timer::after_millis(1).await;
    }
}
