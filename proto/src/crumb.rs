//! The crumb: what the board was doing when it reset, kept where a reset
//! cannot erase it.
//!
//! It lives in the 20 TAMP backup registers (RM0461 sections 31.2 and 31.3):
//! kept through a system reset and a Standby wake, lost when the supply
//! collapses. SRAM is the wrong home, since a system reset erases it when
//! the SRAM_RST option bit is 0. The monitor rewrites the crumb every
//! period with the heartbeats, so even a reset nothing saw coming - the
//! IWDG with interrupts masked - leaves the last good snapshot. A stall, a
//! panic, the watchdog's warning stage and a commanded reset each write a
//! reason on top before they reset.
//!
//! ```text
//! word  field
//! 0     magic
//! 1     crc32 of words 2..19
//! 2     boots since the supply came up
//! 3     mode | reason << 8 | burn attempts << 16 | layout version << 24
//! 4     reason's task | phase << 8 | detail << 16
//! 5     uptime when written, seconds
//! 6-11  per task: phase | (deciseconds past its deadline, i24) << 8
//! 12    panic line
//! 13-16 panic file, the last 16 bytes of its path
//! 17    UTC when written, Unix seconds, 0 if unknown
//! 18    flags
//! 19    reserved, zero
//! ```

use crate::crc::crc32_words;
use crate::supervise::{Phase, Task};

/// Backup registers available (TAMP_BKP0R to TAMP_BKP19R).
pub const WORDS: usize = 20;

/// "crmb", little-endian.
pub const MAGIC: u32 = u32::from_le_bytes(*b"crmb");

/// Layout version; a crumb of another version reads as none.
pub const VERSION: u8 = 1;

/// Why the crumb was last written.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum Reason {
    /// The monitor's periodic snapshot: nobody meant to reset.
    #[default]
    Snapshot = 0,
    /// The monitor found a task past its bound.
    Stall = 1,
    /// The panic handler.
    Panic = 2,
    /// The watchdog's warning stage: the monitor itself stopped.
    Warning = 3,
    /// A reset that was asked for: a command, a config applied.
    Commanded = 4,
    /// A processor fault (HardFault, or an interrupt with no handler):
    /// `panic_line` holds the faulting PC, `panic_file` names the handler.
    Fault = 5,
}

impl Reason {
    pub const fn as_str(self) -> &'static str {
        match self {
            Reason::Snapshot => "snapshot",
            Reason::Stall => "stall",
            Reason::Panic => "panic",
            Reason::Warning => "watchdog warning",
            Reason::Commanded => "commanded",
            Reason::Fault => "fault",
        }
    }

    pub const fn from_wire(v: u8) -> Option<Self> {
        Some(match v {
            0 => Reason::Snapshot,
            1 => Reason::Stall,
            2 => Reason::Panic,
            3 => Reason::Warning,
            4 => Reason::Commanded,
            5 => Reason::Fault,
            _ => return None,
        })
    }
}

/// One task's heartbeat as the crumb keeps it.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct TaskSnap {
    pub phase: Phase,
    /// How far past its deadline the task was, in tenths of a second;
    /// negative while inside it. Clamped to 24 bits (19 days either way).
    pub late_ds: i32,
}

/// Flag: a burn was in progress when the crumb was written. The next boot
/// logs it and does not resume the burn.
pub const FLAG_BURNING: u32 = 1 << 0;
/// Flag: `utc_s` is set from a GNSS fix.
pub const FLAG_UTC: u32 = 1 << 1;
/// Flag: the geofence has held the balloon since it was last set, so a
/// fix outside it counts toward the rule after a reset too.
pub const FLAG_FENCE_SEEN: u32 = 1 << 2;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Crumb {
    /// Boots since the supply came up; the boot increments it.
    pub boots: u32,
    /// The flight mode, as `mode::Mode::as_wire`; carried across a reset.
    pub mode: u8,
    pub reason: Reason,
    /// Burns attempted this flight.
    pub burn_attempts: u8,
    /// For a stall or a warning: the task, its phase, and how far past its
    /// deadline it was in seconds.
    pub task: u8,
    pub phase: u8,
    pub detail: u16,
    pub uptime_s: u32,
    pub tasks: [TaskSnap; Task::COUNT],
    pub panic_line: u32,
    pub panic_file: [u8; 16],
    pub utc_s: u32,
    pub flags: u32,
}

const I24_MAX: i32 = (1 << 23) - 1;
const I24_MIN: i32 = -(1 << 23);

impl Crumb {
    /// Encode for the backup registers.
    pub fn encode(&self) -> [u32; WORDS] {
        let mut w = [0u32; WORDS];
        w[0] = MAGIC;
        w[2] = self.boots;
        w[3] = u32::from(self.mode)
            | u32::from(self.reason as u8) << 8
            | u32::from(self.burn_attempts) << 16
            | u32::from(VERSION) << 24;
        w[4] = u32::from(self.task) | u32::from(self.phase) << 8 | u32::from(self.detail) << 16;
        w[5] = self.uptime_s;
        for (i, t) in self.tasks.iter().enumerate() {
            let late = t.late_ds.clamp(I24_MIN, I24_MAX);
            w[6 + i] = u32::from(t.phase.as_wire()) | ((late as u32) << 8);
        }
        w[12] = self.panic_line;
        for i in 0..4 {
            let b = &self.panic_file[i * 4..i * 4 + 4];
            w[13 + i] = u32::from_le_bytes([b[0], b[1], b[2], b[3]]);
        }
        w[17] = self.utc_s;
        w[18] = self.flags;
        w[1] = crc32_words(&w[2..]);
        w
    }

    /// Decode the backup registers. `None` for anything that is not a crumb
    /// this build wrote: the zeros after a backup-domain reset, a checksum
    /// that fails, another layout version.
    pub fn decode(w: &[u32; WORDS]) -> Option<Self> {
        if w[0] != MAGIC || w[1] != crc32_words(&w[2..]) {
            return None;
        }
        if (w[3] >> 24) as u8 != VERSION {
            return None;
        }
        let mut tasks = [TaskSnap::default(); Task::COUNT];
        for (i, t) in tasks.iter_mut().enumerate() {
            let word = w[6 + i];
            t.phase = Phase::from_wire(word as u8).unwrap_or_default();
            // Sign-extend the top 24 bits.
            t.late_ds = (word as i32) >> 8;
        }
        let mut panic_file = [0u8; 16];
        for i in 0..4 {
            panic_file[i * 4..i * 4 + 4].copy_from_slice(&w[13 + i].to_le_bytes());
        }
        Some(Self {
            boots: w[2],
            mode: w[3] as u8,
            reason: Reason::from_wire((w[3] >> 8) as u8)?,
            burn_attempts: (w[3] >> 16) as u8,
            task: w[4] as u8,
            phase: (w[4] >> 8) as u8,
            detail: (w[4] >> 16) as u16,
            uptime_s: w[5],
            tasks,
            panic_line: w[12],
            panic_file,
            utc_s: w[17],
            flags: w[18],
        })
    }

    /// Keep the last 16 bytes of a source path: the file name and as much
    /// of its directory as fits, which is what tells two `mod.rs` apart.
    pub fn set_panic_file(&mut self, path: &str) {
        let bytes = path.as_bytes();
        let start = bytes.len().saturating_sub(16);
        self.panic_file = [0; 16];
        for (dst, &src) in self.panic_file.iter_mut().zip(&bytes[start..]) {
            *dst = if src.is_ascii_graphic() { src } else { b'?' };
        }
    }

    /// The panic file as text, without its zero padding.
    pub fn panic_file(&self) -> &str {
        let len = self.panic_file.iter().position(|&b| b == 0).unwrap_or(16);
        core::str::from_utf8(&self.panic_file[..len]).unwrap_or("?")
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample() -> Crumb {
        let mut c = Crumb {
            boots: 7,
            mode: 2,
            reason: Reason::Stall,
            burn_attempts: 1,
            task: Task::Sensors.as_wire(),
            phase: Phase::Scd40.as_wire(),
            detail: 12,
            uptime_s: 86_400,
            utc_s: 1_790_000_000,
            flags: FLAG_UTC,
            ..Default::default()
        };
        c.tasks[0] = TaskSnap { phase: Phase::Wait, late_ds: -6_000 };
        c.tasks[4] = TaskSnap { phase: Phase::Scd40, late_ds: 120 };
        c.panic_line = 321;
        c.set_panic_file("firmware/src/sensors.rs");
        c
    }

    #[test]
    fn a_crumb_round_trips() {
        let c = sample();
        let w = c.encode();
        assert_eq!(w[0], MAGIC);
        assert_eq!(Crumb::decode(&w), Some(c));
        assert_eq!(c.panic_file(), "e/src/sensors.rs");
    }

    #[test]
    fn erased_registers_and_a_flipped_bit_read_as_none() {
        assert_eq!(Crumb::decode(&[0; WORDS]), None);
        let mut w = sample().encode();
        w[9] ^= 0x100;
        assert_eq!(Crumb::decode(&w), None);
    }

    #[test]
    fn another_layout_version_reads_as_none() {
        let mut w = sample().encode();
        w[3] = (w[3] & 0x00FF_FFFF) | 9 << 24;
        w[1] = crc32_words(&w[2..]);
        assert_eq!(Crumb::decode(&w), None);
    }

    #[test]
    fn lateness_is_clamped_to_24_bits_and_keeps_its_sign() {
        let mut c = sample();
        c.tasks[1] = TaskSnap { phase: Phase::Transmit, late_ds: i32::MAX };
        c.tasks[2] = TaskSnap { phase: Phase::Receive, late_ds: i32::MIN };
        let back = Crumb::decode(&c.encode()).expect("decodes");
        assert_eq!(back.tasks[1].late_ds, I24_MAX);
        assert_eq!(back.tasks[2].late_ds, I24_MIN);
        assert_eq!(back.tasks[0].late_ds, -6_000);
    }

    #[test]
    fn a_short_path_is_kept_whole_and_odd_bytes_are_masked() {
        let mut c = Crumb::default();
        c.set_panic_file("a.rs");
        assert_eq!(c.panic_file(), "a.rs");
        c.set_panic_file("x\ny.rs");
        assert_eq!(c.panic_file(), "x?y.rs");
    }
}
