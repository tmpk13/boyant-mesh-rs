//! Who is alive, and what is written down when something stops.
//!
//! Every task that can stop - a driver waiting on a line that never moves,
//! a bus that hangs, a loop that never yields - beats a heartbeat: what it
//! is doing (a [`Phase`]) and the time by which it will beat again. The
//! monitor reads the heartbeats on a period ([`MONITOR_PERIOD_MS`]) and
//! feeds the hardware watchdog only while every task is inside its bound.
//! A task past its bound is a [`Stall`], which names the task and the phase
//! it stopped in: the two things a reader needs and the two things a reset
//! erases.
//!
//! A heartbeat carries its own deadline rather than the time it was taken,
//! because tasks here legitimately wait for minutes: the scheduler sleeps
//! until its next wake, the downlink waits for the radio token. A task that
//! starts such a wait says so with [`due_after_wait`], so a ten-minute
//! sleep is not a stall and a ten-minute-and-one-second one is. A wait with
//! no bound cannot be expressed, which is the point.
//!
//! On a stall the monitor writes the crumb first (no lock, a few register
//! writes), then queues the log record, then stops feeding the watchdog. If
//! the monitor itself stops (a task that spins never yields the executor),
//! the watchdog's warning stage writes the crumb from the heartbeats, and
//! the watchdog resets the board. Everything here is pure: the firmware
//! supplies the clock and the atomics the heartbeats live in.
//!
//! Times are milliseconds in a wrapping `u32` (49.7 days); every comparison
//! is a signed difference, so the wrap is harmless while waits stay under
//! 24 days.

/// A task the monitor watches.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum Task {
    /// The mode machine, the schedule and the radio token.
    Scheduler = 1,
    /// The CC1200 downlink and its receive windows.
    Downlink = 2,
    /// The LoRa mesh radio.
    Mesh = 3,
    /// The GNSS receiver.
    Gnss = 4,
    /// The I2C sensors.
    Sensors = 5,
    /// The cutdown: commands and the burn.
    Cutdown = 6,
}

impl Task {
    pub const ALL: [Task; 6] = [
        Task::Scheduler,
        Task::Downlink,
        Task::Mesh,
        Task::Gnss,
        Task::Sensors,
        Task::Cutdown,
    ];

    pub const COUNT: usize = Self::ALL.len();

    pub const fn index(self) -> usize {
        self as usize - 1
    }

    pub const fn as_str(self) -> &'static str {
        match self {
            Task::Scheduler => "scheduler",
            Task::Downlink => "downlink",
            Task::Mesh => "mesh",
            Task::Gnss => "gnss",
            Task::Sensors => "sensors",
            Task::Cutdown => "cutdown",
        }
    }

    pub const fn as_wire(self) -> u8 {
        self as u8
    }

    pub const fn from_wire(v: u8) -> Option<Self> {
        Some(match v {
            1 => Task::Scheduler,
            2 => Task::Downlink,
            3 => Task::Mesh,
            4 => Task::Gnss,
            5 => Task::Sensors,
            6 => Task::Cutdown,
            _ => return None,
        })
    }
}

/// What a task was doing when it last beat. One flat set for every task, so
/// a stall record carries one byte and a reader needs one table.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum Phase {
    /// Nothing recorded since the boot.
    #[default]
    Boot = 0,
    /// Waiting for a timer, a request or the radio token: a declared wait.
    Wait = 1,
    // -- scheduler
    /// Deciding the mode and what this wake does.
    Plan = 10,
    /// Writing a config, a counter or the crumb's mode.
    Persist = 11,
    // -- downlink
    /// Resetting and configuring the CC1200, reading its registers back.
    RadioInit = 20,
    /// Transmitting a packet and waiting for its end.
    Transmit = 21,
    /// Listening for a command after the downlink.
    Receive = 22,
    /// The direction-finding tone.
    Rdf = 23,
    /// Putting the CC1200 to sleep or waking it.
    RadioSleep = 24,
    // -- mesh
    /// Bringing up the SubGHz radio.
    MeshInit = 30,
    /// Listening for mesh frames.
    MeshListen = 31,
    /// Transmitting a mesh frame.
    MeshSend = 32,
    // -- gnss
    /// Taking the receiver out of its sleep.
    GnssWake = 40,
    /// Sending configuration and waiting for its acknowledgment.
    GnssConfig = 41,
    /// Waiting for a fix.
    GnssFix = 42,
    /// Putting the receiver to sleep.
    GnssSleep = 43,
    // -- sensors
    /// The nine-clock recovery of a stuck bus.
    BusRecover = 50,
    Scd40 = 51,
    Bme688 = 52,
    As3935 = 53,
    Bmv080 = 54,
    /// The battery and the supply checks.
    Battery = 55,
    // -- cutdown
    /// Checking a command and its counter.
    Command = 60,
    /// The burn: the gate is on.
    Burn = 61,
}

impl Phase {
    pub const ALL: [Phase; 24] = [
        Phase::Boot,
        Phase::Wait,
        Phase::Plan,
        Phase::Persist,
        Phase::RadioInit,
        Phase::Transmit,
        Phase::Receive,
        Phase::Rdf,
        Phase::RadioSleep,
        Phase::MeshInit,
        Phase::MeshListen,
        Phase::MeshSend,
        Phase::GnssWake,
        Phase::GnssConfig,
        Phase::GnssFix,
        Phase::GnssSleep,
        Phase::BusRecover,
        Phase::Scd40,
        Phase::Bme688,
        Phase::As3935,
        Phase::Bmv080,
        Phase::Battery,
        Phase::Command,
        Phase::Burn,
    ];

    /// How long a task may stay in this phase before it is a stall.
    ///
    /// Each bound is set by the longest thing the phase does between
    /// beats, with room on top, not by how fast it normally runs. A phase
    /// that contains a wait of its own (a fix, a listen window) is entered
    /// with [`due_after_wait`] instead, and this bound is the slack on top.
    pub const fn bound_ms(self) -> u32 {
        match self {
            // The boot: clocks with a bounded LSE start (2 s), the flash
            // scans of the log ring and the config, the first beats.
            Phase::Boot => 10_000,
            Phase::Wait => WAIT_SLACK_MS,
            Phase::Plan => 2_000,
            // A page erase is 22 ms (DS13105 table 60); a store write is
            // one erase and a few hundred double-word programs.
            Phase::Persist => 2_000,
            // A reset pulse, the configuration and its readback.
            Phase::RadioInit => 2_000,
            // The longest packet at the slowest rate (2400 Bd) with FEC is
            // under 0.5 s; the driver bounds its own wait below this.
            Phase::Transmit => 3_000,
            Phase::Receive | Phase::MeshListen => WAIT_SLACK_MS,
            Phase::Rdf => WAIT_SLACK_MS,
            Phase::RadioSleep => 1_000,
            // The radio's bring-up runs under a 2 s timeout of its own.
            Phase::MeshInit => 4_000,
            // SF12 at 125 kHz puts a 64-byte frame near 2.5 s on air.
            Phase::MeshSend => 5_000,
            Phase::GnssWake => 3_000,
            Phase::GnssConfig => 10_000,
            Phase::GnssFix => WAIT_SLACK_MS,
            Phase::GnssSleep => 2_000,
            Phase::BusRecover => 1_000,
            // The SCD40's first periodic result comes at 5 s, the driver
            // polls up to 3 s more, and a stop takes 0.5 s, twice when one
            // was left over: 9 s at worst.
            Phase::Scd40 => 12_000,
            // A forced measurement with a 100 ms heater step.
            Phase::Bme688 => 2_000,
            // The RCO calibration and the antenna tuning sweep.
            Phase::As3935 => 5_000,
            // One BMV080 duty cycle is 11.2 s.
            Phase::Bmv080 => 20_000,
            Phase::Battery => 1_000,
            Phase::Command => 2_000,
            // The burn's own bound is a config key (at most
            // [`crate::cutdown::BURN_MAX_MS`]); this is the slack.
            Phase::Burn => WAIT_SLACK_MS,
        }
    }

    pub const fn as_str(self) -> &'static str {
        match self {
            Phase::Boot => "boot",
            Phase::Wait => "wait",
            Phase::Plan => "plan",
            Phase::Persist => "persist",
            Phase::RadioInit => "radio init",
            Phase::Transmit => "transmit",
            Phase::Receive => "receive",
            Phase::Rdf => "rdf",
            Phase::RadioSleep => "radio sleep",
            Phase::MeshInit => "mesh init",
            Phase::MeshListen => "mesh listen",
            Phase::MeshSend => "mesh send",
            Phase::GnssWake => "gnss wake",
            Phase::GnssConfig => "gnss config",
            Phase::GnssFix => "gnss fix",
            Phase::GnssSleep => "gnss sleep",
            Phase::BusRecover => "bus recover",
            Phase::Scd40 => "scd40",
            Phase::Bme688 => "bme688",
            Phase::As3935 => "as3935",
            Phase::Bmv080 => "bmv080",
            Phase::Battery => "battery",
            Phase::Command => "command",
            Phase::Burn => "burn",
        }
    }

    pub const fn as_wire(self) -> u8 {
        self as u8
    }

    pub const fn from_wire(v: u8) -> Option<Self> {
        Some(match v {
            0 => Phase::Boot,
            1 => Phase::Wait,
            10 => Phase::Plan,
            11 => Phase::Persist,
            20 => Phase::RadioInit,
            21 => Phase::Transmit,
            22 => Phase::Receive,
            23 => Phase::Rdf,
            24 => Phase::RadioSleep,
            30 => Phase::MeshInit,
            31 => Phase::MeshListen,
            32 => Phase::MeshSend,
            40 => Phase::GnssWake,
            41 => Phase::GnssConfig,
            42 => Phase::GnssFix,
            43 => Phase::GnssSleep,
            50 => Phase::BusRecover,
            51 => Phase::Scd40,
            52 => Phase::Bme688,
            53 => Phase::As3935,
            54 => Phase::Bmv080,
            55 => Phase::Battery,
            60 => Phase::Command,
            61 => Phase::Burn,
            _ => return None,
        })
    }
}

/// Slack on top of a declared wait: the time between the wait ending and
/// the task's next beat, with room for a slow pass of the executor.
pub const WAIT_SLACK_MS: u32 = 5_000;

/// The longest wait a task may declare. Longer than the longest wake
/// period a config can set, and short enough that the wrapping arithmetic
/// stays far from its 24-day horizon.
pub const MAX_WAIT_MS: u32 = 24 * 3_600_000;

/// How often the monitor reads the heartbeats and feeds the watchdog. It
/// wakes the board from Stop2 to do it, about 1 ms at 4 mA each time: under
/// 1 uA on average.
pub const MONITOR_PERIOD_MS: u32 = 8_000;

/// The IWDG's timeout at its fastest. The IWDG counts the LSI through a
/// prescaler of 256 into a 12-bit reload: 4096 * 256 cycles. The LSI runs
/// at 29.5 to 34 kHz over supply and temperature (DS13105 table 58), so
/// the timeout is 30.8 to 35.5 s; the monitor plans against the short end.
pub const IWDG_TIMEOUT_MIN_MS: u32 = 4096 * 256 * 1000 / 34_000;

/// When the watchdog's warning stage fires after a feed: the crumb is
/// written from the heartbeats and the board resets itself, before the
/// IWDG would at its fastest.
pub const WARNING_AFTER_MS: u32 = IWDG_TIMEOUT_MIN_MS - 3_000;

/// The deadline of a beat taken at `now_ms` in `phase`.
pub const fn due(now_ms: u32, phase: Phase) -> u32 {
    now_ms.wrapping_add(phase.bound_ms())
}

/// The deadline of a beat taken at `now_ms` by a task about to wait up to
/// `wait_ms` (capped at [`MAX_WAIT_MS`]) for a timer, a request or a radio.
pub const fn due_after_wait(now_ms: u32, wait_ms: u32) -> u32 {
    let wait = if wait_ms > MAX_WAIT_MS { MAX_WAIT_MS } else { wait_ms };
    now_ms.wrapping_add(wait).wrapping_add(WAIT_SLACK_MS)
}

/// One task's heartbeat as the monitor reads it.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Beat {
    pub phase: Phase,
    /// The time by which the task will beat again.
    pub due_ms: u32,
}

impl Beat {
    /// How far past its deadline the beat is at `now_ms`; zero while it is
    /// inside it.
    pub const fn overdue_ms(&self, now_ms: u32) -> u32 {
        let late = now_ms.wrapping_sub(self.due_ms) as i32;
        if late > 0 { late as u32 } else { 0 }
    }
}

/// A task that went quiet past its bound.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Stall {
    pub task: Task,
    /// What it said it was doing when it last beat.
    pub phase: Phase,
    /// How far past its deadline it is.
    pub overdue_ms: u32,
}

/// What the monitor decided.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Verdict {
    /// Every task is inside its bound: feed the watchdog.
    Alive,
    /// Write it down and reset. The task whose deadline passed first is
    /// named: one stalled behind another (waiting on a bus the first holds,
    /// with a declared bound) runs out later, and naming it would point the
    /// reader at the victim.
    Stalled(Stall),
}

/// The heartbeats, as the monitor reads them.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct Supervisor {
    beats: [Beat; Task::COUNT],
}

impl Supervisor {
    /// Every task beat at `now_ms` in [`Phase::Boot`]: a task that never
    /// starts is a stall at the boot's bound, not a task never noticed.
    pub const fn new(now_ms: u32) -> Self {
        Self {
            beats: [Beat {
                phase: Phase::Boot,
                due_ms: due(now_ms, Phase::Boot),
            }; Task::COUNT],
        }
    }

    /// From heartbeats the firmware read out of its atomics.
    pub const fn from_beats(beats: [Beat; Task::COUNT]) -> Self {
        Self { beats }
    }

    pub fn beats(&self) -> &[Beat; Task::COUNT] {
        &self.beats
    }

    /// `task` is alive and in `phase`, bounded by the phase's own bound.
    pub fn beat(&mut self, task: Task, phase: Phase, now_ms: u32) {
        self.beats[task.index()] = Beat {
            phase,
            due_ms: due(now_ms, phase),
        };
    }

    /// `task` is alive and about to wait up to `wait_ms` in `phase`.
    pub fn beat_waiting(&mut self, task: Task, phase: Phase, now_ms: u32, wait_ms: u32) {
        self.beats[task.index()] = Beat {
            phase,
            due_ms: due_after_wait(now_ms, wait_ms),
        };
    }

    pub fn beat_of(&self, task: Task) -> Beat {
        self.beats[task.index()]
    }

    /// The monitor's decision at `now_ms`: the most overdue task, or every
    /// task alive. Ties go to the first in [`Task::ALL`].
    pub fn check(&self, now_ms: u32) -> Verdict {
        let mut worst: Option<Stall> = None;
        for task in Task::ALL {
            let beat = self.beats[task.index()];
            let overdue_ms = beat.overdue_ms(now_ms);
            if overdue_ms == 0 {
                continue;
            }
            if worst.is_none_or(|w| overdue_ms > w.overdue_ms) {
                worst = Some(Stall {
                    task,
                    phase: beat.phase,
                    overdue_ms,
                });
            }
        }
        match worst {
            Some(stall) => Verdict::Stalled(stall),
            None => Verdict::Alive,
        }
    }

    /// The task closest to its deadline (or furthest past it), for the
    /// warning stage, which fires when the monitor itself stopped and has
    /// to guess. With every task inside its bound the guess is the
    /// executor: a task that spins without beating is the one that last
    /// beat, so the oldest deadline is no better than the newest. The
    /// warning stage records both; this is the oldest.
    pub fn oldest(&self, now_ms: u32) -> (Task, Phase, i32) {
        let mut best = (Task::Scheduler, self.beats[0].phase, i32::MIN);
        for task in Task::ALL {
            let beat = self.beats[task.index()];
            let late = now_ms.wrapping_sub(beat.due_ms) as i32;
            if late > best.2 {
                best = (task, beat.phase, late);
            }
        }
        best
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_fresh_supervisor_is_alive_until_the_boot_bound() {
        let s = Supervisor::new(1_000);
        assert_eq!(s.check(1_000), Verdict::Alive);
        assert_eq!(s.check(1_000 + Phase::Boot.bound_ms()), Verdict::Alive);
        match s.check(1_001 + Phase::Boot.bound_ms()) {
            Verdict::Stalled(st) => {
                assert_eq!(st.task, Task::Scheduler);
                assert_eq!(st.phase, Phase::Boot);
                assert_eq!(st.overdue_ms, 1);
            }
            v => panic!("{v:?}"),
        }
    }

    #[test]
    fn a_task_past_its_bound_is_a_stall_naming_its_phase() {
        let mut s = Supervisor::new(0);
        for t in Task::ALL {
            s.beat_waiting(t, Phase::Wait, 0, 600_000);
        }
        s.beat(Task::Downlink, Phase::Transmit, 10_000);
        let at = 10_000 + Phase::Transmit.bound_ms() + 1;
        assert_eq!(
            s.check(at),
            Verdict::Stalled(Stall {
                task: Task::Downlink,
                phase: Phase::Transmit,
                overdue_ms: 1,
            })
        );
        s.beat(Task::Downlink, Phase::Wait, at);
        assert_eq!(s.check(at), Verdict::Alive);
    }

    #[test]
    fn a_declared_wait_is_not_a_stall_and_one_past_it_is() {
        let mut s = Supervisor::new(0);
        for t in Task::ALL {
            s.beat_waiting(t, Phase::Wait, 0, 600_000);
        }
        let edge = 600_000 + WAIT_SLACK_MS;
        assert_eq!(s.check(edge), Verdict::Alive);
        assert!(matches!(s.check(edge + 1), Verdict::Stalled(_)));
    }

    #[test]
    fn the_most_overdue_task_is_named() {
        let mut s = Supervisor::new(0);
        for t in Task::ALL {
            s.beat_waiting(t, Phase::Wait, 0, 600_000);
        }
        // The sensors stalled holding the bus. The scheduler, waiting on
        // their reading with a declared bound, runs out later: its deadline
        // passes after theirs, so they are named, not it.
        s.beat(Task::Sensors, Phase::Scd40, 1_000);
        s.beat_waiting(Task::Scheduler, Phase::Wait, 5_000, 10_000);
        match s.check(20_000) {
            Verdict::Stalled(st) => {
                assert_eq!(st.task, Task::Sensors);
                assert_eq!(st.phase, Phase::Scd40);
            }
            v => panic!("{v:?}"),
        }
    }

    #[test]
    fn deadlines_survive_the_u32_wrap() {
        let near = u32::MAX - 1_000;
        let mut s = Supervisor::new(near);
        for t in Task::ALL {
            s.beat(t, Phase::Plan, near);
        }
        let later = near.wrapping_add(Phase::Plan.bound_ms());
        assert_eq!(s.check(later), Verdict::Alive);
        assert!(matches!(s.check(later.wrapping_add(1)), Verdict::Stalled(_)));
    }

    #[test]
    fn waits_are_capped() {
        assert_eq!(due_after_wait(0, u32::MAX), MAX_WAIT_MS + WAIT_SLACK_MS);
        // The cap keeps a deadline on the near side of the wrap horizon.
        assert!(MAX_WAIT_MS + WAIT_SLACK_MS < i32::MAX as u32);
    }

    #[test]
    fn the_watchdog_outlasts_a_monitor_period_and_the_warning_comes_first() {
        // 1048576 LSI cycles at 34 kHz.
        assert_eq!(IWDG_TIMEOUT_MIN_MS, 30_840);
    }

    // The ordering the watchdog relies on, checked when the crate builds.
    const _: () = assert!(MONITOR_PERIOD_MS * 3 < WARNING_AFTER_MS);
    const _: () = assert!(WARNING_AFTER_MS < IWDG_TIMEOUT_MIN_MS);

    #[test]
    fn tasks_and_phases_round_trip_the_wire() {
        for task in Task::ALL {
            assert_eq!(Task::from_wire(task.as_wire()), Some(task));
            assert_eq!(Task::ALL[task.index()], task);
        }
        assert_eq!(Task::from_wire(0), None);
        let mut seen = 0;
        for v in 0..=u8::MAX {
            if let Some(p) = Phase::from_wire(v) {
                assert_eq!(p.as_wire(), v);
                assert!(!p.as_str().is_empty());
                assert!(Phase::ALL.contains(&p));
                seen += 1;
            }
        }
        assert_eq!(seen, 24);
    }
}
