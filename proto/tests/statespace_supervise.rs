//! Every way a task can stop, and whether the board comes back with the
//! right thing written down.
//!
//! A task is alive or stopped. A stopped task never beats again; a task
//! that spins stops the executor with it, so the monitor stops too. The
//! monitor ticks once per period, runs the real [`Supervisor::check`], and
//! on a stall writes the crumb and resets - unless it blocks on the way (the
//! log write it makes next), in which case the watchdog it stopped feeding
//! acts: first the warning stage, which writes the crumb from the
//! heartbeats and resets, or, with interrupts masked, the IWDG itself.
//!
//! Checked:
//!
//! - a stalled task is detected within its bound and a period: no state
//!   has a task overdue by more with the monitor running;
//! - the IWDG is never left unfed past its shortest timeout;
//! - a stall crumb names a task that had stopped, in the phase it stopped
//!   in; a warning crumb names a stopped task;
//! - an IWDG reset still finds the last snapshot or better, never nothing;
//! - from every state the board can come back with every task alive.

use boyant_proto::supervise::{
    Beat, Phase, Supervisor, Task, Verdict, IWDG_TIMEOUT_MIN_MS, MONITOR_PERIOD_MS,
    WARNING_AFTER_MS, due,
};
use midair_explore::{explore, Machine};

/// The modeled tasks; the others are alive throughout.
const TASKS: [Task; 2] = [Task::Downlink, Task::Sensors];

/// The phases each modeled task can stop in.
fn phases(i: usize) -> [Phase; 2] {
    match i {
        0 => [Phase::Transmit, Phase::RadioInit],
        _ => [Phase::Scd40, Phase::BusRecover],
    }
}

/// An arbitrary "now" far from zero, so ages subtract cleanly.
const T0: u32 = 10_000_000;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
enum TaskState {
    /// Beats every tick in this phase.
    Alive(Phase),
    /// Stopped in this phase, `age` ticks ago.
    Stopped { phase: Phase, age: u8 },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
enum Written {
    /// Nothing valid in the backup registers.
    Nothing,
    Snapshot,
    Stall { task: Task, phase: Phase },
    Warning { task: Task },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
enum Run {
    Running,
    /// The monitor found a stall, wrote the crumb, and is about to write the
    /// log and reset.
    StallFound,
    /// Reset by `by`; the next boot reads the crumb.
    Reset { by: By },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
enum By {
    Monitor,
    Warning,
    Iwdg,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
struct S {
    tasks: [TaskState; 2],
    monitor_alive: bool,
    masked: bool,
    /// Ticks since the IWDG was last fed.
    wdt_age: u8,
    crumb: Written,
    run: Run,
}

#[derive(Clone, Copy, Debug)]
enum E {
    Tick,
    Stop { task: usize, phase: Phase },
    Spin { task: usize, phase: Phase },
    MonitorStops,
    MaskInterrupts,
    /// After a stall verdict: the log write completes and the monitor resets.
    WriteAndReset,
    /// After a stall verdict: the log write blocks forever.
    WriteBlocks,
    Boot,
}

fn period_ms() -> u32 {
    MONITOR_PERIOD_MS
}

fn beats(s: &S, now: u32) -> [Beat; Task::COUNT] {
    // Everyone else is waiting out a long declared wait.
    let mut b = [Beat {
        phase: Phase::Wait,
        due_ms: now.wrapping_add(3_600_000),
    }; Task::COUNT];
    for (i, t) in s.tasks.iter().enumerate() {
        let (phase, beat_at) = match *t {
            TaskState::Alive(p) => (p, now),
            TaskState::Stopped { phase, age } => (phase, now - u32::from(age) * period_ms()),
        };
        b[TASKS[i].index()] = Beat {
            phase,
            due_ms: due(beat_at, phase),
        };
    }
    b
}

struct Model;

impl Machine for Model {
    type State = S;
    type Event = E;

    fn initial(&self) -> Vec<S> {
        vec![S {
            tasks: [TaskState::Alive(Phase::Wait), TaskState::Alive(Phase::Wait)],
            monitor_alive: true,
            masked: false,
            wdt_age: 0,
            // The boot writes a snapshot before it starts any task: the
            // crumb is written before anything that can block.
            crumb: Written::Snapshot,
            run: Run::Running,
        }]
    }

    fn events(&self, s: &S) -> Vec<E> {
        match s.run {
            Run::Reset { .. } => return vec![E::Boot],
            Run::StallFound => return vec![E::WriteAndReset, E::WriteBlocks],
            Run::Running => {}
        }
        let mut ev = vec![E::Tick];
        for (i, t) in s.tasks.iter().enumerate() {
            if matches!(t, TaskState::Alive(_)) && s.monitor_alive {
                for phase in phases(i) {
                    ev.push(E::Stop { task: i, phase });
                    ev.push(E::Spin { task: i, phase });
                }
            }
        }
        if s.monitor_alive {
            ev.push(E::MonitorStops);
        }
        if !s.masked {
            ev.push(E::MaskInterrupts);
        }
        ev
    }

    fn step(&self, s: &S, e: &E) -> S {
        let mut n = *s;
        match *e {
            E::Stop { task, phase } => n.tasks[task] = TaskState::Stopped { phase, age: 0 },
            E::Spin { task, phase } => {
                // The executor is stuck in this task: nothing else runs.
                for t in n.tasks.iter_mut() {
                    if let TaskState::Alive(p) = *t {
                        *t = TaskState::Stopped { phase: p, age: 0 };
                    }
                }
                n.tasks[task] = TaskState::Stopped { phase, age: 0 };
                n.monitor_alive = false;
            }
            E::MonitorStops => n.monitor_alive = false,
            E::MaskInterrupts => n.masked = true,
            E::WriteAndReset => n.run = Run::Reset { by: By::Monitor },
            E::WriteBlocks => {
                n.monitor_alive = false;
                n.run = Run::Running;
            }
            E::Boot => {
                // The crumb survived the reset: the boot logs it (checked in
                // check_step) and writes its own snapshot over it.
                n = self.initial()[0];
            }
            E::Tick => {
                for t in n.tasks.iter_mut() {
                    if let TaskState::Stopped { age, .. } = t {
                        *age = age.saturating_add(1);
                    }
                }
                n.wdt_age = n.wdt_age.saturating_add(1);
                let now = T0;
                if n.monitor_alive {
                    match Supervisor::from_beats(beats(&n, now)).check(now) {
                        Verdict::Alive => {
                            n.wdt_age = 0;
                            n.crumb = Written::Snapshot;
                        }
                        Verdict::Stalled(st) => {
                            n.crumb = Written::Stall {
                                task: st.task,
                                phase: st.phase,
                            };
                            n.run = Run::StallFound;
                        }
                    }
                } else {
                    let unfed_ms = u32::from(n.wdt_age) * period_ms();
                    if !n.masked && unfed_ms >= WARNING_AFTER_MS {
                        let (task, _, _) = Supervisor::from_beats(beats(&n, now)).oldest(now);
                        n.crumb = Written::Warning { task };
                        n.run = Run::Reset { by: By::Warning };
                    } else if unfed_ms >= IWDG_TIMEOUT_MIN_MS {
                        n.run = Run::Reset { by: By::Iwdg };
                    }
                }
            }
        }
        n
    }

    fn check(&self, s: &S) -> Result<(), String> {
        if s.run == Run::Running && s.monitor_alive {
            for (i, t) in s.tasks.iter().enumerate() {
                if let TaskState::Stopped { phase, age } = *t {
                    let late_ms = u32::from(age) * period_ms();
                    if late_ms > phase.bound_ms() + period_ms() {
                        return Err(format!("{:?} stopped {late_ms} ms ago, unnoticed", TASKS[i]));
                    }
                }
            }
        }
        // The watchdog must have fired by its shortest timeout: a state still
        // running past it means a reset that never came.
        if s.run == Run::Running && u32::from(s.wdt_age) * period_ms() > IWDG_TIMEOUT_MIN_MS + period_ms() {
            return Err(format!("unfed for {} ticks and still running", s.wdt_age));
        }
        Ok(())
    }

    fn check_step(&self, from: &S, e: &E, to: &S) -> Result<(), String> {
        if let (E::Boot, Run::Reset { by }) = (e, from.run) {
            match (by, from.crumb) {
                (By::Monitor, Written::Stall { task, phase }) => {
                    let i = TASKS.iter().position(|&t| t == task).ok_or("a stall named an unmodeled task")?;
                    match from.tasks[i] {
                        TaskState::Stopped { phase: p, .. } if p == phase => {}
                        other => return Err(format!("crumb names {task:?} in {phase:?}, but it was {other:?}")),
                    }
                }
                (By::Monitor, c) => return Err(format!("the monitor reset with crumb {c:?}")),
                (By::Warning, Written::Warning { task }) => {
                    let i = TASKS.iter().position(|&t| t == task).ok_or("warning named an unmodeled task")?;
                    if matches!(from.tasks[i], TaskState::Alive(_)) && from.monitor_alive {
                        return Err(format!("warning names {task:?}, which was alive"));
                    }
                }
                (By::Warning, c) => return Err(format!("the warning stage reset with crumb {c:?}")),
                (By::Iwdg, Written::Nothing) => return Err("an IWDG reset found no crumb at all".into()),
                (By::Iwdg, _) => {}
            }
            if to.crumb != Written::Snapshot {
                return Err("the boot did not write its snapshot before starting the tasks".into());
            }
        }
        Ok(())
    }
}

#[test]
fn every_stop_is_caught_and_written_down() {
    let m = Model;
    let x = explore(&m);
    x.assert_ok(&m)
        .assert_some(|s| matches!(s.run, Run::Reset { by: By::Monitor }), "the monitor resets for a stall")
        .assert_some(|s| matches!(s.run, Run::Reset { by: By::Warning }), "the warning stage resets")
        .assert_some(|s| matches!(s.run, Run::Reset { by: By::Iwdg }), "the IWDG resets with interrupts masked")
        .assert_always_reachable(
            &m,
            |s| s.run == Run::Running && s.monitor_alive && s.tasks.iter().all(|t| matches!(t, TaskState::Alive(_))),
            "every task is alive again",
        );
    assert!(x.len() > 50, "the walk is too small to mean anything: {}", x.len());
}

#[test]
fn without_the_boot_snapshot_an_early_hang_leaves_nothing() {
    // The same model with the boot's snapshot removed: a task that spins
    // before the monitor's first tick, with interrupts masked, leaves the
    // IWDG nothing to report. This is why the boot writes the crumb first.
    struct NoBootSnapshot;
    impl Machine for NoBootSnapshot {
        type State = S;
        type Event = E;
        fn initial(&self) -> Vec<S> {
            vec![S { crumb: Written::Nothing, ..Model.initial()[0] }]
        }
        fn events(&self, s: &S) -> Vec<E> {
            Model.events(s)
        }
        fn step(&self, s: &S, e: &E) -> S {
            let n = Model.step(s, e);
            if matches!(e, E::Boot) { S { crumb: Written::Nothing, ..n } } else { n }
        }
        fn check(&self, s: &S) -> Result<(), String> {
            Model.check(s)
        }
        fn check_step(&self, from: &S, e: &E, to: &S) -> Result<(), String> {
            match Model.check_step(from, e, to) {
                Err(w) if w.contains("snapshot") => Ok(()),
                r => r,
            }
        }
    }
    let x = explore(&NoBootSnapshot);
    let v = x.violation().expect("the model without the boot snapshot fails");
    assert!(v.what.contains("no crumb"), "{}", v.what);
}
