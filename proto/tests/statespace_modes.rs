//! Modes, the radio token and a reset at every step.
//!
//! The mode changes the way the real [`mode::Machine`] decides it, fed
//! canned altitude runs (a climb, a fall, a still spell) and commands, so
//! each change in the walk is one the firmware would make. Around it: the
//! GNSS acquiring, which closes the token; two radios, each idle, asking or
//! transmitting; and a reset possible between any two steps, after which
//! the mode comes back from the crumb and everything else starts over.
//!
//! Checked:
//!
//! - no two radios ever transmit at once, and none while the GNSS acquires;
//! - a radio transmits only while it holds the token;
//! - nothing transmits in stored mode;
//! - a reset never changes the mode;
//! - from every state the CC1200 can transmit again, except in stored mode,
//!   from which ground is reachable by command.

use boyant_proto::mode::{Machine as ModeMachine, Mode, Sample, Source, Thresholds};
use boyant_proto::token::{Radio, Token};
use midair_explore::{explore, Machine};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
enum Tx {
    Idle,
    Asking,
    Sending,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
struct S {
    mode: Mode,
    /// The mode in the crumb.
    crumb_mode: Mode,
    token: Token,
    acquiring: bool,
    cc1200: Tx,
    lora: Tx,
}

#[derive(Clone, Copy, Debug)]
enum Run {
    Climb,
    Fall,
    Still,
}

#[derive(Clone, Copy, Debug)]
enum E {
    /// Altitude samples arrive; the mode machine decides.
    Samples(Run),
    Command(Mode),
    GnssStart,
    GnssDone,
    Ask(Radio),
    Granted(Radio),
    Done(Radio),
    Reset,
}

/// Feed a run of samples to a fresh machine in `mode`: the change the real
/// machine makes for it, if any.
fn after(mode: Mode, run: Run) -> Mode {
    let th = Thresholds::DEFAULT;
    let mut m = ModeMachine::new(mode);
    let (start, step_cm): (i32, i32) = match run {
        Run::Climb => (100_000, 15_000),
        Run::Fall => (2_000_000, -15_000),
        Run::Still => (30_000, 0),
    };
    for i in 0..40u32 {
        let s = Sample {
            t_s: i * 30,
            alt_cm: start + step_cm * i as i32,
            source: Source::Gnss,
            ground_speed_cms: Some(0),
        };
        m.sample(s, &th);
    }
    m.mode()
}

fn tx(s: &S, r: Radio) -> Tx {
    match r {
        Radio::Cc1200 => s.cc1200,
        Radio::Lora => s.lora,
    }
}

fn set_tx(s: &mut S, r: Radio, t: Tx) {
    match r {
        Radio::Cc1200 => s.cc1200 = t,
        Radio::Lora => s.lora = t,
    }
}

struct Model;

impl Machine for Model {
    type State = S;
    type Event = E;

    fn initial(&self) -> Vec<S> {
        Mode::ALL
            .iter()
            .map(|&m| S {
                mode: m,
                crumb_mode: m,
                token: Token::Closed,
                acquiring: false,
                cc1200: Tx::Idle,
                lora: Tx::Idle,
            })
            .collect()
    }

    fn events(&self, s: &S) -> Vec<E> {
        let mut ev = vec![
            E::Samples(Run::Climb),
            E::Samples(Run::Fall),
            E::Samples(Run::Still),
            E::Reset,
        ];
        for m in Mode::ALL {
            ev.push(E::Command(m));
        }
        if !s.acquiring && s.mode != Mode::Stored {
            ev.push(E::GnssStart);
        }
        if s.acquiring {
            ev.push(E::GnssDone);
        }
        for r in [Radio::Cc1200, Radio::Lora] {
            match tx(s, r) {
                Tx::Idle if s.mode != Mode::Stored => ev.push(E::Ask(r)),
                Tx::Asking => ev.push(E::Granted(r)),
                Tx::Sending => ev.push(E::Done(r)),
                _ => {}
            }
        }
        ev
    }

    fn step(&self, s: &S, e: &E) -> S {
        let mut n = *s;
        match *e {
            E::Samples(run) => {
                let m = after(s.mode, run);
                // The firmware writes the crumb's mode in the same critical
                // section that changes it.
                n.mode = m;
                n.crumb_mode = m;
            }
            E::Command(to) => {
                let mut m = ModeMachine::new(s.mode);
                if m.command(to).is_some() {
                    n.mode = to;
                    n.crumb_mode = to;
                }
            }
            E::GnssStart => {
                // The scheduler starts the acquisition only once the token
                // is closed; while a radio holds it, it is closing, and the
                // holder's release closes it.
                if n.token.close() {
                    n.acquiring = true;
                }
            }
            E::GnssDone => {
                n.acquiring = false;
                n.token.open();
            }
            E::Ask(r) => set_tx(&mut n, r, Tx::Asking),
            E::Granted(r) => {
                if n.mode != Mode::Stored && n.token.take(r) {
                    set_tx(&mut n, r, Tx::Sending);
                } else if n.mode == Mode::Stored {
                    set_tx(&mut n, r, Tx::Idle);
                }
            }
            E::Done(r) => {
                n.token.release(r);
                set_tx(&mut n, r, Tx::Idle);
            }
            E::Reset => {
                n = S {
                    mode: s.crumb_mode,
                    crumb_mode: s.crumb_mode,
                    token: Token::Closed,
                    acquiring: false,
                    cc1200: Tx::Idle,
                    lora: Tx::Idle,
                };
            }
        }
        // Entering stored mode stops the radios: the scheduler cancels them.
        if n.mode == Mode::Stored {
            for r in [Radio::Cc1200, Radio::Lora] {
                if tx(&n, r) == Tx::Sending {
                    n.token.release(r);
                }
                set_tx(&mut n, r, Tx::Idle);
            }
        }
        n
    }

    fn check(&self, s: &S) -> Result<(), String> {
        if s.cc1200 == Tx::Sending && s.lora == Tx::Sending {
            return Err("both radios transmit".into());
        }
        for r in [Radio::Cc1200, Radio::Lora] {
            if tx(s, r) == Tx::Sending {
                // A radio that held the token before the GNSS asked may
                // finish: the token is closing, not closed, until it lets go.
                if s.token != Token::Held(r) && s.token != Token::Closing(r) {
                    return Err(format!("{r:?} transmits without the token ({:?})", s.token));
                }
                if s.acquiring {
                    return Err(format!("{r:?} transmits while the GNSS acquires"));
                }
                if s.mode == Mode::Stored {
                    return Err("a radio transmits in stored mode".into());
                }
            }
        }
        if s.mode != s.crumb_mode {
            return Err(format!("mode {:?} but the crumb says {:?}", s.mode, s.crumb_mode));
        }
        Ok(())
    }

    fn check_step(&self, from: &S, e: &E, to: &S) -> Result<(), String> {
        if matches!(e, E::Reset) && to.mode != from.mode {
            return Err(format!("a reset changed the mode from {:?} to {:?}", from.mode, to.mode));
        }
        Ok(())
    }
}

#[test]
fn modes_token_and_resets() {
    let m = Model;
    let x = explore(&m);
    x.assert_ok(&m)
        .assert_some(|s| s.mode == Mode::Landed, "a flight lands")
        .assert_some(|s| s.mode == Mode::Descent && s.lora == Tx::Sending, "the mesh transmits in descent")
        .assert_always_reachable(
            &m,
            |s| s.cc1200 == Tx::Sending || s.mode == Mode::Ground,
            "the downlink transmits again, or the board is back in ground mode",
        );
}

#[test]
fn the_canned_runs_drive_every_transition() {
    assert_eq!(after(Mode::Ground, Run::Climb), Mode::Flight);
    assert_eq!(after(Mode::Flight, Run::Fall), Mode::Descent);
    assert_eq!(after(Mode::Descent, Run::Climb), Mode::Flight);
    assert_eq!(after(Mode::Descent, Run::Still), Mode::Landed);
    assert_eq!(after(Mode::Stored, Run::Climb), Mode::Stored);
}
