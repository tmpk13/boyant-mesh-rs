//! The cutdown: arm, fire, timeouts, fixes, replays and resets, in every
//! order.
//!
//! The commands go through the real signing and checking (`command`) with
//! the board's stored counter; the decisions are the real [`Cutdown`]'s. The
//! clock ticks in seconds up to a horizon past every window, with the
//! policy's windows shortened so the walk stays small: an arm window of 2,
//! a retry of 3, two fixes for a rule, two attempts.
//!
//! Checked:
//!
//! - the gate is on only after an authenticated fire inside an open arm
//!   window, or a rule's run of fixes in flight mode;
//! - a replayed or forged frame never turns it on;
//! - a burn never lasts past its bound;
//! - the attempts never pass the limit, and the crumb holds the count
//!   before the gate turns on;
//! - a reset turns the gate off and does not turn it back on by itself.

use aes::cipher::{BlockEncrypt, KeyInit};
use boyant_proto::cmac::BlockCipher;
use boyant_proto::command::{Command, Kind, Refusal};
use boyant_proto::cutdown::{Cutdown, Decision, Fence, FixIn, Policy, Rule, BURN_MAX_MS};
use boyant_proto::mode::Mode;
use midair_explore::{explore, Machine};

struct Aes(aes::Aes128);

impl BlockCipher for Aes {
    type Error = core::convert::Infallible;
    fn encrypt_block(&mut self, block: &mut [u8; 16]) -> Result<(), Self::Error> {
        self.0.encrypt_block(block.into());
        Ok(())
    }
}

const KEY: [u8; 16] = *b"balloon-cutdown!";
const SERIAL: u16 = 7;
const HORIZON: u32 = 9;

fn aes(key: &[u8; 16]) -> Aes {
    Aes(aes::Aes128::new(key.into()))
}

fn policy() -> Policy {
    Policy {
        burn_ms: 4_000,
        attempts_max: 2,
        arm_window_s: 2,
        retry_s: 3,
        rule_fixes: 2,
        ceiling_cm: Some(3_000_000),
        fence: Some(Fence {
            lat_min_e7: 0,
            lat_max_e7: 100,
            lon_min_e7: 0,
            lon_max_e7: 100,
        }),
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
enum Why {
    Command,
    Rule,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
struct S {
    now: u32,
    cut: Cutdown,
    mode: Mode,
    /// The attempts in the crumb, and whether the fence had held the
    /// balloon.
    crumb_attempts: u8,
    crumb_fence_seen: bool,
    /// Why the gate is on, when it is.
    burning: Option<Why>,
}

#[derive(Clone, Copy, Debug)]
enum Fix {
    High,
    Outside,
    Normal,
    Invalid,
}

#[derive(Clone, Copy, Debug)]
enum E {
    Tick,
    /// The ground sends a fresh, signed command.
    Send(Kind),
    /// Someone replays the last frame the ground sent.
    Replay(Kind),
    /// A frame signed with the wrong key.
    Forge(Kind),
    Fix(Fix),
    Mode(Mode),
    BurnDone,
    Reset,
}

fn fix(f: Fix) -> FixIn {
    let base = FixIn {
        valid: true,
        three_d: true,
        alt_cm: 2_000_000,
        lat_e7: 50,
        lon_e7: 50,
    };
    match f {
        Fix::High => FixIn { alt_cm: 3_100_000, ..base },
        Fix::Outside => FixIn { lon_e7: 500, ..base },
        Fix::Normal => base,
        Fix::Invalid => FixIn { valid: false, ..base },
    }
}

fn apply(n: &mut S, d: Decision, why: Why) {
    if let Decision::Burn { ms, attempt, rule } = d {
        assert!(ms <= BURN_MAX_MS);
        assert!(matches!((why, rule), (Why::Command, Rule::Command) | (Why::Rule, Rule::Ceiling | Rule::Geofence)));
        // The firmware writes the crumb before it turns the gate on.
        n.crumb_attempts = attempt;
        n.burning = Some(why);
    }
}

/// The counter stored with the key. Only its order against a frame's
/// counter matters, so the model keeps it at one value: a fresh frame
/// carries the next one, a replay the stored one, and an accepted frame's
/// counter becomes the stored one again. That keeps the walk finite without
/// changing a single verdict of the real check.
const STORED: u32 = 1_000;

/// The board receives `frame`: the real check, then the real decision.
fn receive(n: &mut S, frame: &[u8], p: &Policy) -> Result<(), Refusal> {
    let cmd = Command::verify(frame, SERIAL, STORED, &mut aes(&KEY))?;
    let d = match cmd.kind {
        Kind::Arm => n.cut.arm(n.now, p),
        Kind::Fire => n.cut.fire(n.now, p),
        Kind::Disarm => n.cut.disarm(),
        _ => Decision::Nothing,
    };
    apply(n, d, Why::Command);
    Ok(())
}

struct Model;

impl Machine for Model {
    type State = S;
    type Event = E;

    fn initial(&self) -> Vec<S> {
        vec![S {
            now: 0,
            cut: Cutdown::boot(0, false, 0, &policy()),
            mode: Mode::Ground,
            crumb_attempts: 0,
            crumb_fence_seen: false,
            burning: None,
        }]
    }

    fn events(&self, s: &S) -> Vec<E> {
        let mut ev = vec![E::Reset];
        if s.now < HORIZON {
            ev.push(E::Tick);
        }
        for k in [Kind::Arm, Kind::Fire, Kind::Disarm] {
            ev.push(E::Send(k));
        }
        ev.push(E::Forge(Kind::Fire));
        ev.push(E::Replay(Kind::Fire));
        for f in [Fix::High, Fix::Outside, Fix::Normal, Fix::Invalid] {
            ev.push(E::Fix(f));
        }
        ev.push(E::Mode(if s.mode == Mode::Flight { Mode::Ground } else { Mode::Flight }));
        if s.burning.is_some() {
            ev.push(E::BurnDone);
        }
        ev
    }

    fn step(&self, s: &S, e: &E) -> S {
        let p = policy();
        let mut n = *s;
        match *e {
            E::Tick => {
                n.now += 1;
                n.cut.tick(n.now);
            }
            E::Send(kind) => {
                let frame = Command { kind, target: SERIAL, counter: STORED + 1 }
                    .sign(&mut aes(&KEY))
                    .expect("infallible");
                let _ = receive(&mut n, &frame, &p);
            }
            E::Replay(kind) => {
                let frame = Command { kind, target: SERIAL, counter: STORED }
                    .sign(&mut aes(&KEY))
                    .expect("infallible");
                let _ = receive(&mut n, &frame, &p);
            }
            E::Forge(kind) => {
                let frame = Command { kind, target: SERIAL, counter: STORED + 100 }
                    .sign(&mut aes(b"not the real key"))
                    .expect("infallible");
                let _ = receive(&mut n, &frame, &p);
            }
            E::Fix(f) => {
                let d = n.cut.fix(&fix(f), n.mode, n.now, &p);
                // The scheduler copies the flag into the crumb after a fix.
                n.crumb_fence_seen = n.cut.fence_seen_inside();
                apply(&mut n, d, Why::Rule);
            }
            E::Mode(m) => n.mode = m,
            E::BurnDone => {
                n.cut.burn_done(n.now, &p);
                n.burning = None;
            }
            E::Reset => {
                n.cut = Cutdown::boot(s.crumb_attempts, s.crumb_fence_seen, s.now, &p);
                n.burning = None;
            }
        }
        n
    }

    fn check(&self, s: &S) -> Result<(), String> {
        let p = policy();
        if s.cut.attempts() > p.attempts_max {
            return Err(format!("{} attempts", s.cut.attempts()));
        }
        if s.crumb_attempts != s.cut.attempts() {
            return Err(format!("crumb says {} attempts, the cutdown {}", s.crumb_attempts, s.cut.attempts()));
        }
        if s.burning.is_some() != s.cut.burning() {
            return Err("the gate and the cutdown disagree".into());
        }
        Ok(())
    }

    fn check_step(&self, from: &S, e: &E, to: &S) -> Result<(), String> {
        let started = from.burning.is_none() && to.burning.is_some();
        match e {
            E::Replay(_) | E::Forge(_) if started => Err(format!("{e:?} turned the gate on")),
            E::Send(Kind::Fire) if started => {
                if from.cut.armed(from.now) {
                    Ok(())
                } else {
                    Err("a fire outside an arm window turned the gate on".into())
                }
            }
            E::Fix(_) if started && from.mode != Mode::Flight => Err("a rule fired outside flight mode".into()),
            E::Reset if to.burning.is_some() => Err("the gate is on after a reset".into()),
            E::Tick | E::Mode(_) | E::BurnDone | E::Send(Kind::Arm | Kind::Disarm) if started => {
                Err(format!("{e:?} turned the gate on"))
            }
            _ => Ok(()),
        }
    }
}

#[test]
fn the_gate_turns_on_only_for_an_armed_fire_or_a_rule() {
    let m = Model;
    explore(&m)
        .assert_ok(&m)
        .assert_some(|s| s.burning == Some(Why::Command), "a command burn")
        .assert_some(|s| s.burning == Some(Why::Rule), "a rule burn")
        .assert_some(|s| s.cut.attempts() == 2 && s.burning.is_none(), "the attempts run out");
}

#[test]
fn a_replay_is_refused_by_the_counter() {
    let frame = Command { kind: Kind::Fire, target: SERIAL, counter: 3 }
        .sign(&mut aes(&KEY))
        .expect("infallible");
    assert!(Command::verify(&frame, SERIAL, 2, &mut aes(&KEY)).is_ok());
    assert_eq!(Command::verify(&frame, SERIAL, 3, &mut aes(&KEY)), Err(Refusal::Replayed));
}
