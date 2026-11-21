//! Every way the receiver can answer the power-up configuration, and
//! whether the configurator keeps the protocol and always finishes.
//!
//! The receiver may answer the command waiting with ACK-ACK, ACK-NACK or,
//! for the dynamic model query, the answer (with the model set or another)
//! followed by its ACK; or stay silent until the reply window closes. Any
//! time it may also send a frame that answers nothing waiting (an ACK for a
//! message never sent, a NAV report, a model answer nobody asked for), and
//! once it may restart, which the firmware learns from its boot notices.
//! The model assumes a reply comes inside its window or never: a reply
//! later than the timeout is the residual risk the configurator's
//! documentation names.
//!
//! Checked:
//!
//! - never a second command while one is waiting for its reply (CASIC
//!   V4.2.0.3 section 2.5);
//! - a frame that answers nothing waiting changes nothing;
//! - a step ends acknowledged only on its own ACK, answered only on the
//!   answer, refused only on its last ACK-NACK and silent only when its
//!   last window closes; before its last try it is sent again;
//! - the model check reports the model the receiver answered with;
//! - from every state the plan can still run to the end.
//!
//! The configurator's next move depends on the step, its tries and its
//! deadline, not on how earlier steps ended, so states are told apart by
//! those (and by what the path has seen, for coverage): the walk stays in
//! the hundreds of states while covering every interleaving.

use boyant_proto::gnss::casic::{self, NavxConfig};
use boyant_proto::gnss::config::{Action, Configurator, ModelCheck, Outcome, Plan, Step};
use midair_explore::{Machine, explore};
use std::hash::{Hash, Hasher};

const T0: u32 = 1_000_000;
const PLAN: Plan = Plan::BALLOON;
/// The model the receiver reports when it did not take the one set.
const OTHER_MODEL: u8 = 0;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
enum Reply {
    Ack,
    Nak,
    /// The query's answer, then its ACK.
    Answer {
        right_model: bool,
    },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
enum Stray {
    /// An ACK naming CFG-TP, which is never sent.
    OtherAck,
    /// A NAV-PV report.
    NavReport,
    /// A dynamic model answer while no query is waiting.
    UnaskedAnswer,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
enum Event {
    /// The receiver answers the command waiting, inside its window.
    Reply(Reply),
    /// The window closes unanswered: time moves to the deadline.
    Expire,
    Stray(Stray),
    /// The receiver restarts.
    Restart,
}

const REFUSED: u8 = 1 << 0;
const SILENT: u8 = 1 << 1;
const MATCHED: u8 = 1 << 2;
const DIFFERED: u8 = 1 << 3;
const RESTARTED: u8 = 1 << 4;
const RETRIED: u8 = 1 << 5;

#[derive(Clone, Debug)]
struct S {
    cfg: Configurator,
    now: u32,
    /// The command waiting with its window open: its class and id, and
    /// whether it is a query.
    out: Option<((u8, u8), bool)>,
    /// A command went out while another's window was open.
    overlapped: bool,
    /// What this path has seen, for coverage.
    seen: u8,
}

type Key = (
    Option<(usize, Step, u8)>,
    Option<u32>,
    bool,
    Option<((u8, u8), bool)>,
    bool,
    u8,
);

impl S {
    fn key(&self) -> Key {
        (
            self.cfg.current_step(),
            self.cfg.next_deadline().map(|d| d.wrapping_sub(self.now)),
            self.cfg.is_done(),
            self.out,
            self.overlapped,
            self.seen,
        )
    }

    /// The firmware polls after every event and sends what it is told to.
    fn poll(&mut self) {
        if let Action::Send(command) = self.cfg.poll(self.now) {
            if self.out.is_some() {
                self.overlapped = true;
            }
            let f = casic::decode(command.as_bytes()).unwrap();
            self.out = Some(((f.class, f.id), f.payload.is_empty()));
            if let Action::Send(_) = self.cfg.poll(self.now) {
                self.overlapped = true;
            }
        }
    }

    fn deliver(&mut self, bytes: &[u8]) {
        self.cfg.on_frame(&casic::decode(bytes).unwrap());
    }
}

impl PartialEq for S {
    fn eq(&self, other: &Self) -> bool {
        self.key() == other.key()
    }
}

impl Eq for S {}

impl Hash for S {
    fn hash<H: Hasher>(&self, h: &mut H) {
        self.key().hash(h);
    }
}

fn frame(class: u8, id: u8, payload: &[u8]) -> Vec<u8> {
    let mut f = vec![0xBA, 0xCE];
    f.extend_from_slice(&(payload.len() as u16).to_le_bytes());
    f.extend_from_slice(&[class, id]);
    f.extend_from_slice(payload);
    f.extend_from_slice(&casic::checksum(class, id, payload).to_le_bytes());
    f
}

fn ack(message: (u8, u8), accepted: bool) -> Vec<u8> {
    frame(0x05, u8::from(accepted), &[message.0, message.1, 0, 0])
}

fn answer(model: u8) -> Vec<u8> {
    let navx = NavxConfig {
        dynamic_model: model,
        ..NavxConfig::default()
    };
    frame(0x06, 0x07, &navx.to_payload())
}

struct Model;

impl Machine for Model {
    type State = S;
    type Event = Event;

    fn initial(&self) -> Vec<S> {
        let mut s = S {
            cfg: Configurator::new(PLAN),
            now: T0,
            out: None,
            overlapped: false,
            seen: 0,
        };
        s.poll();
        vec![s]
    }

    fn events(&self, s: &S) -> Vec<Event> {
        let mut out = Vec::new();
        if let Some((_, query)) = s.out {
            out.push(Event::Reply(Reply::Ack));
            out.push(Event::Reply(Reply::Nak));
            if query {
                out.push(Event::Reply(Reply::Answer { right_model: true }));
                out.push(Event::Reply(Reply::Answer { right_model: false }));
            }
            out.push(Event::Expire);
        } else if s.cfg.next_deadline().is_some() {
            // Quiet after a restart: time passes.
            out.push(Event::Expire);
        }
        out.push(Event::Stray(Stray::OtherAck));
        out.push(Event::Stray(Stray::NavReport));
        if !matches!(s.out, Some((_, true))) {
            out.push(Event::Stray(Stray::UnaskedAnswer));
        }
        if s.seen & RESTARTED == 0 {
            out.push(Event::Restart);
        }
        out
    }

    fn step(&self, s: &S, e: &Event) -> S {
        let mut t = s.clone();
        let before: Vec<Outcome> = s.cfg.steps().iter().map(|r| r.outcome).collect();
        match *e {
            Event::Reply(reply) => {
                let (message, query) = t.out.take().unwrap();
                match reply {
                    Reply::Ack => {
                        t.deliver(&ack(message, true));
                        if query {
                            // The answer comes before the ACK; an ACK
                            // alone leaves the configurator waiting for it
                            // until the deadline.
                            t.out = Some((message, query));
                        }
                    }
                    Reply::Nak => t.deliver(&ack(message, false)),
                    Reply::Answer { right_model } => {
                        let model = if right_model {
                            PLAN.dynamic_model.as_u8()
                        } else {
                            OTHER_MODEL
                        };
                        t.deliver(&answer(model));
                        t.deliver(&ack(message, true));
                    }
                }
            }
            Event::Expire => {
                t.now = t.cfg.next_deadline().unwrap();
                t.out = None;
            }
            Event::Stray(Stray::OtherAck) => t.deliver(&ack((0x06, 0x03), true)),
            Event::Stray(Stray::NavReport) => t.deliver(&frame(0x01, 0x03, &[0; 80])),
            Event::Stray(Stray::UnaskedAnswer) => t.deliver(&answer(PLAN.dynamic_model.as_u8())),
            Event::Restart => {
                t.cfg.restart(t.now);
                t.out = None;
                t.seen |= RESTARTED;
            }
        }
        t.poll();
        for (old, new) in before.iter().zip(t.cfg.steps()) {
            if *old == Outcome::Pending {
                t.seen |= match new.outcome {
                    Outcome::Refused { .. } => REFUSED,
                    Outcome::NoReply { .. } => SILENT,
                    _ => 0,
                };
            }
        }
        if t.cfg.current_step().is_some_and(|(_, _, tries)| tries > 1) {
            t.seen |= RETRIED;
        }
        t.seen |= match t.cfg.model_check() {
            ModelCheck::Matches => MATCHED,
            ModelCheck::Differs { .. } => DIFFERED,
            ModelCheck::NotRead => 0,
        };
        t
    }

    fn check(&self, s: &S) -> Result<(), String> {
        if s.overlapped {
            return Err("a command went out while another was waiting for its reply".into());
        }
        if s.cfg.waiting_until().is_some() != s.out.is_some() {
            return Err(format!(
                "waiting {:?} but command out {:?}",
                s.cfg.waiting_until(),
                s.out
            ));
        }
        if let Some((_, _, tries)) = s.cfg.current_step()
            && tries > PLAN.max_tries
        {
            return Err(format!("{tries} tries"));
        }
        if s.cfg.is_done() != s.cfg.current_step().is_none() {
            return Err("done but a step left, or the reverse".into());
        }
        Ok(())
    }

    fn check_step(&self, from: &S, e: &Event, to: &S) -> Result<(), String> {
        if let Event::Stray(_) = e {
            return if from.cfg == to.cfg {
                Ok(())
            } else {
                Err("a stray frame changed the configurator".into())
            };
        }
        if let Event::Restart = e {
            if to.cfg.steps().iter().any(|r| r.outcome != Outcome::Pending) {
                return Err("a restart kept an outcome".into());
            }
            // Nothing goes out until the receiver has been quiet a while.
            return if to.cfg.current_step().map(|(i, _, n)| (i, n)) == Some((0, 0))
                && to.out.is_none()
                && to.cfg.next_deadline() == Some(to.now.wrapping_add(PLAN.boot_quiet_ms))
            {
                Ok(())
            } else {
                Err("a restart did not wait before starting over".into())
            };
        }
        let Some((index, step, tries)) = from.cfg.current_step() else {
            return Err("an answer or a timeout with nothing waiting".into());
        };
        let outcome = to.cfg.steps()[index].outcome;
        let advanced = to.cfg.current_step().map(|(i, _, _)| i) != Some(index);
        let resent = to.cfg.current_step() == Some((index, step, tries + 1));
        let last = tries >= PLAN.max_tries;
        let ok = match *e {
            Event::Reply(Reply::Ack) if step == Step::ReadModel => !advanced && from.cfg == to.cfg,
            Event::Reply(Reply::Ack) => advanced && outcome == Outcome::Acked { tries },
            Event::Reply(Reply::Nak) if last => advanced && outcome == Outcome::Refused { tries },
            Event::Reply(Reply::Nak) => resent && outcome == Outcome::Pending,
            Event::Reply(Reply::Answer { right_model }) => {
                let model = if right_model {
                    PLAN.dynamic_model.as_u8()
                } else {
                    OTHER_MODEL
                };
                let check = if right_model {
                    ModelCheck::Matches
                } else {
                    ModelCheck::Differs { reported: model }
                };
                advanced
                    && outcome == Outcome::Answered { tries, model }
                    && to.cfg.model_check() == check
            }
            Event::Expire if last => advanced && outcome == Outcome::NoReply { tries },
            Event::Expire => resent && outcome == Outcome::Pending,
            Event::Stray(_) | Event::Restart => true,
        };
        if ok {
            Ok(())
        } else {
            Err(format!(
                "step {index} {step:?} try {tries}: {e:?} gave {outcome:?}"
            ))
        }
    }

    fn describe(&self, s: &S) -> String {
        format!(
            "{:?} waiting {:?} out {:?} seen {:#04x}",
            s.cfg.current_step(),
            s.cfg.waiting_until(),
            s.out,
            s.seen
        )
    }
}

#[test]
fn gnss_configuration_keeps_the_protocol_and_always_finishes() {
    let explored = explore(&Model);
    explored
        .assert_ok(&Model)
        .assert_always_reachable(&Model, |s| s.cfg.is_done(), "the plan has run")
        .assert_some(
            |s| s.cfg.is_done() && s.seen == MATCHED,
            "every step answered the first time",
        )
        .assert_some(|s| s.seen & REFUSED != 0, "a step refused for good")
        .assert_some(|s| s.seen & SILENT != 0, "a step that never got a reply")
        .assert_some(|s| s.seen & RETRIED != 0, "a command sent again")
        .assert_some(
            |s| s.seen & DIFFERED != 0,
            "the receiver reporting another model",
        )
        .assert_some(
            |s| s.seen & RESTARTED != 0 && s.cfg.is_done(),
            "a restart, then the plan finished",
        );
    // About 600 states: every step, try and window, by what the path saw.
    assert!(
        (300..100_000).contains(&explored.len()),
        "{} states",
        explored.len()
    );
}
