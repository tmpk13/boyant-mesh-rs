//! What to tell the receiver at power-up, and checking that it listened.
//!
//! [`Configurator`] is a pure state machine the firmware drives: it calls
//! [`Configurator::poll`] with the time, writes out whatever command comes
//! back, and passes every CASIC frame from the receiver to
//! [`Configurator::on_frame`]. The plan, in order:
//!
//! 1. CFG-MSG for each of the eight sentences: the ones to turn off first,
//!    which frees the line soonest, then the ones to turn on.
//! 2. CFG-RATE: the navigation interval.
//! 3. CFG-NAVX: the dynamic model, and nothing else.
//! 4. A CFG-NAVX query, and the model in its answer compared with the one
//!    set: phase 3's exit test is the model the receiver reports back, and
//!    an acknowledgment only says the command was received.
//! 5. Optionally CFG-CFG, saving it all to the receiver's flash, so a
//!    receiver that restarts on its own comes back configured.
//!
//! Each command waits for its reply ([`Plan::reply_timeout_ms`]); a command
//! that times out or is refused (ACK-NACK, "not received correctly") is
//! sent again, up to [`Plan::max_tries`] times in all. Then the step is
//! marked failed and the next one starts: a receiver that refuses one
//! setting still gets the others, and the failure is reported, not fatal.
//! Only one command is ever waiting for its reply, as the protocol
//! requires (CASIC V4.2.0.3 section 2.5).
//!
//! Replies are matched by the class and id they answer, which is all an
//! ACK carries. Eight CFG-MSG commands in a row share theirs, so a reply
//! that arrives after its command timed out could be taken for the next
//! command's. The default timeout is ten times the slowest acknowledgment
//! seen from an ATGM336H at 9600 baud (100 ms, Meshtastic PR 3610), and a
//! sentence left in the wrong state shows in the output stream.
//!
//! The receiver loses an unsaved configuration when it restarts, and says
//! when it does: it prints its product notices
//! ([`super::nmea::Txt::is_boot_banner`]). The firmware calls
//! [`Configurator::restart`] on each, and the plan starts over once the
//! notices have stopped for [`Plan::boot_quiet_ms`]: there are five or six
//! of them, and a command sent while the receiver is still printing them
//! could be lost or answered twice. A configurator made with
//! [`Configurator::new`] sends at its first poll, for a receiver that was
//! already running; one powered up with the board sees its notices first.
//!
//! Times are milliseconds in a wrapping `u32`; deadlines are compared by
//! signed difference, so the wrap is harmless.

use super::casic::{self, Ack, Command, DynamicModel, NavxConfig, NmeaMsg, OutputRates};

/// Eight sentences, the rate, the model, the read-back and the save.
pub const MAX_STEPS: usize = 12;

/// What to configure, and how patiently.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Plan {
    pub outputs: OutputRates,
    /// The navigation interval: 1000 is 1 Hz.
    pub nav_interval_ms: u16,
    pub dynamic_model: DynamicModel,
    /// Save to the receiver's flash at the end (CFG-CFG, all groups). Off
    /// by default: the plan runs at every power-up anyway, and each save
    /// is a flash write in the receiver.
    pub save: bool,
    /// Sends per command, the first included; 0 counts as 1.
    pub max_tries: u8,
    /// How long to wait for a reply before sending again.
    pub reply_timeout_ms: u32,
    /// After a restart, how long the receiver must stay silent about
    /// restarting before the plan starts over.
    pub boot_quiet_ms: u32,
}

impl Plan {
    /// The balloon's: [`OutputRates::BALLOON`] at 1 Hz, the airborne model
    /// for accelerations below 1 g, three tries of a second each, and half
    /// a second of quiet after the receiver's last boot notice (the notices
    /// take about 200 ms at 9600 baud).
    pub const BALLOON: Plan = Plan {
        outputs: OutputRates::BALLOON,
        nav_interval_ms: 1000,
        dynamic_model: DynamicModel::Airborne1g,
        save: false,
        max_tries: 3,
        reply_timeout_ms: 1000,
        boot_quiet_ms: 500,
    };
}

/// One command of the plan.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Step {
    /// CFG-MSG: print this sentence every `rate` epochs (0: never).
    Output { msg: NmeaMsg, rate: u8 },
    /// CFG-RATE.
    NavRate { interval_ms: u16 },
    /// CFG-NAVX with only the dynamic model applied.
    SetModel(DynamicModel),
    /// CFG-NAVX query.
    ReadModel,
    /// CFG-CFG save.
    Save,
}

impl Step {
    /// The bytes to send.
    pub fn command(&self) -> Command {
        match *self {
            Step::Output { msg, rate } => casic::cfg_msg(msg, u16::from(rate)),
            Step::NavRate { interval_ms } => casic::cfg_rate(interval_ms),
            Step::SetModel(model) => casic::cfg_navx(&NavxConfig::dynamic_model_only(model)),
            Step::ReadModel => casic::cfg_navx_query(),
            Step::Save => casic::cfg_cfg(casic::CFG_ALL, casic::CfgAction::Save),
        }
    }

    /// The class and id a reply to this step names.
    pub const fn message(&self) -> (u8, u8) {
        let id = match self {
            Step::Output { .. } => casic::ID_CFG_MSG,
            Step::NavRate { .. } => casic::ID_CFG_RATE,
            Step::SetModel(_) | Step::ReadModel => casic::ID_CFG_NAVX,
            Step::Save => casic::ID_CFG_CFG,
        };
        (casic::CLASS_CFG, id)
    }
}

/// How a step ended. `tries` counts the sends.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Outcome {
    /// Not finished yet.
    Pending,
    /// The receiver acknowledged it.
    Acked { tries: u8 },
    /// The query was answered; `model` is the dynamic model's number.
    Answered { tries: u8, model: u8 },
    /// Every try timed out.
    NoReply { tries: u8 },
    /// The last try was refused with ACK-NACK.
    Refused { tries: u8 },
}

impl Outcome {
    /// Whether the step ended without what it asked for.
    pub const fn failed(&self) -> bool {
        matches!(self, Outcome::NoReply { .. } | Outcome::Refused { .. })
    }
}

/// A step and how it went.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct StepReport {
    pub step: Step,
    pub outcome: Outcome,
}

/// The dynamic model read back, against the one set.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ModelCheck {
    /// The query has not been answered (yet, or at all).
    NotRead,
    /// The receiver reports the model the plan set.
    Matches,
    /// The receiver reports another model, by number.
    Differs { reported: u8 },
}

/// What the firmware should do next.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Action {
    /// Write this to the receiver now, then poll again.
    Send(Command),
    /// Nothing to send before `until_ms`: pass the receiver's frames to
    /// [`Configurator::on_frame`] meanwhile, and poll again by then.
    Wait { until_ms: u32 },
    /// The plan has run; [`Configurator::report`] says how it went.
    Done,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
enum Phase {
    /// The receiver has just restarted: nothing goes out before the
    /// deadline.
    Quiet {
        until_ms: u32,
    },
    /// The current step goes out at the next poll.
    Ready,
    /// The current step is out; its reply is due by the deadline.
    Waiting {
        deadline_ms: u32,
    },
    Done,
}

/// Runs a [`Plan`]; see the module documentation.
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Configurator {
    plan: Plan,
    steps: [StepReport; MAX_STEPS],
    len: usize,
    /// The step being run.
    index: usize,
    /// Sends of the current step so far.
    tries: u8,
    phase: Phase,
}

impl Configurator {
    pub fn new(plan: Plan) -> Configurator {
        let blank = StepReport {
            step: Step::ReadModel,
            outcome: Outcome::Pending,
        };
        let mut c = Configurator {
            plan,
            steps: [blank; MAX_STEPS],
            len: 0,
            index: 0,
            tries: 0,
            phase: Phase::Ready,
        };
        for off in [true, false] {
            for msg in NmeaMsg::ALL {
                let rate = plan.outputs.rate(msg);
                if (rate == 0) == off {
                    c.add(Step::Output { msg, rate });
                }
            }
        }
        c.add(Step::NavRate {
            interval_ms: plan.nav_interval_ms,
        });
        c.add(Step::SetModel(plan.dynamic_model));
        c.add(Step::ReadModel);
        if plan.save {
            c.add(Step::Save);
        }
        c
    }

    fn add(&mut self, step: Step) {
        if let Some(slot) = self.steps.get_mut(self.len) {
            *slot = StepReport {
                step,
                outcome: Outcome::Pending,
            };
            self.len += 1;
        }
    }

    /// Starts the plan over, every step pending, once the receiver has
    /// been quiet for [`Plan::boot_quiet_ms`] from `now_ms`: it has
    /// restarted. A command waiting for its reply is abandoned; the
    /// receiver that was sent it is gone.
    pub fn restart(&mut self, now_ms: u32) {
        for report in &mut self.steps[..self.len] {
            report.outcome = Outcome::Pending;
        }
        self.index = 0;
        self.tries = 0;
        self.phase = Phase::Quiet {
            until_ms: now_ms.wrapping_add(self.plan.boot_quiet_ms),
        };
    }

    pub fn plan(&self) -> &Plan {
        &self.plan
    }

    /// What to do now.
    pub fn poll(&mut self, now_ms: u32) -> Action {
        if let Phase::Quiet { until_ms } = self.phase {
            if !reached(now_ms, until_ms) {
                return Action::Wait { until_ms };
            }
            self.phase = Phase::Ready;
        }
        if let Phase::Waiting { deadline_ms } = self.phase {
            if !reached(now_ms, deadline_ms) {
                return Action::Wait {
                    until_ms: deadline_ms,
                };
            }
            if self.tries >= self.max_tries() {
                self.finish(Outcome::NoReply { tries: self.tries });
            } else {
                self.phase = Phase::Ready;
            }
        }
        match self.phase {
            Phase::Ready => match self.current() {
                Some(step) => {
                    self.tries = self.tries.saturating_add(1);
                    let deadline_ms = now_ms.wrapping_add(self.plan.reply_timeout_ms);
                    self.phase = Phase::Waiting { deadline_ms };
                    Action::Send(step.command())
                }
                None => {
                    self.phase = Phase::Done;
                    Action::Done
                }
            },
            Phase::Waiting { deadline_ms } => Action::Wait {
                until_ms: deadline_ms,
            },
            Phase::Quiet { until_ms } => Action::Wait { until_ms },
            Phase::Done => Action::Done,
        }
    }

    /// Takes a frame from the receiver. Anything that is not the reply to
    /// the command waiting is ignored.
    pub fn on_frame(&mut self, frame: &casic::Frame<'_>) {
        if !matches!(self.phase, Phase::Waiting { .. }) {
            return;
        }
        let Some(step) = self.current() else {
            return;
        };
        let tries = self.tries;
        if let Some(ack) = Ack::parse(frame) {
            if (ack.class, ack.id) != step.message() {
                return;
            }
            if !ack.accepted {
                if tries >= self.max_tries() {
                    self.finish(Outcome::Refused { tries });
                } else {
                    self.phase = Phase::Ready;
                }
            } else if step != Step::ReadModel {
                // A query is done when its answer arrives, not its ACK.
                self.finish(Outcome::Acked { tries });
            }
        } else if step == Step::ReadModel
            && let Some(navx) = NavxConfig::parse(frame)
        {
            self.finish(Outcome::Answered {
                tries,
                model: navx.dynamic_model,
            });
        }
    }

    pub fn is_done(&self) -> bool {
        self.phase == Phase::Done
    }

    /// The steps and how each went, in plan order.
    pub fn steps(&self) -> &[StepReport] {
        &self.steps[..self.len]
    }

    /// The step being run, its index in [`Configurator::steps`] and the
    /// sends it has had; `None` once the plan has run.
    pub fn current_step(&self) -> Option<(usize, Step, u8)> {
        self.current().map(|step| (self.index, step, self.tries))
    }

    /// The deadline of the command waiting for its reply, if one is.
    pub fn waiting_until(&self) -> Option<u32> {
        match self.phase {
            Phase::Waiting { deadline_ms } => Some(deadline_ms),
            _ => None,
        }
    }

    /// When the next poll can do something: the reply deadline, or the end
    /// of the quiet after a restart. `None` when the next poll sends at
    /// once, or the plan has run.
    pub fn next_deadline(&self) -> Option<u32> {
        match self.phase {
            Phase::Waiting { deadline_ms } => Some(deadline_ms),
            Phase::Quiet { until_ms } => Some(until_ms),
            Phase::Ready | Phase::Done => None,
        }
    }

    /// The dynamic model the receiver reported, against the plan's.
    pub fn model_check(&self) -> ModelCheck {
        let answer = self.steps().iter().find_map(|r| match r.outcome {
            Outcome::Answered { model, .. } => Some(model),
            _ => None,
        });
        match answer {
            None => ModelCheck::NotRead,
            Some(model) if model == self.plan.dynamic_model.as_u8() => ModelCheck::Matches,
            Some(reported) => ModelCheck::Differs { reported },
        }
    }

    /// Steps that ended without what they asked for.
    pub fn failures(&self) -> usize {
        self.steps().iter().filter(|r| r.outcome.failed()).count()
    }

    /// Everything a report to the log needs.
    pub fn report(&self) -> Report {
        Report {
            steps: self.steps,
            len: self.len,
            model: self.model_check(),
            done: self.is_done(),
        }
    }

    fn current(&self) -> Option<Step> {
        if self.index < self.len {
            Some(self.steps[self.index].step)
        } else {
            None
        }
    }

    fn max_tries(&self) -> u8 {
        self.plan.max_tries.max(1)
    }

    fn finish(&mut self, outcome: Outcome) {
        if let Some(report) = self.steps.get_mut(self.index) {
            report.outcome = outcome;
        }
        self.index += 1;
        self.tries = 0;
        self.phase = if self.index < self.len {
            Phase::Ready
        } else {
            Phase::Done
        };
    }
}

/// A copy of how the plan went.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Report {
    steps: [StepReport; MAX_STEPS],
    len: usize,
    pub model: ModelCheck,
    /// Whether the plan had finished.
    pub done: bool,
}

impl Report {
    pub fn steps(&self) -> &[StepReport] {
        &self.steps[..self.len.min(MAX_STEPS)]
    }

    pub fn failures(&self) -> usize {
        self.steps().iter().filter(|r| r.outcome.failed()).count()
    }
}

/// Whether `now` is at or past `deadline`, across the `u32` wrap.
const fn reached(now_ms: u32, deadline_ms: u32) -> bool {
    now_ms.wrapping_sub(deadline_ms) as i32 >= 0
}
