// Ported from AltOS 1.9.22 src/drivers/ao_cc1200.c, Copyright (C) 2012
// Keith Packard <keithp@keithp.com>; GPL-2.0-or-later.

//! The driver's decisions, as a pure step function.
//!
//! [`Sequencer::next`] takes what the last action observed - a status byte,
//! a register value, whether the end-of-packet edge came - and returns the
//! next action. It has no clock, no bus and no generics, so the async
//! driver ([`crate::Cc1200`]) and the exhaustive model in
//! `tests/statespace_driver.rs` run this same code: the model answers every
//! action with every class of reply a chip could give, garbage included,
//! and checks that every operation ends with the chip in IDLE or SLEEP or
//! reset by RADIO_RST, that no answer sends it round a loop, and that the
//! longest operation stays inside [`MAX_STEPS`] actions.
//!
//! An operation runs in three parts, as AltOS's do:
//!
//! 1. Prologue. An unconfigured chip is configured (AltOS's
//!    `ao_radio_setup`, ao_cc1200.c:671-689: part number, SRES, the
//!    register tables, `ao_radio_idle`). A configured one is woken from
//!    SLEEP: CS held low and SNOP clocked until CHIP_RDYn reads low, since
//!    the SO pin belongs to the SPI peripheral and cannot be watched
//!    (SWRU346B sections 3.1.2 and 9.3). Either way the chip is brought to
//!    IDLE and every configured register is read back and compared.
//! 2. Body: AltOS's `ao_radio_send`, `ao_radio_recv`, `ao_radio_rdf` and
//!    `ao_radio_test_on` (ao_cc1200.c:904-913, 1019-1118, 800-808, 841-867).
//! 3. Epilogue: AltOS's `ao_radio_idle` (SIDLE until IDLE, recovering the
//!    FIFO error states with SFTX and SFRX, then flushing both FIFOs and
//!    calibrating, ao_cc1200.c:231-248), and then, unlike AltOS, SPWD: the
//!    chip sleeps between operations.
//!
//! Every wait is bounded, where AltOS has two that are not: the SIDLE loop
//! (ao_cc1200.c:234-242) is [`IDLE_STROBES`] strobes, and the end of a
//! packet is waited for its airtime plus a margin ([`crate::timing`]), not
//! forever (ao_cc1200.c:794). An expired bound, or a failed SPI transfer,
//! pulses RADIO_RST and configures the chip again; a second fault while
//! doing that pulses RADIO_RST once more and gives up, leaving the chip in
//! its reset state: IDLE, PA off.

use crate::error::{Error, Op, RxFailure, Wait};
use crate::regs::{MODEM_STATUS1_SYNC_FOUND, Reg, State, Status, Strobe, marc_status1};
use crate::setup::{Mismatch, Mode, PartNumber};

/// Wake polls: each holds CS low [`WAKE_HOLD_NS`] and clocks SNOP. 20 x
/// 100 us is 2 ms, eight times the crystal's typical 0.24 ms start-up from
/// power-down (SWRS123D section 4.13).
pub const WAKE_POLLS: u8 = 20;
pub const WAKE_HOLD_NS: u32 = 100_000;
/// How long CS stays low after SRES, which wants CS held until SO falls
/// (SWRU346B section 3.2.2, figure 5); readiness is then polled as for a
/// wake.
pub const SRES_HOLD_NS: u32 = 100_000;
/// SIDLE strobes before the chip counts as stuck, [`IDLE_RETRY_US`] apart
/// after the first: about 1 ms, three times the slowest RX/TX-to-IDLE
/// transition with calibration (237 us, SWRS123D section 4.13).
pub const IDLE_STROBES: u8 = 10;
pub const IDLE_RETRY_US: u32 = 100;
/// Status polls after SCAL, [`CAL_POLL_US`] apart: 2 ms, six times the
/// 314 us SCAL takes (SWRS123D section 4.13).
pub const CAL_POLLS: u8 = 20;
pub const CAL_POLL_US: u32 = 100;
/// MARC_STATUS1 reads after an end-of-packet edge before giving up on an
/// outcome. AltOS re-reads it without bound (ao_cc1200.c:1059-1062).
pub const MARC_READS: u8 = 4;
pub const MARC_RETRY_US: u32 = 100;
/// How long RADIO_RST is held low. SWRS123D gives no minimum; 1 ms is
/// generous.
pub const RESET_LOW_US: u32 = 1_000;
/// Bytes a received packet leaves in the RX FIFO: 32 and the RSSI and
/// LQI/CRC status bytes (SWRU346B tables 23 and 24).
pub const RX_BYTES: u8 = 34;
/// The most actions the driver lets an operation take, whatever the chip
/// answers. `tests/statespace_driver.rs` walks every answer and shows the
/// longest operation stays well below it; the driver still stops there,
/// pulses RADIO_RST and reports [`Wait::Steps`].
pub const MAX_STEPS: u16 = 320;

/// An operation and its parameters.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Request {
    /// Part number check, SRES, AltOS's configuration, readback, SLEEP.
    Configure,
    /// RADIO_RST, then [`Request::Configure`].
    HardReset,
    /// Wake from SLEEP, read back, stay in IDLE.
    Wake,
    /// IDLE, flush, calibrate, SLEEP.
    Sleep,
    /// Send the 32-byte packet the driver holds; wait at most `bound_ms`
    /// for its end.
    Transmit { bound_ms: u32 },
    /// Listen `window_ms` for a sync word; once one is seen, wait at most
    /// `bound_ms` for the end of the packet.
    Receive { window_ms: u32, bound_ms: u32 },
    /// Send the RDF tone, `len` bytes of 0x55; wait at most `bound_ms`.
    Rdf { len: u8, bound_ms: u32 },
    /// Hold the CW test carrier `hold_ms`.
    Cw { hold_ms: u32 },
}

impl Request {
    pub const fn op(self) -> Op {
        match self {
            Request::Configure => Op::Configure,
            Request::HardReset => Op::HardReset,
            Request::Wake => Op::Wake,
            Request::Sleep => Op::Sleep,
            Request::Transmit { .. } => Op::Transmit,
            Request::Receive { .. } => Op::Receive,
            Request::Rdf { .. } => Op::Rdf,
            Request::Cw { .. } => Op::Cw,
        }
    }
}

/// What the driver knows about the chip between operations.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ChipState {
    /// Not configured since power-up or since a reset that could not be
    /// followed by a configuration: the next operation configures first.
    Unconfigured,
    /// Configured and told to SLEEP.
    Asleep,
    /// Configured, awake in IDLE.
    Awake,
}

/// What a successful operation produced.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Value {
    None,
    /// The part that answered the configuration.
    Part(PartNumber),
    /// A packet is in the driver's buffer.
    Packet,
    /// The receive window closed without a sync word.
    NoPacket,
}

/// How an operation ended.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Finish {
    pub result: Result<Value, Error>,
    pub chip: ChipState,
    pub part: Option<PartNumber>,
}

/// The next thing the driver does, and the observation it reports back.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Action {
    /// Hold CS low [`WAKE_HOLD_NS`], then clock SNOP. Observes `Status`.
    WakePoll,
    /// Wait `wait_us` (if not zero), then send the strobe. Observes the
    /// `Status` byte shifted out with it, which shows the state before the
    /// strobe acts.
    Strobe { strobe: Strobe, wait_us: u32 },
    /// Wait `wait_us` (if not zero), then read one register. Observes
    /// `Value`.
    Read { reg: Reg, wait_us: u32 },
    /// Strobe SRES and hold CS low [`SRES_HOLD_NS`]. Observes `Status`.
    SoftReset,
    /// Write the whole configuration for the part
    /// ([`crate::setup::configure_writes`]). Observes `Done`.
    WriteConfig(PartNumber),
    /// Burst-read every configured register and compare. Observes
    /// `Readback`.
    Readback,
    /// Write what the mode needs ([`crate::setup::mode_writes`]). Observes
    /// `Done`.
    SetMode(Mode),
    /// Write the 32-byte packet into the TX FIFO. Observes `Status`.
    LoadPacket,
    /// Write `len` bytes of the RDF value into the TX FIFO. Observes
    /// `Status`.
    LoadTone { len: u8 },
    /// Wait at most `ms` for GPIO2 to fall. Observes `Edge`.
    WaitEdge { ms: u32 },
    /// Read GPIO2's level. Observes `Pin`.
    SamplePin,
    /// Read the packet and its two status bytes from the RX FIFO. Observes
    /// `Status`.
    ReadPacket,
    /// Keep transmitting for `ms`. Observes `Done`.
    Hold { ms: u32 },
    /// Pull RADIO_RST low [`RESET_LOW_US`], then release it. Observes
    /// `Done`.
    ResetPulse,
    /// The operation is over.
    Done(Finish),
}

/// What an action observed.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Obs {
    /// Nothing yet: the first call.
    Start,
    /// A chip status byte.
    Status(u8),
    /// A register value.
    Value(u8),
    /// Whether GPIO2 fell before the timeout.
    Edge(bool),
    /// GPIO2 is high.
    Pin(bool),
    /// The readback: the first register that differs, if any.
    Readback(Option<Mismatch>),
    /// The action finished.
    Done,
    /// The SPI transfer failed.
    Bus,
}

/// What MARC_STATUS1 says about a receive, AltOS's switch at
/// ao_cc1200.c:1039-1063 (SWRU346B table 11).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum MarcOutcome {
    /// RX_FINISHED, or a packet the chip flagged for its address or CRC:
    /// AltOS fetches it either way and the caller reads the CRC bit.
    Packet,
    /// The receive failed: AltOS idles the radio and returns failure.
    Failed(RxFailure),
    /// Anything else: AltOS keeps waiting.
    Continue,
}

/// AltOS's MARC_STATUS1 table.
pub const fn marc_outcome(value: u8) -> MarcOutcome {
    match value {
        marc_status1::RX_FINISHED | marc_status1::ADDRESS | marc_status1::CRC => {
            MarcOutcome::Packet
        }
        marc_status1::RX_TIMEOUT => MarcOutcome::Failed(RxFailure::Timeout),
        marc_status1::RX_TERMINATION => MarcOutcome::Failed(RxFailure::Termination),
        marc_status1::EWOR_SYNC_LOST => MarcOutcome::Failed(RxFailure::EworSyncLost),
        marc_status1::MAXIMUM_LENGTH => MarcOutcome::Failed(RxFailure::MaximumLength),
        marc_status1::RX_FIFO_OVERFLOW => MarcOutcome::Failed(RxFailure::FifoOverflow),
        marc_status1::RX_FIFO_UNDERFLOW => MarcOutcome::Failed(RxFailure::FifoUnderflow),
        _ => MarcOutcome::Continue,
    }
}

/// Where the settle routine (SIDLE until IDLE, flush both FIFOs) goes next.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Then {
    /// Read back, then the body: the prologue of a configured chip.
    Verify,
    /// Calibrate, read back, then the body or SLEEP: configuring.
    CalVerify,
    /// Calibrate, then SLEEP: the epilogue.
    CalSleep,
}

/// Where a sequence stands: the action it last issued.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Stage {
    Start,
    /// RADIO_RST pulsed: configure next, or (`last`) give up.
    Reset {
        last: bool,
    },
    CfgWake {
        polls: u8,
    },
    CfgPart,
    CfgSres,
    CfgSettle {
        polls: u8,
    },
    CfgWrite,
    Wake {
        polls: u8,
    },
    /// SIDLE number `tries` (from 0) issued.
    Idle {
        then: Then,
        tries: u8,
    },
    /// SFTX or SFRX issued inside the SIDLE loop.
    IdleFlush {
        then: Then,
        tries: u8,
    },
    FlushTx {
        then: Then,
    },
    FlushRx {
        then: Then,
    },
    Calibrate {
        then: Then,
    },
    CalPoll {
        then: Then,
        polls: u8,
    },
    Readback,
    Spwd,
    SetMode,
    Load,
    Go,
    WaitTx,
    Hold,
    WaitRx {
        stretched: bool,
    },
    Modem,
    Pin {
        sync: bool,
    },
    Marc {
        reads: u8,
        timed_out: bool,
    },
    Count,
    Fifo,
    Done,
}

/// One operation's decisions. Build it with [`Sequencer::new`], call
/// [`Sequencer::next`] with [`Obs::Start`], then with what each action
/// observed, until it returns [`Action::Done`].
///
/// It keeps no step count: every loop carries its own counter, so two
/// sequences in the same state decide the same from there on, and the
/// state-space model can merge them.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Sequencer {
    request: Request,
    chip: ChipState,
    part: Option<PartNumber>,
    stage: Stage,
    configuring: bool,
    recovering: bool,
    body_done: bool,
    tx_fifo_error: bool,
    value: Value,
    error: Option<Error>,
    finish: Option<Finish>,
}

/// The status byte in an observation, if it carries one.
fn status_of(obs: Obs) -> Option<Status> {
    match obs {
        Obs::Status(b) => Some(Status(b)),
        _ => None,
    }
}

impl Sequencer {
    /// A sequence for `request`, given what the driver knows of the chip.
    pub const fn new(request: Request, chip: ChipState, part: Option<PartNumber>) -> Self {
        Sequencer {
            request,
            chip,
            part,
            stage: Stage::Start,
            configuring: false,
            recovering: false,
            body_done: false,
            tx_fifo_error: false,
            value: Value::None,
            error: None,
            finish: None,
        }
    }

    pub const fn request(&self) -> Request {
        self.request
    }

    pub const fn stage(&self) -> Stage {
        self.stage
    }

    /// How the operation ended, once it has.
    pub const fn finish(&self) -> Option<Finish> {
        self.finish
    }

    /// Whether a fault has sent the sequence through RADIO_RST.
    pub const fn recovering(&self) -> bool {
        self.recovering
    }

    /// The next action, given what the last one observed.
    pub fn next(&mut self, obs: Obs) -> Action {
        if let Some(finish) = self.finish {
            return Action::Done(finish);
        }
        let op = self.request.op();
        if obs == Obs::Bus && !matches!(self.stage, Stage::Start | Stage::Reset { .. }) {
            return self.fault(Error::Bus { op });
        }
        match self.stage {
            Stage::Start => self.begin(),
            Stage::Reset { last: true } => self.end(ChipState::Unconfigured),
            Stage::Reset { last: false } => self.configure(),
            Stage::CfgWake { polls } => match status_of(obs) {
                Some(s) if s.ready() => {
                    self.stage = Stage::CfgPart;
                    Action::Read {
                        reg: Reg::PARTNUMBER,
                        wait_us: 0,
                    }
                }
                Some(_) => self.poll_again(polls, |polls| Stage::CfgWake { polls }),
                None => self.fault(Error::Bus { op }),
            },
            Stage::CfgPart => match obs {
                Obs::Value(v) => match PartNumber::from_register(v) {
                    Some(part) => {
                        self.part = Some(part);
                        self.stage = Stage::CfgSres;
                        Action::SoftReset
                    }
                    None => self.fault(Error::PartNumber(v)),
                },
                _ => self.fault(Error::Bus { op }),
            },
            Stage::CfgSres => {
                self.stage = Stage::CfgSettle { polls: 0 };
                Action::WakePoll
            }
            Stage::CfgSettle { polls } => match (status_of(obs), self.part) {
                (Some(s), Some(part)) if s.ready() => {
                    self.stage = Stage::CfgWrite;
                    Action::WriteConfig(part)
                }
                (Some(_), Some(_)) => self.poll_again(polls, |polls| Stage::CfgSettle { polls }),
                _ => self.fault(Error::Bus { op }),
            },
            Stage::CfgWrite => self.settle(Then::CalVerify),
            Stage::Wake { polls } => match status_of(obs) {
                Some(s) if s.ready() => self.settle(Then::Verify),
                Some(_) => self.poll_again(polls, |polls| Stage::Wake { polls }),
                None => self.fault(Error::Bus { op }),
            },
            Stage::Idle { then, tries } => match status_of(obs) {
                Some(s) => self.idle_step(s, then, tries),
                None => self.fault(Error::Bus { op }),
            },
            Stage::IdleFlush { then, tries } => {
                self.stage = Stage::Idle { then, tries };
                Action::Strobe {
                    strobe: Strobe::Sidle,
                    wait_us: 0,
                }
            }
            Stage::FlushTx { then } => {
                self.stage = Stage::FlushRx { then };
                Action::Strobe {
                    strobe: Strobe::Sfrx,
                    wait_us: 0,
                }
            }
            Stage::FlushRx { then } => match then {
                Then::Verify => {
                    self.stage = Stage::Readback;
                    Action::Readback
                }
                Then::CalVerify | Then::CalSleep => {
                    self.stage = Stage::Calibrate { then };
                    Action::Strobe {
                        strobe: Strobe::Scal,
                        wait_us: 0,
                    }
                }
            },
            Stage::Calibrate { then } => {
                self.stage = Stage::CalPoll { then, polls: 0 };
                Action::Strobe {
                    strobe: Strobe::Snop,
                    wait_us: CAL_POLL_US,
                }
            }
            Stage::CalPoll { then, polls } => match status_of(obs) {
                Some(s) if s.ready_idle() => match then {
                    Then::CalSleep => self.sleep_now(),
                    Then::Verify | Then::CalVerify => {
                        self.stage = Stage::Readback;
                        Action::Readback
                    }
                },
                Some(_) => {
                    let polls = polls.saturating_add(1);
                    if polls >= CAL_POLLS {
                        return self.fault(Error::Timeout {
                            op,
                            wait: Wait::Calibration,
                        });
                    }
                    self.stage = Stage::CalPoll { then, polls };
                    Action::Strobe {
                        strobe: Strobe::Snop,
                        wait_us: CAL_POLL_US,
                    }
                }
                None => self.fault(Error::Bus { op }),
            },
            Stage::Readback => match obs {
                Obs::Readback(None) => {
                    self.configuring = false;
                    self.after_verify()
                }
                Obs::Readback(Some(m)) => {
                    if self.configuring {
                        self.fault(Error::Readback(m))
                    } else {
                        self.fail(Error::Readback(m))
                    }
                }
                _ => self.fault(Error::Bus { op }),
            },
            Stage::Spwd => match status_of(obs) {
                Some(s) if s.ready_idle() => self.end(ChipState::Asleep),
                Some(_) => self.fault(Error::Timeout {
                    op,
                    wait: Wait::Sleep,
                }),
                None => self.fault(Error::Bus { op }),
            },
            Stage::SetMode => match self.request {
                Request::Transmit { .. } => {
                    self.stage = Stage::Load;
                    Action::LoadPacket
                }
                Request::Rdf { len, .. } => {
                    self.stage = Stage::Load;
                    Action::LoadTone { len }
                }
                Request::Receive { .. } => {
                    self.stage = Stage::Go;
                    Action::Strobe {
                        strobe: Strobe::Srx,
                        wait_us: 0,
                    }
                }
                _ => {
                    self.stage = Stage::Go;
                    Action::Strobe {
                        strobe: Strobe::Stx,
                        wait_us: 0,
                    }
                }
            },
            Stage::Load => {
                self.stage = Stage::Go;
                Action::Strobe {
                    strobe: Strobe::Stx,
                    wait_us: 0,
                }
            }
            Stage::Go => match self.request {
                Request::Transmit { bound_ms } | Request::Rdf { bound_ms, .. } => {
                    self.stage = Stage::WaitTx;
                    Action::WaitEdge { ms: bound_ms }
                }
                Request::Cw { hold_ms } => {
                    self.stage = Stage::Hold;
                    Action::Hold { ms: hold_ms }
                }
                Request::Receive { window_ms, .. } => {
                    self.stage = Stage::WaitRx { stretched: false };
                    Action::WaitEdge { ms: window_ms }
                }
                _ => self.fault(Error::Bus { op }),
            },
            Stage::WaitTx => match obs {
                Obs::Edge(true) => {
                    self.body_done = true;
                    self.settle(Then::CalSleep)
                }
                Obs::Edge(false) => self.fault(Error::Timeout {
                    op,
                    wait: Wait::EndOfPacket,
                }),
                _ => self.fault(Error::Bus { op }),
            },
            Stage::Hold => {
                self.body_done = true;
                self.settle(Then::CalSleep)
            }
            Stage::WaitRx { stretched } => match obs {
                Obs::Edge(true) => self.read_marc(0, false),
                Obs::Edge(false) if stretched => self.read_marc(0, true),
                Obs::Edge(false) => {
                    // The window closed. AltOS meant to keep waiting if a
                    // sync word had been seen (ao_cc1200.c:1066-1092),
                    // though in 1.9.22 its loop breaks on the timeout first.
                    self.stage = Stage::Modem;
                    Action::Read {
                        reg: Reg::MODEM_STATUS1,
                        wait_us: 0,
                    }
                }
                _ => self.fault(Error::Bus { op }),
            },
            Stage::Modem => match obs {
                Obs::Value(v) => {
                    self.stage = Stage::Pin {
                        sync: v & (1 << MODEM_STATUS1_SYNC_FOUND) != 0,
                    };
                    Action::SamplePin
                }
                _ => self.fault(Error::Bus { op }),
            },
            Stage::Pin { sync } => match (obs, self.request) {
                // GPIO2 high is PKT_SYNC_RXTX asserted: a packet is under
                // way even if the sync flag says otherwise.
                (Obs::Pin(high), Request::Receive { bound_ms, .. }) if sync || high => {
                    self.stage = Stage::WaitRx { stretched: true };
                    Action::WaitEdge { ms: bound_ms }
                }
                (Obs::Pin(_), _) => {
                    self.value = Value::NoPacket;
                    self.body_done = true;
                    self.settle(Then::CalSleep)
                }
                _ => self.fault(Error::Bus { op }),
            },
            Stage::Marc { reads, timed_out } => match obs {
                Obs::Value(v) => match marc_outcome(v) {
                    MarcOutcome::Packet => {
                        self.stage = Stage::Count;
                        Action::Read {
                            reg: Reg::NUM_RXBYTES,
                            wait_us: 0,
                        }
                    }
                    MarcOutcome::Failed(f) => self.fail(Error::Receive(f)),
                    MarcOutcome::Continue if timed_out => self.fault(Error::Timeout {
                        op,
                        wait: Wait::EndOfPacket,
                    }),
                    MarcOutcome::Continue => {
                        let reads = reads.saturating_add(1);
                        if reads >= MARC_READS {
                            return self.fail(Error::Receive(RxFailure::NoOutcome(v)));
                        }
                        self.stage = Stage::Marc { reads, timed_out };
                        Action::Read {
                            reg: Reg::MARC_STATUS1,
                            wait_us: MARC_RETRY_US,
                        }
                    }
                },
                _ => self.fault(Error::Bus { op }),
            },
            Stage::Count => match obs {
                Obs::Value(RX_BYTES) => {
                    self.stage = Stage::Fifo;
                    Action::ReadPacket
                }
                Obs::Value(n) => self.fail(Error::Receive(RxFailure::Length(n))),
                _ => self.fault(Error::Bus { op }),
            },
            Stage::Fifo => {
                self.value = Value::Packet;
                self.body_done = true;
                self.settle(Then::CalSleep)
            }
            // `finish` is set whenever the stage is Done; this arm only
            // keeps the match whole.
            Stage::Done => self.end(ChipState::Unconfigured),
        }
    }

    fn begin(&mut self) -> Action {
        match (self.request, self.chip) {
            (Request::HardReset, _) => {
                self.stage = Stage::Reset { last: false };
                Action::ResetPulse
            }
            (Request::Sleep, ChipState::Asleep) => self.end(ChipState::Asleep),
            (Request::Sleep, ChipState::Awake) => {
                self.body_done = true;
                self.settle(Then::CalSleep)
            }
            (Request::Configure, _) | (_, ChipState::Unconfigured) => self.configure(),
            _ => {
                self.stage = Stage::Wake { polls: 0 };
                Action::WakePoll
            }
        }
    }

    fn configure(&mut self) -> Action {
        self.configuring = true;
        self.part = None;
        self.stage = Stage::CfgWake { polls: 0 };
        Action::WakePoll
    }

    /// One more wake poll, or the fault once [`WAKE_POLLS`] have failed.
    fn poll_again(&mut self, polls: u8, stage: fn(u8) -> Stage) -> Action {
        let polls = polls.saturating_add(1);
        if polls >= WAKE_POLLS {
            return self.fault(Error::Timeout {
                op: self.request.op(),
                wait: Wait::Ready,
            });
        }
        self.stage = stage(polls);
        Action::WakePoll
    }

    /// Enter AltOS's `ao_radio_idle`: SIDLE until IDLE.
    fn settle(&mut self, then: Then) -> Action {
        self.stage = Stage::Idle { then, tries: 0 };
        Action::Strobe {
            strobe: Strobe::Sidle,
            wait_us: 0,
        }
    }

    /// One turn of the SIDLE loop, ao_cc1200.c:234-242, bounded.
    fn idle_step(&mut self, s: Status, then: Then, tries: u8) -> Action {
        if s.ready_idle() {
            // ao_cc1200.c:243-245: flush both FIFOs.
            self.stage = Stage::FlushTx { then };
            return Action::Strobe {
                strobe: Strobe::Sftx,
                wait_us: 0,
            };
        }
        let tries = tries.saturating_add(1);
        if tries >= IDLE_STROBES {
            return self.fault(Error::Timeout {
                op: self.request.op(),
                wait: Wait::Idle,
            });
        }
        match (s.ready(), s.state()) {
            (true, State::TxFifoError) => {
                if self.body_done
                    && matches!(self.request, Request::Transmit { .. } | Request::Rdf { .. })
                {
                    self.tx_fifo_error = true;
                }
                self.stage = Stage::IdleFlush { then, tries };
                Action::Strobe {
                    strobe: Strobe::Sftx,
                    wait_us: 0,
                }
            }
            (true, State::RxFifoError) => {
                self.stage = Stage::IdleFlush { then, tries };
                Action::Strobe {
                    strobe: Strobe::Sfrx,
                    wait_us: 0,
                }
            }
            _ => {
                self.stage = Stage::Idle { then, tries };
                Action::Strobe {
                    strobe: Strobe::Sidle,
                    wait_us: IDLE_RETRY_US,
                }
            }
        }
    }

    /// The configuration read back as written: on to the body, or to SLEEP.
    fn after_verify(&mut self) -> Action {
        if self.recovering {
            return self.sleep_now();
        }
        match self.request {
            Request::Configure | Request::HardReset => {
                if let Some(part) = self.part {
                    self.value = Value::Part(part);
                }
                self.sleep_now()
            }
            Request::Sleep => self.sleep_now(),
            Request::Wake => self.end(ChipState::Awake),
            Request::Transmit { .. } | Request::Receive { .. } => {
                self.stage = Stage::SetMode;
                Action::SetMode(Mode::Packet)
            }
            Request::Rdf { len, .. } => {
                self.stage = Stage::SetMode;
                Action::SetMode(Mode::Rdf { len })
            }
            Request::Cw { .. } => {
                self.stage = Stage::SetMode;
                Action::SetMode(Mode::Test)
            }
        }
    }

    fn read_marc(&mut self, reads: u8, timed_out: bool) -> Action {
        self.stage = Stage::Marc { reads, timed_out };
        Action::Read {
            reg: Reg::MARC_STATUS1,
            wait_us: 0,
        }
    }

    /// SPWD, from the IDLE the last status confirmed.
    fn sleep_now(&mut self) -> Action {
        self.stage = Stage::Spwd;
        Action::Strobe {
            strobe: Strobe::Spwd,
            wait_us: 0,
        }
    }

    /// Keep the first error.
    fn note(&mut self, e: Error) {
        if self.error.is_none() {
            self.error = Some(e);
        }
    }

    /// An error the chip is not to blame for: settle and sleep, then report.
    fn fail(&mut self, e: Error) -> Action {
        self.note(e);
        self.body_done = true;
        self.settle(Then::CalSleep)
    }

    /// A bound expired or the bus failed: RADIO_RST and configure again,
    /// or, if that is what failed, RADIO_RST and give up.
    fn fault(&mut self, e: Error) -> Action {
        self.note(e);
        if self.recovering {
            self.stage = Stage::Reset { last: true };
        } else {
            self.recovering = true;
            self.stage = Stage::Reset { last: false };
        }
        Action::ResetPulse
    }

    fn end(&mut self, chip: ChipState) -> Action {
        let result = match self.error {
            Some(e) => Err(e),
            None if self.tx_fifo_error => Err(Error::TxFifo),
            None => Ok(self.value),
        };
        let part = match chip {
            ChipState::Unconfigured => None,
            _ => self.part,
        };
        let finish = Finish { result, chip, part };
        self.finish = Some(finish);
        self.stage = Stage::Done;
        Action::Done(finish)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn marc_status1_decodes_as_altos_switch() {
        for v in 0..=255u8 {
            let want = match v {
                0x80 | 5 | 6 => MarcOutcome::Packet,
                1 => MarcOutcome::Failed(RxFailure::Timeout),
                2 => MarcOutcome::Failed(RxFailure::Termination),
                3 => MarcOutcome::Failed(RxFailure::EworSyncLost),
                4 => MarcOutcome::Failed(RxFailure::MaximumLength),
                9 => MarcOutcome::Failed(RxFailure::FifoOverflow),
                10 => MarcOutcome::Failed(RxFailure::FifoUnderflow),
                _ => MarcOutcome::Continue,
            };
            assert_eq!(marc_outcome(v), want, "MARC_STATUS1 {v:#04x}");
        }
        // TX outcomes and "no failure" are not receive outcomes.
        for v in [0, 7, 8, 11, 0x40] {
            assert_eq!(marc_outcome(v), MarcOutcome::Continue);
        }
    }

    /// Drive a sequence with a chip that always answers ready and IDLE,
    /// edges that always come, and the given register values.
    fn run_happy(
        request: Request,
        chip: ChipState,
        values: &[u8],
    ) -> (Finish, std::vec::Vec<Action>) {
        let mut seq = Sequencer::new(request, chip, Some(PartNumber::Cc1200));
        let mut obs = Obs::Start;
        let mut actions = std::vec::Vec::new();
        let mut values = values.iter().copied();
        for _ in 0..MAX_STEPS {
            let a = seq.next(obs);
            actions.push(a);
            obs = match a {
                Action::Done(f) => return (f, actions),
                Action::WakePoll | Action::Strobe { .. } | Action::SoftReset => Obs::Status(0x0F),
                Action::Read { .. } => Obs::Value(values.next().unwrap_or(0)),
                Action::LoadPacket | Action::LoadTone { .. } | Action::ReadPacket => Obs::Status(0),
                Action::WaitEdge { .. } => Obs::Edge(true),
                Action::SamplePin => Obs::Pin(false),
                Action::Readback => Obs::Readback(None),
                _ => Obs::Done,
            };
        }
        panic!("no end within MAX_STEPS");
    }

    #[test]
    fn a_transmit_from_sleep_wakes_verifies_sends_and_sleeps() {
        let (f, actions) = run_happy(Request::Transmit { bound_ms: 35 }, ChipState::Asleep, &[]);
        assert_eq!(f.result, Ok(Value::None));
        assert_eq!(f.chip, ChipState::Asleep);
        let want = [
            Action::WakePoll,
            Action::Strobe {
                strobe: Strobe::Sidle,
                wait_us: 0,
            },
            Action::Strobe {
                strobe: Strobe::Sftx,
                wait_us: 0,
            },
            Action::Strobe {
                strobe: Strobe::Sfrx,
                wait_us: 0,
            },
            Action::Readback,
            Action::SetMode(Mode::Packet),
            Action::LoadPacket,
            Action::Strobe {
                strobe: Strobe::Stx,
                wait_us: 0,
            },
            Action::WaitEdge { ms: 35 },
            Action::Strobe {
                strobe: Strobe::Sidle,
                wait_us: 0,
            },
            Action::Strobe {
                strobe: Strobe::Sftx,
                wait_us: 0,
            },
            Action::Strobe {
                strobe: Strobe::Sfrx,
                wait_us: 0,
            },
            Action::Strobe {
                strobe: Strobe::Scal,
                wait_us: 0,
            },
            Action::Strobe {
                strobe: Strobe::Snop,
                wait_us: CAL_POLL_US,
            },
            Action::Strobe {
                strobe: Strobe::Spwd,
                wait_us: 0,
            },
            Action::Done(f),
        ];
        assert_eq!(actions, want);
    }

    #[test]
    fn configure_follows_altos_setup_then_sleeps() {
        let (f, actions) = run_happy(Request::Configure, ChipState::Unconfigured, &[0x21]);
        assert_eq!(f.result, Ok(Value::Part(PartNumber::Cc1201)));
        assert_eq!(f.part, Some(PartNumber::Cc1201));
        assert_eq!(f.chip, ChipState::Asleep);
        assert_eq!(actions[0], Action::WakePoll);
        assert_eq!(
            actions[1],
            Action::Read {
                reg: Reg::PARTNUMBER,
                wait_us: 0
            }
        );
        assert_eq!(actions[2], Action::SoftReset);
        assert_eq!(actions[3], Action::WakePoll);
        assert_eq!(actions[4], Action::WriteConfig(PartNumber::Cc1201));
        assert!(actions.contains(&Action::Readback));
        assert_eq!(
            actions[actions.len() - 2],
            Action::Strobe {
                strobe: Strobe::Spwd,
                wait_us: 0
            }
        );
    }

    #[test]
    fn sleeping_when_asleep_touches_nothing() {
        let (f, actions) = run_happy(Request::Sleep, ChipState::Asleep, &[]);
        assert_eq!(f.result, Ok(Value::None));
        assert_eq!(actions.len(), 1);
    }

    #[test]
    fn a_receive_reads_the_packet_after_the_marc_table_says_so() {
        let (f, actions) = run_happy(
            Request::Receive {
                window_ms: 1000,
                bound_ms: 35,
            },
            ChipState::Asleep,
            &[0x80, RX_BYTES],
        );
        assert_eq!(f.result, Ok(Value::Packet));
        assert!(actions.contains(&Action::ReadPacket));
    }

    #[test]
    fn a_wrong_part_number_resets_twice_and_gives_up() {
        let mut seq = Sequencer::new(Request::Configure, ChipState::Unconfigured, None);
        let mut obs = Obs::Start;
        let mut resets = 0;
        for _ in 0..MAX_STEPS {
            match seq.next(obs) {
                Action::Done(f) => {
                    assert_eq!(f.result, Err(Error::PartNumber(0x42)));
                    assert_eq!(f.chip, ChipState::Unconfigured);
                    assert_eq!(resets, 2);
                    return;
                }
                Action::ResetPulse => {
                    resets += 1;
                    obs = Obs::Done;
                }
                Action::Read { .. } => obs = Obs::Value(0x42),
                _ => obs = Obs::Status(0),
            }
        }
        panic!("no end");
    }

    #[test]
    fn done_stays_done() {
        let (f, _) = run_happy(Request::Sleep, ChipState::Asleep, &[]);
        let mut seq = Sequencer::new(Request::Sleep, ChipState::Asleep, Some(PartNumber::Cc1200));
        assert_eq!(seq.next(Obs::Start), Action::Done(f));
        assert_eq!(seq.next(Obs::Bus), Action::Done(f));
        assert_eq!(seq.finish(), Some(f));
    }
}
