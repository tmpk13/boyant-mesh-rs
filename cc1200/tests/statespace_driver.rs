//! The driver's decisions against a chip that may answer anything.
//!
//! The model drives the real policy, `boyant_cc1200::policy::Sequencer`,
//! the step function the async driver runs: every action it issues is
//! answered with every class of reply a CC1200 could give - ready and
//! IDLE, ready in another state, a FIFO error state, not ready, garbage,
//! a failed SPI transfer - and every register value or GPIO2 outcome that
//! leads somewhere different. Nothing about the chip is assumed; what the
//! model tracks is what the driver has told the chip and what the chip
//! last reported, which is all a driver can know.
//!
//! Checked for every operation from every starting state the driver can
//! be in:
//!
//! - no answer sends the driver round a loop (the state graph has no
//!   cycle), and the longest operation takes fewer than `MAX_STEPS`
//!   actions, so the driver's own step bound is never what ends one;
//! - it ends with the chip told to SLEEP from a confirmed IDLE, seen in
//!   IDLE, or reset by RADIO_RST - the PA off - and the driver's record of
//!   the chip matches;
//! - a chip that never answers ready ends in a RADIO_RST pulse and an
//!   error, never a spin;
//! - every expired bound and every bus failure pulses RADIO_RST;
//! - every wait is bounded by the operation's own bound;
//! - from every state, the end is reachable (liveness), and every kind of
//!   outcome is reached (coverage).

use std::collections::{HashMap, HashSet};

use boyant_cc1200::policy::{
    Action, CAL_POLL_US, ChipState, Finish, IDLE_RETRY_US, MARC_RETRY_US, MAX_STEPS, Obs, Request,
    Sequencer, Value,
};
use boyant_cc1200::regs::{Reg, Status, Strobe};
use boyant_cc1200::{Error, Mismatch, PartNumber, RxFailure, Wait};
use midair_explore::{Machine, explore};

/// What the driver has made of the chip, as far as the PA is concerned.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
enum Radio {
    /// No idea: power-up, or an MCU reset in the middle of a transmission.
    Unknown,
    /// STX sent: the PA may be on.
    Tx,
    /// SRX sent.
    Rx,
    /// Told to IDLE (SIDLE, SCAL, SRES, a wake from SLEEP) but not yet seen
    /// there.
    Commanded,
    /// Seen ready in IDLE.
    Idle,
    /// SPWD sent while it reported IDLE.
    Sleep,
    /// RADIO_RST pulsed: IDLE with the reset configuration, PA off.
    Reset,
}

#[derive(Clone, Debug, PartialEq, Eq, Hash)]
struct S {
    seq: Sequencer,
    /// The action the driver is carrying out; the events are its answers.
    pending: Action,
    radio: Radio,
    /// Some status ever reported ready (tracked only for the unresponsive
    /// chip, where it is the point; elsewhere it would only multiply the
    /// states).
    answered: bool,
    /// Some action ever went to the chip (as `answered`).
    touched: bool,
    /// RADIO_RST pulses so far.
    pulses: u8,
}

/// A status byte in each class: ready in IDLE, RX, TX, CALIBRATE, RX and
/// TX FIFO error; not ready; and 0xFF, the MISO line stuck high.
const STATUSES: [u8; 8] = [0x00, 0x10, 0x20, 0x40, 0x60, 0x70, 0x80, 0xFF];

const BOUND_MS: u32 = 35;
const WINDOW_MS: u32 = 1_000;
const HOLD_MS: u32 = 2_000;
const RDF_LEN: u8 = 125;
const RDF_BOUND_MS: u32 = 772;

const REQUESTS: [Request; 8] = [
    Request::Configure,
    Request::HardReset,
    Request::Wake,
    Request::Sleep,
    Request::Transmit { bound_ms: BOUND_MS },
    Request::Receive {
        window_ms: WINDOW_MS,
        bound_ms: BOUND_MS,
    },
    Request::Rdf {
        len: RDF_LEN,
        bound_ms: RDF_BOUND_MS,
    },
    Request::Cw { hold_ms: HOLD_MS },
];

/// What the driver may believe at the start of an operation.
const STARTS: [(ChipState, Option<PartNumber>, Radio); 3] = [
    (ChipState::Unconfigured, None, Radio::Unknown),
    (ChipState::Asleep, Some(PartNumber::Cc1200), Radio::Sleep),
    (ChipState::Awake, Some(PartNumber::Cc1201), Radio::Idle),
];

struct Driver {
    starts: Vec<(Request, ChipState, Option<PartNumber>, Radio)>,
    /// Track `answered` and `touched`.
    track: bool,
}

impl Driver {
    fn all() -> Driver {
        let mut starts = Vec::new();
        for r in REQUESTS {
            for (chip, part, radio) in STARTS {
                starts.push((r, chip, part, radio));
            }
        }
        Driver {
            starts,
            track: false,
        }
    }

    fn one(r: Request, chip: ChipState) -> Driver {
        let (_, part, radio) = STARTS.iter().copied().find(|s| s.0 == chip).unwrap();
        Driver {
            starts: vec![(r, chip, part, radio)],
            track: false,
        }
    }
}

fn finish(s: &S) -> Option<Finish> {
    match s.pending {
        Action::Done(f) => Some(f),
        _ => None,
    }
}

/// Every answer the chip could give to `action`, one per class.
fn answers(action: &Action) -> Vec<Obs> {
    let statuses = || {
        let mut v: Vec<Obs> = STATUSES.iter().map(|&b| Obs::Status(b)).collect();
        v.push(Obs::Bus);
        v
    };
    match action {
        Action::WakePoll
        | Action::Strobe { .. }
        | Action::SoftReset
        | Action::LoadPacket
        | Action::LoadTone { .. }
        | Action::ReadPacket => statuses(),
        Action::Read { reg, .. } => {
            let values: &[u8] = match *reg {
                // CC1200, CC1201, nothing, garbage.
                Reg::PARTNUMBER => &[0x20, 0x21, 0x00, 0xFF],
                // A packet, a packet flagged by CRC, a failure, no outcome
                // yet, garbage.
                Reg::MARC_STATUS1 => &[0x80, 0x06, 0x09, 0x00, 0xFF],
                // Sync seen or not.
                Reg::MODEM_STATUS1 => &[0x00, 0x80],
                // A packet's worth, none, garbage.
                Reg::NUM_RXBYTES => &[34, 0, 0xFF],
                _ => &[0x00, 0xFF],
            };
            let mut v: Vec<Obs> = values.iter().map(|&b| Obs::Value(b)).collect();
            v.push(Obs::Bus);
            v
        }
        Action::Readback => vec![
            Obs::Readback(None),
            Obs::Readback(Some(Mismatch {
                reg: Reg::SYNC_CFG1,
                expected: 0x4B,
                found: 0x00,
            })),
            Obs::Bus,
        ],
        Action::WriteConfig(_) | Action::SetMode(_) => vec![Obs::Done, Obs::Bus],
        Action::WaitEdge { .. } => vec![Obs::Edge(true), Obs::Edge(false)],
        Action::SamplePin => vec![Obs::Pin(true), Obs::Pin(false)],
        Action::Hold { .. } | Action::ResetPulse => vec![Obs::Done],
        Action::Done(_) => vec![],
    }
}

/// What the driver now knows of the chip, after `action` answered `obs`.
fn radio_after(radio: Radio, action: &Action, obs: &Obs) -> Radio {
    let status = match obs {
        Obs::Status(b) => Some(Status(*b)),
        _ => None,
    };
    let seen_idle = status.is_some_and(|s| s.ready_idle());
    // Pulling CS low wakes a sleeping chip into IDLE (SWRU346B 9.3).
    let touched = !matches!(
        action,
        Action::WaitEdge { .. }
            | Action::SamplePin
            | Action::Hold { .. }
            | Action::ResetPulse
            | Action::Done(_)
    );
    let radio = if touched && radio == Radio::Sleep {
        Radio::Commanded
    } else {
        radio
    };
    match action {
        Action::ResetPulse => Radio::Reset,
        Action::SoftReset => Radio::Commanded,
        // The status byte comes out before the strobe acts.
        Action::Strobe {
            strobe: Strobe::Stx,
            ..
        } => Radio::Tx,
        Action::Strobe {
            strobe: Strobe::Srx,
            ..
        } => Radio::Rx,
        Action::Strobe {
            strobe: Strobe::Spwd,
            ..
        } => {
            if seen_idle {
                Radio::Sleep
            } else {
                radio
            }
        }
        Action::Strobe {
            strobe: Strobe::Sidle | Strobe::Scal,
            ..
        } => {
            if seen_idle && radio != Radio::Tx && radio != Radio::Rx {
                // Already in IDLE before the strobe; SCAL then calibrates
                // and returns to IDLE without the PA.
                Radio::Idle
            } else {
                Radio::Commanded
            }
        }
        _ if seen_idle => Radio::Idle,
        _ => radio,
    }
}

impl Machine for Driver {
    type State = S;
    type Event = Obs;

    fn initial(&self) -> Vec<S> {
        self.starts
            .iter()
            .map(|&(request, chip, part, radio)| {
                let mut seq = Sequencer::new(request, chip, part);
                let pending = seq.next(Obs::Start);
                S {
                    seq,
                    pending,
                    radio,
                    answered: false,
                    touched: false,
                    pulses: 0,
                }
            })
            .collect()
    }

    fn events(&self, s: &S) -> Vec<Obs> {
        answers(&s.pending)
    }

    fn step(&self, s: &S, obs: &Obs) -> S {
        let mut next = s.clone();
        next.radio = radio_after(s.radio, &s.pending, obs);
        if self.track {
            if let Obs::Status(b) = obs
                && Status(*b).ready()
            {
                next.answered = true;
            }
            if !matches!(s.pending, Action::ResetPulse | Action::Done(_)) {
                next.touched = true;
            }
        }
        if s.pending == Action::ResetPulse {
            next.pulses = next.pulses.saturating_add(1);
        }
        next.pending = next.seq.next(*obs);
        next
    }

    fn check(&self, s: &S) -> Result<(), String> {
        // HardReset's own pulse, the recovery's, the last resort's.
        if s.pulses > 3 {
            return Err(format!("{} RADIO_RST pulses", s.pulses));
        }
        let Some(f) = finish(s) else {
            return Ok(());
        };
        if matches!(
            f.result,
            Err(Error::Timeout {
                wait: Wait::Steps,
                ..
            })
        ) {
            return Err("ended through the step guard".into());
        }
        if !matches!(s.radio, Radio::Idle | Radio::Sleep | Radio::Reset) {
            return Err(format!(
                "ended with the chip {:?}: not IDLE, SLEEP or reset",
                s.radio
            ));
        }
        let agrees = match f.chip {
            ChipState::Asleep => s.radio == Radio::Sleep,
            ChipState::Awake => s.radio == Radio::Idle,
            ChipState::Unconfigured => s.radio == Radio::Reset,
        };
        if !agrees {
            return Err(format!(
                "the driver records {:?} but the chip is {:?}",
                f.chip, s.radio
            ));
        }
        if s.touched && !s.answered && (f.result.is_ok() || s.radio != Radio::Reset) {
            return Err(format!(
                "a chip that never answered ended {:?} with {:?}",
                s.radio, f.result
            ));
        }
        if matches!(
            f.result,
            Err(Error::Timeout { .. }) | Err(Error::Bus { .. })
        ) && s.pulses == 0
        {
            return Err("an expired bound without RADIO_RST".into());
        }
        if f.result.is_ok() && f.chip == ChipState::Unconfigured {
            return Err("success with the chip unconfigured".into());
        }
        Ok(())
    }

    fn check_step(&self, _from: &S, _obs: &Obs, to: &S) -> Result<(), String> {
        let request = to.seq.request();
        match to.pending {
            Action::WaitEdge { ms } => {
                let allowed = match request {
                    Request::Transmit { bound_ms } | Request::Rdf { bound_ms, .. } => {
                        ms == bound_ms
                    }
                    Request::Receive {
                        window_ms,
                        bound_ms,
                    } => ms == window_ms || ms == bound_ms,
                    _ => false,
                };
                if !allowed {
                    return Err(format!("{request:?} waits {ms} ms for GPIO2"));
                }
            }
            Action::Hold { ms } if request != (Request::Cw { hold_ms: ms }) => {
                return Err(format!("{request:?} holds the carrier {ms} ms"));
            }
            Action::Strobe { wait_us, .. } if wait_us > IDLE_RETRY_US.max(CAL_POLL_US) => {
                return Err(format!("a {wait_us} us pause before a strobe"));
            }
            Action::Read { wait_us, .. } if wait_us > MARC_RETRY_US => {
                return Err(format!("a {wait_us} us pause before a read"));
            }
            Action::Strobe {
                strobe: Strobe::Stx,
                ..
            } if !matches!(
                request,
                Request::Transmit { .. } | Request::Rdf { .. } | Request::Cw { .. }
            ) =>
            {
                return Err(format!("{request:?} transmits"));
            }
            _ => {}
        }
        Ok(())
    }

    fn describe(&self, s: &S) -> String {
        format!(
            "{:?} {:?} radio {:?} pulses {} next {:?}",
            s.seq.request(),
            s.seq.stage(),
            s.radio,
            s.pulses,
            s.pending
        )
    }

    fn lane(&self, obs: &Obs) -> &'static str {
        match obs {
            Obs::Edge(_) | Obs::Pin(_) => "gpio2",
            Obs::Bus => "bus",
            _ => "spi",
        }
    }
}

fn result_is(s: &S, pred: impl Fn(&Result<Value, Error>) -> bool) -> bool {
    finish(s).is_some_and(|f| pred(&f.result))
}

/// The most actions any path from `s` takes to the end, found depth first.
/// A state met again on its own path is a loop the chip's answers can keep
/// the driver in: a spin, and a failure.
fn longest<M: Machine<State = S, Event = Obs>>(
    m: &M,
    s: &S,
    memo: &mut HashMap<S, u32>,
    path: &mut HashSet<S>,
) -> u32 {
    if let Some(&n) = memo.get(s) {
        return n;
    }
    assert!(
        path.insert(s.clone()),
        "the driver can spin: {}",
        m.describe(s)
    );
    let mut most = 0;
    for e in m.events(s) {
        let t = m.step(s, &e);
        most = most.max(1 + longest(m, &t, memo, path));
    }
    path.remove(s);
    memo.insert(s.clone(), most);
    most
}

/// The longest operation over every start, in actions issued: the driver
/// calls `Sequencer::next` once more for the end.
fn longest_operation<M: Machine<State = S, Event = Obs>>(m: &M) -> u32 {
    let mut memo = HashMap::new();
    let mut path = HashSet::new();
    m.initial()
        .iter()
        .map(|s| longest(m, s, &mut memo, &mut path))
        .max()
        .unwrap_or(0)
}

#[test]
fn every_operation_ends_asleep_idle_or_reset_within_its_bound() {
    let m = Driver::all();
    let x = explore(&m);
    x.assert_ok(&m);
    println!("{x}");
    x.assert_always_reachable(&m, |s| finish(s).is_some(), "the operation has ended");
    // The only dead ends are the ends.
    for i in x.dead_ends() {
        let s = x.states().nth(i).unwrap();
        assert!(finish(s).is_some(), "dead end: {}", m.describe(s));
    }
    let most = longest_operation(&m);
    println!("longest operation: {most} actions; the driver allows {MAX_STEPS}");
    assert!(most + 1 < u32::from(MAX_STEPS), "{most} actions");

    // Coverage: every kind of ending is reached, so no invariant above
    // passed for want of a case.
    x.assert_some(
        |s| result_is(s, |r| *r == Ok(Value::Packet)),
        "a packet is received",
    )
    .assert_some(
        |s| result_is(s, |r| *r == Ok(Value::NoPacket)),
        "a window closes empty",
    )
    .assert_some(
        |s| result_is(s, |r| *r == Ok(Value::Part(PartNumber::Cc1201))),
        "a CC1201 is configured",
    )
    .assert_some(
        |s| result_is(s, |r| matches!(r, Err(Error::PartNumber(_)))),
        "a wrong part number is refused",
    )
    .assert_some(
        |s| result_is(s, |r| matches!(r, Err(Error::Readback(_)))),
        "a readback mismatch is reported",
    )
    .assert_some(
        |s| {
            result_is(s, |r| {
                matches!(r, Err(Error::Receive(RxFailure::FifoOverflow)))
            })
        },
        "an RX FIFO overflow is reported",
    )
    .assert_some(
        |s| {
            result_is(s, |r| {
                matches!(r, Err(Error::Receive(RxFailure::NoOutcome(_))))
            })
        },
        "MARC_STATUS1 never settles",
    )
    .assert_some(
        |s| {
            result_is(s, |r| {
                matches!(r, Err(Error::Receive(RxFailure::Length(_))))
            })
        },
        "the FIFO count is wrong",
    )
    .assert_some(
        |s| result_is(s, |r| *r == Err(Error::TxFifo)),
        "a TX FIFO error is reported",
    );
    for wait in [
        Wait::Ready,
        Wait::Idle,
        Wait::Calibration,
        Wait::Sleep,
        Wait::EndOfPacket,
    ] {
        x.assert_some(
            |s| {
                finish(s).is_some_and(|f| {
                    matches!(f.result, Err(Error::Timeout { wait: w, .. }) if w == wait)
                        && f.chip == ChipState::Asleep
                })
            },
            &format!("an expired {wait:?} bound is recovered by reset and reconfiguration"),
        );
    }
    x.assert_some(
        |s| finish(s).is_some_and(|f| f.chip == ChipState::Unconfigured && s.pulses == 2),
        "a chip that fails the recovery too is left reset",
    )
    .assert_some(
        |s| finish(s).is_some_and(|f| f.result.is_ok() && f.chip == ChipState::Awake),
        "a wake ends awake",
    )
    .assert_some(|s| s.radio == Radio::Tx, "the PA is turned on at all");
}

/// A chip that never reports ready: every operation, from every start,
/// ends with RADIO_RST and an error.
#[test]
fn an_unresponsive_chip_ends_in_reset_and_an_error() {
    struct Mute(Driver);
    impl Machine for Mute {
        type State = S;
        type Event = Obs;
        fn initial(&self) -> Vec<S> {
            self.0.initial()
        }
        fn events(&self, s: &S) -> Vec<Obs> {
            // Only "not ready", garbage, or a dead bus; GPIO2 never moves.
            answers(&s.pending)
                .into_iter()
                .filter(|o| match o {
                    Obs::Status(b) => !Status(*b).ready(),
                    Obs::Edge(e) => !e,
                    Obs::Pin(p) => !p,
                    _ => true,
                })
                .collect()
        }
        fn step(&self, s: &S, o: &Obs) -> S {
            self.0.step(s, o)
        }
        fn check(&self, s: &S) -> Result<(), String> {
            self.0.check(s)?;
            match finish(s) {
                Some(f) if s.touched && (f.result.is_ok() || s.radio != Radio::Reset) => {
                    Err(format!("ended {:?} with {:?}", s.radio, f.result))
                }
                _ => Ok(()),
            }
        }
        fn describe(&self, s: &S) -> String {
            self.0.describe(s)
        }
    }
    let m = Mute(Driver {
        track: true,
        ..Driver::all()
    });
    let x = explore(&m);
    x.assert_ok(&m);
    x.assert_always_reachable(&m, |s| finish(s).is_some(), "the operation has ended");
    x.assert_some(
        |s| {
            finish(s).is_some_and(|f| {
                matches!(
                    f.result,
                    Err(Error::Timeout {
                        wait: Wait::Ready,
                        ..
                    })
                )
            })
        },
        "the wake bound expires",
    );
    x.assert_some(
        |s| finish(s).is_some_and(|f| matches!(f.result, Err(Error::Bus { .. }))),
        "a dead bus is reported",
    );
    let most = longest_operation(&m);
    println!("{x}; an unresponsive chip costs at most {most} actions");
    assert!(most + 1 < u32::from(MAX_STEPS));
}

/// The happy path from sleep is short: the bounds cost nothing when the
/// chip answers.
#[test]
fn a_cooperative_chip_takes_the_short_path() {
    let m = Driver::one(Request::Transmit { bound_ms: BOUND_MS }, ChipState::Asleep);
    let mut s = m.initial().remove(0);
    let mut n = 0;
    while finish(&s).is_none() {
        let obs = match s.pending {
            Action::WaitEdge { .. } => Obs::Edge(true),
            Action::Readback => Obs::Readback(None),
            Action::WriteConfig(_)
            | Action::SetMode(_)
            | Action::Hold { .. }
            | Action::ResetPulse => Obs::Done,
            _ => Obs::Status(0x00),
        };
        s = m.step(&s, &obs);
        m.check(&s).unwrap();
        n += 1;
        assert!(n < 64);
    }
    assert_eq!(finish(&s).map(|f| f.result), Some(Ok(Value::None)));
    assert_eq!(s.radio, Radio::Sleep);
    assert_eq!(s.pulses, 0);
    // Wake poll, SIDLE, SFTX, SFRX, readback, mode, load, STX, wait, SIDLE,
    // SFTX, SFRX, SCAL, SNOP, SPWD.
    assert_eq!(n, 15);
}
