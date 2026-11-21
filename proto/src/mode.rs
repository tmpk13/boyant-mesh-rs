//! The flight mode: what the board is doing, decided from altitude samples
//! and commands.
//!
//! | Mode | Entered when |
//! |-|-|
//! | stored | commanded from ground: radios silent, GNSS off |
//! | ground | cold boot, or commanded from stored or landed |
//! | flight | climbing; or, from ground, high: a cold boot in the air |
//! | descent | falling, from flight or from ground |
//! | landed | still and low for a set time |
//!
//! Altitude comes from GNSS when there is a fix and from pressure when
//! there is not ([`Source`]); a vertical speed is only taken between two
//! samples of the same source, since GNSS altitude (above mean sea level)
//! and pressure altitude (a standard atmosphere) differ by tens to hundreds
//! of meters. Every transition needs [`Thresholds::confirm`] samples in a
//! row agreeing, so one bad fix does not end a flight phase; while one is
//! pending the schedule wakes faster ([`Machine::pending`]) so a
//! ten-minute flight cadence does not take half an hour to notice a burst.
//!
//! A reset never demotes the mode: the crumb carries it, and only a cold
//! boot starts in ground.

/// The flight mode.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum Mode {
    Stored = 1,
    #[default]
    Ground = 2,
    Flight = 3,
    Descent = 4,
    Landed = 5,
}

impl Mode {
    pub const ALL: [Mode; 5] = [
        Mode::Stored,
        Mode::Ground,
        Mode::Flight,
        Mode::Descent,
        Mode::Landed,
    ];

    pub const fn as_str(self) -> &'static str {
        match self {
            Mode::Stored => "stored",
            Mode::Ground => "ground",
            Mode::Flight => "flight",
            Mode::Descent => "descent",
            Mode::Landed => "landed",
        }
    }

    pub const fn as_wire(self) -> u8 {
        self as u8
    }

    pub const fn from_wire(v: u8) -> Option<Self> {
        Some(match v {
            1 => Mode::Stored,
            2 => Mode::Ground,
            3 => Mode::Flight,
            4 => Mode::Descent,
            5 => Mode::Landed,
            _ => return None,
        })
    }

    /// Whether the board is airborne as far as the mode knows.
    pub const fn airborne(self) -> bool {
        matches!(self, Mode::Flight | Mode::Descent)
    }
}

/// Where an altitude came from.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Source {
    Gnss,
    Pressure,
}

/// One altitude sample.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Sample {
    /// Seconds on a monotonic clock (uptime).
    pub t_s: u32,
    pub alt_cm: i32,
    pub source: Source,
    /// Horizontal speed, when the source knows it (GNSS); `None` from
    /// pressure. A board blowing along the ground at 0 m/s vertical is not
    /// still.
    pub ground_speed_cms: Option<u32>,
}

/// The thresholds the transitions use; each is a config key.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Thresholds {
    /// Climb rate that counts as climbing, cm/s.
    pub climb_cms: u32,
    /// Rise above the lowest ground altitude seen before a launch counts.
    pub launch_rise_cm: u32,
    /// Sink rate that counts as falling, cm/s.
    pub sink_cms: u32,
    /// Vertical speed under which the board is still, cm/s; also the
    /// horizontal speed under which it is not moving, when GNSS says.
    pub still_cms: u32,
    /// How long still before landed.
    pub landed_after_s: u32,
    /// Landed only below this altitude: a balloon floating at altitude is
    /// still too.
    pub landed_below_cm: i32,
    /// Samples in a row that must agree on a transition.
    pub confirm: u8,
}

impl Thresholds {
    pub const DEFAULT: Thresholds = Thresholds {
        climb_cms: 150,
        launch_rise_cm: 5_000,
        sink_cms: 300,
        still_cms: 50,
        landed_after_s: 600,
        landed_below_cm: 600_000,
        confirm: 3,
    };
}

/// Why a mode changed: carried into the log record.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum Why {
    Command = 1,
    Climbing = 2,
    Falling = 3,
    Still = 4,
    /// Above `landed_below_m` in ground mode: a cold boot in the air.
    High = 5,
}

/// A change the machine made.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Change {
    pub from: Mode,
    pub to: Mode,
    pub why: Why,
}

/// What a sample says about the motion, before confirmation.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
enum Trend {
    Climbing,
    Falling,
    Still,
    Other,
}

/// What one altitude source has shown so far.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
struct Track {
    last: Option<Sample>,
    /// The trend being confirmed and how many samples agreed so far.
    streak: Option<(Trend, u8)>,
    /// When this source first saw the board still in this streak.
    still_since_s: Option<u32>,
    /// Still and low: a landing being timed. Still at float altitude is
    /// not one, and must not speed up the schedule for days.
    landing: bool,
    /// Samples in a row above `landed_below_m` while in ground mode.
    high: u8,
    /// The lowest altitude seen in ground mode: the launch reference.
    ground_low_cm: Option<i32>,
}

/// The mode machine.
///
/// Each source keeps its own track: a vertical speed is taken only between
/// two samples of one source, and a transition needs one source's run of
/// agreeing samples. The GNSS dropping out above 18 km, or coming back on
/// the way down, does not reset the pressure's run, and the other way
/// round.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct Machine {
    mode: Mode,
    tracks: [Track; 2],
}

const fn track_index(source: Source) -> usize {
    match source {
        Source::Gnss => 0,
        Source::Pressure => 1,
    }
}

impl Machine {
    /// Start in `mode`: ground on a cold boot, the crumb's mode after a reset.
    pub const fn new(mode: Mode) -> Self {
        Self {
            mode,
            tracks: [Track {
                last: None,
                streak: None,
                still_since_s: None,
                landing: false,
                high: 0,
                ground_low_cm: None,
            }; 2],
        }
    }

    pub const fn mode(&self) -> Mode {
        self.mode
    }

    /// Whether a transition is being confirmed by either source: the
    /// schedule wakes at the descent cadence until it is settled.
    pub fn pending(&self) -> bool {
        self.tracks.iter().any(|t| self.track_pending(t))
    }

    /// [`pending`](Self::pending), counting only sources heard from in the
    /// last `max_age_s`: a source that stopped mid-transition (a GNSS that
    /// lost its fix after one falling sample) must not hold the fast
    /// schedule forever.
    pub fn pending_at(&self, now_s: u32, max_age_s: u32) -> bool {
        self.tracks.iter().any(|t| {
            t.last.is_some_and(|l| now_s.saturating_sub(l.t_s) <= max_age_s) && self.track_pending(t)
        })
    }

    fn track_pending(&self, t: &Track) -> bool {
        let high = self.mode == Mode::Ground && t.high > 0;
        high || match t.streak {
            Some((Trend::Climbing, _)) => matches!(self.mode, Mode::Ground | Mode::Descent),
            Some((Trend::Falling, _)) => matches!(self.mode, Mode::Flight | Mode::Ground),
            Some((Trend::Still, _)) => self.mode.airborne() && t.landing,
            _ => false,
        }
    }

    /// A commanded mode. Only the transitions the mode diagram allows:
    /// ground and stored both ways, and landed back to ground. A flight
    /// cannot be commanded into stored, which silences the radios.
    pub fn command(&mut self, to: Mode) -> Option<Change> {
        let allowed = matches!(
            (self.mode, to),
            (Mode::Ground, Mode::Stored) | (Mode::Stored, Mode::Ground) | (Mode::Landed, Mode::Ground)
        );
        if !allowed {
            return None;
        }
        Some(self.enter(to, Why::Command))
    }

    fn enter(&mut self, to: Mode, why: Why) -> Change {
        let change = Change {
            from: self.mode,
            to,
            why,
        };
        self.mode = to;
        for t in self.tracks.iter_mut() {
            // The last samples stay: the next one still gives a speed.
            t.streak = None;
            t.still_since_s = None;
            t.landing = false;
            t.high = 0;
            t.ground_low_cm = None;
        }
        change
    }

    /// Feed one sample. Returns the change it caused, if any.
    pub fn sample(&mut self, s: Sample, th: &Thresholds) -> Option<Change> {
        let mode = self.mode;
        let t = &mut self.tracks[track_index(s.source)];
        if mode == Mode::Stored {
            t.last = Some(s);
            return None;
        }
        if mode == Mode::Ground {
            t.ground_low_cm = Some(t.ground_low_cm.map_or(s.alt_cm, |low| low.min(s.alt_cm)));
            // A board in ground mode far above any pad booted cold in the
            // air (a brownout deep enough to lose the crumb).
            t.high = if s.alt_cm >= th.landed_below_cm { t.high.saturating_add(1) } else { 0 };
            if t.high >= th.confirm.max(1) {
                t.last = Some(s);
                return Some(self.enter(Mode::Flight, Why::High));
            }
        }
        let prev = t.last.replace(s)?;
        if s.t_s <= prev.t_s {
            // Out of order: start this source over.
            t.streak = None;
            t.still_since_s = None;
            return None;
        }
        let dt = i64::from(s.t_s - prev.t_s);
        let vz_cms = (i64::from(s.alt_cm) - i64::from(prev.alt_cm)) / dt;
        let moving_sideways = s.ground_speed_cms.is_some_and(|v| v > th.still_cms);
        let trend = if vz_cms >= i64::from(th.climb_cms) {
            Trend::Climbing
        } else if vz_cms <= -i64::from(th.sink_cms) {
            Trend::Falling
        } else if vz_cms.unsigned_abs() <= u64::from(th.still_cms) && !moving_sideways {
            Trend::Still
        } else {
            Trend::Other
        };
        let count = match t.streak {
            Some((tr, n)) if tr == trend => n.saturating_add(1),
            _ => 1,
        };
        t.streak = Some((trend, count));
        if trend == Trend::Still {
            if t.still_since_s.is_none() {
                t.still_since_s = Some(prev.t_s);
            }
        } else {
            t.still_since_s = None;
        }
        t.landing = trend == Trend::Still && s.alt_cm < th.landed_below_cm;
        let confirmed = count >= th.confirm.max(1);
        let to = match (mode, trend) {
            (Mode::Ground, Trend::Climbing) if confirmed => {
                let rise = t.ground_low_cm.map_or(0, |low| i64::from(s.alt_cm) - i64::from(low));
                (rise >= i64::from(th.launch_rise_cm)).then_some((Mode::Flight, Why::Climbing))
            }
            // From ground too: a cold boot during the descent.
            (Mode::Flight | Mode::Ground, Trend::Falling) if confirmed => Some((Mode::Descent, Why::Falling)),
            (Mode::Descent, Trend::Climbing) if confirmed => Some((Mode::Flight, Why::Climbing)),
            (Mode::Flight | Mode::Descent, Trend::Still) => {
                let since = t.still_since_s.unwrap_or(s.t_s);
                let long_enough = s.t_s.saturating_sub(since) >= th.landed_after_s;
                (long_enough && s.alt_cm < th.landed_below_cm).then_some((Mode::Landed, Why::Still))
            }
            _ => None,
        };
        to.map(|(to, why)| self.enter(to, why))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const TH: Thresholds = Thresholds::DEFAULT;

    fn g(t_s: u32, alt_m: i32) -> Sample {
        Sample {
            t_s,
            alt_cm: alt_m * 100,
            source: Source::Gnss,
            ground_speed_cms: Some(0),
        }
    }

    fn feed(m: &mut Machine, samples: impl IntoIterator<Item = Sample>) -> std::vec::Vec<Change> {
        samples.into_iter().filter_map(|s| m.sample(s, &TH)).collect()
    }

    #[test]
    fn a_launch_needs_three_climbing_samples_and_a_real_rise() {
        let mut m = Machine::new(Mode::Ground);
        // GNSS altitude noise on the pad: no launch.
        let noise = [g(0, 100), g(5, 112), g(10, 99), g(15, 111), g(20, 100)];
        assert!(feed(&mut m, noise).is_empty());
        let climb = (1..=4).map(|i| g(20 + 5 * i, 100 + 25 * i as i32));
        let changes = feed(&mut m, climb);
        assert_eq!(changes.len(), 1);
        assert_eq!(changes[0], Change { from: Mode::Ground, to: Mode::Flight, why: Why::Climbing });
    }

    #[test]
    fn a_short_hop_is_not_a_launch() {
        let mut m = Machine::new(Mode::Ground);
        // Three samples climbing at 2 m/s, but only 30 m above the pad.
        let hop = [g(0, 100), g(5, 110), g(10, 120), g(15, 130)];
        assert!(feed(&mut m, hop).is_empty());
        assert_eq!(m.mode(), Mode::Ground);
    }

    #[test]
    fn a_burst_is_a_descent_and_a_pending_one_speeds_the_schedule() {
        let mut m = Machine::new(Mode::Flight);
        assert!(feed(&mut m, [g(0, 30_000), g(600, 31_000)]).is_empty());
        // The burst: one sample falling, pending.
        assert!(m.sample(g(1_200, 25_000), &TH).is_none());
        assert!(m.pending());
        assert!(m.sample(g(1_230, 24_500), &TH).is_none());
        let c = m.sample(g(1_260, 24_000), &TH).expect("descent");
        assert_eq!(c.to, Mode::Descent);
        assert!(!m.pending());
    }

    #[test]
    fn one_bad_fix_does_not_end_a_flight() {
        let mut m = Machine::new(Mode::Flight);
        let samples = [g(0, 20_000), g(600, 23_000), g(1_200, 18_000), g(1_800, 26_000), g(2_400, 29_000)];
        assert!(feed(&mut m, samples).is_empty());
        assert_eq!(m.mode(), Mode::Flight);
    }

    #[test]
    fn landed_needs_still_and_low_for_the_set_time() {
        let mut m = Machine::new(Mode::Descent);
        let mut samples = std::vec![g(0, 1_000), g(30, 700), g(60, 400)];
        for i in 0..=20 {
            samples.push(g(90 + 30 * i, 350));
        }
        let changes = feed(&mut m, samples);
        assert_eq!(changes.last().map(|c| c.to), Some(Mode::Landed));
        // Still at float altitude is not landed, and not a landing pending
        // either: the schedule keeps its flight cadence.
        let mut m = Machine::new(Mode::Flight);
        let float = (0..40).map(|i| g(600 * i, 32_000));
        assert!(feed(&mut m, float).is_empty());
        assert!(!m.pending());
    }

    #[test]
    fn drifting_along_the_ground_is_not_still() {
        let mut m = Machine::new(Mode::Descent);
        let drift = (0..40).map(|i| Sample {
            ground_speed_cms: Some(500),
            ..g(30 * i, 300)
        });
        assert!(feed(&mut m, drift).is_empty());
    }

    #[test]
    fn no_speed_is_taken_across_sources() {
        let mut m = Machine::new(Mode::Flight);
        let p = |t_s, alt_m: i32| Sample {
            t_s,
            alt_cm: alt_m * 100,
            source: Source::Pressure,
            ground_speed_cms: None,
        };
        // GNSS says 30 km, pressure says 29.6 km: not a 400 m fall.
        let mixed = [g(0, 30_000), p(30, 29_600), g(60, 30_000), p(90, 29_600)];
        assert!(feed(&mut m, mixed).is_empty());
        // Pressure falling while the GNSS comes and goes: the pressure's run
        // is not broken by the GNSS samples between its own.
        let falling = [p(120, 29_000), g(130, 28_900), p(150, 28_000), p(180, 27_000)];
        let changes = feed(&mut m, falling);
        assert_eq!(changes.len(), 1);
        assert_eq!(changes[0].to, Mode::Descent);
    }

    #[test]
    fn commands_follow_the_diagram() {
        let mut m = Machine::new(Mode::Ground);
        assert!(m.command(Mode::Stored).is_some());
        assert_eq!(m.mode(), Mode::Stored);
        // Stored ignores motion.
        assert!(feed(&mut m, (0..10).map(|i| g(5 * i, 100 + 100 * i as i32))).is_empty());
        assert!(m.command(Mode::Flight).is_none());
        assert!(m.command(Mode::Ground).is_some());
        let mut f = Machine::new(Mode::Flight);
        assert!(f.command(Mode::Stored).is_none());
        assert!(f.command(Mode::Ground).is_none());
        let mut l = Machine::new(Mode::Landed);
        assert_eq!(l.command(Mode::Ground).map(|c| c.why), Some(Why::Command));
    }

    #[test]
    fn a_cold_boot_in_the_air_leaves_ground() {
        // High and floating: flight after `confirm` samples.
        let mut m = Machine::new(Mode::Ground);
        let changes = feed(&mut m, (0..3).map(|i| g(600 * i, 30_000)));
        assert_eq!(changes.last().map(|c| (c.to, c.why)), Some((Mode::Flight, Why::High)));
        // Falling: descent.
        let mut m = Machine::new(Mode::Ground);
        let fall = (0..4).map(|i| g(30 * i, 5_000 - 300 * i as i32));
        let changes = feed(&mut m, fall);
        assert_eq!(changes.last().map(|c| c.to), Some(Mode::Descent));
        // A pad at 3 km is not high.
        let mut m = Machine::new(Mode::Ground);
        assert!(feed(&mut m, (0..10).map(|i| g(5 * i, 3_000))).is_empty());
    }

    #[test]
    fn a_source_that_went_quiet_stops_holding_the_schedule() {
        let mut m = Machine::new(Mode::Flight);
        assert!(feed(&mut m, [g(0, 30_000), g(600, 25_000)]).is_empty());
        assert!(m.pending());
        assert!(m.pending_at(630, 90));
        // The GNSS lost its fix after the one falling sample.
        assert!(!m.pending_at(1_200, 90));
    }

    #[test]
    fn modes_round_trip_the_wire() {
        for m in Mode::ALL {
            assert_eq!(Mode::from_wire(m.as_wire()), Some(m));
        }
        assert_eq!(Mode::from_wire(0), None);
    }
}
