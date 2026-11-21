//! The cutdown: when the burn wire may be powered.
//!
//! The burn gate is the board's most dangerous output: it can end a flight
//! that should have gone on. It fires on two paths only:
//!
//! - **A command.** An authenticated arm opens a window; an authenticated
//!   fire inside it burns, and closes the window. Both are `command`
//!   frames, signed and counted, so neither can be forged or replayed.
//! - **A rule the flight's config sets**: an altitude ceiling, a geofence.
//!   Each is off unless set, applies only in flight mode, and needs
//!   [`Policy::rule_fixes`] valid fixes in a row past its line, so one bad
//!   fix cannot end a good flight. A geofence must also be a real box
//!   (south below north; west below east unless `fence_antimeridian` says
//!   it crosses 180 degrees) and must have held the balloon once - a fix
//!   inside it, on the pad or later - before it can fire: a box with its
//!   edges swapped, or one being moved an edge at a time, is never armed
//!   by mistake. Changing any edge disarms it until a fix inside again.
//!
//! Every burn counts against [`Policy::attempts_max`], counted before the
//! gate turns on and kept in the crumb, so a burn that browns the board out
//! still counts. A reset during a burn does not resume it; after a reset
//! with burns behind it, the rules wait [`Policy::retry_s`] before they may
//! fire again, and a command needs a fresh arm. The burn itself lasts
//! [`Policy::burn_ms`], at most [`BURN_MAX_MS`].

use crate::config::Config;
use crate::mode::Mode;

/// The longest a burn may last, whatever the config says.
pub const BURN_MAX_MS: u16 = 15_000;

/// What fired.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum Rule {
    Command = 1,
    Ceiling = 2,
    Geofence = 3,
}

/// What the cutdown reports for the log.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum Event {
    Armed = 1,
    Disarmed = 2,
    /// The arm window ran out.
    ArmExpired = 3,
    Burn = 4,
    BurnDone = 5,
    /// A fire with no arm window open.
    RefusedNotArmed = 6,
    /// A fire or a rule past the attempt limit.
    RefusedExhausted = 7,
    /// The board reset while the gate was on (from the crumb, at boot).
    Interrupted = 8,
}

/// A geofence: a latitude and longitude box. A west edge east of the east
/// edge is a box across the antimeridian.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Fence {
    pub lat_min_e7: i32,
    pub lat_max_e7: i32,
    pub lon_min_e7: i32,
    pub lon_max_e7: i32,
}

impl Fence {
    pub fn contains(&self, lat_e7: i32, lon_e7: i32) -> bool {
        let lat_ok = (self.lat_min_e7..=self.lat_max_e7).contains(&lat_e7);
        let lon_ok = if self.lon_min_e7 <= self.lon_max_e7 {
            (self.lon_min_e7..=self.lon_max_e7).contains(&lon_e7)
        } else {
            lon_e7 >= self.lon_min_e7 || lon_e7 <= self.lon_max_e7
        };
        lat_ok && lon_ok
    }
}

/// Why the configured geofence is not used.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum FenceProblem {
    /// The south edge is at or north of the north edge.
    LatitudeSwapped,
    /// The west edge is at or east of the east edge, and
    /// `fence_antimeridian` does not say the box crosses 180 degrees.
    LongitudeSwapped,
}

/// The geofence the config describes, or why it is not one.
pub fn fence_from_config(cfg: &Config) -> Result<Option<Fence>, FenceProblem> {
    if !cfg.fence_enabled {
        return Ok(None);
    }
    if cfg.fence_lat_min_e7 >= cfg.fence_lat_max_e7 {
        return Err(FenceProblem::LatitudeSwapped);
    }
    if cfg.fence_lon_min_e7 >= cfg.fence_lon_max_e7 && !cfg.fence_antimeridian {
        return Err(FenceProblem::LongitudeSwapped);
    }
    Ok(Some(Fence {
        lat_min_e7: cfg.fence_lat_min_e7,
        lat_max_e7: cfg.fence_lat_max_e7,
        lon_min_e7: cfg.fence_lon_min_e7,
        lon_max_e7: cfg.fence_lon_max_e7,
    }))
}

/// Whether config key `id` is part of the geofence: a change to one
/// disarms the fence until a fix inside again.
pub fn is_fence_key(id: u8) -> bool {
    (71..=75).contains(&id) || id == 81
}

/// The cutdown's settings, from the config.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct Policy {
    pub burn_ms: u16,
    pub attempts_max: u8,
    pub arm_window_s: u16,
    pub retry_s: u16,
    pub rule_fixes: u8,
    /// GNSS altitude above which the ceiling rule counts; `None` is off.
    pub ceiling_cm: Option<i32>,
    pub fence: Option<Fence>,
}

impl Policy {
    pub fn from_config(cfg: &Config) -> Self {
        Self {
            burn_ms: cfg.burn_ms.min(BURN_MAX_MS),
            attempts_max: cfg.burn_attempts_max,
            arm_window_s: cfg.arm_window_s,
            retry_s: cfg.burn_retry_s,
            rule_fixes: cfg.rule_fixes.max(1),
            ceiling_cm: (cfg.ceiling_m != 0).then(|| (cfg.ceiling_m as i32).saturating_mul(100)),
            fence: fence_from_config(cfg).ok().flatten(),
        }
    }
}

/// A fix as the rules see it.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct FixIn {
    pub valid: bool,
    pub three_d: bool,
    pub alt_cm: i32,
    pub lat_e7: i32,
    pub lon_e7: i32,
}

/// What to do now.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Decision {
    Nothing,
    Log(Event),
    /// Write the crumb (attempts, burning), turn the gate on for `ms`, turn
    /// it off, then call [`Cutdown::burn_done`].
    Burn { ms: u16, rule: Rule, attempt: u8 },
}

/// The cutdown's state.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct Cutdown {
    armed_until_s: Option<u32>,
    attempts: u8,
    burning: bool,
    ceiling_streak: u8,
    fence_streak: u8,
    /// A valid fix has been inside the geofence since it was last set:
    /// only then does a fix outside count.
    fence_seen_inside: bool,
    /// Rules may not fire before this time.
    quiet_until_s: u32,
}

impl Cutdown {
    /// The state at boot: `attempts` and whether the fence had held the
    /// balloon, from the crumb (zero and false on a cold boot).
    pub fn boot(attempts: u8, fence_seen_inside: bool, now_s: u32, p: &Policy) -> Self {
        Self {
            armed_until_s: None,
            attempts,
            burning: false,
            ceiling_streak: 0,
            fence_streak: 0,
            fence_seen_inside,
            quiet_until_s: if attempts > 0 {
                now_s.saturating_add(u32::from(p.retry_s))
            } else {
                now_s
            },
        }
    }

    pub const fn attempts(&self) -> u8 {
        self.attempts
    }

    pub const fn burning(&self) -> bool {
        self.burning
    }

    /// Whether the geofence has held the balloon since it was last set,
    /// for the crumb.
    pub const fn fence_seen_inside(&self) -> bool {
        self.fence_seen_inside
    }

    /// A geofence edge changed: disarm the fence until a fix inside.
    pub fn fence_changed(&mut self) {
        self.fence_seen_inside = false;
        self.fence_streak = 0;
    }

    pub fn armed(&self, now_s: u32) -> bool {
        self.armed_until_s.is_some_and(|t| now_s < t)
    }

    pub fn arm(&mut self, now_s: u32, p: &Policy) -> Decision {
        self.armed_until_s = Some(now_s.saturating_add(u32::from(p.arm_window_s)));
        Decision::Log(Event::Armed)
    }

    pub fn disarm(&mut self) -> Decision {
        self.armed_until_s = None;
        Decision::Log(Event::Disarmed)
    }

    /// An authenticated fire.
    pub fn fire(&mut self, now_s: u32, p: &Policy) -> Decision {
        if !self.armed(now_s) {
            return Decision::Log(Event::RefusedNotArmed);
        }
        self.armed_until_s = None;
        self.start(Rule::Command, p)
    }

    /// The time passed: close an expired arm window.
    pub fn tick(&mut self, now_s: u32) -> Decision {
        match self.armed_until_s {
            Some(t) if now_s >= t => {
                self.armed_until_s = None;
                Decision::Log(Event::ArmExpired)
            }
            _ => Decision::Nothing,
        }
    }

    /// A fix, for the rules.
    pub fn fix(&mut self, fix: &FixIn, mode: Mode, now_s: u32, p: &Policy) -> Decision {
        // A fix inside the fence arms it, in any mode: on the pad first.
        if fix.valid && p.fence.is_some_and(|f| f.contains(fix.lat_e7, fix.lon_e7)) {
            self.fence_seen_inside = true;
        }
        if mode != Mode::Flight || !fix.valid {
            // An invalid fix neither counts nor breaks a streak: it says
            // nothing about where the balloon is.
            if mode != Mode::Flight {
                self.ceiling_streak = 0;
                self.fence_streak = 0;
            }
            return Decision::Nothing;
        }
        if let Some(ceiling) = p.ceiling_cm {
            if fix.three_d && fix.alt_cm > ceiling {
                self.ceiling_streak = self.ceiling_streak.saturating_add(1);
            } else if fix.three_d {
                self.ceiling_streak = 0;
            }
        }
        if let Some(fence) = p.fence {
            if fence.contains(fix.lat_e7, fix.lon_e7) || !self.fence_seen_inside {
                self.fence_streak = 0;
            } else {
                self.fence_streak = self.fence_streak.saturating_add(1);
            }
        }
        let rule = if p.ceiling_cm.is_some() && self.ceiling_streak >= p.rule_fixes {
            Rule::Ceiling
        } else if p.fence.is_some() && self.fence_streak >= p.rule_fixes {
            Rule::Geofence
        } else {
            return Decision::Nothing;
        };
        if now_s < self.quiet_until_s || self.burning {
            return Decision::Nothing;
        }
        self.start(rule, p)
    }

    fn start(&mut self, rule: Rule, p: &Policy) -> Decision {
        if self.burning {
            return Decision::Nothing;
        }
        if self.attempts >= p.attempts_max {
            return Decision::Log(Event::RefusedExhausted);
        }
        self.attempts += 1;
        self.burning = true;
        self.ceiling_streak = 0;
        self.fence_streak = 0;
        Decision::Burn {
            ms: p.burn_ms.min(BURN_MAX_MS),
            rule,
            attempt: self.attempts,
        }
    }

    /// The gate is off again.
    pub fn burn_done(&mut self, now_s: u32, p: &Policy) -> Decision {
        if !self.burning {
            return Decision::Nothing;
        }
        self.burning = false;
        self.quiet_until_s = now_s.saturating_add(u32::from(p.retry_s));
        Decision::Log(Event::BurnDone)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn policy() -> Policy {
        Policy {
            burn_ms: 4_000,
            attempts_max: 2,
            arm_window_s: 120,
            retry_s: 300,
            rule_fixes: 3,
            ceiling_cm: Some(3_000_000),
            fence: Some(Fence {
                lat_min_e7: 440_000_000,
                lat_max_e7: 460_000_000,
                lon_min_e7: -1_230_000_000,
                lon_max_e7: -1_210_000_000,
            }),
        }
    }

    fn at(alt_m: i32) -> FixIn {
        FixIn {
            valid: true,
            three_d: true,
            alt_cm: alt_m * 100,
            lat_e7: 450_000_000,
            lon_e7: -1_220_000_000,
        }
    }

    #[test]
    fn a_fire_needs_an_open_arm_window() {
        let p = policy();
        let mut c = Cutdown::boot(0, false, 0, &p);
        assert_eq!(c.fire(10, &p), Decision::Log(Event::RefusedNotArmed));
        c.arm(10, &p);
        assert_eq!(c.fire(130, &p), Decision::Log(Event::RefusedNotArmed), "the window closed at 130");
        c.arm(200, &p);
        assert_eq!(c.fire(250, &p), Decision::Burn { ms: 4_000, rule: Rule::Command, attempt: 1 });
        assert!(c.burning());
        // The fire consumed the arm.
        c.burn_done(254, &p);
        assert_eq!(c.fire(255, &p), Decision::Log(Event::RefusedNotArmed));
    }

    #[test]
    fn the_ceiling_needs_consecutive_fixes_and_flight_mode() {
        let p = policy();
        let mut c = Cutdown::boot(0, false, 0, &p);
        for t in 0..5 {
            assert_eq!(c.fix(&at(31_000), Mode::Ground, t, &p), Decision::Nothing);
        }
        assert_eq!(c.fix(&at(31_000), Mode::Flight, 10, &p), Decision::Nothing);
        assert_eq!(c.fix(&at(29_000), Mode::Flight, 20, &p), Decision::Nothing, "back under: the streak restarts");
        assert_eq!(c.fix(&at(31_000), Mode::Flight, 30, &p), Decision::Nothing);
        let invalid = FixIn { valid: false, ..at(10) };
        assert_eq!(c.fix(&invalid, Mode::Flight, 35, &p), Decision::Nothing);
        assert_eq!(c.fix(&at(31_000), Mode::Flight, 40, &p), Decision::Nothing);
        assert_eq!(
            c.fix(&at(31_000), Mode::Flight, 50, &p),
            Decision::Burn { ms: 4_000, rule: Rule::Ceiling, attempt: 1 }
        );
    }

    #[test]
    fn the_fence_fires_outside_the_box() {
        let p = Policy { ceiling_cm: None, ..policy() };
        let mut c = Cutdown::boot(0, false, 0, &p);
        // On the pad, inside: the fence is armed.
        assert_eq!(c.fix(&at(300), Mode::Ground, 0, &p), Decision::Nothing);
        assert!(c.fence_seen_inside());
        let out = FixIn { lon_e7: -1_200_000_000, ..at(20_000) };
        assert_eq!(c.fix(&out, Mode::Flight, 1, &p), Decision::Nothing);
        assert_eq!(c.fix(&out, Mode::Flight, 2, &p), Decision::Nothing);
        assert!(matches!(c.fix(&out, Mode::Flight, 3, &p), Decision::Burn { rule: Rule::Geofence, .. }));
    }

    #[test]
    fn a_fence_that_never_held_the_balloon_never_fires() {
        let p = Policy { ceiling_cm: None, ..policy() };
        let mut c = Cutdown::boot(0, false, 0, &p);
        let out = FixIn { lon_e7: -1_200_000_000, ..at(20_000) };
        for t in 0..20 {
            assert_eq!(c.fix(&out, Mode::Flight, t, &p), Decision::Nothing);
        }
    }

    #[test]
    fn moving_the_fence_disarms_it_until_a_fix_inside() {
        let p = Policy { ceiling_cm: None, ..policy() };
        let mut c = Cutdown::boot(0, false, 0, &p);
        c.fix(&at(300), Mode::Ground, 0, &p);
        c.fence_changed();
        let out = FixIn { lon_e7: -1_200_000_000, ..at(20_000) };
        for t in 1..10 {
            assert_eq!(c.fix(&out, Mode::Flight, t, &p), Decision::Nothing);
        }
        assert!(cutdown_fence_keys_are_the_box());
    }

    fn cutdown_fence_keys_are_the_box() -> bool {
        (71..=75).all(is_fence_key) && is_fence_key(81) && !is_fence_key(70)
    }

    #[test]
    fn swapped_edges_are_refused() {
        let mut cfg = Config {
            fence_enabled: true,
            fence_lat_min_e7: 300_000_000,
            fence_lat_max_e7: 400_000_000,
            fence_lon_min_e7: -1_210_000_000,
            fence_lon_max_e7: -1_230_000_000,
            ..Config::default()
        };
        assert_eq!(fence_from_config(&cfg), Err(FenceProblem::LongitudeSwapped));
        assert_eq!(Policy::from_config(&cfg).fence, None);
        cfg.fence_antimeridian = true;
        assert!(fence_from_config(&cfg).is_ok_and(|f| f.is_some()));
        cfg.fence_lat_min_e7 = 500_000_000;
        assert_eq!(fence_from_config(&cfg), Err(FenceProblem::LatitudeSwapped));
    }

    #[test]
    fn a_fence_across_the_antimeridian() {
        let f = Fence {
            lat_min_e7: -100_000_000,
            lat_max_e7: 100_000_000,
            lon_min_e7: 1_790_000_000,
            lon_max_e7: -1_790_000_000,
        };
        assert!(f.contains(0, 1_799_000_000));
        assert!(f.contains(0, -1_799_000_000));
        assert!(!f.contains(0, 0));
    }

    #[test]
    fn retries_wait_and_attempts_run_out() {
        let p = policy();
        let mut c = Cutdown::boot(0, false, 0, &p);
        for t in 1..=3 {
            c.fix(&at(31_000), Mode::Flight, t, &p);
        }
        assert!(c.burning());
        c.burn_done(10, &p);
        // Still above: the rule counts again, but waits out the retry time.
        for t in 11..=200 {
            assert_eq!(c.fix(&at(31_000), Mode::Flight, t, &p), Decision::Nothing);
        }
        assert!(matches!(
            c.fix(&at(31_000), Mode::Flight, 310, &p),
            Decision::Burn { attempt: 2, .. }
        ));
        c.burn_done(314, &p);
        c.arm(700, &p);
        assert_eq!(c.fire(701, &p), Decision::Log(Event::RefusedExhausted));
        assert_eq!(c.attempts(), 2);
    }

    #[test]
    fn a_reset_does_not_resume_a_burn_and_quiets_the_rules() {
        let p = policy();
        let mut c = Cutdown::boot(0, false, 0, &p);
        c.arm(0, &p);
        assert!(matches!(c.fire(1, &p), Decision::Burn { .. }));
        // Reset mid-burn: the crumb says one attempt.
        let mut c = Cutdown::boot(c.attempts(), c.fence_seen_inside(), 1_000, &p);
        assert!(!c.burning());
        assert!(!c.armed(1_000));
        for t in 1_000..1_010 {
            assert_eq!(c.fix(&at(31_000), Mode::Flight, t, &p), Decision::Nothing);
        }
        assert!(matches!(c.fix(&at(31_000), Mode::Flight, 1_300, &p), Decision::Burn { attempt: 2, .. }));
    }

    #[test]
    fn the_config_turns_rules_off_by_default() {
        let p = Policy::from_config(&Config::default());
        assert_eq!(p.ceiling_cm, None);
        assert_eq!(p.fence, None);
        assert!(p.burn_ms <= BURN_MAX_MS);
        let cfg = Config {
            ceiling_m: 30_000,
            fence_enabled: true,
            ..Config::default()
        };
        let p = Policy::from_config(&cfg);
        assert_eq!(p.ceiling_cm, Some(3_000_000));
        assert!(p.fence.is_some());
    }
}
