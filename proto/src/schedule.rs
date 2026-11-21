//! What one wake does, by mode, from the config.
//!
//! The scheduler asks [`plan`] once per wake and carries the plan out in
//! order: the fix (the radios stay quiet while it acquires), the sensors,
//! the downlink and its command window, the mesh slot, the RDF tone, then
//! Stop2 until the next wake. Every cadence is a config key; the defaults
//! follow the 10-minute flight scenario of the hardware repo's
//! POWER_OPTIONS.md, with the BMV080 hourly, its biggest lever.

use crate::config::Config;
use crate::mode::Mode;
use crate::power::Shed;

/// What the GNSS receiver does this wake.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Gnss {
    /// Asleep (ON_OFF low, backup power kept for a hot start).
    Off,
    /// Wake it, take a fix or give up at the timeout, put it back to sleep.
    Fix { timeout_s: u16 },
    /// Keep it running: ground and descent wake too often for a sleep to
    /// pay, and a running receiver has a fix on every wake.
    Continuous,
}

/// Which AltOS packets go out on the CC1200.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Downlink {
    None,
    /// Location and configuration: enough to find the board.
    Beacon,
    /// Location, satellites, configuration and the companion packet with
    /// the sensors and the board's health.
    Full,
}

impl Downlink {
    /// Packets this sends, for the energy model and the token's hold time.
    pub const fn packets(self) -> u32 {
        match self {
            Downlink::None => 0,
            Downlink::Beacon => 2,
            Downlink::Full => 4,
        }
    }
}

/// What the scheduler knows when it plans a wake.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct Context {
    pub mode: Mode,
    /// A mode change is being confirmed: wake at the descent cadence.
    pub pending: bool,
    /// The cutdown is armed: wake at the descent cadence until the arm
    /// window closes, so a fire sent after the arm finds a command window
    /// inside it (a flight wake is 600 s, the window 120 s).
    pub armed: bool,
    /// Wakes since the mode was entered, this one included.
    pub wake: u32,
    pub now_s: u32,
    /// When the BMV080 was last read; `None` since boot.
    pub last_bmv080_s: Option<u32>,
    pub shed: Shed,
    /// The BMV080 answered at boot (and Bosch's SDK is linked).
    pub bmv080_present: bool,
}

/// One wake's work.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Plan {
    pub gnss: Gnss,
    pub bme688: bool,
    pub scd40: bool,
    pub bmv080: bool,
    pub downlink: Downlink,
    /// Command receive window on the CC1200 after the downlink, ms.
    pub listen_ms: u16,
    pub mesh: bool,
    pub rdf: bool,
    /// Seconds from this wake to the next.
    pub next_wake_s: u32,
}

/// How long to sleep after a wake. Asked at the end of the wake, with the
/// mode and its pending state as the wake's samples left them: a burst
/// seen on this wake must shorten this very sleep, not the one after it.
pub fn next_wake_s(cfg: &Config, cx: &Context) -> u32 {
    plan(cfg, cx).next_wake_s
}

/// The plan for a wake.
pub fn plan(cfg: &Config, cx: &Context) -> Plan {
    let calls_set = !cfg.callsign.is_empty();
    let mesh_on = cfg.mesh_enabled && cfg.mesh_address != 0;
    let mesh_due = mesh_on && cx.wake.is_multiple_of(u32::from(cfg.mesh_every.max(1)));
    let scd40_due = |every: u32| {
        every != 0 && cx.shed < Shed::Scd40 && cx.wake.is_multiple_of(every)
    };
    let bmv080_due = cx.bmv080_present
        && cfg.bmv080_period_s != 0
        && cx.shed < Shed::Bmv080
        && cx
            .last_bmv080_s
            .is_none_or(|t| cx.now_s.saturating_sub(t) >= cfg.bmv080_period_s);
    let slow = |s: u32| if cx.shed >= Shed::Slow { s.saturating_mul(2) } else { s };
    let fix = Gnss::Fix {
        timeout_s: cfg.fix_timeout_s,
    };
    let full = if calls_set { Downlink::Full } else { Downlink::None };
    let beacon = if calls_set { Downlink::Beacon } else { Downlink::None };

    let mut p = match cx.mode {
        Mode::Stored => Plan {
            gnss: Gnss::Off,
            bme688: false,
            scd40: false,
            bmv080: false,
            downlink: Downlink::None,
            listen_ms: if cfg.stored_listen_s == 0 { 0 } else { cfg.listen_ms },
            mesh: false,
            rdf: false,
            next_wake_s: if cfg.stored_listen_s == 0 {
                21_600
            } else {
                u32::from(cfg.stored_listen_s)
            },
        },
        Mode::Ground => Plan {
            gnss: Gnss::Continuous,
            bme688: true,
            // A reading takes 5 s; once a minute is plenty for a pad check.
            scd40: scd40_due(60 / u32::from(cfg.wake_ground_s).clamp(1, 60)),
            bmv080: bmv080_due,
            downlink: full,
            listen_ms: cfg.listen_ms,
            mesh: mesh_due,
            rdf: false,
            next_wake_s: u32::from(cfg.wake_ground_s),
        },
        Mode::Flight => Plan {
            gnss: fix,
            bme688: true,
            scd40: scd40_due(u32::from(cfg.scd40_every)),
            bmv080: bmv080_due,
            downlink: full,
            listen_ms: cfg.listen_ms,
            mesh: mesh_due,
            rdf: false,
            next_wake_s: u32::from(cfg.wake_flight_s),
        },
        Mode::Descent => Plan {
            gnss: Gnss::Continuous,
            bme688: true,
            scd40: false,
            // Tracking first: no 11-second laser run while falling.
            bmv080: false,
            downlink: full,
            listen_ms: cfg.listen_ms,
            mesh: mesh_due,
            rdf: false,
            next_wake_s: u32::from(cfg.wake_descent_s),
        },
        Mode::Landed => Plan {
            gnss: fix,
            bme688: false,
            scd40: false,
            bmv080: false,
            downlink: beacon,
            listen_ms: cfg.listen_ms,
            mesh: mesh_due,
            rdf: cfg.rdf_landed && calls_set,
            next_wake_s: u32::from(cfg.wake_landed_s),
        },
    };
    if cx.pending && cx.mode.airborne() {
        p.next_wake_s = p.next_wake_s.min(u32::from(cfg.wake_descent_s));
        if p.gnss != Gnss::Off {
            p.gnss = Gnss::Continuous;
        }
    }
    if cx.armed && cx.mode != Mode::Stored {
        p.next_wake_s = p.next_wake_s.min(u32::from(cfg.wake_descent_s));
    }
    p.next_wake_s = slow(p.next_wake_s).max(1);
    p
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::Callsign;

    fn cfg() -> Config {
        Config {
            callsign: Callsign::new("N0CALL").expect("valid"),
            mesh_address: 7,
            ..Config::default()
        }
    }

    fn cx(mode: Mode, wake: u32) -> Context {
        Context {
            mode,
            pending: false,
            armed: false,
            wake,
            now_s: 10_000,
            last_bmv080_s: Some(9_000),
            shed: Shed::None,
            bmv080_present: true,
        }
    }

    #[test]
    fn flight_is_the_ten_minute_scenario() {
        let p = plan(&cfg(), &cx(Mode::Flight, 1));
        assert_eq!(p.gnss, Gnss::Fix { timeout_s: 60 });
        assert!(p.bme688 && p.scd40 && !p.bmv080);
        assert_eq!(p.downlink, Downlink::Full);
        assert!(p.mesh);
        assert_eq!(p.next_wake_s, 600);
        // An hour after the last one, the BMV080 is due.
        let mut c = cx(Mode::Flight, 7);
        c.now_s = 9_000 + 3_600;
        assert!(plan(&cfg(), &c).bmv080);
    }

    #[test]
    fn no_callsign_no_transmission() {
        let mut c = cfg();
        c.callsign = Callsign::EMPTY;
        for m in Mode::ALL {
            let p = plan(&c, &cx(m, 1));
            assert_eq!(p.downlink, Downlink::None, "{m:?}");
            assert!(!p.rdf);
        }
    }

    #[test]
    fn stored_is_silent_and_listens_rarely() {
        let p = plan(&cfg(), &cx(Mode::Stored, 1));
        assert_eq!((p.gnss, p.downlink, p.mesh, p.rdf), (Gnss::Off, Downlink::None, false, false));
        assert!(!p.bme688 && !p.scd40 && !p.bmv080);
        assert_eq!(p.next_wake_s, 600);
        let mut c = cfg();
        c.stored_listen_s = 0;
        let p = plan(&c, &cx(Mode::Stored, 1));
        assert_eq!(p.listen_ms, 0);
    }

    #[test]
    fn a_pending_change_wakes_at_the_descent_cadence_with_the_gnss_on() {
        let mut c = cx(Mode::Flight, 3);
        c.pending = true;
        let p = plan(&cfg(), &c);
        assert_eq!(p.next_wake_s, 30);
        assert_eq!(p.gnss, Gnss::Continuous);
    }

    #[test]
    fn an_armed_cutdown_wakes_at_the_descent_cadence() {
        let mut c = cx(Mode::Flight, 3);
        c.armed = true;
        let p = plan(&cfg(), &c);
        assert_eq!(p.next_wake_s, 30);
        assert!(p.listen_ms > 0 && p.mesh, "both command windows open");
    }

    #[test]
    fn shedding_drops_sensors_in_order_then_slows_down() {
        let mut c = cx(Mode::Flight, 1);
        c.now_s = 100_000;
        c.shed = Shed::Bmv080;
        let p = plan(&cfg(), &c);
        assert!(!p.bmv080 && p.scd40);
        c.shed = Shed::Scd40;
        let p = plan(&cfg(), &c);
        assert!(!p.bmv080 && !p.scd40 && p.bme688);
        assert_eq!(p.next_wake_s, 600);
        c.shed = Shed::Slow;
        assert_eq!(plan(&cfg(), &c).next_wake_s, 1_200);
    }

    #[test]
    fn landed_beacons_with_the_tone_and_no_sensors() {
        let p = plan(&cfg(), &cx(Mode::Landed, 1));
        assert_eq!(p.downlink, Downlink::Beacon);
        assert!(p.rdf && !p.bme688 && !p.scd40 && !p.bmv080);
        assert_eq!(p.next_wake_s, 300);
    }

    #[test]
    fn the_mesh_needs_an_address_and_follows_its_cadence() {
        let mut c = cfg();
        c.mesh_address = 0;
        assert!(!plan(&c, &cx(Mode::Flight, 1)).mesh);
        c.mesh_address = 9;
        c.mesh_every = 3;
        assert!(!plan(&c, &cx(Mode::Flight, 1)).mesh);
        assert!(plan(&c, &cx(Mode::Flight, 3)).mesh);
    }

    #[test]
    fn ground_reads_the_scd40_once_a_minute() {
        let c = cfg();
        let reads = (1..=24).filter(|&w| plan(&c, &cx(Mode::Ground, w)).scd40).count();
        // 24 wakes of 5 s are two minutes.
        assert_eq!(reads, 2);
    }
}
