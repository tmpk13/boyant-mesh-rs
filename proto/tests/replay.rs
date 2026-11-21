//! Flight replays: altitude profiles through the mode machine, the schedule
//! and the energy model, wake by wake, as the scheduler would run them.
//!
//! The profiles are synthetic - no flight of this board exists yet: a
//! latex flight (ascent at 5 m/s, burst at 32 km, a parachute descent that
//! slows from about 50 m/s to 5 m/s, two hours on the ground), the same
//! with the GNSS dropping out above 18 km so pressure carries the mode, and
//! a float at 30 km for two days. A recorded flight goes in the same driver
//! when one exists. Checked: the transitions and their delays, what is
//! transmitted, and the charge used.

use boyant_proto::atmosphere::altitude_cm;
use boyant_proto::config::{Callsign, Config};
use boyant_proto::energy::{mah_x10, mesh_phy, wake_uc, SLEEP_UA};
use boyant_proto::mode::{Machine, Mode, Sample, Source};
use boyant_proto::power::Shed;
use boyant_proto::schedule::{next_wake_s, plan, Context, Gnss};

const PAD_CM: i32 = 30_000;
const LAUNCH_S: u32 = 1_800;
const BURST_CM: i32 = 3_200_000;
const ASCENT_CMS: i32 = 500;

/// The latex flight. Returns the profile and the burst and landing times.
fn latex(gnss_ceiling_cm: i32) -> (impl Fn(u32) -> (i32, bool), u32, u32) {
    let ascent_s = ((BURST_CM - PAD_CM) / ASCENT_CMS) as u32;
    let burst_s = LAUNCH_S + ascent_s;
    // Descent: v = 5 m/s * e^(h / 14 km), integrated in one-second steps.
    let mut descent: Vec<i32> = vec![BURST_CM];
    let mut h = f64::from(BURST_CM) / 100.0;
    while h > f64::from(PAD_CM) / 100.0 {
        h -= 5.0 * (h / 14_000.0).exp();
        descent.push((h * 100.0).max(f64::from(PAD_CM)) as i32);
    }
    let land_s = burst_s + descent.len() as u32;
    let profile = move |t: u32| {
        let alt = if t < LAUNCH_S {
            PAD_CM
        } else if t < burst_s {
            PAD_CM + (t - LAUNCH_S) as i32 * ASCENT_CMS
        } else if t < land_s {
            descent[(t - burst_s) as usize]
        } else {
            PAD_CM
        };
        // A few meters of deterministic noise, as a GNSS altitude has.
        let noise = ((t.wrapping_mul(2_654_435_761) >> 24) % 1_000) as i32 - 500;
        (alt + noise, alt < gnss_ceiling_cm)
    };
    (profile, burst_s, land_s)
}

#[derive(Debug, Default)]
struct Log {
    changes: Vec<(u32, Mode)>,
    wakes: u32,
    packets: u32,
    mesh_frames: u32,
    uc: u64,
}

fn cfg() -> Config {
    Config {
        callsign: Callsign::new("N0CALL").expect("valid"),
        mesh_address: 9,
        ..Config::default()
    }
}

/// Run the scheduler over `profile` (the altitude in cm at a time, and
/// whether the GNSS has a fix there) from `start` until `end_s`.
fn run(profile: &dyn Fn(u32) -> (i32, bool), start: Mode, end_s: u32) -> Log {
    let cfg = cfg();
    let th = cfg.thresholds();
    let phy = mesh_phy(&cfg);
    let mut m = Machine::new(start);
    let mut log = Log::default();
    let mut t = 0u32;
    let mut wake_in_mode = 1u32;
    let mut last_bmv080 = None;
    while t < end_s {
        let cx = Context {
            mode: m.mode(),
            pending: m.pending(),
            armed: false,
            wake: wake_in_mode,
            now_s: t,
            last_bmv080_s: last_bmv080,
            shed: Shed::None,
            bmv080_present: true,
        };
        let p = plan(&cfg, &cx);
        log.wakes += 1;
        log.packets += p.downlink.packets();
        log.mesh_frames += u32::from(p.mesh);
        log.uc += wake_uc(&cfg, &p, &phy);
        if p.bmv080 {
            last_bmv080 = Some(t);
        }
        // What this wake sees: a GNSS altitude when the plan runs the
        // receiver and it has a fix, a pressure altitude when the BME688 is
        // read. The machine keeps a track per source.
        let (alt_cm, has_fix) = profile(t);
        let mut samples = Vec::new();
        if p.gnss != Gnss::Off && has_fix {
            samples.push(Sample { t_s: t, alt_cm, source: Source::Gnss, ground_speed_cms: Some(0) });
        }
        if p.bme688 {
            let pa = standard_pressure_pa(alt_cm);
            samples.push(Sample { t_s: t, alt_cm: altitude_cm(pa), source: Source::Pressure, ground_speed_cms: None });
        }
        for sample in samples {
            if let Some(c) = m.sample(sample, &th) {
                log.changes.push((t, c.to));
                wake_in_mode = 0;
            }
        }
        wake_in_mode += 1;
        // The sleep is decided after the samples.
        let after = Context { mode: m.mode(), pending: m.pending(), wake: wake_in_mode, ..cx };
        t += next_wake_s(&cfg, &after);
    }
    log.uc += SLEEP_UA * u64::from(end_s);
    log
}

/// The standard atmosphere's pressure at an altitude, by bisection on the
/// table the firmware inverts.
fn standard_pressure_pa(alt_cm: i32) -> u32 {
    let (mut lo, mut hi) = (1u32, 120_000u32);
    while lo + 1 < hi {
        let mid = (lo + hi) / 2;
        if altitude_cm(mid) > alt_cm { lo = mid } else { hi = mid }
    }
    hi
}

fn change_at(log: &Log, to: Mode) -> Option<u32> {
    log.changes.iter().find(|c| c.1 == to).map(|c| c.0)
}

#[test]
fn a_latex_flight_goes_through_every_mode_in_order() {
    let (profile, burst_s, land_s) = latex(i32::MAX);
    let log = run(&profile, Mode::Ground, land_s + 7_200);
    let modes: Vec<Mode> = log.changes.iter().map(|c| c.1).collect();
    assert_eq!(modes, [Mode::Flight, Mode::Descent, Mode::Landed], "{:?}", log.changes);
    let launch = change_at(&log, Mode::Flight).expect("launch");
    assert!(launch - LAUNCH_S <= 60, "launch noticed after {} s", launch - LAUNCH_S);
    let fall = change_at(&log, Mode::Descent).expect("descent");
    // A ten-minute flight cadence, then the pending change speeds it up.
    assert!(fall - burst_s <= 600 + 3 * 30, "burst noticed after {} s", fall - burst_s);
    let landed = change_at(&log, Mode::Landed).expect("landed");
    assert!(landed - land_s <= 600 + 120, "landing noticed after {} s", landed - land_s);
    // The whole flight costs a few mAh.
    let mah = mah_x10(log.uc);
    assert!(mah < 600, "{mah} tenths of a mAh");
    assert!(log.packets > 100 && log.mesh_frames > 25, "{log:?}");
}

#[test]
fn pressure_carries_the_modes_when_the_gnss_quits_above_18_km() {
    let (profile, burst_s, land_s) = latex(1_800_000);
    let log = run(&profile, Mode::Ground, land_s + 7_200);
    let modes: Vec<Mode> = log.changes.iter().map(|c| c.1).collect();
    assert_eq!(modes, [Mode::Flight, Mode::Descent, Mode::Landed], "{:?}", log.changes);
    let fall = change_at(&log, Mode::Descent).expect("descent");
    assert!(fall - burst_s <= 600 + 3 * 30, "burst noticed after {} s", fall - burst_s);
}

#[test]
fn a_float_stays_in_flight_for_days_on_about_22_mah_a_day() {
    // Two days at 30 km, bobbing 120 m: the launch and the ground mode
    // before it are left out, since a day of ground mode costs a month of
    // flight and would swamp the figure.
    let float = |t: u32| -> (i32, bool) {
        let wobble = ((t / 600) % 7) as i32 * 2_000 - 6_000;
        (3_000_000 + wobble, true)
    };
    let days = 2;
    let log = run(&float, Mode::Flight, 86_400 * days);
    assert!(log.changes.is_empty(), "{:?}", log.changes);
    let per_day = mah_x10(log.uc) / u64::from(days);
    assert!((200..=240).contains(&per_day), "{per_day} tenths of a mAh a day");
}

#[test]
fn a_reset_mid_flight_resumes_flight() {
    // The crumb carries the mode: starting in flight at altitude, the
    // replay never passes through ground again.
    let (profile, burst_s, land_s) = latex(i32::MAX);
    let shifted = |t: u32| profile(t + burst_s - 3_600);
    let log = run(&shifted, Mode::Flight, land_s - burst_s + 7_200);
    let modes: Vec<Mode> = log.changes.iter().map(|c| c.1).collect();
    assert_eq!(modes, [Mode::Descent, Mode::Landed], "{:?}", log.changes);
}
