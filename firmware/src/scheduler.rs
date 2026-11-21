//! The scheduler: one wake after another, as `boyant_proto::schedule`
//! plans them.
//!
//! A wake: close the radio token and get a fix (the radios stay quiet while
//! the GNSS acquires), read the sensors, feed the altitude to the mode
//! machine and the fix to the cutdown's rules, check the battery, open the
//! token for the downlink and its command window, then the mesh slot, act
//! on any commands that came in, and sleep until the next wake - decided
//! after the samples, so a burst seen now shortens this sleep. Each step is
//! a numbered job for another task, awaited with a bound: a worker that
//! hangs costs its result and a fault, the monitor deals with the worker,
//! and its late result cannot answer a later job.

use boyant_proto::atmosphere;
use boyant_proto::command::Kind;
use boyant_proto::config::{self, Value};
use boyant_proto::crumb::FLAG_FENCE_SEEN;
use boyant_proto::cutdown::{self, Cutdown, Decision, FixIn, Policy};
use boyant_proto::evlog::{Event, Kind as LogKind};
use boyant_proto::health::Fault;
use boyant_proto::mode::{Change, Machine, Mode, Sample, Source};
use boyant_proto::power::{Shed, Thresholds as ShedThresholds};
use boyant_proto::requests::Request;
use boyant_proto::schedule::{self, Context, Gnss};
use boyant_proto::supervise::{Phase, Task};
use embassy_futures::select::{Either, select};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Instant, Timer, with_timeout};

use crate::monitor::{beat, beat_wait, uptime_s};
use crate::shared::{self, DownlinkJob, SensorJob, new_job_id};

/// Slack on top of a worker's own bound before the scheduler gives up on it.
const JOB_SLACK_MS: u32 = 5_000;

/// Wait up to `bound_ms` for job `id`'s result; a result for another job
/// (one given up on earlier) is dropped.
async fn job_done<R: Send>(sig: &Signal<CriticalSectionRawMutex, (u32, R)>, id: u32, bound_ms: u32) -> Option<R> {
    beat_wait(Task::Scheduler, Phase::Wait, bound_ms);
    let deadline = Instant::now() + Duration::from_millis(u64::from(bound_ms));
    loop {
        let left = deadline.saturating_duration_since(Instant::now());
        match with_timeout(left, sig.wait()).await {
            Ok((got, r)) if got == id => return Some(r),
            Ok(_) => continue,
            Err(_) => return None,
        }
    }
}

fn log_change(c: &Change, alt_cm: i32) {
    crate::log::post(
        Event::new(
            LogKind::Mode,
            u16::from(c.to.as_wire()),
            [u32::from(c.from.as_wire()), c.why as u32, (alt_cm / 100) as u32, 0],
        )
        .with_text(c.to.as_str()),
    );
}

/// Enter a mode: the crumb first, in the same critical section, so a reset
/// right after never finds the old one.
fn set_mode(m: Mode) {
    critical_section::with(|_| {
        crate::crumb::update(|c| c.mode = m.as_wire());
        shared::with(|s| s.mode = m);
    });
}

/// Report a geofence the config describes but that is not a box.
fn check_fence(cfg: &config::Config) {
    if let Err(problem) = cutdown::fence_from_config(cfg) {
        let text = match problem {
            cutdown::FenceProblem::LatitudeSwapped => "fence: south edge not below north",
            cutdown::FenceProblem::LongitudeSwapped => "fence: west edge not below east",
        };
        crate::log::post(Event::new(LogKind::Config, 2, [problem as u32, 0, 0, 0]).with_text(text));
        shared::fault_detail(Fault::CommandRefused, 0x200 | problem as u32);
    }
}

/// Keep the crumb's fence flag in step with the cutdown.
fn persist_fence_flag(cut: &Cutdown) {
    let seen = cut.fence_seen_inside();
    crate::crumb::update(|c| {
        if seen {
            c.flags |= FLAG_FENCE_SEEN;
        } else {
            c.flags &= !FLAG_FENCE_SEEN;
        }
    });
}

#[embassy_executor::task]
pub async fn scheduler(start_mode: Mode, burn_attempts: u8, fence_seen: bool) {
    let mut modes = Machine::new(start_mode);
    let mut wake_in_mode: u32 = 1;
    let mut last_bmv080: Option<u32> = None;
    let mut last_fix_at: Option<u32> = None;
    let (policy, cfg0) = shared::with(|s| (Policy::from_config(&s.cfg), s.cfg));
    check_fence(&cfg0);
    let mut cut = Cutdown::boot(burn_attempts, fence_seen, uptime_s(), &policy);

    loop {
        beat(Task::Scheduler, Phase::Plan);
        let now_s = uptime_s();
        let (cfg, shed) = shared::with(|s| (s.cfg, s.shed));
        let policy = Policy::from_config(&cfg);
        // A source not heard from in three fast wakes no longer holds a
        // transition open.
        let max_age_s = u32::from(cfg.wake_descent_s) * 3;
        let cx = Context {
            mode: modes.mode(),
            pending: modes.pending_at(now_s, max_age_s),
            armed: cut.armed(now_s),
            wake: wake_in_mode,
            now_s,
            last_bmv080_s: last_bmv080,
            shed,
            bmv080_present: crate::sensors::bmv080_present(),
        };
        let plan = schedule::plan(&cfg, &cx);
        defmt::info!("wake {}: {} {}", wake_in_mode, modes.mode(), plan);

        // 1. The fix, with the token closed. A radio still holding the
        // token from the last command window finishes first: its transmit
        // is bounded, and its release closes the token.
        let mut fresh_fix = false;
        if plan.gnss != Gnss::Off {
            beat_wait(Task::Scheduler, Phase::Wait, 5_000);
            let mut closed = false;
            for _ in 0..100 {
                if shared::with(|s| s.token.close()) {
                    closed = true;
                    break;
                }
                Timer::after_millis(50).await;
            }
            if !closed {
                shared::fault(Fault::Lora);
            }
            let id = new_job_id();
            shared::GNSS_JOB.signal((id, plan.gnss));
            let bound = match plan.gnss {
                Gnss::Fix { timeout_s } => u32::from(timeout_s) * 1_000 + JOB_SLACK_MS,
                _ => 3_000 + JOB_SLACK_MS,
            };
            match job_done(&shared::GNSS_DONE, id, bound).await {
                Some(got) => fresh_fix = got,
                None => shared::fault(Fault::GnssSilent),
            }
        } else {
            shared::GNSS_JOB.signal((new_job_id(), Gnss::Off));
        }
        shared::with(|s| s.token.open());

        // 2. The sensors.
        if plan.bme688 || plan.scd40 || plan.bmv080 {
            let id = new_job_id();
            shared::SENSOR_JOB.signal((
                id,
                SensorJob {
                    bme688: plan.bme688,
                    scd40: plan.scd40,
                    bmv080: plan.bmv080,
                },
            ));
            let bound = if plan.bmv080 { 25_000 } else { 15_000 } + JOB_SLACK_MS;
            if job_done(&shared::SENSOR_DONE, id, bound).await.is_none() {
                shared::fault(Fault::I2cBus);
            }
            if plan.bmv080 {
                last_bmv080 = Some(now_s);
            }
        }

        // 3. The mode machine, a sample per source, each change persisted
        // at once; then the cutdown's rules on the fix.
        beat(Task::Scheduler, Phase::Plan);
        let th = cfg.thresholds();
        let (fix, pressure) = shared::with(|s| (s.fix, s.readings.pressure_pa));
        let fresh = fix.filter(|f| fresh_fix && f.valid && Some(f.at_s) != last_fix_at);
        if let Some(f) = fresh.filter(|f| f.three_d) {
            let s = Sample {
                t_s: f.at_s,
                alt_cm: f.alt_cm,
                source: Source::Gnss,
                ground_speed_cms: Some(f.ground_speed_cms),
            };
            if let Some(c) = modes.sample(s, &th) {
                set_mode(c.to);
                log_change(&c, f.alt_cm);
                wake_in_mode = 0;
            }
        }
        // The pressure is fresh: the sensors task clears it before each
        // attempt, so a BME688 that stopped answering feeds nothing.
        if let (true, Some(pa)) = (plan.bme688, pressure) {
            let alt_cm = atmosphere::altitude_cm(pa);
            let s = Sample {
                t_s: now_s,
                alt_cm,
                source: Source::Pressure,
                ground_speed_cms: None,
            };
            if let Some(c) = modes.sample(s, &th) {
                set_mode(c.to);
                log_change(&c, alt_cm);
                wake_in_mode = 0;
            }
        }
        if let Some(f) = fresh {
            last_fix_at = Some(f.at_s);
            let d = cut.fix(
                &FixIn {
                    valid: f.valid,
                    three_d: f.three_d,
                    alt_cm: f.alt_cm,
                    lat_e7: f.lat_e7,
                    lon_e7: f.lon_e7,
                },
                modes.mode(),
                now_s,
                &policy,
            );
            persist_fence_flag(&cut);
            run_decision(d, &mut cut, &policy).await;
        }
        if let Decision::Log(e) = cut.tick(now_s) {
            crate::log::post(Event::new(LogKind::Cutdown, e as u16, [0; 4]));
        }

        // 4. The supply. The scheduler reads it itself, under its own
        // heartbeat: beating another task's would hide that task's stall.
        beat(Task::Scheduler, Phase::Battery);
        if let Some(mv) = crate::battery::read_mv().await {
            let th = ShedThresholds {
                bmv080_mv: cfg.shed_bmv080_mv,
                scd40_mv: cfg.shed_scd40_mv,
                slow_mv: cfg.shed_slow_mv,
            };
            let next = Shed::next(shed, mv, &th);
            shared::with(|s| {
                s.readings.battery_mv = Some(mv);
                s.shed = next;
            });
            if next != shed {
                crate::log::post(Event::new(LogKind::Power, next as u16, [u32::from(mv), 0, 0, 0]));
            }
        }

        let (r, fix) = shared::with(|s| (s.readings, s.fix));
        defmt::info!(
            "readings: batt {} mV, bme688 {} Pa {} cC {} c%RH {} ohm, scd40 {} ppm, fix {}",
            r.battery_mv,
            r.pressure_pa,
            r.temp_cc,
            r.rh_cpct,
            r.gas_ohm,
            r.co2_ppm,
            fix
        );

        // 5. The downlink and its command window; the RDF tone.
        if plan.downlink != schedule::Downlink::None || plan.listen_ms != 0 || plan.rdf {
            let id = new_job_id();
            shared::DOWNLINK_JOB.signal((
                id,
                DownlinkJob {
                    downlink: plan.downlink,
                    listen_ms: plan.listen_ms,
                    rdf: plan.rdf,
                },
            ));
            let bound = u32::from(plan.listen_ms) + 5_000 + JOB_SLACK_MS;
            if job_done(&shared::DOWNLINK_DONE, id, bound).await.is_none() {
                shared::fault(Fault::Cc1200Timeout);
            }
        }

        // 6. The mesh slot.
        if plan.mesh {
            let id = new_job_id();
            shared::MESH_JOB.signal((id, cfg.mesh_listen_ms));
            let bound = u32::from(cfg.mesh_listen_ms) + 10_000 + JOB_SLACK_MS;
            if job_done(&shared::MESH_DONE, id, bound).await.is_none() {
                shared::fault(Fault::Lora);
            }
        }

        // 7. Commands, then the record of them is clear for the sleep.
        handle_requests(&mut modes, &mut cut, &policy).await;
        shared::REQUEST.reset();

        // The divider's raw code beside VDDA: on the bench, it shows
        // whether the ADC's reference is the cell (notes/sensors.md, Battery
        // voltage).
        let vsense = crate::battery::read_vsense_raw().await.unwrap_or(0);
        crate::status::line(format_args!(
            "{} wake {} fix {} batt {} vsense {} faults {}{}",
            modes.mode().as_str(),
            wake_in_mode,
            fresh_fix,
            shared::with(|s| s.readings.battery_mv.unwrap_or(0)),
            vsense,
            shared::with(|s| s.health.total()),
            if cut.armed(uptime_s()) { " ARMED" } else { "" },
        ))
        .await;

        // 8. Sleep, decided now.
        wake_in_mode = wake_in_mode.saturating_add(1);
        let now_s = uptime_s();
        let after = Context {
            mode: modes.mode(),
            pending: modes.pending_at(now_s, max_age_s),
            armed: cut.armed(now_s),
            wake: wake_in_mode,
            now_s,
            ..cx
        };
        let cfg = shared::with(|s| s.cfg);
        let sleep_s = schedule::next_wake_s(&cfg, &after);
        beat_wait(Task::Scheduler, Phase::Wait, sleep_s * 1_000);
        // Only a command filed during the sleep cuts it short; none is
        // today, since the radios sleep too.
        if let Either::Second(()) = select(Timer::after_secs(u64::from(sleep_s)), shared::REQUEST.wait()).await {
            handle_requests(&mut modes, &mut cut, &policy).await;
        }
    }
}

/// Carry out a cutdown decision: log it, or hand the burn to the cutdown
/// task and wait for it.
async fn run_decision(d: Decision, cut: &mut Cutdown, policy: &Policy) {
    match d {
        Decision::Nothing => {}
        Decision::Log(e) => {
            crate::log::post(Event::new(LogKind::Cutdown, e as u16, [u32::from(cut.attempts()), 0, 0, 0]));
        }
        Decision::Burn { ms, .. } => {
            let id = new_job_id();
            shared::BURN_JOB.signal((id, d));
            if job_done(&shared::BURN_DONE, id, u32::from(ms) + JOB_SLACK_MS).await.is_none() {
                // The gate is the one output that must not stay on.
                crate::cutdown::gate_off();
            }
            let e = cut.burn_done(uptime_s(), policy);
            if let Decision::Log(e) = e {
                crate::log::post(Event::new(LogKind::Cutdown, e as u16, [u32::from(cut.attempts()), 0, 0, 0]));
            }
        }
    }
}

/// Persist the command counter, then act. A command whose counter could
/// not be stored is not acted on: after a reset it could be replayed.
async fn handle_requests(modes: &mut Machine, cut: &mut Cutdown, policy: &Policy) {
    loop {
        let Some(req) = shared::with(|s| s.requests.take()) else {
            return;
        };
        beat(Task::Scheduler, Phase::Persist);
        let (key, counter) = shared::with(|s| (s.key, s.last_counter));
        let stored = match key {
            Some(k) if k.counter < counter => crate::store::save_counter(&k, counter).is_ok(),
            Some(_) => true,
            None => false,
        };
        if !stored {
            shared::fault(Fault::FlashWrite);
            continue;
        }
        shared::with(|s| {
            if let Some(k) = s.key.as_mut() {
                k.counter = counter;
            }
        });
        beat(Task::Scheduler, Phase::Plan);
        let now_s = uptime_s();
        match req {
            Request::Cutdown(Kind::Arm) => run_decision(cut.arm(now_s, policy), cut, policy).await,
            Request::Cutdown(Kind::Disarm) => run_decision(cut.disarm(), cut, policy).await,
            Request::Cutdown(Kind::Fire) => {
                let d = cut.fire(now_s, policy);
                run_decision(d, cut, policy).await;
            }
            Request::Cutdown(_) => {}
            Request::Mode(m) => {
                if let Some(c) = Mode::from_wire(m).and_then(|m| modes.command(m)) {
                    set_mode(c.to);
                    log_change(&c, 0);
                }
            }
            Request::Set { key, value } => {
                let applied = shared::with(|s| {
                    let mut cfg = s.cfg;
                    match cfg.set(key, Value::Int(i64::from(value))) {
                        Ok(()) => {
                            s.cfg = cfg;
                            Some(cfg)
                        }
                        Err(_) => None,
                    }
                });
                match applied {
                    Some(cfg) => {
                        if cutdown::is_fence_key(key) {
                            // A fence being moved is not armed until it has
                            // held the balloon again.
                            cut.fence_changed();
                            persist_fence_flag(cut);
                            check_fence(&cfg);
                        }
                        match crate::store::save_config(&cfg) {
                            Ok(seq) => crate::log::post(
                                Event::new(LogKind::Config, 1, [seq, u32::from(key), value as u32, 0])
                                    .with_text(config::key_by_id(key).map_or("?", |k| k.name)),
                            ),
                            Err(_) => shared::fault(Fault::FlashWrite),
                        }
                    }
                    None => shared::fault_detail(Fault::CommandRefused, 0x100 | u32::from(key)),
                }
            }
            Request::Reset => {
                crate::crumb::update(|c| c.reason = boyant_proto::crumb::Reason::Commanded);
                Timer::after_millis(100).await;
                cortex_m::peripheral::SCB::sys_reset();
            }
            Request::Ping(counter) => {
                crate::log::post(Event::new(LogKind::Note, 3, [counter, 0, 0, 0]).with_text("ping"));
            }
        }
    }
}
