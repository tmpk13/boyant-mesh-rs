//! The scheduler: one wake after another, as `boyant_proto::schedule`
//! plans them.
//!
//! A wake: close the radio token and get a fix (the radios stay quiet while
//! the GNSS acquires), read the sensors, feed the altitude to the mode
//! machine and the fix to the cutdown's rules, check the battery, open the
//! token for the downlink and its command window, then the mesh slot, act
//! on any commands that came in, and sleep until the next wake - decided
//! after the samples, so a burst seen now shortens this sleep. Each step is
//! a job for another task, awaited with a bound: a worker that hangs costs
//! its result and a fault, and the monitor deals with the worker.

use boyant_proto::atmosphere;
use boyant_proto::command::Kind;
use boyant_proto::config::{self, Value};
use boyant_proto::cutdown::{Cutdown, Decision, FixIn, Policy};
use boyant_proto::evlog::{Event, Kind as LogKind};
use boyant_proto::health::Fault;
use boyant_proto::mode::{Change, Machine, Mode, Sample, Source};
use boyant_proto::power::{Shed, Thresholds as ShedThresholds};
use boyant_proto::requests::Request;
use boyant_proto::schedule::{self, Context, Gnss};
use boyant_proto::supervise::{Phase, Task};
use embassy_futures::select::{Either, select};
use embassy_time::{Duration, Timer, with_timeout};

use crate::monitor::{beat, beat_wait, uptime_s};
use crate::shared::{self, DownlinkJob, SensorJob};

/// Slack on top of a worker's own bound before the scheduler gives up on it.
const JOB_SLACK_MS: u32 = 5_000;

async fn job_done<T>(sig: &embassy_sync::signal::Signal<embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex, T>, bound_ms: u32) -> Option<T>
where
    T: Send,
{
    beat_wait(Task::Scheduler, Phase::Wait, bound_ms);
    with_timeout(Duration::from_millis(u64::from(bound_ms)), sig.wait()).await.ok()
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

#[embassy_executor::task]
pub async fn scheduler(start_mode: Mode, burn_attempts: u8) {
    let mut modes = Machine::new(start_mode);
    let mut wake_in_mode: u32 = 1;
    let mut last_bmv080: Option<u32> = None;
    let mut last_fix_at: Option<u32> = None;
    let policy = shared::with(|s| Policy::from_config(&s.cfg));
    let mut cut = Cutdown::boot(burn_attempts, uptime_s(), &policy);

    loop {
        beat(Task::Scheduler, Phase::Plan);
        let now_s = uptime_s();
        let (cfg, shed) = shared::with(|s| (s.cfg, s.shed));
        let policy = Policy::from_config(&cfg);
        let cx = Context {
            mode: modes.mode(),
            pending: modes.pending(),
            wake: wake_in_mode,
            now_s,
            last_bmv080_s: last_bmv080,
            shed,
            bmv080_present: crate::sensors::bmv080_present(),
        };
        let plan = schedule::plan(&cfg, &cx);
        defmt::info!("wake {}: {} {}", wake_in_mode, modes.mode(), plan);

        // 1. The fix, with the token closed.
        let mut fresh_fix = false;
        if plan.gnss != Gnss::Off {
            // A radio may still hold the token from a command window: wait
            // for its bounded transmit to end.
            for _ in 0..100 {
                if shared::with(|s| s.token.close()) {
                    break;
                }
                Timer::after_millis(50).await;
            }
            // A result left over from a job the scheduler gave up on must
            // not answer this one.
            shared::GNSS_DONE.reset();
            shared::GNSS_JOB.signal(plan.gnss);
            let bound = match plan.gnss {
                Gnss::Fix { timeout_s } => u32::from(timeout_s) * 1_000 + JOB_SLACK_MS,
                _ => 3_000 + JOB_SLACK_MS,
            };
            match job_done(&shared::GNSS_DONE, bound).await {
                Some(got) => fresh_fix = got,
                None => shared::fault(Fault::GnssSilent),
            }
        } else {
            shared::GNSS_JOB.signal(Gnss::Off);
        }
        shared::with(|s| s.token.open());

        // 2. The sensors.
        if plan.bme688 || plan.scd40 || plan.bmv080 {
            shared::SENSOR_DONE.reset();
            shared::SENSOR_JOB.signal(SensorJob {
                bme688: plan.bme688,
                scd40: plan.scd40,
                bmv080: plan.bmv080,
            });
            let bound = if plan.bmv080 { 25_000 } else { 10_000 } + JOB_SLACK_MS;
            if job_done(&shared::SENSOR_DONE, bound).await.is_none() {
                shared::fault(Fault::I2cBus);
            }
            if plan.bmv080 {
                last_bmv080 = Some(now_s);
            }
        }

        // 3. The mode machine, a sample per source, and the cutdown's rules.
        beat(Task::Scheduler, Phase::Plan);
        let th = cfg.thresholds();
        let (fix, pressure) = shared::with(|s| (s.fix, s.readings.pressure_pa));
        let mut changes: [Option<(Change, i32)>; 2] = [None, None];
        if let Some(f) = fix.filter(|f| fresh_fix && f.valid && f.three_d && Some(f.at_s) != last_fix_at) {
            last_fix_at = Some(f.at_s);
            let s = Sample {
                t_s: f.at_s,
                alt_cm: f.alt_cm,
                source: Source::Gnss,
                ground_speed_cms: Some(f.ground_speed_cms),
            };
            changes[0] = modes.sample(s, &th).map(|c| (c, f.alt_cm));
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
            run_decision(d, &mut cut, &policy).await;
        }
        if let (true, Some(pa)) = (plan.bme688, pressure) {
            let alt_cm = atmosphere::altitude_cm(pa);
            let s = Sample {
                t_s: now_s,
                alt_cm,
                source: Source::Pressure,
                ground_speed_cms: None,
            };
            changes[1] = modes.sample(s, &th).map(|c| (c, alt_cm));
        }
        for (c, alt) in changes.into_iter().flatten() {
            set_mode(c.to);
            log_change(&c, alt);
            wake_in_mode = 0;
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

        // 5. The downlink and its command window; the RDF tone.
        if plan.downlink != schedule::Downlink::None || plan.listen_ms != 0 || plan.rdf {
            shared::DOWNLINK_DONE.reset();
            shared::DOWNLINK_JOB.signal(DownlinkJob {
                downlink: plan.downlink,
                listen_ms: plan.listen_ms,
                rdf: plan.rdf,
            });
            let bound = u32::from(plan.listen_ms) + 5_000 + JOB_SLACK_MS;
            if job_done(&shared::DOWNLINK_DONE, bound).await.is_none() {
                shared::fault(Fault::Cc1200Timeout);
            }
        }

        // 6. The mesh slot.
        if plan.mesh {
            shared::MESH_DONE.reset();
            shared::MESH_JOB.signal(cfg.mesh_listen_ms);
            let bound = u32::from(cfg.mesh_listen_ms) + 10_000 + JOB_SLACK_MS;
            if job_done(&shared::MESH_DONE, bound).await.is_none() {
                shared::fault(Fault::Lora);
            }
        }

        // 7. Commands.
        handle_requests(&mut modes, &mut cut, &policy).await;

        // The divider's raw code beside VDDA: on the bench, it shows
        // whether the ADC's reference is the cell (NOTES.md, Battery
        // voltage).
        let vsense = crate::battery::read_vsense_raw().await.unwrap_or(0);
        crate::status::line(format_args!(
            "{} wake {} fix {} batt {} vsense {} faults {}",
            modes.mode().as_str(),
            wake_in_mode,
            fresh_fix,
            shared::with(|s| s.readings.battery_mv.unwrap_or(0)),
            vsense,
            shared::with(|s| s.health.total()),
        ))
        .await;

        // 8. Sleep, decided now.
        wake_in_mode = wake_in_mode.saturating_add(1);
        let after = Context {
            mode: modes.mode(),
            pending: modes.pending(),
            wake: wake_in_mode,
            ..cx
        };
        let cfg = shared::with(|s| s.cfg);
        let sleep_s = schedule::next_wake_s(&cfg, &after);
        beat_wait(Task::Scheduler, Phase::Wait, sleep_s * 1_000);
        // A command filed while asleep (none is, today: the radios sleep
        // too) would cut the sleep short.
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
            shared::BURN_DONE.reset();
            shared::BURN_JOB.signal(d);
            if job_done(&shared::BURN_DONE, u32::from(ms) + JOB_SLACK_MS).await.is_none() {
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
                    Some(cfg) => match crate::store::save_config(&cfg) {
                        Ok(seq) => crate::log::post(
                            Event::new(LogKind::Config, 1, [seq, u32::from(key), value as u32, 0])
                                .with_text(config::key_by_id(key).map_or("?", |k| k.name)),
                        ),
                        Err(_) => shared::fault(Fault::FlashWrite),
                    },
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
