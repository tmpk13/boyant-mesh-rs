//! State the tasks share, and the jobs the scheduler hands out.
//!
//! The state sits behind a blocking mutex taken for a few field copies at a
//! time, never across an await. Jobs go out on signals and their results
//! come back on signals; the scheduler waits for each with a bound, so a
//! worker that hangs costs its result and a fault count, and the monitor
//! deals with the worker.

use core::cell::RefCell;
use core::sync::atomic::{AtomicU32, Ordering};

use boyant_proto::command::Kind;
use boyant_proto::config::{Config, KeyRecord};
use boyant_proto::cutdown::Decision;
use boyant_proto::evlog::{Event, Kind as LogKind};
use boyant_proto::health::{Fault, Health, Readings};
use boyant_proto::mode::Mode;
use boyant_proto::power::Shed;
use boyant_proto::requests::Requests;
use boyant_proto::schedule::{Downlink, Gnss};
use boyant_proto::supervise::{Phase, Task};
use boyant_proto::token::{Radio, Token};
use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use embassy_time::{Duration, with_timeout};

/// The latest fix, as the scheduler and the downlink use it.
#[derive(Clone, Copy, Debug, Default, defmt::Format)]
pub struct FixInfo {
    pub valid: bool,
    pub three_d: bool,
    pub sats_used: u8,
    pub lat_e7: i32,
    pub lon_e7: i32,
    pub alt_cm: i32,
    pub ground_speed_cms: u32,
    pub course_cdeg: u16,
    pub climb_cms: i16,
    pub pdop_c: u16,
    pub hdop_c: u16,
    pub vdop_c: u16,
    /// UTC as (year, month, day, hour, minute, second), when known.
    pub utc: Option<(u16, u8, u8, u8, u8, u8)>,
    pub unix_s: Option<u32>,
    /// When the fix was taken, uptime seconds.
    pub at_s: u32,
}

/// Satellites in view for AltOS's satellite packet: (svid, C/N0).
#[derive(Clone, Copy, Debug, Default, defmt::Format)]
pub struct SatList {
    pub count: u8,
    pub sats: [(u8, u8); 12],
}

pub struct State {
    pub cfg: Config,
    pub key: Option<KeyRecord>,
    /// The highest command counter accepted: in RAM at once, in flash
    /// before the command is acted on.
    pub last_counter: u32,
    pub mode: Mode,
    pub shed: Shed,
    pub health: Health,
    pub readings: Readings,
    pub fix: Option<FixInfo>,
    pub sats: SatList,
    pub requests: Requests,
    pub token: Token,
    pub boots: u32,
    pub burn_attempts: u8,
    /// The mesh node's counters, for its statistics packet.
    pub mesh_tx: u16,
    /// A signed command frame for the next mesh slot to broadcast (the
    /// ground role's uplink).
    pub uplink: Option<[u8; boyant_proto::command::FRAME_LEN]>,
}

pub static STATE: Mutex<CriticalSectionRawMutex, RefCell<Option<State>>> = Mutex::new(RefCell::new(None));

/// Run `f` on the shared state. Panics only if called before `init`, which
/// `main` does before it spawns anything.
pub fn with<R>(f: impl FnOnce(&mut State) -> R) -> R {
    STATE.lock(|s| {
        let mut s = s.borrow_mut();
        #[allow(clippy::expect_used)]
        let s = s.as_mut().expect("shared state is set before the tasks start");
        f(s)
    })
}

pub fn init(state: State) {
    STATE.lock(|s| *s.borrow_mut() = Some(state));
}

/// Count a fault and log it.
pub fn fault(f: Fault) {
    let n = with(|s| s.health.count(f));
    crate::log::post(Event::new(LogKind::Fault, f as u16, [u32::from(n), 0, 0, 0]).with_text(f.as_str()));
}

/// Count a fault with a detail word.
pub fn fault_detail(f: Fault, detail: u32) {
    let n = with(|s| s.health.count(f));
    crate::log::post(Event::new(LogKind::Fault, f as u16, [u32::from(n), detail, 0, 0]).with_text(f.as_str()));
}

/// File an authenticated command. Returns whether it was filed; only then
/// may its counter be accepted.
pub fn file_command(kind: Kind, counter: u32) -> bool {
    let filed = with(|s| s.requests.put_command(kind, counter));
    if filed == boyant_proto::requests::Filed::Full {
        return false;
    }
    REQUEST.signal(());
    true
}

/// Take the token for `radio`, waiting up to `wait_ms` for it.
pub async fn take_token(radio: Radio, wait_ms: u32) -> bool {
    let step = 50u32;
    for _ in 0..wait_ms / step + 1 {
        if with(|s| s.token.take(radio)) {
            return true;
        }
        embassy_time::Timer::after_millis(u64::from(step)).await;
    }
    false
}

pub fn release_token(radio: Radio) {
    with(|s| s.token.release(radio));
}

// -- jobs and results
//
// Every job carries a number and its result carries it back, so a result
// from a job the scheduler already gave up on cannot answer a later one.

static JOB_ID: AtomicU32 = AtomicU32::new(1);

/// A fresh job number.
pub fn new_job_id() -> u32 {
    JOB_ID.fetch_add(1, Ordering::Relaxed)
}

/// A worker's wait for its next job: re-beats every hour, so a task with
/// nothing to do for a day is not a stall.
pub async fn next_job<T: Send>(task: Task, sig: &Signal<CriticalSectionRawMutex, T>) -> T {
    loop {
        crate::monitor::beat_wait(task, Phase::Wait, 3_600_000);
        if let Ok(job) = with_timeout(Duration::from_secs(3_600), sig.wait()).await {
            return job;
        }
    }
}

/// A request was filed.
pub static REQUEST: Signal<CriticalSectionRawMutex, ()> = Signal::new();

pub static GNSS_JOB: Signal<CriticalSectionRawMutex, (u32, Gnss)> = Signal::new();
pub static GNSS_DONE: Signal<CriticalSectionRawMutex, (u32, bool)> = Signal::new();

#[derive(Clone, Copy, defmt::Format)]
pub struct SensorJob {
    pub bme688: bool,
    pub scd40: bool,
    pub bmv080: bool,
}
pub static SENSOR_JOB: Signal<CriticalSectionRawMutex, (u32, SensorJob)> = Signal::new();
pub static SENSOR_DONE: Signal<CriticalSectionRawMutex, (u32, ())> = Signal::new();

#[derive(Clone, Copy, defmt::Format)]
pub struct DownlinkJob {
    pub downlink: Downlink,
    pub listen_ms: u16,
    pub rdf: bool,
}
pub static DOWNLINK_JOB: Signal<CriticalSectionRawMutex, (u32, DownlinkJob)> = Signal::new();
pub static DOWNLINK_DONE: Signal<CriticalSectionRawMutex, (u32, ())> = Signal::new();

pub static MESH_JOB: Signal<CriticalSectionRawMutex, (u32, u16)> = Signal::new();
pub static MESH_DONE: Signal<CriticalSectionRawMutex, (u32, ())> = Signal::new();

pub static BURN_JOB: Signal<CriticalSectionRawMutex, (u32, Decision)> = Signal::new();
pub static BURN_DONE: Signal<CriticalSectionRawMutex, (u32, ())> = Signal::new();
