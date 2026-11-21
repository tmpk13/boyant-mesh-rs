//! The SCD40 driver against a fake sensor that follows the SCD4x datasheet
//! v1.7: commands, CRCs, which commands run during periodic measurement,
//! and a NACK on reading an empty buffer.
//!
//! Fault injection counts transactions. A driver fresh from `new` does not
//! know whether the sensor is measuring, so its first `measure_once` opens
//! with a stop; with no pressure set and the result ready at the first
//! poll, the transactions are: stop 0, start 1, poll command 2, poll read
//! 3, read command 4, read 5, stop 6.

mod common;

use boyant_sensors::bus::{Classify, I2cFault};
use boyant_sensors::scd40::{self, Error, Measurement, Scd40, Timing, Variant, command};
use common::*;

struct Scd40Model {
    periodic: bool,
    /// Not-ready answers to get_data_ready_status after each start.
    ready_after_polls: u32,
    never_ready: bool,
    polls_seen: u32,
    available: bool,
    measurement: [u16; 3],
    serial: [u16; 3],
    variant: u16,
    pending: Option<Vec<u8>>,
    /// Damage the CRC of this command's response.
    corrupt: Option<u16>,
    pressure_hpa: Option<u16>,
    commands: Vec<u16>,
}

impl Scd40Model {
    fn new() -> Self {
        Self {
            periodic: false,
            ready_after_polls: 0,
            never_ready: false,
            polls_seen: 0,
            available: false,
            // Table 11's example: 500 ppm, 25 deg C, 37 %RH.
            measurement: [0x01F4, 0x6667, 0x5EB9],
            // Table 27's example.
            serial: [0xF896, 0x9F07, 0x3BBE],
            variant: 0x0440,
            pending: None,
            corrupt: None,
            pressure_hpa: None,
            commands: Vec::new(),
        }
    }

    fn respond(&mut self, cmd: u16, words: &[u16]) {
        let mut bytes = Vec::new();
        for w in words {
            let [hi, lo] = w.to_be_bytes();
            bytes.extend_from_slice(&[hi, lo, sensirion_crc(&[hi, lo])]);
        }
        if self.corrupt == Some(cmd) {
            let last = bytes.len() - 1;
            bytes[last] ^= 0x01;
        }
        self.pending = Some(bytes);
    }
}

impl Model for Scd40Model {
    fn answers(&self, address: u8) -> bool {
        address == scd40::ADDRESS
    }

    fn write(&mut self, _address: u8, data: &[u8]) -> Result<(), I2cFault> {
        let (cmd, arg) = match *data {
            [a, b] => (u16::from_be_bytes([a, b]), None),
            [a, b, c, d, crc] => {
                if sensirion_crc(&[c, d]) != crc {
                    return Err(I2cFault::NackData);
                }
                (u16::from_be_bytes([a, b]), Some(u16::from_be_bytes([c, d])))
            }
            _ => return Err(I2cFault::NackData),
        };
        self.commands.push(cmd);
        self.pending = None;
        match (cmd, arg) {
            (command::START_PERIODIC_MEASUREMENT, None) => {
                if self.periodic {
                    return Err(I2cFault::NackData);
                }
                self.periodic = true;
                self.polls_seen = 0;
                self.available = false;
            }
            (command::STOP_PERIODIC_MEASUREMENT, None) => {
                self.periodic = false;
                self.available = false;
            }
            (command::GET_DATA_READY_STATUS, None) => {
                if self.periodic && !self.never_ready && self.polls_seen >= self.ready_after_polls {
                    self.available = true;
                }
                self.polls_seen += 1;
                let word = if self.available { 0x8006 } else { 0x8000 };
                self.respond(cmd, &[word]);
            }
            (command::READ_MEASUREMENT, None) => {
                if self.available {
                    self.available = false;
                    let m = self.measurement;
                    self.respond(cmd, &m);
                }
            }
            (command::SET_AMBIENT_PRESSURE, Some(hpa)) => self.pressure_hpa = Some(hpa),
            // Idle-only commands (Table 9, "During meas.: no").
            (command::GET_SERIAL_NUMBER, None) => {
                if self.periodic {
                    return Err(I2cFault::NackData);
                }
                let s = self.serial;
                self.respond(cmd, &s);
            }
            (command::REINIT, None) => {
                if self.periodic {
                    return Err(I2cFault::NackData);
                }
            }
            (command::GET_SENSOR_VARIANT, None) => {
                let v = self.variant;
                self.respond(cmd, &[v]);
            }
            _ => return Err(I2cFault::NackData),
        }
        Ok(())
    }

    fn read(&mut self, _address: u8, buf: &mut [u8]) -> Result<(), I2cFault> {
        // No data: the sensor NACKs the read header (section 3.6.2).
        let bytes = self.pending.take().ok_or(I2cFault::NackAddress)?;
        if bytes.len() != buf.len() {
            return Err(I2cFault::NackData);
        }
        buf.copy_from_slice(&bytes);
        Ok(())
    }
}

const STOP: u16 = command::STOP_PERIODIC_MEASUREMENT;
const START: u16 = command::START_PERIODIC_MEASUREMENT;
const READY: u16 = command::GET_DATA_READY_STATUS;
const READ: u16 = command::READ_MEASUREMENT;
const PRESSURE: u16 = command::SET_AMBIENT_PRESSURE;

const EXAMPLE: Measurement = Measurement {
    co2_ppm: 500,
    temp_cc: 2500,
    rh_cpct: 3700,
};

#[test]
fn measure_once_runs_the_documented_sequence() {
    let mut model = Scd40Model::new();
    model.ready_after_polls = 2;
    let mut bus = FakeBus::new(model);
    let mut delay = FakeDelay::default();
    let mut scd = Scd40::new(&mut bus, &mut delay);
    assert!(scd.maybe_measuring(), "unknown after an MCU reset");
    let m = block_on(scd.measure_once(Some(98_700), &Timing::DEFAULT));
    assert_eq!(m, Ok(EXAMPLE));
    assert!(!scd.maybe_measuring());
    scd.release();

    assert_eq!(
        bus.dev.commands,
        [STOP, PRESSURE, START, READY, READY, READY, READ, STOP],
        "a stop first, since the sensor may still measure from before"
    );
    assert_eq!(bus.dev.pressure_hpa, Some(987));
    assert!(!bus.dev.periodic, "left idle");
    // Table 17's frame for 98 700 Pa.
    assert!(bus.writes().contains(&vec![0xE0, 0x00, 0x03, 0xDB, 0x42]));
    // Every read is its own transaction after the command's execution
    // time, never a repeated START.
    assert!(bus.log.iter().all(|t| t.ops.len() == 1));
    assert_eq!(delay.waits_ms(), [500, 1, 5000, 1, 100, 1, 100, 1, 1, 500]);
}

#[test]
fn init_stops_reinits_and_reads_the_serial() {
    let mut bus = FakeBus::new(Scd40Model::new());
    bus.dev.periodic = true; // left running before an MCU reset
    let mut delay = FakeDelay::default();
    let mut scd = Scd40::new(&mut bus, &mut delay);
    assert_eq!(block_on(scd.init()), Ok(273_325_796_834_238));
    assert!(!scd.maybe_measuring());
    scd.release();
    assert_eq!(
        bus.dev.commands,
        [STOP, command::REINIT, command::GET_SERIAL_NUMBER]
    );
    assert_eq!(delay.waits_ms(), [500, 30, 1]);
}

#[test]
fn after_init_a_reading_needs_no_leading_stop() {
    let mut bus = FakeBus::new(Scd40Model::new());
    let mut delay = FakeDelay::default();
    let mut scd = Scd40::new(&mut bus, &mut delay);
    block_on(scd.init()).unwrap();
    let m = block_on(scd.measure_once(None, &Timing::DEFAULT));
    assert_eq!(m, Ok(EXAMPLE));
    scd.release();
    assert_eq!(bus.dev.commands[3..], [START, READY, READ, STOP]);
    assert_eq!(bus.dev.pressure_hpa, None);
}

#[test]
fn never_ready_gives_up_at_the_poll_bound_and_still_stops() {
    let mut model = Scd40Model::new();
    model.never_ready = true;
    let mut bus = FakeBus::new(model);
    let mut delay = FakeDelay::default();
    let mut scd = Scd40::new(&mut bus, &mut delay);
    block_on(scd.init()).unwrap();
    let timing = Timing {
        first_poll_ms: 5000,
        poll_interval_ms: 250,
        max_polls: 4,
    };
    let r = block_on(scd.measure_once(None, &timing));
    assert_eq!(r, Err(Error::NotReady));
    assert_eq!(r.unwrap_err().fault(), I2cFault::Stalled);
    assert!(!scd.maybe_measuring());
    scd.release();
    assert_eq!(
        bus.dev.commands[3..],
        [START, READY, READY, READY, READY, STOP]
    );
    assert!(!bus.dev.periodic);
    // No wait after the last poll.
    assert_eq!(
        delay.waits_ms()[3..],
        [5000, 1, 250, 1, 250, 1, 250, 1, 500]
    );
}

#[test]
fn zero_polls_still_polls_once() {
    let mut bus = FakeBus::new(Scd40Model::new());
    let mut delay = FakeDelay::default();
    let mut scd = Scd40::new(&mut bus, &mut delay);
    let timing = Timing {
        max_polls: 0,
        ..Timing::DEFAULT
    };
    assert_eq!(block_on(scd.measure_once(None, &timing)), Ok(EXAMPLE));
}

#[test]
fn a_crc_failure_is_reported_and_the_sensor_still_stopped() {
    let mut model = Scd40Model::new();
    model.corrupt = Some(READ);
    let mut bus = FakeBus::new(model);
    let mut delay = FakeDelay::default();
    let mut scd = Scd40::new(&mut bus, &mut delay);
    let r = block_on(scd.measure_once(None, &Timing::DEFAULT));
    assert_eq!(r, Err(Error::Crc));
    assert_eq!(r.unwrap_err().fault(), I2cFault::Integrity);
    assert!(!scd.maybe_measuring());
    scd.release();
    assert_eq!(bus.dev.commands.last(), Some(&STOP));
    assert!(!bus.dev.periodic);
}

#[test]
fn crc_failures_in_the_serial_and_the_ready_status() {
    let mut model = Scd40Model::new();
    model.corrupt = Some(command::GET_SERIAL_NUMBER);
    let mut bus = FakeBus::new(model);
    let mut delay = FakeDelay::default();
    let mut scd = Scd40::new(&mut bus, &mut delay);
    assert_eq!(block_on(scd.init()), Err(Error::Crc));
    scd.release();

    bus.dev.corrupt = Some(READY);
    let mut scd = Scd40::new(&mut bus, &mut delay);
    assert_eq!(
        block_on(scd.measure_once(None, &Timing::DEFAULT)),
        Err(Error::Crc)
    );
    scd.release();
    assert!(!bus.dev.periodic);
}

#[test]
fn a_stuck_bus_fails_fast_and_bounded() {
    let mut bus = FakeBus::new(Scd40Model::new());
    bus.stuck = Some(I2cFault::Timeout);
    let mut delay = FakeDelay::default();
    let mut scd = Scd40::new(&mut bus, &mut delay);
    // The leading stop fails, and nothing more is tried.
    let r = block_on(scd.measure_once(Some(100_000), &Timing::DEFAULT));
    assert_eq!(r, Err(Error::I2c(I2cFault::Timeout)));
    assert_eq!(r.unwrap_err().fault(), I2cFault::Timeout);
    assert!(scd.maybe_measuring());
    // Every entry point fails at its first transaction.
    assert_eq!(block_on(scd.init()), Err(Error::I2c(I2cFault::Timeout)));
    assert_eq!(
        block_on(scd.data_ready()),
        Err(Error::I2c(I2cFault::Timeout))
    );
    scd.release();
    assert_eq!(bus.log.len(), 3);
    assert_eq!(delay.total_ms(), 0, "no wait follows a failed command");
}

#[test]
fn a_failed_start_is_followed_by_a_stop() {
    let mut bus = FakeBus::new(Scd40Model::new());
    bus.fail_nth(1, I2cFault::Timeout);
    let mut delay = FakeDelay::default();
    let mut scd = Scd40::new(&mut bus, &mut delay);
    let r = block_on(scd.measure_once(None, &Timing::DEFAULT));
    assert_eq!(r, Err(Error::I2c(I2cFault::Timeout)));
    assert!(
        !scd.maybe_measuring(),
        "the stop after the failed start went through"
    );
    scd.release();
    // The failed start never reached the sensor.
    assert_eq!(bus.dev.commands, [STOP, STOP]);
    assert_eq!(bus.log.len(), 3);
}

#[test]
fn a_nack_while_polling_stops_and_reports() {
    let mut model = Scd40Model::new();
    model.ready_after_polls = 5;
    let mut bus = FakeBus::new(model);
    // stop 0, start 1, first poll 2 and 3, second poll 4 and 5.
    bus.fail_nth(5, I2cFault::NackAddress);
    let mut delay = FakeDelay::default();
    let mut scd = Scd40::new(&mut bus, &mut delay);
    let r = block_on(scd.measure_once(None, &Timing::DEFAULT));
    assert_eq!(r, Err(Error::I2c(I2cFault::NackAddress)));
    assert!(!scd.maybe_measuring());
    scd.release();
    assert_eq!(bus.dev.commands, [STOP, START, READY, READY, STOP]);
    assert!(!bus.dev.periodic);
}

#[test]
fn a_failed_final_stop_is_reported_and_retried_first_next_time() {
    let mut bus = FakeBus::new(Scd40Model::new());
    bus.fail_nth(6, I2cFault::Bus);
    let mut delay = FakeDelay::default();
    let mut scd = Scd40::new(&mut bus, &mut delay);
    let r = block_on(scd.measure_once(None, &Timing::DEFAULT));
    assert_eq!(
        r,
        Err(Error::I2c(I2cFault::Bus)),
        "the reading worked, the stop did not"
    );
    assert!(scd.maybe_measuring());
    // The next reading stops the sensor first, then runs normally.
    assert_eq!(
        block_on(scd.measure_once(None, &Timing::DEFAULT)),
        Ok(EXAMPLE)
    );
    assert!(!scd.maybe_measuring());
    scd.release();
    assert_eq!(
        bus.dev.commands,
        [STOP, START, READY, READ, STOP, START, READY, READ, STOP]
    );
    assert!(!bus.dev.periodic);
}

#[test]
fn set_ambient_pressure_clamps_and_sends_a_crc() {
    let mut bus = FakeBus::new(Scd40Model::new());
    let mut delay = FakeDelay::default();
    let mut scd = Scd40::new(&mut bus, &mut delay);
    // 50 kPa, around 5.5 km: below what the sensor accepts.
    assert_eq!(block_on(scd.set_ambient_pressure(50_000)), Ok(700));
    assert_eq!(block_on(scd.set_ambient_pressure(101_325)), Ok(1013));
    scd.release();
    assert_eq!(bus.dev.pressure_hpa, Some(1013));
    let w = bus.writes();
    assert_eq!(w[0], [0xE0, 0x00, 0x02, 0xBC, sensirion_crc(&[0x02, 0xBC])]);
}

#[test]
fn variant_and_an_empty_buffer() {
    let mut bus = FakeBus::new(Scd40Model::new());
    let mut delay = FakeDelay::default();
    let mut scd = Scd40::new(&mut bus, &mut delay);
    assert_eq!(block_on(scd.sensor_variant()), Ok(Variant::Scd40));
    block_on(scd.start_periodic_measurement()).unwrap();
    // Nothing measured yet: the sensor NACKs the read.
    assert_eq!(
        block_on(scd.read_measurement()),
        Err(Error::I2c(I2cFault::NackAddress))
    );
    assert_eq!(
        block_on(scd.data_ready()),
        Ok(true),
        "the fake is ready at once"
    );
    assert_eq!(block_on(scd.read_measurement()), Ok(EXAMPLE));
    block_on(scd.stop_periodic_measurement()).unwrap();
    // The idle-only serial works again after the stop.
    assert_eq!(block_on(scd.serial_number()), Ok(273_325_796_834_238));
}
