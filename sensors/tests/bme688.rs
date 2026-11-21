//! The BME688 driver against a fake register file: pair writes, soft
//! reset, a forced measurement that lands in field 0, the new-data flag
//! clearing once read. Expected readings and register codes come from
//! Bosch's BME68x Sensor API v4.4.8 run on the same bytes (see the unit
//! tests in src/bme688.rs).

mod common;

use boyant_sensors::bme688::{
    self, Bme688, Calibration, Config, Error, FIELD_TRIES, GAS_WAIT_MAX_MS, HeaterStep,
    LEN_COEFF_ALL, Reading, SLEEP_TRIES, reg,
};
use boyant_sensors::bus::{Classify, I2cFault};
use common::*;

/// Calibration A of the unit tests (par_t1 26203, ...).
const CAL_A: &str =
    "eb6503a57d8e43d6585a8e1c97ff1f1e3cc307f8d0f41e40542a002d14789c5b66afe8e2123077108100";
/// Field 0 for 25 deg C, 101325 Pa, 40 %RH, gas adc 600 in range 5, gas
/// valid and heater stable.
const ROOM_FIELD: &str = "800052e7e079f9f048da00000012349635";
const ROOM_READING: Reading = Reading {
    temp_cc: 2500,
    pressure_pa: 101_321,
    rh_mpct: 39_990,
    gas_ohm: 1_878_800,
    gas_valid: true,
    heat_stable: true,
};

fn hex(s: &str) -> Vec<u8> {
    (0..s.len())
        .step_by(2)
        .map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap())
        .collect()
}

struct Bme688Model {
    r: Registers,
    /// The field a forced measurement produces, new_data clear.
    field: Vec<u8>,
    /// Field reads that still show no new data after a trigger.
    reads_until_new: u32,
    pending_reads: Option<u32>,
    never_new: bool,
    /// The sensor never leaves forced mode.
    stuck_forced: bool,
    resets: u32,
    /// Registers 0x5A, 0x64, 0x70..=0x75 when the measurement started.
    at_trigger: Option<[u8; 8]>,
    pairs: Vec<(u8, u8)>,
}

impl Bme688Model {
    fn new() -> Self {
        let mut r = Registers::new();
        r.regs[0xD0] = bme688::CHIP_ID;
        r.regs[0xF0] = bme688::VARIANT_GAS_HIGH;
        let cal = hex(CAL_A);
        r.regs[0x8A..0x8A + 23].copy_from_slice(&cal[0..23]);
        r.regs[0xE1..0xE1 + 14].copy_from_slice(&cal[23..37]);
        r.regs[0x00..0x05].copy_from_slice(&cal[37..42]);
        let mut field = hex(ROOM_FIELD);
        field[0] &= 0x7F;
        Self {
            r,
            field,
            reads_until_new: 0,
            pending_reads: None,
            never_new: false,
            stuck_forced: false,
            resets: 0,
            at_trigger: None,
            pairs: Vec::new(),
        }
    }

    fn store(&mut self, reg: u8, value: u8) {
        self.pairs.push((reg, value));
        if reg == bme688::reg::SOFT_RESET && value == bme688::SOFT_RESET_CMD {
            self.resets += 1;
            for a in 0x50..=0x75 {
                self.r.regs[a] = 0;
            }
            return;
        }
        self.r.regs[usize::from(reg)] = value;
        if reg == bme688::reg::CTRL_MEAS && value & 0x03 == 0x01 {
            let g = |a: usize| self.r.regs[a];
            self.at_trigger = Some([
                g(0x5A),
                g(0x64),
                g(0x70),
                g(0x71),
                g(0x72),
                g(0x73),
                g(0x74),
                g(0x75),
            ]);
            if !self.never_new {
                self.pending_reads = Some(self.reads_until_new);
            }
            if !self.stuck_forced {
                self.r.regs[0x74] &= !0x03;
            }
        }
    }
}

impl Model for Bme688Model {
    fn answers(&self, address: u8) -> bool {
        address == bme688::ADDRESS
    }

    fn write(&mut self, _address: u8, data: &[u8]) -> Result<(), I2cFault> {
        let (&first, rest) = data.split_first().ok_or(I2cFault::NackData)?;
        self.r.pointer = first;
        // Register/value pairs: the first value follows the first address.
        if let Some((&v, more)) = rest.split_first() {
            self.store(first, v);
            if more.len() % 2 != 0 {
                return Err(I2cFault::NackData);
            }
            for pair in more.chunks(2) {
                self.store(pair[0], pair[1]);
            }
        }
        Ok(())
    }

    fn read(&mut self, _address: u8, buf: &mut [u8]) -> Result<(), I2cFault> {
        let start = self.r.pointer;
        if start == bme688::reg::FIELD0
            && let Some(n) = self.pending_reads
        {
            if n == 0 {
                self.r.regs[0x1D..0x1D + 17].copy_from_slice(&self.field);
                self.r.regs[0x1D] |= 0x80;
                self.pending_reads = None;
            } else {
                self.pending_reads = Some(n - 1);
            }
        }
        if self.stuck_forced {
            self.r.regs[0x74] |= 0x01;
        }
        self.r.read_into(buf);
        if start == bme688::reg::FIELD0 {
            // Read out: no longer new.
            self.r.regs[0x1D] &= 0x7F;
        }
        Ok(())
    }
}

fn expected_calibration() -> Calibration {
    let bytes: [u8; LEN_COEFF_ALL] = hex(CAL_A).try_into().unwrap();
    Calibration::from_registers(&bytes)
}

#[test]
fn init_resets_checks_the_ids_and_reads_three_calibration_blocks() {
    let mut bus = FakeBus::new(Bme688Model::new());
    let mut delay = FakeDelay::default();
    let mut bme = Bme688::new(&mut bus, &mut delay, bme688::ADDRESS);
    let cal = block_on(bme.init()).unwrap();
    assert_eq!(cal, expected_calibration());
    assert_eq!(cal.par_t1, 26203);
    assert_eq!(bme.calibration(), Some(&cal));
    bme.release();
    assert_eq!(bus.dev.resets, 1);
    assert_eq!(delay.waits_ms(), [10]);
    let shape: Vec<(Vec<u8>, usize)> = bus
        .log
        .iter()
        .map(|t| match t.ops.as_slice() {
            [Op::Write(w)] => (w.clone(), 0),
            [Op::Write(w), Op::Read(r)] => (w.clone(), r.len()),
            other => panic!("unexpected transaction {other:?}"),
        })
        .collect();
    assert_eq!(
        shape,
        [
            (vec![0xE0, 0xB6], 0),
            (vec![0xD0], 1),
            (vec![0xF0], 1),
            (vec![0x8A], 23),
            (vec![0xE1], 14),
            (vec![0x00], 5),
        ]
    );
}

#[test]
fn init_refuses_other_chips() {
    let mut bus = FakeBus::new(Bme688Model::new());
    bus.dev.r.regs[0xD0] = 0x60; // a BME280
    let mut delay = FakeDelay::default();
    let mut bme = Bme688::new(&mut bus, &mut delay, bme688::ADDRESS);
    let e = block_on(bme.init()).unwrap_err();
    assert_eq!(e, Error::ChipId(0x60));
    assert_eq!(e.fault(), I2cFault::Integrity);
    assert_eq!(bme.calibration(), None);
    bme.release();

    bus.dev.r.regs[0xD0] = 0x61;
    bus.dev.r.regs[0xF0] = 0x00; // a BME680
    let mut bme = Bme688::new(&mut bus, &mut delay, bme688::ADDRESS);
    assert_eq!(block_on(bme.init()), Err(Error::Variant(0x00)));
}

#[test]
fn measure_configures_triggers_waits_and_compensates() {
    let mut bus = FakeBus::new(Bme688Model::new());
    let mut delay = FakeDelay::default();
    let mut bme = Bme688::new(&mut bus, &mut delay, bme688::ADDRESS);
    block_on(bme.init()).unwrap();
    let before = 6;
    let reading = block_on(bme.measure(&Config::DEFAULT));
    assert_eq!(reading, Ok(ROOM_READING));
    bme.release();

    // Bosch's code leaves res_heat_0 111, gas_wait_0 0x59, ctrl_gas_0 0x00,
    // ctrl_gas_1 0xA0, ctrl_hum 0x01, ctrl_meas 0x54 for these settings
    // and calibration; the trigger adds forced mode to ctrl_meas.
    assert_eq!(
        bus.dev.at_trigger,
        Some([111, 0x59, 0x00, 0xA0, 0x01, 0x00, 0x55, 0x00])
    );
    assert_eq!(bus.dev.r.regs[0x74] & 0x03, 0, "back asleep");
    // Read 0x70..0x75, one burst of pairs, the trigger, one field read.
    let txns = &bus.log[before..];
    assert_eq!(txns.len(), 4);
    assert_eq!(txns[0].ops[0], Op::Write(vec![0x70]));
    assert_eq!(
        txns[1].ops,
        [Op::Write(vec![
            0x5A, 111, 0x64, 0x59, 0x70, 0x00, 0x71, 0xA0, 0x72, 0x01, 0x74, 0x54, 0x75, 0x00
        ])]
    );
    assert_eq!(txns[2].ops, [Op::Write(vec![0x74, 0x55])]);
    assert_eq!(txns[3].ops[0], Op::Write(vec![0x1D]));
    // The reset, then bme68x_get_meas_dur's 42590 us and the 100 ms heater.
    assert_eq!(delay.waits_ns, [10_000_000, 42_590_000, 100_000_000]);
}

#[test]
fn measure_needs_a_calibration() {
    let mut bus = FakeBus::new(Bme688Model::new());
    let mut delay = FakeDelay::default();
    let mut bme = Bme688::new(&mut bus, &mut delay, bme688::ADDRESS);
    assert_eq!(
        block_on(bme.measure(&Config::DEFAULT)),
        Err(Error::NotInitialized)
    );
    bme.release();
    assert!(bus.log.is_empty());

    let mut bme = Bme688::with_calibration(
        &mut bus,
        &mut delay,
        bme688::ADDRESS,
        expected_calibration(),
    );
    assert_eq!(block_on(bme.measure(&Config::DEFAULT)), Ok(ROOM_READING));
    bme.release();
    assert_eq!(bus.dev.resets, 0);
}

#[test]
fn reserved_bits_survive_and_the_heater_can_stay_off() {
    let mut bus = FakeBus::new(Bme688Model::new());
    bus.dev.r.regs[0x70] = 0xF0;
    bus.dev.r.regs[0x71] = 0x40;
    bus.dev.r.regs[0x72] = 0x80;
    bus.dev.r.regs[0x75] = 0x01;
    let mut delay = FakeDelay::default();
    let mut bme = Bme688::with_calibration(
        &mut bus,
        &mut delay,
        bme688::ADDRESS,
        expected_calibration(),
    );
    let cfg = Config {
        heater: None,
        ..Config::DEFAULT
    };
    let r = block_on(bme.measure(&cfg)).unwrap();
    assert_eq!(
        (r.temp_cc, r.pressure_pa, r.rh_mpct),
        (2500, 101_321, 39_990)
    );
    bme.release();
    // heat_off set, run_gas clear, the reserved bits as they were.
    assert_eq!(
        bus.dev.at_trigger,
        Some([0, 0, 0xF8, 0xC0, 0x81, 0x00, 0x55, 0x01])
    );
    // No heater wait.
    assert_eq!(delay.waits_ns, [42_590_000]);
}

#[test]
fn a_sensor_that_never_sleeps_is_given_up_on() {
    let mut bus = FakeBus::new(Bme688Model::new());
    bus.dev.stuck_forced = true;
    bus.dev.r.regs[0x74] = 0x55;
    let mut delay = FakeDelay::default();
    let mut bme = Bme688::with_calibration(
        &mut bus,
        &mut delay,
        bme688::ADDRESS,
        expected_calibration(),
    );
    let e = block_on(bme.measure(&Config::DEFAULT)).unwrap_err();
    assert_eq!(e, Error::NotSleeping);
    assert_eq!(e.fault(), I2cFault::Stalled);
    bme.release();
    let reads = bus.log.iter().filter(|t| t.ops.len() == 2).count();
    let writes = bus.log.iter().filter(|t| t.ops.len() == 1).count();
    assert_eq!(reads, usize::from(SLEEP_TRIES));
    assert_eq!(writes, usize::from(SLEEP_TRIES) - 1);
    assert_eq!(delay.waits_ms(), vec![10; usize::from(SLEEP_TRIES) - 1]);
    assert_eq!(bus.dev.at_trigger, None, "never triggered");
}

#[test]
fn a_mode_change_that_takes_a_poll_is_waited_for() {
    // In forced mode at first, asleep after the first request.
    let mut bus = FakeBus::new(Bme688Model::new());
    bus.dev.r.regs[0x74] = 0x55;
    let mut delay = FakeDelay::default();
    let mut bme = Bme688::with_calibration(
        &mut bus,
        &mut delay,
        bme688::ADDRESS,
        expected_calibration(),
    );
    assert_eq!(block_on(bme.measure(&Config::DEFAULT)), Ok(ROOM_READING));
    bme.release();
    assert_eq!(bus.writes()[0], [0x70]);
    assert_eq!(bus.writes()[1], [0x74, 0x54], "the sleep request");
}

#[test]
fn no_new_data_is_given_up_on_after_the_field_tries() {
    let mut bus = FakeBus::new(Bme688Model::new());
    bus.dev.never_new = true;
    let mut delay = FakeDelay::default();
    let mut bme = Bme688::with_calibration(
        &mut bus,
        &mut delay,
        bme688::ADDRESS,
        expected_calibration(),
    );
    let e = block_on(bme.measure(&Config::DEFAULT)).unwrap_err();
    assert_eq!(e, Error::NoNewData);
    assert_eq!(e.fault(), I2cFault::Stalled);
    bme.release();
    let field_reads = bus
        .log
        .iter()
        .filter(|t| t.ops.first() == Some(&Op::Write(vec![0x1D])))
        .count();
    assert_eq!(field_reads, usize::from(FIELD_TRIES));
    // The measurement's waits, then 10 ms between field reads, none after
    // the last.
    let mut want = vec![42_590_000, 100_000_000];
    want.extend(std::iter::repeat_n(
        10_000_000,
        usize::from(FIELD_TRIES) - 1,
    ));
    assert_eq!(delay.waits_ns, want);
}

#[test]
fn late_data_is_picked_up_by_a_retry() {
    let mut bus = FakeBus::new(Bme688Model::new());
    bus.dev.reads_until_new = 2;
    let mut delay = FakeDelay::default();
    let mut bme = Bme688::with_calibration(
        &mut bus,
        &mut delay,
        bme688::ADDRESS,
        expected_calibration(),
    );
    assert_eq!(block_on(bme.measure(&Config::DEFAULT)), Ok(ROOM_READING));
    bme.release();
    assert_eq!(
        delay.waits_ns,
        [42_590_000, 100_000_000, 10_000_000, 10_000_000]
    );
}

#[test]
fn bus_faults_end_the_operation_at_once() {
    // A stuck bus: the reset's failure is ignored as in bme68x_init, the
    // chip id read fails, nothing more.
    let mut bus = FakeBus::new(Bme688Model::new());
    bus.stuck = Some(I2cFault::Timeout);
    let mut delay = FakeDelay::default();
    let mut bme = Bme688::new(&mut bus, &mut delay, bme688::ADDRESS);
    let e = block_on(bme.init()).unwrap_err();
    assert_eq!(e, Error::I2c(I2cFault::Timeout));
    assert_eq!(e.fault(), I2cFault::Timeout);
    bme.release();
    assert_eq!(bus.log.len(), 2);

    // A NACK on the configuration burst, the second transaction of a
    // measurement.
    let mut bus = FakeBus::new(Bme688Model::new());
    bus.fail_nth(1, I2cFault::NackData);
    let mut bme = Bme688::with_calibration(
        &mut bus,
        &mut delay,
        bme688::ADDRESS,
        expected_calibration(),
    );
    assert_eq!(
        block_on(bme.measure(&Config::DEFAULT)),
        Err(Error::I2c(I2cFault::NackData))
    );
    bme.release();
    assert_eq!(bus.log.len(), 2);
    assert_eq!(bus.dev.at_trigger, None);

    // Absent at another address.
    let mut bus = FakeBus::new(Bme688Model::new());
    let mut bme = Bme688::new(&mut bus, &mut delay, bme688::ADDRESS_ALT);
    assert_eq!(block_on(bme.init()), Err(Error::I2c(I2cFault::NackAddress)));
}

#[test]
fn a_reset_failure_alone_does_not_stop_init() {
    let mut bus = FakeBus::new(Bme688Model::new());
    bus.fail_nth(0, I2cFault::NackData);
    let mut delay = FakeDelay::default();
    let mut bme = Bme688::new(&mut bus, &mut delay, bme688::ADDRESS);
    assert_eq!(block_on(bme.init()), Ok(expected_calibration()));
}

#[test]
fn register_constants_match_the_datasheet() {
    // BME688 datasheet Table 22.
    assert_eq!(
        [
            reg::CHIP_ID,
            reg::VARIANT_ID,
            reg::SOFT_RESET,
            reg::CTRL_MEAS,
            reg::CTRL_HUM
        ],
        [0xD0, 0xF0, 0xE0, 0x74, 0x72]
    );
    assert_eq!(
        [reg::CTRL_GAS_0, reg::CTRL_GAS_1, reg::CONFIG],
        [0x70, 0x71, 0x75]
    );
    assert_eq!(
        [reg::RES_HEAT0, reg::GAS_WAIT0, reg::IDAC_HEAT0, reg::FIELD0],
        [0x5A, 0x64, 0x50, 0x1D]
    );
    assert_eq!([reg::COEFF1, reg::COEFF2, reg::COEFF3], [0x8A, 0xE1, 0x00]);
}

#[test]
fn a_heater_time_past_the_encodable_maximum_waits_only_that_long() {
    let mut bus = FakeBus::new(Bme688Model::new());
    let mut delay = FakeDelay::default();
    let mut bme = Bme688::with_calibration(
        &mut bus,
        &mut delay,
        bme688::ADDRESS,
        expected_calibration(),
    );
    let cfg = Config {
        heater: Some(HeaterStep {
            target_c: 320,
            duration_ms: 10_000,
        }),
        ..Config::DEFAULT
    };
    assert_eq!(block_on(bme.measure(&cfg)), Ok(ROOM_READING));
    bme.release();
    // gas_wait 0xFF is 63 x 64 = 4032 ms, the heater's real time.
    assert_eq!(bus.dev.at_trigger.map(|r| r[1]), Some(0xFF));
    assert_eq!(
        delay.waits_ns,
        [42_590_000, u64::from(GAS_WAIT_MAX_MS) * 1_000_000]
    );
}
