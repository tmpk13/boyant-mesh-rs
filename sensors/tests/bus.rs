//! The bus policy driven the way the firmware's sensor task drives it: one
//! outcome per operation, with driver errors classified through
//! `Classify`.

mod common;

use boyant_sensors::bme688::{self, Bme688};
use boyant_sensors::bus::{Attempt, BusHealth, Classify, Device, I2cFault, Policy};
use boyant_sensors::scd40::{Scd40, Timing};
use common::*;

/// A device that is not there.
struct Nobody;

impl Model for Nobody {
    fn answers(&self, _address: u8) -> bool {
        false
    }
    fn write(&mut self, _address: u8, _data: &[u8]) -> Result<(), I2cFault> {
        Ok(())
    }
    fn read(&mut self, _address: u8, _buf: &mut [u8]) -> Result<(), I2cFault> {
        Ok(())
    }
}

#[test]
fn an_absent_sensor_costs_three_tries_then_only_backed_off_reprobes() {
    let policy = Policy::DEFAULT;
    let mut health = BusHealth::new();
    let mut bus = FakeBus::new(Nobody);
    let mut delay = FakeDelay::default();
    let mut tries = 0;
    // Ten-minute cycles for six hours.
    for cycle in 0..36u32 {
        let now = cycle * 600;
        match health.attempt(Device::Scd40, now) {
            Attempt::Skip => continue,
            Attempt::Use | Attempt::Reprobe => {}
        }
        tries += 1;
        let mut scd = Scd40::new(&mut bus, &mut delay);
        match block_on(scd.measure_once(None, &Timing::DEFAULT)) {
            Ok(_) => health.record_success(Device::Scd40),
            Err(e) => {
                let r = health.record_fault(Device::Scd40, e.fault(), now, &policy);
                assert!(!r.recover_bus, "a NACK needs no recovery");
            }
        }
    }
    let h = health.device(Device::Scd40);
    assert!(h.absent);
    assert_eq!(h.last_fault, Some(I2cFault::NackAddress));
    // Three tries to go absent, at 0, 600 and 1200 s; then re-probes due
    // 60, 120, 240, 480, 960, 1920 and 3600 s after each failure, each
    // taken at the next cycle: 1800, 2400, 3000, 3600, 4800, 7200, 10800,
    // 14400 and 18000 s.
    assert_eq!(tries, 12);
    assert_eq!(h.faults, 12);
    // The other devices never noticed.
    for d in [Device::As3935, Device::Bme688, Device::Bmv080] {
        assert_eq!(health.attempt(d, 0), Attempt::Use);
    }
}

#[test]
fn a_timeout_calls_for_recovery_and_a_reprobe_brings_the_sensor_back() {
    let policy = Policy::DEFAULT;
    let mut health = BusHealth::new();
    let mut delay = FakeDelay::default();
    let mut bus = FakeBus::new(Nobody);
    bus.stuck = Some(I2cFault::Timeout);
    for now in 0..3 {
        let mut bme = Bme688::new(&mut bus, &mut delay, bme688::ADDRESS);
        let e = block_on(bme.init()).unwrap_err();
        let r = health.record_fault(Device::Bme688, e.fault(), now, &policy);
        assert!(r.recover_bus);
        if r.recover_bus {
            // The bus manager would clock SDA free here.
            health.record_recovery(true);
        }
        assert_eq!(r.went_absent, now == 2);
    }
    assert_eq!(health.recoveries, 3);
    assert_eq!(health.attempt(Device::Bme688, 61), Attempt::Skip);
    assert_eq!(health.attempt(Device::Bme688, 62), Attempt::Reprobe);
    // The sensor answers again.
    health.record_success(Device::Bme688);
    assert_eq!(health.attempt(Device::Bme688, 62), Attempt::Use);
    assert_eq!(health.device(Device::Bme688).faults, 3);
}
