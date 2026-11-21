//! The BMV080 address probe against a fake that acknowledges chosen
//! addresses.

mod common;

use boyant_sensors::bmv080::{self, ADDRESSES, probe};
use boyant_sensors::bus::I2cFault;
use common::*;

/// Acknowledges every operation at the addresses it holds.
struct Acker {
    addresses: Vec<u8>,
}

impl Model for Acker {
    fn answers(&self, address: u8) -> bool {
        self.addresses.contains(&address)
    }

    fn write(&mut self, _address: u8, _data: &[u8]) -> Result<(), I2cFault> {
        Ok(())
    }

    fn read(&mut self, _address: u8, buf: &mut [u8]) -> Result<(), I2cFault> {
        buf.fill(0xFF);
        Ok(())
    }
}

#[test]
fn each_jumper_setting_is_found() {
    for &address in &ADDRESSES {
        let mut bus = FakeBus::new(Acker {
            addresses: vec![address],
        });
        let p = block_on(probe(&mut bus)).unwrap();
        assert_eq!(p.address(), Some(address));
        assert_eq!(p.count(), 1);
        // All four tried, in order; the one that answers got an
        // address-only write, the others NACKed their address.
        let tried: Vec<u8> = bus.log.iter().map(|t| t.address).collect();
        assert_eq!(tried, ADDRESSES);
        for t in &bus.log {
            if t.address == address {
                assert_eq!((&t.ops[..], t.result), (&[Op::Write(vec![])][..], Ok(())));
            } else {
                assert_eq!(t.result, Err(I2cFault::NackAddress));
            }
        }
    }
}

#[test]
fn nothing_there_and_two_answers() {
    let mut bus = FakeBus::new(Acker {
        addresses: vec![0x62, 0x76],
    });
    let p = block_on(probe(&mut bus)).unwrap();
    assert_eq!((p.count(), p.address()), (0, None));

    let mut bus = FakeBus::new(Acker {
        addresses: vec![0x55, 0x57],
    });
    let p = block_on(probe(&mut bus)).unwrap();
    assert_eq!((p.count(), p.address()), (2, None));
    assert!(p.answered(0x55) && p.answered(0x57) && !p.answered(0x54));
}

#[test]
fn nacks_of_any_source_mean_absent() {
    let mut bus = FakeBus::new(Acker {
        addresses: vec![0x56],
    });
    bus.fail_nth(0, I2cFault::NackUnknown);
    bus.fail_nth(1, I2cFault::NackData);
    let p = block_on(probe(&mut bus)).unwrap();
    assert_eq!(p.address(), Some(0x56));
}

#[test]
fn a_bus_fault_stops_the_probe() {
    let mut bus = FakeBus::new(Acker {
        addresses: vec![0x57],
    });
    bus.fail_nth(1, I2cFault::Timeout);
    assert_eq!(block_on(probe(&mut bus)), Err(I2cFault::Timeout));
    assert_eq!(bus.log.len(), 2, "no probing on after a timeout");

    let mut bus = FakeBus::new(Acker {
        addresses: vec![0x57],
    });
    bus.stuck = Some(I2cFault::Bus);
    assert_eq!(block_on(probe(&mut bus)), Err(I2cFault::Bus));
    assert_eq!(bus.log.len(), 1);
}

#[test]
fn addresses_follow_table_14() {
    // 0b10101_CSB_MISO.
    assert_eq!(
        bmv080::ADDRESSES,
        [0b1010100, 0b1010101, 0b1010110, 0b1010111]
    );
}
