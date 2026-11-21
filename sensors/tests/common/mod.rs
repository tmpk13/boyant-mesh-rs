//! A fake I2C bus and delay for the driver tests.
//!
//! The bus hands each transaction to a device model, logs it, and can
//! inject a fault into chosen transactions or into every one (a stuck
//! bus). Its error type is the bus manager's, `I2cFault`, so the drivers
//! see what they will see on the board. The delay records every wait.

#![allow(dead_code)]

use std::collections::VecDeque;
use std::vec::Vec;

use boyant_sensors::bus::I2cFault;
use embedded_hal_async::delay::DelayNs;
use embedded_hal_async::i2c::{ErrorType, I2c, Operation};

pub use embassy_futures::block_on;

/// One operation as it happened on the bus.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Op {
    Write(Vec<u8>),
    /// The bytes the device returned.
    Read(Vec<u8>),
}

/// One transaction: an address and its operations, which follow each
/// other with repeated STARTs.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Txn {
    pub address: u8,
    pub ops: Vec<Op>,
    pub result: Result<(), I2cFault>,
}

/// A device on the fake bus.
pub trait Model {
    /// Whether the device acknowledges this address.
    fn answers(&self, address: u8) -> bool;
    /// A transaction to this device begins (a START and its address).
    fn start(&mut self, _address: u8) {}
    fn write(&mut self, address: u8, data: &[u8]) -> Result<(), I2cFault>;
    fn read(&mut self, address: u8, buf: &mut [u8]) -> Result<(), I2cFault>;
}

pub struct FakeBus<M> {
    pub dev: M,
    pub log: Vec<Txn>,
    /// Consumed one per transaction: `Some(fault)` fails that transaction
    /// before the device sees it.
    pub inject: VecDeque<Option<I2cFault>>,
    /// Every transaction fails with this, the device never reached.
    pub stuck: Option<I2cFault>,
}

impl<M: Model> FakeBus<M> {
    pub fn new(dev: M) -> Self {
        Self {
            dev,
            log: Vec::new(),
            inject: VecDeque::new(),
            stuck: None,
        }
    }

    /// Fail transaction `n` from now (0 is the next) with `fault`.
    pub fn fail_nth(&mut self, n: usize, fault: I2cFault) {
        while self.inject.len() <= n {
            self.inject.push_back(None);
        }
        self.inject[n] = Some(fault);
    }

    /// Every write operation's bytes, in order.
    pub fn writes(&self) -> Vec<Vec<u8>> {
        self.log
            .iter()
            .flat_map(|t| t.ops.iter())
            .filter_map(|op| match op {
                Op::Write(w) => Some(w.clone()),
                Op::Read(_) => None,
            })
            .collect()
    }

    fn run(
        &mut self,
        address: u8,
        operations: &mut [Operation<'_>],
        ops: &mut Vec<Op>,
    ) -> Result<(), I2cFault> {
        if let Some(fault) = self.stuck {
            return Err(fault);
        }
        if let Some(Some(fault)) = self.inject.pop_front() {
            return Err(fault);
        }
        if !self.dev.answers(address) {
            return Err(I2cFault::NackAddress);
        }
        self.dev.start(address);
        for op in operations.iter_mut() {
            match op {
                Operation::Write(data) => {
                    ops.push(Op::Write(data.to_vec()));
                    self.dev.write(address, data)?;
                }
                Operation::Read(buf) => {
                    self.dev.read(address, buf)?;
                    ops.push(Op::Read(buf.to_vec()));
                }
            }
        }
        Ok(())
    }
}

impl<M> ErrorType for FakeBus<M> {
    type Error = I2cFault;
}

impl<M: Model> I2c for FakeBus<M> {
    async fn transaction(
        &mut self,
        address: u8,
        operations: &mut [Operation<'_>],
    ) -> Result<(), I2cFault> {
        let mut ops = Vec::new();
        let result = self.run(address, operations, &mut ops);
        self.log.push(Txn {
            address,
            ops,
            result,
        });
        result
    }
}

/// Records every wait, in nanoseconds.
#[derive(Default)]
pub struct FakeDelay {
    pub waits_ns: Vec<u64>,
}

impl FakeDelay {
    pub fn total_ms(&self) -> u64 {
        self.waits_ns.iter().sum::<u64>() / 1_000_000
    }

    /// The waits, in whole milliseconds.
    pub fn waits_ms(&self) -> Vec<u64> {
        self.waits_ns.iter().map(|ns| ns / 1_000_000).collect()
    }
}

impl DelayNs for FakeDelay {
    async fn delay_ns(&mut self, ns: u32) {
        self.waits_ns.push(u64::from(ns));
    }

    async fn delay_us(&mut self, us: u32) {
        self.waits_ns.push(u64::from(us) * 1_000);
    }

    async fn delay_ms(&mut self, ms: u32) {
        self.waits_ns.push(u64::from(ms) * 1_000_000);
    }
}

/// A plain register file with an address pointer, auto-incrementing, as
/// both the BME688 and the AS3935 present on I2C: a write sets the pointer
/// with its first byte.
pub struct Registers {
    pub regs: [u8; 256],
    pub pointer: u8,
}

impl Registers {
    pub fn new() -> Self {
        Self {
            regs: [0; 256],
            pointer: 0,
        }
    }

    pub fn read_into(&mut self, buf: &mut [u8]) {
        for b in buf.iter_mut() {
            *b = self.regs[usize::from(self.pointer)];
            self.pointer = self.pointer.wrapping_add(1);
        }
    }
}

/// Sensirion's CRC-8, written out again so the fake does not trust the
/// driver's (section 3.12 of the SCD4x datasheet).
pub fn sensirion_crc(data: &[u8]) -> u8 {
    let mut crc = 0xFFu8;
    for &b in data {
        crc ^= b;
        for _ in 0..8 {
            crc = if crc & 0x80 != 0 {
                (crc << 1) ^ 0x31
            } else {
                crc << 1
            };
        }
    }
    crc
}
