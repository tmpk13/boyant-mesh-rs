// Ported from AltOS 1.9.22 src/drivers/ao_cc1200.c, ao_cc1200.h and
// ao_cc1200_CC1200.h, Copyright (C) 2012 Keith Packard <keithp@keithp.com>;
// GPL-2.0-or-later.

//! A driver for TI's CC1200 transceiver, ported from AltOS 1.9.22's, so
//! that an Altus Metrum TeleDongle or TeleBT receives what it sends: the
//! same 40 MHz crystal, the same register settings, 32-byte packets with
//! the chip's FEC, whitening, CRC-16, sync 0xD391 and appended RSSI and
//! LQI, the RDF tone and the CW test carrier.
//!
//! What differs from AltOS:
//!
//! - Every wait is bounded ([`policy`], [`timing`]); an expired bound
//!   pulses RADIO_RST, configures the chip again and returns an error that
//!   names the operation and the wait.
//! - The chip sleeps between operations (SPWD) where AltOS leaves it in
//!   IDLE, and is woken by holding CS low and clocking SNOP until
//!   CHIP_RDYn reads low.
//! - The configuration is read back after configuring and after every
//!   wake, and a register that differs is reported.
//!
//! The decisions are a pure step function, [`policy::Sequencer`], which
//! the async [`Cc1200`] carries out and `tests/statespace_driver.rs` walks
//! against a chip that may answer anything.
//!
//! Use: build a [`RadioConfig`], hand [`Cc1200::new`] the SPI device, the
//! reset pin, GPIO2 ([`Gpio2`]) and a delay, call [`Cc1200::init`], then
//! [`Cc1200::transmit`], [`Cc1200::receive`], [`Cc1200::rdf`] or
//! [`Cc1200::cw_test`]. Each returns with the chip asleep.

#![no_std]
#![forbid(unsafe_code)]

#[cfg(test)]
extern crate std;

mod driver;
pub mod error;
pub mod policy;
pub mod regs;
pub mod setup;
pub mod timing;

pub use driver::{Cc1200, Gpio2, RDF_MAX_MS, RxPacket};
pub use error::{Error, Op, RxFailure, Wait};
pub use policy::ChipState;
pub use setup::{Mismatch, PartNumber, Power, RadioConfig, Rate};
