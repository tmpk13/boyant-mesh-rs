//! Policy and formats for the cc1200-balloon firmware.
//!
//! Every decision the firmware makes is a value computed here, from pure
//! functions over plain data, so `cargo test` checks it on the host and the
//! state-space models in `tests/` walk it exhaustively. The firmware supplies
//! the clock, the flash, the radios and the pins, and carries out what these
//! functions return. Fixed point throughout: the STM32WLE5 has no FPU.

#![no_std]
#![forbid(unsafe_code)]

#[cfg(test)]
extern crate std;

pub mod altos;
pub mod crc;
pub mod gnss;
pub mod supervise;
pub mod cfgstore;
pub mod crumb;
pub mod evlog;
pub mod flashmap;
pub mod reset;
pub mod mode;
pub mod config;
pub mod atmosphere;
pub mod optbytes;
pub mod power;
pub mod token;
pub mod energy;
pub mod lora;
pub mod schedule;
pub mod cmac;
pub mod command;
pub mod cutdown;
pub mod health;
pub mod requests;
pub mod mesh;
