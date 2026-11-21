//! Drivers for the balloon board's I2C sensors, and the policy its bus
//! manager follows.
//!
//! - [`scd40`]: Sensirion SCD40, CO2 with temperature and humidity.
//! - [`bme688`]: Bosch BME688, temperature, pressure, humidity and gas
//!   resistance, compensated by a port of Bosch's integer API.
//! - [`as3935`]: AS3935 lightning sensor (ams, now ScioSense).
//! - [`bmv080`]: Bosch BMV080 particulate sensor, address probe only:
//!   Bosch runs the sensor through a closed binary SDK.
//! - [`bus`]: fault classification, when to run the bus recovery, when a
//!   device counts as absent and when to probe it again.
//!
//! The drivers are generic over embedded-hal-async I2C and delay, and hand
//! the bus's own error back unchanged inside their error types, so the bus
//! manager that bounds each transaction and recovers the bus stays the one
//! deciding about the bus. Every wait here has a bound: each poll loop has
//! an iteration limit, and the bus manager bounds each transaction.
//!
//! No floating point (the target has no FPU): results are fixed-point
//! integers with the unit in the name, `temp_cc` in hundredths of a degree
//! C, `pressure_pa` in pascal, `rh_cpct` in hundredths and `rh_mpct` in
//! thousandths of a percent of relative humidity.
//!
//! Addresses on the board's I2C1 (100 kHz): SCD40 0x62, AS3935 0x03,
//! BME688 0x76, BMV080 one of 0x54..=0x57.

#![no_std]
#![forbid(unsafe_code)]

#[cfg(test)]
extern crate std;

pub mod as3935;
pub mod bme688;
pub mod bmv080;
pub mod bus;
pub mod scd40;
