//! The battery voltage, from VREFINT (notes/sensors.md, Battery voltage; the
//! arithmetic is `boyant_proto::power`).
//!
//! The module runs straight off the cell, so the ADC's reference is the cell
//! and a conversion of the divider on PB13 is a ratio. VREFINT is a fixed
//! voltage ST measured on each part at 3.0 V; its reading gives VDDA, which
//! is the cell. PB13 is read too, as a check of that reasoning on the bench:
//! if its code does not move with the supply, the reference is the cell.

use boyant_proto::power;
use embassy_stm32::Peri;
use embassy_stm32::adc::{Adc, SampleTime, VrefInt};
use embassy_stm32::peripherals::{ADC1, PB13};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::mutex::Mutex;

pub struct Parts {
    pub adc: Adc<'static, ADC1>,
    pub vrefint: VrefInt,
    pub vsense: Peri<'static, PB13>,
}

static ADC: Mutex<CriticalSectionRawMutex, Option<Parts>> = Mutex::new(None);

pub async fn init(parts: Parts) {
    *ADC.lock().await = Some(parts);
}

/// The cell in mV, or `None` without an ADC or with a broken conversion.
pub async fn read_mv() -> Option<u16> {
    let mut g = ADC.lock().await;
    let p = g.as_mut()?;
    let cal = p.vrefint.calibrated_value();
    let raw = p.adc.blocking_read(&mut p.vrefint, SampleTime::CYCLES160_5);
    power::vdda_mv(cal, raw)
}

/// The cell now, without waiting: `None` while another task holds the ADC.
/// For the burn, which holds the executor.
pub fn read_mv_now() -> Option<u16> {
    let mut g = ADC.try_lock().ok()?;
    let p = g.as_mut()?;
    let cal = p.vrefint.calibrated_value();
    let raw = p.adc.blocking_read(&mut p.vrefint, SampleTime::CYCLES160_5);
    power::vdda_mv(cal, raw)
}

/// The divider's raw 12-bit code, for the bench check.
pub async fn read_vsense_raw() -> Option<u16> {
    let mut g = ADC.lock().await;
    let p = g.as_mut()?;
    Some(p.adc.blocking_read(&mut p.vsense, SampleTime::CYCLES160_5))
}
