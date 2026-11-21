// The calibration parsing, the compensation and the heater-code functions
// below are ports of Bosch Sensortec's BME68x Sensor API v4.4.8
// (bme68x.c and bme68x_defs.h, dated 2023-02-07, github.com/boschsensortec/
// BME68x_SensorAPI, commit 80ea120a8b8a). Its license requires keeping this
// notice:
//
// Copyright (c) 2023 Bosch Sensortec GmbH. All rights reserved.
//
// BSD-3-Clause
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
// 1. Redistributions of source code must retain the above copyright
//    notice, this list of conditions and the following disclaimer.
//
// 2. Redistributions in binary form must reproduce the above copyright
//    notice, this list of conditions and the following disclaimer in the
//    documentation and/or other materials provided with the distribution.
//
// 3. Neither the name of the copyright holder nor the names of its
//    contributors may be used to endorse or promote products derived from
//    this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
// "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
// LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
// FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
// COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
// INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
// (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
// SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
// HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT,
// STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING
// IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

//! Bosch BME688: temperature, pressure, humidity and the resistance of a
//! heated metal-oxide gas sensor.
//!
//! Registers and the measurement flow follow the BME688 datasheet,
//! BST-BME688-DS000-03, revision 1.3 (February 2024); the compensation is
//! the integer build of Bosch's BME68x Sensor API v4.4.8 (`BME68X_USE_FPU`
//! off), ported function by function, each citing the C function it comes
//! from. The BME688 is the API's "gas high" variant (variant id 0x01):
//! its gas reading sits in registers 0x2C and 0x2D and converts with
//! `calc_gas_resistance_high`.
//!
//! One deliberate departure: the API computes in 32-bit integers that
//! overflow inside the sensor's own operating range, and the firmware is
//! built with overflow checks on, where an overflow is a panic and a reset.
//! The pressure formula squares `(t_fine / 2 - 64000) / 4`, which leaves
//! int32 below about -47 deg C, cold a balloon payload can reach; its
//! cubic term `(p / 256)^3 * par_p10` leaves it near sea-level pressure
//! when `par_p10` is large. The port does the same arithmetic (shifts,
//! divisions truncating toward zero, the same branch points) in i64, so it
//! returns exactly the API's result wherever the API's arithmetic stays in
//! range, and the value the datasheet's floating-point formulas give where
//! it does not. Inputs are bounded first (raw values to their register
//! widths, `t_fine` to what a 20-bit reading can produce) so that no
//! calibration, however corrupt, can overflow the i64 arithmetic either.
//!
//! Forced mode only: one temperature, pressure, humidity and gas
//! measurement per trigger, after which the sensor sleeps (0.15 uA).

use embedded_hal_async::delay::DelayNs;
use embedded_hal_async::i2c::I2c;

use crate::bus::{Classify, I2cFault};

/// I2C address with SDO tied to GND, as on the board (datasheet section
/// 6.2).
pub const ADDRESS: u8 = 0x76;

/// I2C address with SDO tied to VDDIO.
pub const ADDRESS_ALT: u8 = 0x77;

/// Value of the chip id register (`BME68X_CHIP_ID`, datasheet Table 22).
pub const CHIP_ID: u8 = 0x61;

/// Variant id of the BME688 (`BME68X_VARIANT_GAS_HIGH`, datasheet section
/// 5.3.2.1). The BME680 reads 0x00.
pub const VARIANT_GAS_HIGH: u8 = 0x01;

/// Soft-reset command, written to [`reg::SOFT_RESET`] (datasheet section
/// 5.3.1.5).
pub const SOFT_RESET_CMD: u8 = 0xB6;

/// Wait after a soft reset, milliseconds. The datasheet gives a 2 ms
/// start-up time (section 1.1); the API waits `BME68X_PERIOD_RESET`,
/// 10 ms, and so does this driver.
pub const RESET_MS: u32 = 10;

/// Wait between polls of the mode and of the data field, milliseconds
/// (`BME68X_PERIOD_POLL`).
pub const POLL_MS: u32 = 10;

/// Reads of field 0 before giving up on new data (the API's
/// `read_field_data` tries five times).
pub const FIELD_TRIES: u8 = 5;

/// The longest heater-on time gas_wait can encode, milliseconds: 63 times
/// the factor 64 (code 0xFF).
pub const GAS_WAIT_MAX_MS: u16 = 4032;

/// Attempts to bring the sensor to sleep before configuring it. The API's
/// `bme68x_set_op_mode` loops without a bound; this one gives up.
pub const SLEEP_TRIES: u8 = 5;

/// Register addresses for I2C (datasheet Table 22, `BME68X_REG_*`).
pub mod reg {
    /// Start of the third calibration block, 5 bytes (`BME68X_REG_COEFF3`).
    pub const COEFF3: u8 = 0x00;
    /// Field 0: status, index, pressure, temperature, humidity, gas; 17
    /// bytes (`BME68X_REG_FIELD0`, `BME68X_LEN_FIELD`).
    pub const FIELD0: u8 = 0x1D;
    /// Heater current of step 0 (`BME68X_REG_IDAC_HEAT0`).
    pub const IDAC_HEAT0: u8 = 0x50;
    /// Target heater resistance code of step 0 (`BME68X_REG_RES_HEAT0`).
    pub const RES_HEAT0: u8 = 0x5A;
    /// Heater-on time code of step 0 (`BME68X_REG_GAS_WAIT0`).
    pub const GAS_WAIT0: u8 = 0x64;
    /// heat_off, bit 3.
    pub const CTRL_GAS_0: u8 = 0x70;
    /// run_gas, bits 5:4; nb_conv, bits 3:0.
    pub const CTRL_GAS_1: u8 = 0x71;
    /// osrs_h, bits 2:0.
    pub const CTRL_HUM: u8 = 0x72;
    /// osrs_t, bits 7:5; osrs_p, bits 4:2; mode, bits 1:0.
    pub const CTRL_MEAS: u8 = 0x74;
    /// filter, bits 4:2.
    pub const CONFIG: u8 = 0x75;
    /// Start of the first calibration block, 23 bytes (`BME68X_REG_COEFF1`).
    pub const COEFF1: u8 = 0x8A;
    pub const CHIP_ID: u8 = 0xD0;
    pub const SOFT_RESET: u8 = 0xE0;
    /// Start of the second calibration block, 14 bytes
    /// (`BME68X_REG_COEFF2`).
    pub const COEFF2: u8 = 0xE1;
    pub const VARIANT_ID: u8 = 0xF0;
}

/// Lengths of the three calibration blocks (`BME68X_LEN_COEFF1..3`).
const LEN_COEFF1: usize = 23;
const LEN_COEFF2: usize = 14;
/// All calibration bytes, the three blocks back to back
/// (`BME68X_LEN_COEFF_ALL`).
pub const LEN_COEFF_ALL: usize = 42;

/// Length of one data field (`BME68X_LEN_FIELD`).
pub const LEN_FIELD: usize = 17;

// Bit fields (`BME68X_*_MSK`).
const MODE_MSK: u8 = 0x03;
const MODE_SLEEP: u8 = 0x00;
const MODE_FORCED: u8 = 0x01;
const OST_POS: u8 = 5;
const OST_MSK: u8 = 0xE0;
const OSP_POS: u8 = 2;
const OSP_MSK: u8 = 0x1C;
const OSH_MSK: u8 = 0x07;
const FILTER_POS: u8 = 2;
const FILTER_MSK: u8 = 0x1C;
const ODR20_MSK: u8 = 0xE0;
const ODR3_MSK: u8 = 0x80;
const HCTRL_MSK: u8 = 0x08;
const RUN_GAS_MSK: u8 = 0x30;
const NBCONV_MSK: u8 = 0x0F;
/// run_gas for the "gas high" variant: 0b10 in bits 5:4
/// (`BME68X_ENABLE_GAS_MEAS_H << BME68X_RUN_GAS_POS`).
const RUN_GAS_HIGH: u8 = 0x20;
const NEW_DATA_MSK: u8 = 0x80;
const GAS_RANGE_MSK: u8 = 0x0F;
const GASM_VALID_MSK: u8 = 0x20;
const HEAT_STAB_MSK: u8 = 0x10;

// Positions in the 42 calibration bytes (`BME68X_IDX_*`).
const IDX_T2_LSB: usize = 0;
const IDX_T2_MSB: usize = 1;
const IDX_T3: usize = 2;
const IDX_P1_LSB: usize = 4;
const IDX_P1_MSB: usize = 5;
const IDX_P2_LSB: usize = 6;
const IDX_P2_MSB: usize = 7;
const IDX_P3: usize = 8;
const IDX_P4_LSB: usize = 10;
const IDX_P4_MSB: usize = 11;
const IDX_P5_LSB: usize = 12;
const IDX_P5_MSB: usize = 13;
const IDX_P7: usize = 14;
const IDX_P6: usize = 15;
const IDX_P8_LSB: usize = 18;
const IDX_P8_MSB: usize = 19;
const IDX_P9_LSB: usize = 20;
const IDX_P9_MSB: usize = 21;
const IDX_P10: usize = 22;
const IDX_H2_MSB: usize = 23;
const IDX_H2_LSB: usize = 24;
const IDX_H1_LSB: usize = 24;
const IDX_H1_MSB: usize = 25;
const IDX_H3: usize = 26;
const IDX_H4: usize = 27;
const IDX_H5: usize = 28;
const IDX_H6: usize = 29;
const IDX_H7: usize = 30;
const IDX_T1_LSB: usize = 31;
const IDX_T1_MSB: usize = 32;
const IDX_GH2_LSB: usize = 33;
const IDX_GH2_MSB: usize = 34;
const IDX_GH1: usize = 35;
const IDX_GH3: usize = 36;
const IDX_RES_HEAT_VAL: usize = 37;
const IDX_RES_HEAT_RANGE: usize = 39;
const IDX_RANGE_SW_ERR: usize = 41;

/// The factory calibration (`struct bme68x_calib_data`), parsed from the
/// 42 bytes of registers 0x8A..=0xA0, 0xE1..=0xEE and 0x00..=0x04
/// (datasheet Tables 13 to 16).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Calibration {
    pub par_t1: u16,
    pub par_t2: i16,
    pub par_t3: i8,
    pub par_p1: u16,
    pub par_p2: i16,
    pub par_p3: i8,
    pub par_p4: i16,
    pub par_p5: i16,
    pub par_p6: i8,
    pub par_p7: i8,
    pub par_p8: i16,
    pub par_p9: i16,
    pub par_p10: u8,
    /// 12 bits.
    pub par_h1: u16,
    /// 12 bits.
    pub par_h2: u16,
    pub par_h3: i8,
    pub par_h4: i8,
    pub par_h5: i8,
    pub par_h6: u8,
    pub par_h7: i8,
    pub par_gh1: i8,
    pub par_gh2: i16,
    pub par_gh3: i8,
    /// 0..=3, register 0x02 bits 5:4.
    pub res_heat_range: u8,
    pub res_heat_val: i8,
    /// Register 0x04 bits 7:4, signed. Used only by the BME680's gas
    /// formula; kept for completeness.
    pub range_sw_err: i8,
}

fn le16(lsb: u8, msb: u8) -> u16 {
    u16::from_le_bytes([lsb, msb])
}

impl Calibration {
    /// Parse the calibration bytes, the three blocks back to back
    /// (`get_calib_data`).
    pub fn from_registers(c: &[u8; LEN_COEFF_ALL]) -> Self {
        Self {
            par_t1: le16(c[IDX_T1_LSB], c[IDX_T1_MSB]),
            par_t2: le16(c[IDX_T2_LSB], c[IDX_T2_MSB]) as i16,
            par_t3: c[IDX_T3] as i8,
            par_p1: le16(c[IDX_P1_LSB], c[IDX_P1_MSB]),
            par_p2: le16(c[IDX_P2_LSB], c[IDX_P2_MSB]) as i16,
            par_p3: c[IDX_P3] as i8,
            par_p4: le16(c[IDX_P4_LSB], c[IDX_P4_MSB]) as i16,
            par_p5: le16(c[IDX_P5_LSB], c[IDX_P5_MSB]) as i16,
            par_p6: c[IDX_P6] as i8,
            par_p7: c[IDX_P7] as i8,
            par_p8: le16(c[IDX_P8_LSB], c[IDX_P8_MSB]) as i16,
            par_p9: le16(c[IDX_P9_LSB], c[IDX_P9_MSB]) as i16,
            par_p10: c[IDX_P10],
            par_h1: (u16::from(c[IDX_H1_MSB]) << 4) | u16::from(c[IDX_H1_LSB] & 0x0F),
            par_h2: (u16::from(c[IDX_H2_MSB]) << 4) | u16::from(c[IDX_H2_LSB] >> 4),
            par_h3: c[IDX_H3] as i8,
            par_h4: c[IDX_H4] as i8,
            par_h5: c[IDX_H5] as i8,
            par_h6: c[IDX_H6],
            par_h7: c[IDX_H7] as i8,
            par_gh1: c[IDX_GH1] as i8,
            par_gh2: le16(c[IDX_GH2_LSB], c[IDX_GH2_MSB]) as i16,
            par_gh3: c[IDX_GH3] as i8,
            res_heat_range: (c[IDX_RES_HEAT_RANGE] & 0x30) / 16,
            res_heat_val: c[IDX_RES_HEAT_VAL] as i8,
            // The API divides the masked signed byte by 16, truncating
            // toward zero; the low nibble is masked off, so this is exact.
            range_sw_err: (c[IDX_RANGE_SW_ERR] & 0xF0) as i8 / 16,
        }
    }
}

/// Oversampling of one measurement (osrs_x, datasheet section 5.3.3).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Oversampling {
    /// Not measured; the output reads 0x8000 (humidity) or 0x80000.
    Skip,
    X1,
    X2,
    X4,
    X8,
    X16,
}

impl Oversampling {
    /// The register code (`BME68X_OS_*`).
    pub const fn code(self) -> u8 {
        match self {
            Oversampling::Skip => 0,
            Oversampling::X1 => 1,
            Oversampling::X2 => 2,
            Oversampling::X4 => 3,
            Oversampling::X8 => 4,
            Oversampling::X16 => 5,
        }
    }

    /// ADC conversions this setting takes (`os_to_meas_cycles` in
    /// `bme68x_get_meas_dur`).
    pub const fn cycles(self) -> u32 {
        match self {
            Oversampling::Skip => 0,
            Oversampling::X1 => 1,
            Oversampling::X2 => 2,
            Oversampling::X4 => 4,
            Oversampling::X8 => 8,
            Oversampling::X16 => 16,
        }
    }
}

/// IIR filter on temperature and pressure (datasheet section 5.3.3.4).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Filter {
    Off,
    Size1,
    Size3,
    Size7,
    Size15,
    Size31,
    Size63,
    Size127,
}

impl Filter {
    /// The register code (`BME68X_FILTER_*`).
    pub const fn code(self) -> u8 {
        match self {
            Filter::Off => 0,
            Filter::Size1 => 1,
            Filter::Size3 => 2,
            Filter::Size7 => 3,
            Filter::Size15 => 4,
            Filter::Size31 => 5,
            Filter::Size63 => 6,
            Filter::Size127 => 7,
        }
    }
}

/// One heater step: the hot plate's target temperature and how long it
/// heats before the gas measurement.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct HeaterStep {
    /// Target, deg C; [`calc_res_heat`] caps it at 400.
    pub target_c: u16,
    /// Heater-on time, milliseconds; [`calc_gas_wait`] caps the code at
    /// 4032 ms. About 20 to 30 ms bring the plate to temperature
    /// (datasheet section 3.6.5).
    pub duration_ms: u16,
}

/// What one forced measurement does.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Config {
    pub os_temp: Oversampling,
    pub os_pres: Oversampling,
    pub os_hum: Oversampling,
    pub filter: Filter,
    /// The heater step, or `None` to skip the gas measurement and leave
    /// the heater off.
    pub heater: Option<HeaterStep>,
    /// Ambient temperature for the heater code, deg C (`dev->amb_temp`).
    /// The integer `calc_res_heat` scales it so far down that it barely
    /// matters; the last measured temperature or 25 both do.
    pub ambient_c: i8,
}

impl Config {
    /// The datasheet's forced-mode quick start (section 3.5): temperature
    /// x2, pressure x16, humidity x1, no filter, 300 deg C for 100 ms.
    pub const DEFAULT: Config = Config {
        os_temp: Oversampling::X2,
        os_pres: Oversampling::X16,
        os_hum: Oversampling::X1,
        filter: Filter::Off,
        heater: Some(HeaterStep {
            target_c: 300,
            duration_ms: 100,
        }),
        ambient_c: 25,
    };
}

impl Default for Config {
    fn default() -> Self {
        Self::DEFAULT
    }
}

/// Raw values of one data field, as `read_field_data` unpacks them for the
/// "gas high" variant.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Raw {
    /// 20 bits.
    pub temp_adc: u32,
    /// 20 bits.
    pub pres_adc: u32,
    pub hum_adc: u16,
    /// 10 bits, from 0x2C and 0x2D bits 7:6.
    pub gas_adc: u16,
    /// 0..=15, 0x2D bits 3:0.
    pub gas_range: u8,
    /// The field holds a measurement not read before (status bit 7).
    pub new_data: bool,
    /// A real gas conversion ran (gas_valid_r, 0x2D bit 5).
    pub gas_valid: bool,
    /// The heater reached its target (heat_stab_r, 0x2D bit 4).
    pub heat_stable: bool,
}

impl Raw {
    /// Unpack the 17 bytes read from 0x1D (datasheet section 5.3.5).
    pub fn from_field(b: &[u8; LEN_FIELD]) -> Self {
        let [
            status,
            _meas_index,
            p_msb,
            p_lsb,
            p_xlsb,
            t_msb,
            t_lsb,
            t_xlsb,
            h_msb,
            h_lsb,
            _,
            _,
            _,
            _gas_low_msb,
            _gas_low_lsb,
            gas_msb,
            gas_lsb,
        ] = *b;
        Self {
            pres_adc: (u32::from(p_msb) << 12) | (u32::from(p_lsb) << 4) | (u32::from(p_xlsb) >> 4),
            temp_adc: (u32::from(t_msb) << 12) | (u32::from(t_lsb) << 4) | (u32::from(t_xlsb) >> 4),
            hum_adc: u16::from_be_bytes([h_msb, h_lsb]),
            gas_adc: (u16::from(gas_msb) << 2) | (u16::from(gas_lsb) >> 6),
            gas_range: gas_lsb & GAS_RANGE_MSK,
            new_data: status & NEW_DATA_MSK != 0,
            gas_valid: gas_lsb & GASM_VALID_MSK != 0,
            heat_stable: gas_lsb & HEAT_STAB_MSK != 0,
        }
    }
}

/// One compensated reading.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Reading {
    /// Temperature, hundredths of a degree C.
    pub temp_cc: i16,
    /// Pressure, pascal; 0 when the calibration cannot produce one.
    pub pressure_pa: u32,
    /// Relative humidity, thousandths of a percent, 0..=100000.
    pub rh_mpct: u32,
    /// Gas resistance, ohm. Meaningful only when `gas_valid` holds.
    pub gas_ohm: u32,
    /// A real gas conversion ran.
    pub gas_valid: bool,
    /// The heater reached and held its target. Without it the plate was
    /// not at temperature (too short a heater time, too high a target) and
    /// the resistance does not belong to that temperature (datasheet
    /// section 3.7).
    pub heat_stable: bool,
}

/// `t_fine` beyond what [`calc_temperature`] can return from a 20-bit
/// reading (about 2.3e6 at the extremes of any calibration) is clamped to
/// this, which keeps the i64 arithmetic of pressure and humidity in range.
const T_FINE_LIMIT: i32 = 1 << 22;

/// Temperature, hundredths of a degree C, and `t_fine` for the pressure
/// and humidity formulas (`calc_temperature`). The raw value is taken as
/// its 20 bits. Outside -327.68..=327.67 deg C, reachable only with a
/// corrupt calibration, the result saturates where the API's int16 cast
/// would wrap.
pub fn calc_temperature(temp_adc: u32, cal: &Calibration) -> (i16, i32) {
    let adc = i64::from(temp_adc & 0xF_FFFF);
    let var1 = (adc >> 3) - (i64::from(cal.par_t1) << 1);
    let var2 = (var1 * i64::from(cal.par_t2)) >> 11;
    let var3 = ((var1 >> 1) * (var1 >> 1)) >> 12;
    let var3 = (var3 * (i64::from(cal.par_t3) << 4)) >> 14;
    // |var2| < 2.2e6 and |var3| < 1.4e5 for any 20-bit reading and any
    // calibration, so t_fine fits i32 as in the API.
    let t_fine = (var2 + var3) as i32;
    let temp_cc = ((i64::from(t_fine) * 5) + 128) >> 8;
    (
        temp_cc.clamp(i64::from(i16::MIN), i64::from(i16::MAX)) as i16,
        t_fine,
    )
}

/// Pressure, pascal (`calc_pressure`).
///
/// Returns 0 where the formula has no answer: a calibration that makes its
/// divisor zero (the API's floating-point build returns 0 there too), or an
/// intermediate pressure outside 0..=2^24 Pa, which only corrupt
/// calibration produces.
pub fn calc_pressure(pres_adc: u32, t_fine: i32, cal: &Calibration) -> u32 {
    let adc = i64::from(pres_adc & 0xF_FFFF);
    let t_fine = i64::from(t_fine.clamp(-T_FINE_LIMIT, T_FINE_LIMIT));
    let p1 = i64::from(cal.par_p1);
    let p2 = i64::from(cal.par_p2);
    let p3 = i64::from(cal.par_p3);
    let p4 = i64::from(cal.par_p4);
    let p5 = i64::from(cal.par_p5);
    let p6 = i64::from(cal.par_p6);
    let p7 = i64::from(cal.par_p7);
    let p8 = i64::from(cal.par_p8);
    let p9 = i64::from(cal.par_p9);
    let p10 = i64::from(cal.par_p10);

    let var1 = (t_fine >> 1) - 64_000;
    let mut var2 = ((((var1 >> 2) * (var1 >> 2)) >> 11) * p6) >> 2;
    var2 += (var1 * p5) << 1;
    var2 = (var2 >> 2) + (p4 << 16);
    let var1 = (((((var1 >> 2) * (var1 >> 2)) >> 13) * (p3 << 5)) >> 3) + ((p2 * var1) >> 1);
    let var1 = var1 >> 18;
    let var1 = ((32_768 + var1) * p1) >> 15;
    if var1 == 0 {
        return 0;
    }
    let mut pressure = 1_048_576 - adc;
    pressure = (pressure - (var2 >> 12)) * 3125;
    // The API's guard against int32 overflow, kept because it decides the
    // rounding: dividing first drops the lowest bit.
    pressure = if pressure >= 0x4000_0000 {
        (pressure / var1) << 1
    } else {
        (pressure << 1) / var1
    };
    if !(0..=1 << 24).contains(&pressure) {
        return 0;
    }
    let var1 = (p9 * (((pressure >> 3) * (pressure >> 3)) >> 13)) >> 12;
    let var2 = ((pressure >> 2) * p8) >> 13;
    let var3 = ((pressure >> 8) * (pressure >> 8) * (pressure >> 8) * p10) >> 17;
    pressure += (var1 + var2 + var3 + (p7 << 7)) >> 4;
    pressure.clamp(0, i64::from(u32::MAX)) as u32
}

/// Relative humidity, thousandths of a percent, 0..=100000
/// (`calc_humidity`).
pub fn calc_humidity(hum_adc: u16, t_fine: i32, cal: &Calibration) -> u32 {
    let t_fine = i64::from(t_fine.clamp(-T_FINE_LIMIT, T_FINE_LIMIT));
    let h1 = i64::from(cal.par_h1);
    let h2 = i64::from(cal.par_h2);
    let h3 = i64::from(cal.par_h3);
    let h4 = i64::from(cal.par_h4);
    let h5 = i64::from(cal.par_h5);
    let h6 = i64::from(cal.par_h6);
    let h7 = i64::from(cal.par_h7);

    let temp_scaled = ((t_fine * 5) + 128) >> 8;
    let var1 = (i64::from(hum_adc) - h1 * 16) - (((temp_scaled * h3) / 100) >> 1);
    let var2 = (h2
        * (((temp_scaled * h4) / 100)
            + (((temp_scaled * ((temp_scaled * h5) / 100)) >> 6) / 100)
            + (1 << 14)))
        >> 10;
    let var3 = var1 * var2;
    let var4 = ((h6 << 7) + ((temp_scaled * h7) / 100)) >> 4;
    let var5 = ((var3 >> 14) * (var3 >> 14)) >> 10;
    let var6 = (var4 * var5) >> 1;
    let humidity = (((var3 + var6) >> 10) * 1000) >> 12;
    humidity.clamp(0, 100_000) as u32
}

/// Gas resistance of the "gas high" variant, ohm
/// (`calc_gas_resistance_high`; datasheet section 3.7). The raw value is
/// taken as its 10 bits and the range as its 4.
pub fn calc_gas_resistance_high(gas_adc: u16, gas_range: u8) -> u32 {
    let var1: u32 = 262_144 >> (gas_range & GAS_RANGE_MSK);
    // The API's 4096 + (gas_adc - 512) * 3, rearranged to stay unsigned:
    // 2560..=5629, never zero.
    let var2: u32 = 2_560 + 3 * u32::from(gas_adc & 0x3FF);
    // Multiply by 10000, divide, then multiply by 100, as the API does to
    // stay inside 32 bits: 10000 * 262144 < 2^32.
    (10_000 * var1 / var2) * 100
}

/// The res_heat_x code for a heater target, deg C, at an ambient
/// temperature, deg C (`calc_res_heat`, integer build). The target is
/// capped at 400 deg C.
///
/// Follows the API, not the datasheet: the datasheet's integer listing
/// (section 3.6.5) scales the ambient term by `/ 10 << 8` where the API
/// has `/ 1000 * 256`, and the floating-point formula would need about
/// `* 2560`. In the API's form `(ambient * par_gh3) / 1000` is zero for
/// any ordinary calibration, so the ambient temperature drops out. Where
/// the API's final cast to uint8 would wrap (a corrupt calibration), the
/// code saturates at 0 or 255 instead.
pub fn calc_res_heat(target_c: u16, ambient_c: i8, cal: &Calibration) -> u8 {
    let temp = i32::from(target_c.min(400));
    let gh1 = i32::from(cal.par_gh1);
    let gh2 = i32::from(cal.par_gh2);
    let gh3 = i32::from(cal.par_gh3);
    // Every term stays well inside i32: (gh2 + 154009) * 400 * 5 < 3.8e8,
    // and the product with (gh1 + 784) < 6.4e8.
    let var1 = ((i32::from(ambient_c) * gh3) / 1000) * 256;
    let var2 = (gh1 + 784) * (((((gh2 + 154_009) * temp * 5) / 100) + 3_276_800) / 10);
    let var3 = var1 + (var2 / 2);
    let var4 = var3 / (i32::from(cal.res_heat_range) + 4);
    // 48768..=82173: never zero.
    let var5 = (131 * i32::from(cal.res_heat_val)) + 65_536;
    let heatr_res_x100 = ((var4 / var5) - 250) * 34;
    ((heatr_res_x100 + 50) / 100).clamp(0, 255) as u8
}

/// The gas_wait_x code for a heater-on time, milliseconds
/// (`calc_gas_wait`; datasheet section 5.3.4.3): six bits of milliseconds
/// times a factor of 1, 4, 16 or 64 in bits 7:6. 100 ms is 0x59 (the
/// datasheet's quick start). 4032 ms and more give 0xFF, about 4 s.
pub fn calc_gas_wait(duration_ms: u16) -> u8 {
    if duration_ms >= GAS_WAIT_MAX_MS {
        return 0xFF;
    }
    let mut dur = duration_ms;
    let mut factor: u8 = 0;
    // Below 0xFC0 three divisions by 4 bring any value to 0x3F or less.
    for _ in 0..3 {
        if dur <= 0x3F {
            break;
        }
        dur /= 4;
        factor += 1;
    }
    // dur <= 0x3F and factor <= 3: at most 63 + 192.
    (dur as u8) + factor * 64
}

/// How long a forced measurement takes before the heater phase,
/// microseconds (`bme68x_get_meas_dur` for forced mode): 1963 us per ADC
/// conversion, 4 x 477 us of switching between temperature, pressure and
/// humidity, 5 x 477 us for the gas measurement and 1 ms to wake up.
pub fn measurement_duration_us(cfg: &Config) -> u32 {
    let cycles = cfg.os_temp.cycles() + cfg.os_pres.cycles() + cfg.os_hum.cycles();
    cycles * 1963 + 477 * 4 + 477 * 5 + 1000
}

/// Compensate a raw field into a reading (the computing half of
/// `read_field_data`).
pub fn compensate(raw: &Raw, cal: &Calibration) -> Reading {
    let (temp_cc, t_fine) = calc_temperature(raw.temp_adc, cal);
    Reading {
        temp_cc,
        pressure_pa: calc_pressure(raw.pres_adc, t_fine, cal),
        rh_mpct: calc_humidity(raw.hum_adc, t_fine, cal),
        gas_ohm: calc_gas_resistance_high(raw.gas_adc, raw.gas_range),
        gas_valid: raw.gas_valid,
        heat_stable: raw.heat_stable,
    }
}

/// The register writes that configure one forced measurement, as
/// (address, value) pairs, from the current contents of 0x70..=0x75.
///
/// The API reaches the same register state in three steps
/// (`bme68x_set_conf`, then `set_conf` and `bme68x_set_heatr_conf`); here
/// it is one burst of pairs, the BME68x's multi-register write (datasheet
/// section 6). Humidity's oversampling goes before ctrl_meas, as the
/// datasheet asks (section 3.5). ctrl_meas keeps the mode at sleep; the
/// trigger is a separate write. Reserved bits keep what they read. Bit 7 of
/// ctrl_gas_1 is set as the API does when no output data rate is chosen.
pub fn config_writes(ctrl: &[u8; 6], cfg: &Config, cal: &Calibration) -> [(u8, u8); 7] {
    let [gas0, gas1, hum, _status, meas, config] = *ctrl;
    let (heat_off, run_gas, res_heat, gas_wait) = match cfg.heater {
        Some(h) => (
            0,
            RUN_GAS_HIGH,
            calc_res_heat(h.target_c, cfg.ambient_c, cal),
            calc_gas_wait(h.duration_ms),
        ),
        None => (HCTRL_MSK, 0, 0, 0),
    };
    let gas0 = (gas0 & !HCTRL_MSK) | heat_off;
    // nb_conv = 0 selects heater step 0 in forced mode.
    let gas1 = (gas1 & !(ODR3_MSK | RUN_GAS_MSK | NBCONV_MSK)) | ODR3_MSK | run_gas;
    let hum = (hum & !OSH_MSK) | cfg.os_hum.code();
    let meas = (meas & !(OST_MSK | OSP_MSK | MODE_MSK))
        | (cfg.os_temp.code() << OST_POS)
        | (cfg.os_pres.code() << OSP_POS)
        | MODE_SLEEP;
    let config = (config & !(FILTER_MSK | ODR20_MSK)) | (cfg.filter.code() << FILTER_POS);
    [
        (reg::RES_HEAT0, res_heat),
        (reg::GAS_WAIT0, gas_wait),
        (reg::CTRL_GAS_0, gas0),
        (reg::CTRL_GAS_1, gas1),
        (reg::CTRL_HUM, hum),
        (reg::CTRL_MEAS, meas),
        (reg::CONFIG, config),
    ]
}

/// What went wrong.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error<E> {
    /// The bus transaction failed; the bus manager's error, unchanged.
    I2c(E),
    /// The chip id register did not read 0x61: not a BME68x.
    ChipId(u8),
    /// The variant id did not read 0x01: a BME680, or a misread.
    Variant(u8),
    /// [`Bme688::measure`] before the calibration was read.
    NotInitialized,
    /// The sensor did not return to sleep within [`SLEEP_TRIES`].
    NotSleeping,
    /// Field 0 held no new data within [`FIELD_TRIES`] reads.
    NoNewData,
}

impl<E: Classify> Classify for Error<E> {
    fn fault(&self) -> I2cFault {
        match self {
            Error::I2c(e) => e.fault(),
            Error::ChipId(_) | Error::Variant(_) | Error::NotInitialized => I2cFault::Integrity,
            Error::NotSleeping | Error::NoNewData => I2cFault::Stalled,
        }
    }
}

/// The BME688 on a bus.
pub struct Bme688<I2C, D> {
    i2c: I2C,
    delay: D,
    address: u8,
    calibration: Option<Calibration>,
}

impl<I2C: I2c, D: DelayNs> Bme688<I2C, D> {
    /// Take the bus and a delay. No I/O; [`Bme688::init`] reads the
    /// calibration.
    pub fn new(i2c: I2C, delay: D, address: u8) -> Self {
        Self {
            i2c,
            delay,
            address,
            calibration: None,
        }
    }

    /// Take the bus and a delay with a calibration read earlier, to skip
    /// [`Bme688::init`] when the driver is rebuilt for each reading.
    pub fn with_calibration(i2c: I2C, delay: D, address: u8, calibration: Calibration) -> Self {
        Self {
            i2c,
            delay,
            address,
            calibration: Some(calibration),
        }
    }

    /// Give the bus and the delay back.
    pub fn release(self) -> (I2C, D) {
        (self.i2c, self.delay)
    }

    /// The calibration, once read.
    pub fn calibration(&self) -> Option<&Calibration> {
        self.calibration.as_ref()
    }

    async fn read(&mut self, start: u8, buf: &mut [u8]) -> Result<(), Error<I2C::Error>> {
        self.i2c
            .write_read(self.address, &[start], buf)
            .await
            .map_err(Error::I2c)
    }

    async fn read_reg(&mut self, reg: u8) -> Result<u8, Error<I2C::Error>> {
        let mut b = [0u8];
        self.read(reg, &mut b).await?;
        let [v] = b;
        Ok(v)
    }

    async fn write(&mut self, bytes: &[u8]) -> Result<(), Error<I2C::Error>> {
        self.i2c
            .write(self.address, bytes)
            .await
            .map_err(Error::I2c)
    }

    /// Soft-reset the sensor, check its chip and variant ids, and read the
    /// calibration (`bme68x_init`: `bme68x_soft_reset`, the chip id,
    /// `read_variant_id`, `get_calib_data`). Like the API it goes on when
    /// the reset write fails, since the id read that follows decides
    /// whether the sensor is there.
    pub async fn init(&mut self) -> Result<Calibration, Error<I2C::Error>> {
        // The result is deliberately ignored, as in bme68x_init.
        let _ = self.write(&[reg::SOFT_RESET, SOFT_RESET_CMD]).await;
        self.delay.delay_ms(RESET_MS).await;
        let id = self.read_reg(reg::CHIP_ID).await?;
        if id != CHIP_ID {
            return Err(Error::ChipId(id));
        }
        let variant = self.read_reg(reg::VARIANT_ID).await?;
        if variant != VARIANT_GAS_HIGH {
            return Err(Error::Variant(variant));
        }
        let mut coeff = [0u8; LEN_COEFF_ALL];
        let (block1, rest) = coeff.split_at_mut(LEN_COEFF1);
        let (block2, block3) = rest.split_at_mut(LEN_COEFF2);
        self.read(reg::COEFF1, block1).await?;
        self.read(reg::COEFF2, block2).await?;
        self.read(reg::COEFF3, block3).await?;
        let cal = Calibration::from_registers(&coeff);
        self.calibration = Some(cal);
        Ok(cal)
    }

    /// Bring the sensor to sleep and return registers 0x70..=0x75. A mode
    /// change waits for a running measurement to end (datasheet section
    /// 3.4), hence the polls; the API's loop has no bound, this one gives
    /// up after [`SLEEP_TRIES`].
    async fn sleep(&mut self) -> Result<[u8; 6], Error<I2C::Error>> {
        for attempt in 1..=SLEEP_TRIES {
            let mut ctrl = [0u8; 6];
            self.read(reg::CTRL_GAS_0, &mut ctrl).await?;
            let [_, _, _, _, meas, _] = ctrl;
            if meas & MODE_MSK == MODE_SLEEP {
                return Ok(ctrl);
            }
            if attempt < SLEEP_TRIES {
                self.write(&[reg::CTRL_MEAS, meas & !MODE_MSK]).await?;
                self.delay.delay_ms(POLL_MS).await;
            }
        }
        Err(Error::NotSleeping)
    }

    /// One forced measurement: sleep, configure, trigger, wait for the
    /// conversions and the heater, read field 0, compensate. Bounded: at
    /// most [`SLEEP_TRIES`] mode polls, the measurement's own duration
    /// (about 43 ms plus the heater time for [`Config::DEFAULT`]) and at
    /// most [`FIELD_TRIES`] field reads [`POLL_MS`] apart.
    pub async fn measure(&mut self, cfg: &Config) -> Result<Reading, Error<I2C::Error>> {
        let cal = self.calibration.ok_or(Error::NotInitialized)?;
        let ctrl = self.sleep().await?;
        // The sixth pair is ctrl_meas, still at sleep.
        let [
            (r0, v0),
            (r1, v1),
            (r2, v2),
            (r3, v3),
            (r4, v4),
            (r5, meas),
            (r6, v6),
        ] = config_writes(&ctrl, cfg, &cal);
        self.write(&[r0, v0, r1, v1, r2, v2, r3, v3, r4, v4, r5, meas, r6, v6])
            .await?;
        self.write(&[reg::CTRL_MEAS, meas | MODE_FORCED]).await?;

        // The API waits the measurement time plus the requested heater
        // time; past the longest time gas_wait can encode, the sensor heats
        // no longer, so neither does the wait.
        self.delay.delay_us(measurement_duration_us(cfg)).await;
        if let Some(h) = cfg.heater {
            self.delay
                .delay_ms(u32::from(h.duration_ms.min(GAS_WAIT_MAX_MS)))
                .await;
        }
        for attempt in 1..=FIELD_TRIES {
            let mut field = [0u8; LEN_FIELD];
            self.read(reg::FIELD0, &mut field).await?;
            let raw = Raw::from_field(&field);
            if raw.new_data {
                return Ok(compensate(&raw, &cal));
            }
            if attempt < FIELD_TRIES {
                self.delay.delay_ms(POLL_MS).await;
            }
        }
        Err(Error::NoNewData)
    }
}

#[cfg(test)]
mod tests {
    //! Reference values come from Bosch's own code: bme68x.c v4.4.8,
    //! built for the host with `BME68X_DO_NOT_USE_FPU`, run through
    //! `bme68x_init`, `bme68x_set_heatr_conf` and `bme68x_get_data` against
    //! a fake register file holding the bytes below. The raw readings were
    //! chosen by inverting the datasheet's floating-point formulas for the
    //! conditions each vector names, and the floating-point build's outputs
    //! are noted for comparison.
    use super::*;

    fn hex<const N: usize>(s: &str) -> [u8; N] {
        let mut out = [0u8; N];
        for (i, b) in out.iter_mut().enumerate() {
            *b = u8::from_str_radix(&s[2 * i..2 * i + 2], 16).unwrap();
        }
        out
    }

    /// Calibration A: par_t1 26203, t2 26091, t3 3; p1 36477, p2 -10685,
    /// p3 88, p4 7310, p5 -105, p6 30, p7 31, p8 -2041, p9 -2864, p10 30;
    /// h1 676, h2 1029, h3 0, h4 45, h5 20, h6 120, h7 -100; gh1 -30,
    /// gh2 -5969, gh3 18; res_heat_range 1, res_heat_val 48, range_sw_err
    /// 0. The unused bytes hold filler.
    const CAL_A: &str =
        "eb6503a57d8e43d6585a8e1c97ff1f1e3cc307f8d0f41e40542a002d14789c5b66afe8e2123077108100";

    /// Calibration B, with the signs turned around: t1 25900, t2 26500,
    /// t3 -4; p1 36000, p2 -10500, p3 -12, p4 7100, p5 -90, p6 -20, p7 -25,
    /// p8 -1900, p9 -2700, p10 40; h1 700, h2 1000, h3 -10, h4 40, h5 -15,
    /// h6 110, h7 -90; gh1 -45, gh2 -12000, gh3 25; res_heat_range 3,
    /// res_heat_val -20, range_sw_err -1.
    const CAL_B: &str =
        "8467fca5a08cfcd6f45abc1ba6ffe7ec3cc394f874f5283e8c2bf628f16ea62c6520d1d319ec773081f0";

    fn cal(s: &str) -> Calibration {
        Calibration::from_registers(&hex(s))
    }

    #[test]
    fn calibration_parses_every_field() {
        let a = cal(CAL_A);
        assert_eq!(
            a,
            Calibration {
                par_t1: 26203,
                par_t2: 26091,
                par_t3: 3,
                par_p1: 36477,
                par_p2: -10685,
                par_p3: 88,
                par_p4: 7310,
                par_p5: -105,
                par_p6: 30,
                par_p7: 31,
                par_p8: -2041,
                par_p9: -2864,
                par_p10: 30,
                par_h1: 676,
                par_h2: 1029,
                par_h3: 0,
                par_h4: 45,
                par_h5: 20,
                par_h6: 120,
                par_h7: -100,
                par_gh1: -30,
                par_gh2: -5969,
                par_gh3: 18,
                res_heat_range: 1,
                res_heat_val: 48,
                range_sw_err: 0,
            }
        );
        let b = cal(CAL_B);
        assert_eq!(
            b,
            Calibration {
                par_t1: 25900,
                par_t2: 26500,
                par_t3: -4,
                par_p1: 36000,
                par_p2: -10500,
                par_p3: -12,
                par_p4: 7100,
                par_p5: -90,
                par_p6: -20,
                par_p7: -25,
                par_p8: -1900,
                par_p9: -2700,
                par_p10: 40,
                par_h1: 700,
                par_h2: 1000,
                par_h3: -10,
                par_h4: 40,
                par_h5: -15,
                par_h6: 110,
                par_h7: -90,
                par_gh1: -45,
                par_gh2: -12000,
                par_gh3: 25,
                res_heat_range: 3,
                res_heat_val: -20,
                range_sw_err: -1,
            }
        );
    }

    struct Vector {
        cal: &'static str,
        field: &'static str,
        temp_cc: i16,
        t_fine: i32,
        pressure_pa: u32,
        rh_mpct: u32,
        gas_ohm: u32,
        gas_valid: bool,
        heat_stable: bool,
    }

    const VECTORS: [Vector; 6] = [
        // 25 deg C, 101325 Pa, 40 %RH. Float build: 25.0000, 101325.0078,
        // 40.0000, 1878899.1.
        Vector {
            cal: CAL_A,
            field: "800052e7e079f9f048da00000012349635",
            temp_cc: 2500,
            t_fine: 127_988,
            pressure_pa: 101_321,
            rh_mpct: 39_990,
            gas_ohm: 1_878_800,
            gas_valid: true,
            heat_stable: true,
        },
        // -40 deg C, 5000 Pa (about 20 km), 5 %RH. Float: -40.0002,
        // 5000.0762, 4.9961, 147976.9.
        Vector {
            cal: CAL_A,
            field: "8000db447046f3502f6c00000012344b29",
            temp_cc: -4000,
            t_fine: -204_810,
            pressure_pa: 4_999,
            rh_mpct: 4_995,
            gas_ohm: 147_900,
            gas_valid: true,
            heat_stable: false,
        },
        // 60 deg C, 90000 Pa, 90 %RH. Float: 59.9997, 90000.0469, 89.9981.
        Vector {
            cal: CAL_A,
            field: "80006a12c0956fa061cb0000001234ffd0",
            temp_cc: 6000,
            t_fine: 307_194,
            pressure_pa: 89_999,
            rh_mpct: 89_992,
            gas_ohm: 46_570_200,
            gas_valid: false,
            heat_stable: true,
        },
        // 21.5 deg C, 98700 Pa, 55 %RH. Float: 21.4999, 98700.1719,
        // 54.9958. Bosch's integer build returns 96649 Pa here: its cubic
        // term (p >> 8)^3 * par_p10 = 385^3 * 40 exceeds int32 and wraps,
        // costing 2^32 >> 21 = 2048 Pa. The port's i64 gives 98697.
        Vector {
            cal: CAL_B,
            field: "8000585d4075ca50564500000012348034",
            temp_cc: 2150,
            t_fine: 110_070,
            pressure_pa: 98_697,
            rh_mpct: 54_995,
            gas_ohm: 4_000_000,
            gas_valid: true,
            heat_stable: true,
        },
        // -30 deg C, 25000 Pa, 12 %RH. Float: -30.0001, 25000.0352, 11.9997.
        Vector {
            cal: CAL_B,
            field: "8000bd49804dfdf038b10000001234193c",
            temp_cc: -3000,
            t_fine: -153_613,
            pressure_pa: 24_999,
            rh_mpct: 11_999,
            gas_ohm: 22_300,
            gas_valid: true,
            heat_stable: true,
        },
        // 0 deg C, 70000 Pa, 99.5 %RH. Float: -0.0003, 70000.0078, 99.4992.
        Vector {
            cal: CAL_B,
            field: "80007d2da0652bf071a00000001234003f",
            temp_cc: 0,
            t_fine: -13,
            pressure_pa: 69_999,
            rh_mpct: 99_496,
            gas_ohm: 3_100,
            gas_valid: true,
            heat_stable: true,
        },
    ];

    #[test]
    fn compensation_matches_bosch_integer_api() {
        for (i, v) in VECTORS.iter().enumerate() {
            let c = cal(v.cal);
            let raw = Raw::from_field(&hex(v.field));
            assert!(raw.new_data, "vector {i}");
            let (temp_cc, t_fine) = calc_temperature(raw.temp_adc, &c);
            assert_eq!((temp_cc, t_fine), (v.temp_cc, v.t_fine), "vector {i}");
            let r = compensate(&raw, &c);
            assert_eq!(
                r,
                Reading {
                    temp_cc: v.temp_cc,
                    pressure_pa: v.pressure_pa,
                    rh_mpct: v.rh_mpct,
                    gas_ohm: v.gas_ohm,
                    gas_valid: v.gas_valid,
                    heat_stable: v.heat_stable,
                },
                "vector {i}"
            );
        }
    }

    #[test]
    fn field_unpacks_like_read_field_data() {
        let raw = Raw::from_field(&hex("800052e7e079f9f048da00000012349635"));
        assert_eq!(
            raw,
            Raw {
                temp_adc: 499_615,
                pres_adc: 339_582,
                hum_adc: 18_650,
                gas_adc: 600,
                gas_range: 5,
                new_data: true,
                gas_valid: true,
                heat_stable: true,
            }
        );
        // The BME680's gas registers (0x2A, 0x2B) are ignored; the low
        // nibbles of the xlsb bytes are not data.
        let raw2 = Raw::from_field(&hex("000052e7ef79f9ff48daffffffffff9635"));
        assert_eq!(
            raw2,
            Raw {
                new_data: false,
                ..raw
            }
        );
    }

    #[test]
    fn below_the_apis_int32_range_the_port_follows_the_float_formulas() {
        // Bosch's integer build overflows int32 in (var1 >> 2)^2 below
        // about -47 deg C (2.6e9 at -55, 3.0e9 at -60), so these come from
        // the same arithmetic without the overflow, and sit within a few Pa
        // and a few thousandths of a percent of the floating-point formulas
        // (noted after each).
        let cases = [
            // -55 deg C, 1200 Pa, 1 %RH: float -55.000, 1200.00, 0.9991.
            (CAL_A, 242_360, 922_043, 11_094, -5500, -281_602, 1_199, 998),
            // -60 deg C, 800 Pa, 0.5 %RH: float -60.000, 800.07, 0.4992.
            (CAL_A, 226_274, 924_445, 10_956, -6000, -307_205, 799, 499),
            // -55 deg C, 1200 Pa, 1 %RH: float -55.000, 1200.11, 0.9971.
            (CAL_B, 240_366, 924_023, 11_790, -5500, -281_611, 1_199, 997),
            // -60 deg C, 800 Pa, 0.5 %RH: float -60.000, 800.11, 0.4979.
            (CAL_B, 224_552, 926_487, 11_662, -6000, -307_202, 799, 497),
        ];
        for (c, t_adc, p_adc, h_adc, temp_cc, t_fine, pa, rh) in cases {
            let c = cal(c);
            assert_eq!(calc_temperature(t_adc, &c), (temp_cc, t_fine));
            assert_eq!(calc_pressure(p_adc, t_fine, &c), pa);
            assert_eq!(calc_humidity(h_adc, t_fine, &c), rh);
        }
    }

    #[test]
    fn gas_resistance_high() {
        // By hand: range 4 gives 262144 >> 4 = 16384; adc 512 gives
        // 4096 + 0; 10000 * 16384 / 4096 * 100 = 4 MOhm.
        assert_eq!(calc_gas_resistance_high(512, 4), 4_000_000);
        // Ends of the scale, as Bosch's code computes them.
        assert_eq!(calc_gas_resistance_high(0, 0), 102_400_000);
        assert_eq!(calc_gas_resistance_high(1023, 0), 46_570_200);
        assert_eq!(calc_gas_resistance_high(0, 15), 3_100);
        assert_eq!(calc_gas_resistance_high(1023, 15), 1_400);
        assert_eq!(calc_gas_resistance_high(600, 5), 1_878_800);
        // Bits beyond the register widths are ignored.
        assert_eq!(calc_gas_resistance_high(600 | 0xFC00, 5 | 0xF0), 1_878_800);
    }

    #[test]
    fn heater_codes_match_bosch_integer_api() {
        // (target, ambient, code for A, code for B), from bme68x.c.
        let cases = [
            (200, 25, 85, 49),
            (300, 25, 111, 69),
            (300, -40, 111, 69),
            (320, 60, 116, 73),
            (400, 25, 137, 89),
            (450, 25, 137, 89),
            (0, 25, 32, 8),
            (300, 127, 111, 69),
            (300, -128, 111, 69),
        ];
        let (a, b) = (cal(CAL_A), cal(CAL_B));
        for (target, amb, code_a, code_b) in cases {
            assert_eq!(calc_res_heat(target, amb, &a), code_a, "A {target} {amb}");
            assert_eq!(calc_res_heat(target, amb, &b), code_b, "B {target} {amb}");
        }
    }

    #[test]
    fn heater_code_saturates_instead_of_wrapping() {
        // A calibration pushing the code past 255: the API's uint8 cast
        // would wrap to a small value; saturating keeps it at the top.
        let mut c = cal(CAL_A);
        c.par_gh1 = 127;
        c.par_gh2 = 32767;
        c.res_heat_range = 0;
        c.res_heat_val = -128;
        assert_eq!(calc_res_heat(400, 25, &c), 255);
        // And one pushing it below zero.
        c.par_gh1 = -128;
        c.par_gh2 = -32768;
        c.res_heat_range = 3;
        c.res_heat_val = 127;
        assert_eq!(calc_res_heat(0, 25, &c), 0);
    }

    #[test]
    fn gas_wait_codes_match_bosch_integer_api() {
        let cases = [
            (0, 0),
            (1, 1),
            (63, 63),
            (64, 80),
            (100, 0x59),
            (150, 101),
            (255, 127),
            (1000, 190),
            (4031, 254),
            (4032, 255),
            (u16::MAX, 255),
        ];
        for (ms, code) in cases {
            assert_eq!(calc_gas_wait(ms), code, "{ms} ms");
        }
    }

    #[test]
    fn gas_wait_code_never_exceeds_the_duration() {
        // The code's time, (code & 0x3F) * 4^(code >> 6), is the duration
        // rounded down to the factor's step, never more.
        for ms in 0..0xFC0u16 {
            let code = calc_gas_wait(ms);
            let time = u32::from(code & 0x3F) << (2 * (code >> 6));
            assert!(time <= u32::from(ms) && u32::from(ms) - time < 64, "{ms}");
        }
    }

    #[test]
    fn measurement_duration_matches_bosch() {
        // bme68x_get_meas_dur for T x2, P x16, H x1: 42590 us.
        assert_eq!(measurement_duration_us(&Config::DEFAULT), 42_590);
        let all16 = Config {
            os_temp: Oversampling::X16,
            os_pres: Oversampling::X16,
            os_hum: Oversampling::X16,
            ..Config::DEFAULT
        };
        assert_eq!(measurement_duration_us(&all16), 48 * 1963 + 4293 + 1000);
    }

    #[test]
    fn config_writes_match_what_bosch_writes() {
        // The C run behind VECTORS left, from all-zero registers: res_heat_0
        // 111, gas_wait_0 89, ctrl_gas_0 0x00, ctrl_gas_1 0xA0, ctrl_hum
        // 0x01, ctrl_meas 0x54, config 0x00.
        let writes = config_writes(&[0; 6], &Config::DEFAULT, &cal(CAL_A));
        assert_eq!(
            writes,
            [
                (0x5A, 111),
                (0x64, 0x59),
                (0x70, 0x00),
                (0x71, 0xA0),
                (0x72, 0x01),
                (0x74, 0x54),
                (0x75, 0x00)
            ]
        );
        // Reserved bits survive; mode is forced back to sleep; the heater
        // switched off sets heat_off and clears run_gas.
        let off = Config {
            heater: None,
            filter: Filter::Size3,
            ..Config::DEFAULT
        };
        let writes = config_writes(&[0xF7, 0x5F, 0xB8, 0x00, 0x03, 0x03], &off, &cal(CAL_A));
        assert_eq!(
            writes,
            [
                (0x5A, 0),
                (0x64, 0),
                (0x70, 0xFF),
                (0x71, 0xC0),
                (0x72, 0xB9),
                (0x74, 0x54),
                (0x75, 0x0B)
            ]
        );
    }

    /// A small deterministic generator for the fuzz tests.
    struct Lcg(u64);
    impl Lcg {
        fn next(&mut self) -> u64 {
            self.0 = self
                .0
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            self.0 >> 16
        }
    }

    #[test]
    fn no_input_panics_the_compensation() {
        // Overflow checks are on in test builds, so an overflow anywhere
        // would panic here. Random calibrations and raw values, plus the
        // extremes of each.
        let mut rng = Lcg(0x5EED);
        let mut coeff = [0u8; LEN_COEFF_ALL];
        for round in 0..200_000u32 {
            for b in coeff.iter_mut() {
                *b = rng.next() as u8;
            }
            if round % 4 == 0 {
                let fill = if round % 8 == 0 { 0xFF } else { 0x00 };
                coeff
                    .iter_mut()
                    .for_each(|b| *b = fill ^ (rng.next() as u8 & 0x01));
            }
            let c = Calibration::from_registers(&coeff);
            let mut field = [0u8; LEN_FIELD];
            for b in field.iter_mut() {
                *b = rng.next() as u8;
            }
            let raw = Raw::from_field(&field);
            let r = compensate(&raw, &c);
            assert!(r.rh_mpct <= 100_000);
            let t_fine = (rng.next() as u32) as i32;
            let _ = calc_pressure(raw.pres_adc, t_fine, &c);
            let _ = calc_humidity(raw.hum_adc, t_fine, &c);
            let _ = calc_pressure(rng.next() as u32, i32::MIN, &c);
            let _ = calc_pressure(rng.next() as u32, i32::MAX, &c);
            let _ = calc_humidity(rng.next() as u16, i32::MIN, &c);
            let _ = calc_humidity(rng.next() as u16, i32::MAX, &c);
            let _ = calc_res_heat(rng.next() as u16, rng.next() as i8, &c);
            let _ = calc_temperature(rng.next() as u32, &c);
        }
    }

    #[test]
    fn zero_divisor_gives_zero_pressure() {
        let mut c = cal(CAL_A);
        c.par_p1 = 0;
        assert_eq!(calc_pressure(339_582, 127_988, &c), 0);
    }

    #[test]
    fn humidity_clamps_at_both_ends() {
        let c = cal(CAL_A);
        assert_eq!(calc_humidity(0, 127_988, &c), 0);
        assert_eq!(calc_humidity(u16::MAX, 127_988, &c), 100_000);
    }

    #[test]
    fn errors_classify() {
        assert_eq!(
            Error::I2c(I2cFault::NackAddress).fault(),
            I2cFault::NackAddress
        );
        assert_eq!(Error::<I2cFault>::ChipId(0x60).fault(), I2cFault::Integrity);
        assert_eq!(Error::<I2cFault>::Variant(0).fault(), I2cFault::Integrity);
        assert_eq!(
            Error::<I2cFault>::NotInitialized.fault(),
            I2cFault::Integrity
        );
        assert_eq!(Error::<I2cFault>::NotSleeping.fault(), I2cFault::Stalled);
        assert_eq!(Error::<I2cFault>::NoNewData.fault(), I2cFault::Stalled);
    }
}
