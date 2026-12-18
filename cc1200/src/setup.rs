// Ported from AltOS 1.9.22 src/drivers/ao_cc1200.c and
// src/drivers/ao_cc1200_CC1200.h, Copyright (C) 2012 Keith Packard
// <keithp@keithp.com>; GPL-2.0-or-later.

//! What the driver writes into the chip: AltOS's register settings, built
//! from the named fields of [`crate::regs`], the radio configuration they
//! depend on, and the image of every configured register that the driver
//! reads back after configuring and after every wake.
//!
//! Each table keeps AltOS's order and cites the lines it comes from;
//! `tests/driver.rs` checks the bytes against AltOS's numbers written out
//! by hand.

use crate::regs::*;

/// A field value at its position: AltOS's `(VALUE << FIELD)`, written as a
/// function so that zero fields stay visible in the tables.
const fn field(value: u8, shift: u8) -> u8 {
    value << shift
}

/// The crystal, `ao_cc1200.c:50-54` (40 MHz, as on TeleMini v3 and this
/// board).
pub const FOSC_HZ: u32 = 40_000_000;

/// RSSI offset written to AGC_GAIN_ADJUST. AltOS's default,
/// `ao_cc1200_CC1200.h:26-28`; TeleMini v3's `ao_pins.h` does not override
/// it, and this board copies TeleMini v3's front end.
pub const AGC_GAIN_ADJUST_DB: i8 = -94;

/// Which part answered: the CC1201 cannot do AltOS's narrow receive
/// bandwidths, so 9600 and 2400 baud use wider ones on it
/// (`ao_cc1200.c:330-347`, `:623-633`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum PartNumber {
    Cc1200,
    Cc1201,
}

impl PartNumber {
    /// The PARTNUMBER register's value, if it names a supported part
    /// (`ao_cc1200.h:594-595`, AltOS's check in `ao_radio_post`,
    /// `ao_cc1200.c:1465-1472`).
    pub const fn from_register(value: u8) -> Option<PartNumber> {
        match value {
            PARTNUMBER_CC1200 => Some(PartNumber::Cc1200),
            PARTNUMBER_CC1201 => Some(PartNumber::Cc1201),
            _ => None,
        }
    }
}

/// AltOS's telemetry rates, by their over-the-air symbol rate. With the
/// chip's rate-1/2 FEC the data rate is half of it. The discriminants are
/// AltOS's `AO_RADIO_RATE_*` (`ao.h:598-600`), the values a TeleDongle's
/// rate setting uses.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Rate {
    Baud38400 = 0,
    Baud9600 = 1,
    Baud2400 = 2,
}

impl Rate {
    /// From AltOS's rate number (0, 1, 2), as the config key stores it.
    pub const fn from_altos(value: u8) -> Option<Rate> {
        match value {
            0 => Some(Rate::Baud38400),
            1 => Some(Rate::Baud9600),
            2 => Some(Rate::Baud2400),
            _ => None,
        }
    }

    /// Symbols per second on the air.
    pub const fn symbols_per_s(self) -> u32 {
        match self {
            Rate::Baud38400 => 38_400,
            Rate::Baud9600 => 9_600,
            Rate::Baud2400 => 2_400,
        }
    }
}

/// Transmit power: the PA_CFG1 byte, PA_POWER_RAMP in bits 5:0 with ramp
/// shaping off, as AltOS writes it. SWRU346B gives the output as
/// (PA_POWER_RAMP + 1) / 2 - 18 dBm for ramp levels 3 to 63.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Power(u8);

impl Power {
    /// Full power, 0x3f: +14 dBm by the formula. `ao_cc1200.c:734`.
    pub const FULL: Power = Power(0x3f);
    /// AltOS's 10 mW setting, 0x32: +7.5 dBm by the formula; AltOS notes
    /// that 0x37, nominally 10 dBm, measured too hot on TeleBT v4.0.
    /// `ao_cc1200.c:726-732`.
    pub const TEN_MW: Power = Power(0x32);

    /// From a PA_CFG1 value: ramp levels 0x03 to 0x3f (the range the
    /// formula holds for; 0x00 to 0x02 are special levels).
    pub const fn from_pa_cfg1(value: u8) -> Option<Power> {
        if value >= 0x03 && value <= 0x3f {
            Some(Power(value))
        } else {
            None
        }
    }

    pub const fn pa_cfg1(self) -> u8 {
        self.0
    }
}

/// Everything the configuration depends on besides the part.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct RadioConfig {
    /// Carrier frequency, kHz, in one of the bands [`RadioConfig::band`]
    /// knows: 410 to 480 MHz, or 136.7 to 160 MHz.
    pub freq_khz: u32,
    /// The board's calibration: the frequency word that puts the carrier
    /// on 434.550 MHz, measured from a CW carrier. TeleMini v3 ships
    /// 5695717 (`telemini-v3.0/ao_pins.h:113`).
    pub cal: u32,
    pub power: Power,
    pub rate: Rate,
}

impl RadioConfig {
    /// AltOS's TeleMini v3 defaults: 434.550 MHz, calibration 5695717,
    /// full power, 38400 baud.
    pub const DEFAULT: RadioConfig = RadioConfig {
        freq_khz: 434_550,
        cal: 5_695_717,
        power: Power::FULL,
        rate: Rate::Baud38400,
    };

    /// The lowest and highest carrier the 410-480 MHz band setting allows
    /// (`ao_cc1200_CC1200.h:66-68`, SWRU346B FS_CFG), the band AltOS uses.
    pub const MIN_FREQ_KHZ: u32 = 410_000;
    pub const MAX_FREQ_KHZ: u32 = 480_000;
    /// The 136.7 to 160 MHz band (SWRU346B FS_CFG), which holds the 2 m
    /// amateur band. The data sheet lists it, as 137 to 158.3 MHz, among
    /// the bands it gives "possible support" for (SWRS123D section 4.5):
    /// TI does not characterize the chip there.
    pub const MIN_2M_KHZ: u32 = 136_700;
    pub const MAX_2M_KHZ: u32 = 160_000;

    /// FS_CFG.FSD_BANDSELECT for this frequency and its LO divider as a
    /// multiple of the 410-480 MHz band's (8), or `None` outside both
    /// bands. The carrier is the VCO divided by the LO divider, and the
    /// VCO is the FREQ word times the crystal over 2^16 (SWRU346B section
    /// 9.12), so a word for `f` at divider 24 is the word for `3 f` at
    /// divider 8: the calibration measured at 434.550 MHz carries over.
    pub const fn band(&self) -> Option<(u8, u32)> {
        if self.freq_khz >= Self::MIN_FREQ_KHZ && self.freq_khz <= Self::MAX_FREQ_KHZ {
            Some((fs_cfg::FSD_BANDSELECT_410_480, 1))
        } else if self.freq_khz >= Self::MIN_2M_KHZ && self.freq_khz <= Self::MAX_2M_KHZ {
            Some((fs_cfg::FSD_BANDSELECT_136_160, 3))
        } else {
            None
        }
    }

    /// The 24-bit FREQ word for this frequency and calibration, AltOS's
    /// `ao_freq_to_set` (`kernel/ao_freq.c`, here in `boyant_proto::altos`)
    /// scaled by the band's LO divider, or `None` when the frequency is
    /// outside the bands or the word does not fit FREQ2..FREQ0.
    pub fn freq_word(&self) -> Option<u32> {
        let (_, scale) = self.band()?;
        let word = boyant_proto::altos::freq_to_set(self.freq_khz * scale, self.cal);
        if word == 0 || word > 0x00FF_FFFF {
            return None;
        }
        Some(word)
    }
}

/// AltOS's base configuration, `ao_cc1200_CC1200.h:30-131` in its order:
/// the SmartRF Studio export with AltOS's packet settings.
pub const RADIO_SETUP: [(Reg, u8); 55] = [
    // GPIO2 = PKT_SYNC_RXTX, written as the literal 0x06 by AltOS.
    (Reg::IOCFG2, 0x06),
    (Reg::SYNC3, 0xD3),
    (Reg::SYNC2, 0x91),
    (Reg::SYNC1, 0xD3),
    (Reg::SYNC0, 0x91),
    (
        Reg::SYNC_CFG1,
        field(sync_cfg1::SYNC_MODE_16_BITS, sync_cfg1::SYNC_MODE) | field(11, sync_cfg1::SYNC_THR),
    ),
    (
        Reg::SYNC_CFG0,
        field(1, sync_cfg0::AUTO_CLEAR)
            | field(0, sync_cfg0::RX_CONFIG_LIMITATION)
            | field(1, sync_cfg0::PQT_GATING_EN)
            | field(0, sync_cfg0::EXT_SYNC_DETECT)
            | field(
                sync_cfg0::SYNC_STRICT_SYNC_CHECK_DISABLED,
                sync_cfg0::SYNC_STRICT_SYNC_CHECK,
            ),
    ),
    (Reg::DEVIATION_M, 0x50),
    (Reg::DCFILT_CFG, 0x5d),
    (
        Reg::PREAMBLE_CFG0,
        field(1, preamble_cfg0::PQT_EN)
            | field(
                preamble_cfg0::PQT_VALID_TIMEOUT_11,
                preamble_cfg0::PQT_VALID_TIMEOUT,
            )
            | field(15, preamble_cfg0::PQT),
    ),
    (Reg::IQIC, 0xcb),
    (Reg::CHAN_BW, 0x11),
    (Reg::MDMCFG1, 0x40),
    (Reg::MDMCFG0, 0x05),
    (Reg::SYMBOL_RATE2, 0x93),
    (Reg::AGC_REF, 0x27),
    (Reg::AGC_CS_THR, 0xec),
    (Reg::AGC_GAIN_ADJUST, AGC_GAIN_ADJUST_DB as u8),
    (Reg::AGC_CFG1, 0x51),
    (Reg::AGC_CFG0, 0x87),
    (Reg::FIFO_CFG, 0x40),
    (
        Reg::SETTLING_CFG,
        field(
            settling_cfg::FS_AUTOCAL_EVERY_4TH_TIME,
            settling_cfg::FS_AUTOCAL,
        ) | field(settling_cfg::LOCK_TIME_75_30, settling_cfg::LOCK_TIME)
            | field(settling_cfg::FSREG_TIME_60, settling_cfg::FSREG_TIME),
    ),
    (
        Reg::FS_CFG,
        field(1, fs_cfg::LOCK_EN) | field(fs_cfg::FSD_BANDSELECT_410_480, fs_cfg::FSD_BANDSELECT),
    ),
    (Reg::PKT_CFG2, PKT_CFG2_NORMAL),
    (Reg::PKT_CFG1, PKT_CFG1_PACKET),
    (Reg::PKT_CFG0, PKT_CFG0_FIXED),
    (
        Reg::RFEND_CFG1,
        field(rfend_cfg1::RXOFF_MODE_IDLE, rfend_cfg1::RXOFF_MODE)
            | field(rfend_cfg1::RX_TIME_INFINITE, rfend_cfg1::RX_TIME)
            | field(0, rfend_cfg1::RX_TIME_QUAL),
    ),
    (
        Reg::RFEND_CFG0,
        field(0, rfend_cfg0::CAL_END_WAKE_UP_EN)
            | field(rfend_cfg0::TXOFF_MODE_IDLE, rfend_cfg0::TXOFF_MODE)
            | field(1, rfend_cfg0::TERM_ON_BAD_PACKET_EN)
            | field(0, rfend_cfg0::ANT_DIV_RX_TERM_CFG),
    ),
    (Reg::PA_CFG1, 0x3f),
    (Reg::PA_CFG0, 0x53),
    (Reg::PKT_LEN, 0xff),
    (Reg::IF_MIX_CFG, 0x1c),
    (Reg::FREQOFF_CFG, 0x22),
    (
        Reg::MDMCFG2,
        field(mdmcfg2::ASK_SHAPE_8, mdmcfg2::ASK_SHAPE)
            | field(mdmcfg2::SYMBOL_MAP_CFG_MODE_0, mdmcfg2::SYMBOL_MAP_CFG)
            | field(mdmcfg2::UPSAMPLER_P_8, mdmcfg2::UPSAMPLER_P)
            | field(0, mdmcfg2::CFM_DATA_EN),
    ),
    // MDMCFG0 a second time: AltOS replaces SmartRF's 0x05 with Viterbi
    // detection alone.
    (
        Reg::MDMCFG0,
        field(0, mdmcfg0::TRANSPARENT_MODE_EN)
            | field(0, mdmcfg0::TRANSPARENT_INTFACT)
            | field(0, mdmcfg0::DATA_FILTER_EN)
            | field(1, mdmcfg0::VITERBI_EN),
    ),
    (
        Reg::TOC_CFG,
        field(toc_cfg::TOC_LIMIT_2, toc_cfg::TOC_LIMIT)
            | field(
                toc_cfg::TOC_PRE_SYNC_BLOCKLEN_6_16,
                toc_cfg::TOC_PRE_SYNC_BLOCKLEN,
            )
            | field(
                toc_cfg::TOC_POST_SYNC_BLOCKLEN_2_32,
                toc_cfg::TOC_POST_SYNC_BLOCKLEN,
            ),
    ),
    // SmartRF's frequency; the configured one follows.
    (Reg::FREQ2, 0x6c),
    (Reg::FREQ1, 0xa3),
    (Reg::FREQ0, 0x33),
    (Reg::IF_ADC1, 0xee),
    (Reg::IF_ADC0, 0x10),
    (Reg::FS_DIG1, 0x07),
    (Reg::FS_DIG0, 0xaf),
    (Reg::FS_CAL1, 0x40),
    (Reg::FS_CAL0, 0x0e),
    (Reg::FS_DIVTWO, 0x03),
    (Reg::FS_DSM0, 0x33),
    (Reg::FS_DVC0, 0x17),
    (Reg::FS_PFD, 0x00),
    (Reg::FS_PRE, 0x6e),
    (Reg::FS_REG_DIV_CML, 0x1c),
    (Reg::FS_SPARE, 0xac),
    (Reg::FS_VCO0, 0xb5),
    (Reg::XOSC5, 0x0e),
    (Reg::XOSC1, 0x03),
];

/// PKT_CFG2 for every AltOS mode: no 802.15.4g framing, channel always
/// clear, normal packet format.
const PKT_CFG2_NORMAL: u8 = field(0, pkt_cfg2::FG_MODE_EN)
    | field(pkt_cfg2::CCA_MODE_ALWAYS_CLEAR, pkt_cfg2::CCA_MODE)
    | field(pkt_cfg2::PKT_FORMAT_NORMAL, pkt_cfg2::PKT_FORMAT);

/// PKT_CFG1 for packets: FEC, whitening, CRC-16 seeded with ones, RSSI and
/// LQI appended. `ao_cc1200.c:356-362`, `ao_cc1200_CC1200.h:73-79`.
const PKT_CFG1_PACKET: u8 = field(1, pkt_cfg1::FEC_EN)
    | field(1, pkt_cfg1::WHITE_DATA)
    | field(0, pkt_cfg1::PN9_SWAP_EN)
    | field(pkt_cfg1::ADDR_CHECK_CFG_NONE, pkt_cfg1::ADDR_CHECK_CFG)
    | field(pkt_cfg1::CRC_CFG_CRC16_INIT_ONES, pkt_cfg1::CRC_CFG)
    | field(1, pkt_cfg1::APPEND_STATUS);

/// PKT_CFG1 for the RDF tone and the CW test: raw bits, nothing added.
/// `ao_cc1200.c:451-457` and `:552-555`.
const PKT_CFG1_RAW: u8 = field(0, pkt_cfg1::FEC_EN)
    | field(0, pkt_cfg1::WHITE_DATA)
    | field(0, pkt_cfg1::PN9_SWAP_EN)
    | field(pkt_cfg1::ADDR_CHECK_CFG_NONE, pkt_cfg1::ADDR_CHECK_CFG)
    | field(pkt_cfg1::CRC_CFG_DISABLED, pkt_cfg1::CRC_CFG)
    | field(0, pkt_cfg1::APPEND_STATUS);

/// PKT_CFG0, fixed and infinite length, `ao_cc1200.c:560-568`.
const PKT_CFG0_FIXED: u8 = field(pkt_cfg0::LENGTH_CONFIG_FIXED, pkt_cfg0::LENGTH_CONFIG)
    | field(0, pkt_cfg0::PKG_BIT_LEN)
    | field(0, pkt_cfg0::UART_MODE_EN)
    | field(0, pkt_cfg0::UART_SWAP_EN);
const PKT_CFG0_INFINITE: u8 = field(pkt_cfg0::LENGTH_CONFIG_INFINITE, pkt_cfg0::LENGTH_CONFIG)
    | field(0, pkt_cfg0::PKG_BIT_LEN)
    | field(0, pkt_cfg0::UART_MODE_EN)
    | field(0, pkt_cfg0::UART_SWAP_EN);

/// MODCFG_DEV_E for 2-GFSK with deviation exponent `dev_e`.
const fn modcfg_dev_e(dev_e: u8) -> u8 {
    field(modcfg_dev_e::MODEM_MODE_NORMAL, modcfg_dev_e::MODEM_MODE)
        | field(modcfg_dev_e::MOD_FORMAT_2_GFSK, modcfg_dev_e::MOD_FORMAT)
        | field(dev_e, modcfg_dev_e::DEV_E)
}

/// SYMBOL_RATE2: the exponent and bits 19:16 of the mantissa.
const fn symbol_rate2(e: u8, m: u32) -> u8 {
    field(e, symbol_rate2::DATARATE_E)
        | field(
            ((m >> 16) & symbol_rate2::DATARATE_M_19_16_MASK) as u8,
            symbol_rate2::DATARATE_M_19_16,
        )
}

/// MDMCFG2 for 2-GFSK with upsampling factor `upsampler_p`.
const fn mdmcfg2(upsampler_p: u8) -> u8 {
    field(mdmcfg2::ASK_SHAPE_8, mdmcfg2::ASK_SHAPE)
        | field(mdmcfg2::SYMBOL_MAP_CFG_MODE_0, mdmcfg2::SYMBOL_MAP_CFG)
        | field(upsampler_p, mdmcfg2::UPSAMPLER_P)
        | field(0, mdmcfg2::CFM_DATA_EN)
}

/// Packet symbol rate mantissa for a 40 MHz crystal, `ao_cc1200.c:313`:
/// (2^20 + M) * 2^E / 2^39 * 40 MHz is 38400, 9600 and 2400 symbols/s for
/// E = 8, 6 and 4 (`:314-316`).
const PACKET_SYMBOL_RATE_M: u32 = 1_013_008;

/// AltOS's `packet_setup`, `ao_cc1200.c:349-365`.
pub const PACKET_SETUP: [(Reg, u8); 5] = [
    (
        Reg::SYMBOL_RATE1,
        ((PACKET_SYMBOL_RATE_M >> 8) & 0xff) as u8,
    ),
    (Reg::SYMBOL_RATE0, (PACKET_SYMBOL_RATE_M & 0xff) as u8),
    (Reg::PKT_CFG2, PKT_CFG2_NORMAL),
    (Reg::PKT_CFG1, PKT_CFG1_PACKET),
    (
        Reg::PREAMBLE_CFG1,
        field(
            preamble_cfg1::NUM_PREAMBLE_4_BYTES,
            preamble_cfg1::NUM_PREAMBLE,
        ) | field(
            preamble_cfg1::PREAMBLE_WORD_AA,
            preamble_cfg1::PREAMBLE_WORD,
        ),
    ),
];

/// 38400 baud: 20.5 kHz deviation (M 13, E 3), CHAN_BW decimation 12 and
/// 16, upsampler 8. `packet_setup_384`, `ao_cc1200.c:367-380`, with the
/// deviation and bandwidth from `:269-270` and `:327-328`.
pub const PACKET_SETUP_38400: [(Reg, u8); 5] = [
    (Reg::DEVIATION_M, 13),
    (Reg::MODCFG_DEV_E, modcfg_dev_e(3)),
    (Reg::SYMBOL_RATE2, symbol_rate2(8, PACKET_SYMBOL_RATE_M)),
    (
        Reg::CHAN_BW,
        field(chan_bw::ADC_CIC_DECFACT_12, chan_bw::ADC_CIC_DECFACT)
            | field(16, chan_bw::BB_CIC_DECFACT),
    ),
    (Reg::MDMCFG2, mdmcfg2(mdmcfg2::UPSAMPLER_P_8)),
];

/// 9600 baud: 5.13 kHz deviation (M 13, E 1), upsampler 32.
/// `packet_setup_96`, `ao_cc1200.c:382-394`; CHAN_BW follows by part.
pub const PACKET_SETUP_9600: [(Reg, u8); 4] = [
    (Reg::DEVIATION_M, 13),
    (Reg::MODCFG_DEV_E, modcfg_dev_e(1)),
    (Reg::SYMBOL_RATE2, symbol_rate2(6, PACKET_SYMBOL_RATE_M)),
    (Reg::MDMCFG2, mdmcfg2(mdmcfg2::UPSAMPLER_P_32)),
];

/// 2400 baud: 1.5 kHz deviation (M 79, E 0), upsampler 64.
/// `packet_setup_24`, `ao_cc1200.c:396-408`; CHAN_BW follows by part.
pub const PACKET_SETUP_2400: [(Reg, u8); 4] = [
    (Reg::DEVIATION_M, 79),
    (Reg::MODCFG_DEV_E, modcfg_dev_e(0)),
    (Reg::SYMBOL_RATE2, symbol_rate2(4, PACKET_SYMBOL_RATE_M)),
    (Reg::MDMCFG2, mdmcfg2(mdmcfg2::UPSAMPLER_P_64)),
];

/// CHAN_BW for 9600 and 2400 baud by part, `ao_cc1200.c:335-347` and
/// `:621-633`.
pub const fn chan_bw(rate: Rate, part: PartNumber) -> Option<u8> {
    let decfact_48 = field(chan_bw::ADC_CIC_DECFACT_48, chan_bw::ADC_CIC_DECFACT);
    match (rate, part) {
        (Rate::Baud38400, _) => None,
        (Rate::Baud9600, PartNumber::Cc1200) => {
            Some(decfact_48 | field(16, chan_bw::BB_CIC_DECFACT))
        }
        (Rate::Baud2400, PartNumber::Cc1200) => {
            Some(decfact_48 | field(44, chan_bw::BB_CIC_DECFACT))
        }
        (_, PartNumber::Cc1201) => Some(decfact_48 | field(8, chan_bw::BB_CIC_DECFACT)),
    }
}

/// RDF tone symbol rate: (2^20 + 669411) * 2^4 / 2^39 * 40 MHz is 2000
/// symbols/s, so 0x55 bytes make a 1 kHz tone. `ao_cc1200.c:422-435`.
const RDF_SYMBOL_RATE_M: u32 = 669_411;
const RDF_SYMBOL_RATE_E: u8 = 4;

/// The RDF tone, `rdf_setup`, `ao_cc1200.c:438-466`: 3 kHz deviation
/// (`:410-420`), 2000 symbols/s, no preamble, no FEC, whitening or CRC.
///
/// MDMCFG2: AltOS writes `12 << UPSAMPLER_P` into a three-bit field. The
/// byte is 0x18, which the chip reads as UPSAMPLER_P = 4 (x16) and
/// SYMBOL_MAP_CFG = 1. Ported as the byte AltOS sends, the one its RDF
/// tone has been flying with.
pub const RDF_SETUP: [(Reg, u8); 9] = [
    (Reg::DEVIATION_M, 157),
    (Reg::MODCFG_DEV_E, modcfg_dev_e(0)),
    (
        Reg::SYMBOL_RATE2,
        symbol_rate2(RDF_SYMBOL_RATE_E, RDF_SYMBOL_RATE_M),
    ),
    (Reg::SYMBOL_RATE1, ((RDF_SYMBOL_RATE_M >> 8) & 0xff) as u8),
    (Reg::SYMBOL_RATE0, (RDF_SYMBOL_RATE_M & 0xff) as u8),
    (Reg::PKT_CFG2, PKT_CFG2_NORMAL),
    (Reg::PKT_CFG1, PKT_CFG1_RAW),
    (
        Reg::PREAMBLE_CFG1,
        field(
            preamble_cfg1::NUM_PREAMBLE_NONE,
            preamble_cfg1::NUM_PREAMBLE,
        ) | field(
            preamble_cfg1::PREAMBLE_WORD_AA,
            preamble_cfg1::PREAMBLE_WORD,
        ),
    ),
    (
        Reg::MDMCFG2,
        field(0, mdmcfg2::ASK_SHAPE)
            | field(0, mdmcfg2::SYMBOL_MAP_CFG)
            | (12 << mdmcfg2::UPSAMPLER_P)
            | field(0, mdmcfg2::CFM_DATA_EN),
    ),
];

/// The byte the RDF tone is made of, `ao_cc1200.c:210`.
pub const RDF_VALUE: u8 = 0x55;

/// APRS's symbol rate, which the CW test borrows: 9600 symbols/s,
/// `ao_cc1200.c:493-494`.
const APRS_SYMBOL_RATE_M: u32 = 1_013_008;
const APRS_SYMBOL_RATE_E: u8 = 6;

/// The CW test, `test_setup`, `ao_cc1200.c:541-558`: zero deviation and a
/// 4-byte preamble with an empty FIFO, so the chip sends an unmodulated
/// carrier for as long as TX lasts (SWRU346B section 8.1: with the TX FIFO
/// empty the modulator keeps sending preamble).
pub const TEST_SETUP: [(Reg, u8); 8] = [
    (Reg::DEVIATION_M, 0),
    (Reg::MODCFG_DEV_E, modcfg_dev_e(0)),
    (
        Reg::SYMBOL_RATE2,
        symbol_rate2(APRS_SYMBOL_RATE_E, APRS_SYMBOL_RATE_M),
    ),
    (Reg::SYMBOL_RATE1, ((APRS_SYMBOL_RATE_M >> 8) & 0xff) as u8),
    (Reg::SYMBOL_RATE0, (APRS_SYMBOL_RATE_M & 0xff) as u8),
    (
        Reg::PKT_CFG2,
        field(pkt_cfg2::CCA_MODE_ALWAYS_CLEAR, pkt_cfg2::CCA_MODE)
            | field(pkt_cfg2::PKT_FORMAT_NORMAL, pkt_cfg2::PKT_FORMAT),
    ),
    (
        Reg::PKT_CFG1,
        field(0, pkt_cfg1::WHITE_DATA)
            | field(pkt_cfg1::ADDR_CHECK_CFG_NONE, pkt_cfg1::ADDR_CHECK_CFG)
            | field(pkt_cfg1::CRC_CFG_DISABLED, pkt_cfg1::CRC_CFG)
            | field(0, pkt_cfg1::APPEND_STATUS),
    ),
    (
        Reg::PREAMBLE_CFG1,
        field(
            preamble_cfg1::NUM_PREAMBLE_4_BYTES,
            preamble_cfg1::NUM_PREAMBLE,
        ) | field(
            preamble_cfg1::PREAMBLE_WORD_AA,
            preamble_cfg1::PREAMBLE_WORD,
        ),
    ),
];

/// The register set an operation needs. AltOS keeps a mode word and
/// rewrites only what a change of mode needs (`ao_cc1200.c:570-662`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Mode {
    /// 32-byte AltOS packets, transmit and receive.
    Packet,
    /// The RDF tone, `len` bytes of 0x55 (4 ms each).
    Rdf { len: u8 },
    /// The CW test carrier.
    Test,
}

/// AltOS's mode bits, `ao_cc1200.c:572-588`.
pub mod mode_bits {
    pub const PACKET: u16 = 1;
    pub const TX_BUF: u16 = 4;
    pub const FINISH: u16 = 8;
    pub const RDF: u16 = 32;
    pub const TEST: u16 = 128;
    pub const INFINITE: u16 = 256;
    pub const FIXED: u16 = 512;
    /// `AO_RADIO_MODE_PACKET_TX` and `_RX` are the same bits.
    pub const PACKET_TX: u16 = PACKET | FIXED | FINISH;
    pub const RDF_MODE: u16 = RDF | FIXED | FINISH;
    pub const TEST_MODE: u16 = TEST | INFINITE | TX_BUF;
}

impl Mode {
    pub const fn bits(self) -> u16 {
        match self {
            Mode::Packet => mode_bits::PACKET_TX,
            Mode::Rdf { .. } => mode_bits::RDF_MODE,
            Mode::Test => mode_bits::TEST_MODE,
        }
    }

    /// PKT_LEN for the mode: AltOS's `ao_radio_get(len)` argument, 32 for
    /// packets (`ao_cc1200.c:907`, `:1025`), the tone length for RDF, 0xff
    /// for the test (`:854`).
    pub const fn pkt_len(self) -> u8 {
        match self {
            Mode::Packet => PACKET_LEN,
            Mode::Rdf { len } => len,
            Mode::Test => 0xff,
        }
    }
}

/// An AltOS telemetry packet's length.
pub const PACKET_LEN: u8 = 32;

/// A short list of register writes, in the order they go out.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Writes<const N: usize> {
    items: [(Reg, u8); N],
    len: usize,
    overflow: bool,
}

impl<const N: usize> Writes<N> {
    pub const fn new() -> Self {
        Writes {
            items: [(Reg::Normal(0), 0); N],
            len: 0,
            overflow: false,
        }
    }

    fn push(&mut self, reg: Reg, value: u8) {
        match self.items.get_mut(self.len) {
            Some(slot) => {
                *slot = (reg, value);
                self.len += 1;
            }
            None => self.overflow = true,
        }
    }

    fn extend(&mut self, writes: &[(Reg, u8)]) {
        for &(reg, value) in writes {
            self.push(reg, value);
        }
    }

    pub fn as_slice(&self) -> &[(Reg, u8)] {
        self.items.get(..self.len).unwrap_or(&[])
    }

    /// Whether a write was dropped for lack of room. Every list built here
    /// is sized so that it never is; the tests hold every case to that.
    pub const fn overflowed(&self) -> bool {
        self.overflow
    }
}

impl<const N: usize> Default for Writes<N> {
    fn default() -> Self {
        Self::new()
    }
}

/// The writes that take the chip from AltOS mode `from` (bits) to `to`:
/// AltOS's `ao_radio_set_mode`, `ao_cc1200.c:604-662`, which writes only
/// the register groups whose mode bits are newly set, in its fixed order.
/// The length goes first, as `ao_radio_get` sets it before the mode
/// (`:736`); `from_len` is the PKT_LEN last written.
pub fn mode_writes(from: u16, from_len: u8, to: Mode, rate: Rate, part: PartNumber) -> Writes<24> {
    let mut w = Writes::new();
    if to.pkt_len() != from_len {
        w.push(Reg::PKT_LEN, to.pkt_len());
    }
    let new = to.bits();
    if new == from {
        return w;
    }
    let changes = new & !from;
    if changes & mode_bits::PACKET != 0 {
        w.extend(&PACKET_SETUP);
        match rate {
            Rate::Baud38400 => w.extend(&PACKET_SETUP_38400),
            Rate::Baud9600 => w.extend(&PACKET_SETUP_9600),
            Rate::Baud2400 => w.extend(&PACKET_SETUP_2400),
        }
        if let Some(bw) = chan_bw(rate, part) {
            w.push(Reg::CHAN_BW, bw);
        }
    }
    if changes & mode_bits::TX_BUF != 0 {
        w.push(Reg::IOCFG2, iocfg::GPIO_CFG_TXFIFO_THR);
    }
    if changes & mode_bits::FINISH != 0 {
        w.push(Reg::IOCFG2, iocfg::GPIO_CFG_PKT_SYNC_RXTX);
    }
    if changes & mode_bits::RDF != 0 {
        w.extend(&RDF_SETUP);
    }
    if changes & mode_bits::TEST != 0 {
        w.extend(&TEST_SETUP);
    }
    if changes & mode_bits::INFINITE != 0 {
        w.push(Reg::PKT_CFG0, PKT_CFG0_INFINITE);
    }
    if changes & mode_bits::FIXED != 0 {
        w.push(Reg::PKT_CFG0, PKT_CFG0_FIXED);
    }
    w
}

/// Everything configure writes after SRES, in order: AltOS's base table
/// (`ao_radio_setup`, `ao_cc1200.c:680`), then what its first
/// `ao_radio_get` writes - FREQ2..FREQ0 from the frequency word (`:714-716`),
/// PA_CFG1 for the power (`:731-734`, written here even at full power so
/// that it is explicit) and PKT_LEN (`:697`) - and the packet mode from no
/// mode at all (`:604-662`). Returns `None` for a frequency the band or
/// FREQ cannot hold.
pub fn configure_writes(config: &RadioConfig, part: PartNumber) -> Option<Writes<96>> {
    let word = config.freq_word()?;
    let (band, _) = config.band()?;
    let mut w = Writes::new();
    w.extend(&RADIO_SETUP);
    // RADIO_SETUP selects AltOS's 410-480 MHz band; another band replaces it.
    if band != fs_cfg::FSD_BANDSELECT_410_480 {
        w.push(Reg::FS_CFG, field(1, fs_cfg::LOCK_EN) | field(band, fs_cfg::FSD_BANDSELECT));
    }
    w.push(Reg::FREQ2, (word >> 16) as u8);
    w.push(Reg::FREQ1, (word >> 8) as u8);
    w.push(Reg::FREQ0, word as u8);
    w.push(Reg::PA_CFG1, config.power.pa_cfg1());
    let mode = mode_writes(0, 0xff, Mode::Packet, config.rate, part);
    w.extend(mode.as_slice());
    if mode.overflowed() {
        w.overflow = true;
    }
    Some(w)
}

/// Normal-space addresses the image covers: 0x00 to 0x2E.
pub const NORMAL_SPAN: usize = 0x2F;
/// Extended-space addresses the image covers: 0x00 to 0x39, the retained
/// configuration registers (SWRU346B table 5).
pub const EXTENDED_SPAN: usize = 0x3A;

/// The value the chip should hold in every register the driver wrote:
/// what the readback after configure and after every wake compares
/// against. Only retained registers ([`Reg::retained`]) are tracked, which
/// covers everything AltOS writes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Image {
    normal: [u8; NORMAL_SPAN],
    extended: [u8; EXTENDED_SPAN],
    normal_set: u64,
    extended_set: u64,
}

/// The bits of `reg` a readback compares. Every register AltOS writes is
/// read/write except for unused bits, which read 0 and which AltOS writes
/// as 0, and XOSC1 bit 0, XOSC_STABLE, a read-only flag that is 1 once the
/// crystal has settled (SWRU346B register descriptions). AltOS writes
/// XOSC1 as 0x03, so that bit is left out rather than trusted.
pub const fn readback_mask(reg: Reg) -> u8 {
    match reg {
        Reg::XOSC1 => 0xFE,
        _ => 0xFF,
    }
}

/// A register that read back different from what was written.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Mismatch {
    pub reg: Reg,
    pub expected: u8,
    pub found: u8,
}

impl Image {
    pub const EMPTY: Image = Image {
        normal: [0; NORMAL_SPAN],
        extended: [0; EXTENDED_SPAN],
        normal_set: 0,
        extended_set: 0,
    };

    /// Record a write. Returns false, recording nothing, for a register
    /// the image does not track.
    pub fn set(&mut self, reg: Reg, value: u8) -> bool {
        match reg {
            Reg::Normal(a) => match self.normal.get_mut(usize::from(a)) {
                Some(slot) => {
                    *slot = value;
                    self.normal_set |= 1 << a;
                    true
                }
                None => false,
            },
            Reg::Extended(a) => match self.extended.get_mut(usize::from(a)) {
                Some(slot) => {
                    *slot = value;
                    self.extended_set |= 1 << a;
                    true
                }
                None => false,
            },
        }
    }

    /// The value written to `reg`, if any.
    pub fn get(&self, reg: Reg) -> Option<u8> {
        match reg {
            Reg::Normal(a) if usize::from(a) < NORMAL_SPAN && self.normal_set & (1 << a) != 0 => {
                self.normal.get(usize::from(a)).copied()
            }
            Reg::Extended(a)
                if usize::from(a) < EXTENDED_SPAN && self.extended_set & (1 << a) != 0 =>
            {
                self.extended.get(usize::from(a)).copied()
            }
            _ => None,
        }
    }

    /// How many registers the image holds.
    pub fn len(&self) -> u32 {
        self.normal_set.count_ones() + self.extended_set.count_ones()
    }

    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    /// Compare a burst read of normal addresses 0x00 to 0x2E and extended
    /// addresses 0x00 to 0x39 with the image: the first register that
    /// differs, normal space first, each space in address order. A read
    /// shorter than the span counts its missing registers as mismatches
    /// reading 0.
    pub fn first_mismatch(&self, normal: &[u8], extended: &[u8]) -> Option<Mismatch> {
        if normal.len() < NORMAL_SPAN || extended.len() < EXTENDED_SPAN {
            let mut n = [0u8; NORMAL_SPAN];
            let mut e = [0u8; EXTENDED_SPAN];
            for (d, s) in n.iter_mut().zip(normal) {
                *d = *s;
            }
            for (d, s) in e.iter_mut().zip(extended) {
                *d = *s;
            }
            return self.compare(&n, &e);
        }
        self.compare(normal, extended)
    }

    fn compare(&self, normal: &[u8], extended: &[u8]) -> Option<Mismatch> {
        for (a, (&expected, &found)) in self.normal.iter().zip(normal.iter()).enumerate() {
            let reg = Reg::Normal(a as u8);
            if self.normal_set & (1 << a) != 0 && (expected ^ found) & readback_mask(reg) != 0 {
                return Some(Mismatch {
                    reg,
                    expected,
                    found,
                });
            }
        }
        for (a, (&expected, &found)) in self.extended.iter().zip(extended.iter()).enumerate() {
            let reg = Reg::Extended(a as u8);
            if self.extended_set & (1 << a) != 0 && (expected ^ found) & readback_mask(reg) != 0 {
                return Some(Mismatch {
                    reg,
                    expected,
                    found,
                });
            }
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_write_lands_in_a_retained_register_the_image_tracks() {
        let all = [
            &RADIO_SETUP[..],
            &PACKET_SETUP[..],
            &PACKET_SETUP_38400[..],
            &PACKET_SETUP_9600[..],
            &PACKET_SETUP_2400[..],
            &RDF_SETUP[..],
            &TEST_SETUP[..],
        ];
        let mut image = Image::EMPTY;
        for table in all {
            for &(reg, value) in table {
                assert!(reg.retained(), "{reg:?}");
                assert!(image.set(reg, value), "{reg:?}");
            }
        }
        assert!(image.set(Reg::FREQ0, 1));
        assert!(!image.set(Reg::MARC_STATUS1, 1));
        assert!(!image.set(Reg::Normal(0x2F), 1));
    }

    #[test]
    fn no_write_list_overflows() {
        let modes = [
            Mode::Packet,
            Mode::Rdf { len: 125 },
            Mode::Rdf { len: 1 },
            Mode::Test,
        ];
        let froms = [
            0,
            mode_bits::PACKET_TX,
            mode_bits::RDF_MODE,
            mode_bits::TEST_MODE,
        ];
        for rate in [Rate::Baud38400, Rate::Baud9600, Rate::Baud2400] {
            for part in [PartNumber::Cc1200, PartNumber::Cc1201] {
                for &from in &froms {
                    for &to in &modes {
                        assert!(!mode_writes(from, 0, to, rate, part).overflowed());
                    }
                }
                let config = RadioConfig {
                    rate,
                    ..RadioConfig::DEFAULT
                };
                let w = configure_writes(&config, part).unwrap();
                assert!(!w.overflowed());
            }
        }
    }

    #[test]
    fn the_same_mode_writes_nothing_but_a_new_length() {
        let w = mode_writes(
            mode_bits::PACKET_TX,
            32,
            Mode::Packet,
            Rate::Baud38400,
            PartNumber::Cc1200,
        );
        assert!(w.as_slice().is_empty());
        let w = mode_writes(
            mode_bits::RDF_MODE,
            125,
            Mode::Rdf { len: 50 },
            Rate::Baud38400,
            PartNumber::Cc1200,
        );
        assert_eq!(w.as_slice(), &[(Reg::PKT_LEN, 50)]);
    }

    #[test]
    fn the_image_reports_the_first_difference() {
        let mut image = Image::EMPTY;
        image.set(Reg::IOCFG2, 6);
        image.set(Reg::PKT_LEN, 32);
        image.set(Reg::FREQ2, 0x56);
        let mut normal = [0u8; NORMAL_SPAN];
        let mut extended = [0u8; EXTENDED_SPAN];
        normal[0x01] = 6;
        normal[0x2E] = 32;
        extended[0x0C] = 0x56;
        // Untracked registers may hold anything.
        normal[0x00] = 0x99;
        extended[0x39] = 0x99;
        assert_eq!(image.first_mismatch(&normal, &extended), None);
        // A short read is a mismatch for what it lacks.
        assert_eq!(
            image.first_mismatch(&normal[..0x2E], &extended),
            Some(Mismatch {
                reg: Reg::PKT_LEN,
                expected: 32,
                found: 0
            })
        );
        extended[0x0C] = 0x57;
        normal[0x2E] = 33;
        assert_eq!(
            image.first_mismatch(&normal, &extended),
            Some(Mismatch {
                reg: Reg::PKT_LEN,
                expected: 32,
                found: 33
            })
        );
        normal[0x2E] = 32;
        assert_eq!(
            image.first_mismatch(&normal, &extended),
            Some(Mismatch {
                reg: Reg::FREQ2,
                expected: 0x56,
                found: 0x57
            })
        );
        assert_eq!(image.len(), 3);
        assert_eq!(image.get(Reg::FREQ2), Some(0x56));
        assert_eq!(image.get(Reg::FREQ1), None);
    }

    #[test]
    fn xosc_stable_is_not_compared() {
        let mut image = Image::EMPTY;
        image.set(Reg::XOSC1, 0x03);
        let normal = [0u8; NORMAL_SPAN];
        let mut extended = [0u8; EXTENDED_SPAN];
        // The crystal still settling: XOSC_STABLE reads 0.
        extended[0x36] = 0x02;
        assert_eq!(image.first_mismatch(&normal, &extended), None);
        // A written bit lost is still caught.
        extended[0x36] = 0x01;
        assert_eq!(
            image.first_mismatch(&normal, &extended),
            Some(Mismatch {
                reg: Reg::XOSC1,
                expected: 0x03,
                found: 0x01
            })
        );
        assert_eq!(readback_mask(Reg::XOSC5), 0xFF);
    }

    #[test]
    fn config_validation_bounds_the_band_and_the_word() {
        assert_eq!(RadioConfig::DEFAULT.freq_word(), Some(5_695_717));
        let low = RadioConfig {
            freq_khz: 409_999,
            ..RadioConfig::DEFAULT
        };
        assert_eq!(low.freq_word(), None);
        let high = RadioConfig {
            freq_khz: 480_001,
            ..RadioConfig::DEFAULT
        };
        assert_eq!(high.freq_word(), None);
        let zero = RadioConfig {
            cal: 0,
            ..RadioConfig::DEFAULT
        };
        assert_eq!(zero.freq_word(), None);
        let huge = RadioConfig {
            cal: 0x0400_0000,
            ..RadioConfig::DEFAULT
        };
        assert_eq!(huge.freq_word(), None);
    }

    #[test]
    fn the_2m_band_uses_divider_24_and_the_same_calibration() {
        let aprs = RadioConfig {
            freq_khz: 144_390,
            ..RadioConfig::DEFAULT
        };
        let (band, scale) = aprs.band().unwrap();
        assert_eq!((band, scale), (0b1011, 3));
        // The word for 433.170 MHz at divider 8: 5695717 * 433170 / 434550.
        assert_eq!(aprs.freq_word(), Some(5_677_629));
        let w = configure_writes(&aprs, PartNumber::Cc1200).unwrap();
        assert!(!w.overflowed());
        let last = w.as_slice().iter().rev().find(|(r, _)| *r == Reg::FS_CFG);
        // The last FS_CFG write wins: the lock detector and band 1011.
        assert_eq!(last.map(|&(_, v)| v), Some(0x1b));
        // 70 cm keeps AltOS's single FS_CFG write.
        let w = configure_writes(&RadioConfig::DEFAULT, PartNumber::Cc1200).unwrap();
        assert_eq!(w.as_slice().iter().filter(|(r, _)| *r == Reg::FS_CFG).count(), 1);
        for (khz, ok) in [(136_699, false), (136_700, true), (160_000, true), (160_001, false), (300_000, false)] {
            let c = RadioConfig {
                freq_khz: khz,
                ..RadioConfig::DEFAULT
            };
            assert_eq!(c.freq_word().is_some(), ok, "{khz}");
        }
    }

    #[test]
    fn power_and_rate_take_the_config_key_ranges() {
        assert_eq!(Power::from_pa_cfg1(0x3f), Some(Power::FULL));
        assert_eq!(Power::from_pa_cfg1(0x32), Some(Power::TEN_MW));
        assert_eq!(Power::from_pa_cfg1(0x03).map(Power::pa_cfg1), Some(0x03));
        assert_eq!(Power::from_pa_cfg1(0x02), None);
        assert_eq!(Power::from_pa_cfg1(0x40), None);
        assert_eq!(Rate::from_altos(0), Some(Rate::Baud38400));
        assert_eq!(Rate::from_altos(1), Some(Rate::Baud9600));
        assert_eq!(Rate::from_altos(2), Some(Rate::Baud2400));
        assert_eq!(Rate::from_altos(3), None);
        assert_eq!(PartNumber::from_register(0x20), Some(PartNumber::Cc1200));
        assert_eq!(PartNumber::from_register(0x21), Some(PartNumber::Cc1201));
        assert_eq!(PartNumber::from_register(0x00), None);
        assert_eq!(PartNumber::from_register(0xFF), None);
    }
}
