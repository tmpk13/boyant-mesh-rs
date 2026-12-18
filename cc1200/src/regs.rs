// Ported from AltOS 1.9.22 src/drivers/ao_cc1200.h, Copyright (C) 2012
// Keith Packard <keithp@keithp.com>; GPL-2.0-or-later.

//! The CC1200's register map: addresses in the normal and the extended
//! space, the command strobes, the SPI header bits, the chip status byte and
//! the register fields AltOS's configuration is built from.
//!
//! Names follow AltOS's `ao_cc1200.h` without its `CC1200_` prefix, so a
//! line of AltOS reads across. Field constants are bit positions (the shift)
//! and field values, as in AltOS: a register value is
//! `(VALUE << FIELD) | ...`. Every constant cites the AltOS line it comes
//! from; TI's CC120x user's guide (SWRU346B) is the authority for what each
//! field means.

/// SPI header bit 7: read (1) or write (0). `ao_cc1200.h:22`.
pub const HEADER_READ: u8 = 1 << 7;
/// SPI header bit 6: burst access. `ao_cc1200.h:23`.
pub const HEADER_BURST: u8 = 1 << 6;
/// The normal-space address that prefixes an extended-space access.
/// `ao_cc1200.h:410`.
pub const EXTENDED_PREFIX: u8 = 0x2F;
/// The FIFO address: a write goes to the TX FIFO, a read comes from the RX
/// FIFO. `ao_cc1200.h:429`.
pub const FIFO: u8 = 0x3F;
/// Each FIFO holds 128 bytes. `ao_cc1200.h:431`.
pub const FIFO_SIZE: usize = 128;

/// A register: an address in the normal space (0x00 to 0x2E, one header
/// byte) or in the extended space (0x00 to 0xFF, behind the 0x2F prefix).
/// AltOS marks extended addresses with bit 15 (`ao_cc1200.h:435`); here
/// the space is part of the type.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Reg {
    Normal(u8),
    Extended(u8),
}

/// Every register AltOS names, normal space then extended space
/// (`ao_cc1200.h:26-408` and `:439-652`).
impl Reg {
    pub const IOCFG3: Reg = Reg::Normal(0x00);
    pub const IOCFG2: Reg = Reg::Normal(0x01);
    pub const IOCFG1: Reg = Reg::Normal(0x02);
    pub const IOCFG0: Reg = Reg::Normal(0x03);
    pub const SYNC3: Reg = Reg::Normal(0x04);
    pub const SYNC2: Reg = Reg::Normal(0x05);
    pub const SYNC1: Reg = Reg::Normal(0x06);
    pub const SYNC0: Reg = Reg::Normal(0x07);
    pub const SYNC_CFG1: Reg = Reg::Normal(0x08);
    pub const SYNC_CFG0: Reg = Reg::Normal(0x09);
    pub const DEVIATION_M: Reg = Reg::Normal(0x0A);
    pub const MODCFG_DEV_E: Reg = Reg::Normal(0x0B);
    pub const DCFILT_CFG: Reg = Reg::Normal(0x0C);
    pub const PREAMBLE_CFG1: Reg = Reg::Normal(0x0D);
    pub const PREAMBLE_CFG0: Reg = Reg::Normal(0x0E);
    pub const IQIC: Reg = Reg::Normal(0x0F);
    pub const CHAN_BW: Reg = Reg::Normal(0x10);
    pub const MDMCFG1: Reg = Reg::Normal(0x11);
    pub const MDMCFG0: Reg = Reg::Normal(0x12);
    pub const SYMBOL_RATE2: Reg = Reg::Normal(0x13);
    pub const SYMBOL_RATE1: Reg = Reg::Normal(0x14);
    pub const SYMBOL_RATE0: Reg = Reg::Normal(0x15);
    pub const AGC_REF: Reg = Reg::Normal(0x16);
    pub const AGC_CS_THR: Reg = Reg::Normal(0x17);
    pub const AGC_GAIN_ADJUST: Reg = Reg::Normal(0x18);
    pub const AGC_CFG3: Reg = Reg::Normal(0x19);
    pub const AGC_CFG2: Reg = Reg::Normal(0x1A);
    pub const AGC_CFG1: Reg = Reg::Normal(0x1B);
    pub const AGC_CFG0: Reg = Reg::Normal(0x1C);
    pub const FIFO_CFG: Reg = Reg::Normal(0x1D);
    pub const DEV_ADDR: Reg = Reg::Normal(0x1E);
    pub const SETTLING_CFG: Reg = Reg::Normal(0x1F);
    pub const FS_CFG: Reg = Reg::Normal(0x20);
    pub const WOR_CFG1: Reg = Reg::Normal(0x21);
    pub const WOR_CFG0: Reg = Reg::Normal(0x22);
    pub const WOR_EVENT0_MSB: Reg = Reg::Normal(0x23);
    pub const WOR_EVENT0_LSB: Reg = Reg::Normal(0x24);
    pub const RXDCM_TIME: Reg = Reg::Normal(0x25);
    pub const PKT_CFG2: Reg = Reg::Normal(0x26);
    pub const PKT_CFG1: Reg = Reg::Normal(0x27);
    pub const PKT_CFG0: Reg = Reg::Normal(0x28);
    pub const RFEND_CFG1: Reg = Reg::Normal(0x29);
    pub const RFEND_CFG0: Reg = Reg::Normal(0x2A);
    pub const PA_CFG1: Reg = Reg::Normal(0x2B);
    pub const PA_CFG0: Reg = Reg::Normal(0x2C);
    pub const ASK_CFG: Reg = Reg::Normal(0x2D);
    pub const PKT_LEN: Reg = Reg::Normal(0x2E);

    pub const IF_MIX_CFG: Reg = Reg::Extended(0x00);
    pub const FREQOFF_CFG: Reg = Reg::Extended(0x01);
    pub const TOC_CFG: Reg = Reg::Extended(0x02);
    pub const MARC_SPARE: Reg = Reg::Extended(0x03);
    pub const ECG_CFG: Reg = Reg::Extended(0x04);
    pub const MDMCFG2: Reg = Reg::Extended(0x05);
    pub const EXT_CTRL: Reg = Reg::Extended(0x06);
    pub const RCCAL_FINE: Reg = Reg::Extended(0x07);
    pub const RCCAL_COARSE: Reg = Reg::Extended(0x08);
    pub const RCCAL_OFFSET: Reg = Reg::Extended(0x09);
    pub const FREQOFF1: Reg = Reg::Extended(0x0A);
    pub const FREQOFF0: Reg = Reg::Extended(0x0B);
    pub const FREQ2: Reg = Reg::Extended(0x0C);
    pub const FREQ1: Reg = Reg::Extended(0x0D);
    pub const FREQ0: Reg = Reg::Extended(0x0E);
    pub const IF_ADC2: Reg = Reg::Extended(0x0F);
    pub const IF_ADC1: Reg = Reg::Extended(0x10);
    pub const IF_ADC0: Reg = Reg::Extended(0x11);
    pub const FS_DIG1: Reg = Reg::Extended(0x12);
    pub const FS_DIG0: Reg = Reg::Extended(0x13);
    pub const FS_CAL3: Reg = Reg::Extended(0x14);
    pub const FS_CAL2: Reg = Reg::Extended(0x15);
    pub const FS_CAL1: Reg = Reg::Extended(0x16);
    pub const FS_CAL0: Reg = Reg::Extended(0x17);
    pub const FS_CHP: Reg = Reg::Extended(0x18);
    pub const FS_DIVTWO: Reg = Reg::Extended(0x19);
    pub const FS_DSM1: Reg = Reg::Extended(0x1A);
    pub const FS_DSM0: Reg = Reg::Extended(0x1B);
    pub const FS_DVC1: Reg = Reg::Extended(0x1C);
    pub const FS_DVC0: Reg = Reg::Extended(0x1D);
    pub const FS_LBI: Reg = Reg::Extended(0x1E);
    pub const FS_PFD: Reg = Reg::Extended(0x1F);
    pub const FS_PRE: Reg = Reg::Extended(0x20);
    pub const FS_REG_DIV_CML: Reg = Reg::Extended(0x21);
    pub const FS_SPARE: Reg = Reg::Extended(0x22);
    pub const FS_VCO4: Reg = Reg::Extended(0x23);
    pub const FS_VCO3: Reg = Reg::Extended(0x24);
    pub const FS_VCO2: Reg = Reg::Extended(0x25);
    pub const FS_VCO1: Reg = Reg::Extended(0x26);
    pub const FS_VCO0: Reg = Reg::Extended(0x27);
    pub const GBIAS6: Reg = Reg::Extended(0x28);
    pub const GBIAS5: Reg = Reg::Extended(0x29);
    pub const GBIAS4: Reg = Reg::Extended(0x2A);
    pub const GBIAS3: Reg = Reg::Extended(0x2B);
    pub const GBIAS2: Reg = Reg::Extended(0x2C);
    pub const GBIAS1: Reg = Reg::Extended(0x2D);
    pub const GBIAS0: Reg = Reg::Extended(0x2E);
    pub const IFAMP: Reg = Reg::Extended(0x2F);
    pub const LNA: Reg = Reg::Extended(0x30);
    pub const RXMIX: Reg = Reg::Extended(0x31);
    pub const XOSC5: Reg = Reg::Extended(0x32);
    pub const XOSC4: Reg = Reg::Extended(0x33);
    pub const XOSC3: Reg = Reg::Extended(0x34);
    pub const XOSC2: Reg = Reg::Extended(0x35);
    pub const XOSC1: Reg = Reg::Extended(0x36);
    pub const XOSC0: Reg = Reg::Extended(0x37);
    pub const ANALOG_SPARE: Reg = Reg::Extended(0x38);
    pub const PA_CFG3: Reg = Reg::Extended(0x39);
    pub const WOR_TIME1: Reg = Reg::Extended(0x64);
    pub const WOR_TIME0: Reg = Reg::Extended(0x65);
    pub const WOR_CAPTURE1: Reg = Reg::Extended(0x66);
    pub const WOR_CAPTURE0: Reg = Reg::Extended(0x67);
    pub const BIST: Reg = Reg::Extended(0x68);
    pub const DCFILTOFFSET_I1: Reg = Reg::Extended(0x69);
    pub const DCFILTOFFSET_I0: Reg = Reg::Extended(0x6A);
    pub const DCFILTOFFSET_Q1: Reg = Reg::Extended(0x6B);
    pub const DCFILTOFFSET_Q0: Reg = Reg::Extended(0x6C);
    pub const IQIE_I1: Reg = Reg::Extended(0x6D);
    pub const IQIE_I0: Reg = Reg::Extended(0x6E);
    pub const IQIE_Q1: Reg = Reg::Extended(0x6F);
    pub const IQIE_Q0: Reg = Reg::Extended(0x70);
    pub const RSSI1: Reg = Reg::Extended(0x71);
    pub const RSSI0: Reg = Reg::Extended(0x72);
    pub const MARCSTATE: Reg = Reg::Extended(0x73);
    pub const LQI_VAL: Reg = Reg::Extended(0x74);
    pub const PQT_SYNC_ERR: Reg = Reg::Extended(0x75);
    pub const DEM_STATUS: Reg = Reg::Extended(0x76);
    pub const FREQOFF_EST1: Reg = Reg::Extended(0x77);
    pub const FREQOFF_EST0: Reg = Reg::Extended(0x78);
    pub const AGC_GAIN3: Reg = Reg::Extended(0x79);
    pub const AGC_GAIN2: Reg = Reg::Extended(0x7A);
    pub const AGC_GAIN1: Reg = Reg::Extended(0x7B);
    pub const AGC_GAIN0: Reg = Reg::Extended(0x7C);
    pub const SOFT_RX_DATA_OUT: Reg = Reg::Extended(0x7D);
    pub const SOFT_TX_DATA_IN: Reg = Reg::Extended(0x7E);
    pub const ASK_SOFT_RX_DATA: Reg = Reg::Extended(0x7F);
    pub const RNDGEN: Reg = Reg::Extended(0x80);
    pub const MAGN2: Reg = Reg::Extended(0x81);
    pub const MAGN1: Reg = Reg::Extended(0x82);
    pub const MAGN0: Reg = Reg::Extended(0x83);
    pub const ANG1: Reg = Reg::Extended(0x84);
    pub const ANG0: Reg = Reg::Extended(0x85);
    pub const CHFILT_I2: Reg = Reg::Extended(0x86);
    pub const CHFILT_I1: Reg = Reg::Extended(0x87);
    pub const CHFILT_I0: Reg = Reg::Extended(0x88);
    pub const CHFILT_Q2: Reg = Reg::Extended(0x89);
    pub const CHFILT_Q1: Reg = Reg::Extended(0x8A);
    pub const CHFILT_Q0: Reg = Reg::Extended(0x8B);
    pub const GPIO_STATUS: Reg = Reg::Extended(0x8C);
    pub const FSCAL_CTRL: Reg = Reg::Extended(0x8D);
    pub const PHASE_ADJUST: Reg = Reg::Extended(0x8E);
    pub const PARTNUMBER: Reg = Reg::Extended(0x8F);
    pub const PARTVERSION: Reg = Reg::Extended(0x90);
    pub const SERIAL_STATUS: Reg = Reg::Extended(0x91);
    pub const MODEM_STATUS1: Reg = Reg::Extended(0x92);
    pub const MODEM_STATUS0: Reg = Reg::Extended(0x93);
    pub const MARC_STATUS1: Reg = Reg::Extended(0x94);
    pub const MARC_STATUS0: Reg = Reg::Extended(0x95);
    pub const PA_IFAMP_TEST: Reg = Reg::Extended(0x96);
    pub const FSRF_TEST: Reg = Reg::Extended(0x97);
    pub const PRE_TEST: Reg = Reg::Extended(0x98);
    pub const PRE_OVR: Reg = Reg::Extended(0x99);
    pub const ADC_TEST: Reg = Reg::Extended(0x9A);
    pub const DVC_TEST: Reg = Reg::Extended(0x9B);
    pub const ATEST: Reg = Reg::Extended(0x9C);
    pub const ATEST_LVDS: Reg = Reg::Extended(0x9D);
    pub const ATEST_MODE: Reg = Reg::Extended(0x9E);
    pub const XOSC_TEST1: Reg = Reg::Extended(0x9F);
    pub const XOSC_TEST0: Reg = Reg::Extended(0xA0);
    pub const RXFIRST: Reg = Reg::Extended(0xD2);
    pub const TXFIRST: Reg = Reg::Extended(0xD3);
    pub const RXLAST: Reg = Reg::Extended(0xD4);
    pub const TXLAST: Reg = Reg::Extended(0xD5);
    pub const NUM_TXBYTES: Reg = Reg::Extended(0xD6);
    pub const NUM_RXBYTES: Reg = Reg::Extended(0xD7);
    pub const FIFO_NUM_TXBYTES: Reg = Reg::Extended(0xD8);
    pub const FIFO_NUM_RXBYTES: Reg = Reg::Extended(0xD9);
    pub const RXFIFO_PRE_BUF: Reg = Reg::Extended(0xDA);
    pub const AES_WORKSPACE_0: Reg = Reg::Extended(0xE0);

    /// Whether the chip keeps this register through SLEEP. SWRU346B
    /// section 3.2.1 and table 5: everything in the normal space is
    /// retained; in the extended space the configuration registers (0x00
    /// to 0x39) are, and the status registers, FIFO pointers and AES
    /// workspace (0x64 and up) are not. The driver reads back only
    /// registers that pass this test.
    pub const fn retained(self) -> bool {
        match self {
            Reg::Normal(a) => a <= 0x2E,
            Reg::Extended(a) => a <= 0x39,
        }
    }

    /// The SPI header (one byte, or the 0x2F prefix and the address) for a
    /// single access to this register. AltOS `ao_radio_reg_read` and
    /// `ao_radio_reg_write`, `ao_cc1200.c:74-85` and `:104-115`.
    pub const fn header(self, read: bool) -> ([u8; 2], usize) {
        let rw = if read { HEADER_READ } else { 0 };
        match self {
            Reg::Normal(a) => ([rw | (a & 0x3F), 0], 1),
            Reg::Extended(a) => ([rw | EXTENDED_PREFIX, a], 2),
        }
    }
}

/// Command strobes, `ao_cc1200.h:413-426` (SWRU346B table 6).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum Strobe {
    /// Reset the chip.
    Sres = 0x30,
    /// Enable and calibrate the frequency synthesizer.
    Sfstxon = 0x31,
    /// Enter XOFF when CS is released.
    Sxoff = 0x32,
    /// Calibrate the frequency synthesizer and turn it off.
    Scal = 0x33,
    /// Enable RX.
    Srx = 0x34,
    /// Enable TX.
    Stx = 0x35,
    /// Leave RX or TX, turn off the synthesizer.
    Sidle = 0x36,
    /// Automatic frequency compensation.
    Safc = 0x37,
    /// Start eWOR.
    Swor = 0x38,
    /// Enter SLEEP when CS is released; only from IDLE (SWRU346B 9.2).
    Spwd = 0x39,
    /// Flush the RX FIFO; only in IDLE or RX_FIFO_ERR.
    Sfrx = 0x3A,
    /// Flush the TX FIFO; only in IDLE or TX_FIFO_ERR.
    Sftx = 0x3B,
    /// Reset the eWOR timer.
    Sworrst = 0x3C,
    /// No operation: read the status byte.
    Snop = 0x3D,
}

impl Strobe {
    pub const fn byte(self) -> u8 {
        self as u8
    }
}

/// The STATE field of the status byte, `ao_cc1200.h:656-665` (SWRU346B
/// table 2).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum State {
    Idle,
    Rx,
    Tx,
    FsTxOn,
    Calibrate,
    Settling,
    RxFifoError,
    TxFifoError,
}

/// The chip status byte the CC1200 shifts out with every header byte
/// (SWRU346B section 3.1.2): CHIP_RDYn in bit 7, STATE in bits 6:4, bits
/// 3:0 reserved.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Status(pub u8);

impl Status {
    /// Bit 7: CHIP_RDYn, high until power and the crystal are stable.
    /// `ao_cc1200.h:655`.
    pub const CHIP_RDYN: u8 = 1 << 7;
    /// STATE's position and mask, `ao_cc1200.h:656` and `:665`.
    pub const STATE_SHIFT: u8 = 4;
    pub const STATE_MASK: u8 = 7;

    /// The crystal is running and the SPI interface is usable.
    pub const fn ready(self) -> bool {
        self.0 & Self::CHIP_RDYN == 0
    }

    pub const fn state(self) -> State {
        match (self.0 >> Self::STATE_SHIFT) & Self::STATE_MASK {
            0 => State::Idle,
            1 => State::Rx,
            2 => State::Tx,
            3 => State::FsTxOn,
            4 => State::Calibrate,
            5 => State::Settling,
            6 => State::RxFifoError,
            _ => State::TxFifoError,
        }
    }

    /// Ready and in IDLE: the only state SPWD acts from (SWRU346B 9.2) and
    /// the one registers should be written in (section 3.1.2).
    pub const fn ready_idle(self) -> bool {
        self.ready() && matches!(self.state(), State::Idle)
    }
}

/// PARTNUMBER values, `ao_cc1200.h:594-595`.
pub const PARTNUMBER_CC1200: u8 = 0x20;
pub const PARTNUMBER_CC1201: u8 = 0x21;

/// MODEM_STATUS1 bit 7: a sync word has been found. `ao_cc1200.h:599`.
pub const MODEM_STATUS1_SYNC_FOUND: u8 = 7;

/// MARC_STATUS1 values, `ao_cc1200.h:617-630` (SWRU346B table 11).
pub mod marc_status1 {
    pub const NO_FAILURE: u8 = 0;
    pub const RX_TIMEOUT: u8 = 1;
    pub const RX_TERMINATION: u8 = 2;
    pub const EWOR_SYNC_LOST: u8 = 3;
    pub const MAXIMUM_LENGTH: u8 = 4;
    pub const ADDRESS: u8 = 5;
    pub const CRC: u8 = 6;
    pub const TX_FIFO_OVERFLOW: u8 = 7;
    pub const TX_FIFO_UNDERFLOW: u8 = 8;
    pub const RX_FIFO_OVERFLOW: u8 = 9;
    pub const RX_FIFO_UNDERFLOW: u8 = 10;
    pub const TX_ON_CCA_FAILED: u8 = 11;
    pub const TX_FINISHED: u8 = 0x40;
    pub const RX_FINISHED: u8 = 0x80;
}

/// IOCFGx.GPIOx_CFG signal numbers AltOS uses, `ao_cc1200.h:32` and `:36`.
pub mod iocfg {
    /// Asserted while the TX FIFO is filled above its threshold.
    pub const GPIO_CFG_TXFIFO_THR: u8 = 2;
    /// Asserted when the sync word has been sent or received, de-asserted
    /// at the end of the packet (SWRU346B table 10).
    pub const GPIO_CFG_PKT_SYNC_RXTX: u8 = 6;
}

/// SYNC_CFG1 fields, `ao_cc1200.h:115-126`.
pub mod sync_cfg1 {
    pub const SYNC_MODE: u8 = 5;
    pub const SYNC_MODE_16_BITS: u8 = 2;
    pub const SYNC_THR: u8 = 0;
}

/// SYNC_CFG0 fields, `ao_cc1200.h:130-139`.
pub mod sync_cfg0 {
    pub const AUTO_CLEAR: u8 = 5;
    pub const RX_CONFIG_LIMITATION: u8 = 4;
    pub const PQT_GATING_EN: u8 = 3;
    pub const EXT_SYNC_DETECT: u8 = 2;
    pub const SYNC_STRICT_SYNC_CHECK: u8 = 0;
    pub const SYNC_STRICT_SYNC_CHECK_DISABLED: u8 = 3;
}

/// MODCFG_DEV_E fields, `ao_cc1200.h:144-157`.
pub mod modcfg_dev_e {
    pub const MODEM_MODE: u8 = 6;
    pub const MODEM_MODE_NORMAL: u8 = 0;
    pub const MOD_FORMAT: u8 = 3;
    pub const MOD_FORMAT_2_GFSK: u8 = 1;
    pub const DEV_E: u8 = 0;
}

/// PREAMBLE_CFG1 fields, `ao_cc1200.h:162-180`.
pub mod preamble_cfg1 {
    pub const NUM_PREAMBLE: u8 = 2;
    pub const NUM_PREAMBLE_NONE: u8 = 0;
    pub const NUM_PREAMBLE_4_BYTES: u8 = 6;
    pub const PREAMBLE_WORD: u8 = 0;
    pub const PREAMBLE_WORD_AA: u8 = 0;
}

/// PREAMBLE_CFG0 fields, `ao_cc1200.h:187-197`.
pub mod preamble_cfg0 {
    pub const PQT_EN: u8 = 7;
    pub const PQT_VALID_TIMEOUT: u8 = 4;
    pub const PQT_VALID_TIMEOUT_11: u8 = 0;
    pub const PQT: u8 = 0;
}

/// CHAN_BW fields, `ao_cc1200.h:202-206`.
pub mod chan_bw {
    pub const ADC_CIC_DECFACT: u8 = 6;
    pub const ADC_CIC_DECFACT_12: u8 = 0;
    pub const ADC_CIC_DECFACT_48: u8 = 2;
    pub const BB_CIC_DECFACT: u8 = 0;
}

/// MDMCFG0 fields, `ao_cc1200.h:223-226`.
pub mod mdmcfg0 {
    pub const TRANSPARENT_MODE_EN: u8 = 6;
    pub const TRANSPARENT_INTFACT: u8 = 4;
    pub const DATA_FILTER_EN: u8 = 3;
    pub const VITERBI_EN: u8 = 2;
}

/// SYMBOL_RATE2 fields, `ao_cc1200.h:229-232`.
pub mod symbol_rate2 {
    pub const DATARATE_E: u8 = 4;
    pub const DATARATE_M_19_16: u8 = 0;
    pub const DATARATE_M_19_16_MASK: u32 = 0xf;
}

/// SETTLING_CFG fields, `ao_cc1200.h:307-321`.
pub mod settling_cfg {
    pub const FS_AUTOCAL: u8 = 3;
    pub const FS_AUTOCAL_EVERY_4TH_TIME: u8 = 3;
    pub const LOCK_TIME: u8 = 1;
    pub const LOCK_TIME_75_30: u8 = 1;
    pub const FSREG_TIME: u8 = 0;
    pub const FSREG_TIME_60: u8 = 1;
}

/// FS_CFG fields, `ao_cc1200.h:325-328`.
pub mod fs_cfg {
    pub const LOCK_EN: u8 = 4;
    pub const FSD_BANDSELECT: u8 = 0;
    /// The 410 to 480 MHz band, LO divider 8.
    pub const FSD_BANDSELECT_410_480: u8 = 4;
    /// The 136.7 to 160 MHz band, LO divider 24 (SWRU346B FS_CFG).
    pub const FSD_BANDSELECT_136_160: u8 = 0b1011;
}

/// PKT_CFG2 fields, `ao_cc1200.h:342-351`.
pub mod pkt_cfg2 {
    pub const FG_MODE_EN: u8 = 5;
    pub const CCA_MODE: u8 = 2;
    pub const CCA_MODE_ALWAYS_CLEAR: u8 = 0;
    pub const PKT_FORMAT: u8 = 0;
    pub const PKT_FORMAT_NORMAL: u8 = 0;
}

/// PKT_CFG1 fields, `ao_cc1200.h:358-372`.
pub mod pkt_cfg1 {
    pub const FEC_EN: u8 = 7;
    pub const WHITE_DATA: u8 = 6;
    pub const PN9_SWAP_EN: u8 = 5;
    pub const ADDR_CHECK_CFG: u8 = 3;
    pub const ADDR_CHECK_CFG_NONE: u8 = 0;
    pub const CRC_CFG: u8 = 1;
    pub const CRC_CFG_DISABLED: u8 = 0;
    pub const CRC_CFG_CRC16_INIT_ONES: u8 = 1;
    pub const APPEND_STATUS: u8 = 0;
}

/// PKT_CFG0 fields, `ao_cc1200.h:376-385`.
pub mod pkt_cfg0 {
    pub const LENGTH_CONFIG: u8 = 5;
    pub const LENGTH_CONFIG_FIXED: u8 = 0;
    pub const LENGTH_CONFIG_INFINITE: u8 = 2;
    pub const PKG_BIT_LEN: u8 = 2;
    pub const UART_MODE_EN: u8 = 1;
    pub const UART_SWAP_EN: u8 = 0;
}

/// RFEND_CFG1 fields, `ao_cc1200.h:388-395`.
pub mod rfend_cfg1 {
    pub const RXOFF_MODE: u8 = 4;
    pub const RXOFF_MODE_IDLE: u8 = 0;
    pub const RX_TIME: u8 = 1;
    pub const RX_TIME_INFINITE: u8 = 7;
    pub const RX_TIME_QUAL: u8 = 0;
}

/// RFEND_CFG0 fields, `ao_cc1200.h:397-404`.
pub mod rfend_cfg0 {
    pub const CAL_END_WAKE_UP_EN: u8 = 6;
    pub const TXOFF_MODE: u8 = 4;
    pub const TXOFF_MODE_IDLE: u8 = 0;
    pub const TERM_ON_BAD_PACKET_EN: u8 = 3;
    pub const ANT_DIV_RX_TERM_CFG: u8 = 0;
}

/// TOC_CFG fields, `ao_cc1200.h:443-472`.
pub mod toc_cfg {
    pub const TOC_LIMIT: u8 = 6;
    pub const TOC_LIMIT_2: u8 = 1;
    pub const TOC_PRE_SYNC_BLOCKLEN: u8 = 3;
    pub const TOC_PRE_SYNC_BLOCKLEN_6_16: u8 = 1;
    pub const TOC_POST_SYNC_BLOCKLEN: u8 = 0;
    pub const TOC_POST_SYNC_BLOCKLEN_2_32: u8 = 2;
}

/// MDMCFG2 fields, `ao_cc1200.h:478-496`.
pub mod mdmcfg2 {
    pub const ASK_SHAPE: u8 = 6;
    pub const ASK_SHAPE_8: u8 = 0;
    pub const SYMBOL_MAP_CFG: u8 = 4;
    pub const SYMBOL_MAP_CFG_MODE_0: u8 = 0;
    pub const UPSAMPLER_P: u8 = 1;
    pub const UPSAMPLER_P_8: u8 = 3;
    pub const UPSAMPLER_P_32: u8 = 5;
    pub const UPSAMPLER_P_64: u8 = 6;
    pub const CFM_DATA_EN: u8 = 0;
}

/// FIFO_CFG fields, `ao_cc1200.h:302-303`.
pub mod fifo_cfg {
    pub const CRC_AUTOFLUSH: u8 = 7;
    pub const FIFO_THR: u8 = 0;
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_status_byte_splits_into_ready_and_state() {
        assert!(Status(0x00).ready_idle());
        // The reserved low bits do not matter.
        assert!(Status(0x0F).ready_idle());
        assert!(!Status(0x80).ready());
        assert!(!Status(0x80).ready_idle());
        assert_eq!(Status(0x20).state(), State::Tx);
        assert_eq!(Status(0x1F).state(), State::Rx);
        assert_eq!(Status(0x60).state(), State::RxFifoError);
        assert_eq!(Status(0x70).state(), State::TxFifoError);
        assert_eq!(Status(0xF0).state(), State::TxFifoError);
        assert!(!Status(0xF0).ready());
    }

    #[test]
    fn headers_follow_the_spi_access_types() {
        // SWRU346B table 3: a single read of IOCFG2 is 0x81; an extended
        // read of PARTNUMBER is 0xAF then 0x8F.
        assert_eq!(Reg::IOCFG2.header(true), ([0x81, 0], 1));
        assert_eq!(Reg::IOCFG2.header(false), ([0x01, 0], 1));
        assert_eq!(Reg::PARTNUMBER.header(true), ([0xAF, 0x8F], 2));
        assert_eq!(Reg::FREQ2.header(false), ([0x2F, 0x0C], 2));
    }

    #[test]
    fn retention_covers_configuration_and_not_status() {
        assert!(Reg::PKT_LEN.retained());
        assert!(Reg::PA_CFG3.retained());
        assert!(Reg::XOSC1.retained());
        assert!(!Reg::WOR_TIME1.retained());
        assert!(!Reg::MARC_STATUS1.retained());
        assert!(!Reg::NUM_RXBYTES.retained());
        assert!(!Reg::Normal(0x2F).retained());
    }

    #[test]
    fn strobes_have_altos_numbers() {
        assert_eq!(Strobe::Sres.byte(), 0x30);
        assert_eq!(Strobe::Spwd.byte(), 0x39);
        assert_eq!(Strobe::Snop.byte(), 0x3D);
    }
}
