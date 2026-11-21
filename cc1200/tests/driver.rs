//! The driver against a fake chip (`tests/fake`): AltOS's register values,
//! the frequency word, every receive outcome, both FIFO error states, a
//! chip that never answers, and a configuration lost in SLEEP.

mod fake;

use boyant_cc1200::policy::{CAL_POLLS, IDLE_STROBES, MAX_STEPS, WAKE_HOLD_NS, WAKE_POLLS};
use boyant_cc1200::regs::{Reg, marc_status1};
use boyant_cc1200::{
    ChipState, Error, Mismatch, Op, PartNumber, Power, RDF_MAX_MS, RadioConfig, Rate, RxFailure,
    RxPacket, Wait,
};
use embassy_futures::block_on;
use fake::{Chip, Edge, Main, driver};

const fn n(a: u8, v: u8) -> (Reg, u8) {
    (Reg::Normal(a), v)
}

const fn x(a: u8, v: u8) -> (Reg, u8) {
    (Reg::Extended(a), v)
}

/// `ao_cc1200_CC1200.h:30-131` as numbers: each value worked out by hand
/// from AltOS's macros and `ao_cc1200.h`'s field positions, in AltOS's
/// order. Addresses from `ao_cc1200.h:105-408` (normal) and `:439-549`
/// (extended).
const ALTOS_RADIO_SETUP: [(Reg, u8); 55] = [
    n(0x01, 0x06), // IOCFG2: PKT_SYNC_RXTX
    n(0x04, 0xD3), // SYNC3
    n(0x05, 0x91), // SYNC2
    n(0x06, 0xD3), // SYNC1
    n(0x07, 0x91), // SYNC0
    n(0x08, 0x4B), // SYNC_CFG1: 16-bit sync (2 << 5) | threshold 11
    n(0x09, 0x2B), // SYNC_CFG0: AUTO_CLEAR, PQT_GATING_EN, strict check off (3)
    n(0x0A, 0x50), // DEVIATION_M
    n(0x0C, 0x5D), // DCFILT_CFG
    n(0x0E, 0x8F), // PREAMBLE_CFG0: PQT_EN, timeout 11, PQT 15
    n(0x0F, 0xCB), // IQIC
    n(0x10, 0x11), // CHAN_BW
    n(0x11, 0x40), // MDMCFG1
    n(0x12, 0x05), // MDMCFG0
    n(0x13, 0x93), // SYMBOL_RATE2
    n(0x16, 0x27), // AGC_REF
    n(0x17, 0xEC), // AGC_CS_THR
    n(0x18, 0xA2), // AGC_GAIN_ADJUST: -94
    n(0x1B, 0x51), // AGC_CFG1
    n(0x1C, 0x87), // AGC_CFG0
    n(0x1D, 0x40), // FIFO_CFG
    n(0x1F, 0x1B), // SETTLING_CFG: autocal every 4th (3 << 3), lock 75/30 (1 << 1), FSREG 60 (1)
    n(0x20, 0x14), // FS_CFG: LOCK_EN, 410-480 MHz band (4)
    n(0x26, 0x00), // PKT_CFG2
    n(0x27, 0xC3), // PKT_CFG1: FEC, whitening, CRC-16 ones, append status
    n(0x28, 0x00), // PKT_CFG0: fixed length
    n(0x29, 0x0E), // RFEND_CFG1: RXOFF IDLE, RX_TIME infinite (7 << 1)
    n(0x2A, 0x08), // RFEND_CFG0: TXOFF IDLE, TERM_ON_BAD_PACKET_EN
    n(0x2B, 0x3F), // PA_CFG1
    n(0x2C, 0x53), // PA_CFG0
    n(0x2E, 0xFF), // PKT_LEN
    x(0x00, 0x1C), // IF_MIX_CFG
    x(0x01, 0x22), // FREQOFF_CFG
    x(0x05, 0x06), // MDMCFG2: upsampler 8 (3 << 1)
    n(0x12, 0x04), // MDMCFG0: VITERBI_EN
    x(0x02, 0x4A), // TOC_CFG: limit 2 (1 << 6), pre 6/16 (1 << 3), post 2/32 (2)
    x(0x0C, 0x6C), // FREQ2
    x(0x0D, 0xA3), // FREQ1
    x(0x0E, 0x33), // FREQ0
    x(0x10, 0xEE), // IF_ADC1
    x(0x11, 0x10), // IF_ADC0
    x(0x12, 0x07), // FS_DIG1
    x(0x13, 0xAF), // FS_DIG0
    x(0x16, 0x40), // FS_CAL1
    x(0x17, 0x0E), // FS_CAL0
    x(0x19, 0x03), // FS_DIVTWO
    x(0x1B, 0x33), // FS_DSM0
    x(0x1D, 0x17), // FS_DVC0
    x(0x1F, 0x00), // FS_PFD
    x(0x20, 0x6E), // FS_PRE
    x(0x21, 0x1C), // FS_REG_DIV_CML
    x(0x22, 0xAC), // FS_SPARE
    x(0x27, 0xB5), // FS_VCO0
    x(0x32, 0x0E), // XOSC5
    x(0x36, 0x03), // XOSC1
];

/// `packet_setup`, `ao_cc1200.c:349-365`: SYMBOL_RATE_M 1013008 = 0xF7510.
const ALTOS_PACKET_SETUP: [(Reg, u8); 5] = [
    n(0x14, 0x75), // SYMBOL_RATE1
    n(0x15, 0x10), // SYMBOL_RATE0
    n(0x26, 0x00), // PKT_CFG2
    n(0x27, 0xC3), // PKT_CFG1
    n(0x0D, 0x18), // PREAMBLE_CFG1: 4 bytes (6 << 2) of 0xAA
];

/// `packet_setup_384`, `ao_cc1200.c:367-380`.
const ALTOS_PACKET_38400: [(Reg, u8); 5] = [
    n(0x0A, 0x0D), // DEVIATION_M 13
    n(0x0B, 0x0B), // MODCFG_DEV_E: 2-GFSK (1 << 3), DEV_E 3
    n(0x13, 0x8F), // SYMBOL_RATE2: E 8, M[19:16] 0xF
    n(0x10, 0x10), // CHAN_BW: decimation 12 (0), BB 16
    x(0x05, 0x06), // MDMCFG2: upsampler 8
];

/// `packet_setup_96`, `ao_cc1200.c:382-394`.
const ALTOS_PACKET_9600: [(Reg, u8); 4] = [
    n(0x0A, 0x0D), // DEVIATION_M 13
    n(0x0B, 0x09), // MODCFG_DEV_E: DEV_E 1
    n(0x13, 0x6F), // SYMBOL_RATE2: E 6
    x(0x05, 0x0A), // MDMCFG2: upsampler 32 (5 << 1)
];

/// `packet_setup_24`, `ao_cc1200.c:396-408`.
const ALTOS_PACKET_2400: [(Reg, u8); 4] = [
    n(0x0A, 0x4F), // DEVIATION_M 79
    n(0x0B, 0x08), // MODCFG_DEV_E: DEV_E 0
    n(0x13, 0x4F), // SYMBOL_RATE2: E 4
    x(0x05, 0x0C), // MDMCFG2: upsampler 64 (6 << 1)
];

/// `rdf_setup`, `ao_cc1200.c:438-466`: SYMBOL_RATE_M 669411 = 0xA36E3.
const ALTOS_RDF_SETUP: [(Reg, u8); 9] = [
    n(0x0A, 0x9D), // DEVIATION_M 157
    n(0x0B, 0x08), // MODCFG_DEV_E: DEV_E 0
    n(0x13, 0x4A), // SYMBOL_RATE2: E 4, M[19:16] 0xA
    n(0x14, 0x36), // SYMBOL_RATE1
    n(0x15, 0xE3), // SYMBOL_RATE0
    n(0x26, 0x00), // PKT_CFG2
    n(0x27, 0x00), // PKT_CFG1: no FEC, whitening, CRC or status
    n(0x0D, 0x00), // PREAMBLE_CFG1: no preamble
    x(0x05, 0x18), // MDMCFG2: 12 << UPSAMPLER_P
];

/// `test_setup`, `ao_cc1200.c:541-558`.
const ALTOS_TEST_SETUP: [(Reg, u8); 8] = [
    n(0x0A, 0x00), // DEVIATION_M 0: no deviation
    n(0x0B, 0x08), // MODCFG_DEV_E
    n(0x13, 0x6F), // SYMBOL_RATE2: APRS E 6
    n(0x14, 0x75), // SYMBOL_RATE1
    n(0x15, 0x10), // SYMBOL_RATE0
    n(0x26, 0x00), // PKT_CFG2
    n(0x27, 0x00), // PKT_CFG1
    n(0x0D, 0x18), // PREAMBLE_CFG1: 4 bytes of 0xAA
];

/// Strobe numbers, `ao_cc1200.h:413-426`.
const SRES: u8 = 0x30;
const SCAL: u8 = 0x33;
const SRX: u8 = 0x34;
const STX: u8 = 0x35;
const SIDLE: u8 = 0x36;
const SPWD: u8 = 0x39;
const SFRX: u8 = 0x3A;
const SFTX: u8 = 0x3B;
const SNOP: u8 = 0x3D;

/// Everything configure should write for a rate and part: the base table,
/// the frequency word for 5695717 at 434.550 MHz (0x56E8E5), PA_CFG1,
/// PKT_LEN 32, then the packet mode from none (`ao_cc1200.c:604-662`).
fn altos_configure(rate: Rate, part: PartNumber, freq_word: u32, pa: u8) -> Vec<(Reg, u8)> {
    let mut v = ALTOS_RADIO_SETUP.to_vec();
    v.push(x(0x0C, (freq_word >> 16) as u8));
    v.push(x(0x0D, (freq_word >> 8) as u8));
    v.push(x(0x0E, freq_word as u8));
    v.push(n(0x2B, pa));
    v.push(n(0x2E, 32));
    v.extend_from_slice(&ALTOS_PACKET_SETUP);
    match rate {
        Rate::Baud38400 => v.extend_from_slice(&ALTOS_PACKET_38400),
        Rate::Baud9600 => {
            v.extend_from_slice(&ALTOS_PACKET_9600);
            // PACKET_CHAN_BW_96_CC1200 / _CC1201, ao_cc1200.c:336-340.
            v.push(n(
                0x10,
                if part == PartNumber::Cc1200 {
                    0x90
                } else {
                    0x88
                },
            ));
        }
        Rate::Baud2400 => {
            v.extend_from_slice(&ALTOS_PACKET_2400);
            // PACKET_CHAN_BW_24_CC1200 / _CC1201, ao_cc1200.c:343-347.
            v.push(n(
                0x10,
                if part == PartNumber::Cc1200 {
                    0xAC
                } else {
                    0x88
                },
            ));
        }
    }
    v.push(n(0x01, 0x06)); // FINISH: IOCFG2 = PKT_SYNC_RXTX
    v.push(n(0x28, 0x00)); // FIXED: PKT_CFG0
    v
}

fn packet(seed: u8) -> [u8; 32] {
    let mut p = [0u8; 32];
    for (i, b) in p.iter_mut().enumerate() {
        *b = seed.wrapping_add(i as u8 * 3);
    }
    p
}

fn configured(config: RadioConfig) -> (std::rc::Rc<std::cell::RefCell<Chip>>, fake::Driver) {
    let chip = Chip::new();
    let mut d = driver(&chip, config);
    assert_eq!(block_on(d.init()), Ok(PartNumber::Cc1200));
    chip.borrow_mut().clear_log();
    (chip, d)
}

fn strobes(chip: &std::rc::Rc<std::cell::RefCell<Chip>>) -> Vec<u8> {
    chip.borrow().strobes.clone()
}

#[test]
fn init_accepts_a_cc1200_and_leaves_it_asleep() {
    let chip = Chip::new();
    let mut d = driver(&chip, RadioConfig::DEFAULT);
    assert_eq!(d.chip_state(), ChipState::Unconfigured);
    assert_eq!(block_on(d.init()), Ok(PartNumber::Cc1200));
    assert_eq!(d.part(), Some(PartNumber::Cc1200));
    assert_eq!(d.chip_state(), ChipState::Asleep);
    let c = chip.borrow();
    assert_eq!(c.main, Main::Sleep);
    assert_eq!(c.resets, 0);
    // AltOS's order: part number, SRES, registers, idle, calibrate; then SLEEP.
    assert_eq!(c.reads.first(), Some(&Reg::PARTNUMBER));
    assert_eq!(c.strobes.iter().filter(|&&s| s == SRES).count(), 1);
    assert_eq!(c.strobes.last(), Some(&SPWD));
    assert!(c.strobes.contains(&SCAL));
    assert!(!c.strobes.contains(&STX));
}

#[test]
fn init_accepts_a_cc1201() {
    let chip = Chip::new();
    chip.borrow_mut().partnumber = 0x21;
    let mut d = driver(&chip, RadioConfig::DEFAULT);
    assert_eq!(block_on(d.init()), Ok(PartNumber::Cc1201));
}

#[test]
fn init_refuses_another_part_after_one_reset() {
    let chip = Chip::new();
    chip.borrow_mut().partnumber = 0x42;
    let mut d = driver(&chip, RadioConfig::DEFAULT);
    assert_eq!(block_on(d.init()), Err(Error::PartNumber(0x42)));
    assert!(!d.is_configured());
    let c = chip.borrow();
    // One reset to retry, one to leave the chip in its reset state.
    assert_eq!(c.resets, 2);
    assert!(c.writes.is_empty());
    assert!(!c.strobes.contains(&SRES));
    assert!(!c.strobes.contains(&STX));
    assert_eq!(c.main, Main::Idle);
}

#[test]
fn configure_writes_altos_values_register_by_register() {
    for rate in [Rate::Baud38400, Rate::Baud9600, Rate::Baud2400] {
        for (partnumber, part) in [(0x20, PartNumber::Cc1200), (0x21, PartNumber::Cc1201)] {
            let chip = Chip::new();
            chip.borrow_mut().partnumber = partnumber;
            let config = RadioConfig {
                rate,
                ..RadioConfig::DEFAULT
            };
            let mut d = driver(&chip, config);
            assert_eq!(block_on(d.init()), Ok(part));
            let want = altos_configure(rate, part, 0x56E8E5, 0x3F);
            let c = chip.borrow();
            assert_eq!(c.writes, want, "{rate:?} {part:?}");
            // And the chip holds the last value written to each register.
            for &(reg, _) in &want {
                let last = want.iter().rev().find(|(r, _)| *r == reg).map(|&(_, v)| v);
                assert_eq!(Some(c.reg(reg)), last, "{reg:?}");
            }
        }
    }
}

#[test]
fn the_frequency_word_comes_from_the_calibration() {
    let (chip, _d) = configured(RadioConfig::DEFAULT);
    {
        let c = chip.borrow();
        // ao_freq_to_set(434550, 5695717) = 5695717 = 0x56E8E5.
        assert_eq!(c.reg(Reg::FREQ2), 0x56);
        assert_eq!(c.reg(Reg::FREQ1), 0xE8);
        assert_eq!(c.reg(Reg::FREQ0), 0xE5);
    }
    // 435.000 MHz: 435000 * 5695717 / 434550 = 5701615.3 -> 0x56FFEF.
    let chip = Chip::new();
    let config = RadioConfig {
        freq_khz: 435_000,
        ..RadioConfig::DEFAULT
    };
    let mut d = driver(&chip, config);
    assert!(block_on(d.init()).is_ok());
    let c = chip.borrow();
    assert_eq!(
        (c.reg(Reg::FREQ2), c.reg(Reg::FREQ1), c.reg(Reg::FREQ0)),
        (0x56, 0xFF, 0xEF)
    );
}

#[test]
fn ten_milliwatts_is_pa_cfg1_0x32() {
    let chip = Chip::new();
    let config = RadioConfig {
        power: Power::TEN_MW,
        ..RadioConfig::DEFAULT
    };
    let mut d = driver(&chip, config);
    assert!(block_on(d.init()).is_ok());
    let c = chip.borrow();
    assert_eq!(c.reg(Reg::PA_CFG1), 0x32);
    assert_eq!(
        c.writes,
        altos_configure(Rate::Baud38400, PartNumber::Cc1200, 0x56E8E5, 0x32)
    );
}

#[test]
fn invalid_arguments_touch_nothing() {
    let chip = Chip::new();
    let bad = RadioConfig {
        freq_khz: 400_000,
        ..RadioConfig::DEFAULT
    };
    assert!(
        boyant_cc1200::Cc1200::new(
            fake::FakeSpi(chip.clone()),
            fake::FakeReset(chip.clone()),
            fake::FakeIrq(chip.clone()),
            fake::FakeDelay(chip.clone()),
            bad,
        )
        .is_err()
    );
    let mut d = driver(&chip, RadioConfig::DEFAULT);
    assert_eq!(block_on(d.receive(0)), Err(Error::Invalid));
    assert_eq!(block_on(d.cw_test(0)), Err(Error::Invalid));
    assert_eq!(block_on(d.rdf(0)), Err(Error::Invalid));
    assert_eq!(block_on(d.rdf(3)), Err(Error::Invalid));
    assert_eq!(block_on(d.rdf(RDF_MAX_MS + 1)), Err(Error::Invalid));
    assert_eq!(d.set_config(bad), Err(Error::Invalid));
    assert_eq!(chip.borrow().transactions, 0);
}

#[test]
fn transmit_wakes_checks_sends_and_sleeps() {
    let (chip, mut d) = configured(RadioConfig::DEFAULT);
    let p = packet(1);
    assert_eq!(block_on(d.transmit(&p)), Ok(()));
    let c = chip.borrow();
    assert_eq!(c.sent, vec![p.to_vec()]);
    // The airtime bound at 38400: 16.25 ms * 1.5 + 10 ms margin.
    assert_eq!(c.waits, vec![35]);
    // Woken with SNOP polls; nothing rewritten (already in packet mode).
    assert_eq!(c.strobes.first(), Some(&SNOP));
    assert!(c.writes.is_empty());
    assert_eq!(c.strobes.iter().filter(|&&s| s == STX).count(), 1);
    assert_eq!(c.strobes.last(), Some(&SPWD));
    assert_eq!(c.main, Main::Sleep);
    assert_eq!(c.resets, 0);
    // At least the wake polls' CS-low holds were spent.
    assert!(c.delay_ns >= u64::from(WAKE_HOLD_NS));
}

#[test]
fn the_transmit_bound_follows_the_rate() {
    for (rate, bound) in [
        (Rate::Baud38400, 35),
        (Rate::Baud9600, 108),
        (Rate::Baud2400, 400),
    ] {
        let (chip, mut d) = configured(RadioConfig {
            rate,
            ..RadioConfig::DEFAULT
        });
        assert_eq!(block_on(d.transmit(&packet(2))), Ok(()));
        assert_eq!(chip.borrow().waits, vec![bound], "{rate:?}");
    }
}

#[test]
fn a_lost_end_of_packet_resets_and_reconfigures() {
    let (chip, mut d) = configured(RadioConfig::DEFAULT);
    chip.borrow_mut().edges.push_back(Edge::Silence);
    assert_eq!(
        block_on(d.transmit(&packet(3))),
        Err(Error::Timeout {
            op: Op::Transmit,
            wait: Wait::EndOfPacket
        })
    );
    assert!(d.is_configured());
    let c = chip.borrow();
    assert_eq!(c.resets, 1);
    assert_eq!(c.main, Main::Sleep);
    // The whole configuration went in again after the reset.
    let want = altos_configure(Rate::Baud38400, PartNumber::Cc1200, 0x56E8E5, 0x3F);
    assert_eq!(c.writes, want);
}

#[test]
fn a_tx_fifo_underflow_is_flushed_with_sftx_and_reported() {
    let (chip, mut d) = configured(RadioConfig::DEFAULT);
    chip.borrow_mut().edges.push_back(Edge::TxUnderflow);
    assert_eq!(block_on(d.transmit(&packet(4))), Err(Error::TxFifo));
    let s = strobes(&chip);
    let stx = s.iter().position(|&b| b == STX).unwrap();
    // After the packet: SIDLE sees TX_FIFO_ERR, SFTX, SIDLE sees IDLE.
    assert_eq!(&s[stx + 1..stx + 4], &[SIDLE, SFTX, SIDLE]);
    let c = chip.borrow();
    assert_eq!(c.main, Main::Sleep);
    assert_eq!(c.resets, 0);
}

fn rx(data: [u8; 32], rssi: i8, status: u8, marc: u8) -> Edge {
    Edge::Rx {
        data,
        rssi,
        status,
        marc,
    }
}

#[test]
fn receive_returns_the_packet_rssi_lqi_and_crc() {
    let (chip, mut d) = configured(RadioConfig::DEFAULT);
    let p = packet(5);
    chip.borrow_mut()
        .edges
        .push_back(rx(p, -70, 0x80 | 25, marc_status1::RX_FINISHED));
    assert_eq!(
        block_on(d.receive(2_000)),
        Ok(Some(RxPacket {
            data: p,
            rssi_dbm: -70,
            lqi: 25,
            crc_ok: true
        }))
    );
    let c = chip.borrow();
    assert_eq!(c.waits, vec![2_000]);
    assert_eq!(c.reads, vec![Reg::MARC_STATUS1, Reg::NUM_RXBYTES]);
    assert_eq!(c.main, Main::Sleep);
    assert!(c.strobes.contains(&SRX));
}

#[test]
fn a_bad_crc_still_returns_the_packet_as_altos_does() {
    for marc in [
        marc_status1::CRC,
        marc_status1::ADDRESS,
        marc_status1::RX_FINISHED,
    ] {
        let (chip, mut d) = configured(RadioConfig::DEFAULT);
        let p = packet(6);
        chip.borrow_mut().edges.push_back(rx(p, -100, 10, marc));
        match block_on(d.receive(500)) {
            Ok(Some(got)) => {
                assert_eq!(got.data, p);
                assert!(!got.crc_ok);
                assert_eq!(got.lqi, 10);
                assert_eq!(got.rssi_dbm, -100);
            }
            other => panic!("MARC_STATUS1 {marc:#x}: {other:?}"),
        }
    }
}

#[test]
fn nothing_heard_is_no_packet_and_no_fault() {
    let (chip, mut d) = configured(RadioConfig::DEFAULT);
    chip.borrow_mut().edges.push_back(Edge::Silence);
    assert_eq!(block_on(d.receive(1_000)), Ok(None));
    let c = chip.borrow();
    assert_eq!(c.waits, vec![1_000]);
    assert_eq!(c.reads, vec![Reg::MODEM_STATUS1]);
    assert_eq!(c.resets, 0);
    assert_eq!(c.main, Main::Sleep);
}

#[test]
fn a_sync_word_at_the_window_end_stretches_the_wait() {
    let (chip, mut d) = configured(RadioConfig::DEFAULT);
    let p = packet(7);
    chip.borrow_mut().edges.extend([
        Edge::SyncSeen,
        rx(p, -60, 0x80 | 3, marc_status1::RX_FINISHED),
    ]);
    assert_eq!(
        block_on(d.receive(1_000)).map(|r| r.map(|r| r.data)),
        Ok(Some(p))
    );
    // The window, then the packet's bound.
    assert_eq!(chip.borrow().waits, vec![1_000, 35]);
}

#[test]
fn a_packet_that_never_ends_after_sync_resets() {
    let (chip, mut d) = configured(RadioConfig::DEFAULT);
    chip.borrow_mut()
        .edges
        .extend([Edge::SyncSeen, Edge::Silence]);
    assert_eq!(
        block_on(d.receive(1_000)),
        Err(Error::Timeout {
            op: Op::Receive,
            wait: Wait::EndOfPacket
        })
    );
    let c = chip.borrow();
    assert_eq!(c.waits, vec![1_000, 35]);
    assert_eq!(c.resets, 1);
    assert_eq!(c.main, Main::Sleep);
}

#[test]
fn every_marc_status1_failure_is_reported_and_the_chip_sleeps() {
    let cases = [
        (marc_status1::RX_TIMEOUT, Main::Idle, RxFailure::Timeout),
        (
            marc_status1::RX_TERMINATION,
            Main::Idle,
            RxFailure::Termination,
        ),
        (
            marc_status1::EWOR_SYNC_LOST,
            Main::Idle,
            RxFailure::EworSyncLost,
        ),
        (
            marc_status1::MAXIMUM_LENGTH,
            Main::Idle,
            RxFailure::MaximumLength,
        ),
        (
            marc_status1::RX_FIFO_OVERFLOW,
            Main::RxFifoError,
            RxFailure::FifoOverflow,
        ),
        (
            marc_status1::RX_FIFO_UNDERFLOW,
            Main::RxFifoError,
            RxFailure::FifoUnderflow,
        ),
    ];
    for (marc, state, failure) in cases {
        let (chip, mut d) = configured(RadioConfig::DEFAULT);
        chip.borrow_mut()
            .edges
            .push_back(Edge::RxFail { marc, state });
        assert_eq!(
            block_on(d.receive(1_000)),
            Err(Error::Receive(failure)),
            "{marc:#x}"
        );
        let c = chip.borrow();
        assert_eq!(c.main, Main::Sleep, "{marc:#x}");
        assert_eq!(c.resets, 0, "{marc:#x}");
        // After SRX, AltOS's idle loop: SIDLE, which sees RX_FIFO_ERR when
        // the FIFO failed, then SFRX and SIDLE again; then the flushes.
        let s = &c.strobes;
        let srx = s.iter().position(|&b| b == SRX).unwrap();
        let after = &s[srx + 1..];
        if state == Main::RxFifoError {
            assert_eq!(&after[..4], &[SIDLE, SFRX, SIDLE, SFTX], "{marc:#x}");
        } else {
            assert_eq!(&after[..3], &[SIDLE, SFTX, SFRX], "{marc:#x}");
        }
    }
}

#[test]
fn an_outcome_that_takes_a_moment_is_read_again() {
    let (chip, mut d) = configured(RadioConfig::DEFAULT);
    let p = packet(8);
    {
        let mut c = chip.borrow_mut();
        c.edges.push_back(rx(p, -50, 0x80, 0));
        c.marc_script.extend([0, 0, marc_status1::RX_FINISHED]);
    }
    assert_eq!(
        block_on(d.receive(100)).map(|r| r.map(|r| r.data)),
        Ok(Some(p))
    );
    let reads = chip.borrow().reads.clone();
    assert_eq!(
        reads,
        vec![
            Reg::MARC_STATUS1,
            Reg::MARC_STATUS1,
            Reg::MARC_STATUS1,
            Reg::NUM_RXBYTES
        ]
    );
}

#[test]
fn an_outcome_that_never_comes_is_bounded() {
    let (chip, mut d) = configured(RadioConfig::DEFAULT);
    chip.borrow_mut().edges.push_back(Edge::RxFail {
        marc: marc_status1::TX_FINISHED,
        state: Main::Idle,
    });
    assert_eq!(
        block_on(d.receive(100)),
        Err(Error::Receive(RxFailure::NoOutcome(
            marc_status1::TX_FINISHED
        )))
    );
    let c = chip.borrow();
    assert_eq!(
        c.reads.iter().filter(|&&r| r == Reg::MARC_STATUS1).count(),
        4
    );
    assert_eq!(c.main, Main::Sleep);
}

#[test]
fn a_wrong_fifo_count_is_reported() {
    let (chip, mut d) = configured(RadioConfig::DEFAULT);
    chip.borrow_mut().edges.push_back(Edge::RxFail {
        marc: marc_status1::RX_FINISHED,
        state: Main::Idle,
    });
    assert_eq!(
        block_on(d.receive(100)),
        Err(Error::Receive(RxFailure::Length(0)))
    );
    assert_eq!(chip.borrow().fifo_reads, 0);
}

#[test]
fn the_rdf_tone_is_altos_tone_and_packets_come_back_after() {
    let (chip, mut d) = configured(RadioConfig::DEFAULT);
    assert_eq!(block_on(d.rdf(500)), Ok(()));
    {
        let c = chip.borrow();
        let mut want = vec![n(0x2E, 125)];
        want.extend_from_slice(&ALTOS_RDF_SETUP);
        assert_eq!(c.writes, want);
        assert_eq!(c.sent, vec![vec![0x55; 125]]);
        // 8 ms of sync and 500 ms of tone, half again, plus 10 ms.
        assert_eq!(c.waits, vec![772]);
        assert_eq!(c.main, Main::Sleep);
    }
    chip.borrow_mut().clear_log();
    assert_eq!(block_on(d.transmit(&packet(9))), Ok(()));
    let c = chip.borrow();
    let mut want = vec![n(0x2E, 32)];
    want.extend_from_slice(&ALTOS_PACKET_SETUP);
    want.extend_from_slice(&ALTOS_PACKET_38400);
    assert_eq!(c.writes, want);
}

#[test]
fn the_cw_test_is_altos_test_mode_and_ends_in_sleep() {
    let (chip, mut d) = configured(RadioConfig::DEFAULT);
    assert_eq!(block_on(d.cw_test(1_500)), Ok(()));
    {
        let c = chip.borrow();
        let mut want = vec![n(0x2E, 0xFF), n(0x01, 0x02)];
        want.extend_from_slice(&ALTOS_TEST_SETUP);
        want.push(n(0x28, 0x40)); // PKT_CFG0: infinite length
        assert_eq!(c.writes, want);
        assert_eq!(c.sent, vec![Vec::<u8>::new()]);
        assert!(c.delay_ns >= 1_500_000_000);
        assert!(c.waits.is_empty());
        let s = &c.strobes;
        let stx = s.iter().position(|&b| b == STX).unwrap();
        assert_eq!(s[stx + 1], SIDLE);
        assert_eq!(c.main, Main::Sleep);
    }
    chip.borrow_mut().clear_log();
    assert_eq!(block_on(d.transmit(&packet(10))), Ok(()));
    let c = chip.borrow();
    let mut want = vec![n(0x2E, 32)];
    want.extend_from_slice(&ALTOS_PACKET_SETUP);
    want.extend_from_slice(&ALTOS_PACKET_38400);
    want.push(n(0x01, 0x06));
    want.push(n(0x28, 0x00));
    assert_eq!(c.writes, want);
}

#[test]
fn a_register_lost_in_sleep_is_caught_on_wake() {
    let (chip, mut d) = configured(RadioConfig::DEFAULT);
    chip.borrow_mut().poke(Reg::SYNC_CFG1, 0x00);
    assert_eq!(
        block_on(d.transmit(&packet(11))),
        Err(Error::Readback(Mismatch {
            reg: Reg::SYNC_CFG1,
            expected: 0x4B,
            found: 0x00
        }))
    );
    {
        let c = chip.borrow();
        assert!(c.sent.is_empty(), "nothing goes out on a bad configuration");
        assert_eq!(c.main, Main::Sleep);
        assert_eq!(c.resets, 0);
    }
    // The firmware resets; then all is well again.
    assert_eq!(block_on(d.hard_reset()), Ok(PartNumber::Cc1200));
    assert_eq!(chip.borrow().resets, 1);
    assert_eq!(block_on(d.transmit(&packet(11))), Ok(()));
}

#[test]
fn an_extended_register_mismatch_is_named() {
    let (chip, mut d) = configured(RadioConfig::DEFAULT);
    chip.borrow_mut().poke(Reg::FREQ0, 0x00);
    assert_eq!(
        block_on(d.wake()),
        Err(Error::Readback(Mismatch {
            reg: Reg::FREQ0,
            expected: 0xE5,
            found: 0x00
        }))
    );
}

#[test]
fn a_write_that_does_not_stick_fails_configure() {
    let chip = Chip::new();
    chip.borrow_mut().stuck = Some(Reg::PREAMBLE_CFG0);
    let mut d = driver(&chip, RadioConfig::DEFAULT);
    assert_eq!(
        block_on(d.init()),
        Err(Error::Readback(Mismatch {
            reg: Reg::PREAMBLE_CFG0,
            expected: 0x8F,
            found: 0x00
        }))
    );
    assert!(!d.is_configured());
    assert_eq!(chip.borrow().resets, 2);
}

#[test]
fn a_chip_that_never_answers_ends_in_reset_and_an_error() {
    let chip = Chip::new();
    {
        let mut c = chip.borrow_mut();
        c.dead = true;
        c.reset_revives = false;
    }
    let mut d = driver(&chip, RadioConfig::DEFAULT);
    assert_eq!(
        block_on(d.init()),
        Err(Error::Timeout {
            op: Op::Configure,
            wait: Wait::Ready
        })
    );
    {
        let c = chip.borrow();
        assert_eq!(c.resets, 2);
        assert_eq!(c.transactions, 2 * usize::from(WAKE_POLLS));
    }
    // Every operation after it tries again, and is just as bounded.
    for _ in 0..3 {
        chip.borrow_mut().clear_log();
        assert!(block_on(d.transmit(&packet(12))).is_err());
        let c = chip.borrow();
        assert_eq!(c.resets, 2);
        assert!(c.sent.is_empty());
        assert!(c.transactions <= 2 * usize::from(WAKE_POLLS));
    }
}

#[test]
fn a_chip_that_dies_mid_packet_is_reset() {
    let (chip, mut d) = configured(RadioConfig::DEFAULT);
    {
        let mut c = chip.borrow_mut();
        c.reset_revives = false;
        c.edges.push_back(Edge::Die);
    }
    assert_eq!(
        block_on(d.transmit(&packet(13))),
        Err(Error::Timeout {
            op: Op::Transmit,
            wait: Wait::EndOfPacket
        })
    );
    assert!(!d.is_configured());
    let c = chip.borrow();
    assert_eq!(c.resets, 2);
    assert!(c.transactions < usize::from(MAX_STEPS));
}

#[test]
fn a_chip_that_comes_back_after_reset_is_reconfigured() {
    let (chip, mut d) = configured(RadioConfig::DEFAULT);
    chip.borrow_mut().edges.push_back(Edge::Die);
    assert_eq!(
        block_on(d.transmit(&packet(14))),
        Err(Error::Timeout {
            op: Op::Transmit,
            wait: Wait::EndOfPacket
        })
    );
    assert!(d.is_configured());
    assert_eq!(chip.borrow().resets, 1);
    assert_eq!(block_on(d.transmit(&packet(14))), Ok(()));
}

#[test]
fn a_bus_error_is_handled_like_a_dead_chip() {
    let (chip, mut d) = configured(RadioConfig::DEFAULT);
    chip.borrow_mut().bus_fail_after = Some(3);
    assert_eq!(
        block_on(d.transmit(&packet(15))),
        Err(Error::Bus { op: Op::Transmit })
    );
    assert!(!d.is_configured());
    let c = chip.borrow();
    assert_eq!(c.resets, 2);
    assert!(c.sent.is_empty());
}

#[test]
fn a_slow_wake_is_polled_and_a_dead_one_is_bounded() {
    let (chip, mut d) = configured(RadioConfig::DEFAULT);
    chip.borrow_mut().wake_polls = u32::from(WAKE_POLLS) - 1;
    assert_eq!(block_on(d.transmit(&packet(16))), Ok(()));
    assert!(chip.borrow().delay_ns >= u64::from(WAKE_POLLS) * u64::from(WAKE_HOLD_NS));

    let (chip, mut d) = configured(RadioConfig::DEFAULT);
    chip.borrow_mut().wake_polls = u32::from(WAKE_POLLS) + 5;
    assert_eq!(
        block_on(d.transmit(&packet(16))),
        Err(Error::Timeout {
            op: Op::Transmit,
            wait: Wait::Ready
        })
    );
    // RADIO_RST brings it back, as a reset needs only one poll.
    assert!(d.is_configured());
    assert_eq!(chip.borrow().main, Main::Sleep);
}

#[test]
fn sidle_is_strobed_a_bounded_number_of_times() {
    // AltOS strobes SIDLE until IDLE with no bound (ao_cc1200.c:234-242).
    let (chip, mut d) = configured(RadioConfig::DEFAULT);
    {
        let mut c = chip.borrow_mut();
        c.edges.push_back(Edge::TxStuck);
        c.sidle_ignored = 1_000;
    }
    assert_eq!(
        block_on(d.transmit(&packet(17))),
        Err(Error::Timeout {
            op: Op::Transmit,
            wait: Wait::Idle
        })
    );
    let c = chip.borrow();
    // One SIDLE in the prologue, the bound after the packet, one in the
    // configure after RADIO_RST (which ended the stuck TX).
    assert_eq!(
        c.strobes.iter().filter(|&&s| s == SIDLE).count(),
        usize::from(IDLE_STROBES) + 2
    );
    assert_eq!(c.resets, 1);
    assert_eq!(c.main, Main::Sleep);
    assert!(d.is_configured());
}

#[test]
fn a_calibration_that_never_ends_is_bounded() {
    let (chip, mut d) = configured(RadioConfig::DEFAULT);
    chip.borrow_mut().cal_polls = 1_000;
    assert_eq!(
        block_on(d.transmit(&packet(18))),
        Err(Error::Timeout {
            op: Op::Transmit,
            wait: Wait::Calibration
        })
    );
    let c = chip.borrow();
    assert!(
        c.strobes.iter().filter(|&&s| s == SNOP).count()
            <= 2 * usize::from(CAL_POLLS) + 2 * usize::from(WAKE_POLLS)
    );
    assert_eq!(
        c.sent.len(),
        1,
        "the packet went out before the epilogue failed"
    );
}

#[test]
fn sleep_and_wake_move_between_sleep_and_idle() {
    let (chip, mut d) = configured(RadioConfig::DEFAULT);
    assert_eq!(block_on(d.sleep()), Ok(()));
    assert_eq!(chip.borrow().transactions, 0, "already asleep");
    assert_eq!(block_on(d.wake()), Ok(()));
    assert_eq!(d.chip_state(), ChipState::Awake);
    assert_eq!(chip.borrow().main, Main::Idle);
    assert_eq!(block_on(d.sleep()), Ok(()));
    assert_eq!(d.chip_state(), ChipState::Asleep);
    assert_eq!(chip.borrow().main, Main::Sleep);
}

#[test]
fn a_new_configuration_applies_from_scratch() {
    let (chip, mut d) = configured(RadioConfig::DEFAULT);
    let config = RadioConfig {
        freq_khz: 435_000,
        rate: Rate::Baud9600,
        ..RadioConfig::DEFAULT
    };
    assert_eq!(d.set_config(config), Ok(()));
    assert!(!d.is_configured());
    assert_eq!(block_on(d.transmit(&packet(19))), Ok(()));
    let c = chip.borrow();
    assert!(c.strobes.contains(&SRES));
    assert_eq!(c.reg(Reg::FREQ0), 0xEF);
    assert_eq!(c.reg(Reg::SYMBOL_RATE2), 0x6F);
    assert_eq!(c.waits, vec![108]);
}

#[test]
fn a_chip_left_transmitting_by_an_mcu_reset_is_stopped_by_init() {
    // The MCU reset in the middle of a CW test: the chip is still in TX.
    let chip = Chip::new();
    chip.borrow_mut().main = Main::Tx;
    let mut d = driver(&chip, RadioConfig::DEFAULT);
    assert_eq!(block_on(d.init()), Ok(PartNumber::Cc1200));
    assert_eq!(chip.borrow().main, Main::Sleep);
}
