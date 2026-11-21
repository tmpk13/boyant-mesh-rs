//! The AS3935 driver against a fake chip: register file with auto
//! increment, INT cleared by reading register 0x03, the two direct
//! commands, calibration status that settles after some polls.

mod common;

use boyant_sensors::as3935::{
    self, As3935, CALIB_POLLS, Config, Distance, Error, Event, Interrupt, LcoDivider,
    choose_tun_cap, lco_hz_from_count,
};
use boyant_sensors::bus::{Classify, I2cFault};
use common::*;

#[derive(Clone, Copy, PartialEq, Eq)]
enum Calib {
    Done,
    TrcoNok,
    SrcoNok,
    Never,
}

struct As3935Model {
    r: Registers,
    /// INT bits the next read of 0x03 shows; the read clears them.
    int_pending: u8,
    reads_of_int: u32,
    nack_direct_data: bool,
    ignore_preset: bool,
    /// Register 0x01 reads 0 whatever was written.
    broken_threshold: bool,
    calib: Calib,
    /// Status reads after CALIB_RCO before the result shows.
    calib_reads: u32,
    calib_pending: Option<u32>,
    presets: u32,
    calibrations: u32,
    /// Values written to 0x08, in order.
    tune_writes: Vec<u8>,
    /// The loop's resonance at each TUN_CAP, Hz.
    resonance_hz: [u32; 16],
    /// Each time the LCO went onto IRQ: TUN_CAP and the count a 100 ms
    /// gate would see.
    lco_shown: Vec<(u8, u32)>,
}

impl As3935Model {
    fn new() -> Self {
        let mut m = Self {
            r: Registers::new(),
            int_pending: 0,
            reads_of_int: 0,
            nack_direct_data: false,
            ignore_preset: false,
            broken_threshold: false,
            calib: Calib::Done,
            calib_reads: 0,
            calib_pending: None,
            presets: 0,
            calibrations: 0,
            tune_writes: Vec::new(),
            // About 6 kHz lower per 8 pF step, from 545 kHz.
            resonance_hz: core::array::from_fn(|cap| 545_000 - 6_100 * cap as u32),
            lco_shown: Vec::new(),
        };
        m.preset();
        m
    }

    fn preset(&mut self) {
        let r = &mut self.r.regs;
        r[0x00] = 0x24;
        r[0x01] = 0x22;
        r[0x02] = 0xC2;
        r[0x03] = 0x00;
        r[0x08] = 0x00;
    }

    /// What the firmware's timer counts over `gate_ms` with the LCO shown.
    fn lco_count(&self, gate_ms: u32) -> Option<u32> {
        let tune = self.r.regs[0x08];
        if tune & 0x80 == 0 {
            return None;
        }
        let div = 16u32 << (self.r.regs[0x03] >> 6);
        let hz = self.resonance_hz[usize::from(tune & 0x0F)];
        Some((u64::from(hz) * u64::from(gate_ms) / 1000 / u64::from(div)) as u32)
    }

    fn store(&mut self, reg: u8, value: u8) -> Result<(), I2cFault> {
        match reg {
            0x3C if value == as3935::DIRECT_COMMAND => {
                self.presets += 1;
                if !self.ignore_preset {
                    self.preset();
                }
                if self.nack_direct_data {
                    return Err(I2cFault::NackData);
                }
            }
            0x3D if value == as3935::DIRECT_COMMAND => {
                self.calibrations += 1;
                self.r.regs[0x3A] = 0;
                self.r.regs[0x3B] = 0;
                self.calib_pending = Some(self.calib_reads);
                if self.nack_direct_data {
                    return Err(I2cFault::NackData);
                }
            }
            0x03 => self.r.regs[0x03] = value & 0xF0,
            0x08 => {
                self.tune_writes.push(value);
                self.r.regs[0x08] = value;
                if let Some(count) = self.lco_count(100) {
                    self.lco_shown.push((value & 0x0F, count));
                }
            }
            0x01 if self.broken_threshold => self.r.regs[0x01] = 0,
            other => self.r.regs[usize::from(other)] = value,
        }
        Ok(())
    }
}

impl Model for As3935Model {
    fn answers(&self, address: u8) -> bool {
        address == as3935::ADDRESS
    }

    fn write(&mut self, _address: u8, data: &[u8]) -> Result<(), I2cFault> {
        let (&first, rest) = data.split_first().ok_or(I2cFault::NackData)?;
        self.r.pointer = first;
        for &v in rest {
            let reg = self.r.pointer;
            self.store(reg, v)?;
            self.r.pointer = reg.wrapping_add(1);
        }
        Ok(())
    }

    fn read(&mut self, _address: u8, buf: &mut [u8]) -> Result<(), I2cFault> {
        let start = self.r.pointer;
        let end = usize::from(start) + buf.len();
        if usize::from(start) <= 0x3A
            && end > 0x3A
            && let Some(n) = self.calib_pending
        {
            if n == 0 {
                let (t, s) = match self.calib {
                    Calib::Done => (0x80, 0x80),
                    Calib::TrcoNok => (0x40, 0x80),
                    Calib::SrcoNok => (0x80, 0x40),
                    Calib::Never => (0, 0),
                };
                self.r.regs[0x3A] = t;
                self.r.regs[0x3B] = s;
                if self.calib != Calib::Never {
                    self.calib_pending = None;
                }
            } else {
                self.calib_pending = Some(n - 1);
            }
        }
        let covers_int = usize::from(start) <= 0x03 && end > 0x03;
        if covers_int {
            self.reads_of_int += 1;
            self.r.regs[0x03] = (self.r.regs[0x03] & 0xF0) | self.int_pending;
        }
        self.r.read_into(buf);
        if covers_int {
            self.int_pending = 0;
            self.r.regs[0x03] &= 0xF0;
        }
        Ok(())
    }
}

/// A chip and a driver configured for a balloon with TUN_CAP 7.
fn configured() -> (FakeBus<As3935Model>, FakeDelay) {
    let mut bus = FakeBus::new(As3935Model::new());
    let mut delay = FakeDelay::default();
    let mut chip = As3935::new(&mut bus, &mut delay);
    block_on(chip.preset_default()).unwrap();
    let cfg = Config {
        tun_cap: 7,
        ..Config::BALLOON
    };
    block_on(chip.configure(&cfg)).unwrap();
    chip.release();
    bus.log.clear();
    bus.dev.reads_of_int = 0;
    bus.dev.tune_writes.clear();
    delay.waits_ns.clear();
    (bus, delay)
}

#[test]
fn preset_then_configure_for_a_balloon() {
    let mut bus = FakeBus::new(As3935Model::new());
    bus.dev.r.regs[0x00] = 0x3F; // whatever an earlier run left
    let mut delay = FakeDelay::default();
    let mut chip = As3935::new(&mut bus, &mut delay);
    block_on(chip.preset_default()).unwrap();
    let cfg = Config {
        tun_cap: 7,
        ..Config::BALLOON
    };
    block_on(chip.configure(&cfg)).unwrap();
    chip.release();

    assert_eq!(bus.dev.presets, 1);
    let r = &bus.dev.r.regs;
    // Outdoor gain 01110 in bits 5:1; NF_LEV 2, WDTH 2; reserved bit 7 and
    // CL_STAT set, one strike, SREJ 2; disturbers masked; TUN_CAP 7.
    assert_eq!(
        [r[0x00], r[0x01], r[0x02], r[0x03], r[0x08]],
        [0x1C, 0x22, 0xC2, 0x20, 0x07]
    );
    assert_eq!(
        bus.writes(),
        [
            vec![0x3C, 0x96],
            vec![0x00],
            vec![0x00, 0x1C, 0x22, 0xC2, 0x20],
            vec![0x08, 0x07],
            vec![0x00],
            vec![0x08],
        ]
    );
    // Every read is address, repeated START, data: one transaction.
    for t in bus
        .log
        .iter()
        .filter(|t| t.ops.iter().any(|o| matches!(o, Op::Read(_))))
    {
        assert!(matches!(t.ops.as_slice(), [Op::Write(w), Op::Read(_)] if w.len() == 1));
    }
    assert_eq!(delay.waits_ms(), [2]);
}

#[test]
fn preset_tolerates_a_nacked_data_byte_but_not_absence() {
    let mut bus = FakeBus::new(As3935Model::new());
    bus.dev.nack_direct_data = true;
    let mut delay = FakeDelay::default();
    let mut chip = As3935::new(&mut bus, &mut delay);
    assert_eq!(block_on(chip.preset_default()), Ok(()));
    chip.release();

    bus.fail_nth(0, I2cFault::NackUnknown);
    let mut chip = As3935::new(&mut bus, &mut delay);
    assert_eq!(
        block_on(chip.preset_default()),
        Ok(()),
        "verified by the read-back"
    );
    chip.release();

    // A missing chip NACKs its address; the read-back fails too.
    bus.fail_nth(0, I2cFault::NackAddress);
    let mut chip = As3935::new(&mut bus, &mut delay);
    assert_eq!(
        block_on(chip.preset_default()),
        Err(Error::I2c(I2cFault::NackAddress))
    );
    chip.release();

    // A NACK the peripheral cannot place, then a missing chip on the read.
    bus.fail_nth(0, I2cFault::NackUnknown);
    bus.fail_nth(1, I2cFault::NackAddress);
    let mut chip = As3935::new(&mut bus, &mut delay);
    assert_eq!(
        block_on(chip.preset_default()),
        Err(Error::I2c(I2cFault::NackAddress))
    );
    chip.release();

    bus.stuck = Some(I2cFault::Timeout);
    let mut chip = As3935::new(&mut bus, &mut delay);
    let e = block_on(chip.preset_default()).unwrap_err();
    assert_eq!(e, Error::I2c(I2cFault::Timeout));
    assert_eq!(e.fault(), I2cFault::Timeout);
}

#[test]
fn read_back_mismatches_are_reported() {
    let mut bus = FakeBus::new(As3935Model::new());
    bus.dev.ignore_preset = true;
    bus.dev.r.regs[0x00] = 0x1D;
    let mut delay = FakeDelay::default();
    let mut chip = As3935::new(&mut bus, &mut delay);
    let e = block_on(chip.preset_default()).unwrap_err();
    assert_eq!(
        e,
        Error::Verify {
            register: 0x00,
            expected: 0x24,
            read: 0x1D
        }
    );
    assert_eq!(e.fault(), I2cFault::Integrity);
    chip.release();

    let mut bus = FakeBus::new(As3935Model::new());
    bus.dev.broken_threshold = true;
    let mut chip = As3935::new(&mut bus, &mut delay);
    let e = block_on(chip.configure(&Config::BALLOON)).unwrap_err();
    assert_eq!(
        e,
        Error::Verify {
            register: 0x01,
            expected: 0x22,
            read: 0x00
        }
    );
}

#[test]
fn configure_clamps_out_of_range_fields() {
    let mut bus = FakeBus::new(As3935Model::new());
    let mut delay = FakeDelay::default();
    let mut chip = As3935::new(&mut bus, &mut delay);
    let cfg = Config {
        afe: as3935::AfeGain::Indoor,
        noise_floor: 200,
        watchdog: 99,
        spike_rejection: 16,
        min_lightning: as3935::MinLightning::Sixteen,
        mask_disturber: false,
        tun_cap: 40,
    };
    block_on(chip.configure(&cfg)).unwrap();
    chip.release();
    let r = &bus.dev.r.regs;
    assert_eq!(
        [r[0x00], r[0x01], r[0x02], r[0x03], r[0x08]],
        [0x24, 0x7F, 0xFF, 0x00, 0x0F]
    );
}

#[test]
fn calibrate_rco_follows_the_datasheet_procedure() {
    let (mut bus, mut delay) = configured();
    bus.dev.calib_reads = 2;
    let mut chip = As3935::new(&mut bus, &mut delay);
    // A fresh driver starts from the power-on copies: configure again so it
    // knows TUN_CAP, as the firmware does at every boot.
    let cfg = Config {
        tun_cap: 7,
        ..Config::BALLOON
    };
    block_on(chip.configure(&cfg)).unwrap();
    block_on(chip.calibrate_rco()).unwrap();
    chip.release();
    assert_eq!(bus.dev.calibrations, 1);
    let w = bus.writes();
    let from = w.iter().position(|x| x == &[0x3D, 0x96]).unwrap();
    // CALIB_RCO, DISP_SRCO on with TUN_CAP kept, off again, then status
    // polls until both done bits.
    assert_eq!(
        w[from..],
        [
            vec![0x3D, 0x96],
            vec![0x08, 0x47],
            vec![0x08, 0x07],
            vec![0x3A],
            vec![0x3A],
            vec![0x3A]
        ]
    );
    assert_eq!(bus.dev.tune_writes, [0x07, 0x47, 0x07]);
    assert_eq!(delay.waits_ms(), [2, 1, 1]);
}

#[test]
fn calibration_failures_and_a_calibration_that_never_finishes() {
    for (calib, want) in [
        (
            Calib::TrcoNok,
            Error::CalibrationFailed {
                trco: true,
                srco: false,
            },
        ),
        (
            Calib::SrcoNok,
            Error::CalibrationFailed {
                trco: false,
                srco: true,
            },
        ),
        (Calib::Never, Error::CalibrationTimeout),
    ] {
        let (mut bus, mut delay) = configured();
        bus.dev.calib = calib;
        let mut chip = As3935::new(&mut bus, &mut delay);
        let e = block_on(chip.calibrate_rco()).unwrap_err();
        assert_eq!(e, want);
        chip.release();
        let polls = bus
            .writes()
            .iter()
            .filter(|w| w.as_slice() == [0x3A])
            .count();
        if calib == Calib::Never {
            assert_eq!(polls, usize::from(CALIB_POLLS));
            assert_eq!(e.fault(), I2cFault::Stalled);
            // 2 ms with DISP_SRCO, then 1 ms between polls, none after the last.
            assert_eq!(delay.total_ms(), 2 + u64::from(CALIB_POLLS) - 1);
        } else {
            assert_eq!(polls, 1);
            assert_eq!(e.fault(), I2cFault::Integrity);
        }
    }
}

#[test]
fn read_event_waits_then_reads_one_burst_from_int() {
    let (mut bus, mut delay) = configured();
    bus.dev.int_pending = 0x08;
    bus.dev.r.regs[0x04] = 0x34;
    bus.dev.r.regs[0x05] = 0x12;
    bus.dev.r.regs[0x06] = 0xE5; // bits 7:5 reserved
    bus.dev.r.regs[0x07] = 0x0E;
    let mut chip = As3935::new(&mut bus, &mut delay);
    let ev = block_on(chip.read_event()).unwrap();
    assert_eq!(
        ev,
        Event {
            interrupt: Interrupt::Lightning,
            energy: 0x05_1234,
            distance: Distance::Km(14),
        }
    );
    // The read cleared INT: the next event read sees nothing new.
    let ev = block_on(chip.read_event()).unwrap();
    assert_eq!(ev.interrupt, Interrupt::DistanceChanged);
    chip.release();
    assert_eq!(delay.waits_ms(), [2, 2]);
    assert_eq!(bus.log.len(), 2);
    assert_eq!(bus.log[0].ops[0], Op::Write(vec![0x03]));
    assert!(matches!(&bus.log[0].ops[1], Op::Read(r) if r.len() == 5));
}

#[test]
fn noise_and_disturber_events_decode() {
    let (mut bus, mut delay) = configured();
    let mut chip_events = Vec::new();
    for int in [0x01, 0x04] {
        bus.dev.int_pending = int;
        bus.dev.r.regs[0x07] = 0x3F;
        let mut chip = As3935::new(&mut bus, &mut delay);
        chip_events.push(block_on(chip.read_event()).unwrap());
    }
    assert_eq!(chip_events[0].interrupt, Interrupt::NoiseHigh);
    assert_eq!(chip_events[1].interrupt, Interrupt::Disturber);
    assert_eq!(chip_events[1].distance, Distance::OutOfRange);
}

#[test]
fn nothing_but_read_event_reads_register_0x03() {
    let (mut bus, mut delay) = configured();
    bus.dev.int_pending = 0x08; // a strike waits
    let mut chip = As3935::new(&mut bus, &mut delay);
    block_on(chip.display_lco(3, LcoDivider::Div32)).unwrap();
    block_on(chip.stop_display()).unwrap();
    block_on(chip.set_tun_cap(9)).unwrap();
    block_on(chip.clear_statistics()).unwrap();
    block_on(chip.power_down()).unwrap();
    assert_eq!(block_on(chip.distance()), Ok(Distance::Unlisted(0)));
    chip.release();
    assert_eq!(bus.dev.reads_of_int, 0);
    assert_eq!(bus.dev.int_pending, 0x08, "the strike is still there");
    let mut chip = As3935::new(&mut bus, &mut delay);
    assert_eq!(
        block_on(chip.read_event()).unwrap().interrupt,
        Interrupt::Lightning
    );
}

#[test]
fn display_lco_sets_the_divider_and_the_cap_then_stops() {
    let (mut bus, mut delay) = configured();
    let mut chip = As3935::new(&mut bus, &mut delay);
    block_on(chip.configure(&Config::BALLOON)).unwrap();
    block_on(chip.display_lco(5, LcoDivider::Div16)).unwrap();
    block_on(chip.display_lco(5, LcoDivider::Div128)).unwrap();
    block_on(chip.stop_display()).unwrap();
    chip.release();
    let w = bus.writes();
    let from = w.len() - 5;
    // MASK_DIST stays set in 0x03 while the divider changes.
    assert_eq!(
        w[from..],
        [
            vec![0x03, 0x20],
            vec![0x08, 0x85],
            vec![0x03, 0xE0],
            vec![0x08, 0x85],
            vec![0x08, 0x05]
        ]
    );
    // The LCO start-up after each display.
    assert_eq!(delay.waits_ms(), [2, 2]);
}

#[test]
fn the_whole_tuning_procedure() {
    // What the firmware does: configure, show the LCO for each setting and
    // count it over a 100 ms gate (the fake records the counts), choose,
    // set the choice, calibrate.
    let mut bus = FakeBus::new(As3935Model::new());
    let mut delay = FakeDelay::default();
    let mut chip = As3935::new(&mut bus, &mut delay);
    block_on(chip.preset_default()).unwrap();
    block_on(chip.configure(&Config::BALLOON)).unwrap();
    for cap in 0..16u8 {
        block_on(chip.display_lco(cap, LcoDivider::Div16)).unwrap();
    }
    block_on(chip.stop_display()).unwrap();
    chip.release();
    assert_eq!(bus.dev.lco_shown.len(), 16);
    let mut measured = [None; 16];
    for &(cap, count) in &bus.dev.lco_shown {
        measured[usize::from(cap)] = Some(lco_hz_from_count(count, LcoDivider::Div16, 100));
    }
    let tuning = choose_tun_cap(&measured).unwrap();
    // 545 kHz less 6.1 kHz per step comes closest to 500 kHz at step 7,
    // 502.3 kHz; one count of the divided signal is 160 Hz.
    assert_eq!(tuning.tun_cap, 7);
    assert!(tuning.within_tolerance);
    assert!(
        (tuning.error_hz - 2_300).abs() <= 160,
        "{}",
        tuning.error_hz
    );

    let mut chip = As3935::new(&mut bus, &mut delay);
    block_on(chip.set_tun_cap(tuning.tun_cap)).unwrap();
    block_on(chip.calibrate_rco()).unwrap();
    chip.release();
    assert_eq!(bus.dev.r.regs[0x08], 0x07);
    assert_eq!(
        bus.dev.r.regs[0x03], 0x20,
        "MASK_DIST kept through the tuning"
    );
    assert_eq!(bus.dev.lco_count(100), None, "the LCO is off IRQ");
}

#[test]
fn power_down_and_up_recalibrates() {
    let (mut bus, mut delay) = configured();
    let mut chip = As3935::new(&mut bus, &mut delay);
    block_on(chip.configure(&Config::BALLOON)).unwrap();
    block_on(chip.power_down()).unwrap();
    chip.release();
    assert_eq!(bus.dev.r.regs[0x00], 0x1D);
    let mut chip = As3935::new(&mut bus, &mut delay);
    block_on(chip.configure(&Config::BALLOON)).unwrap();
    block_on(chip.power_down()).unwrap();
    block_on(chip.power_up()).unwrap();
    chip.release();
    assert_eq!(bus.dev.r.regs[0x00], 0x1C);
    assert_eq!(bus.dev.calibrations, 1);
}

#[test]
fn clear_statistics_toggles_high_low_high() {
    let (mut bus, mut delay) = configured();
    let mut chip = As3935::new(&mut bus, &mut delay);
    block_on(chip.configure(&Config::BALLOON)).unwrap();
    block_on(chip.clear_statistics()).unwrap();
    chip.release();
    let w = bus.writes();
    assert_eq!(
        w[w.len() - 3..],
        [vec![0x02, 0xC2], vec![0x02, 0x82], vec![0x02, 0xC2]]
    );
}

#[test]
fn a_stuck_bus_ends_every_operation_at_its_first_transaction() {
    let (mut bus, mut delay) = configured();
    bus.stuck = Some(I2cFault::ArbitrationLoss);
    let mut chip = As3935::new(&mut bus, &mut delay);
    let want = Err(Error::I2c(I2cFault::ArbitrationLoss));
    assert_eq!(block_on(chip.configure(&Config::BALLOON)), want);
    assert_eq!(block_on(chip.calibrate_rco()), want);
    assert_eq!(block_on(chip.read_event()).map(|_| ()), want);
    assert_eq!(block_on(chip.display_lco(0, LcoDivider::Div16)), want);
    chip.release();
    assert_eq!(bus.log.len(), 4);
}
