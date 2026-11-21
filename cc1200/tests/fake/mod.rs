//! A CC1200 in memory, for driving the real driver on the host.
//!
//! It speaks the chip's SPI protocol byte by byte (SWRU346B section 3:
//! header byte with read and burst bits, the 0x2F prefix for the extended
//! space, strobes 0x30 to 0x3D, the FIFO at 0x3F, a status byte shifted out
//! with every header), keeps a register file, both FIFOs and the main
//! state, and plays scripted events when the driver waits on GPIO2. One
//! `Rc<RefCell<Chip>>` is shared by the SPI device, the reset pin, the
//! GPIO2 line and the delay the driver is given, so a test can script the
//! chip and inspect what the driver did to it.

#![allow(dead_code)]

use std::cell::RefCell;
use std::collections::VecDeque;
use std::convert::Infallible;
use std::rc::Rc;
use std::vec::Vec;

use boyant_cc1200::Gpio2;
use boyant_cc1200::regs::{Reg, marc_status1};
use embedded_hal::digital::{ErrorType as PinErrorType, OutputPin};
use embedded_hal_async::delay::DelayNs;
use embedded_hal_async::spi::{self, Operation, SpiDevice};

/// The main state as the status byte reports it, plus SLEEP.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Main {
    Sleep,
    Idle,
    Rx,
    Tx,
    Calibrate,
    RxFifoError,
    TxFifoError,
}

impl Main {
    fn code(self) -> u8 {
        match self {
            Main::Sleep | Main::Idle => 0,
            Main::Rx => 1,
            Main::Tx => 2,
            Main::Calibrate => 4,
            Main::RxFifoError => 6,
            Main::TxFifoError => 7,
        }
    }
}

/// What happens when the driver waits on GPIO2.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Edge {
    /// The packet went out: GPIO2 falls, the chip returns to IDLE
    /// (TXOFF_MODE), MARC_STATUS1 reads TX_FINISHED.
    TxDone,
    /// The TX FIFO ran dry mid-packet: GPIO2 falls, the chip sits in
    /// TX_FIFO_ERR until SFTX.
    TxUnderflow,
    /// GPIO2 falls but the chip stays in TX.
    TxStuck,
    /// A packet arrived: GPIO2 falls, 32 bytes, the RSSI and the status
    /// byte in the RX FIFO, MARC_STATUS1 = `marc`, the chip in IDLE.
    Rx {
        data: [u8; 32],
        rssi: i8,
        status: u8,
        marc: u8,
    },
    /// The receive failed: GPIO2 falls, MARC_STATUS1 = `marc`, the chip
    /// goes to `state`.
    RxFail { marc: u8, state: Main },
    /// No edge before the timeout.
    Silence,
    /// No edge before the timeout, but a sync word came: MODEM_STATUS1 bit
    /// 7 set and GPIO2 high.
    SyncSeen,
    /// No edge, and the chip stops answering from now on.
    Die,
}

/// The chip and everything the test can script or inspect.
pub struct Chip {
    pub normal: [u8; 0x2F],
    pub extended: [u8; 256],
    pub main: Main,
    pub tx_fifo: Vec<u8>,
    pub rx_fifo: VecDeque<u8>,
    pub partnumber: u8,
    pub marc: u8,
    /// MARC_STATUS1 values to answer before `marc`, one per read.
    pub marc_script: VecDeque<u8>,
    pub modem_status1: u8,
    pub gpio2_high: bool,
    /// Low nibble of every status byte: reserved bits the driver must
    /// ignore.
    pub status_low: u8,
    /// Polls (sessions) a wake from SLEEP takes before CHIP_RDYn falls.
    pub wake_polls: u32,
    waking: u32,
    /// Polls SCAL takes before the chip is back in IDLE.
    pub cal_polls: u32,
    calibrating: u32,
    /// Polls before CHIP_RDYn falls after SRES or RADIO_RST.
    pub reset_polls: u32,
    /// SIDLE strobes ignored before one takes.
    pub sidle_ignored: u32,
    /// MISO stuck high: every byte reads 0xFF and nothing is executed.
    pub dead: bool,
    /// Whether RADIO_RST brings a dead chip back.
    pub reset_revives: bool,
    /// Fail every SPI transaction from this count on.
    pub bus_fail_after: Option<usize>,
    /// A register whose writes do not stick.
    pub stuck: Option<Reg>,
    /// Every single-register read, in order.
    pub reads: Vec<Reg>,
    /// Scripted GPIO2 events, one per wait.
    pub edges: VecDeque<Edge>,
    in_reset: bool,
    spwd_pending: bool,

    // What the driver did.
    pub writes: Vec<(Reg, u8)>,
    pub strobes: Vec<u8>,
    pub transactions: usize,
    pub waits: Vec<u32>,
    pub resets: usize,
    pub delay_ns: u64,
    /// The TX FIFO's contents at each STX.
    pub sent: Vec<Vec<u8>>,
    /// Bursts read from the RX FIFO.
    pub fifo_reads: usize,
}

impl Chip {
    pub fn new() -> Rc<RefCell<Chip>> {
        let mut extended = [0u8; 256];
        extended[0x8F] = 0x20;
        Rc::new(RefCell::new(Chip {
            normal: [0; 0x2F],
            extended,
            main: Main::Idle,
            tx_fifo: Vec::new(),
            rx_fifo: VecDeque::new(),
            partnumber: 0x20,
            marc: 0,
            marc_script: VecDeque::new(),
            modem_status1: 0,
            gpio2_high: false,
            status_low: 0x0F,
            wake_polls: 2,
            waking: 0,
            cal_polls: 2,
            calibrating: 0,
            reset_polls: 1,
            sidle_ignored: 0,
            dead: false,
            reset_revives: true,
            bus_fail_after: None,
            stuck: None,
            reads: Vec::new(),
            edges: VecDeque::new(),
            in_reset: false,
            spwd_pending: false,
            writes: Vec::new(),
            strobes: Vec::new(),
            transactions: 0,
            waits: Vec::new(),
            resets: 0,
            delay_ns: 0,
            sent: Vec::new(),
            fifo_reads: 0,
        }))
    }

    /// Forget what the driver did so far.
    pub fn clear_log(&mut self) {
        self.writes.clear();
        self.strobes.clear();
        self.transactions = 0;
        self.waits.clear();
        self.resets = 0;
        self.delay_ns = 0;
        self.sent.clear();
        self.fifo_reads = 0;
        self.reads.clear();
    }

    pub fn reg(&self, reg: Reg) -> u8 {
        match reg {
            Reg::Normal(a) => self.normal[usize::from(a)],
            Reg::Extended(a) => self.extended[usize::from(a)],
        }
    }

    /// Change a register behind the driver's back, as a chip that lost it
    /// in SLEEP would.
    pub fn poke(&mut self, reg: Reg, value: u8) {
        match reg {
            Reg::Normal(a) => self.normal[usize::from(a)] = value,
            Reg::Extended(a) => self.extended[usize::from(a)] = value,
        }
    }

    fn ready(&self) -> bool {
        !self.dead && !self.in_reset && self.main != Main::Sleep && self.waking == 0
    }

    fn status(&self) -> u8 {
        if self.dead {
            return 0xFF;
        }
        let rdy = if self.ready() { 0 } else { 0x80 };
        rdy | (self.main.code() << 4) | (self.status_low & 0x0F)
    }

    /// Registers back to defaults, IDLE, FIFOs empty.
    fn reset_registers(&mut self) {
        self.normal = [0; 0x2F];
        let part = self.partnumber;
        self.extended = [0; 256];
        self.extended[0x8F] = part;
        self.main = Main::Idle;
        self.tx_fifo.clear();
        self.rx_fifo.clear();
        self.marc = 0;
        self.modem_status1 = 0;
        self.gpio2_high = false;
        self.calibrating = 0;
        self.waking = self.reset_polls;
    }

    fn strobe(&mut self, s: u8) {
        self.strobes.push(s);
        match s {
            0x30 => self.reset_registers(),
            0x33 => {
                if self.main == Main::Idle {
                    self.main = Main::Calibrate;
                    self.calibrating = self.cal_polls;
                }
            }
            0x34 => {
                if self.main == Main::Idle {
                    self.main = Main::Rx;
                    self.modem_status1 = 0;
                }
            }
            0x35 => {
                if self.main == Main::Idle {
                    self.main = Main::Tx;
                    self.sent.push(self.tx_fifo.clone());
                }
            }
            0x36 => {
                if self.sidle_ignored > 0 {
                    self.sidle_ignored -= 1;
                } else if !matches!(self.main, Main::RxFifoError | Main::TxFifoError) {
                    // SIDLE does not leave the FIFO error states; only the
                    // flush strobes do (SWRU346B section 8.3).
                    self.main = Main::Idle;
                    self.gpio2_high = false;
                }
            }
            0x39 => self.spwd_pending = true,
            0x3A => match self.main {
                Main::Idle => self.rx_fifo.clear(),
                Main::RxFifoError => {
                    self.rx_fifo.clear();
                    self.main = Main::Idle;
                }
                _ => {}
            },
            0x3B => match self.main {
                Main::Idle => self.tx_fifo.clear(),
                Main::TxFifoError => {
                    self.tx_fifo.clear();
                    self.main = Main::Idle;
                }
                _ => {}
            },
            _ => {}
        }
    }

    fn read_reg(&mut self, reg: Reg) -> u8 {
        match reg {
            Reg::Extended(0x94) => match self.marc_script.pop_front() {
                Some(v) => v,
                None => self.marc,
            },
            Reg::Extended(0x92) => self.modem_status1,
            Reg::Extended(0xD7) => self.rx_fifo.len() as u8,
            Reg::Extended(0x8F) => self.partnumber,
            other => self.reg(other),
        }
    }

    fn write_reg(&mut self, reg: Reg, value: u8) {
        self.writes.push((reg, value));
        let writable = match reg {
            Reg::Normal(a) => a <= 0x2E,
            Reg::Extended(a) => a <= 0x39,
        };
        if writable && self.stuck != Some(reg) {
            self.poke(reg, value);
        }
    }

    /// One CS-low session: the bytes the driver clocks, what the chip
    /// shifts back.
    fn session(&mut self, mosi: &[u8]) -> Vec<u8> {
        if self.dead {
            return std::vec![0xFF; mosi.len()];
        }
        if self.in_reset {
            return std::vec![0xFF; mosi.len()];
        }
        // CS falling wakes a sleeping chip; it takes a few polls.
        if self.main == Main::Sleep {
            self.main = Main::Idle;
            self.waking = self.wake_polls;
        }
        let mut miso = Vec::with_capacity(mosi.len());
        let Some(&header) = mosi.first() else {
            return miso;
        };
        let status = self.status();
        miso.push(status);
        if self.waking > 0 {
            // CHIP_RDYn still high: the chip ignores the transfer.
            self.waking -= 1;
            miso.resize(mosi.len(), 0xFF);
            return miso;
        }
        // A status poll during calibration counts toward its end.
        if self.main == Main::Calibrate {
            if self.calibrating > 0 {
                self.calibrating -= 1;
            }
            if self.calibrating == 0 {
                self.main = Main::Idle;
            }
        }
        let read = header & 0x80 != 0;
        let burst = header & 0x40 != 0;
        let addr = header & 0x3F;
        match addr {
            0x30..=0x3D => {
                self.strobe(addr);
                // A strobe has no data bytes.
                miso.resize(mosi.len(), status);
            }
            0x3F => {
                for &b in &mosi[1..] {
                    if read {
                        self.fifo_reads += 1;
                        match self.rx_fifo.pop_front() {
                            Some(v) => miso.push(v),
                            None => {
                                self.main = Main::RxFifoError;
                                miso.push(0);
                            }
                        }
                    } else {
                        self.tx_fifo.push(b);
                        miso.push(status);
                    }
                }
            }
            0x2F => {
                let Some(&ext) = mosi.get(1) else {
                    return miso;
                };
                miso.push(0);
                let mut a = ext;
                if read && !burst {
                    self.reads.push(Reg::Extended(a));
                }
                for &b in &mosi[2..] {
                    if read {
                        let v = self.read_reg(Reg::Extended(a));
                        miso.push(v);
                    } else {
                        self.write_reg(Reg::Extended(a), b);
                        miso.push(status);
                    }
                    if burst {
                        a = a.wrapping_add(1);
                    }
                }
            }
            _ => {
                let mut a = addr;
                if read && !burst {
                    self.reads.push(Reg::Normal(a));
                }
                for &b in &mosi[1..] {
                    if read {
                        let v = self.read_reg(Reg::Normal(a));
                        miso.push(v);
                    } else {
                        self.write_reg(Reg::Normal(a), b);
                        miso.push(status);
                    }
                    if burst && a < 0x2E {
                        a += 1;
                    }
                }
            }
        }
        miso
    }

    /// CS rising: SPWD acts now, and only from IDLE (SWRU346B 9.2).
    fn cs_high(&mut self) {
        if self.spwd_pending {
            self.spwd_pending = false;
            if self.main == Main::Idle {
                self.main = Main::Sleep;
                // Both FIFOs are flushed going to SLEEP (SWRU346B 3.2.4).
                self.tx_fifo.clear();
                self.rx_fifo.clear();
            }
        }
    }

    fn edge(&mut self, timeout_ms: u32) -> bool {
        self.waits.push(timeout_ms);
        if self.dead {
            return false;
        }
        let event = match self.edges.pop_front() {
            Some(e) => e,
            None => match self.main {
                Main::Tx => Edge::TxDone,
                _ => Edge::Silence,
            },
        };
        match event {
            Edge::TxDone => {
                if self.main != Main::Tx {
                    return false;
                }
                self.main = Main::Idle;
                self.tx_fifo.clear();
                self.marc = marc_status1::TX_FINISHED;
                true
            }
            Edge::TxStuck => true,
            Edge::TxUnderflow => {
                self.main = Main::TxFifoError;
                self.marc = marc_status1::TX_FIFO_UNDERFLOW;
                true
            }
            Edge::Rx {
                data,
                rssi,
                status,
                marc,
            } => {
                self.rx_fifo.extend(data);
                self.rx_fifo.push_back(rssi as u8);
                self.rx_fifo.push_back(status);
                self.marc = marc;
                self.main = Main::Idle;
                self.gpio2_high = false;
                true
            }
            Edge::RxFail { marc, state } => {
                self.marc = marc;
                self.main = state;
                self.gpio2_high = false;
                true
            }
            Edge::Silence => false,
            Edge::SyncSeen => {
                self.modem_status1 = 0x80;
                self.gpio2_high = true;
                false
            }
            Edge::Die => {
                self.dead = true;
                false
            }
        }
    }
}

/// The SPI device: chip select is part of each transaction.
pub struct FakeSpi(pub Rc<RefCell<Chip>>);

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BusError;

impl spi::Error for BusError {
    fn kind(&self) -> spi::ErrorKind {
        spi::ErrorKind::Other
    }
}

impl spi::ErrorType for FakeSpi {
    type Error = BusError;
}

impl SpiDevice for FakeSpi {
    async fn transaction(&mut self, operations: &mut [Operation<'_, u8>]) -> Result<(), BusError> {
        let mut chip = self.0.borrow_mut();
        chip.transactions += 1;
        if let Some(n) = chip.bus_fail_after
            && chip.transactions > n
        {
            return Err(BusError);
        }
        // Gather what is clocked out, run the session, hand back what came
        // in, in the same order.
        let mut mosi = Vec::new();
        for op in operations.iter() {
            match op {
                Operation::Read(buf) => mosi.extend(std::iter::repeat_n(0u8, buf.len())),
                Operation::Write(buf) => mosi.extend_from_slice(buf),
                Operation::Transfer(read, write) => {
                    let n = read.len().max(write.len());
                    for i in 0..n {
                        mosi.push(write.get(i).copied().unwrap_or(0));
                    }
                }
                Operation::TransferInPlace(buf) => mosi.extend_from_slice(buf),
                Operation::DelayNs(ns) => chip.delay_ns += u64::from(*ns),
            }
        }
        let miso = chip.session(&mosi);
        chip.cs_high();
        let mut at = 0;
        for op in operations.iter_mut() {
            match op {
                Operation::Read(buf) => {
                    for b in buf.iter_mut() {
                        *b = miso.get(at).copied().unwrap_or(0xFF);
                        at += 1;
                    }
                }
                Operation::Write(buf) => at += buf.len(),
                Operation::Transfer(read, write) => {
                    let n = read.len().max(write.len());
                    for i in 0..n {
                        if let Some(r) = read.get_mut(i) {
                            *r = miso.get(at).copied().unwrap_or(0xFF);
                        }
                        at += 1;
                    }
                }
                Operation::TransferInPlace(buf) => {
                    for b in buf.iter_mut() {
                        *b = miso.get(at).copied().unwrap_or(0xFF);
                        at += 1;
                    }
                }
                Operation::DelayNs(_) => {}
            }
        }
        Ok(())
    }
}

/// RADIO_RST, active low.
pub struct FakeReset(pub Rc<RefCell<Chip>>);

impl PinErrorType for FakeReset {
    type Error = Infallible;
}

impl OutputPin for FakeReset {
    fn set_low(&mut self) -> Result<(), Infallible> {
        self.0.borrow_mut().in_reset = true;
        Ok(())
    }

    fn set_high(&mut self) -> Result<(), Infallible> {
        let mut chip = self.0.borrow_mut();
        if chip.in_reset {
            chip.in_reset = false;
            chip.resets += 1;
            if chip.reset_revives {
                chip.dead = false;
            }
            chip.reset_registers();
        }
        Ok(())
    }
}

/// GPIO2.
pub struct FakeIrq(pub Rc<RefCell<Chip>>);

impl Gpio2 for FakeIrq {
    async fn wait_falling(&mut self, timeout_ms: u32) -> bool {
        self.0.borrow_mut().edge(timeout_ms)
    }

    fn is_high(&mut self) -> bool {
        self.0.borrow().gpio2_high
    }
}

/// A delay that only counts.
pub struct FakeDelay(pub Rc<RefCell<Chip>>);

impl DelayNs for FakeDelay {
    async fn delay_ns(&mut self, ns: u32) {
        self.0.borrow_mut().delay_ns += u64::from(ns);
    }
}

pub type Driver = boyant_cc1200::Cc1200<FakeSpi, FakeReset, FakeIrq, FakeDelay>;

/// A driver on a fresh fake chip.
pub fn driver(chip: &Rc<RefCell<Chip>>, config: boyant_cc1200::RadioConfig) -> Driver {
    boyant_cc1200::Cc1200::new(
        FakeSpi(chip.clone()),
        FakeReset(chip.clone()),
        FakeIrq(chip.clone()),
        FakeDelay(chip.clone()),
        config,
    )
    .expect("a valid configuration")
}
