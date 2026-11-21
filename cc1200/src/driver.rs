// Ported from AltOS 1.9.22 src/drivers/ao_cc1200.c, Copyright (C) 2012
// Keith Packard <keithp@keithp.com>; GPL-2.0-or-later.

//! The async driver: carries out what [`crate::policy::Sequencer`] decides,
//! over an `embedded-hal-async` SPI device, the reset pin, GPIO2 and a
//! delay. Every decision lives in the sequencer; this file only moves
//! bytes.

use core::convert::Infallible;

use embedded_hal::digital::OutputPin;
use embedded_hal_async::delay::DelayNs;
use embedded_hal_async::spi::{Operation, SpiDevice};

use crate::error::{Error, Wait};
use crate::policy::{
    Action, ChipState, MAX_STEPS, Obs, RESET_LOW_US, RX_BYTES, Request, SRES_HOLD_NS, Sequencer,
    Value, WAKE_HOLD_NS,
};
use crate::regs::{EXTENDED_PREFIX, FIFO, FIFO_SIZE, HEADER_BURST, HEADER_READ, Reg, Strobe};
use crate::setup::{
    EXTENDED_SPAN, Image, Mode, NORMAL_SPAN, PACKET_LEN, PartNumber, RDF_VALUE, RadioConfig,
    configure_writes, mode_writes,
};
use crate::timing::{packet_bound_ms, rdf_bound_ms};

/// The CC1200's GPIO2 line, which the configuration sets to PKT_SYNC_RXTX:
/// high from the sync word to the end of the packet (SWRU346B table 10,
/// `ao_cc1200.c:643`). The firmware implements it with an EXTI input and a
/// timer.
#[allow(async_fn_in_trait)]
pub trait Gpio2 {
    /// Wait at most `timeout_ms` for a falling edge; true if one came. Only
    /// edges after the call need count: the driver starts waiting right
    /// after the strobe that starts the packet.
    async fn wait_falling(&mut self, timeout_ms: u32) -> bool;

    /// The line's level now.
    fn is_high(&mut self) -> bool;
}

/// A received AltOS packet and what the chip appended to it (SWRU346B
/// tables 23 and 24).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct RxPacket {
    pub data: [u8; 32],
    /// Signal strength, dBm, with AGC_GAIN_ADJUST's offset applied; -128
    /// means the chip had no valid reading.
    pub rssi_dbm: i8,
    /// Link quality, 0 to 127; lower is better.
    pub lqi: u8,
    /// The CRC-16 matched.
    pub crc_ok: bool,
}

impl RxPacket {
    /// Split the 34 bytes the RX FIFO held: the packet, then the RSSI byte,
    /// then CRC_OK in bit 7 and the LQI in bits 6:0.
    pub fn from_fifo(bytes: &[u8; RX_BYTES as usize]) -> RxPacket {
        let mut data = [0u8; 32];
        for (d, s) in data.iter_mut().zip(bytes.iter()) {
            *d = *s;
        }
        let rssi = bytes.get(32).copied().unwrap_or(0x80);
        let status = bytes.get(33).copied().unwrap_or(0);
        RxPacket {
            data,
            rssi_dbm: rssi as i8,
            lqi: status & 0x7f,
            crc_ok: status & 0x80 != 0,
        }
    }
}

/// The longest RDF tone, ms: AltOS's AO_RDF_LENGTH_MS (`ao.h:284`), 125
/// bytes of the 128-byte FIFO at 4 ms a byte.
pub const RDF_MAX_MS: u16 = 500;

/// The bytes the RDF tone is made of.
const TONE: [u8; FIFO_SIZE] = [RDF_VALUE; FIFO_SIZE];

/// The CC1200 driver. Generic over the SPI device (which owns chip
/// select), the RADIO_RST pin (active low), GPIO2 and a delay.
///
/// Every operation ends with the chip in SLEEP, or in IDLE after
/// [`Cc1200::wake`], or reset by RADIO_RST after a fault, with the PA off,
/// on success and on every error.
pub struct Cc1200<SPI, RST, IRQ, D> {
    spi: SPI,
    rst: RST,
    irq: IRQ,
    delay: D,
    config: RadioConfig,
    chip: ChipState,
    part: Option<PartNumber>,
    /// What the chip should hold: every register written since the last
    /// reset.
    image: Image,
    /// AltOS's mode word and the last PKT_LEN written (`ao_cc1200.c:570`,
    /// `:694`).
    mode_bits: u16,
    pkt_len: u8,
    buf: [u8; RX_BYTES as usize],
}

impl<SPI, RST, IRQ, D> Cc1200<SPI, RST, IRQ, D>
where
    SPI: SpiDevice,
    RST: OutputPin<Error = Infallible>,
    IRQ: Gpio2,
    D: DelayNs,
{
    /// Take the parts. Releases RADIO_RST and talks to nothing else; call
    /// [`Cc1200::init`] to configure. Fails with [`Error::Invalid`] for a
    /// frequency outside 410 to 480 MHz or a calibration that puts the
    /// frequency word outside 24 bits.
    pub fn new(
        spi: SPI,
        mut rst: RST,
        irq: IRQ,
        delay: D,
        config: RadioConfig,
    ) -> Result<Self, Error> {
        config.freq_word().ok_or(Error::Invalid)?;
        let Ok(()) = rst.set_high();
        Ok(Cc1200 {
            spi,
            rst,
            irq,
            delay,
            config,
            chip: ChipState::Unconfigured,
            part: None,
            image: Image::EMPTY,
            mode_bits: 0,
            pkt_len: 0,
            buf: [0; RX_BYTES as usize],
        })
    }

    /// Check the part number, reset the chip with SRES, write AltOS's
    /// configuration, calibrate, read every register back and SLEEP. A
    /// fault resets with RADIO_RST and tries once more.
    pub async fn init(&mut self) -> Result<PartNumber, Error> {
        self.configure(Request::Configure).await
    }

    /// Pulse RADIO_RST, then configure as [`Cc1200::init`] does. What the
    /// firmware calls after an [`Error::Readback`].
    pub async fn hard_reset(&mut self) -> Result<PartNumber, Error> {
        self.configure(Request::HardReset).await
    }

    async fn configure(&mut self, request: Request) -> Result<PartNumber, Error> {
        match self.run(request).await? {
            Value::Part(p) => Ok(p),
            // A configure that ends well always names the part.
            _ => Err(Error::Invalid),
        }
    }

    /// Send one 32-byte AltOS packet (AltOS `ao_radio_send`,
    /// `ao_cc1200.c:904-913`), waiting at most the packet's airtime plus a
    /// margin for it to end ([`crate::timing::packet_bound_ms`]).
    pub async fn transmit(&mut self, packet: &[u8; 32]) -> Result<(), Error> {
        for (d, s) in self.buf.iter_mut().zip(packet.iter()) {
            *d = *s;
        }
        let bound_ms = packet_bound_ms(self.config.rate);
        self.run(Request::Transmit { bound_ms }).await.map(|_| ())
    }

    /// Listen up to `window_ms` for a packet (AltOS `ao_radio_recv`,
    /// `ao_cc1200.c:1019-1118`). `Ok(None)` when no sync word came in the
    /// window; once one has, the wait stretches by the packet's bound. A
    /// packet whose CRC failed is returned with `crc_ok` false, as AltOS
    /// returns it. `window_ms` must not be 0: AltOS's 0 means forever.
    pub async fn receive(&mut self, window_ms: u32) -> Result<Option<RxPacket>, Error> {
        if window_ms == 0 {
            return Err(Error::Invalid);
        }
        let bound_ms = packet_bound_ms(self.config.rate);
        match self
            .run(Request::Receive {
                window_ms,
                bound_ms,
            })
            .await?
        {
            Value::Packet => Ok(Some(RxPacket::from_fifo(&self.buf))),
            _ => Ok(None),
        }
    }

    /// Send AltOS's RDF tone: 0x55 at 2000 symbols/s with 3 kHz deviation,
    /// a 1 kHz tone (`ao_cc1200.c:410-466`, `ao_radio_rdf` at `:800-808`).
    /// `duration_ms` is rounded down to 4 ms steps, from 4 to
    /// [`RDF_MAX_MS`]; AltOS sends 500.
    pub async fn rdf(&mut self, duration_ms: u16) -> Result<(), Error> {
        if !(4..=RDF_MAX_MS).contains(&duration_ms) {
            return Err(Error::Invalid);
        }
        let len = (duration_ms / 4) as u8;
        let bound_ms = rdf_bound_ms(len);
        self.run(Request::Rdf { len, bound_ms }).await.map(|_| ())
    }

    /// Transmit an unmodulated carrier for `duration_ms` (AltOS's test
    /// mode, `ao_cc1200.c:541-558`, `:841-883`): how each board's
    /// calibration is measured on a spectrum analyzer.
    pub async fn cw_test(&mut self, duration_ms: u32) -> Result<(), Error> {
        if duration_ms == 0 {
            return Err(Error::Invalid);
        }
        self.run(Request::Cw {
            hold_ms: duration_ms,
        })
        .await
        .map(|_| ())
    }

    /// Put the chip to SLEEP (configuring it first if it is not).
    pub async fn sleep(&mut self) -> Result<(), Error> {
        self.run(Request::Sleep).await.map(|_| ())
    }

    /// Wake the chip and check its configuration; it stays in IDLE.
    pub async fn wake(&mut self) -> Result<(), Error> {
        self.run(Request::Wake).await.map(|_| ())
    }

    /// The part that answered the last configuration.
    pub fn part(&self) -> Option<PartNumber> {
        self.part
    }

    pub fn chip_state(&self) -> ChipState {
        self.chip
    }

    /// Whether the chip holds the configuration; false after a fault the
    /// driver could not recover from, which the next operation retries.
    pub fn is_configured(&self) -> bool {
        self.chip != ChipState::Unconfigured
    }

    pub fn config(&self) -> RadioConfig {
        self.config
    }

    /// Change the configuration. The next operation configures the chip
    /// from scratch with it.
    pub fn set_config(&mut self, config: RadioConfig) -> Result<(), Error> {
        config.freq_word().ok_or(Error::Invalid)?;
        self.config = config;
        if self.chip != ChipState::Unconfigured {
            self.chip = ChipState::Unconfigured;
        }
        Ok(())
    }

    /// Give the parts back.
    pub fn release(self) -> (SPI, RST, IRQ, D) {
        (self.spi, self.rst, self.irq, self.delay)
    }

    async fn run(&mut self, request: Request) -> Result<Value, Error> {
        let mut seq = Sequencer::new(request, self.chip, self.part);
        let mut obs = Obs::Start;
        // tests/statespace_driver.rs shows every operation ends well inside
        // MAX_STEPS whatever the chip answers; this bound only backs it up.
        for _ in 0..MAX_STEPS {
            match seq.next(obs) {
                Action::Done(finish) => {
                    self.chip = finish.chip;
                    self.part = finish.part;
                    return finish.result;
                }
                action => obs = self.exec(action).await,
            }
        }
        self.reset_pulse().await;
        self.chip = ChipState::Unconfigured;
        self.part = None;
        Err(Error::Timeout {
            op: request.op(),
            wait: Wait::Steps,
        })
    }

    async fn exec(&mut self, action: Action) -> Obs {
        match action {
            Action::WakePoll => {
                let mut b = [Strobe::Snop.byte()];
                let r = self
                    .spi
                    .transaction(&mut [
                        Operation::DelayNs(WAKE_HOLD_NS),
                        Operation::TransferInPlace(&mut b),
                    ])
                    .await;
                match r {
                    Ok(()) => Obs::Status(b[0]),
                    Err(_) => Obs::Bus,
                }
            }
            Action::Strobe { strobe, wait_us } => {
                if wait_us > 0 {
                    self.delay.delay_us(wait_us).await;
                }
                let mut b = [strobe.byte()];
                match self.spi.transfer_in_place(&mut b).await {
                    Ok(()) => Obs::Status(b[0]),
                    Err(_) => Obs::Bus,
                }
            }
            Action::Read { reg, wait_us } => {
                if wait_us > 0 {
                    self.delay.delay_us(wait_us).await;
                }
                match self.read(reg).await {
                    Some(v) => Obs::Value(v),
                    None => Obs::Bus,
                }
            }
            Action::SoftReset => {
                // AltOS ao_radio_setup, ao_cc1200.c:678. CS stays low a
                // while after SRES (SWRU346B figure 5).
                let mut b = [Strobe::Sres.byte()];
                let r = self
                    .spi
                    .transaction(&mut [
                        Operation::TransferInPlace(&mut b),
                        Operation::DelayNs(SRES_HOLD_NS),
                    ])
                    .await;
                self.forget();
                match r {
                    Ok(()) => Obs::Status(b[0]),
                    Err(_) => Obs::Bus,
                }
            }
            Action::WriteConfig(part) => self.write_config(part).await,
            Action::Readback => self.readback().await,
            Action::SetMode(mode) => self.set_mode(mode).await,
            Action::LoadPacket => {
                let mut hdr = [HEADER_BURST | FIFO];
                let data = self.buf.get(..usize::from(PACKET_LEN)).unwrap_or(&[]);
                let r = self
                    .spi
                    .transaction(&mut [
                        Operation::TransferInPlace(&mut hdr),
                        Operation::Write(data),
                    ])
                    .await;
                match r {
                    Ok(()) => Obs::Status(hdr[0]),
                    Err(_) => Obs::Bus,
                }
            }
            Action::LoadTone { len } => {
                let mut hdr = [HEADER_BURST | FIFO];
                let data = TONE.get(..usize::from(len)).unwrap_or(&TONE);
                let r = self
                    .spi
                    .transaction(&mut [
                        Operation::TransferInPlace(&mut hdr),
                        Operation::Write(data),
                    ])
                    .await;
                match r {
                    Ok(()) => Obs::Status(hdr[0]),
                    Err(_) => Obs::Bus,
                }
            }
            Action::WaitEdge { ms } => Obs::Edge(self.irq.wait_falling(ms).await),
            Action::SamplePin => Obs::Pin(self.irq.is_high()),
            Action::ReadPacket => {
                let mut hdr = [HEADER_READ | HEADER_BURST | FIFO];
                let r = self
                    .spi
                    .transaction(&mut [
                        Operation::TransferInPlace(&mut hdr),
                        Operation::Read(&mut self.buf),
                    ])
                    .await;
                match r {
                    Ok(()) => Obs::Status(hdr[0]),
                    Err(_) => Obs::Bus,
                }
            }
            Action::Hold { ms } => {
                self.delay.delay_ms(ms).await;
                Obs::Done
            }
            Action::ResetPulse => {
                self.reset_pulse().await;
                Obs::Done
            }
            Action::Done(_) => Obs::Done,
        }
    }

    /// Pull RADIO_RST low, wait, release it. The registers return to their
    /// defaults, so the image is cleared.
    async fn reset_pulse(&mut self) {
        let Ok(()) = self.rst.set_low();
        self.delay.delay_us(RESET_LOW_US).await;
        let Ok(()) = self.rst.set_high();
        self.forget();
    }

    fn forget(&mut self) {
        self.image = Image::EMPTY;
        self.mode_bits = 0;
        self.pkt_len = 0;
    }

    /// One register, AltOS `ao_radio_reg_read`, `ao_cc1200.c:65-93`.
    async fn read(&mut self, reg: Reg) -> Option<u8> {
        let (hdr, n) = reg.header(true);
        let mut b = [hdr[0], hdr[1], 0];
        let frame = b.get_mut(..n + 1)?;
        self.spi.transfer_in_place(frame).await.ok()?;
        b.get(n).copied()
    }

    /// One register, AltOS `ao_radio_reg_write`, `ao_cc1200.c:95-123`. The
    /// image records the write once it has gone out.
    async fn write(&mut self, reg: Reg, value: u8) -> bool {
        let (hdr, n) = reg.header(false);
        let normal = [hdr[0], value];
        let extended = [hdr[0], hdr[1], value];
        let frame: &[u8] = if n == 1 { &normal } else { &extended };
        if self.spi.write(frame).await.is_err() {
            return false;
        }
        self.image.set(reg, value);
        true
    }

    async fn write_config(&mut self, part: PartNumber) -> Obs {
        let Some(writes) = configure_writes(&self.config, part) else {
            return Obs::Bus;
        };
        self.forget();
        self.part = Some(part);
        for &(reg, value) in writes.as_slice() {
            if !self.write(reg, value).await {
                return Obs::Bus;
            }
        }
        self.mode_bits = Mode::Packet.bits();
        self.pkt_len = Mode::Packet.pkt_len();
        Obs::Done
    }

    async fn set_mode(&mut self, mode: Mode) -> Obs {
        let Some(part) = self.part else {
            return Obs::Bus;
        };
        let writes = mode_writes(self.mode_bits, self.pkt_len, mode, self.config.rate, part);
        for &(reg, value) in writes.as_slice() {
            if !self.write(reg, value).await {
                return Obs::Bus;
            }
        }
        self.mode_bits = mode.bits();
        self.pkt_len = mode.pkt_len();
        Obs::Done
    }

    /// Burst-read normal 0x00..=0x2E and extended 0x00..=0x39 (SWRU346B
    /// table 3) and compare them with the image.
    async fn readback(&mut self) -> Obs {
        let mut normal = [0u8; 1 + NORMAL_SPAN];
        normal[0] = HEADER_READ | HEADER_BURST;
        let mut extended = [0u8; 2 + EXTENDED_SPAN];
        extended[0] = HEADER_READ | HEADER_BURST | EXTENDED_PREFIX;
        if self.spi.transfer_in_place(&mut normal).await.is_err() {
            return Obs::Bus;
        }
        if self.spi.transfer_in_place(&mut extended).await.is_err() {
            return Obs::Bus;
        }
        let n = normal.get(1..).unwrap_or(&[]);
        let e = extended.get(2..).unwrap_or(&[]);
        Obs::Readback(self.image.first_mismatch(n, e))
    }
}
