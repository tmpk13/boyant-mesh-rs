//! The mesh slot on the STM32WL's own radio (protocol:
//! `boyant_proto::mesh`; PHY: lora-phy's SX126x driver).
//!
//! The radio sits on the SUBGHZSPI bus inside the chip. Its chip select is
//! a bit in PWR_SUBGHZSPICR, its busy line a bit in PWR_SR2, its interrupt
//! the SUBGHZ_RADIO line and its reset a bit in RCC_CSR (RM0461 section 4),
//! so the glue below stands in for the pins a discrete SX1262 would have.
//! The Wio-E5's antenna switch is on PA4 and PA5 (receive: PA4 high;
//! transmit on the high-power PA: PA5 high; both low isolates the antenna),
//! its TCXO is powered from DIO3 at 1.8 V, and the SMPS is used - all as
//! the Wio-E5 crate in telemetry-in-midair-rs's history had them.
//!
//! Every radio operation is bounded from outside: lora-phy waits on the
//! interrupt without a limit, so each call runs under `with_timeout`, and a
//! timeout resets the radio and counts a fault.

use boyant_proto::evlog::{Event, Kind as LogKind};
use boyant_proto::health::Fault;
use boyant_proto::lora::Phy;
use boyant_proto::mesh::{self as proto_mesh, Mesh, NanoMesh, FRAME_LEN};
use boyant_proto::supervise::{Phase, Task};
use boyant_proto::token::Radio;
use embassy_stm32::gpio::Output;
use embassy_stm32::interrupt;
use embassy_stm32::interrupt::InterruptExt;
use embassy_stm32::mode::Async;
use embassy_stm32::pac;
use embassy_stm32::spi::Spi;
use embassy_stm32::spi::mode::Master;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use embassy_time::{Delay, Duration, Instant, Timer, with_timeout};
use embedded_hal_async::spi::{ErrorType, Operation, SpiDevice};
use lora_phy::mod_params::{Bandwidth, CodingRate, RadioError, SpreadingFactor};
use lora_phy::mod_traits::InterfaceVariant;
use lora_phy::sx126x::{Config as SxConfig, Stm32wl, Sx126x, TcxoCtrlVoltage};
use lora_phy::{DelayNs, LoRa, RxMode};

use crate::monitor::{beat, beat_wait, now_ms, uptime_s};
use crate::shared::{self, MESH_DONE, MESH_JOB};

static RADIO_IRQ: Signal<CriticalSectionRawMutex, ()> = Signal::new();

#[allow(non_snake_case)]
#[interrupt]
fn SUBGHZ_RADIO() {
    // The radio holds its IRQ line until the driver clears its status over
    // SPI; mask the line so the handler does not run again meanwhile.
    interrupt::SUBGHZ_RADIO.disable();
    RADIO_IRQ.signal(());
}

/// SUBGHZSPI with its chip select in PWR_SUBGHZSPICR.
pub struct SubGhzSpi {
    spi: Spi<'static, Async, Master>,
}

impl SubGhzSpi {
    pub fn new(spi: Spi<'static, Async, Master>) -> Self {
        pac::PWR.subghzspicr().modify(|w| w.set_nss(true));
        Self { spi }
    }
}

impl ErrorType for SubGhzSpi {
    type Error = embassy_stm32::spi::Error;
}

/// Raises the radio's chip select when dropped: an exchange cancelled by a
/// timeout must not leave NSS low, or the next command is clocked in as
/// part of the aborted one.
struct NssGuard;

impl Drop for NssGuard {
    fn drop(&mut self) {
        pac::PWR.subghzspicr().modify(|w| w.set_nss(true));
    }
}

impl SpiDevice for SubGhzSpi {
    async fn transaction(&mut self, ops: &mut [Operation<'_, u8>]) -> Result<(), Self::Error> {
        pac::PWR.subghzspicr().modify(|w| w.set_nss(false));
        let _nss = NssGuard;
        let mut r = Ok(());
        for op in ops {
            r = match op {
                Operation::Read(b) => self.spi.read(b).await,
                Operation::Write(b) => self.spi.write(b).await,
                Operation::Transfer(rd, wr) => self.spi.transfer(rd, wr).await,
                Operation::TransferInPlace(b) => self.spi.transfer_in_place(b).await,
                Operation::DelayNs(ns) => {
                    Timer::after_nanos(u64::from(*ns)).await;
                    Ok(())
                }
            };
            if r.is_err() {
                break;
            }
        }
        r
    }
}

/// The radio's reset, busy, interrupt and antenna switch.
pub struct WioIv {
    pub rf_rx: Output<'static>,
    pub rf_tx: Output<'static>,
}

impl InterfaceVariant for WioIv {
    async fn reset(&mut self, delay: &mut impl DelayNs) -> Result<(), RadioError> {
        pac::RCC.csr().modify(|w| w.set_rfrst(true));
        delay.delay_ms(1).await;
        pac::RCC.csr().modify(|w| w.set_rfrst(false));
        for _ in 0..100 {
            if !pac::RCC.csr().read().rfrstf() {
                return Ok(());
            }
            delay.delay_ms(1).await;
        }
        Err(RadioError::Reset)
    }

    async fn wait_on_busy(&mut self) -> Result<(), RadioError> {
        // BUSY lasts microseconds between commands and up to a few ms after
        // a calibration or a wake.
        for _ in 0..200 {
            if !pac::PWR.sr2().read().rfbusys() {
                return Ok(());
            }
            Timer::after_micros(50).await;
        }
        Err(RadioError::Busy)
    }

    async fn await_irq(&mut self) -> Result<(), RadioError> {
        RADIO_IRQ.reset();
        // SAFETY: the handler above only masks itself and signals.
        unsafe { interrupt::SUBGHZ_RADIO.enable() };
        RADIO_IRQ.wait().await;
        Ok(())
    }

    async fn enable_rf_switch_rx(&mut self) -> Result<(), RadioError> {
        self.rf_tx.set_low();
        self.rf_rx.set_high();
        Ok(())
    }

    async fn enable_rf_switch_tx(&mut self) -> Result<(), RadioError> {
        self.rf_rx.set_low();
        self.rf_tx.set_high();
        Ok(())
    }

    async fn disable_rf_switch(&mut self) -> Result<(), RadioError> {
        self.rf_rx.set_low();
        self.rf_tx.set_low();
        Ok(())
    }
}

type Radio2 = LoRa<Sx126x<SubGhzSpi, WioIv, Stm32wl>, Delay>;

fn sf(v: u8) -> SpreadingFactor {
    match v {
        5 => SpreadingFactor::_5,
        6 => SpreadingFactor::_6,
        7 => SpreadingFactor::_7,
        8 => SpreadingFactor::_8,
        9 => SpreadingFactor::_9,
        10 => SpreadingFactor::_10,
        11 => SpreadingFactor::_11,
        _ => SpreadingFactor::_12,
    }
}

fn bw(khz: u16) -> Bandwidth {
    match khz {
        125 => Bandwidth::_125KHz,
        250 => Bandwidth::_250KHz,
        _ => Bandwidth::_500KHz,
    }
}

fn cr(v: u8) -> CodingRate {
    match v {
        6 => CodingRate::_4_6,
        7 => CodingRate::_4_7,
        8 => CodingRate::_4_8,
        _ => CodingRate::_4_5,
    }
}

/// One mesh slot: originate this board's packets, then send what the node
/// queues and listen until `listen_ms` has passed.
async fn slot(lora: &mut Radio2, node: &mut NanoMesh, listen_ms: u16) -> Result<(), RadioError> {
    let cfg = shared::with(|s| s.cfg);
    let phy = Phy {
        sf: cfg.lora_sf,
        bw_khz: cfg.lora_bw_khz,
        cr: cfg.lora_cr,
        preamble: 8,
        crc: true,
        explicit_header: true,
    };
    let airtime_ms = phy.airtime_us(FRAME_LEN) / 1_000 + 1;
    let op_bound = Duration::from_millis(u64::from(airtime_ms) * 2 + 500);
    let mdl = lora.create_modulation_params(sf(cfg.lora_sf), bw(cfg.lora_bw_khz), cr(cfg.lora_cr), cfg.lora_freq_khz * 1_000)?;
    let mut tx_params = lora.create_tx_packet_params(8, false, true, false, &mdl)?;
    let rx_params = lora.create_rx_packet_params(8, false, FRAME_LEN as u8, true, false, &mdl)?;

    // This board's packets: the sensors, then the node's statistics.
    let (readings, epoch, boots) =
        shared::with(|s| (s.readings, s.fix.and_then(|f| f.unix_s).unwrap_or(0), s.boots));
    for p in proto_mesh::sensor_packets(&readings, epoch).into_iter().flatten() {
        if let Some(bytes) = proto_mesh::encode(&p) {
            let _ = node.originate(&bytes, cfg.mesh_lifetime);
        }
    }
    let ns = proto_mesh::node_stats(&node.stats(), epoch, boots.min(255) as u8, 0.0);
    if let Some(bytes) = proto_mesh::encode(&ns) {
        let _ = node.originate(&bytes, cfg.mesh_lifetime);
    }
    if let Some(frame) = shared::with(|s| s.uplink.take()) {
        let _ = node.originate(&frame, cfg.mesh_lifetime);
    }

    let deadline = Instant::now() + Duration::from_millis(u64::from(listen_ms));
    let mut buf = [0u8; FRAME_LEN];
    while Instant::now() < deadline {
        // Transmit what is due.
        while let Some(frame) = node.next_frame(now_ms()) {
            // The bound is the frame's own: twice its time on air, the
            // token wait and margin, which at SF12 and 125 kHz is seconds.
            beat_wait(Task::Mesh, Phase::MeshSend, op_bound.as_millis() as u32 + 2_000);
            if !shared::take_token(Radio::Lora, 2_000).await {
                break;
            }
            let r = with_timeout(op_bound, async {
                lora.prepare_for_tx(&mdl, &mut tx_params, i32::from(cfg.lora_power_dbm), &frame).await?;
                lora.tx().await
            })
            .await;
            shared::release_token(Radio::Lora);
            match r {
                Ok(Ok(())) => shared::with(|s| s.mesh_tx = s.mesh_tx.saturating_add(1)),
                Ok(Err(e)) => return Err(e),
                Err(_) => return Err(RadioError::TransmitTimeout),
            }
        }
        // Listen for one frame, or until the deadline.
        let left = deadline.saturating_duration_since(Instant::now());
        if left == Duration::from_ticks(0) {
            break;
        }
        beat_wait(Task::Mesh, Phase::MeshListen, left.as_millis() as u32 + 1_000);
        let rx = with_timeout(left, async {
            lora.prepare_for_rx(RxMode::Continuous, &mdl, &rx_params).await?;
            lora.rx(&rx_params, &mut buf).await
        })
        .await;
        match rx {
            Ok(Ok((len, _status))) => {
                let len = usize::from(len).min(FRAME_LEN);
                node.received(&buf[..len], now_ms());
                while let Some((src, payload)) = node.delivered() {
                    #[cfg(feature = "ground")]
                    report(src, &payload).await;
                    let _ = src;
                    crate::cutdown::check_frame(&payload);
                }
            }
            Ok(Err(e)) => return Err(e),
            // The listen ran out: the radio is still in receive; standby
            // below puts it down.
            Err(_) => break,
        }
    }
    Ok(())
}

/// The ground role prints every delivered packet on `DBG_TX`.
#[cfg(feature = "ground")]
async fn report(src: u32, payload: &[u8]) {
    use nano_mesh_telemetry::TelemetryPacket;
    let Ok(data) = embedded_nano_mesh::PacketDataBytes::from_slice(payload) else {
        return;
    };
    match TelemetryPacket::from_packet_data(&data) {
        Some(TelemetryPacket::Sensor(p)) => {
            crate::status::line(format_args!("mesh {} sensor epoch {} n {}", src, p.epoch, p.count)).await;
            for m in p.measurements.iter().take(usize::from(p.count)) {
                crate::status::line(format_args!("  {:?} {}", m.kind, m.value)).await;
            }
        }
        Some(TelemetryPacket::NodeStats(n)) => {
            crate::status::line(format_args!(
                "mesh {} stats epoch {} boots {} rx {} bad {}",
                src, n.epoch, n.reboot_count, n.rx_useful, n.rx_bad
            ))
            .await;
        }
        None => crate::status::line(format_args!("mesh {} {} bytes", src, payload.len())).await,
    }
}

#[embassy_executor::task]
pub async fn mesh_task(spi: Spi<'static, Async, Master>, iv: WioIv) {
    let config = SxConfig {
        chip: Stm32wl {
            use_high_power_pa: true,
        },
        tcxo_ctrl: Some(TcxoCtrlVoltage::Ctrl1V8),
        use_dcdc: true,
        rx_boost: false,
    };
    let kind = Sx126x::new(SubGhzSpi::new(spi), iv, config);
    // The radio's interrupt is EXTI direct line 44; a direct line wakes the
    // core from Stop only while its bit in EXTI_IMR2 is set (RM0461 section
    // 14.3.1, table 81), and it resets clear. Without it every TxDone and
    // RxDone waits for the next timer.
    pac::EXTI.imr(1).modify(|w| w.set_line(44 - 32, true));
    beat(Task::Mesh, Phase::MeshInit);
    let public = shared::with(|s| s.cfg.lora_public);
    let mut lora = match with_timeout(Duration::from_secs(2), LoRa::new(kind, public, Delay)).await {
        Ok(Ok(l)) => l,
        _ => {
            shared::fault(Fault::Lora);
            // No radio: answer every job at once, so the scheduler moves on.
            loop {
                let (id, _) = shared::next_job(Task::Mesh, &MESH_JOB).await;
                MESH_DONE.signal((id, ()));
            }
        }
    };
    let _ = lora.sleep(false).await;
    let mut node: Option<(u8, NanoMesh)> = None;
    loop {
        let (id, listen_ms) = shared::next_job(Task::Mesh, &MESH_JOB).await;
        beat(Task::Mesh, Phase::MeshInit);
        let (address, phy) = shared::with(|s| (s.cfg.mesh_address, boyant_proto::energy::mesh_phy(&s.cfg)));
        if node.as_ref().map(|n| n.0) != Some(address) {
            // The node's own gap between transmissions must exceed a
            // frame's time on air, or it talks over its own frames.
            let listen_period = (phy.airtime_us(FRAME_LEN) / 1_000 * 2 + 100).max(250);
            node = NanoMesh::new(address, listen_period).map(|n| (address, n));
        }
        if let Some((_, n)) = node.as_mut() {
            let r = with_timeout(Duration::from_secs(2), lora.init()).await;
            let r = match r {
                Ok(Ok(())) => slot(&mut lora, n, listen_ms).await,
                Ok(Err(e)) => Err(e),
                Err(_) => Err(RadioError::Busy),
            };
            if let Err(e) = r {
                defmt::warn!("mesh: {}", defmt::Debug2Format(&e));
                shared::fault(Fault::Lora);
            }
            beat(Task::Mesh, Phase::MeshInit);
            let _ = with_timeout(Duration::from_millis(500), lora.sleep(false)).await;
            shared::release_token(Radio::Lora);
            let s = n.stats();
            crate::log::post(Event::new(
                LogKind::Note,
                4,
                [u32::from(s.tx_frames), u32::from(s.rx_frames), u32::from(s.rx_useful), uptime_s()],
            ).with_text("mesh slot"));
        }
        MESH_DONE.signal((id, ()));
    }
}
