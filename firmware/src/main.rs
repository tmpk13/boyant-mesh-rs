//! Firmware for the cc1200-balloon-v1 board's Wio-E5 (STM32WLE5JC).
//!
//! The boot, in order: the burn gate off, the IWDG's long timeout, the reset
//! cause and the crumb read before anything can disturb them
//! (`board::early`); Embassy's clocks; this boot's crumb written
//! before any task exists; the event log's head, the config and the
//! cutdown key from flash; the boot written to the log; then the tasks.
//! Every task beats a heartbeat the monitor checks (`monitor`).

#![no_std]
#![no_main]
// The ground role leaves the flight path's scheduler out, and with it the
// only callers of the stores' writers and the bench checks.
#![cfg_attr(feature = "ground", allow(dead_code))]

mod battery;
mod board;
mod crumb;
mod cutdown;
mod downlink;
#[cfg(feature = "fault-test")]
mod fault_test;
mod flash;
mod gnss;
#[cfg(feature = "ground")]
mod ground;
mod log;
mod mesh;
mod monitor;
mod panic;
#[cfg(not(feature = "ground"))]
mod scheduler;
mod sensors;
mod shared;
mod status;
mod store;
mod watchdog;

use boyant_proto::crumb::{Crumb, Reason, FLAG_BURNING, FLAG_FENCE_SEEN};
use boyant_proto::evlog::{Event, Kind};
use boyant_proto::health::{Fault, Health, Readings};
use boyant_proto::mode::Mode;
use boyant_proto::optbytes;
use boyant_proto::power::Shed;
use boyant_proto::requests::Requests;
use boyant_proto::supervise::{Phase, Task};
use boyant_proto::token::Token;
use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_stm32::exti::ExtiInput;
use embassy_stm32::gpio::{Level, Output, Pull, Speed};
use embassy_stm32::spi::Spi;
use embassy_stm32::{adc, bind_interrupts, dma, exti, i2c, interrupt, peripherals, usart};

bind_interrupts!(pub struct Irqs {
    I2C1_EV => i2c::EventInterruptHandler<peripherals::I2C1>;
    I2C1_ER => i2c::ErrorInterruptHandler<peripherals::I2C1>;
    USART2 => usart::InterruptHandler<peripherals::USART2>;
    EXTI0 => exti::InterruptHandler<interrupt::typelevel::EXTI0>;
    EXTI15_10 => exti::InterruptHandler<interrupt::typelevel::EXTI15_10>;
    DMA1_CHANNEL1 => dma::InterruptHandler<peripherals::DMA1_CH1>;
    DMA1_CHANNEL2 => dma::InterruptHandler<peripherals::DMA1_CH2>;
    DMA1_CHANNEL3 => dma::InterruptHandler<peripherals::DMA1_CH3>;
    DMA1_CHANNEL4 => dma::InterruptHandler<peripherals::DMA1_CH4>;
    DMA1_CHANNEL5 => dma::InterruptHandler<peripherals::DMA1_CH5>;
    DMA1_CHANNEL6 => dma::InterruptHandler<peripherals::DMA1_CH6>;
    DMA1_CHANNEL7 => dma::InterruptHandler<peripherals::DMA1_CH7>;
    DMA2_CHANNEL1 => dma::InterruptHandler<peripherals::DMA2_CH1>;
});

#[embassy_executor::main(executor = "embassy_stm32::executor::Executor", entry = "cortex_m_rt::entry")]
async fn main(spawner: Spawner) {
    let early = board::early();
    let p = embassy_stm32::init(board::config());
    board::after_init();
    // The bench build stays out of Stop: there the flash is powered down
    // and the backup registers unclocked, so a probe reads zeros or garbage,
    // or cannot connect at all. The guard is never dropped.
    #[cfg(feature = "debug-sleep")]
    core::mem::forget(embassy_stm32::rcc::WakeGuard::new(embassy_stm32::rcc::StopMode::Stop1));
    monitor::start();

    // This boot's crumb, before any task exists: the mode carried over a
    // reset, or ground after a cold boot or a crumb that does not read.
    let previous = early.crumb;
    let mode = previous
        .and_then(|c| Mode::from_wire(c.mode))
        .unwrap_or(Mode::Ground);
    let burn_attempts = previous.map_or(0, |c| c.burn_attempts);
    let fence_seen = previous.is_some_and(|c| c.flags & FLAG_FENCE_SEEN != 0);
    let boots = previous.map_or(1, |c| c.boots.wrapping_add(1));
    crumb::init(Crumb {
        boots,
        mode: mode.as_wire(),
        reason: Reason::Snapshot,
        burn_attempts,
        flags: if fence_seen { FLAG_FENCE_SEEN } else { 0 },
        ..Crumb::default()
    });
    defmt::info!(
        "boot {}: cause {}, csr {=u32:#010x}, crumb {}, mode {}",
        boots,
        early.cause,
        board::csr_flags(early.csr),
        previous.map(|c| c.reason),
        mode
    );

    // The flash: the log's head, the config, the key.
    monitor::beat(Task::Scheduler, Phase::Persist);
    let mut ring = log::LogRing::locate();
    defmt::info!("log: this is boot {} in the ring", ring.boot());
    let (cfg, cfg_seq, problems) = store::load_config();
    let key = store::load_key();
    shared::init(shared::State {
        cfg,
        last_counter: key.map_or(0, |k| k.counter),
        key,
        mode,
        shed: Shed::None,
        health: Health::default(),
        readings: Readings::default(),
        fix: None,
        sats: shared::SatList::default(),
        requests: Requests::new(),
        token: Token::Closed,
        boots,
        burn_attempts,
        mesh_tx: 0,
        uplink: None,
    });

    // What the boot found goes into the log first.
    let crumb_word = previous.map_or(0xFF, |c| c.reason as u32);
    let boot_event = Event::new(
        Kind::Boot,
        early.cause.as_wire().into(),
        [crumb_word, boots, u32::from(mode.as_wire()), early.csr],
    )
    .with_text(early.cause.as_str());
    let _ = ring.append(boot_event, 0);
    if let Some(c) = previous {
        match c.reason {
            Reason::Panic => {
                let e = Event::new(Kind::Panic, 0, [c.panic_line, 0, 0, 0]).with_text(c.panic_file());
                let _ = ring.append(e, c.uptime_s);
            }
            Reason::Warning => {
                let e = Event::new(Kind::Warning, u16::from(c.task), [u32::from(c.phase), u32::from(c.detail), 0, 0]);
                let _ = ring.append(e, c.uptime_s);
            }
            Reason::Fault => {
                let e = Event::new(Kind::Panic, 1, [c.panic_line, 0, 0, 0]).with_text(c.panic_file());
                let _ = ring.append(e, c.uptime_s);
            }
            _ => {}
        }
        if c.flags & FLAG_BURNING != 0 {
            let e = Event::new(
                Kind::Cutdown,
                boyant_proto::cutdown::Event::Interrupted as u16,
                [u32::from(c.burn_attempts), 0, 0, 0],
            );
            let _ = ring.append(e, c.uptime_s);
        }
    }
    if let Some(seq) = cfg_seq {
        let _ = ring.append(Event::new(Kind::Config, 0, [seq, u32::from(problems.count), 0, 0]), 0);
    }
    let drift = optbytes::drift(early.optr);
    if drift != 0 {
        let _ = ring.append(Event::new(Kind::OptionBytes, 0, [early.optr, optbytes::EXPECTED, drift, 0]), 0);
        shared::with(|s| s.health.count(Fault::OptionBytes));
        defmt::warn!("option bytes {=u32:#010x}, expected {=u32:#010x}", early.optr, optbytes::EXPECTED);
    }

    // The console.
    let mut lp_cfg = usart::Config::default();
    lp_cfg.baudrate = 115_200;
    if let Ok(tx) = usart::UartTx::new_blocking(p.LPUART1, p.PC1, lp_cfg) {
        status::init(tx).await;
    }
    status::line(format_args!("boyant boot {} cause {} mode {}", boots, early.cause.as_str(), mode.as_str())).await;

    // The battery.
    let adc = adc::Adc::new(p.ADC1);
    let vrefint = adc.enable_vrefint();
    battery::init(battery::Parts {
        adc,
        vrefint,
        vsense: p.PB13,
    })
    .await;

    // The sensors: I2C1 on PB6/PB7 at 100 kHz, the AS3935 interrupt on PA0.
    let mut i2c_cfg = i2c::Config::default();
    i2c_cfg.frequency = embassy_stm32::time::Hertz(100_000);
    // Embassy's own bound on its busy-waits inside a transaction (the wait
    // for START to clear runs inside a poll, without yielding): 50 ms
    // rather than its default second, so a stuck bus holds the executor
    // that long at most. A transaction is about 4 ms at most here.
    i2c_cfg.timeout = embassy_time::Duration::from_millis(50);
    let i2c = i2c::I2c::new(p.I2C1, p.PB6, p.PB7, p.DMA1_CH5, p.DMA1_CH6, Irqs, i2c_cfg);
    // The AS3935's IRQ is active high and idles low: pulled down, a sensor
    // that is absent or unpowered raises no events from a floating pin.
    let as3935_irq = ExtiInput::new(p.PA0, p.EXTI0, Pull::Down, Irqs);

    // The CC1200: SPI1 at 6 MHz (PB3 SCK, PB5 MOSI, PB4 MISO), chip
    // select PB14, RADIO_RST PB15 (high: running), GPIO2 on PB10.
    let mut spi_cfg = embassy_stm32::spi::Config::default();
    spi_cfg.frequency = embassy_stm32::time::Hertz(6_000_000);
    let spi1 = Spi::new(p.SPI1, p.PB3, p.PB5, p.PB4, p.DMA1_CH1, p.DMA1_CH2, Irqs, spi_cfg);
    let cs = Output::new(p.PB14, Level::High, Speed::VeryHigh);
    let cc1200_spi = match embedded_hal_bus::spi::ExclusiveDevice::new(spi1, cs, embassy_time::Delay) {
        Ok(d) => d,
        Err(_) => defmt::panic!("chip select"),
    };
    let radio_rst = Output::new(p.PB15, Level::High, Speed::Low);
    let gpio2 = downlink::Irq(ExtiInput::new(p.PB10, p.EXTI10, Pull::None, Irqs));

    // The GNSS: USART2 on PA2/PA3, ON_OFF on PC0 (high: running).
    let gnss_pins = gnss::Pins {
        usart: p.USART2,
        rx: p.PA3,
        tx: p.PA2,
        tx_dma: p.DMA1_CH7,
        rx_dma: p.DMA2_CH1,
        on_off: Output::new(p.PC0, Level::High, Speed::Low),
    };

    // The mesh radio.
    let subghz = Spi::new_subghz(p.SUBGHZSPI, p.DMA1_CH3, p.DMA1_CH4, Irqs);
    let iv = mesh::WioIv {
        rf_rx: Output::new(p.PA4, Level::Low, Speed::Low),
        rf_tx: Output::new(p.PA5, Level::Low, Speed::Low),
    };

    // The status LED: one blink at boot, timed on the core clock so that a
    // stopped time base cannot hang the boot here.
    let mut led = Output::new(p.PA9, Level::High, Speed::Low);
    cortex_m::asm::delay(48_000 * 100);
    led.set_low();

    spawner.spawn(monitor::monitor(ring).unwrap());
    spawner.spawn(cutdown::cutdown_task().unwrap());
    spawner.spawn(sensors::sensors_task(sensors::BoundedI2c::new(i2c), as3935_irq).unwrap());
    spawner.spawn(mesh::mesh_task(subghz, iv).unwrap());
    spawner.spawn(gnss::gnss_task(gnss_pins).unwrap());
    spawner.spawn(downlink::downlink_task(cc1200_spi, radio_rst, gpio2).unwrap());
    #[cfg(feature = "fault-test")]
    spawner.spawn(fault_test::fault_test(boots).unwrap());
    #[cfg(not(feature = "ground"))]
    spawner.spawn(scheduler::scheduler(mode, burn_attempts, fence_seen).unwrap());
    #[cfg(feature = "ground")]
    {
        let _ = (mode, burn_attempts, fence_seen);
        spawner.spawn(ground::ground_task().unwrap());
    }
}
