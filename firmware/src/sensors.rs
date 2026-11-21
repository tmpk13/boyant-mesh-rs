//! The sensors task: the I2C bus manager and the four sensors (drivers and
//! bus policy: `boyant_sensors`).
//!
//! The bus manager bounds every transaction (100 ms; the longest at
//! 100 kHz is a few ms), turns embassy's errors into `I2cFault`, and after
//! a timeout, an arbitration loss or a bus error clocks SCL nine times with
//! a STOP after it (NXP UM10204 section 3.1.16) to free a device holding
//! SDA, then resets the peripheral's state machine. A device that keeps
//! failing is marked absent and re-probed on a growing interval; the
//! others keep running.
//!
//! The AS3935's interrupt is on PA0. While its antenna is tuned, PA0
//! carries the LCO divided by 16, which TIM2 counts on its ETR input.

use core::sync::atomic::{AtomicBool, Ordering};

use boyant_proto::health::Fault;
use boyant_proto::supervise::{Phase, Task};
use boyant_sensors::as3935::{self, As3935, LcoDivider};
use boyant_sensors::bme688::{self, Bme688};
use boyant_sensors::bus::{Attempt, BusHealth, Device, I2cFault, Policy as BusPolicy};
use boyant_sensors::scd40::{self, Scd40};
use boyant_sensors::bmv080;
use embassy_futures::select::{Either3, select3};
use embassy_stm32::exti::ExtiInput;
use embassy_stm32::i2c::{self, I2c, Master};
use embassy_stm32::mode::Async;
use embassy_stm32::pac;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::mutex::Mutex;
use embassy_time::{Delay, Duration, Timer, with_timeout};
use embedded_hal_async::i2c::{ErrorType, I2c as AsyncI2c, Operation};

use crate::monitor::{beat, beat_wait, uptime_s};
use crate::shared::{self, SENSOR_DONE, SENSOR_JOB};

static BMV080_PRESENT: AtomicBool = AtomicBool::new(false);

/// Whether a BMV080 answered at boot. Without Bosch's SDK linked it is
/// never read (notes/sensors.md, BMV080), so this stays false.
pub fn bmv080_present() -> bool {
    BMV080_PRESENT.load(Ordering::Relaxed)
}

/// The I2C peripheral with every transaction bounded.
pub struct BoundedI2c {
    i2c: I2c<'static, Async, Master>,
}

impl BoundedI2c {
    pub fn new(i2c: I2c<'static, Async, Master>) -> Self {
        Self { i2c }
    }
}

const TRANSACTION_MS: u64 = 100;

fn classify(e: i2c::Error) -> I2cFault {
    match e {
        // Embassy reports its own timeout as ErrorKind::Other; it is a
        // timeout all the same.
        i2c::Error::Timeout => I2cFault::Timeout,
        i2c::Error::Arbitration => I2cFault::ArbitrationLoss,
        i2c::Error::Bus => I2cFault::Bus,
        i2c::Error::Nack => I2cFault::NackUnknown,
        i2c::Error::Overrun => I2cFault::Overrun,
        _ => I2cFault::Other,
    }
}

impl ErrorType for BoundedI2c {
    type Error = I2cFault;
}

impl AsyncI2c for BoundedI2c {
    async fn transaction(&mut self, address: u8, ops: &mut [Operation<'_>]) -> Result<(), I2cFault> {
        match with_timeout(Duration::from_millis(TRANSACTION_MS), self.i2c.transaction(address, ops)).await {
            Ok(Ok(())) => Ok(()),
            Ok(Err(e)) => Err(classify(e)),
            Err(_) => Err(I2cFault::Timeout),
        }
    }
}

static BUS: Mutex<CriticalSectionRawMutex, Option<BoundedI2c>> = Mutex::new(None);

/// A handle on the shared bus for one driver: the bus is locked per
/// transaction, so the drivers can live side by side.
pub struct Dev;

impl ErrorType for Dev {
    type Error = I2cFault;
}

impl AsyncI2c for Dev {
    async fn transaction(&mut self, address: u8, ops: &mut [Operation<'_>]) -> Result<(), I2cFault> {
        let mut g = BUS.lock().await;
        match g.as_mut() {
            Some(bus) => bus.transaction(address, ops).await,
            None => Err(I2cFault::Other),
        }
    }
}

/// Free a stuck bus: nine SCL clocks with SDA released, then a STOP, with
/// PB6 (SCL) and PB7 (SDA) taken over as open-drain outputs for the
/// duration and handed back to the I2C alternate function after. Returns
/// whether SDA came back high.
fn recover_bus() -> bool {
    use pac::gpio::vals::Moder;
    let gpio = pac::GPIOB;
    let half_period = || cortex_m::asm::delay(48 * 5);
    pac::I2C1.cr1().modify(|w| w.set_pe(false));
    gpio.bsrr().write(|w| {
        w.set_bs(6, true);
        w.set_bs(7, true);
    });
    gpio.moder().modify(|w| {
        w.set_moder(6, Moder::OUTPUT);
        w.set_moder(7, Moder::OUTPUT);
    });
    for _ in 0..9 {
        gpio.bsrr().write(|w| w.set_br(6, true));
        half_period();
        gpio.bsrr().write(|w| w.set_bs(6, true));
        half_period();
    }
    // STOP: SDA low while SCL is high, then SDA high.
    gpio.bsrr().write(|w| w.set_br(7, true));
    half_period();
    gpio.bsrr().write(|w| w.set_bs(6, true));
    half_period();
    gpio.bsrr().write(|w| w.set_bs(7, true));
    half_period();
    let sda_high = gpio.idr().read().idr(7) == pac::gpio::vals::Idr::HIGH;
    gpio.moder().modify(|w| {
        w.set_moder(6, Moder::ALTERNATE);
        w.set_moder(7, Moder::ALTERNATE);
    });
    pac::I2C1.cr1().modify(|w| w.set_pe(true));
    sda_high
}

/// Note one operation's outcome in the bus policy, recovering the bus and
/// logging when it says so.
fn record(health: &mut BusHealth, dev: Device, fault: Option<I2cFault>, policy: &BusPolicy) {
    match fault {
        None => health.record_success(dev),
        Some(f) => {
            let reaction = health.record_fault(dev, f, uptime_s(), policy);
            let which = match dev {
                Device::Scd40 => Fault::Scd40,
                Device::Bme688 => Fault::Bme688,
                Device::As3935 => Fault::As3935,
                Device::Bmv080 => Fault::Bmv080,
            };
            shared::fault_detail(which, f as u32);
            defmt::warn!("i2c: {} failed: {}", dev, f);
            if reaction.recover_bus {
                beat(Task::Sensors, Phase::BusRecover);
                let released = recover_bus();
                health.record_recovery(released);
                shared::fault_detail(Fault::I2cBus, u32::from(released));
            }
        }
    }
}

/// Count the LCO on PA0 through TIM2's external trigger for `gate_ms`.
/// TIM2 is clocked from the ETR pin (external clock mode 2, ECE = 1), so
/// its counter is the number of LCO / 16 edges.
async fn count_lco(gate_ms: u32) -> u32 {
    use pac::gpio::vals::Moder;
    pac::RCC.apb1enr1().modify(|w| w.set_tim2en(true));
    // PA0 to AF14, TIM2_ETR (DS13105 table 20; AF1 there is TIM2_CH1).
    pac::GPIOA.afr(0).modify(|w| w.set_afr(0, 14));
    pac::GPIOA.moder().modify(|w| w.set_moder(0, Moder::ALTERNATE));
    let t = pac::TIM2;
    t.cr1().modify(|w| w.set_cen(false));
    t.smcr().modify(|w| w.set_ece(true));
    t.cnt().write_value(0);
    t.cr1().modify(|w| w.set_cen(true));
    // A busy wait, not a timer: TIM2 runs on PCLK1, which stops in Stop
    // mode, and a timer wait would let the executor enter it mid-count.
    for _ in 0..gate_ms {
        cortex_m::asm::delay(48_000);
    }
    t.cr1().modify(|w| w.set_cen(false));
    let count = t.cnt().read();
    t.smcr().modify(|w| w.set_ece(false));
    pac::GPIOA.moder().modify(|w| w.set_moder(0, Moder::INPUT));
    count
}

/// Bring up the AS3935: defaults, the balloon configuration, the RC
/// oscillator calibration, then the antenna: the LCO for each TUN_CAP,
/// counted on TIM2, and the cap closest to 500 kHz. PA0's interrupt is not
/// listened to meanwhile, since the pin carries the oscillator.
async fn as3935_bring_up(dev: &mut As3935<Dev, Delay>) -> Result<Option<as3935::Tuning>, as3935::Error<I2cFault>> {
    dev.preset_default().await?;
    dev.configure(&as3935::Config::BALLOON).await?;
    dev.calibrate_rco().await?;
    let mut measured = [None; 16];
    for (cap, m) in measured.iter_mut().enumerate() {
        beat(Task::Sensors, Phase::As3935);
        dev.display_lco(cap as u8, LcoDivider::Div16).await?;
        Timer::after_millis(u64::from(as3935::LCO_STARTUP_MS)).await;
        let count = count_lco(100).await;
        *m = Some(as3935::lco_hz_from_count(count, LcoDivider::Div16, 100));
    }
    dev.stop_display().await?;
    let tuning = as3935::choose_tun_cap(&measured);
    if let Some(t) = tuning {
        dev.set_tun_cap(t.tun_cap).await?;
    }
    Ok(tuning)
}

#[embassy_executor::task]
pub async fn sensors_task(i2c: BoundedI2c, mut as3935_irq: ExtiInput<'static, Async>) {
    *BUS.lock().await = Some(i2c);
    let policy = BusPolicy::DEFAULT;
    let mut health = BusHealth::new();

    // Who answers on the bus, for the bench log: a single 0x00 byte, which
    // on these parts sets a register pointer or begins a command and
    // changes nothing, to 0x01 through 0x03 (the AS3935's three strap
    // choices) and 0x08 through 0x77 (0x04 to 0x07 are the high-speed
    // master codes, which nothing acknowledges).
    // A write, not a read: Embassy's DMA read of an address nobody
    // acknowledges ends only at the timeout, and an empty write never
    // reaches the bus. Each address beats; three timeouts in a row (a bus
    // that does not clock at all) end the scan.
    let mut answered: heapless::Vec<u8, 16> = heapless::Vec::new();
    let mut timeouts = 0u8;
    for addr in (0x01u8..=0x03).chain(0x08..=0x77) {
        beat(Task::Sensors, Phase::BusRecover);
        match Dev.write(addr, &[0x00]).await {
            Ok(()) => {
                let _ = answered.push(addr);
                timeouts = 0;
            }
            Err(I2cFault::Timeout) => {
                timeouts += 1;
                if timeouts >= 3 {
                    defmt::warn!("i2c: three timeouts in a row at {=u8:#x}, scan stopped", addr);
                    break;
                }
            }
            Err(_) => timeouts = 0,
        }
    }
    defmt::info!("i2c: answering {=[u8]:#x}", answered.as_slice());

    // The BMV080: who answers.
    beat(Task::Sensors, Phase::Bmv080);
    {
        let mut dev = Dev;
        if let Ok(p) = bmv080::probe(&mut dev).await
            && let Some(addr) = p.address()
        {
            defmt::info!("bmv080 answers at {=u8:#x}; not read without the SDK", addr);
        }
    }

    let mut scd = Scd40::new(Dev, Delay);
    beat(Task::Sensors, Phase::Scd40);
    let r = scd.init().await;
    if let Err(e) = &r {
        defmt::warn!("scd40 init: {}", e);
    }
    let mut scd_up = r.is_ok();
    record(&mut health, Device::Scd40, r.as_ref().err().map(boyant_sensors::bus::Classify::fault), &policy);

    let mut bme = Bme688::new(Dev, Delay, bme688::ADDRESS);
    beat(Task::Sensors, Phase::Bme688);
    let r = bme.init().await;
    if let Err(e) = &r {
        defmt::warn!("bme688 init: {}", e);
    }
    let mut bme_up = r.is_ok();
    record(&mut health, Device::Bme688, r.as_ref().err().map(boyant_sensors::bus::Classify::fault), &policy);

    let mut lightning = As3935::new(Dev, Delay);
    beat(Task::Sensors, Phase::As3935);
    let listen = shared::with(|s| s.cfg.as3935_listen);
    match as3935_bring_up(&mut lightning).await {
        Ok(t) => {
            health.record_success(Device::As3935);
            if let Some(t) = t {
                defmt::info!("as3935: TUN_CAP {} at {} Hz, in tolerance {}", t.tun_cap, t.lco_hz, t.within_tolerance);
            }
            if !listen {
                // 1 uA asleep against 60 uA listening (POWER_OPTIONS.md).
                let _ = lightning.power_down().await;
            }
        }
        Err(e) => record(&mut health, Device::As3935, Some(boyant_sensors::bus::Classify::fault(&e)), &policy),
    }

    loop {
        // An hourly re-beat keeps a task with no job for a day from reading
        // as stalled (landed and stored modes read no sensors).
        beat_wait(Task::Sensors, Phase::Wait, 3_600_000);
        let (id, job) = match select3(
            SENSOR_JOB.wait(),
            as3935_irq.wait_for_rising_edge(),
            Timer::after_secs(3_600),
        )
        .await
        {
            Either3::First(job) => job,
            Either3::Third(()) => continue,
            Either3::Second(()) => {
                beat(Task::Sensors, Phase::As3935);
                match lightning.read_event().await {
                    Ok(ev) => {
                        if ev.interrupt == as3935::Interrupt::Lightning {
                            shared::with(|s| {
                                s.readings.strikes = s.readings.strikes.saturating_add(1);
                                s.readings.last_strike_km = ev.distance.km().or(Some(0x3F));
                            });
                        }
                        health.record_success(Device::As3935);
                    }
                    Err(e) => record(&mut health, Device::As3935, Some(boyant_sensors::bus::Classify::fault(&e)), &policy),
                }
                continue;
            }
        };
        let now = uptime_s();
        if job.bme688 {
            // Cleared before every attempt: a BME688 that stopped answering
            // must not leave its last pressure to be fed to the mode machine
            // as a fresh sample, every wake, until it reads as landed.
            shared::with(|s| {
                s.readings.temp_cc = None;
                s.readings.pressure_pa = None;
                s.readings.rh_cpct = None;
                s.readings.gas_ohm = None;
            });
        }
        if job.bme688 && health.attempt(Device::Bme688, now) != Attempt::Skip {
            beat(Task::Sensors, Phase::Bme688);
            // A sensor that did not come up at boot is brought up when it
            // is next due: its calibration must be read before a reading.
            // A bring-up that fails is the fault filed (a NACK, for a
            // sensor that is not there), not the driver's refusal to
            // measure uncalibrated.
            if !bme_up {
                match bme.init().await {
                    Ok(_) => bme_up = true,
                    Err(e) => record(&mut health, Device::Bme688, Some(boyant_sensors::bus::Classify::fault(&e)), &policy),
                }
            }
            if bme_up {
                match bme.measure(&bme688::Config::default()).await {
                    Ok(r) => {
                        shared::with(|s| {
                            s.readings.temp_cc = Some(r.temp_cc);
                            s.readings.pressure_pa = Some(r.pressure_pa);
                            s.readings.rh_cpct = Some((r.rh_mpct / 10).min(u32::from(u16::MAX)) as u16);
                            s.readings.gas_ohm = r.gas_valid.then_some(r.gas_ohm);
                        });
                        record(&mut health, Device::Bme688, None, &policy);
                    }
                    Err(e) => record(&mut health, Device::Bme688, Some(boyant_sensors::bus::Classify::fault(&e)), &policy),
                }
            }
        }
        if job.scd40 {
            shared::with(|s| {
                s.readings.co2_ppm = None;
                s.readings.scd40_temp_cc = None;
            });
        }
        if job.scd40 && health.attempt(Device::Scd40, now) != Attempt::Skip {
            beat(Task::Sensors, Phase::Scd40);
            if !scd_up {
                match scd.init().await {
                    Ok(_) => scd_up = true,
                    Err(e) => record(&mut health, Device::Scd40, Some(boyant_sensors::bus::Classify::fault(&e)), &policy),
                }
            }
            if scd_up {
                let pressure = shared::with(|s| s.readings.pressure_pa);
                match scd.measure_once(pressure, &scd40::Timing::DEFAULT).await {
                    Ok(m) => {
                        shared::with(|s| {
                            s.readings.co2_ppm = Some(m.co2_ppm);
                            s.readings.scd40_temp_cc = Some(m.temp_cc);
                        });
                        record(&mut health, Device::Scd40, None, &policy);
                    }
                    Err(e) => record(&mut health, Device::Scd40, Some(boyant_sensors::bus::Classify::fault(&e)), &policy),
                }
            }
        }
        SENSOR_DONE.signal((id, ()));
    }
}
