//! Policy for the I2C bus manager: how a fault is classified, when the bus
//! needs the nine-clock recovery, when a device counts as absent, and when
//! an absent device is probed again.
//!
//! Pure policy over plain values. The bus manager does the I/O (the bound
//! on each transaction, the recovery itself) and feeds outcomes in here;
//! time is seconds since boot, from the caller.
//!
//! Intended use: the bus manager's error type is [`I2cFault`], so a
//! timeout it detects reaches the drivers and comes back out of their
//! errors intact ([`Classify`]). It runs the recovery as soon as a
//! transaction fails with a fault for which [`I2cFault::needs_recovery`]
//! holds, so the next transaction starts on an idle bus. The task that owns
//! a device records one outcome per operation (a reading, a probe) in
//! [`BusHealth`], not one per transaction: an operation stops at its first
//! failed transaction, and a probe that expects NACKs from empty addresses
//! (the BMV080's four) is one operation with one outcome.
//!
//! A device holding SDA low makes whichever device is addressed next fail,
//! so faults can land on the wrong device. That still ends well: every
//! device the stuck bus fails goes absent and is re-probed with a growing
//! interval, and the first success clears it.

use embedded_hal::i2c::{ErrorKind, NoAcknowledgeSource};

/// What went wrong, in the terms the policy acts on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum I2cFault {
    /// The bus manager's bound on one transaction expired: a device
    /// stretching SCL without end, SDA held low, or a peripheral that never
    /// finished. embedded-hal has no error kind for this, so only the bus
    /// manager reports it.
    Timeout,
    /// Arbitration lost. With a single master this means SDA did not follow
    /// what the master drove: a device holding it low, or noise.
    ArbitrationLoss,
    /// A START or STOP where none belongs: a glitch, or a device that lost
    /// count of the clocks.
    Bus,
    /// Nobody acknowledged the address: the device is missing, unpowered or
    /// busy. The SCD4x refuses a read this way when it has no data.
    NackAddress,
    /// The device acknowledged its address but refused a data byte.
    NackData,
    /// Not acknowledged, and the peripheral cannot tell which byte.
    NackUnknown,
    /// The peripheral's receive buffer overran.
    Overrun,
    /// Anything else the peripheral reports.
    Other,
    /// The transfer completed but its content failed a check: a CRC
    /// mismatch, a wrong chip id, a configuration that did not read back.
    /// Reported by drivers, never by the bus manager.
    Integrity,
    /// The device answers but never finishes: data that never becomes
    /// ready, a calibration that never completes. Reported by drivers.
    Stalled,
}

impl I2cFault {
    /// Classify an embedded-hal error kind. `ErrorKind` is non-exhaustive;
    /// kinds added after embedded-hal 1.0 count as [`I2cFault::Other`].
    pub fn from_kind(kind: ErrorKind) -> Self {
        match kind {
            ErrorKind::Bus => Self::Bus,
            ErrorKind::ArbitrationLoss => Self::ArbitrationLoss,
            ErrorKind::NoAcknowledge(NoAcknowledgeSource::Address) => Self::NackAddress,
            ErrorKind::NoAcknowledge(NoAcknowledgeSource::Data) => Self::NackData,
            ErrorKind::NoAcknowledge(NoAcknowledgeSource::Unknown) => Self::NackUnknown,
            ErrorKind::Overrun => Self::Overrun,
            _ => Self::Other,
        }
    }

    /// Whether the bus needs the nine-clock recovery before its next
    /// transaction.
    ///
    /// After a timeout, a lost arbitration or a misplaced START or STOP, a
    /// device may be stuck in the middle of a byte it is sending, holding
    /// SDA low. Nine SCL pulses with SDA released let it finish the byte
    /// and see a NACK, and a STOP then leaves the bus idle (NXP UM10204,
    /// I2C-bus specification, section 3.1.16 "Bus clear"). A NACK needs no
    /// recovery: the master has sent its STOP and the bus is idle; the
    /// device only declined. Integrity and stall faults happened on a
    /// healthy bus.
    pub fn needs_recovery(self) -> bool {
        matches!(self, Self::Timeout | Self::ArbitrationLoss | Self::Bus)
    }

    /// Whether this is one of the three NACKs.
    pub fn is_nack(self) -> bool {
        matches!(self, Self::NackAddress | Self::NackData | Self::NackUnknown)
    }
}

/// `I2cFault` doubles as the bus manager's error type. A timeout, an
/// integrity fault and a stall have no embedded-hal kind and report as
/// [`ErrorKind::Other`]; code that needs them uses [`Classify`] instead of
/// `kind()`.
impl embedded_hal::i2c::Error for I2cFault {
    fn kind(&self) -> ErrorKind {
        match self {
            Self::ArbitrationLoss => ErrorKind::ArbitrationLoss,
            Self::Bus => ErrorKind::Bus,
            Self::NackAddress => ErrorKind::NoAcknowledge(NoAcknowledgeSource::Address),
            Self::NackData => ErrorKind::NoAcknowledge(NoAcknowledgeSource::Data),
            Self::NackUnknown => ErrorKind::NoAcknowledge(NoAcknowledgeSource::Unknown),
            Self::Overrun => ErrorKind::Overrun,
            Self::Timeout | Self::Other | Self::Integrity | Self::Stalled => ErrorKind::Other,
        }
    }
}

/// An error the policy can count: the bus manager's own error type,
/// [`I2cFault`], and every driver error built on it.
pub trait Classify {
    /// The fault this error counts as.
    fn fault(&self) -> I2cFault;
}

impl Classify for I2cFault {
    fn fault(&self) -> I2cFault {
        *self
    }
}

/// The devices on the bus, for per-device health.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Device {
    Scd40,
    As3935,
    Bme688,
    Bmv080,
}

impl Device {
    /// How many devices there are.
    pub const COUNT: usize = 4;

    /// Every device, in index order.
    pub const ALL: [Device; Device::COUNT] = [
        Device::Scd40,
        Device::As3935,
        Device::Bme688,
        Device::Bmv080,
    ];

    /// This device's slot in per-device arrays.
    pub const fn index(self) -> usize {
        match self {
            Device::Scd40 => 0,
            Device::As3935 => 1,
            Device::Bme688 => 2,
            Device::Bmv080 => 3,
        }
    }
}

/// The policy's tunables.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Policy {
    /// Failed operations in a row after which a device counts as absent.
    /// Zero counts as one.
    pub absent_after: u8,
    /// Wait before the first re-probe of an absent device, seconds.
    pub reprobe_first_s: u32,
    /// Longest wait between re-probes, seconds. Each failed re-probe
    /// doubles the wait, up to this.
    pub reprobe_max_s: u32,
}

impl Policy {
    /// Three failures in a row: one transient fault (a glitch, a sensor
    /// busy for a moment) never takes a device out, and a missing device
    /// costs three NACKs, a few hundred microseconds at 100 kHz. Re-probes
    /// start a minute later and back off to one an hour, so a dead device
    /// that times out instead of NACKing costs little bus time over a
    /// flight, while one that comes back (a sensor recovering from the
    /// cold) rejoins within the hour.
    pub const DEFAULT: Policy = Policy {
        absent_after: 3,
        reprobe_first_s: 60,
        reprobe_max_s: 3600,
    };
}

impl Default for Policy {
    fn default() -> Self {
        Self::DEFAULT
    }
}

/// What to do with a device now.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Attempt {
    /// The device is present: use it.
    Use,
    /// The device is absent and a re-probe is due: probe it (its init
    /// sequence) and record the outcome.
    Reprobe,
    /// The device is absent and not due: leave it alone.
    Skip,
}

/// What a recorded fault calls for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Reaction {
    /// Run the nine-clock recovery before the next transaction, unless the
    /// bus manager already did when the transaction failed.
    pub recover_bus: bool,
    /// This fault made the device absent.
    pub went_absent: bool,
}

/// One device's health.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct DeviceHealth {
    /// Faults since boot, saturating.
    pub faults: u16,
    /// Failed operations since the last success, saturating.
    pub consecutive: u8,
    /// The device stopped answering; it is only re-probed now and then.
    pub absent: bool,
    /// The most recent fault, for telemetry.
    pub last_fault: Option<I2cFault>,
    /// When the next re-probe is due, seconds since boot; meaningful only
    /// while absent.
    next_probe_s: u32,
    /// The wait that set `next_probe_s`, seconds.
    reprobe_wait_s: u32,
}

impl DeviceHealth {
    /// A device not yet known to have failed.
    pub const fn new() -> Self {
        Self {
            faults: 0,
            consecutive: 0,
            absent: false,
            last_fault: None,
            next_probe_s: 0,
            reprobe_wait_s: 0,
        }
    }

    /// When the next re-probe is due, if the device is absent.
    pub fn next_probe_s(&self) -> Option<u32> {
        self.absent.then_some(self.next_probe_s)
    }

    /// What to do with the device at `now_s`.
    pub fn attempt(&self, now_s: u32) -> Attempt {
        if !self.absent {
            Attempt::Use
        } else if now_s >= self.next_probe_s {
            Attempt::Reprobe
        } else {
            Attempt::Skip
        }
    }

    /// An operation succeeded: the device is present again, its failure
    /// run is over and the re-probe wait starts again from the beginning.
    pub fn record_success(&mut self) {
        self.consecutive = 0;
        self.absent = false;
        self.reprobe_wait_s = 0;
    }

    /// An operation failed at `now_s`.
    ///
    /// While present, the device goes absent once `absent_after` failures
    /// run together, with its first re-probe `reprobe_first_s` later. While
    /// absent (a failed re-probe), the wait doubles, up to `reprobe_max_s`.
    pub fn record_fault(&mut self, fault: I2cFault, now_s: u32, policy: &Policy) -> Reaction {
        self.faults = self.faults.saturating_add(1);
        self.consecutive = self.consecutive.saturating_add(1);
        self.last_fault = Some(fault);
        let mut went_absent = false;
        if self.absent {
            self.reprobe_wait_s = self
                .reprobe_wait_s
                .saturating_mul(2)
                .min(policy.reprobe_max_s);
            self.next_probe_s = now_s.saturating_add(self.reprobe_wait_s);
        } else if self.consecutive >= policy.absent_after.max(1) {
            self.absent = true;
            went_absent = true;
            self.reprobe_wait_s = policy.reprobe_first_s.min(policy.reprobe_max_s);
            self.next_probe_s = now_s.saturating_add(self.reprobe_wait_s);
        }
        Reaction {
            recover_bus: fault.needs_recovery(),
            went_absent,
        }
    }
}

impl Default for DeviceHealth {
    fn default() -> Self {
        Self::new()
    }
}

/// Health of the whole bus: every device, and the recoveries run.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct BusHealth {
    devices: [DeviceHealth; Device::COUNT],
    /// Nine-clock recoveries run since boot, saturating.
    pub recoveries: u16,
    /// Recoveries after which SDA still read low, saturating: a device is
    /// holding the bus and only removing its power would free it.
    pub recoveries_failed: u16,
}

impl BusHealth {
    /// Every device present, nothing counted.
    pub const fn new() -> Self {
        Self {
            devices: [DeviceHealth::new(); Device::COUNT],
            recoveries: 0,
            recoveries_failed: 0,
        }
    }

    /// One device's health.
    pub fn device(&self, device: Device) -> &DeviceHealth {
        &self.devices[device.index()]
    }

    /// What to do with `device` at `now_s`.
    pub fn attempt(&self, device: Device, now_s: u32) -> Attempt {
        self.device(device).attempt(now_s)
    }

    /// An operation on `device` succeeded.
    pub fn record_success(&mut self, device: Device) {
        self.devices[device.index()].record_success();
    }

    /// An operation on `device` failed at `now_s`.
    pub fn record_fault(
        &mut self,
        device: Device,
        fault: I2cFault,
        now_s: u32,
        policy: &Policy,
    ) -> Reaction {
        self.devices[device.index()].record_fault(fault, now_s, policy)
    }

    /// The bus manager ran the recovery; `sda_released` is whether SDA read
    /// high afterwards.
    pub fn record_recovery(&mut self, sda_released: bool) {
        self.recoveries = self.recoveries.saturating_add(1);
        if !sda_released {
            self.recoveries_failed = self.recoveries_failed.saturating_add(1);
        }
    }
}

impl Default for BusHealth {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use embedded_hal::i2c::Error as _;

    const ALL_FAULTS: [I2cFault; 10] = [
        I2cFault::Timeout,
        I2cFault::ArbitrationLoss,
        I2cFault::Bus,
        I2cFault::NackAddress,
        I2cFault::NackData,
        I2cFault::NackUnknown,
        I2cFault::Overrun,
        I2cFault::Other,
        I2cFault::Integrity,
        I2cFault::Stalled,
    ];

    #[test]
    fn every_error_kind_is_classified() {
        use NoAcknowledgeSource::*;
        let cases = [
            (ErrorKind::Bus, I2cFault::Bus),
            (ErrorKind::ArbitrationLoss, I2cFault::ArbitrationLoss),
            (ErrorKind::NoAcknowledge(Address), I2cFault::NackAddress),
            (ErrorKind::NoAcknowledge(Data), I2cFault::NackData),
            (ErrorKind::NoAcknowledge(Unknown), I2cFault::NackUnknown),
            (ErrorKind::Overrun, I2cFault::Overrun),
            (ErrorKind::Other, I2cFault::Other),
        ];
        for (kind, fault) in cases {
            assert_eq!(I2cFault::from_kind(kind), fault, "{kind:?}");
        }
    }

    #[test]
    fn recovery_only_after_timeout_arbitration_loss_or_bus_error() {
        for fault in ALL_FAULTS {
            let want = matches!(
                fault,
                I2cFault::Timeout | I2cFault::ArbitrationLoss | I2cFault::Bus
            );
            assert_eq!(fault.needs_recovery(), want, "{fault:?}");
        }
    }

    #[test]
    fn nacks_are_nacks() {
        for fault in ALL_FAULTS {
            let want = matches!(
                fault,
                I2cFault::NackAddress | I2cFault::NackData | I2cFault::NackUnknown
            );
            assert_eq!(fault.is_nack(), want, "{fault:?}");
        }
    }

    #[test]
    fn kind_round_trips_where_embedded_hal_has_a_kind() {
        for fault in ALL_FAULTS {
            let back = I2cFault::from_kind(fault.kind());
            match fault {
                I2cFault::Timeout | I2cFault::Integrity | I2cFault::Stalled => {
                    assert_eq!(back, I2cFault::Other)
                }
                other => assert_eq!(back, other),
            }
            assert_eq!(fault.fault(), fault);
        }
    }

    #[test]
    fn device_indices_match_all() {
        for (i, d) in Device::ALL.iter().enumerate() {
            assert_eq!(d.index(), i);
        }
    }

    #[test]
    fn absent_after_the_set_number_of_failures_in_a_row() {
        let p = Policy::DEFAULT;
        let mut h = DeviceHealth::new();
        assert_eq!(h.attempt(0), Attempt::Use);
        let r = h.record_fault(I2cFault::NackAddress, 10, &p);
        assert_eq!(
            r,
            Reaction {
                recover_bus: false,
                went_absent: false
            }
        );
        h.record_fault(I2cFault::NackAddress, 11, &p);
        assert!(!h.absent);
        let r = h.record_fault(I2cFault::Timeout, 12, &p);
        assert_eq!(
            r,
            Reaction {
                recover_bus: true,
                went_absent: true
            }
        );
        assert!(h.absent);
        assert_eq!(h.faults, 3);
        assert_eq!(h.consecutive, 3);
        assert_eq!(h.last_fault, Some(I2cFault::Timeout));
        assert_eq!(h.next_probe_s(), Some(72));
    }

    #[test]
    fn a_success_breaks_the_run() {
        let p = Policy::DEFAULT;
        let mut h = DeviceHealth::new();
        h.record_fault(I2cFault::NackAddress, 0, &p);
        h.record_fault(I2cFault::NackAddress, 0, &p);
        h.record_success();
        h.record_fault(I2cFault::NackAddress, 0, &p);
        h.record_fault(I2cFault::NackAddress, 0, &p);
        assert!(!h.absent);
        assert_eq!(h.faults, 4);
        assert_eq!(h.consecutive, 2);
    }

    #[test]
    fn reprobes_back_off_by_doubling_up_to_the_cap() {
        let p = Policy::DEFAULT;
        let mut h = DeviceHealth::new();
        for _ in 0..3 {
            h.record_fault(I2cFault::NackAddress, 1000, &p);
        }
        assert_eq!(h.attempt(1000), Attempt::Skip);
        assert_eq!(h.attempt(1059), Attempt::Skip);
        assert_eq!(h.attempt(1060), Attempt::Reprobe);
        let mut now = 1060;
        let mut waits = std::vec::Vec::new();
        for _ in 0..10 {
            let r = h.record_fault(I2cFault::NackAddress, now, &p);
            assert!(!r.went_absent);
            let next = h.next_probe_s().unwrap();
            waits.push(next - now);
            assert_eq!(h.attempt(next - 1), Attempt::Skip);
            assert_eq!(h.attempt(next), Attempt::Reprobe);
            now = next;
        }
        assert_eq!(
            waits,
            [120, 240, 480, 960, 1920, 3600, 3600, 3600, 3600, 3600]
        );
    }

    #[test]
    fn a_successful_reprobe_brings_the_device_back_and_resets_the_backoff() {
        let p = Policy::DEFAULT;
        let mut h = DeviceHealth::new();
        for _ in 0..3 {
            h.record_fault(I2cFault::Timeout, 0, &p);
        }
        h.record_fault(I2cFault::Timeout, 60, &p);
        assert_eq!(h.next_probe_s(), Some(180));
        h.record_success();
        assert!(!h.absent);
        assert_eq!(h.attempt(181), Attempt::Use);
        assert_eq!(h.next_probe_s(), None);
        for _ in 0..3 {
            h.record_fault(I2cFault::Timeout, 500, &p);
        }
        assert_eq!(
            h.next_probe_s(),
            Some(560),
            "the wait starts over at the first one"
        );
    }

    #[test]
    fn counters_saturate_and_time_does_not_overflow() {
        let p = Policy::DEFAULT;
        let mut h = DeviceHealth::new();
        for _ in 0..70_000 {
            h.record_fault(I2cFault::Bus, u32::MAX, &p);
        }
        assert_eq!(h.faults, u16::MAX);
        assert_eq!(h.consecutive, u8::MAX);
        assert_eq!(h.next_probe_s(), Some(u32::MAX));
        assert_eq!(h.attempt(u32::MAX), Attempt::Reprobe);
    }

    #[test]
    fn zero_threshold_counts_as_one_and_first_wait_respects_the_cap() {
        let p = Policy {
            absent_after: 0,
            reprobe_first_s: 500,
            reprobe_max_s: 100,
        };
        let mut h = DeviceHealth::new();
        let r = h.record_fault(I2cFault::NackData, 7, &p);
        assert!(r.went_absent);
        assert_eq!(h.next_probe_s(), Some(107));
    }

    #[test]
    fn bus_health_keeps_devices_apart_and_counts_recoveries() {
        let p = Policy::DEFAULT;
        let mut b = BusHealth::new();
        for _ in 0..3 {
            b.record_fault(Device::Bme688, I2cFault::NackAddress, 5, &p);
        }
        assert_eq!(b.attempt(Device::Bme688, 5), Attempt::Skip);
        for d in [Device::Scd40, Device::As3935, Device::Bmv080] {
            assert_eq!(b.attempt(d, 5), Attempt::Use);
            assert_eq!(b.device(d).faults, 0);
        }
        b.record_success(Device::Bme688);
        assert_eq!(b.attempt(Device::Bme688, 5), Attempt::Use);
        assert_eq!(b.device(Device::Bme688).faults, 3);
        b.record_recovery(true);
        b.record_recovery(false);
        assert_eq!((b.recoveries, b.recoveries_failed), (2, 1));
        assert_eq!(BusHealth::default(), BusHealth::new());
    }
}
