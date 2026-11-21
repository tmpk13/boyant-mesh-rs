//! What can go wrong, named so the firmware can log a fault and count it.

use crate::setup::Mismatch;

/// The driver operation an error happened in.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Op {
    Configure,
    HardReset,
    Wake,
    Sleep,
    Transmit,
    Receive,
    Rdf,
    Cw,
}

/// Which bounded wait expired.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Wait {
    /// CHIP_RDYn never went low: after a wake, a reset or SRES.
    Ready,
    /// SIDLE never brought the chip to IDLE (AltOS's unbounded loop,
    /// ao_cc1200.c:234-242).
    Idle,
    /// The synthesizer calibration (SCAL) never finished.
    Calibration,
    /// The chip was not in IDLE when told to SLEEP, so SPWD would not act.
    Sleep,
    /// GPIO2 never fell at the end of the packet (AltOS waits forever,
    /// ao_cc1200.c:794).
    EndOfPacket,
    /// The step bound itself: never expected, since the state-space model
    /// shows every operation ends well inside it.
    Steps,
}

/// A receive that the chip ended without a packet, from MARC_STATUS1
/// (ao_cc1200.c:1048-1058) or from the FIFO count.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum RxFailure {
    /// MARC_STATUS1 RX_TIMEOUT.
    Timeout,
    /// MARC_STATUS1 RX_TERMINATION (carrier sense or PQT).
    Termination,
    /// MARC_STATUS1 EWOR_SYNC_LOST.
    EworSyncLost,
    /// MARC_STATUS1 MAXIMUM_LENGTH.
    MaximumLength,
    /// MARC_STATUS1 RX_FIFO_OVERFLOW; the FIFO was flushed with SFRX.
    FifoOverflow,
    /// MARC_STATUS1 RX_FIFO_UNDERFLOW; the FIFO was flushed with SFRX.
    FifoUnderflow,
    /// After the end-of-packet edge MARC_STATUS1 kept a value outside the
    /// outcome table (AltOS re-reads it without bound, ao_cc1200.c:1059-1062).
    NoOutcome(u8),
    /// NUM_RXBYTES was not the 34 bytes a packet and its two status bytes
    /// leave.
    Length(u8),
}

/// A driver error. After every one of them the chip has been left in
/// IDLE or SLEEP, or reset by RADIO_RST, with the PA off.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error {
    /// A configuration or an argument out of range; nothing was sent to the
    /// chip.
    Invalid,
    /// PARTNUMBER read neither 0x20 (CC1200) nor 0x21 (CC1201), even after
    /// a reset. The chip has been reset with RADIO_RST.
    PartNumber(u8),
    /// A configured register read back different from what was written:
    /// the first one, in address order. The firmware resets the chip
    /// ([`crate::Cc1200::hard_reset`]).
    Readback(Mismatch),
    /// A bounded wait expired. RADIO_RST was pulsed and the chip
    /// reconfigured; [`crate::Cc1200::is_configured`] tells whether that
    /// worked.
    Timeout { op: Op, wait: Wait },
    /// An SPI transfer failed; handled like an unresponsive chip: reset and
    /// reconfigured.
    Bus { op: Op },
    /// The receive ended without a packet.
    Receive(RxFailure),
    /// The chip was in TX_FIFO_ERR after a transmission (the TX FIFO
    /// underflowed or overflowed); flushed with SFTX, and what went out is
    /// not the packet.
    TxFifo,
}
