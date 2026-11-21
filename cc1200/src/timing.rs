//! How long a packet is on the air, and the bounds the driver waits for it.
//!
//! AltOS waits for the end-of-packet interrupt with no timeout at all
//! (`ao_radio_run`, ao_cc1200.c:794). Here the wait is the frame's airtime
//! plus a margin, computed from the configuration:
//!
//! - preamble: 4 bytes of 0xAA (PREAMBLE_CFG1, ao_cc1200.c:363-364);
//! - sync: 16 bits, 0xD391 (SYNC_CFG1, ao_cc1200_CC1200.h:33-37);
//! - payload: the chip's FEC, the CC1101-compatible convolutional code
//!   (SWRU346B section 5.3), codes the payload, its CRC-16 and one or two
//!   trellis-termination bytes that make the count even, at rate 1/2. That
//!   is AltOS's own software encoder's arithmetic too (`ao_fec_prepare`,
//!   kernel/ao_fec_tx.c:66-81): 32 bytes + 2 CRC + 2 = 36 bytes, 72 on air.
//!
//! A 32-byte AltOS packet is 32 + 16 + 576 = 624 symbols: 16.25 ms at
//! 38400 symbols/s, 65 ms at 9600, 260 ms at 2400.
//!
//! The RDF tone (ao_cc1200.c:422-466) has no preamble, the same 16-bit
//! sync, and raw bytes at 2000 symbols/s: 4 ms per byte.

use crate::setup::Rate;

/// Preamble symbols: 4 bytes.
pub const PREAMBLE_BITS: u32 = 32;
/// Sync word symbols.
pub const SYNC_BITS: u32 = 16;
/// The RDF tone's symbol rate, ao_cc1200.c:422-435.
pub const RDF_SYMBOLS_PER_S: u32 = 2_000;

/// Fixed slack on every end-of-packet wait: the synthesizer's settling and
/// calibration before the preamble (at most 369 us, SWRS123D section 4.13),
/// the MCU timer's granularity and the executor's latency.
pub const EDGE_MARGIN_MS: u32 = 10;

/// Bytes on the air after FEC for `payload` bytes: the payload and the
/// CRC-16, one trellis byte if that is odd and two if it is even, doubled.
pub const fn fec_bytes(payload: u32) -> u32 {
    let n = payload + 2;
    let trellis = if n.is_multiple_of(2) { 2 } else { 1 };
    2 * (n + trellis)
}

/// Symbols in a packet frame of `payload` bytes: preamble, sync, coded
/// payload.
pub const fn packet_symbols(payload: u32) -> u32 {
    PREAMBLE_BITS + SYNC_BITS + 8 * fec_bytes(payload)
}

/// Airtime of a `payload`-byte packet at `rate`, microseconds, rounded up.
pub const fn packet_airtime_us(rate: Rate, payload: u32) -> u32 {
    airtime_us(packet_symbols(payload), rate.symbols_per_s())
}

/// Airtime of an RDF tone of `len` bytes, microseconds, rounded up.
pub const fn rdf_airtime_us(len: u8) -> u32 {
    airtime_us(SYNC_BITS + 8 * len as u32, RDF_SYMBOLS_PER_S)
}

const fn airtime_us(symbols: u32, per_s: u32) -> u32 {
    let us = (symbols as u64 * 1_000_000).div_ceil(per_s as u64);
    if us > u32::MAX as u64 {
        u32::MAX
    } else {
        us as u32
    }
}

/// The end-of-packet bound for a frame of `airtime_us`: half again the
/// airtime, which covers a symbol clock a third slow, plus
/// [`EDGE_MARGIN_MS`], in whole milliseconds rounded up.
pub const fn edge_bound_ms(airtime_us: u32) -> u32 {
    let stretched = airtime_us as u64 * 3 / 2;
    let ms = stretched.div_ceil(1000) + EDGE_MARGIN_MS as u64;
    if ms > u32::MAX as u64 {
        u32::MAX
    } else {
        ms as u32
    }
}

/// The bound on a 32-byte AltOS packet's end at `rate`: what transmit waits
/// after STX, and what receive waits once a sync word has been seen. 35 ms
/// at 38400, 108 ms at 9600, 400 ms at 2400.
pub const fn packet_bound_ms(rate: Rate) -> u32 {
    edge_bound_ms(packet_airtime_us(rate, crate::setup::PACKET_LEN as u32))
}

/// The bound on an RDF tone of `len` bytes: 772 ms for the longest, 125.
pub const fn rdf_bound_ms(len: u8) -> u32 {
    edge_bound_ms(rdf_airtime_us(len))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fec_follows_altos_software_encoder() {
        // ao_fec_prepare: CRC, then 2 - (len & 1) terminators.
        for len in 0u32..=126 {
            let altos = len + 2 + (2 - (len & 1));
            assert_eq!(fec_bytes(len), 2 * altos, "len {len}");
        }
        assert_eq!(fec_bytes(32), 72);
    }

    #[test]
    fn a_32_byte_packet_is_624_symbols() {
        assert_eq!(packet_symbols(32), 624);
        assert_eq!(packet_airtime_us(Rate::Baud38400, 32), 16_250);
        assert_eq!(packet_airtime_us(Rate::Baud9600, 32), 65_000);
        assert_eq!(packet_airtime_us(Rate::Baud2400, 32), 260_000);
    }

    #[test]
    fn bounds_are_half_again_the_airtime_plus_the_margin() {
        assert_eq!(packet_bound_ms(Rate::Baud38400), 35);
        assert_eq!(packet_bound_ms(Rate::Baud9600), 108);
        assert_eq!(packet_bound_ms(Rate::Baud2400), 400);
        // Every bound covers AltOS's own stretch after sync,
        // size * (8 * 2 * 10) / rate in ms for the 34 bytes it reads
        // (ao_cc1200.c:1083-1089), with room to spare.
        for (rate, per) in [
            (Rate::Baud38400, 384),
            (Rate::Baud9600, 96),
            (Rate::Baud2400, 24),
        ] {
            let altos_ms = 34 * (8 * 2 * 10) / per;
            assert!(packet_bound_ms(rate) > altos_ms + EDGE_MARGIN_MS);
        }
    }

    #[test]
    fn the_rdf_tone_is_four_ms_a_byte() {
        // 125 bytes: AltOS's 500 ms tone (AO_RDF_LENGTH_MS / 4, ao.h:284-295)
        // plus 8 ms of sync.
        assert_eq!(rdf_airtime_us(125), 508_000);
        assert_eq!(rdf_bound_ms(125), 772);
        assert_eq!(rdf_airtime_us(1), 12_000);
    }

    #[test]
    fn nothing_overflows_at_the_extremes() {
        assert_eq!(
            edge_bound_ms(u32::MAX),
            (u32::MAX as u64 * 3 / 2).div_ceil(1000) as u32 + EDGE_MARGIN_MS
        );
        assert!(rdf_bound_ms(255) > rdf_bound_ms(125));
    }
}
