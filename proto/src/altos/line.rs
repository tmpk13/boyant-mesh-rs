// Ported from AltOS 1.9.22 src/kernel/ao_monitor.c, Copyright (C) 2012
// Keith Packard <keithp@keithp.com>; GPL-2.0-or-later.

//! The text line an AltOS ground station (TeleDongle, TeleBT) prints over
//! USB or Bluetooth for each packet it receives, which AltosUI reads and
//! which captures are made of.
//!
//! AltOS writes it in `ao_monitor_put` (`ao_monitor.c:246-255`); altoslib
//! reads it in `AltosTelemetry.parse` and `parse_hex`
//! (`AltosTelemetry.java:96-158`), after `AltosLink.add_string` has sent
//! every line starting with `TELEM` or `CRC` its way
//! (`AltosLink.java:288`):
//!
//! ```text
//! TELEM 22<32 packet bytes><rssi><status><checksum>
//! ```
//!
//! - `TELEM`, one space, then lowercase hex with no spaces (altoslib also
//!   takes uppercase).
//! - A length byte: the packet and the two status bytes, 0x22 for AltOS's
//!   32-byte packets.
//! - The 32 packet bytes as received.
//! - The RSSI byte: AltOS clamps the chip's reading to -11 dBm and stores
//!   (dBm + 74) * 2 (`ao_cc1200.c:1102-1110`, `AO_RADIO_FROM_RSSI`,
//!   `ao.h:542`); altoslib reads it back as byte / 2 - 74.
//! - The status byte: CRC_OK in bit 7, the LQI in bits 6:0.
//! - A checksum: 0x5a plus every byte after the length byte, modulo 256.
//!
//! A packet whose CRC failed is printed all the same, with CRC_OK clear;
//! altoslib drops it with an `AltosCRCException`. AltOS's legacy monitor
//! mode prints `CRC INVALID RSSI <dBm>` instead (`ao_monitor.c:229`), which
//! altoslib also reads.

use super::{PACKET_LEN, Packet, rssi_from_telem, telem_rssi_byte, telem_status_byte};

/// Bytes after `TELEM `: the length byte, the packet, RSSI, status,
/// checksum.
const FRAME_LEN: usize = 1 + PACKET_LEN + 2 + 1;

/// Characters in a TELEM line for a 32-byte packet, without the line end.
pub const TELEM_LINE_LEN: usize = 6 + 2 * FRAME_LEN;

/// The checksum's starting value, `ao_monitor.c:248` and
/// `AltosTelemetry.java:51`.
const CHECKSUM_SEED: u8 = 0x5a;

/// A TELEM line, decoded.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct TelemLine {
    pub packet: Packet,
    /// The RSSI byte as sent, AltOS's half-dB units.
    pub rssi_byte: u8,
    /// The status byte as sent.
    pub status: u8,
    /// RSSI, dBm, as AltosUI shows it.
    pub rssi_dbm: i16,
    pub lqi: u8,
    /// The CRC matched; AltosUI ignores the packet otherwise.
    pub crc_ok: bool,
}

/// A line a ground station prints about received telemetry.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum MonitorLine {
    Telem(TelemLine),
    /// The legacy monitor's report of a bad packet.
    CrcInvalid {
        rssi_dbm: i16,
    },
}

/// Why a line is not a packet.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum LineError {
    /// Not a `TELEM` or `CRC INVALID` line (a `VERSION` line from AltOS's
    /// older text format, a command reply, ...).
    NotTelemetry,
    /// A word is missing or malformed.
    Malformed,
    /// The hex has an odd number of digits.
    OddLength,
    /// A character that is not a hex digit.
    BadHex,
    /// The frame is this many bytes, not the 36 of a 32-byte packet
    /// (altoslib's legacy 95- and 94-byte formats are not decoded here).
    Length(usize),
    /// The length byte does not match the frame.
    LengthByte(u8),
    /// The checksum does not match: what the bytes add up to, and what the
    /// line says.
    Checksum { computed: u8, found: u8 },
}

fn hex_digit(c: u8) -> Option<u8> {
    match c {
        b'0'..=b'9' => Some(c - b'0'),
        b'a'..=b'f' => Some(c - b'a' + 10),
        b'A'..=b'F' => Some(c - b'A' + 10),
        _ => None,
    }
}

const HEX: &[u8; 16] = b"0123456789abcdef";

fn checksum(bytes: &[u8]) -> u8 {
    bytes
        .iter()
        .fold(CHECKSUM_SEED, |sum, &b| sum.wrapping_add(b))
}

/// Read one line from a ground station.
pub fn parse_monitor_line(line: &str) -> Result<MonitorLine, LineError> {
    let mut words = line.split_ascii_whitespace();
    match words.next() {
        Some("TELEM") => {
            let hex = words.next().ok_or(LineError::Malformed)?;
            parse_telem_hex(hex).map(MonitorLine::Telem)
        }
        Some("CRC") => {
            if words.next() != Some("INVALID") || words.next() != Some("RSSI") {
                return Err(LineError::Malformed);
            }
            let rssi_dbm = words
                .next()
                .and_then(|w| w.parse::<i16>().ok())
                .ok_or(LineError::Malformed)?;
            Ok(MonitorLine::CrcInvalid { rssi_dbm })
        }
        _ => Err(LineError::NotTelemetry),
    }
}

fn parse_telem_hex(hex: &str) -> Result<TelemLine, LineError> {
    let digits = hex.as_bytes();
    if !digits.len().is_multiple_of(2) {
        return Err(LineError::OddLength);
    }
    let n = digits.len() / 2;
    if n != FRAME_LEN {
        return Err(LineError::Length(n));
    }
    let mut frame = [0u8; FRAME_LEN];
    let (pairs, _) = digits.as_chunks::<2>();
    for (byte, &[hi, lo]) in frame.iter_mut().zip(pairs) {
        match (hex_digit(hi), hex_digit(lo)) {
            (Some(h), Some(l)) => *byte = (h << 4) | l,
            _ => return Err(LineError::BadHex),
        }
    }
    let [len, body @ .., sum] = frame;
    if usize::from(len) != FRAME_LEN - 2 {
        return Err(LineError::LengthByte(len));
    }
    let computed = checksum(&body);
    if computed != sum {
        return Err(LineError::Checksum {
            computed,
            found: sum,
        });
    }
    let mut packet = [0u8; PACKET_LEN];
    for (d, s) in packet.iter_mut().zip(body.iter()) {
        *d = *s;
    }
    let rssi_byte = body.get(PACKET_LEN).copied().unwrap_or(0);
    let status = body.get(PACKET_LEN + 1).copied().unwrap_or(0);
    Ok(TelemLine {
        packet,
        rssi_byte,
        status,
        rssi_dbm: rssi_from_telem(rssi_byte),
        lqi: status & 0x7f,
        crc_ok: status & 0x80 != 0,
    })
}

/// The TELEM line a ground station prints for `packet` received at
/// `rssi_dbm` with link quality `lqi`, without the line end (AltOS sends
/// `\n`). ASCII throughout.
pub fn format_telem_line(
    packet: &Packet,
    rssi_dbm: i16,
    lqi: u8,
    crc_ok: bool,
) -> [u8; TELEM_LINE_LEN] {
    let mut frame = [0u8; FRAME_LEN];
    frame[0] = (FRAME_LEN - 2) as u8;
    for (d, s) in frame.iter_mut().skip(1).zip(packet.iter()) {
        *d = *s;
    }
    frame[1 + PACKET_LEN] = telem_rssi_byte(rssi_dbm);
    frame[2 + PACKET_LEN] = telem_status_byte(crc_ok, lqi);
    frame[FRAME_LEN - 1] = checksum(frame.get(1..FRAME_LEN - 1).unwrap_or(&[]));
    let mut out = [0u8; TELEM_LINE_LEN];
    for (d, s) in out.iter_mut().zip(b"TELEM ".iter()) {
        *d = *s;
    }
    let (pairs, _) = out.get_mut(6..).unwrap_or_default().as_chunks_mut::<2>();
    for (pair, &b) in pairs.iter_mut().zip(frame.iter()) {
        *pair = [HEX[usize::from(b >> 4)], HEX[usize::from(b & 0x0f)]];
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::string::String;

    fn sample_packet() -> Packet {
        let mut p = [0u8; PACKET_LEN];
        for (i, b) in p.iter_mut().enumerate() {
            *b = (i as u8).wrapping_mul(7).wrapping_add(3);
        }
        p
    }

    fn as_str(line: &[u8]) -> &str {
        core::str::from_utf8(line).unwrap()
    }

    #[test]
    fn a_line_is_altos_frame_in_lowercase_hex() {
        let p = sample_packet();
        let line = format_telem_line(&p, -80, 42, true);
        let s = as_str(&line);
        assert_eq!(s.len(), TELEM_LINE_LEN);
        assert!(s.starts_with("TELEM 22"), "{s}");
        // Packet bytes follow the length byte.
        assert_eq!(&s[8..14], "030a11");
        // RSSI -80 dBm: (-80 + 74) * 2 = -12 = 0xf4; status 0x80 | 42.
        assert_eq!(&s[72..76], "f4aa");
        // The checksum, recomputed by hand: 0x5a + all 34 bytes.
        let sum = p
            .iter()
            .fold(0x5au8, |s, &b| s.wrapping_add(b))
            .wrapping_add(0xf4)
            .wrapping_add(0xaa);
        assert_eq!(&s[76..78], std::format!("{sum:02x}"));
        assert!(
            s[6..]
                .bytes()
                .all(|c| c.is_ascii_digit() || (b'a'..=b'f').contains(&c)),
            "{s}"
        );
    }

    #[test]
    fn a_line_round_trips() {
        let p = sample_packet();
        for (rssi, lqi, crc) in [(-80i16, 42u8, true), (-11, 0, false), (-128, 127, true)] {
            let line = format_telem_line(&p, rssi, lqi, crc);
            match parse_monitor_line(as_str(&line)) {
                Ok(MonitorLine::Telem(t)) => {
                    assert_eq!(t.packet, p);
                    assert_eq!(t.rssi_dbm, rssi);
                    assert_eq!(t.lqi, lqi);
                    assert_eq!(t.crc_ok, crc);
                }
                other => panic!("{other:?}"),
            }
        }
        // AltOS clamps strong signals to -11 dBm before printing.
        let line = format_telem_line(&p, -3, 1, true);
        match parse_monitor_line(as_str(&line)) {
            Ok(MonitorLine::Telem(t)) => assert_eq!(t.rssi_dbm, -11),
            other => panic!("{other:?}"),
        }
    }

    /// A line built by hand as ao_monitor.c prints it, read the way
    /// AltosTelemetry.parse_hex reads it.
    #[test]
    fn a_hand_built_line_decodes() {
        let mut frame = std::vec::Vec::new();
        frame.push(34u8);
        let p = sample_packet();
        frame.extend_from_slice(&p);
        frame.push(0x10); // (-66 + 74) * 2
        frame.push(0x80 | 5);
        let sum = frame[1..].iter().fold(0x5au8, |s, &b| s.wrapping_add(b));
        frame.push(sum);
        let mut line = String::from("TELEM ");
        for b in &frame {
            line.push_str(&std::format!("{b:02X}"));
        }
        line.push('\n');
        match parse_monitor_line(&line) {
            Ok(MonitorLine::Telem(t)) => {
                assert_eq!(t.packet, p);
                assert_eq!(t.rssi_byte, 0x10);
                assert_eq!(t.rssi_dbm, -66);
                assert_eq!(t.status, 0x85);
                assert_eq!(t.lqi, 5);
                assert!(t.crc_ok);
            }
            other => panic!("{other:?}"),
        }
    }

    #[test]
    fn bad_lines_are_named() {
        let good = format_telem_line(&sample_packet(), -70, 3, true);
        let good = as_str(&good);
        assert_eq!(
            parse_monitor_line("VERSION 4 c KD7SQG n 236"),
            Err(LineError::NotTelemetry)
        );
        assert_eq!(parse_monitor_line(""), Err(LineError::NotTelemetry));
        assert_eq!(parse_monitor_line("TELEM"), Err(LineError::Malformed));
        assert_eq!(
            parse_monitor_line(&good[..good.len() - 1]),
            Err(LineError::OddLength)
        );
        assert_eq!(
            parse_monitor_line(&good[..good.len() - 2]),
            Err(LineError::Length(35))
        );
        let mut bad = String::from(good);
        bad.replace_range(10..11, "g");
        assert_eq!(parse_monitor_line(&bad), Err(LineError::BadHex));
        let mut bad = String::from(good);
        bad.replace_range(6..8, "21");
        assert_eq!(parse_monitor_line(&bad), Err(LineError::LengthByte(0x21)));
        let mut bad = String::from(good);
        let last = u8::from_str_radix(&good[76..78], 16).unwrap();
        bad.replace_range(76..78, &std::format!("{:02x}", last.wrapping_add(1)));
        assert_eq!(
            parse_monitor_line(&bad),
            Err(LineError::Checksum {
                computed: last,
                found: last.wrapping_add(1)
            })
        );
    }

    #[test]
    fn the_legacy_crc_report_parses() {
        assert_eq!(
            parse_monitor_line("CRC INVALID RSSI -97"),
            Ok(MonitorLine::CrcInvalid { rssi_dbm: -97 })
        );
        assert_eq!(
            parse_monitor_line("CRC INVALID RSSI  -7\n"),
            Ok(MonitorLine::CrcInvalid { rssi_dbm: -7 })
        );
        assert_eq!(parse_monitor_line("CRC INVALID"), Err(LineError::Malformed));
        assert_eq!(
            parse_monitor_line("CRC INVALID RSSI x"),
            Err(LineError::Malformed)
        );
    }
}
