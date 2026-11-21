// Ported from AltOS 1.9.22 src/kernel/ao_telemetry.h, src/kernel/ao_freq.c,
// src/kernel/ao.h and src/kernel/ao_monitor.c, Copyright (C) 2012 Keith
// Packard <keithp@keithp.com>; GPL-2.0-or-later.

//! AltOS telemetry: the 32-byte packets an Altus Metrum ground station
//! (TeleDongle, TeleBT) receives and AltosUI shows, the frequency word
//! AltOS tunes its CC1200 with, and the text line a ground station prints
//! for each packet it hears.
//!
//! The balloon presents itself as a TeleGPS (device 0x25): AltosUI then
//! tracks it on its map from location (0x05) and satellite (0x06) packets
//! and shows its battery from the configuration packet (0x04). Companion
//! packets (0x07) carry up to twelve 16-bit channels for the sensors and
//! the board's health.
//!
//! Every packet starts with the same header, little-endian like the rest
//! (`ao_telemetry.h:33-39`):
//!
//! | offset | field  | type |
//! |-|-|-|
//! | 0 | serial | u16 |
//! | 2 | tick   | u16, AltOS's 100 Hz clock, wrapping |
//! | 4 | type   | u8 |
//!
//! Layouts are in [`packets`]; offsets were checked against the C structs
//! with gcc and against the offsets altoslib's `AltosTelemetry*.java`
//! decoders read, and the tests hold every field to both.

pub mod line;
pub mod packets;

pub use line::{
    LineError, MonitorLine, TELEM_LINE_LEN, TelemLine, format_telem_line, parse_monitor_line,
};
pub use packets::{
    Companion, Configuration, Location, Satellite, Satellites, telegps_battery_mv,
    telegps_battery_sensor, text_field,
};

/// Bytes in a telemetry packet, `AO_MAX_TELEMETRY`, `ao_telemetry.h:30`.
pub const PACKET_LEN: usize = 32;

/// A telemetry packet as it goes to the radio.
pub type Packet = [u8; PACKET_LEN];

/// Packet types, `ao_telemetry.h:67`, `:86`, `:143`, `:163`.
pub const TYPE_CONFIGURATION: u8 = 0x04;
pub const TYPE_LOCATION: u8 = 0x05;
pub const TYPE_SATELLITE: u8 = 0x06;
pub const TYPE_COMPANION: u8 = 0x07;

/// TeleGPS's USB product id, which its configuration packet carries as the
/// device type (`AO_idProduct_NUMBER`, `ao_telemetry.c:379`); altoslib's
/// `AltosLib.product_telegps`.
pub const DEVICE_TELEGPS: u8 = 0x25;

/// AltOS's configuration version, `AO_CONFIG_MAJOR` and `AO_CONFIG_MINOR`,
/// `ao_config.h:66-67`, as every AltOS 1.9.22 device reports it
/// (`ao_telemetry.c:381-382`).
pub const CONFIG_MAJOR: u8 = 1;
pub const CONFIG_MINOR: u8 = 27;

/// Callsign and version field sizes, `AO_MAX_CALLSIGN` and
/// `AO_MAX_VERSION`, `ao_telemetry.h:25-26`.
pub const MAX_CALLSIGN: usize = 8;
pub const MAX_VERSION: usize = 8;

/// AltOS's clock rate, `AO_HERTZ`, `ao.h:117-118`.
pub const TICKS_PER_S: u32 = 100;

/// The fields every packet starts with.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Header {
    /// The board's AltOS serial number, how AltosUI tells boards apart.
    pub serial: u16,
    /// AltOS ticks (10 ms), the low 16 bits: it wraps every 655.36 s.
    pub tick: u16,
}

impl Header {
    /// The header of any packet, and its type byte (`struct
    /// ao_telemetry_generic`, `ao_telemetry.h:33-39`).
    pub fn decode(packet: &Packet) -> (Header, u8) {
        (
            Header {
                serial: get_u16(packet, 0),
                tick: get_u16(packet, 2),
            },
            get_u8(packet, 4),
        )
    }

    fn encode(&self, kind: u8) -> Packet {
        let mut p = [0u8; PACKET_LEN];
        put_u16(&mut p, 0, self.serial);
        put_u16(&mut p, 2, self.tick);
        put_u8(&mut p, 4, kind);
        p
    }
}

/// The tick for a time in milliseconds: AltOS's 100 Hz count, truncated to
/// 16 bits as the packet carries it (`(uint16_t) packet->tick`,
/// `ao_telemetry.c:141`).
pub const fn tick_from_ms(ms: u32) -> u16 {
    (ms / (1000 / TICKS_PER_S)) as u16
}

/// A decoded packet of a type this crate knows, or the header and type of
/// one it does not.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Telemetry {
    Configuration(Configuration),
    Location(Location),
    Satellites(Satellites),
    Companion(Companion),
    Other { header: Header, kind: u8 },
}

impl Telemetry {
    /// Decode by the type byte, as altoslib's `AltosTelemetryStandard`
    /// dispatches (`AltosTelemetryStandard.java:52-104`).
    pub fn decode(packet: &Packet) -> Telemetry {
        let (header, kind) = Header::decode(packet);
        match kind {
            TYPE_CONFIGURATION => Telemetry::Configuration(Configuration::decode_unchecked(packet)),
            TYPE_LOCATION => Telemetry::Location(Location::decode_unchecked(packet)),
            TYPE_SATELLITE => Telemetry::Satellites(Satellites::decode_unchecked(packet)),
            TYPE_COMPANION => Telemetry::Companion(Companion::decode_unchecked(packet)),
            _ => Telemetry::Other { header, kind },
        }
    }

    pub fn header(&self) -> Header {
        match self {
            Telemetry::Configuration(c) => c.header,
            Telemetry::Location(l) => l.header,
            Telemetry::Satellites(s) => s.header,
            Telemetry::Companion(c) => c.header,
            Telemetry::Other { header, .. } => *header,
        }
    }
}

/// The 24-bit frequency word for `freq_khz` given the calibration `cal`,
/// the word that tunes the radio to 434.550 MHz. AltOS's `ao_freq_to_set`,
/// `kernel/ao_freq.c:36-44`: the word is proportional to the frequency, so
/// word = cal * freq / 434550, rounded to nearest. For TeleMini v3's
/// calibration 5695717 at 434.550 MHz it is 5695717 (0x56E8E5).
pub const fn freq_to_set(freq_khz: u32, cal: u32) -> u32 {
    let prod = freq_khz as u64 * cal as u64;
    ((prod + (CAL_FREQ_KHZ as u64 / 2)) / CAL_FREQ_KHZ as u64) as u32
}

/// The frequency calibrations are taken at, kHz (`ao_freq.c:22-34`).
pub const CAL_FREQ_KHZ: u32 = 434_550;

/// The RSSI byte AltOS puts in a received packet for a reading in dBm:
/// clamped to -11 at most (`ao_cc1200.c:1105-1107`), then
/// `AO_RADIO_FROM_RSSI`, (rssi + 74) * 2 (`ao.h:542`): CC1111 units, half
/// dB from -74. Readings below -128 are taken as -128, the chip's "no
/// reading".
pub const fn telem_rssi_byte(rssi_dbm: i16) -> u8 {
    let r = if rssi_dbm > -11 {
        -11
    } else if rssi_dbm < -128 {
        -128
    } else {
        rssi_dbm
    };
    ((r + 74) * 2) as i8 as u8
}

/// The dBm a packet's RSSI byte stands for, as altoslib reads it:
/// `AltosConvert.telem_to_rssi`, the byte as a signed value halved
/// (toward zero) less 74 (`AltosConvert.java:438-440`).
pub const fn rssi_from_telem(byte: u8) -> i16 {
    (byte as i8 as i16) / 2 - 74
}

/// The status byte AltOS appends after the RSSI: CRC_OK in bit 7 and the
/// LQI in bits 6:0 (`PKT_APPEND_STATUS_1_*`, `AltosTelemetry.java:73-75`).
pub const fn telem_status_byte(crc_ok: bool, lqi: u8) -> u8 {
    (if crc_ok { 0x80 } else { 0 }) | (lqi & 0x7f)
}

fn get_u8(p: &Packet, off: usize) -> u8 {
    p.get(off).copied().unwrap_or(0)
}

fn get_u16(p: &Packet, off: usize) -> u16 {
    u16::from_le_bytes([get_u8(p, off), get_u8(p, off + 1)])
}

fn get_i16(p: &Packet, off: usize) -> i16 {
    get_u16(p, off) as i16
}

fn get_i32(p: &Packet, off: usize) -> i32 {
    i32::from_le_bytes([
        get_u8(p, off),
        get_u8(p, off + 1),
        get_u8(p, off + 2),
        get_u8(p, off + 3),
    ])
}

fn put_u8(p: &mut Packet, off: usize, v: u8) {
    if let Some(b) = p.get_mut(off) {
        *b = v;
    }
}

fn put_u16(p: &mut Packet, off: usize, v: u16) {
    for (i, b) in v.to_le_bytes().into_iter().enumerate() {
        put_u8(p, off + i, b);
    }
}

fn put_i32(p: &mut Packet, off: usize, v: i32) {
    for (i, b) in v.to_le_bytes().into_iter().enumerate() {
        put_u8(p, off + i, b);
    }
}

fn put_bytes(p: &mut Packet, off: usize, bytes: &[u8]) {
    for (i, &b) in bytes.iter().enumerate() {
        put_u8(p, off + i, b);
    }
}

fn get_bytes<const N: usize>(p: &Packet, off: usize) -> [u8; N] {
    let mut out = [0u8; N];
    for (i, b) in out.iter_mut().enumerate() {
        *b = get_u8(p, off + i);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    /// ao_freq.c's arithmetic, written out again: 64-bit product, add half
    /// the divisor, divide.
    fn altos_freq_to_set(target_freq: u32, cal_value: u32) -> u32 {
        let prod: u64 = target_freq as u64 * cal_value as u64;
        ((prod + (434550u64 / 2)) / 434550u64) as u32
    }

    #[test]
    fn the_calibration_frequency_gives_the_calibration_back() {
        assert_eq!(freq_to_set(434_550, 5_695_717), 5_695_717);
        assert_eq!(freq_to_set(434_550, 5_695_717), 0x56E8E5);
        // TeleMini v3's commented-out theoretical value, 434.550 MHz *
        // 2^16 * 8 / 40 MHz = 5695733.76, rounded down by AltOS's author.
        assert_eq!(freq_to_set(434_550, 5_695_733), 5_695_733);
    }

    #[test]
    fn other_frequencies_scale_and_round_as_altos_does() {
        let cal = 5_695_717;
        // Hand-computed: 435000 * 5695717 / 434550 = 5701615.3..., and so on.
        assert_eq!(freq_to_set(435_000, cal), 5_701_615);
        assert_eq!(freq_to_set(433_000, cal), 5_675_401);
        assert_eq!(freq_to_set(410_000, cal), 5_373_936);
        assert_eq!(freq_to_set(480_000, cal), 6_291_437);
        for f in (410_000..=480_000).step_by(25) {
            for cal in [5_690_000, 5_695_717, 5_701_234] {
                assert_eq!(
                    freq_to_set(f, cal),
                    altos_freq_to_set(f, cal),
                    "{f} kHz cal {cal}"
                );
            }
        }
        // Round to nearest: a product just under and just over a half.
        assert_eq!(freq_to_set(1, 217_274), 0);
        assert_eq!(freq_to_set(1, 217_275), 1);
        // No overflow at the extremes.
        assert_eq!(
            freq_to_set(u32::MAX, u32::MAX),
            altos_freq_to_set(u32::MAX, u32::MAX)
        );
    }

    #[test]
    fn rssi_bytes_round_trip_through_altoslib() {
        for dbm in -128..=-11i16 {
            assert_eq!(rssi_from_telem(telem_rssi_byte(dbm)), dbm, "{dbm} dBm");
        }
        // Clamped as AltOS clamps.
        assert_eq!(telem_rssi_byte(0), telem_rssi_byte(-11));
        assert_eq!(telem_rssi_byte(-11), 126);
        assert_eq!(telem_rssi_byte(-74), 0);
        assert_eq!(telem_rssi_byte(-200), telem_rssi_byte(-128));
        assert_eq!(telem_rssi_byte(-128), 0x94);
        // altoslib halves toward zero: an odd byte AltOS never sends.
        assert_eq!(rssi_from_telem(0xFF), -74);
        assert_eq!(telem_status_byte(true, 0x7f), 0xff);
        assert_eq!(telem_status_byte(false, 0xff), 0x7f);
    }

    #[test]
    fn ticks_are_ten_ms_and_wrap() {
        assert_eq!(tick_from_ms(0), 0);
        assert_eq!(tick_from_ms(19), 1);
        assert_eq!(tick_from_ms(655_350), 65_535);
        assert_eq!(tick_from_ms(655_360), 0);
    }

    #[test]
    fn the_generic_header_is_serial_tick_type() {
        let mut p = [0u8; PACKET_LEN];
        p[0] = 0x34;
        p[1] = 0x12;
        p[2] = 0xcd;
        p[3] = 0xab;
        p[4] = 0x99;
        let (h, kind) = Header::decode(&p);
        assert_eq!(
            h,
            Header {
                serial: 0x1234,
                tick: 0xabcd
            }
        );
        assert_eq!(kind, 0x99);
        assert_eq!(
            Telemetry::decode(&p),
            Telemetry::Other {
                header: h,
                kind: 0x99
            }
        );
        assert_eq!(
            Header {
                serial: 0x1234,
                tick: 0xabcd
            }
            .encode(0x99),
            p
        );
    }
}
