// Ported from AltOS 1.9.22 src/kernel/ao_telemetry.h and
// src/kernel/ao_telemetry.c, Copyright (C) 2012 Keith Packard
// <keithp@keithp.com>; GPL-2.0-or-later.

//! The four packet layouts the balloon sends, each a plain struct with a
//! builder (`encode`) and a decoder (`decode`).
//!
//! Offsets are those of AltOS's C structs (`ao_telemetry.h`), which gcc
//! confirms, and the ones altoslib's decoders read
//! (`AltosTelemetryConfiguration.java`, `AltosTelemetryLocation.java`,
//! `AltosTelemetrySatellite.java`, `AltosTelemetryCompanion.java`; those
//! add one to every offset for the length byte of the text line, see
//! [`super::line`]).

use super::{
    CONFIG_MAJOR, CONFIG_MINOR, DEVICE_TELEGPS, Header, MAX_CALLSIGN, MAX_VERSION, Packet,
    TYPE_COMPANION, TYPE_CONFIGURATION, TYPE_LOCATION, TYPE_SATELLITE, get_bytes, get_i16, get_i32,
    get_u8, get_u16, put_bytes, put_i32, put_u8, put_u16,
};

/// Pad or cut text to a fixed field, zero-filled: how AltOS's callsign and
/// version fields are read back (`AltosLib.string` drops trailing zeros).
pub const fn text_field<const N: usize>(text: &[u8]) -> [u8; N] {
    let mut out = [0u8; N];
    let mut i = 0;
    while i < N && i < text.len() {
        out[i] = text[i];
        i += 1;
    }
    out
}

/// The battery reading a TeleGPS puts where flight computers put the
/// apogee delay. altoslib reads values above 4095 with
/// `AltosConvert.tele_gps_1_voltage`, V = sensor / 32767 * 3.3 * 15.6 / 10
/// (`AltosTelemetryConfiguration.java:48-53`, `AltosConvert.java:295-299`),
/// so sensor = mV * 32767 / 5148, rounded to nearest. Clamped to 4096
/// (643 mV) so altoslib never switches to its other formula, and to 65535
/// (10296 mV).
pub const fn telegps_battery_sensor(battery_mv: u32) -> u16 {
    let sensor = (battery_mv as u64 * 32_767 + 2_574) / 5_148;
    if sensor < 4_096 {
        4_096
    } else if sensor > 65_535 {
        65_535
    } else {
        sensor as u16
    }
}

/// The battery, mV rounded, that AltosUI shows for a TeleGPS reading:
/// above 4095 `tele_gps_1_voltage`, otherwise `tele_gps_2_voltage`,
/// V = sensor / 4095 * 3.3 * 15.6 / 10 (`AltosConvert.java:295-305`).
pub const fn telegps_battery_mv(sensor: u16) -> u32 {
    let s = sensor as u64;
    let mv = if sensor > 4_095 {
        (s * 5_148 + 16_383) / 32_767
    } else {
        (s * 5_148 + 2_047) / 4_095
    };
    mv as u32
}

/// Configuration, type 0x04: `struct ao_telemetry_configuration`,
/// `ao_telemetry.h:68-83`.
///
/// | offset | field | altoslib |
/// |-|-|-|
/// | 5 | device | `device_type()` uint8(5) |
/// | 6 | flight | uint16(6) |
/// | 8 | config_major | uint8(8) |
/// | 9 | config_minor | uint8(9) |
/// | 10 | apogee_delay, a TeleGPS's battery | uint16(10), `v_batt()` |
/// | 12 | main_deploy | uint16(12) |
/// | 14 | flight_log_max | uint16(14) |
/// | 16 | callsign, 8 bytes | string(16, 8) |
/// | 24 | version, 8 bytes | string(24, 8) |
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Configuration {
    pub header: Header,
    /// The AltOS product id: 0x25 for TeleGPS.
    pub device: u8,
    /// Flight number.
    pub flight: u16,
    pub config_major: u8,
    pub config_minor: u8,
    /// The apogee delay on a flight computer; on a TeleGPS the battery
    /// ([`telegps_battery_sensor`]).
    pub apogee_delay: u16,
    /// Main deploy altitude, m. A TeleGPS does not set it (AltOS leaves
    /// whatever the previous packet left there, `ao_telemetry.c:383-389`);
    /// here it is 0.
    pub main_deploy: u16,
    /// Flight log size, kB.
    pub flight_log_max: u16,
    /// The operator's callsign, zero-padded.
    pub callsign: [u8; MAX_CALLSIGN],
    /// Firmware version text, zero-padded.
    pub version: [u8; MAX_VERSION],
}

impl Configuration {
    /// A TeleGPS's configuration packet, as `ao_send_configuration` builds
    /// it (`ao_telemetry.c:373-401`): device 0x25, AltOS's config version,
    /// the battery in the apogee delay field.
    pub const fn telegps(
        header: Header,
        flight: u16,
        battery_mv: u32,
        callsign: [u8; MAX_CALLSIGN],
        version: [u8; MAX_VERSION],
    ) -> Configuration {
        Configuration {
            header,
            device: DEVICE_TELEGPS,
            flight,
            config_major: CONFIG_MAJOR,
            config_minor: CONFIG_MINOR,
            apogee_delay: telegps_battery_sensor(battery_mv),
            main_deploy: 0,
            flight_log_max: 0,
            callsign,
            version,
        }
    }

    pub fn encode(&self) -> Packet {
        let mut p = self.header.encode(TYPE_CONFIGURATION);
        put_u8(&mut p, 5, self.device);
        put_u16(&mut p, 6, self.flight);
        put_u8(&mut p, 8, self.config_major);
        put_u8(&mut p, 9, self.config_minor);
        put_u16(&mut p, 10, self.apogee_delay);
        put_u16(&mut p, 12, self.main_deploy);
        put_u16(&mut p, 14, self.flight_log_max);
        put_bytes(&mut p, 16, &self.callsign);
        put_bytes(&mut p, 24, &self.version);
        p
    }

    /// The packet, if its type is 0x04.
    pub fn decode(p: &Packet) -> Option<Configuration> {
        match Header::decode(p).1 {
            TYPE_CONFIGURATION => Some(Self::decode_unchecked(p)),
            _ => None,
        }
    }

    pub(super) fn decode_unchecked(p: &Packet) -> Configuration {
        Configuration {
            header: Header::decode(p).0,
            device: get_u8(p, 5),
            flight: get_u16(p, 6),
            config_major: get_u8(p, 8),
            config_minor: get_u8(p, 9),
            apogee_delay: get_u16(p, 10),
            main_deploy: get_u16(p, 12),
            flight_log_max: get_u16(p, 14),
            callsign: get_bytes(p, 16),
            version: get_bytes(p, 24),
        }
    }

    /// A TeleGPS's battery, mV, as AltosUI shows it; `None` for other
    /// devices, whose field is the apogee delay.
    pub const fn battery_mv(&self) -> Option<u32> {
        if self.device == DEVICE_TELEGPS {
            Some(telegps_battery_mv(self.apogee_delay))
        } else {
            None
        }
    }
}

/// Location flags, `ao.h:387-393`.
pub mod flags {
    pub const NUM_SAT_MASK: u8 = 0x0f;
    pub const VALID: u8 = 1 << 4;
    pub const RUNNING: u8 = 1 << 5;
    pub const DATE_VALID: u8 = 1 << 6;
    pub const COURSE_VALID: u8 = 1 << 7;
}

/// Location mode bit: the altitude has 24 bits, its high byte at offset
/// 31 (`AO_GPS_MODE_ALTITUDE_24`, `ao_telemetry.h:90`).
pub const MODE_ALTITUDE_24: u8 = 1 << 0;

/// The 24-bit altitude range, m.
pub const ALTITUDE_MIN_M: i32 = -(1 << 23);
pub const ALTITUDE_MAX_M: i32 = (1 << 23) - 1;

/// Location, type 0x05: `struct ao_telemetry_location`,
/// `ao_telemetry.h:92-117`.
///
/// | offset | field | altoslib |
/// |-|-|-|
/// | 5 | flags: satellites in bits 3:0, valid, running, date valid, course valid | uint8(5) |
/// | 6 | altitude, low 16 bits | uint16(6) |
/// | 8 | latitude, deg * 10^7 | uint32(8) |
/// | 12 | longitude, deg * 10^7 | uint32(12) |
/// | 16..21 | year - 2000, month, day, hour, minute, second | uint8(16) .. uint8(21) |
/// | 22, 23, 24 | pdop, hdop, vdop, * 10 | uint8(22) / 10.0 .. |
/// | 25 | mode | uint8(25) |
/// | 26 | ground speed, cm/s | uint16(26) |
/// | 28 | climb rate, cm/s | int16(28) |
/// | 30 | course, deg / 2 | uint8(30) * 2 |
/// | 31 | altitude, high byte (signed) | int8(31) |
///
/// The DOPs: `ao_telemetry.h:110-112` says "m * 5", but AltOS's GPS
/// drivers send DOP * 10 (`ao_gps_ublox.c:1005-1009`, "we report dop
/// scaled by 10"; `ao_gps_skytraq.c:283-288`) and altoslib divides by 10
/// (`AltosTelemetryLocation.java:57-59`). DOPs have no unit; this follows
/// the drivers and altoslib.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Location {
    pub header: Header,
    /// Satellites in the solution, 0 to 15 (more is sent as 15).
    pub nsat: u8,
    /// A fix: AltosUI uses the position only when set.
    pub valid: bool,
    /// The receiver is talking: AltosUI ignores the packet when clear.
    pub running: bool,
    pub date_valid: bool,
    pub course_valid: bool,
    /// Altitude, m, 24 bits signed on the air (clamped to it).
    pub altitude_m: i32,
    /// Degrees * 10^7, north and east positive.
    pub latitude: i32,
    pub longitude: i32,
    /// Year - 2000, month 1-12, day 1-31, UTC time.
    pub year: u8,
    pub month: u8,
    pub day: u8,
    pub hour: u8,
    pub minute: u8,
    pub second: u8,
    /// Dilutions of precision, * 10.
    pub pdop_x10: u8,
    pub hdop_x10: u8,
    pub vdop_x10: u8,
    pub ground_speed_cm_s: u16,
    pub climb_rate_cm_s: i16,
    /// Course over ground, in 2-degree units (0 to 179).
    pub course_2deg: u8,
}

impl Location {
    pub fn encode(&self) -> Packet {
        let mut p = self.header.encode(TYPE_LOCATION);
        let mut f = self.nsat.min(flags::NUM_SAT_MASK);
        if self.valid {
            f |= flags::VALID;
        }
        if self.running {
            f |= flags::RUNNING;
        }
        if self.date_valid {
            f |= flags::DATE_VALID;
        }
        if self.course_valid {
            f |= flags::COURSE_VALID;
        }
        put_u8(&mut p, 5, f);
        // AO_TELEMETRY_LOCATION_SET_ALTITUDE, ao_telemetry.h:129-131.
        let alt = self.altitude_m.clamp(ALTITUDE_MIN_M, ALTITUDE_MAX_M);
        put_u16(&mut p, 6, alt as u16);
        put_i32(&mut p, 8, self.latitude);
        put_i32(&mut p, 12, self.longitude);
        put_u8(&mut p, 16, self.year);
        put_u8(&mut p, 17, self.month);
        put_u8(&mut p, 18, self.day);
        put_u8(&mut p, 19, self.hour);
        put_u8(&mut p, 20, self.minute);
        put_u8(&mut p, 21, self.second);
        put_u8(&mut p, 22, self.pdop_x10);
        put_u8(&mut p, 23, self.hdop_x10);
        put_u8(&mut p, 24, self.vdop_x10);
        put_u8(&mut p, 25, MODE_ALTITUDE_24);
        put_u16(&mut p, 26, self.ground_speed_cm_s);
        put_u16(&mut p, 28, self.climb_rate_cm_s as u16);
        put_u8(&mut p, 30, self.course_2deg);
        put_u8(&mut p, 31, (alt >> 16) as i8 as u8);
        p
    }

    /// The packet, if its type is 0x05. Without the 24-bit mode bit the
    /// altitude is the 16 signed bits at offset 6, as altoslib reads older
    /// firmware.
    pub fn decode(p: &Packet) -> Option<Location> {
        match Header::decode(p).1 {
            TYPE_LOCATION => Some(Self::decode_unchecked(p)),
            _ => None,
        }
    }

    pub(super) fn decode_unchecked(p: &Packet) -> Location {
        let f = get_u8(p, 5);
        let mode = get_u8(p, 25);
        let altitude_m = if mode & MODE_ALTITUDE_24 != 0 {
            ((get_u8(p, 31) as i8 as i32) << 16) | i32::from(get_u16(p, 6))
        } else {
            i32::from(get_i16(p, 6))
        };
        Location {
            header: Header::decode(p).0,
            nsat: f & flags::NUM_SAT_MASK,
            valid: f & flags::VALID != 0,
            running: f & flags::RUNNING != 0,
            date_valid: f & flags::DATE_VALID != 0,
            course_valid: f & flags::COURSE_VALID != 0,
            altitude_m,
            latitude: get_i32(p, 8),
            longitude: get_i32(p, 12),
            year: get_u8(p, 16),
            month: get_u8(p, 17),
            day: get_u8(p, 18),
            hour: get_u8(p, 19),
            minute: get_u8(p, 20),
            second: get_u8(p, 21),
            pdop_x10: get_u8(p, 22),
            hdop_x10: get_u8(p, 23),
            vdop_x10: get_u8(p, 24),
            ground_speed_cm_s: get_u16(p, 26),
            climb_rate_cm_s: get_i16(p, 28),
            course_2deg: get_u8(p, 30),
        }
    }
}

/// One tracked satellite: `struct ao_telemetry_satellite_info`,
/// `ao_telemetry.h:144-147`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Satellite {
    /// Satellite id.
    pub svid: u8,
    /// Carrier to noise, dB-Hz.
    pub c_n_1: u8,
}

/// Satellites reported per packet, `AO_TELEMETRY_SATELLITE_MAX_SAT`,
/// `ao_telemetry.h:149`.
pub const SATELLITE_MAX: usize = 12;

/// Satellites, type 0x06: `struct ao_telemetry_satellite`,
/// `ao_telemetry.h:151-160`.
///
/// | offset | field | altoslib |
/// |-|-|-|
/// | 5 | channels: satellites reported | uint8(5), 12 at most |
/// | 6 + 2i | svid | uint8(6 + i * 2) |
/// | 7 + 2i | c_n_1 | uint8(6 + i * 2 + 1) |
/// | 30 | unused, 2 bytes | |
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Satellites {
    pub header: Header,
    /// Entries of `sats` in use; more than 12 is sent as 12.
    pub channels: u8,
    pub sats: [Satellite; SATELLITE_MAX],
}

impl Satellites {
    pub fn encode(&self) -> Packet {
        let mut p = self.header.encode(TYPE_SATELLITE);
        put_u8(&mut p, 5, self.channels.min(SATELLITE_MAX as u8));
        for (i, s) in self.sats.iter().enumerate() {
            put_u8(&mut p, 6 + 2 * i, s.svid);
            put_u8(&mut p, 7 + 2 * i, s.c_n_1);
        }
        p
    }

    /// The packet, if its type is 0x06.
    pub fn decode(p: &Packet) -> Option<Satellites> {
        match Header::decode(p).1 {
            TYPE_SATELLITE => Some(Self::decode_unchecked(p)),
            _ => None,
        }
    }

    pub(super) fn decode_unchecked(p: &Packet) -> Satellites {
        let mut sats = [Satellite::default(); SATELLITE_MAX];
        for (i, s) in sats.iter_mut().enumerate() {
            s.svid = get_u8(p, 6 + 2 * i);
            s.c_n_1 = get_u8(p, 7 + 2 * i);
        }
        Satellites {
            header: Header::decode(p).0,
            channels: get_u8(p, 5),
            sats,
        }
    }

    /// The satellites reported, as altoslib reads them (`channels`, 12 at
    /// most).
    pub fn reported(&self) -> &[Satellite] {
        let n = usize::from(self.channels).min(SATELLITE_MAX);
        self.sats.get(..n).unwrap_or(&[])
    }
}

/// Companion channels per packet, `AO_COMPANION_MAX_CHANNELS`,
/// `ao_telemetry.h:165`.
pub const COMPANION_MAX_CHANNELS: usize = 12;

/// Companion, type 0x07: `struct ao_telemetry_companion`,
/// `ao_telemetry.h:167-177`.
///
/// | offset | field | altoslib |
/// |-|-|-|
/// | 5 | board_id | uint8(5) |
/// | 6 | update_period | uint8(6) |
/// | 7 | channels | uint8(7), 12 at most |
/// | 8 + 2i | data | uint16(8 + i * 2) |
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Companion {
    pub header: Header,
    /// Which companion board: altoslib knows 0x0a, TeleScience.
    pub board_id: u8,
    /// How often the companion updates, AltOS ticks (truncated to 8 bits as
    /// AltOS sends it).
    pub update_period: u8,
    /// Entries of `data` in use; more than 12 is sent as 12.
    pub channels: u8,
    pub data: [u16; COMPANION_MAX_CHANNELS],
}

impl Companion {
    pub fn encode(&self) -> Packet {
        let mut p = self.header.encode(TYPE_COMPANION);
        put_u8(&mut p, 5, self.board_id);
        put_u8(&mut p, 6, self.update_period);
        put_u8(&mut p, 7, self.channels.min(COMPANION_MAX_CHANNELS as u8));
        for (i, &v) in self.data.iter().enumerate() {
            put_u16(&mut p, 8 + 2 * i, v);
        }
        p
    }

    /// The packet, if its type is 0x07.
    pub fn decode(p: &Packet) -> Option<Companion> {
        match Header::decode(p).1 {
            TYPE_COMPANION => Some(Self::decode_unchecked(p)),
            _ => None,
        }
    }

    pub(super) fn decode_unchecked(p: &Packet) -> Companion {
        let mut data = [0u16; COMPANION_MAX_CHANNELS];
        for (i, d) in data.iter_mut().enumerate() {
            *d = get_u16(p, 8 + 2 * i);
        }
        Companion {
            header: Header::decode(p).0,
            board_id: get_u8(p, 5),
            update_period: get_u8(p, 6),
            channels: get_u8(p, 7),
            data,
        }
    }

    /// The channels in use, as altoslib reads them (12 at most).
    pub fn values(&self) -> &[u16] {
        let n = usize::from(self.channels).min(COMPANION_MAX_CHANNELS);
        self.data.get(..n).unwrap_or(&[])
    }
}

#[cfg(test)]
mod tests {
    use super::super::{PACKET_LEN, Telemetry};
    use super::*;

    const HEADER: Header = Header {
        serial: 0x1234,
        tick: 0xbeef,
    };

    fn u16_at(p: &Packet, off: usize) -> u16 {
        u16::from_le_bytes([p[off], p[off + 1]])
    }

    fn assert_header(p: &Packet, kind: u8) {
        // ao_telemetry_generic: serial 0, tick 2, type 4.
        assert_eq!(u16_at(p, 0), 0x1234);
        assert_eq!(u16_at(p, 2), 0xbeef);
        assert_eq!(p[4], kind);
    }

    fn sample_configuration() -> Configuration {
        Configuration {
            header: HEADER,
            device: 0x25,
            flight: 0x0102,
            config_major: 1,
            config_minor: 27,
            apogee_delay: 0x0304,
            main_deploy: 0x0506,
            flight_log_max: 0x0708,
            callsign: *b"KD7SQG\0\0",
            version: *b"0.1.0\0\0\0",
        }
    }

    /// Every field at the offset `struct ao_telemetry_configuration` gives
    /// it, which is where AltosTelemetryConfiguration.java reads it.
    #[test]
    fn configuration_fields_sit_at_the_c_and_altoslib_offsets() {
        let c = sample_configuration();
        let p = c.encode();
        assert_header(&p, 0x04);
        assert_eq!(p[5], 0x25); // device, uint8(5)
        assert_eq!(u16_at(&p, 6), 0x0102); // flight, uint16(6)
        assert_eq!(p[8], 1); // config_major, uint8(8)
        assert_eq!(p[9], 27); // config_minor, uint8(9)
        assert_eq!(u16_at(&p, 10), 0x0304); // apogee_delay / v_batt, uint16(10)
        assert_eq!(u16_at(&p, 12), 0x0506); // main_deploy, uint16(12)
        assert_eq!(u16_at(&p, 14), 0x0708); // flight_log_max, uint16(14)
        assert_eq!(&p[16..24], b"KD7SQG\0\0"); // callsign, string(16, 8)
        assert_eq!(&p[24..32], b"0.1.0\0\0\0"); // version, string(24, 8)
        assert_eq!(Configuration::decode(&p), Some(c));
        assert_eq!(Telemetry::decode(&p), Telemetry::Configuration(c));
    }

    #[test]
    fn a_telegps_configuration_carries_the_battery() {
        let c = Configuration::telegps(
            HEADER,
            7,
            3_600,
            text_field(b"KD7SQG"),
            text_field(b"0.1.0"),
        );
        assert_eq!(c.device, DEVICE_TELEGPS);
        assert_eq!((c.config_major, c.config_minor), (1, 27));
        // round(3600 * 32767 / 5148) = 22914.
        assert_eq!(c.apogee_delay, 22_914);
        assert_eq!(c.battery_mv(), Some(3_600));
        let p = c.encode();
        assert_eq!(u16_at(&p, 10), 22_914);
        let other = Configuration { device: 0x27, ..c };
        assert_eq!(other.battery_mv(), None);
    }

    #[test]
    fn the_battery_round_trips_through_altoslib_formula() {
        for mv in 644..=10_296u32 {
            let s = telegps_battery_sensor(mv);
            assert!(s > 4_095);
            assert_eq!(telegps_battery_mv(s), mv, "{mv} mV");
        }
        // Clamped so altoslib keeps the same formula, and to 16 bits.
        assert_eq!(telegps_battery_sensor(0), 4_096);
        assert_eq!(telegps_battery_sensor(100_000), 65_535);
        // The other formula, for a reading at or below 4095.
        assert_eq!(telegps_battery_mv(4_095), 5_148);
        assert_eq!(telegps_battery_mv(0), 0);
    }

    #[test]
    fn text_fields_pad_and_cut() {
        assert_eq!(text_field::<8>(b"N0CALL"), *b"N0CALL\0\0");
        assert_eq!(text_field::<8>(b"TOO-LONG-CALL"), *b"TOO-LONG");
        assert_eq!(text_field::<8>(b""), [0; 8]);
    }

    fn sample_location() -> Location {
        Location {
            header: HEADER,
            nsat: 9,
            valid: true,
            running: true,
            date_valid: true,
            course_valid: false,
            altitude_m: 31_234,
            latitude: 452_345_678,
            longitude: -1_226_543_210,
            year: 26,
            month: 11,
            day: 20,
            hour: 18,
            minute: 59,
            second: 7,
            pdop_x10: 15,
            hdop_x10: 9,
            vdop_x10: 12,
            ground_speed_cm_s: 1_234,
            climb_rate_cm_s: -456,
            course_2deg: 135,
        }
    }

    #[test]
    fn location_fields_sit_at_the_c_and_altoslib_offsets() {
        let l = sample_location();
        let p = l.encode();
        assert_header(&p, 0x05);
        // flags, uint8(5): nsat | VALID | RUNNING | DATE_VALID.
        assert_eq!(p[5], 9 | 0x10 | 0x20 | 0x40);
        // altitude: (int8(31) << 16) | uint16(6) with mode bit 0 set.
        assert_eq!(u16_at(&p, 6), 31_234);
        assert_eq!(p[31], 0);
        assert_eq!(p[25], MODE_ALTITUDE_24);
        assert_eq!(i32::from_le_bytes([p[8], p[9], p[10], p[11]]), 452_345_678); // uint32(8)
        assert_eq!(
            i32::from_le_bytes([p[12], p[13], p[14], p[15]]),
            -1_226_543_210
        ); // uint32(12)
        assert_eq!(&p[16..22], &[26, 11, 20, 18, 59, 7]); // uint8(16)..uint8(21)
        assert_eq!(&p[22..25], &[15, 9, 12]); // pdop, hdop, vdop
        assert_eq!(u16_at(&p, 26), 1_234); // ground_speed, uint16(26)
        assert_eq!(u16_at(&p, 28) as i16, -456); // climb_rate, int16(28)
        assert_eq!(p[30], 135); // course, uint8(30)
        assert_eq!(Location::decode(&p), Some(l));
        assert_eq!(Telemetry::decode(&p), Telemetry::Location(l));
    }

    #[test]
    fn the_24_bit_altitude_carries_sign_and_range() {
        for alt in [
            0,
            1,
            -1,
            -5,
            65_535,
            65_536,
            40_000,
            -420,
            ALTITUDE_MAX_M,
            ALTITUDE_MIN_M,
        ] {
            let l = Location {
                altitude_m: alt,
                ..sample_location()
            };
            let p = l.encode();
            // AO_TELEMETRY_LOCATION_SET_ALTITUDE: high = (int8) (a >> 16),
            // low = (uint16) a.
            assert_eq!(p[31], ((alt >> 16) as i8) as u8, "{alt}");
            assert_eq!(u16_at(&p, 6), alt as u16, "{alt}");
            assert_eq!(
                Location::decode(&p).map(|l| l.altitude_m),
                Some(alt),
                "{alt}"
            );
        }
        let too_high = Location {
            altitude_m: 10_000_000,
            ..sample_location()
        };
        assert_eq!(
            Location::decode(&too_high.encode()).map(|l| l.altitude_m),
            Some(ALTITUDE_MAX_M)
        );
        let too_low = Location {
            altitude_m: -10_000_000,
            ..sample_location()
        };
        assert_eq!(
            Location::decode(&too_low.encode()).map(|l| l.altitude_m),
            Some(ALTITUDE_MIN_M)
        );
    }

    #[test]
    fn a_location_without_the_24_bit_mode_reads_16_signed_bits() {
        let mut p = sample_location().encode();
        p[25] = 0;
        p[6] = 0xfe;
        p[7] = 0xff;
        p[31] = 0x12;
        assert_eq!(Location::decode(&p).map(|l| l.altitude_m), Some(-2));
    }

    #[test]
    fn location_flags_are_altos_bits() {
        let l = Location {
            nsat: 30,
            valid: false,
            running: true,
            date_valid: false,
            course_valid: true,
            ..sample_location()
        };
        let p = l.encode();
        assert_eq!(p[5], 15 | 0x20 | 0x80);
        let back = Location::decode(&p).unwrap();
        assert_eq!(back.nsat, 15);
        assert!(!back.valid && back.running && !back.date_valid && back.course_valid);
    }

    #[test]
    fn satellite_fields_sit_at_the_c_and_altoslib_offsets() {
        let mut sats = [Satellite::default(); SATELLITE_MAX];
        for (i, s) in sats.iter_mut().enumerate() {
            s.svid = 1 + i as u8;
            s.c_n_1 = 30 + i as u8;
        }
        let s = Satellites {
            header: HEADER,
            channels: 12,
            sats,
        };
        let p = s.encode();
        assert_header(&p, 0x06);
        assert_eq!(p[5], 12); // channels, uint8(5)
        for i in 0..12 {
            assert_eq!(p[6 + i * 2], 1 + i as u8); // svid, uint8(6 + i * 2)
            assert_eq!(p[6 + i * 2 + 1], 30 + i as u8); // c_n_1
        }
        assert_eq!(&p[30..32], &[0, 0]); // unused[2] at 30
        assert_eq!(Satellites::decode(&p), Some(s));
        assert_eq!(s.reported().len(), 12);
        let few = Satellites { channels: 3, ..s };
        assert_eq!(few.reported(), &sats[..3]);
        let many = Satellites { channels: 40, ..s };
        assert_eq!(many.encode()[5], 12);
        assert_eq!(
            Satellites::decode(&{
                let mut q = p;
                q[5] = 200;
                q
            })
            .map(|s| s.reported().len()),
            Some(12)
        );
    }

    #[test]
    fn companion_fields_sit_at_the_c_and_altoslib_offsets() {
        let mut data = [0u16; COMPANION_MAX_CHANNELS];
        for (i, d) in data.iter_mut().enumerate() {
            *d = 0x1000 + i as u16;
        }
        let c = Companion {
            header: HEADER,
            board_id: 0x42,
            update_period: 100,
            channels: 12,
            data,
        };
        let p = c.encode();
        assert_header(&p, 0x07);
        assert_eq!(p[5], 0x42); // board_id, uint8(5)
        assert_eq!(p[6], 100); // update_period, uint8(6)
        assert_eq!(p[7], 12); // channels, uint8(7)
        for i in 0..12 {
            assert_eq!(u16_at(&p, 8 + i * 2), 0x1000 + i as u16); // uint16(8 + i * 2)
        }
        assert_eq!(Companion::decode(&p), Some(c));
        let some = Companion { channels: 5, ..c };
        assert_eq!(some.values(), &data[..5]);
        let many = Companion { channels: 99, ..c };
        assert_eq!(many.encode()[7], 12);
        assert_eq!(many.values().len(), 12);
    }

    #[test]
    fn decoders_refuse_the_wrong_type() {
        let p = sample_location().encode();
        assert_eq!(Configuration::decode(&p), None);
        assert_eq!(Satellites::decode(&p), None);
        assert_eq!(Companion::decode(&p), None);
        let c = sample_configuration().encode();
        assert_eq!(Location::decode(&c), None);
        assert_eq!(c.len(), PACKET_LEN);
    }
}
