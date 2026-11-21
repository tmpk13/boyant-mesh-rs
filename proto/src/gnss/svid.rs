//! Satellite numbers: what a GSV sentence's number means, and the number
//! AltOS's satellite packet carries for it.
//!
//! A GSV sentence names a satellite by its talker and a number whose
//! meaning depends on the talker and the NMEA version. On this receiver
//! (CASIC V4.2.0.3 section 1.3.2, and the V6.3.2 table in its section 1.3):
//!
//! | System | Talker | Number printed | PRN |
//! |-|-|-|-|
//! | GPS | GP | 1-32 | the same |
//! | SBAS | GP | 33-64 | number + 87 (PRN 120-151) |
//! | GLONASS | GL | 65-96 | slot number + 64 |
//! | BeiDou | BD (V4.11: GB) | 1-63 | the same |
//! | Galileo | GA | 1-36 | the same |
//! | QZSS | GP (V3.6: 193-197), GQ (V6.3.2: 1-7) | | 193-202 is Q1-Q10 |
//!
//! CASIC V4.2.0.3 also lists QZSS as GP 33-37, which collides with SBAS;
//! GP 33-64 is read as SBAS, the NMEA 0183 V4.10 assignment. Other
//! receivers' numberings are accepted where they cannot be confused:
//! NMEA 4.0's "extended" Galileo 301-336 and BeiDou 401-437, GLONASS
//! printed as its slot 1-32 under GL, and SBAS printed as its PRN.
//!
//! AltOS's satellite packet (type 0x06, `src/kernel/ao_telemetry.h` in
//! AltOS 1.9.22) carries one byte per satellite, and AltOS fills it with
//! whatever its receiver driver had: the GSV number unchanged from its
//! GPS-only NMEA driver (`ao_nmea_gsv` in `src/drivers/ao_gps_skytraq.c`),
//! the per-system svId with the system dropped from a u-blox M10 (NAV-SAT,
//! `ao_gps_ublox.c`), so GPS 5 and GLONASS 5 both read 5, and from older
//! u-blox receivers (NAV-SVINFO, the `AO_UBLOX_VERSION < 10` branch of
//! `ao_gps_ublox.c`) u-blox's single-byte "UBX svId" numbering, which keeps
//! every system apart. AltosUI shows the number as it is, and its CSV
//! export has a column per GPS PRN 1-32 (`altoslib/AltosCSV.java`).
//!
//! [`altos_svid`] therefore uses the UBX svId numbering (u-blox 8 / u-blox
//! M8 Receiver Description, UBX-13003221, appendix A "Satellite
//! Numbering"): GPS 1-32, SBAS 120-158, GLONASS 65-96, BeiDou B1-B5 at
//! 159-163 and B6-B37 at 33-64, QZSS 193-202, Galileo 211-246. GPS keeps
//! its PRN, so AltosUI's GPS columns stay right, and no two systems share
//! a number. That table stops at BeiDou 37, and the AT6558R tracks BeiDou-3
//! satellites past it (PRN 38 appears in recorded L76K output), so BeiDou
//! 38-63 go to 164-189, numbers the table leaves free except IMES's
//! 173-182, an indoor system this receiver cannot hear. NavIC has no place
//! in the table and is left out.

use super::nmea::Talker;

/// A satellite navigation system.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Constellation {
    Gps,
    Sbas,
    Glonass,
    Galileo,
    Beidou,
    Qzss,
    Navic,
}

/// The system and its own satellite number (the PRN; for GLONASS the slot)
/// behind a GSV talker and number, as the module documentation lays out.
/// `None` for a number that talker does not use.
pub fn identify(talker: Talker, number: u16) -> Option<(Constellation, u8)> {
    use Constellation::*;
    let prn = |n: u16, offset: u16| Some((n - offset) as u8);
    match talker {
        Talker::Gps | Talker::Gnss => match number {
            1..=32 => Some((Gps, prn(number, 0)?)),
            33..=64 => Some((Sbas, prn(number, 0)? + 87)),
            65..=96 => Some((Glonass, prn(number, 64)?)),
            120..=158 => Some((Sbas, prn(number, 0)?)),
            193..=202 => Some((Qzss, prn(number, 192)?)),
            _ => None,
        },
        Talker::Glonass => match number {
            1..=32 => Some((Glonass, prn(number, 0)?)),
            65..=96 => Some((Glonass, prn(number, 64)?)),
            _ => None,
        },
        Talker::Beidou => match number {
            1..=63 => Some((Beidou, prn(number, 0)?)),
            401..=463 => Some((Beidou, prn(number, 400)?)),
            _ => None,
        },
        Talker::Galileo => match number {
            1..=36 => Some((Galileo, prn(number, 0)?)),
            301..=336 => Some((Galileo, prn(number, 300)?)),
            _ => None,
        },
        Talker::Qzss => match number {
            1..=10 => Some((Qzss, prn(number, 0)?)),
            193..=202 => Some((Qzss, prn(number, 192)?)),
            _ => None,
        },
        Talker::Navic => match number {
            1..=14 => Some((Navic, prn(number, 0)?)),
            _ => None,
        },
        Talker::Other(_) => None,
    }
}

/// The byte AltOS's satellite packet carries for this satellite: u-blox's
/// UBX svId, extended for BeiDou 38-63 (see the module documentation).
/// `None` for a satellite with no number there.
pub fn altos_svid(constellation: Constellation, prn: u8) -> Option<u8> {
    use Constellation::*;
    match (constellation, prn) {
        (Gps, 1..=32) => Some(prn),
        (Sbas, 120..=158) => Some(prn),
        (Glonass, 1..=32) => Some(64 + prn),
        (Beidou, 1..=5) => Some(158 + prn),
        (Beidou, 6..=37) => Some(prn + 27),
        (Beidou, 38..=63) => Some(prn + 126),
        (Qzss, 1..=10) => Some(192 + prn),
        (Galileo, 1..=36) => Some(210 + prn),
        _ => None,
    }
}

/// [`identify`] then [`altos_svid`]: the AltOS number for a GSV entry.
pub fn altos_svid_for(talker: Talker, number: u16) -> Option<u8> {
    let (constellation, prn) = identify(talker, number)?;
    altos_svid(constellation, prn)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_altos_number_belongs_to_one_satellite() {
        let mut owner = [None; 256];
        let systems = [
            Constellation::Gps,
            Constellation::Sbas,
            Constellation::Glonass,
            Constellation::Galileo,
            Constellation::Beidou,
            Constellation::Qzss,
            Constellation::Navic,
        ];
        for c in systems {
            for prn in 0..=255u8 {
                if let Some(svid) = altos_svid(c, prn) {
                    assert_ne!(svid, 0, "{c:?} {prn}");
                    assert_eq!(owner[svid as usize], None, "{c:?} {prn} -> {svid}");
                    owner[svid as usize] = Some((c, prn));
                }
            }
        }
    }

    #[test]
    fn the_ubx_table_is_followed_where_it_has_an_entry() {
        assert_eq!(altos_svid(Constellation::Gps, 17), Some(17));
        assert_eq!(altos_svid(Constellation::Sbas, 120), Some(120));
        assert_eq!(altos_svid(Constellation::Glonass, 1), Some(65));
        assert_eq!(altos_svid(Constellation::Glonass, 32), Some(96));
        assert_eq!(altos_svid(Constellation::Beidou, 1), Some(159));
        assert_eq!(altos_svid(Constellation::Beidou, 5), Some(163));
        assert_eq!(altos_svid(Constellation::Beidou, 6), Some(33));
        assert_eq!(altos_svid(Constellation::Beidou, 37), Some(64));
        assert_eq!(altos_svid(Constellation::Qzss, 1), Some(193));
        assert_eq!(altos_svid(Constellation::Galileo, 36), Some(246));
        // The extension past the table.
        assert_eq!(altos_svid(Constellation::Beidou, 38), Some(164));
        assert_eq!(altos_svid(Constellation::Beidou, 63), Some(189));
        assert_eq!(altos_svid(Constellation::Navic, 1), None);
    }

    #[test]
    fn gsv_numbers_are_read_per_talker() {
        assert_eq!(identify(Talker::Gps, 7), Some((Constellation::Gps, 7)));
        assert_eq!(identify(Talker::Gps, 33), Some((Constellation::Sbas, 120)));
        assert_eq!(identify(Talker::Gps, 51), Some((Constellation::Sbas, 138)));
        assert_eq!(identify(Talker::Gps, 193), Some((Constellation::Qzss, 1)));
        assert_eq!(
            identify(Talker::Glonass, 65),
            Some((Constellation::Glonass, 1))
        );
        assert_eq!(
            identify(Talker::Glonass, 88),
            Some((Constellation::Glonass, 24))
        );
        assert_eq!(
            identify(Talker::Beidou, 7),
            Some((Constellation::Beidou, 7))
        );
        assert_eq!(
            identify(Talker::Beidou, 59),
            Some((Constellation::Beidou, 59))
        );
        assert_eq!(
            identify(Talker::Beidou, 401),
            Some((Constellation::Beidou, 1))
        );
        assert_eq!(
            identify(Talker::Galileo, 301),
            Some((Constellation::Galileo, 1))
        );
        assert_eq!(identify(Talker::Gps, 0), None);
        assert_eq!(identify(Talker::Gps, 97), None);
        assert_eq!(identify(Talker::Beidou, 64), None);
        assert_eq!(identify(Talker::Other(*b"XX"), 1), None);
    }

    #[test]
    fn the_same_prn_in_two_systems_gets_two_numbers() {
        assert_eq!(altos_svid_for(Talker::Gps, 5), Some(5));
        assert_eq!(altos_svid_for(Talker::Beidou, 5), Some(163));
        assert_eq!(altos_svid_for(Talker::Glonass, 69), Some(69));
        assert_eq!(altos_svid_for(Talker::Galileo, 5), Some(215));
    }
}
