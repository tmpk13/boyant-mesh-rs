//! NMEA 0183 sentences, read with integer arithmetic only.
//!
//! [`parse`] takes one line, `$` through the two checksum digits, checks
//! the checksum and reads the sentences a fix is made of: GGA, RMC, GSA,
//! GSV, ZDA and TXT. Every other sentence with a good checksum comes back
//! as [`Sentence::Other`], so a receiver configured to print more than this
//! module reads is not an error.
//!
//! Empty fields are normal: a receiver without a fix prints
//! `$GNGGA,,,,,,0,00,25.5,,,,,,*64`. An empty field reads as `None`, and so
//! does a field missing from the end of a short sentence. A field that is
//! present and malformed is an [`Error::Field`] naming it, numbered as the
//! CASIC specification's tables number them: the address (`$GNGGA`) is
//! field 1, so in GGA the time is field 2 and the altitude field 10.
//!
//! The receiver follows NMEA 0183 V4.10 by default and V4.0 on command
//! (CASIC V4.2.0.3 section 1.1); the difference is a few trailing fields
//! (GSA's system ID, GSV's signal ID, RMC's navigation status), each read
//! when present. Numbers are converted exactly, with every rounding done
//! half away from zero on the decimal digits as printed:
//!
//! - Latitude and longitude, `ddmm.mmmm` and `dddmm.mmmm`, become 1e-7
//!   degree, correctly rounded for up to 9 decimals of minutes; digits past
//!   the ninth are dropped, which cannot change the result (1e-9 minute is
//!   1/6000 of the 1e-7 degree step, whose rounding boundary falls on a
//!   whole number of 1e-9 minutes).
//! - Altitudes and geoid separations, in meters, become centimeters.
//! - Speed in knots becomes cm/s through 1 knot = 1852 m/h = 463/9 cm/s.
//! - Course in degrees becomes centidegrees; DOPs are multiplied by 100.

/// The XOR of the bytes between `$` and `*`: NMEA 0183's checksum.
pub fn checksum(body: &[u8]) -> u8 {
    body.iter().fold(0, |sum, b| sum ^ b)
}

/// Why a line could not be read.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error {
    /// Not `$`, then text, then `*` and two hex digits.
    Framing,
    /// The checksum does not match the text.
    Checksum,
    /// The first field is not a talker and a sentence type.
    Address,
    /// This field is present but cannot be read. Numbered from the address,
    /// which is field 1, as the CASIC specification's tables number them.
    Field(u8),
}

/// The system a sentence speaks for: its talker identifier.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Talker {
    /// `GN`: a solution from more than one system.
    Gnss,
    /// `GP`: GPS, and on this receiver SBAS as well (CASIC V4.2.0.3
    /// section 1.3.1).
    Gps,
    /// `GL`.
    Glonass,
    /// `GA`.
    Galileo,
    /// `BD`, the CASIC and pre-V4.11 identifier, or `GB`, NMEA V4.11's.
    Beidou,
    /// `GQ` or `QZ`.
    Qzss,
    /// `GI`: India's NavIC (IRNSS).
    Navic,
    /// Any other two letters.
    Other([u8; 2]),
}

impl Talker {
    fn from_letters(a: u8, b: u8) -> Talker {
        match &[a, b] {
            b"GN" => Talker::Gnss,
            b"GP" => Talker::Gps,
            b"GL" => Talker::Glonass,
            b"GA" => Talker::Galileo,
            b"BD" | b"GB" => Talker::Beidou,
            b"GQ" | b"QZ" => Talker::Qzss,
            b"GI" => Talker::Navic,
            _ => Talker::Other([a, b]),
        }
    }
}

/// UTC time of day, from `hhmmss.sss`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct TimeOfDay {
    pub hour: u8,
    pub minute: u8,
    /// 0 to 60: a leap second is the 60th.
    pub second: u8,
    pub millis: u16,
}

/// A calendar date.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Date {
    pub year: u16,
    pub month: u8,
    pub day: u8,
}

/// Antenna supervision, from the receiver's TXT sentence (CASIC V4.2.0.3
/// section 1.5.9: `ANTENNA OPEN`, `ANTENNA OK`, `ANTENNA SHORT`). The
/// AT6558R feeds an active antenna and tells the three apart by the feed
/// current: too little is open, too much is a short, which it also limits
/// (DS-AT6558-R section 4.2).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Antenna {
    Ok,
    Open,
    Short,
}

/// GGA: time, position, fix quality, satellites used, HDOP and altitude
/// (CASIC V4.2.0.3 section 1.5.1).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Gga {
    pub talker: Talker,
    pub time: Option<TimeOfDay>,
    /// 1e-7 degree, north positive.
    pub lat_e7: Option<i32>,
    /// 1e-7 degree, east positive.
    pub lon_e7: Option<i32>,
    /// 0 no fix, 1 a fix, 2 a differential fix, 6 dead reckoning; others
    /// from NMEA 0183 (4 and 5 RTK, 7 manual, 8 simulator). An empty field
    /// reads as 0.
    pub quality: u8,
    pub sats_used: Option<u8>,
    /// HDOP times 100.
    pub hdop_c: Option<u16>,
    /// Altitude above mean sea level, in cm.
    pub alt_cm: Option<i32>,
    /// Height of the geoid above the WGS84 ellipsoid, in cm; the
    /// ellipsoid height is `alt_cm + geoid_sep_cm`.
    pub geoid_sep_cm: Option<i32>,
}

/// RMC: time, status, position, speed, course and date (CASIC V4.2.0.3
/// section 1.5.5).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Rmc {
    pub talker: Talker,
    pub time: Option<TimeOfDay>,
    /// Status `A`: the data is valid. `V` (a receiver warning) or empty is
    /// false.
    pub status_valid: bool,
    pub lat_e7: Option<i32>,
    pub lon_e7: Option<i32>,
    pub speed_cms: Option<u32>,
    /// Course over ground from true north, 0 to 35999 centidegrees.
    pub course_cdeg: Option<u16>,
    pub date: Option<Date>,
    /// The mode indicator (NMEA 2.3 and later) as its letter: `A`
    /// autonomous, `D` differential, `E` estimated (dead reckoning), `N` not
    /// valid, `M` manual.
    pub mode: Option<u8>,
    /// The navigation status letter (NMEA 4.10 and later); the receiver
    /// prints `V`, "no status".
    pub nav_status: Option<u8>,
}

/// GSA: the fix mode, the satellites used and the DOPs (CASIC V4.2.0.3
/// section 1.5.3). A receiver using several systems prints one GSA per
/// system, each with the DOPs of the combined solution.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Gsa {
    pub talker: Talker,
    /// `A` when the receiver chooses 2D or 3D itself, `M` when forced.
    pub selection: Option<u8>,
    /// 1 no fix, 2 a 2D fix, 3 a 3D fix; 0 when empty.
    pub fix_type: u8,
    /// The satellites used, as numbered in this sentence; the first
    /// `sv_count` entries are filled.
    pub svids: [u16; 12],
    pub sv_count: u8,
    pub pdop_c: Option<u16>,
    pub hdop_c: Option<u16>,
    pub vdop_c: Option<u16>,
    /// NMEA 4.10's system ID: 1 GPS, 2 GLONASS, 3 Galileo, 4 BeiDou.
    pub system_id: Option<u8>,
}

/// One satellite of a GSV sentence.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct GsvSat {
    /// The satellite's number as this talker prints it; [`super::svid`]
    /// says what it means.
    pub svid: u16,
    pub elevation_deg: Option<i8>,
    pub azimuth_deg: Option<u16>,
    /// C/N0 in dB-Hz, empty when the satellite is not being tracked.
    pub cn0: Option<u8>,
}

/// GSV: satellites in view, four to a sentence, in a numbered sequence per
/// talker (CASIC V4.2.0.3 section 1.5.4).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Gsv {
    pub talker: Talker,
    /// Sentences in this talker's sequence.
    pub total: u8,
    /// This sentence's place in the sequence, from 1.
    pub number: u8,
    /// Satellites in view for this talker (and signal).
    pub in_view: u8,
    /// The first `sat_count` entries are filled.
    pub sats: [GsvSat; 4],
    pub sat_count: u8,
    /// NMEA 4.10's signal ID; 0 means all signals.
    pub signal_id: Option<u8>,
}

/// ZDA: time and date with a four-digit year (CASIC V4.2.0.3 section
/// 1.5.7). The local zone fields are not read; the receiver prints 00.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Zda {
    pub talker: Talker,
    pub time: Option<TimeOfDay>,
    pub date: Option<Date>,
}

/// TXT: a text message (CASIC V4.2.0.3 sections 1.5.8 and 1.5.9).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Txt<'a> {
    pub talker: Talker,
    /// Sentences in the message, and this one's number.
    pub total: u8,
    pub number: u8,
    /// 0 error, 1 warning, 2 notice, 7 user.
    pub kind: u8,
    /// The rest of the sentence, commas included: `SW=URANUS5,V5.3.0.0`
    /// is one text.
    pub text: &'a str,
}

impl Txt<'_> {
    /// The antenna status this message reports, if it is one.
    pub fn antenna(&self) -> Option<Antenna> {
        // CASIC V4.2.0.3 prints its example with an extra field,
        // `$GPTXT,01,01,01,01,ANTENNA OPEN*25`, a misprint (the checksum is
        // that of the line without it); matching the last field reads
        // either form.
        let last = match self.text.rfind(',') {
            Some(i) => &self.text[i + 1..],
            None => self.text,
        };
        match last {
            "ANTENNA OK" => Some(Antenna::Ok),
            "ANTENNA OPEN" => Some(Antenna::Open),
            "ANTENNA SHORT" => Some(Antenna::Short),
            _ => None,
        }
    }

    /// Whether this is one of the product notices the receiver prints once
    /// when it starts (`MA=CASIC`, `IC=`, `SW=`, `TB=`, `MO=`, `CI=`, and
    /// V6.3.2's `HW=` and `SM=`; CASIC V3.6 section 1.5.8: "output once at
    /// boot"). Seeing one means the receiver has restarted and lost any
    /// configuration that was not saved. A `$PCAS06` query is answered with
    /// the same notices; the firmware does not send one.
    pub fn is_boot_banner(&self) -> bool {
        const PREFIXES: [&str; 8] = ["MA=", "IC=", "SW=", "TB=", "MO=", "CI=", "HW=", "SM="];
        self.kind == 2 && PREFIXES.iter().any(|p| self.text.starts_with(p))
    }
}

/// One NMEA sentence.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Sentence<'a> {
    Gga(Gga),
    Rmc(Rmc),
    Gsa(Gsa),
    Gsv(Gsv),
    Zda(Zda),
    Txt(Txt<'a>),
    /// A sentence with a good checksum this module does not read: GLL, VTG
    /// and the rest of the standard set, and proprietary ones like
    /// `$PCAS`. Carries the address field, `GNVTG` say.
    Other(&'a str),
}

/// Reads one line: `$`, the sentence, `*`, two hex digits. A trailing CR
/// and LF are allowed.
pub fn parse(line: &str) -> Result<Sentence<'_>, Error> {
    let line = line.trim_end_matches(['\r', '\n']);
    let bytes = line.as_bytes();
    // NMEA is ASCII; refusing anything else also keeps every slice below
    // on a character boundary.
    if bytes.first() != Some(&b'$') || !line.is_ascii() {
        return Err(Error::Framing);
    }
    let star = match bytes.iter().rposition(|&b| b == b'*') {
        Some(i) if i + 3 == bytes.len() => i,
        _ => return Err(Error::Framing),
    };
    let sent = match (hex_digit(bytes[star + 1]), hex_digit(bytes[star + 2])) {
        (Some(hi), Some(lo)) => (hi << 4) | lo,
        _ => return Err(Error::Framing),
    };
    if checksum(&bytes[1..star]) != sent {
        return Err(Error::Checksum);
    }
    let body = &line[1..star];
    let (address, rest) = match body.find(',') {
        Some(i) => (&body[..i], Some(&body[i + 1..])),
        None => (body, None),
    };
    let a = address.as_bytes();
    if a.first() == Some(&b'P') {
        return Ok(Sentence::Other(address));
    }
    if a.len() != 5 || !a.iter().all(|b| b.is_ascii_uppercase()) {
        return Err(Error::Address);
    }
    let talker = Talker::from_letters(a[0], a[1]);
    let mut fields = Fields { rest, number: 1 };
    let f = &mut fields;
    Ok(match &a[2..] {
        b"GGA" => Sentence::Gga(gga(talker, f)?),
        b"RMC" => Sentence::Rmc(rmc(talker, f)?),
        b"GSA" => Sentence::Gsa(gsa(talker, f)?),
        b"GSV" => Sentence::Gsv(gsv(talker, f)?),
        b"ZDA" => Sentence::Zda(zda(talker, f)?),
        b"TXT" => Sentence::Txt(txt(talker, f)?),
        _ => Sentence::Other(address),
    })
}

/// Reads a coordinate field and its hemisphere letter, `4807.038` and `N`
/// say, into 1e-7 degree: north and east positive. `None` when either
/// field is empty or malformed, or the value is past 90 degrees of latitude
/// or 180 of longitude. Exact for up to 9 decimals of minutes (see the
/// module documentation).
pub fn coordinate_e7(value: &str, hemisphere: &str) -> Option<i32> {
    let (max_degrees, negative) = match hemisphere {
        "N" => (90, false),
        "S" => (90, true),
        "E" => (180, false),
        "W" => (180, true),
        _ => return None,
    };
    let magnitude = degrees_e7(value, max_degrees)?;
    let magnitude = i32::try_from(magnitude).ok()?;
    Some(if negative { -magnitude } else { magnitude })
}

/// `ddmm.mmmm` as an unsigned number of 1e-7 degree, rounded half up.
fn degrees_e7(field: &str, max_degrees: u64) -> Option<u64> {
    // Two digits of minutes after two (latitude) or three (longitude) of
    // degrees. Fewer are accepted, as if the leading zeros were dropped.
    let int_digits = if max_degrees == 90 { 4 } else { 5 };
    let d = decimal(field, int_digits)?;
    if d.negative {
        return None;
    }
    let degrees = d.int / 100;
    let minutes = d.int % 100;
    if minutes >= 60 {
        return None;
    }
    // Minutes in units of 10^-places; at most 59.999999999, so below 6e10,
    // and times 2e7 below 1.2e18: inside u64.
    let unit = pow10(d.places);
    let minutes_scaled = minutes * unit + d.frac;
    let denominator = 60 * unit;
    let fraction_e7 = (2 * minutes_scaled * 10_000_000 + denominator) / (2 * denominator);
    let e7 = degrees * 10_000_000 + fraction_e7;
    if e7 > max_degrees * 10_000_000 {
        return None;
    }
    Some(e7)
}

/// The fields after the address, read one at a time in order.
struct Fields<'a> {
    rest: Option<&'a str>,
    /// The number of the field `next` returned last; the address is 1.
    number: u8,
}

impl<'a> Fields<'a> {
    /// The next field. Once the sentence has run out every field reads as
    /// empty, so a short sentence reads like one with empty trailing
    /// fields.
    fn next(&mut self) -> &'a str {
        self.number = self.number.saturating_add(1);
        match self.rest {
            None => "",
            Some(s) => match s.find(',') {
                Some(i) => {
                    self.rest = Some(&s[i + 1..]);
                    &s[..i]
                }
                None => {
                    self.rest = None;
                    s
                }
            },
        }
    }

    /// Everything not read yet, commas included.
    fn remainder(&mut self) -> &'a str {
        self.number = self.number.saturating_add(1);
        self.rest.take().unwrap_or("")
    }

    /// The next field through `read`: `None` when empty, an error naming
    /// the field when `read` refuses it.
    fn opt<T>(&mut self, read: impl FnOnce(&str) -> Option<T>) -> Result<Option<T>, Error> {
        let field = self.next();
        if field.is_empty() {
            return Ok(None);
        }
        match read(field) {
            Some(v) => Ok(Some(v)),
            None => Err(Error::Field(self.number)),
        }
    }

    /// A coordinate and its hemisphere letter. Absent unless both are
    /// there.
    fn coordinate(&mut self) -> Result<Option<i32>, Error> {
        let value = self.next();
        let value_number = self.number;
        let hemisphere = self.next();
        if value.is_empty() || hemisphere.is_empty() {
            return Ok(None);
        }
        if !matches!(hemisphere, "N" | "S" | "E" | "W") {
            return Err(Error::Field(self.number));
        }
        match coordinate_e7(value, hemisphere) {
            Some(v) => Ok(Some(v)),
            None => Err(Error::Field(value_number)),
        }
    }

    /// The fields left, at most `N` of them; an error naming the first
    /// one past `N`.
    fn collect<const N: usize>(&mut self) -> Result<([&'a str; N], usize), Error> {
        let mut out = [""; N];
        let mut count = 0;
        while self.rest.is_some() {
            let field = self.next();
            if count == N {
                return Err(Error::Field(self.number));
            }
            out[count] = field;
            count += 1;
        }
        Ok((out, count))
    }
}

fn gga(talker: Talker, f: &mut Fields) -> Result<Gga, Error> {
    let time = f.opt(time_of_day)?;
    let lat_e7 = f.coordinate()?;
    let lon_e7 = f.coordinate()?;
    let quality = f.opt(|s| small(s, 1))?.unwrap_or(0);
    let sats_used = f.opt(|s| small(s, 3))?;
    let hdop_c = f.opt(dop_c)?;
    let alt_cm = f.opt(meters_to_cm)?;
    f.next(); // "M"
    let geoid_sep_cm = f.opt(meters_to_cm)?;
    Ok(Gga {
        talker,
        time,
        lat_e7,
        lon_e7,
        quality,
        sats_used,
        hdop_c,
        alt_cm,
        geoid_sep_cm,
    })
}

fn rmc(talker: Talker, f: &mut Fields) -> Result<Rmc, Error> {
    let time = f.opt(time_of_day)?;
    let status_valid = f
        .opt(|s| match s {
            "A" => Some(true),
            "V" => Some(false),
            _ => None,
        })?
        .unwrap_or(false);
    let lat_e7 = f.coordinate()?;
    let lon_e7 = f.coordinate()?;
    let speed_cms = f.opt(knots_to_cms)?;
    let course_cdeg = f.opt(course_cdeg)?;
    let date = f.opt(date_ddmmyy)?;
    f.next(); // magnetic variation, which the receiver leaves empty
    f.next(); // and its direction
    let mode = f.opt(letter)?;
    let nav_status = f.opt(letter)?;
    Ok(Rmc {
        talker,
        time,
        status_valid,
        lat_e7,
        lon_e7,
        speed_cms,
        course_cdeg,
        date,
        mode,
        nav_status,
    })
}

fn gsa(talker: Talker, f: &mut Fields) -> Result<Gsa, Error> {
    let selection = f.opt(letter)?;
    let fix_type = f.opt(|s| small(s, 1))?.unwrap_or(0);
    let first = f.number.saturating_add(1);
    // Twelve satellite fields, three DOPs and, from NMEA 4.10, the system.
    let (rest, count) = f.collect::<16>()?;
    if count != 15 && count != 16 {
        return Err(Error::Field(first.saturating_add(count as u8)));
    }
    let number = |i: usize| first.saturating_add(i as u8);
    let mut svids = [0u16; 12];
    let mut sv_count = 0;
    for (i, field) in rest[..12].iter().enumerate() {
        if field.is_empty() {
            continue;
        }
        svids[sv_count] = digits(field, 3)
            .map(|v| v as u16)
            .ok_or(Error::Field(number(i)))?;
        sv_count += 1;
    }
    let read_dop = |i: usize| -> Result<Option<u16>, Error> {
        if rest[i].is_empty() {
            return Ok(None);
        }
        dop_c(rest[i]).map(Some).ok_or(Error::Field(number(i)))
    };
    let pdop_c = read_dop(12)?;
    let hdop_c = read_dop(13)?;
    let vdop_c = read_dop(14)?;
    let system_id = if count == 16 && !rest[15].is_empty() {
        Some(hex_number(rest[15]).ok_or(Error::Field(number(15)))?)
    } else {
        None
    };
    Ok(Gsa {
        talker,
        selection,
        fix_type,
        svids,
        sv_count: sv_count as u8,
        pdop_c,
        hdop_c,
        vdop_c,
        system_id,
    })
}

fn gsv(talker: Talker, f: &mut Fields) -> Result<Gsv, Error> {
    let total = f.opt(|s| small(s, 2))?.unwrap_or(0);
    let number = f.opt(|s| small(s, 2))?.unwrap_or(0);
    let in_view = f.opt(|s| small(s, 3))?.unwrap_or(0);
    let first = f.number.saturating_add(1);
    // Up to four satellites of four fields each, then from NMEA 4.10 the
    // signal ID: the count of fields left says which.
    let (rest, count) = f.collect::<17>()?;
    let groups = count / 4;
    if count % 4 > 1 {
        // The last field is one too many.
        return Err(Error::Field(
            first.saturating_add(count as u8).saturating_sub(1),
        ));
    }
    let field_number = |i: usize| first.saturating_add(i as u8);
    let mut sats = [GsvSat::default(); 4];
    let mut sat_count = 0;
    for g in 0..groups {
        let base = g * 4;
        let svid_field = rest[base];
        if svid_field.is_empty() {
            continue;
        }
        let svid = digits(svid_field, 3).ok_or(Error::Field(field_number(base)))? as u16;
        let elevation_deg =
            optional(rest[base + 1], elevation).ok_or(Error::Field(field_number(base + 1)))?;
        let azimuth_deg =
            optional(rest[base + 2], azimuth).ok_or(Error::Field(field_number(base + 2)))?;
        let cn0 = optional(rest[base + 3], |s| small(s, 3))
            .ok_or(Error::Field(field_number(base + 3)))?;
        sats[sat_count] = GsvSat {
            svid,
            elevation_deg,
            azimuth_deg,
            cn0,
        };
        sat_count += 1;
    }
    let signal_id = if count % 4 == 1 && !rest[count - 1].is_empty() {
        Some(hex_number(rest[count - 1]).ok_or(Error::Field(field_number(count - 1)))?)
    } else {
        None
    };
    Ok(Gsv {
        talker,
        total,
        number,
        in_view,
        sats,
        sat_count: sat_count as u8,
        signal_id,
    })
}

fn zda(talker: Talker, f: &mut Fields) -> Result<Zda, Error> {
    let time = f.opt(time_of_day)?;
    let day = f.opt(two_digits)?;
    let month = f.opt(two_digits)?;
    let year = f.opt(|s| {
        if s.len() == 4 {
            digits(s, 4).map(|v| v as u16)
        } else {
            None
        }
    })?;
    let date = match (year, month, day) {
        (Some(year), Some(month), Some(day)) => {
            let date = Date { year, month, day };
            if !plausible_date(&date) {
                return Err(Error::Field(f.number));
            }
            Some(date)
        }
        _ => None,
    };
    Ok(Zda { talker, time, date })
}

fn txt<'a>(talker: Talker, f: &mut Fields<'a>) -> Result<Txt<'a>, Error> {
    let total = f.opt(|s| small(s, 2))?.unwrap_or(0);
    let number = f.opt(|s| small(s, 2))?.unwrap_or(0);
    let kind = f.opt(|s| small(s, 2))?.unwrap_or(0);
    let text = f.remainder();
    Ok(Txt {
        talker,
        total,
        number,
        kind,
        text,
    })
}

/// A field that may be empty: `Some(None)` when empty, `None` when `read`
/// refuses it.
fn optional<T>(field: &str, read: impl FnOnce(&str) -> Option<T>) -> Option<Option<T>> {
    if field.is_empty() {
        Some(None)
    } else {
        read(field).map(Some)
    }
}

fn hex_digit(b: u8) -> Option<u8> {
    match b {
        b'0'..=b'9' => Some(b - b'0'),
        b'A'..=b'F' => Some(b - b'A' + 10),
        b'a'..=b'f' => Some(b - b'a' + 10),
        _ => None,
    }
}

/// One or two hex digits: NMEA 4.10's system and signal IDs, which run to
/// `B` for BeiDou's B2I (V6.3.2 section 1.4).
fn hex_number(s: &str) -> Option<u8> {
    let b = s.as_bytes();
    match b.len() {
        1 => hex_digit(b[0]),
        2 => Some((hex_digit(b[0])? << 4) | hex_digit(b[1])?),
        _ => None,
    }
}

/// Decimal digits only, at most `max_digits` (9 at most, to fit a `u32`).
fn digits(s: &str, max_digits: usize) -> Option<u32> {
    if s.is_empty() || s.len() > max_digits.min(9) {
        return None;
    }
    let mut v = 0u32;
    for b in s.bytes() {
        if !b.is_ascii_digit() {
            return None;
        }
        v = v * 10 + u32::from(b - b'0');
    }
    Some(v)
}

/// A count or a code that fits a byte.
fn small(s: &str, max_digits: usize) -> Option<u8> {
    digits(s, max_digits).and_then(|v| u8::try_from(v).ok())
}

fn two_digits(s: &str) -> Option<u8> {
    if s.len() == 2 { small(s, 2) } else { None }
}

fn letter(s: &str) -> Option<u8> {
    match s.as_bytes() {
        [c] if c.is_ascii_alphabetic() => Some(*c),
        _ => None,
    }
}

/// Elevation in degrees, -90 to 90 (NMEA prints 00 to 90; a negative one
/// is accepted).
fn elevation(s: &str) -> Option<i8> {
    let (negative, digits_part) = match s.strip_prefix('-') {
        Some(rest) => (true, rest),
        None => (false, s),
    };
    let v = digits(digits_part, 2)?;
    if v > 90 {
        return None;
    }
    let v = v as i8;
    Some(if negative { -v } else { v })
}

/// Azimuth in degrees, 0 to 359 (360 accepted, as north).
fn azimuth(s: &str) -> Option<u16> {
    let v = digits(s, 3)?;
    if v > 360 {
        return None;
    }
    Some((v % 360) as u16)
}

/// `hhmmss` with an optional fraction of any length; milliseconds from its
/// first three digits.
fn time_of_day(s: &str) -> Option<TimeOfDay> {
    let b = s.as_bytes();
    if b.len() < 6 {
        return None;
    }
    let hour = two_digits(&s[0..2])?;
    let minute = two_digits(&s[2..4])?;
    let second = two_digits(&s[4..6])?;
    let mut millis = 0u16;
    match &b[6..] {
        [] => {}
        [b'.', fraction @ ..] if !fraction.is_empty() => {
            for (i, &c) in fraction.iter().enumerate() {
                if !c.is_ascii_digit() {
                    return None;
                }
                if i < 3 {
                    millis = millis * 10 + u16::from(c - b'0');
                }
            }
            for _ in fraction.len()..3 {
                millis *= 10;
            }
        }
        _ => return None,
    }
    if hour > 23 || minute > 59 || second > 60 {
        return None;
    }
    Some(TimeOfDay {
        hour,
        minute,
        second,
        millis,
    })
}

/// RMC's `ddmmyy`. Two-digit years 80 to 99 are the 1900s, the rest the
/// 2000s: GPS time starts in 1980.
fn date_ddmmyy(s: &str) -> Option<Date> {
    if s.len() != 6 {
        return None;
    }
    let day = two_digits(&s[0..2])?;
    let month = two_digits(&s[2..4])?;
    let yy = u16::from(two_digits(&s[4..6])?);
    let year = if yy >= 80 { 1900 + yy } else { 2000 + yy };
    let date = Date { year, month, day };
    plausible_date(&date).then_some(date)
}

fn plausible_date(d: &Date) -> bool {
    (1..=12).contains(&d.month) && (1..=31).contains(&d.day)
}

/// A decimal number as printed: sign, integer digits, and up to
/// [`MAX_PLACES`] fraction digits (later ones are dropped).
struct Decimal {
    negative: bool,
    int: u64,
    frac: u64,
    places: u32,
}

const MAX_PLACES: u32 = 9;

/// 10^n; callers keep n at 9 or below, and saturating keeps it total.
fn pow10(n: u32) -> u64 {
    10u64.saturating_pow(n)
}

/// Reads `[-+]digits[.digits]` with at most `max_int_digits` before the
/// point (bounded by the caller so the arithmetic after fits a `u64`).
fn decimal(s: &str, max_int_digits: usize) -> Option<Decimal> {
    let b = s.as_bytes();
    let (negative, b) = match b.first() {
        Some(b'-') => (true, &b[1..]),
        Some(b'+') => (false, &b[1..]),
        _ => (false, b),
    };
    let (int_part, frac_part) = match b.iter().position(|&c| c == b'.') {
        Some(i) => (&b[..i], &b[i + 1..]),
        None => (b, &b[b.len()..]),
    };
    if (int_part.is_empty() && frac_part.is_empty()) || int_part.len() > max_int_digits {
        return None;
    }
    let mut int = 0u64;
    for &c in int_part {
        if !c.is_ascii_digit() {
            return None;
        }
        int = int * 10 + u64::from(c - b'0');
    }
    let mut frac = 0u64;
    let mut places = 0;
    for &c in frac_part {
        if !c.is_ascii_digit() {
            return None;
        }
        if places < MAX_PLACES {
            frac = frac * 10 + u64::from(c - b'0');
            places += 1;
        }
    }
    Some(Decimal {
        negative,
        int,
        frac,
        places,
    })
}

impl Decimal {
    /// The magnitude times 10^k (k at most 9), rounded half up. Only the
    /// first dropped digit can decide a half-up rounding, so this is the
    /// exact result whenever the number had at least one digit past k.
    fn scaled(&self, k: u32) -> u64 {
        let whole = self.int * pow10(k);
        if self.places <= k {
            return whole + self.frac * pow10(k - self.places);
        }
        let dropped = pow10(self.places - k);
        let kept = self.frac / dropped;
        let round_up = self.frac % dropped >= dropped / 2;
        whole + kept + u64::from(round_up)
    }

    /// All the digits as one integer: the magnitude times 10^places.
    fn mantissa(&self) -> u64 {
        self.int * pow10(self.places) + self.frac
    }
}

/// Meters to centimeters, rounded half away from zero. Up to 8 integer
/// digits, so any `i32` of centimeters.
fn meters_to_cm(s: &str) -> Option<i32> {
    let d = decimal(s, 8)?;
    let cm = i64::try_from(d.scaled(2)).ok()?;
    i32::try_from(if d.negative { -cm } else { cm }).ok()
}

/// A dilution of precision times 100. A DOP of 655.34 or worse reads as
/// 655.34, so a reported DOP never collides with [`super::DOP_UNKNOWN`].
fn dop_c(s: &str) -> Option<u16> {
    let d = decimal(s, 5)?;
    if d.negative {
        return None;
    }
    Some(d.scaled(2).min(u64::from(u16::MAX - 1)) as u16)
}

/// Degrees to centidegrees, 360 wrapping to 0.
fn course_cdeg(s: &str) -> Option<u16> {
    let d = decimal(s, 3)?;
    if d.negative {
        return None;
    }
    let cdeg = d.scaled(2);
    if cdeg > 36_000 {
        return None;
    }
    Some((cdeg % 36_000) as u16)
}

/// Knots to cm/s: times 463/9, rounded half up. Up to 6 integer digits and
/// 9 decimals keep `2 * 463 * mantissa` below 1e18.
fn knots_to_cms(s: &str) -> Option<u32> {
    let d = decimal(s, 6)?;
    if d.negative {
        return None;
    }
    let denominator = 9 * pow10(d.places);
    let cms = (2 * 463 * d.mantissa() + denominator) / (2 * denominator);
    u32::try_from(cms).ok()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn decimals_round_half_away_from_zero_on_the_printed_digits() {
        assert_eq!(meters_to_cm("76.5"), Some(7650));
        assert_eq!(meters_to_cm("-21.6"), Some(-2160));
        assert_eq!(meters_to_cm("0.005"), Some(1));
        assert_eq!(meters_to_cm("0.0049999"), Some(0));
        assert_eq!(meters_to_cm("-0.005"), Some(-1));
        assert_eq!(meters_to_cm("34999.99"), Some(3_499_999));
        assert_eq!(meters_to_cm("21474836.47"), Some(i32::MAX));
        assert_eq!(meters_to_cm("21474836.48"), None);
        assert_eq!(meters_to_cm("."), None);
        assert_eq!(meters_to_cm("1.2.3"), None);
        assert_eq!(meters_to_cm("12a"), None);
        assert_eq!(meters_to_cm(".5"), Some(50));
        assert_eq!(meters_to_cm("5."), Some(500));
    }

    #[test]
    fn knots_become_cm_per_second() {
        assert_eq!(knots_to_cms("0.00"), Some(0));
        assert_eq!(knots_to_cms("1"), Some(51)); // 51.44
        assert_eq!(knots_to_cms("4.5"), Some(232)); // 231.5 exactly, up
        assert_eq!(knots_to_cms("0.009"), Some(0)); // 0.46
        assert_eq!(knots_to_cms("100.000"), Some(5144)); // 5144.4
        assert_eq!(knots_to_cms("-1"), None);
    }

    #[test]
    fn course_and_dop_scale_by_100() {
        assert_eq!(course_cdeg("286.35"), Some(28635));
        assert_eq!(course_cdeg("75.020"), Some(7502));
        assert_eq!(course_cdeg("359.996"), Some(0)); // rounds to 360.00
        assert_eq!(course_cdeg("360.01"), None);
        assert_eq!(dop_c("25.5"), Some(2550));
        assert_eq!(dop_c("0.9"), Some(90));
        assert_eq!(dop_c("99999.99"), Some(u16::MAX - 1));
    }

    #[test]
    fn times_take_any_fraction() {
        let t = |h, m, s, ms| {
            Some(TimeOfDay {
                hour: h,
                minute: m,
                second: s,
                millis: ms,
            })
        };
        assert_eq!(time_of_day("235316.000"), t(23, 53, 16, 0));
        assert_eq!(time_of_day("055234.2"), t(5, 52, 34, 200));
        assert_eq!(time_of_day("025029.05"), t(2, 50, 29, 50));
        assert_eq!(time_of_day("000000.1234"), t(0, 0, 0, 123));
        assert_eq!(time_of_day("235960"), t(23, 59, 60, 0));
        assert_eq!(time_of_day("240000"), None);
        assert_eq!(time_of_day("235316."), None);
        assert_eq!(time_of_day("2353"), None);
    }
}
