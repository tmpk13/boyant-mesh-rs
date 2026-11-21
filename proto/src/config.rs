//! The config: every setting a flight can change, from one key table.
//!
//! The table below is the only place a key is defined. It generates the
//! [`Config`] struct and its defaults, the range checks, the binary form
//! kept in flash (through `cfgstore`), the text form a person edits, and
//! `CONFIG.example.toml` (`mise run config-example`). A key is never
//! renumbered or reused: the binary form carries ids, so a config written
//! by an older build still reads, an unknown id is skipped, and a missing
//! one keeps its default.
//!
//! Binary form: a sequence of entries `id: u8, len: u8, value`, the value
//! little-endian (integers) or bytes (the callsign).
//!
//! Text form: `name = value` lines, `#` comments, integers in decimal or
//! `0x` hex, `true`/`false`, and quoted strings.

/// The callsign: up to 8 ASCII characters, as AltOS's configuration packet
/// carries it.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Callsign {
    bytes: [u8; 8],
    len: u8,
}

impl Callsign {
    pub const EMPTY: Callsign = Callsign { bytes: [0; 8], len: 0 };

    /// A callsign from text: 1 to 8 characters of uppercase letters, digits,
    /// '-' and '/', or empty. Lowercase is folded up.
    pub fn new(text: &str) -> Option<Self> {
        let b = text.as_bytes();
        if b.len() > 8 {
            return None;
        }
        let mut bytes = [0u8; 8];
        for (dst, &c) in bytes.iter_mut().zip(b) {
            let c = c.to_ascii_uppercase();
            if !(c.is_ascii_uppercase() || c.is_ascii_digit() || c == b'-' || c == b'/') {
                return None;
            }
            *dst = c;
        }
        Some(Self { bytes, len: b.len() as u8 })
    }

    pub fn as_str(&self) -> &str {
        core::str::from_utf8(&self.bytes[..usize::from(self.len)]).unwrap_or("")
    }

    /// The eight bytes AltOS packets carry, zero-padded.
    pub const fn bytes(&self) -> [u8; 8] {
        self.bytes
    }

    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }
}

/// A value as the table handles it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Value {
    Int(i64),
    Bool(bool),
    Text(Callsign),
}

/// A key's type.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    U8,
    U16,
    U32,
    I32,
    Bool,
    Callsign,
}

impl Kind {
    /// Bytes in the binary form.
    pub const fn width(self) -> usize {
        match self {
            Kind::U8 | Kind::Bool => 1,
            Kind::U16 => 2,
            Kind::U32 | Kind::I32 => 4,
            Kind::Callsign => 8,
        }
    }
}

/// One key in the table.
#[derive(Clone, Copy, Debug)]
pub struct KeyDef {
    pub id: u8,
    pub name: &'static str,
    pub kind: Kind,
    pub min: i64,
    pub max: i64,
    /// What the key does, for the example file.
    pub doc: &'static str,
}

/// Why a value was refused.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Refused {
    UnknownKey,
    WrongType,
    OutOfRange,
}

trait Field: Sized + Copy {
    const KIND: Kind;
    fn to_value(self) -> Value;
    fn from_value(v: Value) -> Option<Self>;
}

macro_rules! int_field {
    ($t:ty, $k:ident) => {
        impl Field for $t {
            const KIND: Kind = Kind::$k;
            fn to_value(self) -> Value {
                Value::Int(i64::from(self))
            }
            fn from_value(v: Value) -> Option<Self> {
                match v {
                    Value::Int(i) => <$t>::try_from(i).ok(),
                    _ => None,
                }
            }
        }
    };
}
int_field!(u8, U8);
int_field!(u16, U16);
int_field!(u32, U32);
int_field!(i32, I32);

impl Field for bool {
    const KIND: Kind = Kind::Bool;
    fn to_value(self) -> Value {
        Value::Bool(self)
    }
    fn from_value(v: Value) -> Option<Self> {
        match v {
            Value::Bool(b) => Some(b),
            Value::Int(0) => Some(false),
            Value::Int(1) => Some(true),
            _ => None,
        }
    }
}

impl Field for Callsign {
    const KIND: Kind = Kind::Callsign;
    fn to_value(self) -> Value {
        Value::Text(self)
    }
    fn from_value(v: Value) -> Option<Self> {
        match v {
            Value::Text(c) => Some(c),
            _ => None,
        }
    }
}

macro_rules! keys {
    ($( $id:literal $name:ident : $t:ty = $default:expr, $min:expr, $max:expr, $doc:literal; )*) => {
        /// Every setting, with its default. Generated from the key table.
        #[derive(Clone, Copy, Debug, PartialEq, Eq)]
        #[cfg_attr(feature = "defmt", derive(defmt::Format))]
        pub struct Config {
            $( #[doc = $doc] pub $name: $t, )*
        }

        impl Default for Config {
            fn default() -> Self {
                Self { $( $name: $default, )* }
            }
        }

        /// The key table, in id order.
        pub const KEYS: &[KeyDef] = &[
            $( KeyDef {
                id: $id,
                name: stringify!($name),
                kind: <$t as Field>::KIND,
                min: $min,
                max: $max,
                doc: $doc,
            }, )*
        ];

        impl Config {
            /// The value of key `id`.
            pub fn get(&self, id: u8) -> Option<Value> {
                match id {
                    $( $id => Some(Field::to_value(self.$name)), )*
                    _ => None,
                }
            }

            /// Set key `id`, checking its type and range.
            pub fn set(&mut self, id: u8, v: Value) -> Result<(), Refused> {
                match id {
                    $( $id => {
                        if let Value::Int(i) = v {
                            if !($min..=$max).contains(&i) {
                                return Err(Refused::OutOfRange);
                            }
                        }
                        self.$name = <$t as Field>::from_value(v).ok_or(Refused::WrongType)?;
                        Ok(())
                    } )*
                    _ => Err(Refused::UnknownKey),
                }
            }
        }
    };
}

const U8MAX: i64 = u8::MAX as i64;
const U16MAX: i64 = u16::MAX as i64;
const U32MAX: i64 = u32::MAX as i64;

keys! {
    // -- identity
    1 callsign: Callsign = Callsign::EMPTY, 0, 8,
        "The licensed operator's callsign. 434 MHz is the amateur 70 cm band: the CC1200 stays silent while this is empty.";
    2 serial: u16 = 1, 0, U16MAX,
        "AltOS serial number: how AltosUI tells this board from others.";
    3 flight: u16 = 1, 0, U16MAX,
        "AltOS flight number, shown in AltosUI.";
    // -- the CC1200 downlink
    10 cc1200_freq_khz: u32 = 434_550, 420_000, 450_000,
        "Downlink frequency, kHz: inside the US 70 cm amateur band, 420 to 450 MHz.";
    11 cc1200_cal: u32 = 5_695_717, 1, U32MAX,
        "The CC1200 frequency calibration: the frequency word at 434.550 MHz, measured per board from a CW carrier (mise run cw).";
    12 cc1200_power: u8 = 0x3f, 0x03, 0x3f,
        "PA_CFG1 power ramp: 0x3f is full power (about +14 dBm), 0x32 about 10 mW.";
    13 cc1200_rate: u8 = 0, 0, 2,
        "Downlink rate: 0 is 38400 baud, 1 is 9600, 2 is 2400 (each with FEC). The ground station must match.";
    14 listen_ms: u16 = 400, 0, 5_000,
        "Receive window for commands after each downlink, ms. 0 disables commands over the CC1200.";
    // -- the schedule
    20 wake_ground_s: u16 = 5, 1, 3_600,
        "Ground mode: seconds between downlinks. The GNSS stays on.";
    21 wake_flight_s: u16 = 600, 10, 21_600,
        "Flight mode: seconds between wakes.";
    22 wake_descent_s: u16 = 30, 5, 3_600,
        "Descent mode, and any wake while a mode change is being confirmed: seconds between wakes.";
    23 wake_landed_s: u16 = 300, 10, 21_600,
        "Landed mode: seconds between beacons.";
    24 fix_timeout_s: u16 = 60, 5, 600,
        "Longest a wake waits for a GNSS fix before it goes on without one.";
    25 scd40_every: u8 = 1, 0, U8MAX,
        "Read the SCD40 every n-th wake in flight; 0 never.";
    26 bmv080_period_s: u32 = 3_600, 0, 86_400,
        "Seconds between BMV080 readings; 0 never. Each costs about 760 mC.";
    27 as3935_listen: bool = false, 0, 1,
        "Keep the AS3935 listening for lightning between wakes (about 60 uA).";
    28 rdf_landed: bool = true, 0, 1,
        "Send AltOS's direction-finding tone after each landed beacon.";
    29 stored_listen_s: u16 = 600, 0, 21_600,
        "Stored mode: seconds between command listens on the CC1200, which never transmits there. 0 never: a power cycle is then the only way out.";
    // -- mode thresholds
    30 climb_cms: u16 = 150, 10, 2_000,
        "Climb rate that counts as climbing, cm/s.";
    31 launch_rise_m: u16 = 50, 5, 2_000,
        "Rise above the pad before a climb counts as a launch, m.";
    32 sink_cms: u16 = 300, 10, 5_000,
        "Sink rate that counts as falling, cm/s.";
    33 still_cms: u16 = 50, 5, 500,
        "Speed under which the board counts as still, cm/s.";
    34 landed_after_s: u16 = 600, 30, 7_200,
        "Still this long, below landed_below_m, means landed.";
    35 landed_below_m: u16 = 6_000, 0, 60_000,
        "Landed only below this altitude, m: a balloon floating at altitude is still too.";
    36 confirm: u8 = 3, 1, 20,
        "Samples in a row that must agree before the mode changes.";
    // -- power
    40 shed_bmv080_mv: u16 = 3_300, 0, 4_000,
        "Below this battery voltage, skip the BMV080, mV.";
    41 shed_scd40_mv: u16 = 3_100, 0, 4_000,
        "Below this, skip the SCD40 too, mV.";
    42 shed_slow_mv: u16 = 2_900, 0, 4_000,
        "Below this, double every wake period, mV.";
    // -- the LoRa mesh
    50 mesh_enabled: bool = true, 0, 1,
        "Join the embedded-nano-mesh network on the LoRa radio.";
    51 mesh_address: u8 = 0, 0, U8MAX,
        "This node's mesh address. 0 leaves the mesh off until one is set: two nodes sharing an address drop each other's frames.";
    52 lora_freq_khz: u32 = 915_000, 902_250, 927_750,
        "LoRa center frequency, kHz (US 915 MHz band, FCC Part 15): a 500 kHz channel stays inside 902 to 928 MHz.";
    53 lora_sf: u8 = 9, 5, 12,
        "LoRa spreading factor.";
    54 lora_bw_khz: u16 = 500, 125, 500,
        "LoRa bandwidth, kHz: 125, 250 or 500. Part 15 digital modulation needs 500.";
    55 lora_cr: u8 = 5, 5, 8,
        "LoRa coding rate denominator: 5 is 4/5, 8 is 4/8.";
    56 lora_power_dbm: u8 = 20, 0, 22,
        "LoRa transmit power, dBm.";
    57 mesh_every: u8 = 1, 1, U8MAX,
        "Open the mesh slot every n-th wake.";
    58 mesh_listen_ms: u16 = 3_000, 0, 30_000,
        "How long the mesh slot listens for frames to repeat and commands, ms.";
    59 mesh_lifetime: u8 = 3, 1, 16,
        "Hops a frame this board originates may take.";
    60 mesh_repeat: bool = true, 0, 1,
        "Repeat other nodes' frames that still have hops left.";
    61 lora_public: bool = false, 0, 1,
        "LoRa sync word: false is the private 0x1424 point-to-point networks use, true the public 0x3444 of LoRaWAN. Every node in the mesh must match.";
    // -- the cutdown
    70 ceiling_m: u32 = 0, 0, 60_000,
        "Fire the cutdown above this GNSS altitude, m. 0 is off.";
    71 fence_enabled: bool = false, 0, 1,
        "Fire the cutdown when the balloon leaves the latitude/longitude box below.";
    72 fence_lat_min_e7: i32 = -900_000_000, -900_000_000, 900_000_000,
        "Geofence south edge, degrees x 1e7.";
    73 fence_lat_max_e7: i32 = 900_000_000, -900_000_000, 900_000_000,
        "Geofence north edge, degrees x 1e7.";
    74 fence_lon_min_e7: i32 = -1_800_000_000, -1_800_000_000, 1_800_000_000,
        "Geofence west edge, degrees x 1e7.";
    75 fence_lon_max_e7: i32 = 1_800_000_000, -1_800_000_000, 1_800_000_000,
        "Geofence east edge, degrees x 1e7.";
    76 rule_fixes: u8 = 3, 1, 20,
        "Consecutive valid fixes past the ceiling or outside the fence before a rule fires.";
    77 burn_ms: u16 = 4_000, 500, 15_000,
        "How long the burn gate stays on, ms.";
    78 burn_attempts_max: u8 = 3, 1, 10,
        "Burns allowed per flight, counting every attempt.";
    79 arm_window_s: u16 = 120, 10, 3_600,
        "After an arm command, how long a fire command is accepted, s.";
    80 burn_retry_s: u16 = 300, 30, 7_200,
        "After a burn, how long before a rule may fire again if the flight goes on, s.";
    81 fence_antimeridian: bool = false, 0, 1,
        "Allow a geofence whose west edge is east of its east edge, a box across the 180 degree meridian. Without it such a box is taken as swapped edges and the fence stays off.";
}

/// The payload layout version for `cfgstore`.
pub const VERSION: u16 = 1;

/// The definition of key `id`, or of the key called `name`.
pub fn key_by_id(id: u8) -> Option<&'static KeyDef> {
    KEYS.iter().find(|k| k.id == id)
}

pub fn key_by_name(name: &str) -> Option<&'static KeyDef> {
    KEYS.iter().find(|k| k.name == name)
}

/// Longest binary form: every key with its id and length byte.
pub const BINARY_MAX: usize = 10 * 64;

const fn binary_len() -> usize {
    let mut n = 0;
    let mut i = 0;
    while i < KEYS.len() {
        n += 2 + KEYS[i].kind.width();
        i += 1;
    }
    n
}
const _: () = assert!(binary_len() <= BINARY_MAX, "the key table outgrew BINARY_MAX");

/// What reading a binary or text config found wrong. Reading goes on past
/// a problem: the key in question keeps its default.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Problem {
    /// The key id, or 0 when the problem is the framing itself.
    pub id: u8,
    /// The text line, for the text form; 0 for the binary form.
    pub line: u16,
    pub what: ProblemKind,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ProblemKind {
    Refused(Refused),
    /// The binary form ended inside an entry, or an entry's length does
    /// not match its key's type.
    Framing,
    /// A text line that is not `name = value`.
    Syntax,
    /// A text value that does not parse.
    BadValue,
}

/// Problems found while reading: the first few, and how many there were.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Problems {
    pub first: [Option<Problem>; 4],
    pub count: u16,
}

impl Problems {
    fn push(&mut self, p: Problem) {
        if let Some(slot) = self.first.iter_mut().find(|s| s.is_none()) {
            *slot = Some(p);
        }
        self.count = self.count.saturating_add(1);
    }

    pub fn is_empty(&self) -> bool {
        self.count == 0
    }
}

impl Config {
    /// The binary form, into `out`. Returns its length.
    pub fn encode(&self, out: &mut [u8; BINARY_MAX]) -> usize {
        let mut n = 0;
        for k in KEYS {
            let Some(v) = self.get(k.id) else { continue };
            let w = k.kind.width();
            out[n] = k.id;
            out[n + 1] = w as u8;
            let dst = &mut out[n + 2..n + 2 + w];
            match v {
                Value::Int(i) => dst.copy_from_slice(&i.to_le_bytes()[..w]),
                Value::Bool(b) => dst[0] = u8::from(b),
                Value::Text(c) => dst.copy_from_slice(&c.bytes()),
            }
            n += 2 + w;
        }
        n
    }

    /// Read the binary form. Every key it does not set keeps its default.
    pub fn decode(bytes: &[u8]) -> (Self, Problems) {
        let mut cfg = Config::default();
        let mut problems = Problems::default();
        let mut i = 0;
        while i < bytes.len() {
            let (Some(&id), Some(&len)) = (bytes.get(i), bytes.get(i + 1)) else {
                problems.push(Problem { id: 0, line: 0, what: ProblemKind::Framing });
                break;
            };
            let len = usize::from(len);
            let Some(raw) = bytes.get(i + 2..i + 2 + len) else {
                problems.push(Problem { id, line: 0, what: ProblemKind::Framing });
                break;
            };
            i += 2 + len;
            let Some(k) = key_by_id(id) else {
                // A key from a newer build: skipped, not a problem.
                continue;
            };
            if len != k.kind.width() {
                problems.push(Problem { id, line: 0, what: ProblemKind::Framing });
                continue;
            }
            let v = match k.kind {
                Kind::U8 => Value::Int(i64::from(raw[0])),
                Kind::Bool => Value::Bool(raw[0] != 0),
                Kind::U16 => Value::Int(i64::from(u16::from_le_bytes([raw[0], raw[1]]))),
                Kind::U32 => Value::Int(i64::from(u32::from_le_bytes([raw[0], raw[1], raw[2], raw[3]]))),
                Kind::I32 => Value::Int(i64::from(i32::from_le_bytes([raw[0], raw[1], raw[2], raw[3]]))),
                Kind::Callsign => {
                    let end = raw.iter().position(|&b| b == 0).unwrap_or(8);
                    match core::str::from_utf8(&raw[..end]).ok().and_then(Callsign::new) {
                        Some(c) => Value::Text(c),
                        None => {
                            problems.push(Problem { id, line: 0, what: ProblemKind::BadValue });
                            continue;
                        }
                    }
                }
            };
            if let Err(e) = cfg.set(id, v) {
                problems.push(Problem { id, line: 0, what: ProblemKind::Refused(e) });
            }
        }
        (cfg, problems)
    }

    /// Read the text form. Keys it does not set keep their defaults.
    pub fn parse(text: &str) -> (Self, Problems) {
        let mut cfg = Config::default();
        let mut problems = Problems::default();
        for (n, raw) in text.lines().enumerate() {
            let line_no = u16::try_from(n + 1).unwrap_or(u16::MAX);
            let line = strip_comment(raw).trim();
            if line.is_empty() {
                continue;
            }
            let Some((name, value)) = line.split_once('=') else {
                problems.push(Problem { id: 0, line: line_no, what: ProblemKind::Syntax });
                continue;
            };
            let Some(k) = key_by_name(name.trim()) else {
                problems.push(Problem {
                    id: 0,
                    line: line_no,
                    what: ProblemKind::Refused(Refused::UnknownKey),
                });
                continue;
            };
            let Some(v) = parse_value(value.trim(), k.kind) else {
                problems.push(Problem { id: k.id, line: line_no, what: ProblemKind::BadValue });
                continue;
            };
            if let Err(e) = cfg.set(k.id, v) {
                problems.push(Problem { id: k.id, line: line_no, what: ProblemKind::Refused(e) });
            }
        }
        (cfg, problems)
    }

    /// Mode thresholds in the units the mode machine uses.
    pub fn thresholds(&self) -> crate::mode::Thresholds {
        crate::mode::Thresholds {
            climb_cms: u32::from(self.climb_cms),
            launch_rise_cm: u32::from(self.launch_rise_m) * 100,
            sink_cms: u32::from(self.sink_cms),
            still_cms: u32::from(self.still_cms),
            landed_after_s: u32::from(self.landed_after_s),
            landed_below_cm: i32::from(self.landed_below_m) * 100,
            confirm: self.confirm,
        }
    }
}

/// Drop a `#` comment that is not inside a quoted string.
fn strip_comment(line: &str) -> &str {
    let mut quoted = false;
    for (i, c) in line.char_indices() {
        match c {
            '"' => quoted = !quoted,
            '#' if !quoted => return &line[..i],
            _ => {}
        }
    }
    line
}

fn parse_value(text: &str, kind: Kind) -> Option<Value> {
    match kind {
        Kind::Bool => match text {
            "true" => Some(Value::Bool(true)),
            "false" => Some(Value::Bool(false)),
            _ => None,
        },
        Kind::Callsign => {
            let inner = text.strip_prefix('"')?.strip_suffix('"')?;
            Callsign::new(inner).map(Value::Text)
        }
        _ => parse_int(text).map(Value::Int),
    }
}

/// Decimal or `0x` hex, with an optional sign and `_` separators.
fn parse_int(text: &str) -> Option<i64> {
    let (neg, body) = match text.strip_prefix('-') {
        Some(rest) => (true, rest),
        None => (false, text.strip_prefix('+').unwrap_or(text)),
    };
    let (radix, digits) = match body.strip_prefix("0x").or_else(|| body.strip_prefix("0X")) {
        Some(h) => (16, h),
        None => (10, body),
    };
    if digits.is_empty() {
        return None;
    }
    let mut v: i64 = 0;
    for c in digits.chars() {
        if c == '_' {
            continue;
        }
        let d = c.to_digit(radix)?;
        v = v.checked_mul(i64::from(radix))?.checked_add(i64::from(d))?;
    }
    Some(if neg { -v } else { v })
}

/// The cutdown key and its command counter, as the key store keeps them.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct KeyRecord {
    /// AES-128 key for the cutdown command's CMAC. Goes in over SWD only.
    pub key: [u8; 16],
    /// The highest command counter accepted; a command must exceed it.
    pub counter: u32,
}

/// The key store's payload layout version.
pub const KEY_VERSION: u16 = 1;

impl KeyRecord {
    pub const LEN: usize = 20;

    pub fn encode(&self) -> [u8; Self::LEN] {
        let mut out = [0u8; Self::LEN];
        out[..16].copy_from_slice(&self.key);
        out[16..].copy_from_slice(&self.counter.to_le_bytes());
        out
    }

    pub fn decode(bytes: &[u8]) -> Option<Self> {
        if bytes.len() != Self::LEN {
            return None;
        }
        let mut key = [0u8; 16];
        key.copy_from_slice(&bytes[..16]);
        Some(Self {
            key,
            counter: u32::from_le_bytes([bytes[16], bytes[17], bytes[18], bytes[19]]),
        })
    }
}

/// Write `CONFIG.example.toml`: every key with its doc and default.
pub fn write_example(out: &mut impl core::fmt::Write) -> core::fmt::Result {
    writeln!(out, "# Generated from boyant_proto::config by `mise run config-example`.")?;
    writeln!(out, "# Copy it to config.toml, edit the copy, and write it to a board with")?;
    writeln!(out, "# `mise run config-write`. A key left out keeps its default.")?;
    let d = Config::default();
    for k in KEYS {
        writeln!(out)?;
        let mut doc = k.doc;
        // Wrap the doc at about 76 columns on word boundaries.
        while !doc.is_empty() {
            let cut = if doc.len() <= 76 {
                doc.len()
            } else {
                doc[..76].rfind(' ').unwrap_or(76)
            };
            writeln!(out, "# {}", &doc[..cut])?;
            doc = doc[cut..].trim_start();
        }
        if k.kind != Kind::Callsign && k.kind != Kind::Bool {
            writeln!(out, "# Range {} to {}.", k.min, k.max)?;
        }
        match d.get(k.id) {
            Some(Value::Int(i)) => writeln!(out, "{} = {}", k.name, i)?,
            Some(Value::Bool(b)) => writeln!(out, "{} = {}", k.name, b)?,
            Some(Value::Text(c)) => writeln!(out, "{} = \"{}\"", k.name, c.as_str())?,
            None => {}
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::string::String;

    #[test]
    fn ids_and_names_are_unique_and_defaults_are_in_range() {
        for (i, a) in KEYS.iter().enumerate() {
            for b in &KEYS[i + 1..] {
                assert_ne!(a.id, b.id, "{} and {}", a.name, b.name);
                assert_ne!(a.name, b.name);
            }
            assert!(a.id != 0, "id 0 is reserved for framing problems");
            assert!(a.min <= a.max, "{}", a.name);
            let mut c = Config::default();
            let v = c.get(a.id).expect("every key reads");
            assert_eq!(c.set(a.id, v), Ok(()), "default of {} is out of range", a.name);
        }
    }

    #[test]
    fn the_binary_form_round_trips_and_fits() {
        let c = Config {
            callsign: Callsign::new("kf7abc").expect("valid"),
            cc1200_cal: 5_700_000,
            fence_lat_min_e7: -123_456_789,
            as3935_listen: true,
            ..Config::default()
        };
        let mut buf = [0u8; BINARY_MAX];
        let n = c.encode(&mut buf);
        assert!(n <= BINARY_MAX);
        let (back, problems) = Config::decode(&buf[..n]);
        assert!(problems.is_empty(), "{problems:?}");
        assert_eq!(back, c);
        assert_eq!(back.callsign.as_str(), "KF7ABC");
    }

    #[test]
    fn unknown_ids_are_skipped_and_missing_ones_keep_defaults() {
        let bytes = [200, 2, 0xAA, 0xBB, 21, 2, 0x2C, 0x01];
        let (c, problems) = Config::decode(&bytes);
        assert!(problems.is_empty());
        assert_eq!(c.wake_flight_s, 300);
        assert_eq!(c.wake_ground_s, Config::default().wake_ground_s);
    }

    #[test]
    fn bad_entries_are_reported_and_leave_the_default() {
        // wake_flight_s = 1 is below its minimum; a u16 given 4 bytes; then
        // an entry cut short.
        let bytes = [21, 2, 1, 0, 20, 4, 1, 0, 0, 0, 22, 2, 9];
        let (c, problems) = Config::decode(&bytes);
        assert_eq!(c, Config::default());
        assert_eq!(problems.count, 3);
        assert_eq!(
            problems.first[0],
            Some(Problem { id: 21, line: 0, what: ProblemKind::Refused(Refused::OutOfRange) })
        );
        assert_eq!(problems.first[1].map(|p| p.what), Some(ProblemKind::Framing));
        assert_eq!(problems.first[2].map(|p| p.what), Some(ProblemKind::Framing));
    }

    #[test]
    fn the_text_form_reads_what_a_person_writes() {
        let text = "\
            # flight 3\n\
            callsign = \"W1AW-11\"   # the club call\n\
            cc1200_power = 0x32\n\
            fence_enabled = true\n\
            fence_lon_min_e7 = -1_221_000_000\n\
            wake_flight_s=300\n";
        let (c, problems) = Config::parse(text);
        assert!(problems.is_empty(), "{problems:?}");
        assert_eq!(c.callsign.as_str(), "W1AW-11");
        assert_eq!(c.cc1200_power, 0x32);
        assert!(c.fence_enabled);
        assert_eq!(c.fence_lon_min_e7, -1_221_000_000);
        assert_eq!(c.wake_flight_s, 300);
    }

    #[test]
    fn text_problems_name_their_line() {
        let text = "nonsense\nno_such_key = 3\nlora_sf = 13\nmesh_enabled = maybe\ncallsign = \"#1\"";
        let (c, problems) = Config::parse(text);
        assert_eq!(c, Config::default());
        assert_eq!(problems.count, 5);
        let lines: std::vec::Vec<u16> = problems.first.iter().flatten().map(|p| p.line).collect();
        assert_eq!(lines, [1, 2, 3, 4]);
    }

    #[test]
    fn callsigns_are_checked() {
        assert!(Callsign::new("").is_some_and(|c| c.is_empty()));
        assert!(Callsign::new("TOOLONGXX").is_none());
        assert!(Callsign::new("AB CD").is_none());
        assert_eq!(Callsign::new("n0call").map(|c| c.bytes()), Some(*b"N0CALL\0\0"));
    }

    #[test]
    fn parse_int_handles_signs_hex_and_overflow() {
        assert_eq!(parse_int("-12"), Some(-12));
        assert_eq!(parse_int("+0x1F"), Some(31));
        assert_eq!(parse_int("1_000"), Some(1000));
        assert_eq!(parse_int("0x"), None);
        assert_eq!(parse_int("99999999999999999999"), None);
        assert_eq!(parse_int("12a"), None);
    }

    #[test]
    fn the_key_record_round_trips() {
        let k = KeyRecord { key: [7; 16], counter: 41 };
        assert_eq!(KeyRecord::decode(&k.encode()), Some(k));
        assert_eq!(KeyRecord::decode(&[0; 19]), None);
    }

    #[test]
    fn the_example_file_is_current() {
        let mut out = String::new();
        crate::config::write_example(&mut out).expect("writes");
        let committed = include_str!("../../CONFIG.example.toml");
        assert!(
            committed == out,
            "CONFIG.example.toml is stale: run `mise run config-example`"
        );
    }
}
