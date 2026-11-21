//! The receiver's CASIC binary protocol and its `$PCAS` text commands.
//!
//! A CASIC frame (CASIC V4.2.0.3 section 2.2) is
//!
//! | 0xBA 0xCE | length, u16 LE | class | id | payload | checksum, u32 LE |
//! |-|-|-|-|-|-|
//!
//! where the payload is a multiple of 4 bytes and below 2 KB, and the
//! checksum is the wrapping sum of the frame read as little-endian 32-bit
//! words from the length field on: `(id << 24) + (class << 16) + length`,
//! then each payload word. That is V4.2.0.3's formula (both English
//! translations, and V6.3.2 section 3.2); V3.6 printed it with class and id
//! swapped, against its own description of the words. The V4.2.0.3 form
//! reproduces every worked frame in the Quectel L76K GNSS Protocol
//! Specification V1.1 (section 3.2), every frame of two recorded AT6558R
//! captures (gpsd's `test/daemon/quectel-l76k-dual.log` and `-binary.log`,
//! 1040 frames each), and the CFG-NAVX frame an ATGM336H acknowledged in
//! Meshtastic's firmware PR 3610.
//!
//! The receiver answers every CFG message with ACK-ACK or ACK-NACK (class
//! 0x05) naming the class and id it answers, and a sender must not send a
//! second CFG message before that answer (CASIC V4.2.0.3 section 2.5). A
//! CFG message with an empty payload is a query: the receiver answers with
//! the message, filled in, and then the ACK (L76K section 3.2.2.1).
//!
//! The messages here, with where each is specified (CASIC V4.2.0.3 section
//! numbers; the L76K document gives worked frames for the first four):
//!
//! - CFG-PRT (0x06 0x00, 2.11.1): a UART's protocols, framing and baud.
//! - CFG-MSG (0x06 0x01, 2.11.2): how often a message is printed.
//! - CFG-RATE (0x06 0x04, 2.11.5): the navigation interval.
//! - ACK-NACK and ACK-ACK (0x05 0x00 and 0x05 0x01, 2.10).
//! - CFG-CFG (0x06 0x05, 2.11.6): save, load or clear the configuration.
//! - CFG-NAVX (0x06 0x07, 2.11.8): the navigation engine, the dynamic model
//!   among it.
//!
//! The `$PCAS` text commands (CASIC V4.2.0.3 section 1.6) do some of the
//! same jobs without an acknowledgment. Which route does what:
//!
//! | Job | Binary, acknowledged | Text, unacknowledged |
//! |-|-|-|
//! | sentences printed | CFG-MSG, one per command | `$PCAS03`, all at once |
//! | navigation rate | CFG-RATE, can be read back | `$PCAS02` |
//! | baud rate | CFG-PRT | `$PCAS01` |
//! | dynamic model | CFG-NAVX, can be read back | `$PCAS11`, only in V6.3.2 section 2.7.10 |
//! | save | CFG-CFG | `$PCAS00` |
//!
//! For the URANUS5 firmware the AT6558R runs, the binary route is the
//! documented one for the dynamic model, and the only one that can be
//! read back; [`super::config`] uses it throughout. `$PCAS11` appears in
//! no specification for that firmware; a balloon tracker sends it to an
//! ATGM336H (Tiny4FSK), with no way to see whether it took.

/// The first sync byte of a CASIC frame.
pub const SYNC1: u8 = 0xBA;
/// The second sync byte.
pub const SYNC2: u8 = 0xCE;
/// Sync, length, class and id.
pub const HEADER: usize = 6;
/// The trailing checksum.
pub const CHECKSUM: usize = 4;
/// Everything in a frame but the payload.
pub const OVERHEAD: usize = HEADER + CHECKSUM;
/// The largest payload a frame may carry ("<2k bytes", CASIC V4.2.0.3
/// section 2.2).
pub const MAX_PAYLOAD: usize = 2048;

/// Message classes.
pub const CLASS_NAV: u8 = 0x01;
pub const CLASS_ACK: u8 = 0x05;
pub const CLASS_CFG: u8 = 0x06;
/// The class CFG-MSG uses to name an NMEA sentence.
pub const CLASS_NMEA: u8 = 0x4E;

/// ACK class ids.
pub const ID_ACK_NACK: u8 = 0x00;
pub const ID_ACK_ACK: u8 = 0x01;
/// CFG class ids.
pub const ID_CFG_PRT: u8 = 0x00;
pub const ID_CFG_MSG: u8 = 0x01;
pub const ID_CFG_RATE: u8 = 0x04;
pub const ID_CFG_CFG: u8 = 0x05;
pub const ID_CFG_NAVX: u8 = 0x07;

/// One CASIC frame, its checksum checked.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Frame<'a> {
    pub class: u8,
    pub id: u8,
    pub payload: &'a [u8],
}

/// Why bytes are not a frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error {
    /// No 0xBA 0xCE at the start.
    Sync,
    /// The length field disagrees with the bytes, is not a multiple of 4,
    /// or is past [`MAX_PAYLOAD`].
    Length,
    Checksum,
}

/// The checksum of a frame with this class, id and payload. A payload
/// whose length is not a multiple of 4 (which no valid frame has) has its
/// last word padded with zeros.
pub fn checksum(class: u8, id: u8, payload: &[u8]) -> u32 {
    let mut sum = (u32::from(id) << 24)
        .wrapping_add(u32::from(class) << 16)
        .wrapping_add(payload.len() as u32 & 0xFFFF);
    for chunk in payload.chunks(4) {
        let mut word = [0u8; 4];
        word[..chunk.len()].copy_from_slice(chunk);
        sum = sum.wrapping_add(u32::from_le_bytes(word));
    }
    sum
}

/// Reads one whole frame, sync through checksum, and nothing more.
pub fn decode(bytes: &[u8]) -> Result<Frame<'_>, Error> {
    if !bytes.starts_with(&[SYNC1, SYNC2]) {
        return Err(Error::Sync);
    }
    if bytes.len() < OVERHEAD {
        return Err(Error::Length);
    }
    let length = usize::from(u16::from_le_bytes([bytes[2], bytes[3]]));
    if length % 4 != 0 || length > MAX_PAYLOAD || bytes.len() != OVERHEAD + length {
        return Err(Error::Length);
    }
    let (class, id) = (bytes[4], bytes[5]);
    let payload = &bytes[HEADER..HEADER + length];
    let end = HEADER + length;
    let sent = u32::from_le_bytes([bytes[end], bytes[end + 1], bytes[end + 2], bytes[end + 3]]);
    if checksum(class, id, payload) != sent {
        return Err(Error::Checksum);
    }
    Ok(Frame { class, id, payload })
}

/// A command for the receiver, binary or text, ready to write to the UART.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Command {
    bytes: [u8; Command::CAPACITY],
    len: u8,
}

impl Command {
    /// Room for the largest command here: CFG-NAVX, 54 bytes.
    pub const CAPACITY: usize = 64;

    pub fn as_bytes(&self) -> &[u8] {
        &self.bytes[..usize::from(self.len).min(Self::CAPACITY)]
    }

    /// A binary frame. Every caller passes a payload that fits; a longer
    /// one would be cut to fit, with the length field and checksum
    /// matching what was kept.
    fn frame(class: u8, id: u8, payload: &[u8]) -> Command {
        let payload = &payload[..payload.len().min(Self::CAPACITY - OVERHEAD)];
        let mut c = Command {
            bytes: [0; Self::CAPACITY],
            len: 0,
        };
        c.push_all(&[SYNC1, SYNC2]);
        c.push_all(&(payload.len() as u16).to_le_bytes());
        c.push_all(&[class, id]);
        c.push_all(payload);
        c.push_all(&checksum(class, id, payload).to_le_bytes());
        c
    }

    /// A `$PCAS` sentence: `$`, the text, `*`, its checksum, CR LF.
    fn text(body: &[u8]) -> Command {
        const HEX: &[u8; 16] = b"0123456789ABCDEF";
        let mut c = Command {
            bytes: [0; Self::CAPACITY],
            len: 0,
        };
        let sum = super::nmea::checksum(body);
        c.push(b'$');
        c.push_all(body);
        c.push_all(&[
            b'*',
            HEX[usize::from(sum >> 4)],
            HEX[usize::from(sum & 0xF)],
            b'\r',
            b'\n',
        ]);
        c
    }

    fn push(&mut self, byte: u8) {
        if let Some(slot) = self.bytes.get_mut(usize::from(self.len)) {
            *slot = byte;
            self.len += 1;
        }
    }

    fn push_all(&mut self, bytes: &[u8]) {
        for &b in bytes {
            self.push(b);
        }
    }
}

/// A short text being built, for the `$PCAS` bodies.
struct Text {
    bytes: [u8; Command::CAPACITY],
    len: usize,
}

impl Text {
    fn new(prefix: &[u8]) -> Text {
        let mut t = Text {
            bytes: [0; Command::CAPACITY],
            len: 0,
        };
        t.push_all(prefix);
        t
    }

    fn push_all(&mut self, bytes: &[u8]) {
        for &b in bytes {
            if let Some(slot) = self.bytes.get_mut(self.len) {
                *slot = b;
                self.len += 1;
            }
        }
    }

    fn push_number(&mut self, mut n: u32) {
        let mut digits = [0u8; 10];
        let mut count = 0;
        loop {
            digits[count] = b'0' + (n % 10) as u8;
            count += 1;
            n /= 10;
            if n == 0 || count == digits.len() {
                break;
            }
        }
        for i in (0..count).rev() {
            self.push_all(&[digits[i]]);
        }
    }

    fn command(&self) -> Command {
        Command::text(&self.bytes[..self.len])
    }
}

/// An NMEA sentence the receiver can be told to print, with its CFG-MSG id
/// in class 0x4E (CASIC V4.2.0.3 section 1.4). V6.3.2 renumbers ZDA to
/// 0x06 and ANT to 0x07; these are the ids of the URANUS5 firmware.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum NmeaMsg {
    Gga,
    Gll,
    Gsa,
    Gsv,
    Rmc,
    Vtg,
    Zda,
    /// The antenna status TXT (named TXT, with the same id, in V3.6).
    Ant,
}

impl NmeaMsg {
    /// In `$PCAS03` field order.
    pub const ALL: [NmeaMsg; 8] = [
        NmeaMsg::Gga,
        NmeaMsg::Gll,
        NmeaMsg::Gsa,
        NmeaMsg::Gsv,
        NmeaMsg::Rmc,
        NmeaMsg::Vtg,
        NmeaMsg::Zda,
        NmeaMsg::Ant,
    ];

    pub const fn id(self) -> u8 {
        match self {
            NmeaMsg::Gga => 0x00,
            NmeaMsg::Gll => 0x01,
            NmeaMsg::Gsa => 0x02,
            NmeaMsg::Gsv => 0x03,
            NmeaMsg::Rmc => 0x04,
            NmeaMsg::Vtg => 0x05,
            NmeaMsg::Zda => 0x08,
            NmeaMsg::Ant => 0x11,
        }
    }
}

/// How often each sentence is printed: 0 never, n once every n navigation
/// epochs, 9 at most (`$PCAS03` takes one digit; CFG-MSG documents 0 to 9).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct OutputRates {
    pub gga: u8,
    pub gll: u8,
    pub gsa: u8,
    pub gsv: u8,
    pub rmc: u8,
    pub vtg: u8,
    pub zda: u8,
    pub ant: u8,
}

impl OutputRates {
    /// What the fix accumulator reads, and nothing else: GGA, GSA and RMC
    /// every epoch, GSV every fifth, the antenna status every epoch. GLL,
    /// VTG and ZDA repeat what GGA and RMC carry. At 9600 baud a second
    /// carries 960 bytes, and recorded AT6558R output with 25 satellites in
    /// view takes 890 to 920 an epoch with every sentence on; this set
    /// takes about 330, and 790 in an epoch with GSV.
    pub const BALLOON: OutputRates = OutputRates {
        gga: 1,
        gll: 0,
        gsa: 1,
        gsv: 5,
        rmc: 1,
        vtg: 0,
        zda: 0,
        ant: 1,
    };

    pub const fn rate(&self, msg: NmeaMsg) -> u8 {
        match msg {
            NmeaMsg::Gga => self.gga,
            NmeaMsg::Gll => self.gll,
            NmeaMsg::Gsa => self.gsa,
            NmeaMsg::Gsv => self.gsv,
            NmeaMsg::Rmc => self.rmc,
            NmeaMsg::Vtg => self.vtg,
            NmeaMsg::Zda => self.zda,
            NmeaMsg::Ant => self.ant,
        }
    }
}

/// The navigation engine's dynamic model, CFG-NAVX's `dyModel` (CASIC
/// V4.2.0.3 section 2.11.8 remark 2; the same values in V3.6, in V6.3.2's
/// CFG-NAVMODE and its `$PCAS11`). The balloon uses [`Airborne1g`]: the
/// airborne models are the ones meant for flight, and a balloon never
/// pulls 1 g.
///
/// [`Airborne1g`]: DynamicModel::Airborne1g
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum DynamicModel {
    /// The receiver's default.
    Portable = 0,
    Stationary = 1,
    Pedestrian = 2,
    Automotive = 3,
    Sea = 4,
    /// Airborne, acceleration below 1 g.
    Airborne1g = 5,
    Airborne2g = 6,
    Airborne4g = 7,
}

impl DynamicModel {
    pub const fn as_u8(self) -> u8 {
        self as u8
    }

    pub const fn from_u8(v: u8) -> Option<DynamicModel> {
        Some(match v {
            0 => DynamicModel::Portable,
            1 => DynamicModel::Stationary,
            2 => DynamicModel::Pedestrian,
            3 => DynamicModel::Automotive,
            4 => DynamicModel::Sea,
            5 => DynamicModel::Airborne1g,
            6 => DynamicModel::Airborne2g,
            7 => DynamicModel::Airborne4g,
            _ => return None,
        })
    }
}

/// CFG-NAVX's 44-byte payload (CASIC V4.2.0.3 section 2.11.8, the same
/// layout in V3.6). A set applies only the fields whose bit is in `mask`;
/// the receiver's answer to a query fills them all. The seven IEEE 754
/// single-precision fields are kept as their bits, since nothing here does
/// floating point; 0 bits is 0.0.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct NavxConfig {
    pub mask: u32,
    /// [`DynamicModel`] as its number.
    pub dynamic_model: u8,
    /// 1 2D only, 2 3D only, 3 automatic.
    pub fix_mode: u8,
    pub min_svs: u8,
    pub max_svs: u8,
    /// dB-Hz.
    pub min_cn0: u8,
    /// Byte 9, reserved.
    pub reserved: u8,
    /// 1: the first fix must be 3D.
    pub init_fix_3d: u8,
    /// Degrees.
    pub min_elevation_deg: i8,
    /// Seconds of dead reckoning without satellites.
    pub dr_limit_s: u8,
    /// Systems used: bit 0 GPS, bit 1 BeiDou, bit 2 GLONASS.
    pub nav_system: u8,
    /// GPS week rollover count.
    pub wn_rollover: u16,
    /// The fixed altitude for 2D fixes (m) and its variance (m^2).
    pub fixed_alt_bits: u32,
    pub fixed_alt_var_bits: u32,
    /// The position and time DOP limits.
    pub pdop_max_bits: u32,
    pub tdop_max_bits: u32,
    /// The position (m^2) and time accuracy limits.
    pub pacc_max_bits: u32,
    pub tacc_max_bits: u32,
    /// The static hold threshold, m/s.
    pub static_hold_bits: u32,
}

impl NavxConfig {
    pub const LEN: usize = 44;

    /// `mask` bits: which fields a set applies.
    pub const APPLY_DYNAMIC_MODEL: u32 = 1 << 0;
    pub const APPLY_FIX_MODE: u32 = 1 << 1;
    pub const APPLY_SV_COUNTS: u32 = 1 << 2;
    pub const APPLY_MIN_CN0: u32 = 1 << 3;
    pub const APPLY_INIT_FIX_3D: u32 = 1 << 5;
    pub const APPLY_MIN_ELEVATION: u32 = 1 << 6;
    pub const APPLY_DR_LIMIT: u32 = 1 << 7;
    pub const APPLY_NAV_SYSTEM: u32 = 1 << 8;
    pub const APPLY_WN_ROLLOVER: u32 = 1 << 9;
    pub const APPLY_FIXED_ALT: u32 = 1 << 10;
    pub const APPLY_PDOP: u32 = 1 << 11;
    pub const APPLY_TDOP: u32 = 1 << 12;
    pub const APPLY_STATIC_HOLD: u32 = 1 << 13;

    /// A set that changes the dynamic model and nothing else.
    pub const fn dynamic_model_only(model: DynamicModel) -> NavxConfig {
        NavxConfig {
            mask: Self::APPLY_DYNAMIC_MODEL,
            dynamic_model: model.as_u8(),
            fix_mode: 0,
            min_svs: 0,
            max_svs: 0,
            min_cn0: 0,
            reserved: 0,
            init_fix_3d: 0,
            min_elevation_deg: 0,
            dr_limit_s: 0,
            nav_system: 0,
            wn_rollover: 0,
            fixed_alt_bits: 0,
            fixed_alt_var_bits: 0,
            pdop_max_bits: 0,
            tdop_max_bits: 0,
            pacc_max_bits: 0,
            tacc_max_bits: 0,
            static_hold_bits: 0,
        }
    }

    /// The receiver's answer to [`cfg_navx_query`]: a CFG-NAVX frame with
    /// the full payload.
    pub fn parse(frame: &Frame) -> Option<NavxConfig> {
        if (frame.class, frame.id) != (CLASS_CFG, ID_CFG_NAVX) {
            return None;
        }
        Self::from_payload(frame.payload)
    }

    pub fn from_payload(p: &[u8]) -> Option<NavxConfig> {
        if p.len() != Self::LEN {
            return None;
        }
        let u32_at = |i: usize| u32::from_le_bytes([p[i], p[i + 1], p[i + 2], p[i + 3]]);
        Some(NavxConfig {
            mask: u32_at(0),
            dynamic_model: p[4],
            fix_mode: p[5],
            min_svs: p[6],
            max_svs: p[7],
            min_cn0: p[8],
            reserved: p[9],
            init_fix_3d: p[10],
            min_elevation_deg: p[11] as i8,
            dr_limit_s: p[12],
            nav_system: p[13],
            wn_rollover: u16::from_le_bytes([p[14], p[15]]),
            fixed_alt_bits: u32_at(16),
            fixed_alt_var_bits: u32_at(20),
            pdop_max_bits: u32_at(24),
            tdop_max_bits: u32_at(28),
            pacc_max_bits: u32_at(32),
            tacc_max_bits: u32_at(36),
            static_hold_bits: u32_at(40),
        })
    }

    pub fn to_payload(&self) -> [u8; Self::LEN] {
        let mut p = [0u8; Self::LEN];
        p[0..4].copy_from_slice(&self.mask.to_le_bytes());
        p[4] = self.dynamic_model;
        p[5] = self.fix_mode;
        p[6] = self.min_svs;
        p[7] = self.max_svs;
        p[8] = self.min_cn0;
        p[9] = self.reserved;
        p[10] = self.init_fix_3d;
        p[11] = self.min_elevation_deg as u8;
        p[12] = self.dr_limit_s;
        p[13] = self.nav_system;
        p[14..16].copy_from_slice(&self.wn_rollover.to_le_bytes());
        let floats = [
            self.fixed_alt_bits,
            self.fixed_alt_var_bits,
            self.pdop_max_bits,
            self.tdop_max_bits,
            self.pacc_max_bits,
            self.tacc_max_bits,
            self.static_hold_bits,
        ];
        for (i, bits) in floats.iter().enumerate() {
            let at = 16 + 4 * i;
            p[at..at + 4].copy_from_slice(&bits.to_le_bytes());
        }
        p
    }

    /// The model as a [`DynamicModel`], `None` for a number the
    /// specification does not list.
    pub const fn model(&self) -> Option<DynamicModel> {
        DynamicModel::from_u8(self.dynamic_model)
    }
}

/// CFG-PRT's 8-byte payload (CASIC V4.2.0.3 section 2.11.1).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct PortConfig {
    /// 0 UART0, 1 UART1, 0xFF the UART this command arrives on.
    pub port: u8,
    /// Bits: [`PortConfig::BINARY_IN`] and the like.
    pub protocols: u8,
    /// Framing bits: [`PortConfig::MODE_8N1`].
    pub mode: u16,
    pub baud: u32,
}

impl PortConfig {
    pub const LEN: usize = 8;
    pub const THIS_PORT: u8 = 0xFF;
    pub const BINARY_IN: u8 = 1 << 0;
    pub const TEXT_IN: u8 = 1 << 1;
    pub const BINARY_OUT: u8 = 1 << 4;
    pub const TEXT_OUT: u8 = 1 << 5;
    /// 8 data bits (bits 7:6 = 11), no parity (11:9 = 10x), 1 stop bit
    /// (13:12 = 00): 0x08C0, as in the L76K's worked frame.
    pub const MODE_8N1: u16 = 0x08C0;

    pub fn parse(frame: &Frame) -> Option<PortConfig> {
        let p = frame.payload;
        if (frame.class, frame.id) != (CLASS_CFG, ID_CFG_PRT) || p.len() != Self::LEN {
            return None;
        }
        Some(PortConfig {
            port: p[0],
            protocols: p[1],
            mode: u16::from_le_bytes([p[2], p[3]]),
            baud: u32::from_le_bytes([p[4], p[5], p[6], p[7]]),
        })
    }

    pub fn to_payload(&self) -> [u8; Self::LEN] {
        let mut p = [0u8; Self::LEN];
        p[0] = self.port;
        p[1] = self.protocols;
        p[2..4].copy_from_slice(&self.mode.to_le_bytes());
        p[4..8].copy_from_slice(&self.baud.to_le_bytes());
        p
    }
}

/// ACK-ACK or ACK-NACK: the receiver's answer to a CFG message (CASIC
/// V4.2.0.3 section 2.10; payload class, id, two reserved bytes).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Ack {
    /// The class and id of the message answered.
    pub class: u8,
    pub id: u8,
    /// ACK-ACK: received and applied. ACK-NACK: "not received correctly".
    pub accepted: bool,
}

impl Ack {
    pub fn parse(frame: &Frame) -> Option<Ack> {
        if frame.class != CLASS_ACK || frame.payload.len() < 2 {
            return None;
        }
        let accepted = match frame.id {
            ID_ACK_ACK => true,
            ID_ACK_NACK => false,
            _ => return None,
        };
        Some(Ack {
            class: frame.payload[0],
            id: frame.payload[1],
            accepted,
        })
    }
}

/// What CFG-CFG does with the configuration it selects (CASIC V4.2.0.3
/// section 2.11.6 remark 2).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum CfgAction {
    /// Clear the saved configuration.
    Clear = 0,
    /// Save the running configuration.
    Save = 1,
    /// Load the saved configuration.
    Load = 2,
}

/// CFG-CFG mask bits (CASIC V4.2.0.3 section 2.11.6 remark 1). The
/// specification lists CFG-RATE and CFG-TMODE under the navigation bit and
/// does not say which bit covers CFG-NAVX; [`CFG_ALL`] sets every listed
/// bit.
pub const CFG_PORTS: u16 = 1 << 0;
pub const CFG_MESSAGES: u16 = 1 << 1;
pub const CFG_INF: u16 = 1 << 2;
pub const CFG_NAVIGATION: u16 = 1 << 3;
pub const CFG_TIME_PULSE: u16 = 1 << 4;
pub const CFG_GROUP_DELAY: u16 = 1 << 5;
pub const CFG_ALL: u16 = 0x3F;

/// CFG-PRT set: a UART's protocols, framing and baud. The answer may come
/// at the new baud; the specification does not say.
pub fn cfg_prt(port: &PortConfig) -> Command {
    Command::frame(CLASS_CFG, ID_CFG_PRT, &port.to_payload())
}

/// CFG-PRT query: the receiver answers with a CFG-PRT frame per UART.
pub fn cfg_prt_query() -> Command {
    Command::frame(CLASS_CFG, ID_CFG_PRT, &[])
}

/// CFG-MSG: print `msg` every `rate` epochs (0 never; 0xFFFF once, now).
pub fn cfg_msg(msg: NmeaMsg, rate: u16) -> Command {
    let r = rate.to_le_bytes();
    Command::frame(CLASS_CFG, ID_CFG_MSG, &[CLASS_NMEA, msg.id(), r[0], r[1]])
}

/// CFG-RATE: the interval between navigation solutions. The L76K lists
/// 200, 500 and 1000 ms; the AT6558R's data sheet gives 5 Hz as its
/// fastest.
pub fn cfg_rate(interval_ms: u16) -> Command {
    let i = interval_ms.to_le_bytes();
    Command::frame(CLASS_CFG, ID_CFG_RATE, &[i[0], i[1], 0, 0])
}

/// CFG-RATE query.
pub fn cfg_rate_query() -> Command {
    Command::frame(CLASS_CFG, ID_CFG_RATE, &[])
}

/// CFG-CFG: save, load or clear the configuration groups in `mask`.
pub fn cfg_cfg(mask: u16, action: CfgAction) -> Command {
    let m = mask.to_le_bytes();
    Command::frame(CLASS_CFG, ID_CFG_CFG, &[m[0], m[1], action as u8, 0])
}

/// CFG-NAVX set.
pub fn cfg_navx(config: &NavxConfig) -> Command {
    Command::frame(CLASS_CFG, ID_CFG_NAVX, &config.to_payload())
}

/// CFG-NAVX query: the receiver answers with its full CFG-NAVX payload,
/// which [`NavxConfig::parse`] reads.
pub fn cfg_navx_query() -> Command {
    Command::frame(CLASS_CFG, ID_CFG_NAVX, &[])
}

/// `$PCAS00`: save the configuration to flash (CASIC V4.2.0.3 section
/// 1.6.1).
pub fn pcas00_save() -> Command {
    Text::new(b"PCAS00").command()
}

/// `$PCAS01`: the UART's baud (section 1.6.2). `None` for a rate the
/// command has no code for; 4800 to 115200 in V4.2.0.3 (V6.3.2 adds
/// 230400 and 460800, not offered here).
pub fn pcas01_baud(baud: u32) -> Option<Command> {
    let code = match baud {
        4800 => 0,
        9600 => 1,
        19200 => 2,
        38400 => 3,
        57600 => 4,
        115200 => 5,
        _ => return None,
    };
    let mut t = Text::new(b"PCAS01,");
    t.push_number(code);
    Some(t.command())
}

/// `$PCAS02`: the navigation interval in ms (section 1.6.3: 1000, 500, 250,
/// 200 or 100).
pub fn pcas02_interval(interval_ms: u16) -> Command {
    let mut t = Text::new(b"PCAS02,");
    t.push_number(u32::from(interval_ms));
    t.command()
}

/// `$PCAS03`: every sentence's rate at once, in the eight fields V3.6 and
/// V4.2.0.3 share (GGA GLL GSA GSV RMC VTG ZDA ANT; V4.2.0.3 appends more,
/// and an absent field keeps its setting). `None` if a rate is over 9.
pub fn pcas03_outputs(rates: &OutputRates) -> Option<Command> {
    let mut t = Text::new(b"PCAS03");
    for msg in NmeaMsg::ALL {
        let rate = rates.rate(msg);
        if rate > 9 {
            return None;
        }
        t.push_all(b",");
        t.push_number(u32::from(rate));
    }
    Some(t.command())
}

/// `$PCAS04`: the systems used (section 1.6.5): bit 0 GPS, bit 1 BeiDou,
/// bit 2 GLONASS, 1 to 7. `None` otherwise.
pub fn pcas04_systems(mask: u8) -> Option<Command> {
    if !(1..=7).contains(&mask) {
        return None;
    }
    let mut t = Text::new(b"PCAS04,");
    t.push_number(u32::from(mask));
    Some(t.command())
}

/// How `$PCAS10` restarts the receiver (section 1.6.8).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum Restart {
    /// Keep everything.
    Hot = 0,
    /// Clear the ephemerides.
    Warm = 1,
    /// Clear everything but the configuration.
    Cold = 2,
    /// Clear everything, configuration included.
    Factory = 3,
}

/// `$PCAS10`: restart the receiver.
pub fn pcas10_restart(kind: Restart) -> Command {
    let mut t = Text::new(b"PCAS10,");
    t.push_number(kind as u32);
    t.command()
}

/// `$PCAS11`: the dynamic model, unacknowledged. Specified only in V6.3.2
/// (section 2.7.10, the same numbers as CFG-NAVX); unverified on the
/// AT6558R's URANUS5 firmware.
pub fn pcas11_dynamic_model(model: DynamicModel) -> Command {
    let mut t = Text::new(b"PCAS11,");
    t.push_number(u32::from(model.as_u8()));
    t.command()
}
