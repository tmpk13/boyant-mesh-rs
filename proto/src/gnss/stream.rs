//! The receiver's byte stream cut into NMEA lines and CASIC frames.
//!
//! The AT6558R prints NMEA text and CASIC binary frames on the same line,
//! whole messages one after another: a binary frame can follow the CR LF of
//! a sentence, or the `*hh` of one directly. [`Splitter`] is fed the bytes
//! as they come off the DMA ring, one at a time or a slice at a time, and
//! hands out each complete item whose checksum is good:
//!
//! - an NMEA line, from `$` through the two checksum digits, without the
//!   CR LF. NMEA 0183 caps a sentence at 82 characters, but receivers go
//!   past it (a GSV with a signal ID, a GSA with twelve satellites and a
//!   system ID, long TXT notices), so [`LINE_CAPACITY`] leaves room.
//! - a CASIC frame, from the 0xBA 0xCE sync through its 32-bit checksum
//!   (CASIC V4.2.0.3 section 2.2), with a payload of up to
//!   [`FRAME_PAYLOAD_CAPACITY`] bytes. Larger frames (the receiver's
//!   NAV-*INFO reports can reach 400 bytes) are skipped whole, by their
//!   length field, and counted.
//!
//! It never stalls on bad input: a line cut short by the start of the next
//! item is dropped and the new item read; bytes outside any item are
//! skipped until a `$` or 0xBA; a line that outgrows the buffer is dropped
//! up to its end. Each kind of loss has its counter in [`Stats`].
//!
//! A `$` inside a line ends it. If what came before was already a whole
//! sentence, `*hh` included, it is handed out as one: only its CR LF was
//! lost. The same holds for a 0xBA after a sentence.

use super::casic;
use super::nmea;

/// The longest line kept, from `$` to the last checksum digit.
pub const LINE_CAPACITY: usize = 128;
/// The largest CASIC payload kept; the frames the configuration needs are
/// at most 44 bytes (CFG-NAVX).
pub const FRAME_PAYLOAD_CAPACITY: usize = 256;

const BUFFER: usize = casic::OVERHEAD + FRAME_PAYLOAD_CAPACITY;

/// A complete item from the stream; it borrows the splitter's buffer until
/// the next byte is pushed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Item<'a> {
    /// An NMEA line with a good checksum, `$` through `*hh`.
    Nmea(&'a str),
    /// A CASIC frame with a good checksum.
    Casic(casic::Frame<'a>),
}

/// What a [`Splitter`] has seen and dropped.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Stats {
    /// NMEA lines handed out.
    pub lines: u32,
    /// Lines that ended with a wrong or missing checksum.
    pub bad_checksum: u32,
    /// Lines cut short: a `$`, a sync byte or a byte that is not printable
    /// text came before the line was whole.
    pub truncated: u32,
    /// Lines longer than [`LINE_CAPACITY`].
    pub overruns: u32,
    /// CASIC frames handed out.
    pub frames: u32,
    /// CASIC frames whose checksum did not match.
    pub frame_bad_checksum: u32,
    /// CASIC frames skipped as larger than [`FRAME_PAYLOAD_CAPACITY`].
    pub frames_skipped: u32,
    /// Bytes outside any line or frame, CR and LF between items not
    /// counted, and bytes of a sync that turned out not to start a frame.
    pub garbage: u32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
enum State {
    /// Between items, waiting for `$` or 0xBA.
    Idle,
    /// Inside a line; the buffer holds it.
    Line,
    /// Inside a line too long to keep, waiting for its end.
    Overrun,
    /// After 0xBA, expecting 0xCE.
    Sync,
    /// Reading length, class and id, up to buffer byte 6.
    Header,
    /// Reading payload and checksum, up to `end` bytes in the buffer.
    Body { end: u16 },
    /// Passing over the rest of a frame too large to keep.
    Skip { left: u16 },
}

/// What the previous push left to do before the next byte: the item it
/// returned borrowed the buffer, so the buffer could not be reset then.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
enum Carry {
    Nothing,
    /// Empty the buffer.
    Clear,
    /// A `$` ended the line handed out: start the next line with it.
    StartLine,
    /// A 0xBA ended the line handed out: start a frame with it.
    StartFrame,
}

/// Cuts the receiver's byte stream into lines and frames; see the module
/// documentation.
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Splitter {
    buf: [u8; BUFFER],
    len: usize,
    state: State,
    carry: Carry,
    stats: Stats,
}

impl Default for Splitter {
    fn default() -> Self {
        Self::new()
    }
}

impl Splitter {
    pub const fn new() -> Self {
        Splitter {
            buf: [0; BUFFER],
            len: 0,
            state: State::Idle,
            carry: Carry::Nothing,
            stats: Stats {
                lines: 0,
                bad_checksum: 0,
                truncated: 0,
                overruns: 0,
                frames: 0,
                frame_bad_checksum: 0,
                frames_skipped: 0,
                garbage: 0,
            },
        }
    }

    pub fn stats(&self) -> Stats {
        self.stats
    }

    /// Forgets any partial item, as after the UART was restarted. The
    /// counters are kept.
    pub fn reset(&mut self) {
        self.len = 0;
        self.state = State::Idle;
        self.carry = Carry::Nothing;
    }

    /// Feeds every byte of `bytes`, calling `each` with every item they
    /// complete.
    pub fn feed(&mut self, bytes: &[u8], mut each: impl FnMut(Item<'_>)) {
        for &byte in bytes {
            if let Some(item) = self.push(byte) {
                each(item);
            }
        }
    }

    /// Feeds one byte; returns the item it completed, if any.
    pub fn push(&mut self, byte: u8) -> Option<Item<'_>> {
        match core::mem::replace(&mut self.carry, Carry::Nothing) {
            Carry::Nothing => {}
            Carry::Clear => self.len = 0,
            Carry::StartLine => self.start_line(),
            Carry::StartFrame => {
                self.len = 0;
                self.state = State::Sync;
            }
        }
        match self.state {
            State::Idle => {
                self.idle(byte);
                None
            }
            State::Line => self.line(byte),
            State::Overrun => {
                match byte {
                    b'\r' | b'\n' => self.state = State::Idle,
                    b'$' => self.start_line(),
                    casic::SYNC1 => self.state = State::Sync,
                    _ => {}
                }
                None
            }
            State::Sync => {
                if byte == casic::SYNC2 {
                    self.buf[0] = casic::SYNC1;
                    self.buf[1] = casic::SYNC2;
                    self.len = 2;
                    self.state = State::Header;
                } else {
                    // The 0xBA started nothing; this byte may start
                    // something itself.
                    self.count_garbage(1);
                    self.state = State::Idle;
                    self.idle(byte);
                }
                None
            }
            State::Header => {
                self.store(byte);
                if self.len == casic::HEADER {
                    self.header();
                }
                None
            }
            State::Body { end } => {
                self.store(byte);
                if self.len < usize::from(end) {
                    return None;
                }
                self.state = State::Idle;
                self.carry = Carry::Clear;
                match casic::decode(&self.buf[..self.len]) {
                    Ok(frame) => {
                        self.stats.frames = self.stats.frames.saturating_add(1);
                        Some(Item::Casic(frame))
                    }
                    Err(_) => {
                        self.stats.frame_bad_checksum =
                            self.stats.frame_bad_checksum.saturating_add(1);
                        None
                    }
                }
            }
            State::Skip { left } => {
                self.state = if left <= 1 {
                    State::Idle
                } else {
                    State::Skip { left: left - 1 }
                };
                None
            }
        }
    }

    fn idle(&mut self, byte: u8) {
        match byte {
            b'$' => self.start_line(),
            casic::SYNC1 => self.state = State::Sync,
            b'\r' | b'\n' => {}
            _ => self.count_garbage(1),
        }
    }

    fn start_line(&mut self) {
        self.buf[0] = b'$';
        self.len = 1;
        self.state = State::Line;
    }

    fn store(&mut self, byte: u8) {
        if let Some(slot) = self.buf.get_mut(self.len) {
            *slot = byte;
            self.len += 1;
        }
    }

    fn line(&mut self, byte: u8) -> Option<Item<'_>> {
        match byte {
            b'\r' | b'\n' => {
                self.state = State::Idle;
                self.carry = Carry::Clear;
                if self.line_is_whole() {
                    return self.hand_out_line();
                }
                self.stats.bad_checksum = self.stats.bad_checksum.saturating_add(1);
                None
            }
            b'$' | casic::SYNC1 => {
                let next = if byte == b'$' {
                    Carry::StartLine
                } else {
                    Carry::StartFrame
                };
                if self.line_is_whole() {
                    self.state = State::Idle;
                    self.carry = next;
                    return self.hand_out_line();
                }
                self.stats.truncated = self.stats.truncated.saturating_add(1);
                if byte == b'$' {
                    self.start_line();
                } else {
                    self.len = 0;
                    self.state = State::Sync;
                }
                None
            }
            0x20..=0x7e => {
                if self.len >= LINE_CAPACITY {
                    self.stats.overruns = self.stats.overruns.saturating_add(1);
                    self.state = State::Overrun;
                } else {
                    self.store(byte);
                }
                None
            }
            _ => {
                self.stats.truncated = self.stats.truncated.saturating_add(1);
                self.count_garbage(1);
                self.state = State::Idle;
                None
            }
        }
    }

    /// Whether the buffer holds `$`, text, `*` and the right checksum.
    fn line_is_whole(&self) -> bool {
        let line = &self.buf[..self.len];
        let n = line.len();
        if n < 4 || line[n - 3] != b'*' {
            return false;
        }
        let digit = |b: u8| match b {
            b'0'..=b'9' => Some(b - b'0'),
            b'A'..=b'F' => Some(b - b'A' + 10),
            b'a'..=b'f' => Some(b - b'a' + 10),
            _ => None,
        };
        match (digit(line[n - 2]), digit(line[n - 1])) {
            (Some(hi), Some(lo)) => nmea::checksum(&line[1..n - 3]) == (hi << 4) | lo,
            _ => false,
        }
    }

    fn hand_out_line(&mut self) -> Option<Item<'_>> {
        // Only printable ASCII is ever stored in a line, so this is UTF-8.
        let text = core::str::from_utf8(&self.buf[..self.len]).ok()?;
        self.stats.lines = self.stats.lines.saturating_add(1);
        Some(Item::Nmea(text))
    }

    /// The header is in: check the length and decide to keep or skip.
    fn header(&mut self) {
        let payload = usize::from(u16::from_le_bytes([self.buf[2], self.buf[3]]));
        if payload % 4 != 0 || payload > casic::MAX_PAYLOAD {
            // Not a frame: a 0xBA 0xCE that happened to be in the data.
            self.count_garbage(casic::HEADER as u32);
            self.state = State::Idle;
            self.len = 0;
        } else if payload > FRAME_PAYLOAD_CAPACITY {
            self.stats.frames_skipped = self.stats.frames_skipped.saturating_add(1);
            self.state = State::Skip {
                left: (payload + casic::CHECKSUM) as u16,
            };
            self.len = 0;
        } else {
            self.state = State::Body {
                end: (casic::OVERHEAD + payload) as u16,
            };
        }
    }

    fn count_garbage(&mut self, bytes: u32) {
        self.stats.garbage = self.stats.garbage.saturating_add(bytes);
    }
}
