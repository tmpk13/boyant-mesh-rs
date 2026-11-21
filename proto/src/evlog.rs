//! The event log: what the board writes down about itself, in its own
//! flash, so a reset is not the end of the story.
//!
//! A board in the air has no console attached. What it keeps is one fixed
//! record per thing worth knowing - why it booted, what it panicked on,
//! which task stalled and in what phase, a peripheral that stopped
//! answering, a mode change, a cutdown - in a ring of pages that
//! `mise run log` reads back over SWD.
//!
//! ```text
//! offset  size  field
//! 0       2     magic "EL"
//! 2       1     kind
//! 3       1     length of the text
//! 4       4     sequence number, one up per record across every boot
//! 8       4     uptime when written, seconds
//! 12      2     boot number, one up per boot
//! 14      2     code, meaning set by the kind
//! 16      16    four 32-bit arguments, meaning set by the kind
//! 32      28    text, zero-padded
//! 60      4     crc32 of the 60 bytes before it
//! ```
//!
//! The ring ([`Ring`]) is append-only in erased flash: a record is one
//! program of its slot (eight double words), never a read-modify-write of
//! the page around it, and a page is erased once, as the ring enters it,
//! which takes the oldest records with it. The head is found at boot by the
//! highest sequence number. A slot that is not blank when the ring reaches
//! it - a program that was interrupted - is skipped rather than written
//! over: flash bits only clear, and a double word programmed twice fails
//! its ECC. Reading such a double word raises an NMI on the STM32WL; the
//! firmware's reader turns that into [`Slot::Junk`] (notes/reliability.md, Flash ECC).

use crate::crc::crc32;
use crate::flashmap::{DOUBLE_WORD, LOG_LEN, PAGE_LEN};

/// One record in flash: eight double words.
pub const RECORD_LEN: usize = 64;
const HEADER_LEN: usize = 32;
const CRC_LEN: usize = 4;
/// Longest text a record carries.
pub const TEXT_MAX: usize = RECORD_LEN - HEADER_LEN - CRC_LEN;

/// Marks a slot as a record ("EL"). Erased flash reads 0xFFFF there.
pub const MAGIC: u16 = u16::from_le_bytes(*b"EL");

const _: () = assert!(RECORD_LEN.is_multiple_of(DOUBLE_WORD));
const _: () = assert!((PAGE_LEN as usize).is_multiple_of(RECORD_LEN));

/// What a record is about. The code and arguments of each kind are listed
/// with it; `tools` prints them by these names.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum Kind {
    /// A boot. Code: the reset cause (`reset::Cause`). Args: the crumb's
    /// reason, its boots, the mode resumed, RCC_CSR as read.
    Boot = 1,
    /// A panic, written at the boot after it from the crumb. Code: 0.
    /// Args: the line. Text: the end of the file path.
    Panic = 2,
    /// A task past its bound. Code: task. Args: phase, seconds overdue.
    Stall = 3,
    /// The watchdog's warning stage fired: the monitor itself stopped.
    /// Code: the oldest task. Args: its phase, deciseconds late.
    Warning = 4,
    /// A peripheral fault: a bound that expired, a check that failed. Code:
    /// `health::Fault`. Args: the running count, a detail.
    Fault = 5,
    /// A mode change. Code: the new mode. Args: the old mode, the
    /// `mode::Why`, altitude in meters.
    Mode = 6,
    /// The cutdown. Code: `cutdown::Event`. Args: the command counter, the
    /// attempt number, the rule.
    Cutdown = 7,
    /// A config written or adopted. Code: 0 adopted at boot, 1 written.
    /// Args: the store sequence number.
    Config = 8,
    /// The option bytes differ from the expected set. Args: FLASH_OPTR as
    /// read, the expected value, the mask of differing bits.
    OptionBytes = 9,
    /// The supply: a shedding level entered. Code: the level. Args: mV.
    Power = 10,
    /// Anything else worth a line.
    Note = 11,
}

impl Kind {
    pub const ALL: [Kind; 11] = [
        Kind::Boot,
        Kind::Panic,
        Kind::Stall,
        Kind::Warning,
        Kind::Fault,
        Kind::Mode,
        Kind::Cutdown,
        Kind::Config,
        Kind::OptionBytes,
        Kind::Power,
        Kind::Note,
    ];

    pub const fn as_str(self) -> &'static str {
        match self {
            Kind::Boot => "boot",
            Kind::Panic => "panic",
            Kind::Stall => "stall",
            Kind::Warning => "warning",
            Kind::Fault => "fault",
            Kind::Mode => "mode",
            Kind::Cutdown => "cutdown",
            Kind::Config => "config",
            Kind::OptionBytes => "option bytes",
            Kind::Power => "power",
            Kind::Note => "note",
        }
    }

    pub const fn as_wire(self) -> u8 {
        self as u8
    }

    pub const fn from_wire(v: u8) -> Option<Self> {
        Some(match v {
            1 => Kind::Boot,
            2 => Kind::Panic,
            3 => Kind::Stall,
            4 => Kind::Warning,
            5 => Kind::Fault,
            6 => Kind::Mode,
            7 => Kind::Cutdown,
            8 => Kind::Config,
            9 => Kind::OptionBytes,
            10 => Kind::Power,
            11 => Kind::Note,
            _ => return None,
        })
    }
}

/// An event as the firmware queues it, before the monitor stamps it with
/// a sequence number and writes it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Event {
    pub kind: Kind,
    pub code: u16,
    pub args: [u32; 4],
    text: [u8; TEXT_MAX],
    len: u8,
}

impl Event {
    pub const fn new(kind: Kind, code: u16, args: [u32; 4]) -> Self {
        Self {
            kind,
            code,
            args,
            text: [0; TEXT_MAX],
            len: 0,
        }
    }

    /// The event with `text`, cut to [`TEXT_MAX`] bytes; bytes outside
    /// printable ASCII become '?', so what is stored is always readable.
    pub fn with_text(mut self, text: &str) -> Self {
        let bytes = text.as_bytes();
        let n = bytes.len().min(TEXT_MAX);
        for (dst, &src) in self.text.iter_mut().zip(&bytes[..n]) {
            *dst = if src == b' ' || src.is_ascii_graphic() { src } else { b'?' };
        }
        self.len = n as u8;
        self
    }

    pub fn text(&self) -> &str {
        core::str::from_utf8(&self.text[..usize::from(self.len)]).unwrap_or("")
    }
}

/// One record: an event with its place in the history.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Record {
    pub event: Event,
    pub seq: u32,
    pub uptime_s: u32,
    pub boot: u16,
}

impl Record {
    pub fn encode(&self) -> [u8; RECORD_LEN] {
        let e = &self.event;
        let mut out = [0u8; RECORD_LEN];
        out[0..2].copy_from_slice(&MAGIC.to_le_bytes());
        out[2] = e.kind.as_wire();
        out[3] = e.len;
        out[4..8].copy_from_slice(&self.seq.to_le_bytes());
        out[8..12].copy_from_slice(&self.uptime_s.to_le_bytes());
        out[12..14].copy_from_slice(&self.boot.to_le_bytes());
        out[14..16].copy_from_slice(&e.code.to_le_bytes());
        for (i, a) in e.args.iter().enumerate() {
            out[16 + i * 4..20 + i * 4].copy_from_slice(&a.to_le_bytes());
        }
        out[HEADER_LEN..HEADER_LEN + TEXT_MAX].copy_from_slice(&e.text);
        let crc = crc32(&out[..RECORD_LEN - CRC_LEN]);
        out[RECORD_LEN - CRC_LEN..].copy_from_slice(&crc.to_le_bytes());
        out
    }

    /// Read a record back. `None` for erased flash, another program's bytes,
    /// a torn write, or a kind this build does not know.
    pub fn decode(bytes: &[u8]) -> Option<Self> {
        let bytes = bytes.get(..RECORD_LEN)?;
        let u16_at = |i: usize| u16::from_le_bytes([bytes[i], bytes[i + 1]]);
        let u32_at =
            |i: usize| u32::from_le_bytes([bytes[i], bytes[i + 1], bytes[i + 2], bytes[i + 3]]);
        if u16_at(0) != MAGIC || u32_at(RECORD_LEN - CRC_LEN) != crc32(&bytes[..RECORD_LEN - CRC_LEN])
        {
            return None;
        }
        let kind = Kind::from_wire(bytes[2])?;
        let len = bytes[3];
        if usize::from(len) > TEXT_MAX {
            return None;
        }
        let mut text = [0u8; TEXT_MAX];
        text.copy_from_slice(&bytes[HEADER_LEN..HEADER_LEN + TEXT_MAX]);
        Some(Self {
            event: Event {
                kind,
                code: u16_at(14),
                args: [u32_at(16), u32_at(20), u32_at(24), u32_at(28)],
                text,
                len,
            },
            seq: u32_at(4),
            uptime_s: u32_at(8),
            boot: u16_at(12),
        })
    }

    /// What a slot holds, for the ring's scan.
    pub fn probe(bytes: &[u8]) -> Slot {
        if bytes.iter().all(|&b| b == 0xFF) {
            return Slot::Blank;
        }
        match Self::decode(bytes) {
            Some(r) => Slot::Record {
                seq: r.seq,
                boot: r.boot,
            },
            None => Slot::Junk,
        }
    }
}

/// What a slot in the ring holds.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Slot {
    /// Erased: ready to be written.
    Blank,
    /// Not blank and not a record: an interrupted write, a double word whose
    /// ECC failed, or bytes from something else. Never written over.
    Junk,
    Record { seq: u32, boot: u16 },
}

/// Where the ring stands, found at boot.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Head {
    /// The slot the next record goes in, or the slot whose page is erased
    /// first when it starts a page.
    pub slot: usize,
    pub next_seq: u32,
    /// This boot's number: one past the newest record's.
    pub boot: u16,
    /// Records found.
    pub count: usize,
}

/// What the writer does to append one record.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Append {
    /// Erase this page first.
    pub erase_page: Option<usize>,
    /// Then program the record here.
    pub slot: usize,
}

/// The ring's geometry.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct Ring {
    pub slots: usize,
    pub per_page: usize,
}

impl Ring {
    /// The ring in the log pages.
    pub const LOG: Ring = Ring::new(LOG_LEN as usize, PAGE_LEN as usize);

    /// A ring over `region_len` bytes of pages of `page_len` bytes.
    pub const fn new(region_len: usize, page_len: usize) -> Self {
        let per_page = page_len / RECORD_LEN;
        Self {
            slots: region_len / page_len * per_page,
            per_page,
        }
    }

    /// Byte offset of `slot` from the start of the region.
    pub const fn offset(&self, slot: usize) -> u32 {
        (slot * RECORD_LEN) as u32
    }

    pub const fn page_of(&self, slot: usize) -> usize {
        slot / self.per_page
    }

    /// Whether `slot` starts a page, which the writer erases before it.
    pub const fn starts_page(&self, slot: usize) -> bool {
        slot.is_multiple_of(self.per_page)
    }

    const fn next(&self, slot: usize) -> usize {
        (slot + 1) % self.slots
    }

    /// Find the head from what each slot holds. Every slot is probed once
    /// for the newest record; then the slots after it are probed until a
    /// blank one or a page start.
    pub fn locate(&self, mut probe: impl FnMut(usize) -> Slot) -> Head {
        let mut newest: Option<(usize, u32, u16)> = None;
        let mut count = 0usize;
        for slot in 0..self.slots {
            if let Slot::Record { seq, boot } = probe(slot) {
                count += 1;
                if newest.is_none_or(|(_, s, _)| seq > s) {
                    newest = Some((slot, seq, boot));
                }
            }
        }
        let Some((slot, seq, boot)) = newest else {
            return Head {
                slot: 0,
                next_seq: 1,
                boot: 1,
                count: 0,
            };
        };
        let mut head = self.next(slot);
        while !self.starts_page(head) && probe(head) != Slot::Blank {
            head = self.next(head);
        }
        Head {
            slot: head,
            next_seq: seq.wrapping_add(1).max(1),
            boot: boot.wrapping_add(1).max(1),
            count,
        }
    }

    /// Plan one append at `head`. A page start is erased first; a slot that
    /// is not blank is skipped, up to the next page start. `probe` is asked
    /// only about slots inside the current page.
    pub fn plan(&self, head: &Head, mut probe: impl FnMut(usize) -> Slot) -> Append {
        let mut slot = head.slot % self.slots;
        loop {
            if self.starts_page(slot) {
                return Append {
                    erase_page: Some(self.page_of(slot)),
                    slot,
                };
            }
            if probe(slot) == Slot::Blank {
                return Append {
                    erase_page: None,
                    slot,
                };
            }
            // Bounded: at most per_page - 1 steps reach a page start.
            slot = self.next(slot);
        }
    }

    /// The head after `append` was carried out.
    pub const fn advance(&self, head: &Head, append: &Append) -> Head {
        Head {
            slot: self.next(append.slot),
            next_seq: head.next_seq.wrapping_add(1),
            boot: head.boot,
            count: head.count + 1,
        }
    }

    /// The `i`-th newest slot before `head` (0 is the newest), for reading
    /// the tail back. Slots may be blank or junk; the reader skips them.
    pub const fn newest(&self, head: usize, i: usize) -> Option<usize> {
        if i >= self.slots {
            return None;
        }
        Some((head + self.slots - 1 - i % self.slots) % self.slots)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::vec;
    use std::vec::Vec;

    fn rec(seq: u32, text: &str) -> Record {
        Record {
            event: Event::new(Kind::Note, 3, [1, 2, 3, 4]).with_text(text),
            seq,
            uptime_s: 42,
            boot: 7,
        }
    }

    #[test]
    fn a_record_round_trips() {
        let r = rec(9, "panicked: boom");
        let bytes = r.encode();
        assert_eq!(Record::decode(&bytes), Some(r));
        assert_eq!(Record::probe(&bytes), Slot::Record { seq: 9, boot: 7 });
        assert_eq!(r.event.text(), "panicked: boom");
    }

    #[test]
    fn text_is_cut_and_cleaned() {
        let r = rec(1, &"ab".repeat(40));
        assert_eq!(r.event.text().len(), TEXT_MAX);
        let r = rec(1, "tab\there \u{e9}");
        assert_eq!(r.event.text(), "tab?here ??");
    }

    #[test]
    fn blank_torn_and_foreign_slots_do_not_decode() {
        let blank = [0xFFu8; RECORD_LEN];
        assert_eq!(Record::probe(&blank), Slot::Blank);
        let mut torn = rec(5, "x").encode();
        // The last double word never got programmed.
        torn[56..].fill(0xFF);
        assert_eq!(Record::probe(&torn), Slot::Junk);
        let mut foreign = rec(5, "x").encode();
        foreign[2] = 0x7F;
        assert_eq!(Record::decode(&foreign), None);
        assert_eq!(Record::decode(&foreign[..RECORD_LEN - 1]), None);
    }

    #[test]
    fn every_kind_round_trips_the_wire() {
        for k in Kind::ALL {
            assert_eq!(Kind::from_wire(k.as_wire()), Some(k));
        }
        assert_eq!(Kind::from_wire(0), None);
    }

    #[test]
    fn the_log_ring_is_sized_from_the_flash_map() {
        assert_eq!(Ring::LOG.per_page, 32);
        assert_eq!(Ring::LOG.slots, 512);
        assert_eq!(Ring::LOG.offset(33), 33 * 64);
        assert!(Ring::LOG.starts_page(32));
        assert!(!Ring::LOG.starts_page(33));
    }

    /// A small ring in memory: seq per slot, `None` blank, junk listed.
    struct Mem {
        ring: Ring,
        slots: Vec<Slot>,
    }

    impl Mem {
        fn new(pages: usize, per_page: usize) -> Self {
            Self {
                ring: Ring {
                    slots: pages * per_page,
                    per_page,
                },
                slots: vec![Slot::Blank; pages * per_page],
            }
        }

        fn head(&self) -> Head {
            self.ring.locate(|s| self.slots[s])
        }

        fn append(&mut self, head: &Head) -> Head {
            let a = self.ring.plan(head, |s| self.slots[s]);
            if let Some(p) = a.erase_page {
                for s in p * self.ring.per_page..(p + 1) * self.ring.per_page {
                    self.slots[s] = Slot::Blank;
                }
            }
            assert_eq!(self.slots[a.slot], Slot::Blank);
            self.slots[a.slot] = Slot::Record {
                seq: head.next_seq,
                boot: head.boot,
            };
            self.ring.advance(head, &a)
        }
    }

    #[test]
    fn an_empty_ring_starts_at_zero() {
        let m = Mem::new(4, 4);
        let h = m.head();
        assert_eq!((h.slot, h.next_seq, h.boot, h.count), (0, 1, 1, 0));
    }

    #[test]
    fn appends_wrap_and_take_the_oldest_page() {
        let mut m = Mem::new(3, 4);
        let mut h = m.head();
        for _ in 0..25 {
            h = m.append(&h);
            let found = m.head();
            assert_eq!(found.slot, h.slot);
            assert_eq!(found.next_seq, h.next_seq);
        }
        // 25 records into 12 slots: the newest is seq 25, and the page the
        // head sits in was erased when it was entered.
        let seqs: Vec<u32> = m
            .slots
            .iter()
            .filter_map(|s| match s {
                Slot::Record { seq, .. } => Some(*seq),
                _ => None,
            })
            .collect();
        assert_eq!(*seqs.iter().max().expect("records"), 25);
        assert_eq!(seqs.len(), 9);
    }

    #[test]
    fn a_torn_slot_is_skipped_not_written_over() {
        let mut m = Mem::new(2, 4);
        let mut h = m.head();
        h = m.append(&h);
        // The next write was interrupted.
        m.slots[1] = Slot::Junk;
        let found = m.head();
        assert_eq!(found.slot, 2);
        assert_eq!(found.next_seq, h.next_seq);
        let h2 = m.append(&found);
        assert_eq!(m.slots[1], Slot::Junk);
        // The locate was a new boot, so the record carries boot 2.
        assert_eq!(m.slots[2], Slot::Record { seq: 2, boot: 2 });
        assert_eq!(h2.slot, 3);
    }

    #[test]
    fn junk_up_to_a_page_start_moves_the_head_to_that_page() {
        let mut m = Mem::new(2, 4);
        let h = m.head();
        m.append(&h);
        m.slots[1] = Slot::Junk;
        m.slots[2] = Slot::Junk;
        m.slots[3] = Slot::Junk;
        let found = m.head();
        assert_eq!(found.slot, 4);
        let a = m.ring.plan(&found, |s| m.slots[s]);
        assert_eq!(a.erase_page, Some(1));
    }

    #[test]
    fn the_boot_number_is_one_past_the_newest() {
        let mut m = Mem::new(2, 4);
        m.slots[0] = Slot::Record { seq: 4, boot: 9 };
        let h = m.head();
        assert_eq!(h.boot, 10);
        assert_eq!(h.next_seq, 5);
        assert_eq!(m.ring.newest(h.slot, 0), Some(0));
        assert_eq!(m.ring.newest(1, 1), Some(7));
    }
}
