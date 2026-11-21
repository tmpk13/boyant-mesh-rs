//! Two copies of a small record in two flash pages, written alternately.
//!
//! The config and the cutdown key with its command counter are each kept
//! this way. A write goes to the page that does not hold the newest valid
//! copy, so the newest stays intact while the other is erased and
//! programmed; boot takes the newest copy whose checksum holds. A power
//! loss at any point of a write - mid-erase, mid-program, between the two -
//! leaves the older copy, never a mixture. The state-space model in
//! `tests/statespace_store.rs` cuts the power at every step to check it.
//!
//! ```text
//! offset  size  field
//! 0       4     magic, one per store
//! 4       2     payload layout version
//! 6       2     payload length
//! 8       4     sequence number, one up per write
//! 12      4     crc32 of bytes 0..12 and the payload
//! 16      len   payload
//! ```
//!
//! The checksum covers the header too, so a header and a payload that were
//! never written together cannot pass as a pair.

use crate::crc::crc32_update;
use crate::flashmap::{DOUBLE_WORD, PAGE_LEN};

pub const HEADER_LEN: usize = 16;

/// Longest payload a page holds.
pub const PAYLOAD_MAX: usize = PAGE_LEN as usize - HEADER_LEN;

/// The config store's magic: "cfg1".
pub const CONFIG_MAGIC: u32 = u32::from_le_bytes(*b"cfg1");
/// The cutdown key store's magic: "key1".
pub const KEY_MAGIC: u32 = u32::from_le_bytes(*b"key1");

/// One store: its magic and the payload version this build reads.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct Store {
    pub magic: u32,
    pub version: u16,
}

/// A copy as read back: its sequence number and where its payload is.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Copy {
    pub seq: u32,
    pub len: usize,
}

/// What to write, and where.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Target {
    /// Index into the store's two pages.
    pub page: usize,
    pub seq: u32,
}

fn checksum(header12: &[u8], payload: &[u8]) -> u32 {
    crc32_update(crc32_update(0xFFFF_FFFF, header12), payload) ^ 0xFFFF_FFFF
}

impl Store {
    pub const fn new(magic: u32, version: u16) -> Self {
        Self { magic, version }
    }

    /// Encode `payload` with sequence `seq` into `out`, padded with 0xFF to
    /// whole double words. Returns the bytes to program, or `None` if the
    /// payload or `out` is too small for it.
    pub fn encode(&self, seq: u32, payload: &[u8], out: &mut [u8]) -> Option<usize> {
        if payload.len() > PAYLOAD_MAX {
            return None;
        }
        let total = (HEADER_LEN + payload.len()).div_ceil(DOUBLE_WORD) * DOUBLE_WORD;
        let out = out.get_mut(..total)?;
        out.fill(0xFF);
        out[0..4].copy_from_slice(&self.magic.to_le_bytes());
        out[4..6].copy_from_slice(&self.version.to_le_bytes());
        out[6..8].copy_from_slice(&(payload.len() as u16).to_le_bytes());
        out[8..12].copy_from_slice(&seq.to_le_bytes());
        let crc = checksum(&out[0..12], payload);
        out[12..16].copy_from_slice(&crc.to_le_bytes());
        out[HEADER_LEN..HEADER_LEN + payload.len()].copy_from_slice(payload);
        Some(total)
    }

    /// Read a copy back from its page. `None` for erased flash, a torn
    /// write, another store's record, or another payload version.
    pub fn decode(&self, page: &[u8]) -> Option<Copy> {
        let header = page.get(..HEADER_LEN)?;
        let u32_at = |i: usize| {
            u32::from_le_bytes([header[i], header[i + 1], header[i + 2], header[i + 3]])
        };
        if u32_at(0) != self.magic {
            return None;
        }
        if u16::from_le_bytes([header[4], header[5]]) != self.version {
            return None;
        }
        let len = usize::from(u16::from_le_bytes([header[6], header[7]]));
        if len > PAYLOAD_MAX {
            return None;
        }
        let payload = page.get(HEADER_LEN..HEADER_LEN + len)?;
        if checksum(&header[0..12], payload) != u32_at(12) {
            return None;
        }
        Some(Copy {
            seq: u32_at(8),
            len,
        })
    }

    /// The payload of a page [`decode`](Self::decode) accepted.
    pub fn payload<'a>(&self, page: &'a [u8], copy: &Copy) -> &'a [u8] {
        page.get(HEADER_LEN..HEADER_LEN + copy.len).unwrap_or(&[])
    }
}

/// Which of the two copies is the newest valid one.
pub fn newest(copies: [Option<Copy>; 2]) -> Option<usize> {
    match copies {
        [Some(a), Some(b)] => Some(if b.seq > a.seq { 1 } else { 0 }),
        [Some(_), None] => Some(0),
        [None, Some(_)] => Some(1),
        [None, None] => None,
    }
}

/// Where the next write goes: the page that does not hold the newest valid
/// copy, with the sequence number after it.
pub fn target(copies: [Option<Copy>; 2]) -> Target {
    match newest(copies) {
        Some(i) => Target {
            page: 1 - i,
            seq: copies[i].map_or(0, |c| c.seq).wrapping_add(1).max(1),
        },
        None => Target { page: 0, seq: 1 },
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const S: Store = Store::new(CONFIG_MAGIC, 1);

    fn page_with(seq: u32, payload: &[u8]) -> [u8; PAGE_LEN as usize] {
        let mut page = [0xFFu8; PAGE_LEN as usize];
        S.encode(seq, payload, &mut page).expect("fits");
        page
    }

    #[test]
    fn a_copy_round_trips_and_is_padded_to_double_words() {
        let mut out = [0u8; 64];
        assert_eq!(S.encode(3, b"hello", &mut out), Some(24));
        assert!(out[21..24].iter().all(|&b| b == 0xFF));
        let page = page_with(3, b"hello");
        let c = S.decode(&page).expect("valid");
        assert_eq!(c, Copy { seq: 3, len: 5 });
        assert_eq!(S.payload(&page, &c), b"hello");
    }

    #[test]
    fn an_empty_payload_is_a_record_like_any_other() {
        let page = page_with(1, b"");
        assert_eq!(S.decode(&page), Some(Copy { seq: 1, len: 0 }));
    }

    #[test]
    fn erased_torn_foreign_and_other_versions_read_as_none() {
        assert_eq!(S.decode(&[0xFF; 64]), None);
        let mut page = page_with(3, b"hello");
        page[17] ^= 1;
        assert_eq!(S.decode(&page), None);
        let page = page_with(3, b"hello");
        assert_eq!(Store::new(KEY_MAGIC, 1).decode(&page), None);
        assert_eq!(Store::new(CONFIG_MAGIC, 2).decode(&page), None);
        // A header programmed with the payload's double words still erased.
        let mut page = page_with(3, b"hello world, twelve");
        page[HEADER_LEN..].fill(0xFF);
        assert_eq!(S.decode(&page), None);
    }

    #[test]
    fn too_long_a_payload_is_refused() {
        let big = [0u8; PAYLOAD_MAX + 1];
        let mut out = [0u8; PAGE_LEN as usize + 64];
        assert_eq!(S.encode(1, &big, &mut out), None);
        let fits = [0u8; PAYLOAD_MAX];
        assert_eq!(S.encode(1, &fits, &mut out), Some(PAGE_LEN as usize));
    }

    #[test]
    fn the_newest_valid_copy_wins_and_the_other_page_is_written() {
        let a = Some(Copy { seq: 4, len: 0 });
        let b = Some(Copy { seq: 5, len: 0 });
        assert_eq!(newest([a, b]), Some(1));
        assert_eq!(target([a, b]), Target { page: 0, seq: 6 });
        assert_eq!(newest([b, a]), Some(0));
        assert_eq!(target([b, None]), Target { page: 1, seq: 6 });
        assert_eq!(target([None, a]), Target { page: 0, seq: 5 });
        assert_eq!(target([None, None]), Target { page: 0, seq: 1 });
    }
}
