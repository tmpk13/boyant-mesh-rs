//! Checksums shared by the flash formats and the crumb.
//!
//! Table-free bitwise forms: a few hundred bytes per boot or per record are
//! all they ever see, so the 1 KB a table costs in flash buys nothing.

/// CRC-32 as in zlib, Ethernet and PNG: reflected polynomial 0xEDB88320,
/// initial value and final XOR 0xFFFFFFFF. `crc32(b"123456789")` is
/// 0xCBF43926.
pub fn crc32(data: &[u8]) -> u32 {
    crc32_update(0xFFFF_FFFF, data) ^ 0xFFFF_FFFF
}

/// Continue a CRC-32 over more bytes. Start from 0xFFFFFFFF and XOR the
/// result with 0xFFFFFFFF at the end, as [`crc32`] does.
pub fn crc32_update(mut crc: u32, data: &[u8]) -> u32 {
    for &byte in data {
        crc ^= u32::from(byte);
        for _ in 0..8 {
            let mask = (crc & 1).wrapping_neg();
            crc = (crc >> 1) ^ (0xEDB8_8320 & mask);
        }
    }
    crc
}

/// CRC-32 over 32-bit words, each taken little-endian: what the crumb uses
/// for its checksum over the backup registers.
pub fn crc32_words(words: &[u32]) -> u32 {
    let mut crc = 0xFFFF_FFFF;
    for w in words {
        crc = crc32_update(crc, &w.to_le_bytes());
    }
    crc ^ 0xFFFF_FFFF
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn crc32_matches_the_check_value() {
        assert_eq!(crc32(b"123456789"), 0xCBF4_3926);
        assert_eq!(crc32(b""), 0);
    }

    #[test]
    fn crc32_over_words_is_crc32_over_their_bytes() {
        let words = [0x0403_0201, 0x0807_0605];
        assert_eq!(crc32_words(&words), crc32(&[1, 2, 3, 4, 5, 6, 7, 8]));
    }

    #[test]
    fn crc32_can_be_split() {
        let whole = crc32(b"hello world");
        let part = crc32_update(crc32_update(0xFFFF_FFFF, b"hello "), b"world") ^ 0xFFFF_FFFF;
        assert_eq!(whole, part);
    }
}
