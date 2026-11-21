//! AES-CMAC (RFC 4493; NIST SP 800-38B) over any block cipher.
//!
//! The firmware runs the block cipher on the STM32WLE5's AES peripheral;
//! the host tests run it on a software AES and check RFC 4493's vectors.
//! Tags are compared in constant time.

/// One AES-128 block encryption under a key the cipher already holds.
pub trait BlockCipher {
    type Error;
    fn encrypt_block(&mut self, block: &mut [u8; 16]) -> Result<(), Self::Error>;
}

/// Shift a block left by one bit, XORing in the constant Rb = 0x87 when the
/// bit shifted out was set: the subkey derivation of RFC 4493 section 2.3.
fn dbl(block: &[u8; 16]) -> [u8; 16] {
    let mut out = [0u8; 16];
    let mut carry = 0u8;
    for i in (0..16).rev() {
        out[i] = (block[i] << 1) | carry;
        carry = block[i] >> 7;
    }
    // Constant time: the mask is 0xFF when the top bit was set.
    out[15] ^= 0x87 & carry.wrapping_neg();
    out
}

/// The full 16-byte tag of `msg`.
pub fn cmac<C: BlockCipher>(cipher: &mut C, msg: &[u8]) -> Result<[u8; 16], C::Error> {
    let mut l = [0u8; 16];
    cipher.encrypt_block(&mut l)?;
    let k1 = dbl(&l);
    let k2 = dbl(&k1);

    let blocks = msg.len().div_ceil(16).max(1);
    let complete = !msg.is_empty() && msg.len().is_multiple_of(16);
    let mut x = [0u8; 16];
    for b in 0..blocks - 1 {
        for i in 0..16 {
            x[i] ^= msg[b * 16 + i];
        }
        cipher.encrypt_block(&mut x)?;
    }
    let last = &msg[(blocks - 1) * 16..];
    let mut m_last = [0u8; 16];
    if complete {
        for i in 0..16 {
            m_last[i] = last[i] ^ k1[i];
        }
    } else {
        m_last[..last.len()].copy_from_slice(last);
        m_last[last.len()] = 0x80;
        for i in 0..16 {
            m_last[i] ^= k2[i];
        }
    }
    for i in 0..16 {
        x[i] ^= m_last[i];
    }
    cipher.encrypt_block(&mut x)?;
    Ok(x)
}

/// Compare two tags without an early exit.
pub fn ct_eq(a: &[u8], b: &[u8]) -> bool {
    if a.len() != b.len() {
        return false;
    }
    let mut diff = 0u8;
    for (x, y) in a.iter().zip(b) {
        diff |= x ^ y;
    }
    diff == 0
}

#[cfg(test)]
pub(crate) mod soft {
    //! A software AES-128 for the host tests.
    use aes::cipher::{BlockEncrypt, KeyInit};

    pub struct SoftAes(aes::Aes128);

    impl SoftAes {
        pub fn new(key: &[u8; 16]) -> Self {
            Self(aes::Aes128::new(key.into()))
        }
    }

    impl super::BlockCipher for SoftAes {
        type Error = core::convert::Infallible;
        fn encrypt_block(&mut self, block: &mut [u8; 16]) -> Result<(), Self::Error> {
            self.0.encrypt_block(block.into());
            Ok(())
        }
    }
}

#[cfg(test)]
mod tests {
    use super::soft::SoftAes;
    use super::*;

    fn hex(s: &str) -> std::vec::Vec<u8> {
        let s: std::string::String = s.chars().filter(|c| !c.is_whitespace()).collect();
        (0..s.len())
            .step_by(2)
            .map(|i| u8::from_str_radix(&s[i..i + 2], 16).expect("hex"))
            .collect()
    }

    fn key() -> [u8; 16] {
        hex("2b7e1516 28aed2a6 abf71588 09cf4f3c").try_into().expect("16")
    }

    const MSG: &str = "6bc1bee2 2e409f96 e93d7e11 7393172a ae2d8a57 1e03ac9c 9eb76fac 45af8e51
                       30c81c46 a35ce411 e5fbc119 1a0a52ef f69f2445 df4f9b17 ad2b417b e66c3710";

    #[test]
    fn subkeys_match_rfc4493() {
        let mut c = SoftAes::new(&key());
        let mut l = [0u8; 16];
        c.encrypt_block(&mut l).expect("infallible");
        assert_eq!(l.to_vec(), hex("7df76b0c 1ab899b3 3e42f047 b91b546f"));
        let k1 = dbl(&l);
        assert_eq!(k1.to_vec(), hex("fbeed618 35713366 7c85e08f 7236a8de"));
        assert_eq!(dbl(&k1).to_vec(), hex("f7ddac30 6ae266cc f90bc11e e46d513b"));
    }

    #[test]
    fn tags_match_rfc4493_examples() {
        let msg = hex(MSG);
        let cases = [
            (0, "bb1d6929 e9593728 7fa37d12 9b756746"),
            (16, "070a16b4 6b4d4144 f79bdd9d d04a287c"),
            (40, "dfa66747 de9ae630 30ca3261 1497c827"),
            (64, "51f0bebf 7e3b9d92 fc497417 79363cfe"),
        ];
        for (len, tag) in cases {
            let mut c = SoftAes::new(&key());
            let t = cmac(&mut c, &msg[..len]).expect("infallible");
            assert_eq!(t.to_vec(), hex(tag), "length {len}");
        }
    }

    #[test]
    fn comparison_is_exact() {
        assert!(ct_eq(&[1, 2, 3], &[1, 2, 3]));
        assert!(!ct_eq(&[1, 2, 3], &[1, 2, 4]));
        assert!(!ct_eq(&[1, 2], &[1, 2, 3]));
    }
}
