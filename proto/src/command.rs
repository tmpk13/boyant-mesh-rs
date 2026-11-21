//! Commands to the balloon: one frame format for the CC1200's receive
//! windows and the mesh, signed with AES-CMAC.
//!
//! Every command is signed, not just the cutdown: the cutdown's rules are
//! config keys, so an unsigned "set the ceiling to 1 m" would be a cutdown
//! command by another name. Signed, not encrypted: on the 70 cm amateur
//! band the content must stay readable (notes/radio.md, Callsign).
//!
//! ```text
//! offset  size  field
//! 0       1     magic 0xB5
//! 1       1     kind
//! 2       2     target: the board's AltOS serial
//! 4       4     counter: must exceed the last one the board accepted
//! 8       8     argument, by kind
//! 16      8     AES-CMAC of bytes 0..16, the first 8 bytes of the tag
//! 24      8     zero (the CC1200 carries 32-byte packets)
//! ```
//!
//! A 64-bit tag is the shortest NIST SP 800-38B section A.2 allows without
//! a limit on verification attempts; a forger's chance per frame is 2^-64.
//! The counter is the replay defense: it lives in flash with the key, so a
//! frame recorded in flight cannot be played back after a reset either.

use crate::cmac::{BlockCipher, cmac, ct_eq};

pub const FRAME_LEN: usize = 24;
/// The packet length on the CC1200: AltOS's.
pub const PACKET_LEN: usize = 32;
pub const MAGIC: u8 = 0xB5;
const SIGNED_LEN: usize = 16;
const TAG_LEN: usize = 8;

/// What a command asks for.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Kind {
    /// Change the mode; argument byte 0 is `mode::Mode::as_wire`.
    Mode(u8),
    /// Open the cutdown's arm window.
    Arm,
    /// Fire the cutdown, inside an arm window.
    Fire,
    /// Close the arm window.
    Disarm,
    /// Set a config key: argument byte 0 is the key id, bytes 1..5 the
    /// value as a little-endian i32 (integer and boolean keys only).
    Set { key: u8, value: i32 },
    /// Reset the board.
    Reset,
    /// Do nothing but log it: a link check.
    Ping,
}

impl Kind {
    const fn code(&self) -> u8 {
        match self {
            Kind::Mode(_) => 1,
            Kind::Arm => 2,
            Kind::Fire => 3,
            Kind::Disarm => 4,
            Kind::Set { .. } => 5,
            Kind::Reset => 6,
            Kind::Ping => 7,
        }
    }

    fn argument(&self) -> [u8; 8] {
        let mut a = [0u8; 8];
        match *self {
            Kind::Mode(m) => a[0] = m,
            Kind::Set { key, value } => {
                a[0] = key;
                a[1..5].copy_from_slice(&value.to_le_bytes());
            }
            _ => {}
        }
        a
    }

    fn from_parts(code: u8, a: &[u8]) -> Option<Self> {
        Some(match code {
            1 => Kind::Mode(a[0]),
            2 => Kind::Arm,
            3 => Kind::Fire,
            4 => Kind::Disarm,
            5 => Kind::Set {
                key: a[0],
                value: i32::from_le_bytes([a[1], a[2], a[3], a[4]]),
            },
            6 => Kind::Reset,
            7 => Kind::Ping,
            _ => return None,
        })
    }
}

/// A command, before signing or after checking.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Command {
    pub kind: Kind,
    pub target: u16,
    pub counter: u32,
}

/// Why a frame was refused.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Refusal {
    /// Not a command frame at all: another packet on the channel.
    NotACommand,
    /// A command for another board.
    NotForUs,
    /// The tag does not match: not signed with this board's key.
    BadTag,
    /// The counter is not past the last accepted one: a replay.
    Replayed,
    /// A kind this build does not know, with a valid tag.
    Unknown,
    /// The AES peripheral failed.
    Cipher,
}

impl Command {
    /// The signed frame, padded to the CC1200's packet length.
    pub fn sign<C: BlockCipher>(&self, cipher: &mut C) -> Result<[u8; PACKET_LEN], C::Error> {
        let mut f = [0u8; PACKET_LEN];
        f[0] = MAGIC;
        f[1] = self.kind.code();
        f[2..4].copy_from_slice(&self.target.to_le_bytes());
        f[4..8].copy_from_slice(&self.counter.to_le_bytes());
        f[8..16].copy_from_slice(&self.kind.argument());
        let tag = cmac(cipher, &f[..SIGNED_LEN])?;
        f[SIGNED_LEN..SIGNED_LEN + TAG_LEN].copy_from_slice(&tag[..TAG_LEN]);
        Ok(f)
    }

    /// Check a received frame for board `serial` whose last accepted counter
    /// is `last_counter`. The tag is checked before the counter is believed.
    pub fn verify<C: BlockCipher>(
        frame: &[u8],
        serial: u16,
        last_counter: u32,
        cipher: &mut C,
    ) -> Result<Command, Refusal> {
        if frame.len() < FRAME_LEN || frame[0] != MAGIC {
            return Err(Refusal::NotACommand);
        }
        let target = u16::from_le_bytes([frame[2], frame[3]]);
        if target != serial {
            return Err(Refusal::NotForUs);
        }
        let tag = cmac(cipher, &frame[..SIGNED_LEN]).map_err(|_| Refusal::Cipher)?;
        if !ct_eq(&tag[..TAG_LEN], &frame[SIGNED_LEN..SIGNED_LEN + TAG_LEN]) {
            return Err(Refusal::BadTag);
        }
        let counter = u32::from_le_bytes([frame[4], frame[5], frame[6], frame[7]]);
        if counter <= last_counter {
            return Err(Refusal::Replayed);
        }
        let kind = Kind::from_parts(frame[1], &frame[8..16]).ok_or(Refusal::Unknown)?;
        Ok(Command {
            kind,
            target,
            counter,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cmac::soft::SoftAes;

    const KEY: [u8; 16] = [0x11; 16];

    fn signed(kind: Kind, counter: u32) -> [u8; PACKET_LEN] {
        Command {
            kind,
            target: 42,
            counter,
        }
        .sign(&mut SoftAes::new(&KEY))
        .expect("infallible")
    }

    #[test]
    fn a_signed_command_verifies_once() {
        let f = signed(Kind::Fire, 7);
        let mut c = SoftAes::new(&KEY);
        let cmd = Command::verify(&f, 42, 6, &mut c).expect("valid");
        assert_eq!(cmd.kind, Kind::Fire);
        assert_eq!(cmd.counter, 7);
        // Accepted, the counter is now 7: the same frame is a replay.
        assert_eq!(Command::verify(&f, 42, 7, &mut c), Err(Refusal::Replayed));
    }

    #[test]
    fn every_kind_round_trips() {
        let kinds = [
            Kind::Mode(2),
            Kind::Arm,
            Kind::Fire,
            Kind::Disarm,
            Kind::Set { key: 70, value: -5 },
            Kind::Reset,
            Kind::Ping,
        ];
        for (i, k) in kinds.into_iter().enumerate() {
            let f = signed(k, 100 + i as u32);
            let cmd = Command::verify(&f, 42, 0, &mut SoftAes::new(&KEY)).expect("valid");
            assert_eq!(cmd.kind, k);
        }
    }

    #[test]
    fn a_wrong_key_a_flipped_bit_or_another_board_is_refused() {
        let f = signed(Kind::Arm, 9);
        assert_eq!(Command::verify(&f, 42, 0, &mut SoftAes::new(&[0x22; 16])), Err(Refusal::BadTag));
        for byte in 1..FRAME_LEN {
            if (2..4).contains(&byte) {
                continue;
            }
            let mut g = f;
            g[byte] ^= 0x01;
            assert_eq!(
                Command::verify(&g, 42, 0, &mut SoftAes::new(&KEY)),
                Err(Refusal::BadTag),
                "byte {byte}"
            );
        }
        assert_eq!(Command::verify(&f, 43, 0, &mut SoftAes::new(&KEY)), Err(Refusal::NotForUs));
    }

    #[test]
    fn other_packets_are_not_commands() {
        let altos = [0u8; 32];
        assert_eq!(Command::verify(&altos, 42, 0, &mut SoftAes::new(&KEY)), Err(Refusal::NotACommand));
        assert_eq!(Command::verify(&[MAGIC; 10], 42, 0, &mut SoftAes::new(&KEY)), Err(Refusal::NotACommand));
    }

    #[test]
    fn a_valid_tag_on_an_unknown_kind_is_refused_after_the_tag() {
        let mut f = [0u8; PACKET_LEN];
        f[0] = MAGIC;
        f[1] = 99;
        f[2..4].copy_from_slice(&42u16.to_le_bytes());
        f[4..8].copy_from_slice(&5u32.to_le_bytes());
        let tag = cmac(&mut SoftAes::new(&KEY), &f[..16]).expect("infallible");
        f[16..24].copy_from_slice(&tag[..8]);
        assert_eq!(Command::verify(&f, 42, 0, &mut SoftAes::new(&KEY)), Err(Refusal::Unknown));
    }
}
