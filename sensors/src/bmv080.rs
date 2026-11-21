//! Bosch BMV080 particulate matter sensor: which address answers.
//!
//! The BMV080's datasheet (BST-BMV080-DS000-12, revision 1.4, August 2025)
//! documents no registers: its I2C protocol is a 16-bit header followed by
//! 16-bit payload words (section 4.4.2.4), and what the headers mean is
//! left to Bosch's binary driver SDK, which runs the sensor. So there is no
//! chip-id register to read; presence is an acknowledged address.
//!
//! The address is 0b10101_CSB_MISO: CSB is bit 1 and MISO bit 0, latched at
//! power-up (section 4.4.2.4.1, Table 14), so 0x54..=0x57. Both pins must
//! be tied: floating, the address is undefined. The board labels its two
//! address jumpers the wrong way round, so the probe tries all four.

use embedded_hal::i2c::{Error as _, ErrorKind};
use embedded_hal_async::i2c::I2c;

/// The four possible addresses, CSB and MISO low, low to high, high.
pub const ADDRESSES: [u8; 4] = [0x54, 0x55, 0x56, 0x57];

/// Which of the four addresses acknowledged.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Probe {
    /// Bit n set: `ADDRESSES[n]` answered.
    answered: u8,
}

impl Probe {
    /// Whether `address` answered.
    pub fn answered(&self, address: u8) -> bool {
        ADDRESSES
            .iter()
            .position(|&a| a == address)
            .is_some_and(|n| self.answered & (1 << n) != 0)
    }

    /// How many addresses answered.
    pub fn count(&self) -> u32 {
        self.answered.count_ones()
    }

    /// The sensor's address when exactly one answered. More than one means
    /// something else on the bus answers there too, or a misread; none, no
    /// sensor (or no power to its flex).
    pub fn address(&self) -> Option<u8> {
        let mut found = ADDRESSES
            .iter()
            .enumerate()
            .filter(|(n, _)| self.answered & (1 << n) != 0);
        match (found.next(), found.next()) {
            (Some((_, &a)), None) => Some(a),
            _ => None,
        }
    }
}

/// Try each address with an address-only write (START, address, STOP)
/// and record which acknowledge, as an I2C scan does. A NACK means nothing
/// there; any other failure is a bus fault, returned at once for the bus
/// manager to handle. The bus manager must support zero-length writes;
/// one that cannot would probe with a one-word read instead, which the
/// datasheet allows only after a header and so is not used here.
pub async fn probe<I2C: I2c>(i2c: &mut I2C) -> Result<Probe, I2C::Error> {
    let mut answered = 0u8;
    for (n, &address) in ADDRESSES.iter().enumerate() {
        match i2c.write(address, &[]).await {
            Ok(()) => answered |= 1 << n,
            Err(e) if matches!(e.kind(), ErrorKind::NoAcknowledge(_)) => {}
            Err(e) => return Err(e),
        }
    }
    Ok(Probe { answered })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn probe_result_accessors() {
        let none = Probe::default();
        assert_eq!(none.count(), 0);
        assert_eq!(none.address(), None);
        let one = Probe { answered: 0b0100 };
        assert_eq!(one.address(), Some(0x56));
        assert!(one.answered(0x56));
        assert!(!one.answered(0x57));
        assert!(!one.answered(0x62));
        let two = Probe { answered: 0b1001 };
        assert_eq!(two.count(), 2);
        assert_eq!(two.address(), None);
        assert!(two.answered(0x54) && two.answered(0x57));
    }
}
