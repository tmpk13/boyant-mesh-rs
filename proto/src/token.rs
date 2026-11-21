//! The radio token: one transmitter at a time, and none while the GNSS
//! acquires.
//!
//! Both antennas sit centimeters from the GNSS antenna and its LNA, so a
//! transmission during acquisition can cost the fix; and the CC1200 and the
//! LoRa radio share the cell, whose sag under two transmitters at once is
//! more than the board was budgeted for. The scheduler closes the token
//! while the receiver acquires and opens it after the fix or its timeout; a
//! radio transmits only while it holds the token. The token is not kept
//! across a reset: every boot starts with it closed.

/// A transmitter.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Radio {
    Cc1200,
    Lora,
}

/// Where the token is.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Token {
    /// The GNSS is acquiring, or the board just booted: nobody transmits.
    #[default]
    Closed,
    /// Open and unheld.
    Free,
    /// One radio holds it.
    Held(Radio),
}

impl Token {
    /// The GNSS starts acquiring. Refused while a radio holds the token:
    /// the scheduler waits for the release, a bounded wait since every
    /// transmit is bounded.
    pub fn close(&mut self) -> bool {
        match self {
            Token::Held(_) => false,
            _ => {
                *self = Token::Closed;
                true
            }
        }
    }

    /// The fix arrived or its timeout passed.
    pub fn open(&mut self) {
        if *self == Token::Closed {
            *self = Token::Free;
        }
    }

    /// `radio` asks to transmit.
    pub fn take(&mut self, radio: Radio) -> bool {
        match self {
            Token::Free => {
                *self = Token::Held(radio);
                true
            }
            Token::Held(r) => *r == radio,
            Token::Closed => false,
        }
    }

    /// `radio` is done. A release by a radio that does not hold the token
    /// changes nothing.
    pub fn release(&mut self, radio: Radio) {
        if *self == Token::Held(radio) {
            *self = Token::Free;
        }
    }

    pub fn holder(&self) -> Option<Radio> {
        match self {
            Token::Held(r) => Some(*r),
            _ => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_boot_starts_closed_and_the_fix_opens_it() {
        let mut t = Token::default();
        assert!(!t.take(Radio::Cc1200));
        t.open();
        assert!(t.take(Radio::Cc1200));
        assert!(!t.take(Radio::Lora));
        assert!(t.take(Radio::Cc1200), "taking it again is idempotent");
        t.release(Radio::Lora);
        assert_eq!(t.holder(), Some(Radio::Cc1200));
        t.release(Radio::Cc1200);
        assert!(t.take(Radio::Lora));
    }

    #[test]
    fn the_gnss_cannot_close_a_held_token() {
        let mut t = Token::Free;
        assert!(t.take(Radio::Lora));
        assert!(!t.close());
        t.release(Radio::Lora);
        assert!(t.close());
        assert!(!t.take(Radio::Lora));
    }
}
