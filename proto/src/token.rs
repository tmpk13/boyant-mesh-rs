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
    /// The GNSS wants to acquire while a radio still holds the token: it
    /// finishes, and its release closes the token rather than freeing it.
    Closing(Radio),
    /// Open and unheld.
    Free,
    /// One radio holds it.
    Held(Radio),
}

impl Token {
    /// The GNSS wants to acquire. True when the token is closed now; while
    /// a radio holds it, it becomes `Closing` and closes at that radio's
    /// release, and the scheduler waits for that (bounded: every transmit
    /// is).
    pub fn close(&mut self) -> bool {
        match *self {
            Token::Held(r) => {
                *self = Token::Closing(r);
                false
            }
            Token::Closing(_) => false,
            Token::Free | Token::Closed => {
                *self = Token::Closed;
                true
            }
        }
    }

    /// The fix arrived or its timeout passed.
    pub fn open(&mut self) {
        match *self {
            Token::Closed => *self = Token::Free,
            // The acquisition ended before the holder let go: it holds on.
            Token::Closing(r) => *self = Token::Held(r),
            _ => {}
        }
    }

    /// `radio` asks to transmit.
    pub fn take(&mut self, radio: Radio) -> bool {
        match *self {
            Token::Free => {
                *self = Token::Held(radio);
                true
            }
            Token::Held(r) => r == radio,
            Token::Closed | Token::Closing(_) => false,
        }
    }

    /// `radio` is done. A release by a radio that does not hold the token
    /// changes nothing.
    pub fn release(&mut self, radio: Radio) {
        match *self {
            Token::Held(r) if r == radio => *self = Token::Free,
            Token::Closing(r) if r == radio => *self = Token::Closed,
            _ => {}
        }
    }

    pub fn holder(&self) -> Option<Radio> {
        match *self {
            Token::Held(r) | Token::Closing(r) => Some(r),
            _ => None,
        }
    }

    pub fn is_closed(&self) -> bool {
        *self == Token::Closed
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
    fn a_held_token_closes_at_its_release_not_before() {
        let mut t = Token::Free;
        assert!(t.take(Radio::Lora));
        assert!(!t.close());
        assert_eq!(t, Token::Closing(Radio::Lora));
        assert!(!t.take(Radio::Cc1200), "nobody new while closing");
        t.release(Radio::Lora);
        assert!(t.is_closed(), "the release closes it: no transmit can start during acquisition");
        assert!(t.close());
        assert!(!t.take(Radio::Lora));
        t.open();
        assert!(t.take(Radio::Lora));
    }

    #[test]
    fn an_acquisition_that_ends_first_leaves_the_holder_holding() {
        let mut t = Token::Free;
        assert!(t.take(Radio::Cc1200));
        assert!(!t.close());
        t.open();
        assert_eq!(t, Token::Held(Radio::Cc1200));
        t.release(Radio::Cc1200);
        assert_eq!(t, Token::Free);
    }
}
