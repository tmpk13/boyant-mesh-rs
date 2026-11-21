//! Requests between tasks: one slot per kind, so a burst cannot overflow.
//!
//! Commands arrive from two radios at any time; the scheduler and the
//! cutdown act on them at their own pace. A queue of commands can fill and
//! must then drop something - the newest, the oldest, a cutdown - and every
//! choice is wrong for some burst. One slot per kind cannot fill: a newer
//! request of a kind replaces the older one, which is what a repeated
//! command means anyway, and requests are taken in a fixed order with the
//! cutdown first.

use crate::command::Kind;

/// What a request asks for.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Request {
    /// Arm, fire or disarm.
    Cutdown(Kind),
    Mode(u8),
    Set { key: u8, value: i32 },
    Reset,
    Ping(u32),
}

/// The slots.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub struct Requests {
    cutdown: Option<Kind>,
    mode: Option<u8>,
    set: Option<(u8, i32)>,
    reset: bool,
    ping: Option<u32>,
}

impl Requests {
    pub const fn new() -> Self {
        Self {
            cutdown: None,
            mode: None,
            set: None,
            reset: false,
            ping: None,
        }
    }

    /// File an accepted command. Returns whether it replaced a pending one
    /// of its kind.
    pub fn put_command(&mut self, kind: Kind, counter: u32) -> bool {
        match kind {
            Kind::Arm | Kind::Fire | Kind::Disarm => self.cutdown.replace(kind).is_some(),
            Kind::Mode(m) => self.mode.replace(m).is_some(),
            Kind::Set { key, value } => self.set.replace((key, value)).is_some(),
            Kind::Reset => core::mem::replace(&mut self.reset, true),
            Kind::Ping => self.ping.replace(counter).is_some(),
        }
    }

    /// The next request, cutdown first, then mode, config, reset, ping.
    pub fn take(&mut self) -> Option<Request> {
        if let Some(k) = self.cutdown.take() {
            return Some(Request::Cutdown(k));
        }
        if let Some(m) = self.mode.take() {
            return Some(Request::Mode(m));
        }
        if let Some((key, value)) = self.set.take() {
            return Some(Request::Set { key, value });
        }
        if core::mem::take(&mut self.reset) {
            return Some(Request::Reset);
        }
        self.ping.take().map(Request::Ping)
    }

    pub fn is_empty(&self) -> bool {
        *self == Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_newer_request_of_a_kind_replaces_the_older() {
        let mut r = Requests::new();
        assert!(!r.put_command(Kind::Arm, 1));
        assert!(r.put_command(Kind::Fire, 2));
        assert_eq!(r.take(), Some(Request::Cutdown(Kind::Fire)));
        assert_eq!(r.take(), None);
    }

    #[test]
    fn requests_come_out_in_a_fixed_order() {
        let mut r = Requests::new();
        r.put_command(Kind::Ping, 9);
        r.put_command(Kind::Reset, 8);
        r.put_command(Kind::Set { key: 21, value: 300 }, 7);
        r.put_command(Kind::Mode(2), 6);
        r.put_command(Kind::Disarm, 5);
        let order: std::vec::Vec<Request> = core::iter::from_fn(|| r.take()).collect();
        assert_eq!(
            order,
            [
                Request::Cutdown(Kind::Disarm),
                Request::Mode(2),
                Request::Set { key: 21, value: 300 },
                Request::Reset,
                Request::Ping(9),
            ]
        );
        assert!(r.is_empty());
    }

    #[test]
    fn a_burst_cannot_overflow() {
        let mut r = Requests::new();
        for i in 0..10_000 {
            r.put_command(Kind::Ping, i);
            r.put_command(Kind::Mode((i % 5) as u8 + 1), i);
        }
        assert_eq!(r.take(), Some(Request::Mode(5)));
        assert_eq!(r.take(), Some(Request::Ping(9_999)));
        assert_eq!(r.take(), None);
    }
}
