//! Requests between tasks: bounded, so a burst cannot overflow, and in
//! order where the order is the meaning.
//!
//! Commands arrive from two radios at any time; the scheduler acts on them
//! once a wake. Two kinds need every request kept, in arrival order: the
//! cutdown (an arm and a fire in one window must both apply, the arm
//! first) and config changes (moving a geofence takes several). They get
//! short queues, and a request that does not fit is refused *before* its
//! counter is accepted, so the ground can send it again. The other kinds
//! keep one slot, where a newer request replaces the older one, which is
//! what a repeated mode, reset or ping means. Requests are taken cutdown
//! first, then mode, config, reset, ping.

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

/// What happened to a command offered to the requests.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Filed {
    /// Filed, nothing replaced.
    New,
    /// Filed, replacing a pending one of its kind.
    Replaced,
    /// Not filed: its queue is full. Do not accept its counter.
    Full,
}

/// A fixed queue in arrival order.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
struct Queue<T: Copy, const N: usize> {
    items: [Option<T>; N],
    len: usize,
}

impl<T: Copy + PartialEq, const N: usize> Queue<T, N> {
    const fn new() -> Self {
        Self { items: [None; N], len: 0 }
    }

    fn push(&mut self, t: T) -> bool {
        if self.len == N {
            return false;
        }
        self.items[self.len] = Some(t);
        self.len += 1;
        true
    }

    fn pop(&mut self) -> Option<T> {
        let first = self.items[0]?;
        self.items.copy_within(1.., 0);
        self.items[N - 1] = None;
        self.len -= 1;
        Some(first)
    }
}

/// Cutdown requests held at once: an arm, a fire and room to spare.
pub const CUTDOWN_QUEUE: usize = 4;
/// Config changes held at once: a whole geofence and then some.
pub const SET_QUEUE: usize = 8;

/// The requests.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct Requests {
    cutdown: Queue<Kind, CUTDOWN_QUEUE>,
    mode: Option<u8>,
    set: Queue<(u8, i32), SET_QUEUE>,
    reset: bool,
    ping: Option<u32>,
}

impl Default for Requests {
    fn default() -> Self {
        Self::new()
    }
}

impl Requests {
    pub const fn new() -> Self {
        Self {
            cutdown: Queue::new(),
            mode: None,
            set: Queue::new(),
            reset: false,
            ping: None,
        }
    }

    /// Offer an authenticated command. Accept its counter only if it was
    /// filed.
    pub fn put_command(&mut self, kind: Kind, counter: u32) -> Filed {
        let replaced = |was: bool| if was { Filed::Replaced } else { Filed::New };
        match kind {
            Kind::Arm | Kind::Fire | Kind::Disarm => {
                if self.cutdown.push(kind) {
                    Filed::New
                } else {
                    Filed::Full
                }
            }
            Kind::Set { key, value } => {
                if self.set.push((key, value)) {
                    Filed::New
                } else {
                    Filed::Full
                }
            }
            Kind::Mode(m) => replaced(self.mode.replace(m).is_some()),
            Kind::Reset => replaced(core::mem::replace(&mut self.reset, true)),
            Kind::Ping => replaced(self.ping.replace(counter).is_some()),
        }
    }

    /// The next request: the cutdown's in arrival order, then the mode,
    /// the config changes in arrival order, the reset, the ping.
    pub fn take(&mut self) -> Option<Request> {
        if let Some(k) = self.cutdown.pop() {
            return Some(Request::Cutdown(k));
        }
        if let Some(m) = self.mode.take() {
            return Some(Request::Mode(m));
        }
        if let Some((key, value)) = self.set.pop() {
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
    fn an_arm_and_a_fire_in_one_window_both_apply_in_order() {
        let mut r = Requests::new();
        assert_eq!(r.put_command(Kind::Arm, 1), Filed::New);
        assert_eq!(r.put_command(Kind::Fire, 2), Filed::New);
        assert_eq!(r.take(), Some(Request::Cutdown(Kind::Arm)));
        assert_eq!(r.take(), Some(Request::Cutdown(Kind::Fire)));
        assert_eq!(r.take(), None);
    }

    #[test]
    fn config_changes_apply_in_order_and_a_full_queue_refuses() {
        let mut r = Requests::new();
        for i in 0..SET_QUEUE as i32 {
            assert_eq!(r.put_command(Kind::Set { key: 72, value: i }, i as u32), Filed::New);
        }
        assert_eq!(r.put_command(Kind::Set { key: 73, value: 9 }, 99), Filed::Full);
        for i in 0..SET_QUEUE as i32 {
            assert_eq!(r.take(), Some(Request::Set { key: 72, value: i }));
        }
        assert_eq!(r.take(), None);
    }

    #[test]
    fn a_full_cutdown_queue_refuses() {
        let mut r = Requests::new();
        for _ in 0..CUTDOWN_QUEUE {
            assert_eq!(r.put_command(Kind::Disarm, 1), Filed::New);
        }
        assert_eq!(r.put_command(Kind::Fire, 2), Filed::Full);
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
    fn single_slot_kinds_cannot_overflow() {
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
