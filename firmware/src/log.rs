//! The event log: a queue anyone can post to, and the ring in flash that
//! only the monitor writes (format and ring policy: `boyant_proto::evlog`).
//!
//! Posting never blocks and never fails loudly: a full queue drops the
//! event and counts it, since the alternative is a task stuck on logging.
//! The monitor drains the queue once a period, a few records at a time,
//! so a burst of events cannot hold the monitor past its own period.

use core::sync::atomic::{AtomicU16, Ordering};

use boyant_proto::evlog::{Event, Head, Kind, Record, Ring, Slot, RECORD_LEN};
use boyant_proto::flashmap::{LOG_ADDR, LOG_FIRST_PAGE};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;

use crate::flash;

static EVENTS: Channel<CriticalSectionRawMutex, Event, 16> = Channel::new();
static DROPPED: AtomicU16 = AtomicU16::new(0);

/// Records the monitor writes per period at most.
pub const PER_PERIOD: usize = 6;

/// Queue an event for the log.
pub fn post(e: Event) {
    if EVENTS.try_send(e).is_err() {
        DROPPED.fetch_add(1, Ordering::Relaxed);
    }
}

/// The ring and where its head is.
pub struct LogRing {
    head: Head,
    boot: u16,
}

fn probe(slot: usize) -> Slot {
    let mut buf = [0u8; RECORD_LEN];
    match flash::read(LOG_ADDR + Ring::LOG.offset(slot), &mut buf) {
        Ok(()) => Record::probe(&buf),
        // A torn double word: not blank, not a record.
        Err(_) => Slot::Junk,
    }
}

impl LogRing {
    /// Scan the ring for its head: 512 slots, about 10 ms.
    pub fn locate() -> Self {
        let head = Ring::LOG.locate(probe);
        Self {
            boot: head.boot,
            head,
        }
    }

    /// This boot's number: one past the newest record's.
    pub fn boot(&self) -> u16 {
        self.boot
    }

    /// Write one record now.
    pub fn append(&mut self, event: Event, uptime_s: u32) -> Result<(), flash::FlashError> {
        let plan = Ring::LOG.plan(&self.head, probe);
        if let Some(page) = plan.erase_page {
            flash::erase_page(LOG_FIRST_PAGE + page as u32)?;
        }
        let rec = Record {
            event,
            seq: self.head.next_seq,
            uptime_s,
            boot: self.boot,
        };
        let r = flash::program(LOG_ADDR + Ring::LOG.offset(plan.slot), &rec.encode());
        // Whether or not the program finished, the slot is spent: a partial
        // one is junk the next plan skips.
        self.head = Ring::LOG.advance(&self.head, &plan);
        r
    }

    /// Write up to `max` queued events. Returns how many were written.
    pub fn drain(&mut self, uptime_s: u32, max: usize) -> usize {
        let mut n = 0;
        while n < max {
            let Ok(e) = EVENTS.try_receive() else { break };
            if self.append(e, uptime_s).is_err() {
                crate::shared::fault(boyant_proto::health::Fault::FlashWrite);
            }
            n += 1;
        }
        let dropped = DROPPED.swap(0, Ordering::Relaxed);
        if dropped > 0 {
            post(Event::new(Kind::Note, 1, [u32::from(dropped), 0, 0, 0]).with_text("log queue overflow"));
        }
        n
    }
}
