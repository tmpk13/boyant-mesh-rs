//! The flash formats with the power cut at every step of every write.
//!
//! Flash here is double words (the STM32WL's program unit), each erased,
//! programmed with the bytes of one record, or torn: a program or an erase
//! the power cut short, which reads back as garbage (on the chip, as an ECC
//! failure the reader reports the same way). The models keep only those
//! states; the bytes are rebuilt with the real encoders whenever the real
//! decoders, `cfgstore::newest` and `evlog::Ring::locate`, need them.
//!
//! Config store: three writes, each an erase and three double words, with
//! a power cut possible before any step. Checked: the newest valid copy is
//! always the last write that completed, never a mixture and never nothing
//! once one completed.
//!
//! Log ring: three pages of two 64-byte records, nine appends so the ring
//! wraps, a power cut possible at the erase and at each of a record's eight
//! double words, and a boot that locates the head after each cut. Checked:
//! nothing is ever programmed over a non-erased double word; sequence
//! numbers are never reused; the newest record survives every cut but the
//! one that tore it; the head the boot finds continues past every record.

use boyant_proto::cfgstore::{self, CONFIG_MAGIC, Copy as StoreCopy, Store};
use boyant_proto::evlog::{Event, Head, Kind, Record, Ring, Slot, RECORD_LEN};
use midair_explore::{explore, Machine};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
enum Dw {
    Erased,
    /// Double word `i` of write `w`'s image.
    Prog { w: u8, i: u8 },
    Torn,
}

fn dw_bytes(image: &[u8], i: usize) -> [u8; 8] {
    let mut b = [0xFF; 8];
    b.copy_from_slice(&image[i * 8..i * 8 + 8]);
    b
}

const TORN: [u8; 8] = [0x5A, 0xA5, 0x00, 0x13, 0x37, 0xFF, 0x00, 0x42];

// ------------------------------------------------------------ config store

const STORE: Store = Store::new(CONFIG_MAGIC, 1);
const CFG_DWS: usize = 3;
const CFG_WRITES: u8 = 3;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
struct C {
    pages: [[Dw; CFG_DWS]; 2],
    /// The sequence number each write was given when it started.
    seqs: [u32; CFG_WRITES as usize + 1],
    /// (page, next step, write): step 0 is the erase, 1..=3 the programs.
    writing: Option<(u8, u8, u8)>,
    next_write: u8,
    last_done: Option<u8>,
    powered: bool,
}

fn cfg_image(w: u8, seq: u32) -> [u8; CFG_DWS * 8] {
    let mut out = [0u8; CFG_DWS * 8];
    let payload = [w; 4];
    let n = STORE.encode(seq, &payload, &mut out).expect("fits");
    assert_eq!(n, CFG_DWS * 8);
    out
}

fn cfg_page_bytes(c: &C, p: usize) -> [u8; CFG_DWS * 8] {
    let mut out = [0xFF; CFG_DWS * 8];
    for (i, dw) in c.pages[p].iter().enumerate() {
        let b = match *dw {
            Dw::Erased => [0xFF; 8],
            Dw::Prog { w, i: k } => dw_bytes(&cfg_image(w, c.seqs[w as usize]), k as usize),
            Dw::Torn => TORN,
        };
        out[i * 8..i * 8 + 8].copy_from_slice(&b);
    }
    out
}

fn cfg_copies(c: &C) -> [Option<StoreCopy>; 2] {
    [STORE.decode(&cfg_page_bytes(c, 0)), STORE.decode(&cfg_page_bytes(c, 1))]
}

/// The write whose copy is the newest valid one, from its payload.
fn cfg_newest_write(c: &C) -> Option<u8> {
    let copies = cfg_copies(c);
    let i = cfgstore::newest(copies)?;
    let page = cfg_page_bytes(c, i);
    let payload = STORE.payload(&page, &copies[i].expect("newest is valid"));
    Some(payload[0])
}

#[derive(Clone, Copy, Debug)]
enum CE {
    Start,
    Step,
    PowerCut,
    Boot,
}

struct ConfigModel;

impl Machine for ConfigModel {
    type State = C;
    type Event = CE;

    fn initial(&self) -> Vec<C> {
        vec![C {
            pages: [[Dw::Erased; CFG_DWS]; 2],
            seqs: [0; CFG_WRITES as usize + 1],
            writing: None,
            next_write: 1,
            last_done: None,
            powered: true,
        }]
    }

    fn events(&self, c: &C) -> Vec<CE> {
        if !c.powered {
            return vec![CE::Boot];
        }
        match c.writing {
            Some(_) => vec![CE::Step, CE::PowerCut],
            None if c.next_write <= CFG_WRITES => vec![CE::Start],
            None => vec![],
        }
    }

    fn step(&self, c: &C, e: &CE) -> C {
        let mut n = *c;
        match e {
            CE::Start => {
                let t = cfgstore::target(cfg_copies(c));
                n.seqs[c.next_write as usize] = t.seq;
                n.writing = Some((t.page as u8, 0, c.next_write));
            }
            CE::Step => {
                let (p, step, w) = c.writing.expect("writing");
                let p = p as usize;
                if step == 0 {
                    n.pages[p] = [Dw::Erased; CFG_DWS];
                } else {
                    let i = step as usize - 1;
                    assert_eq!(n.pages[p][i], Dw::Erased, "programmed over a non-erased double word");
                    n.pages[p][i] = Dw::Prog { w, i: i as u8 };
                }
                if step as usize == CFG_DWS {
                    n.writing = None;
                    n.last_done = Some(w);
                    n.next_write += 1;
                } else {
                    n.writing = Some((p as u8, step + 1, w));
                }
            }
            CE::PowerCut => {
                let (p, step, _) = c.writing.expect("writing");
                let p = p as usize;
                if step == 0 {
                    n.pages[p] = [Dw::Torn; CFG_DWS];
                } else {
                    n.pages[p][step as usize - 1] = Dw::Torn;
                }
                n.writing = None;
                n.next_write += 1;
                n.powered = false;
            }
            CE::Boot => n.powered = true,
        }
        n
    }

    fn check(&self, c: &C) -> Result<(), String> {
        let newest = cfg_newest_write(c);
        match (c.last_done, newest) {
            (None, None) => Ok(()),
            (Some(d), Some(w)) if d == w => Ok(()),
            (d, w) => Err(format!("last completed write {d:?}, but the store reads {w:?}")),
        }
    }
}

#[test]
fn the_config_store_survives_a_cut_at_every_step() {
    let m = ConfigModel;
    explore(&m)
        .assert_ok(&m)
        .assert_some(|c| c.last_done == Some(CFG_WRITES), "every write completes on some path")
        .assert_some(
            |c| c.pages.iter().flatten().any(|d| *d == Dw::Torn) && c.last_done.is_some(),
            "a torn page next to a good one",
        );
}

// ----------------------------------------------------------------- log ring

const PAGES: usize = 3;
const PER_PAGE: usize = 2;
const SLOTS: usize = PAGES * PER_PAGE;
const DWS: usize = RECORD_LEN / 8;
const APPENDS: u8 = 9;
const RING: Ring = Ring {
    slots: SLOTS,
    per_page: PER_PAGE,
};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
struct L {
    slots: [[Dw; DWS]; SLOTS],
    /// Sequence number and boot each append was given.
    stamps: [(u32, u16); APPENDS as usize + 1],
    head: Head,
    /// (slot, next step, append): step 0 is the page erase if the plan has
    /// one, then 1..=8 the double words.
    writing: Option<(u8, u8, u8, bool)>,
    next: u8,
    /// The last append that completed and the last one torn.
    last_done: Option<u8>,
    powered: bool,
}

fn record_image(stamp: (u32, u16), w: u8) -> [u8; RECORD_LEN] {
    Record {
        event: Event::new(Kind::Note, u16::from(w), [u32::from(w), 0, 0, 0]),
        seq: stamp.0,
        uptime_s: 1,
        boot: stamp.1,
    }
    .encode()
}

fn slot_bytes(l: &L, s: usize) -> [u8; RECORD_LEN] {
    let mut out = [0xFF; RECORD_LEN];
    for (i, dw) in l.slots[s].iter().enumerate() {
        let b = match *dw {
            Dw::Erased => [0xFF; 8],
            Dw::Prog { w, i: k } => dw_bytes(&record_image(l.stamps[w as usize], w), k as usize),
            Dw::Torn => TORN,
        };
        out[i * 8..i * 8 + 8].copy_from_slice(&b);
    }
    out
}

fn probe(l: &L, s: usize) -> Slot {
    Record::probe(&slot_bytes(l, s))
}

fn valid_seqs(l: &L) -> Vec<(u32, u8)> {
    (0..SLOTS)
        .filter_map(|s| Record::decode(&slot_bytes(l, s)).map(|r| (r.seq, r.event.code as u8)))
        .collect()
}

#[derive(Clone, Copy, Debug)]
enum LE {
    Append,
    Step,
    PowerCut,
    Boot,
}

struct RingModel;

impl Machine for RingModel {
    type State = L;
    type Event = LE;

    fn initial(&self) -> Vec<L> {
        let mut l = L {
            slots: [[Dw::Erased; DWS]; SLOTS],
            stamps: [(0, 0); APPENDS as usize + 1],
            head: Head {
                slot: 0,
                next_seq: 0,
                boot: 0,
                count: 0,
            },
            writing: None,
            next: 1,
            last_done: None,
            powered: true,
        };
        l.head = RING.locate(|s| probe(&l, s));
        vec![l]
    }

    fn events(&self, l: &L) -> Vec<LE> {
        if !l.powered {
            return vec![LE::Boot];
        }
        match l.writing {
            Some(_) => vec![LE::Step, LE::PowerCut],
            None if l.next <= APPENDS => vec![LE::Append],
            None => vec![],
        }
    }

    fn step(&self, l: &L, e: &LE) -> L {
        let mut n = *l;
        match e {
            LE::Append => {
                let a = RING.plan(&l.head, |s| probe(l, s));
                n.stamps[l.next as usize] = (l.head.next_seq, l.head.boot);
                n.writing = Some((a.slot as u8, if a.erase_page.is_some() { 0 } else { 1 }, l.next, a.erase_page.is_some()));
                // The head moves on as the plan says; a cut before the record
                // is written leaves it for the boot to find again.
                n.head = RING.advance(&l.head, &a);
            }
            LE::Step => {
                let (slot, step, w, erase) = l.writing.expect("writing");
                let slot = slot as usize;
                if step == 0 {
                    let page = RING.page_of(slot);
                    for s in page * PER_PAGE..(page + 1) * PER_PAGE {
                        n.slots[s] = [Dw::Erased; DWS];
                    }
                } else {
                    let i = step as usize - 1;
                    assert_eq!(n.slots[slot][i], Dw::Erased, "programmed over a non-erased double word");
                    n.slots[slot][i] = Dw::Prog { w, i: i as u8 };
                }
                if step as usize == DWS {
                    n.writing = None;
                    n.last_done = Some(w);
                    n.next += 1;
                } else {
                    n.writing = Some((slot as u8, step + 1, w, erase));
                }
            }
            LE::PowerCut => {
                let (slot, step, _, _) = l.writing.expect("writing");
                let slot = slot as usize;
                if step == 0 {
                    let page = RING.page_of(slot);
                    for s in page * PER_PAGE..(page + 1) * PER_PAGE {
                        n.slots[s] = [Dw::Torn; DWS];
                    }
                } else {
                    n.slots[slot][step as usize - 1] = Dw::Torn;
                }
                n.writing = None;
                n.next += 1;
                n.powered = false;
            }
            LE::Boot => {
                n.powered = true;
                n.head = RING.locate(|s| probe(&n, s));
            }
        }
        n
    }

    fn check(&self, l: &L) -> Result<(), String> {
        let seqs = valid_seqs(l);
        for (i, a) in seqs.iter().enumerate() {
            if seqs[i + 1..].iter().any(|b| b.0 == a.0) {
                return Err(format!("sequence {} appears twice", a.0));
            }
            if a.0 >= l.head.next_seq {
                return Err(format!("record {} is not behind the head ({})", a.0, l.head.next_seq));
            }
        }
        if let Some(d) = l.last_done {
            // The last completed append is readable unless a later append's
            // erase took its page (it cannot: a page is erased only when the
            // ring wraps onto it, three pages later) or tore it.
            let present = seqs.iter().any(|&(_, w)| w == d);
            let later_started = l.next > d + 1 || l.writing.is_some();
            if !present && !later_started {
                return Err(format!("append {d} completed but is gone"));
            }
            if let Some(&(newest_seq, newest_w)) = seqs.iter().max_by_key(|x| x.0) {
                if newest_w < d && present {
                    return Err(format!("append {newest_w} (seq {newest_seq}) reads as newer than {d}"));
                }
            }
        }
        Ok(())
    }
}

#[test]
fn the_log_ring_survives_a_cut_at_every_step_and_wraps() {
    let m = RingModel;
    explore(&m)
        .assert_ok(&m)
        .assert_some(|l| l.last_done == Some(APPENDS), "all appends complete on some path, past a wrap")
        .assert_some(
            |l| l.slots.iter().any(|s| s.iter().any(|d| *d == Dw::Torn)) && l.last_done.is_some(),
            "a torn record next to good ones",
        )
        .assert_some(|l| l.head.boot >= 3, "two cuts and two boots on one path");
}
