//! The config and the cutdown key in flash, two copies each (format:
//! `boyant_proto::cfgstore`).
//!
//! A copy that fails its ECC on read counts as absent, like one whose
//! checksum fails. Writes go to the page not holding the newest copy.

use boyant_proto::cfgstore::{self, Copy, Store, CONFIG_MAGIC, HEADER_LEN, KEY_MAGIC};
use boyant_proto::config::{self, Config, KeyRecord, Problems, BINARY_MAX};
use boyant_proto::flashmap::{CONFIG_PAGES, KEY_PAGES};

use crate::flash::{self, FlashError};

const CONFIG: Store = Store::new(CONFIG_MAGIC, config::VERSION);
const KEY: Store = Store::new(KEY_MAGIC, config::KEY_VERSION);

/// Bytes read from a page: the header and the longest payload either store
/// writes.
const READ_LEN: usize = HEADER_LEN + BINARY_MAX;

fn read_copy(store: &Store, page: u32, buf: &mut [u8; READ_LEN]) -> Option<Copy> {
    flash::read(flash::page_addr(page), buf).ok()?;
    store.decode(buf)
}

/// The newest valid copy's payload, copied into `out`; its length and
/// sequence number.
fn load(store: &Store, pages: [u32; 2], out: &mut [u8; READ_LEN]) -> Option<(usize, u32)> {
    let mut a = [0u8; READ_LEN];
    let mut b = [0u8; READ_LEN];
    let copies = [read_copy(store, pages[0], &mut a), read_copy(store, pages[1], &mut b)];
    let i = cfgstore::newest(copies)?;
    let copy = copies[i]?;
    let page = if i == 0 { &a } else { &b };
    let payload = store.payload(page, &copy);
    out[..payload.len()].copy_from_slice(payload);
    Some((payload.len(), copy.seq))
}

fn save(store: &Store, pages: [u32; 2], payload: &[u8]) -> Result<u32, FlashError> {
    let mut a = [0u8; READ_LEN];
    let mut b = [0u8; READ_LEN];
    let copies = [read_copy(store, pages[0], &mut a), read_copy(store, pages[1], &mut b)];
    let t = cfgstore::target(copies);
    let mut image = [0xFFu8; READ_LEN];
    let n = store.encode(t.seq, payload, &mut image).ok_or(FlashError::Alignment)?;
    let page = pages[t.page];
    flash::erase_page(page)?;
    flash::program(flash::page_addr(page), &image[..n])?;
    Ok(t.seq)
}

/// The config at boot: the newest stored copy, or the defaults. Problems
/// in a stored copy leave their keys at the default and are reported.
pub fn load_config() -> (Config, Option<u32>, Problems) {
    let mut buf = [0u8; READ_LEN];
    match load(&CONFIG, CONFIG_PAGES, &mut buf) {
        Some((len, seq)) => {
            let (cfg, problems) = Config::decode(&buf[..len]);
            (cfg, Some(seq), problems)
        }
        None => (Config::default(), None, Problems::default()),
    }
}

pub fn save_config(cfg: &Config) -> Result<u32, FlashError> {
    let mut bin = [0u8; BINARY_MAX];
    let n = cfg.encode(&mut bin);
    save(&CONFIG, CONFIG_PAGES, &bin[..n])
}

/// The cutdown key and the last accepted command counter, if a key was
/// written.
pub fn load_key() -> Option<KeyRecord> {
    let mut buf = [0u8; READ_LEN];
    let (len, _) = load(&KEY, KEY_PAGES, &mut buf)?;
    KeyRecord::decode(&buf[..len])
}

/// Store a new counter beside the key.
pub fn save_counter(key: &KeyRecord, counter: u32) -> Result<(), FlashError> {
    let rec = KeyRecord {
        key: key.key,
        counter,
    };
    save(&KEY, KEY_PAGES, &rec.encode()).map(|_| ())
}
