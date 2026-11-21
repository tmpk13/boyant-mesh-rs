//! Where things live in the STM32WLE5JC's 256 KB of flash.
//!
//! 128 pages of 2 KB (RM0461 section 3.3.1). The application owns the low
//! pages; the firmware writes the top twenty itself. `firmware/memory.x`
//! gives the linker the same application length, and a test below reads
//! that file so the two cannot drift apart.

pub const FLASH_BASE: u32 = 0x0800_0000;
pub const PAGE_LEN: u32 = 2048;
pub const PAGES: u32 = 128;

/// The flash programs 64-bit double words, each with its own ECC (RM0461
/// section 3.3.3): a record is written in units of this, and a double word
/// can be programmed once between erases.
pub const DOUBLE_WORD: usize = 8;

/// Pages 0 to 107 hold the application.
pub const APP_PAGES: u32 = 108;

/// Two copies of the config, written alternately.
pub const CONFIG_PAGES: [u32; 2] = [108, 109];

/// Two copies of the cutdown key and its command counter.
pub const KEY_PAGES: [u32; 2] = [110, 111];

/// The event log ring.
pub const LOG_FIRST_PAGE: u32 = 112;
pub const LOG_PAGES: u32 = 16;

pub const fn page_addr(page: u32) -> u32 {
    FLASH_BASE + page * PAGE_LEN
}

/// The address of the event log ring and its length in bytes.
pub const LOG_ADDR: u32 = page_addr(LOG_FIRST_PAGE);
pub const LOG_LEN: u32 = LOG_PAGES * PAGE_LEN;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_regions_tile_the_flash_without_overlap() {
        assert_eq!(CONFIG_PAGES[0], APP_PAGES);
        assert_eq!(CONFIG_PAGES[1] + 1, KEY_PAGES[0]);
        assert_eq!(KEY_PAGES[1] + 1, LOG_FIRST_PAGE);
        assert_eq!(LOG_FIRST_PAGE + LOG_PAGES, PAGES);
        assert_eq!(page_addr(108), 0x0803_6000);
        assert_eq!(page_addr(110), 0x0803_7000);
        assert_eq!(LOG_ADDR, 0x0803_8000);
        assert_eq!(LOG_ADDR + LOG_LEN, FLASH_BASE + 256 * 1024);
    }

    #[test]
    fn the_linker_script_gives_the_application_exactly_its_pages() {
        let script = include_str!("../../firmware/memory.x");
        let line = script
            .lines()
            .find(|l| l.trim_start().starts_with("FLASH"))
            .expect("memory.x has a FLASH line");
        let kb = APP_PAGES * PAGE_LEN / 1024;
        assert!(line.contains("ORIGIN = 0x08000000"), "{line}");
        assert!(line.contains(&std::format!("LENGTH = {kb}K")), "{line}");
    }
}
