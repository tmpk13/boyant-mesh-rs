//! The status line on `DBG_TX` (LPUART1 TX on PC1, 115200 8N1): one line
//! per wake, readable with a USB serial adapter on the J202 pads when no
//! debug probe is attached.

use core::fmt::Write as _;

use embassy_stm32::mode::Blocking;
use embassy_stm32::usart::UartTx;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::mutex::Mutex;

static TX: Mutex<CriticalSectionRawMutex, Option<UartTx<'static, Blocking>>> = Mutex::new(None);

pub async fn init(tx: UartTx<'static, Blocking>) {
    *TX.lock().await = Some(tx);
}

/// Write one formatted line, cut at 160 bytes.
pub async fn line(args: core::fmt::Arguments<'_>) {
    let mut s: heapless::String<160> = heapless::String::new();
    let _ = s.write_fmt(args);
    let _ = s.push_str("\r\n");
    let mut g = TX.lock().await;
    if let Some(tx) = g.as_mut() {
        let _ = tx.blocking_write(s.as_bytes());
    }
}
