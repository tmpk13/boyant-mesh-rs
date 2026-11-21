//! The GNSS task. Being written.

use crate::shared::{GNSS_DONE, GNSS_JOB};

#[embassy_executor::task]
pub async fn gnss_task() {
    loop {
        let _ = GNSS_JOB.wait().await;
        GNSS_DONE.signal(false);
    }
}
