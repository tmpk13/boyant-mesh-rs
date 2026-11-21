//! The downlink task. Being written.

use crate::shared::{DOWNLINK_DONE, DOWNLINK_JOB};

#[embassy_executor::task]
pub async fn downlink_task() {
    loop {
        let _ = DOWNLINK_JOB.wait().await;
        DOWNLINK_DONE.signal(());
    }
}
