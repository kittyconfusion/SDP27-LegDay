//! Catches an IMU that goes quiet in the middle of a take
//!
//! One missed poll is normal: we poll at 225 Hz and the IMU samples at 225 Hz, so now and
//! then we ask just before its next sample is ready. What we care about is an IMU that
//! stays quiet, because a one second hole wipes out a whole classifier window

use super::super::sensors::config::IMU_COUNT;

// How long an IMU may go without fresh data before the take gets stopped
const OUTAGE_US: u64 = 1_000_000;

#[derive(Default)]
pub(super) struct ImuWatch {
    // When each IMU's current run of misses began. None = its last poll was fresh
    missing_since: [Option<u64>; IMU_COUNT],
}

impl ImuWatch {
    // Call once per frame. `fresh` and `required` are bit masks (bit n = IMU slot n)
    // Returns the same kind of mask with a bit set for every required IMU that has now
    // been quiet for OUTAGE_US or longer. Zero means everything is fine
    pub(super) fn overdue(&mut self, now_us: u64, fresh: u8, required: u8) -> u8 {
        let mut overdue = 0;

        for (slot, since) in self.missing_since.iter_mut().enumerate() {
            let bit = 1 << slot;

            if required & bit == 0 || fresh & bit != 0 {
                // Fresh data (or an IMU we don't need) clears the timer
                *since = None;
            } else if now_us - *since.get_or_insert(now_us) >= OUTAGE_US {
                // The first miss starts the timer, the later ones check how long it has run
                overdue |= bit;
            }
        }

        overdue
    }
}
