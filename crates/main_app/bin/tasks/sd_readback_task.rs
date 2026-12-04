use crate::RING_SIZE;
use crate::bin::sensors::frame::SensorFrame;
use crate::bin::tasks::shared_status::{GpioStatus, ReadbackPhase, SdStatus};
use alloc::string::String;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::mutex::Mutex;
use embassy_time::Timer;
use ringbuffer::ConstGenericRingBuffer;

// Read back a single file
#[embassy_executor::task]
pub async fn sd_readback_loop(
    gpio_status: &'static Mutex<CriticalSectionRawMutex, GpioStatus>,
    sd_status: &'static Mutex<CriticalSectionRawMutex, SdStatus>,
    buffer: &'static Mutex<CriticalSectionRawMutex, ConstGenericRingBuffer<SensorFrame, RING_SIZE>>,
) {
    loop {
        /*
        // Wait until we have a file to read
        let file_name = loop {
            {
                let mut sd_guard = sd_status.lock().await;
                if let SdStatus::Readback {
                    file_name,
                    phase: ReadbackPhase::StartInitiated,
                    time_left: _,
                } = *sd_guard
                {
                    *sd_guard = SdStatus::Readback {
                        file_name,
                        phase: ReadbackPhase::Reading,
                        time_left: 1,
                    };
                    break file_name;
                }
            }
            Timer::after_millis(100).await;
        };
        */
    }
}
