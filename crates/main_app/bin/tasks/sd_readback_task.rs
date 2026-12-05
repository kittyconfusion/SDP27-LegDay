use crate::bin::sd_controller::SdController;
use crate::bin::sensors::frame::SensorFrame;
use crate::bin::tasks::shared_status::{ReadbackPhase, SdStatus};
use crate::{READBACK_BATCH_SIZE, RING_SIZE};

use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::mutex::Mutex;

use embassy_time::{Duration, Ticker, Timer};
use esp_hal::{Async, delay::Delay, gpio::Output, spi::master::Spi};
use legday_core::recording::FRAMES_PER_SD_BATCH;
use log::{error, warn};
use ringbuffer::{AllocRingBuffer, ConstGenericRingBuffer, RingBuffer};

use heapless::String;

// To read back a file, both tasks in this file must be instantiated in main.rs

// To actually start playback, the shared SdStatus needs to be setup as follows:
// SdStatus is of type SdStatus::Readback
// Readback::ReadbackPhase is of type StartInitialized
// Readback::file_name is set as a valid file on the sd card
// When playback is fully complete, SdStatus::Idle will be automatically set

// sd_sensor_upload_task
// Acts like the sensor collection code, is instantiated with an InterruptExecutor
// and runs every RECORD_HZ. All it does is enqueue a single sensorframe and switch
// the active buffer if needed (because using a double buffer setup)
#[embassy_executor::task]
pub async fn sd_sensor_upload_task(
    sd_status: &'static Mutex<CriticalSectionRawMutex, SdStatus>,
    sensor_buffer: &'static Mutex<
        CriticalSectionRawMutex,
        ConstGenericRingBuffer<SensorFrame, RING_SIZE>,
    >,
    double_buffers: &'static [Mutex<CriticalSectionRawMutex, AllocRingBuffer<SensorFrame>>; 2],
    active_index: &'static Mutex<CriticalSectionRawMutex, usize>,
) {
    let mut playback_hz = 1;

    loop {
        // Wait until we start actually making a recording
        loop {
            // ReadbackPhase::Finished will be set if there is an error OR if the file is only 1 block long
            let polled_phase = get_sd_reading_phase(sd_status).await;
            if polled_phase == ReadbackPhase::Reading || polled_phase == ReadbackPhase::Finished {
                break;
            }
            Timer::after_millis(100).await;
        }

        // Figure out what the recording sensor hz was
        if let SdStatus::Readback {
            playback_hz: hz, ..
        } = &*sd_status.lock().await
        {
            playback_hz = *hz;
        }

        let mut ticker = Ticker::every(Duration::from_hz(playback_hz as u64));

        // A readback has started!
        // It is best to minimize any locking overlap to avoid potential deadlocks
        // which is why most things are checked / changed within their own scope

        loop {
            ticker.next().await;

            let mut current_index = *active_index.lock().await;

            // Swap the double buffers if need be
            let is_current_empty: bool = {
                let active_buffer = double_buffers[current_index].lock().await;
                active_buffer.is_empty()
            };
            if is_current_empty {
                // Separated out to avoid double lock
                current_index ^= 1; // Flip the bit
                *active_index.lock().await = current_index;
            }

            match double_buffers[current_index].lock().await.dequeue() {
                // Push a new sensorframe
                Some(new_frame) => {
                    sensor_buffer.lock().await.enqueue(new_frame);
                }
                // Even after swapping indexes, still nothing there
                None => {
                    // We are done with the file read, and there is no data left to upload. Perform cleanup.
                    if get_sd_reading_phase(sd_status).await == ReadbackPhase::Finished {
                        set_sd_reading_phase(sd_status, ReadbackPhase::Idle).await;
                        break;
                    } else {
                        warn!("No data found to upload despite active file reading");
                    }
                }
            };
        }

        // We are now after a recording has taken place
        // Currently there is nothing to do while we wait for a new one to take place
    }
}

// sd_readback_task
// Whenever the non-active buffer is empty, fetch more sensor data in batches.
// Detect when the file has no more to read or errors.
#[embassy_executor::task]
pub async fn sd_readback_task(
    spi: Spi<'static, Async>,
    cs: Output<'static>,
    delay: Delay,
    sd_status: &'static Mutex<CriticalSectionRawMutex, SdStatus>,
    double_buffers: &'static [Mutex<CriticalSectionRawMutex, AllocRingBuffer<SensorFrame>>; 2],
    active_index: &'static Mutex<CriticalSectionRawMutex, usize>,
) {
    let mut sd = SdController::new(spi, cs, delay);

    loop {
        // Wait until we have a file to read and then grab the file name selected
        let file_name = loop {
            if get_sd_reading_phase(sd_status).await == ReadbackPhase::StartInitiated {
                break match &*sd_status.lock().await {
                    SdStatus::Readback { file_name, .. } => file_name.clone(),
                    _ => String::new(),
                };
            }
            Timer::after_millis(200).await;
        };

        // Get file reading set up
        let (is_valid_header, _, playback_hz) = sd.get_header_information(&file_name);
        let mut file_read_length_left = sd.file_length_milli(&file_name);

        if file_read_length_left == u32::MAX || !is_valid_header {
            // Something went wrong, abort initiating readback
            set_sd_reading_phase(sd_status, ReadbackPhase::Idle).await;
            continue;
        } else {
            // We're reading!
            if let SdStatus::Readback {
                playback_hz: hz,
                time_left_ms: time,
                phase,
                ..
            } = &mut *sd_status.lock().await
            {
                *hz = playback_hz;
                *time = file_read_length_left;
                *phase = ReadbackPhase::Reading;
            } else {
                error!("We should be in SD Readback! This should never show up. Fatal crash now?");
            }
        }
        let how_often =
            Duration::from_hz((playback_hz as u64 / (READBACK_BATCH_SIZE as u64 / 4)).max(1));
        let mut ticker = Ticker::every(how_often);
        let mut file_offset = 18;

        // Let's do some sd card reading!
        loop {
            let phase = get_sd_reading_phase(sd_status).await;
            if phase == ReadbackPhase::Idle || phase == ReadbackPhase::Finished {
                // Close out file reading
                break;
            }

            let inactive_index = *active_index.lock().await ^ 1;
            {
                let mut active_buffer = double_buffers[inactive_index].lock().await;
                // Either at the beginning of the file or we have a fresh buffer to fill in
                if active_buffer.is_empty() {
                    file_offset = sd.read_sensorframes_from_file(
                        &mut active_buffer,
                        &file_name,
                        FRAMES_PER_SD_BATCH as u16,
                        file_offset,
                    );
                }
            }

            if file_offset == u32::MAX {
                set_sd_reading_phase(sd_status, ReadbackPhase::Finished).await;
            }

            // Update the amount of time left
            file_read_length_left =
                file_read_length_left.saturating_sub(how_often.as_millis() as u32);
            {
                if let SdStatus::Readback {
                    time_left_ms: time, ..
                } = &mut *sd_status.lock().await
                {
                    *time = file_read_length_left;
                }
            }

            ticker.next().await;
        }
    }
}

// Helper functions to change and compare the sd reading phase
// Makes the above code a decent bit more readable
async fn get_sd_reading_phase(
    sd_status: &'static Mutex<CriticalSectionRawMutex, SdStatus>,
) -> ReadbackPhase {
    let status = sd_status.lock().await;
    match *status {
        SdStatus::Readback { phase, .. } => phase,
        _ => {
            error!("get_sd_reading_phase called when SD Status is not readback");
            ReadbackPhase::Idle
        }
    }
}

async fn set_sd_reading_phase(
    sd_status: &'static Mutex<CriticalSectionRawMutex, SdStatus>,
    new_phase: ReadbackPhase,
) {
    let mut status = sd_status.lock().await;

    match &mut *status {
        SdStatus::Readback { phase, .. } => {
            *phase = new_phase;
        }
        _ => {
            error!("Attempted to update readback phase when SdStatus was not Readback");
        }
    }
}
