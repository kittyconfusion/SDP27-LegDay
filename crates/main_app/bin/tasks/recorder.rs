//! Recording mode: read the sensors at 225 Hz and save every frame to the SD card
//!
//! Two tasks split the work, one per core, so a slow SD card can never stall the sensors:
//!
//!   capture (core 0)   reads the IMUs + pressure sensors, runs the quaternion fusion,
//!                      watches the RECORD switch and drives the LED / 7-seg display
//!
//!   writer  (core 1)   owns the SD card. Creates the numbered .LEG file, writes the
//!                      frames in 12 kB blocks and closes the file when the take ends
//!
//! capture talks to writer through the REQUESTS queue (Start, Frame, Frame, ... Stop),
//! and writer answers every Start / Stop through REPLY with the file number or an error
//!
//! If anything goes wrong (SD error, full queue, an IMU that goes quiet for a full second)
//! the take is closed cleanly, the reason is appended to LOGS/RECORDER.TXT on the card,
//! and the board shows 8888 with a blinking LED until it gets reset

use super::imu_watch::ImuWatch;
use crate::bin::{
    board,
    gpio_controller::RecordingGPIO,
    sd_controller::SdController,
    sensors::{
        SensorReader,
        config::{IMU_LAYOUT, SAMPLE_HZ},
        frame::{self, SensorFrame},
        imu::SharedI2c,
        sample::{ImuError, ImuReading},
    },
};
use alloc::string::String;
use core::{
    fmt::Write as _,
    sync::atomic::{AtomicBool, Ordering},
};
use embassy_sync::{
    blocking_mutex::raw::CriticalSectionRawMutex, channel::Channel, signal::Signal,
};
use embassy_time::{Duration, Instant, Timer};
use esp_hal::{
    Async,
    delay::Delay,
    gpio::{Input, Level, Output},
    i2c::master::Error as I2cError,
    spi::master::Spi,
};
use legday_core::{fused::FusedFrame, leg_file::RecordingBlock};
use legday_fusion::frame::FrameFusion;
use log::{error, info};
use static_cell::ConstStaticCell;

// ================================ MESSAGES BETWEEN THE TWO TASKS =================================

// Everything capture can ask the writer to do
// One take is always: Start, a bunch of Frames, then Stop
enum Request {
    Start,
    Frame(SensorFrame),

    // Ends the take. The text is the stop reason + miss counts that get saved to the card log
    Stop(String),

    // The IMUs never came up, so there is no file to open. Only the report gets saved
    InitFault(String),
}

// About one second of frames can wait in here while the card is busy
// Stop travels through the SAME queue, so it always arrives after the last frame of the take
static REQUESTS: Channel<CriticalSectionRawMutex, Request, { SAMPLE_HZ as usize }> = Channel::new();

// The writer's answer to Start and Stop: the file number, or Err if the card failed
static REPLY: Signal<CriticalSectionRawMutex, Result<u16, ()>> = Signal::new();

// Sent once at boot: true if the card mounted and the file scan worked
static MEDIA_READY: Signal<CriticalSectionRawMutex, bool> = Signal::new();

// Set by the writer when a block write fails mid-take, so capture knows to stop the take
static WRITE_FAILED: AtomicBool = AtomicBool::new(false);

// The 12 kB block that frames get packed into before each SD write
// It lives in static memory instead of on the writer task's stack
static BLOCK: ConstStaticCell<RecordingBlock> = ConstStaticCell::new(RecordingBlock::new());

// =============================== IMU DROPOUT COUNTERS AND REPORTS ================================

// How many times one IMU had nothing for us during the current take
#[derive(Default)]
struct PollMisses {
    // We polled, but the IMU had no new sample yet. A few of these per take are normal
    not_ready: u32,

    // The I2C transfer itself failed. These should stay at ZERO on healthy wiring
    bus_errors: u32,
    last_bus_error: Option<I2cError>,
}

// Prints the counters over serial at the end of a take. Slots without any misses are skipped
fn log_misses(misses: &[PollMisses; IMU_LAYOUT.len()]) {
    for (slot, counts) in misses.iter().enumerate() {
        if counts.not_ready != 0 || counts.bus_errors != 0 {
            info!(
                "Slot {slot} {:?}: {} polls without new data, {} I2C errors, last I2C error {:?}",
                IMU_LAYOUT[slot].slot, counts.not_ready, counts.bus_errors, counts.last_bus_error
            );
        }
    }
}

// Builds the text that goes into LOGS/RECORDER.TXT for one take: why it ended, the last
// sequence number, and one extra line for every IMU slot that missed anything
fn stop_report(event: &str, sequence: u32, misses: &[PollMisses; IMU_LAYOUT.len()]) -> String {
    let mut report = alloc::format!("{event} seq={sequence}");

    for (slot, counts) in misses.iter().enumerate() {
        if counts.not_ready != 0 || counts.bus_errors != 0 {
            let _ = write!(
                report,
                "\n  slot={slot} {:?} {:?} 0x{:02x} not_ready={} bus_errors={} last_bus_error={:?}",
                IMU_LAYOUT[slot].slot,
                IMU_LAYOUT[slot].bus,
                IMU_LAYOUT[slot].address,
                counts.not_ready,
                counts.bus_errors,
                counts.last_bus_error
            );
        }
    }

    report
}

// Appends one entry to the card log. Only the writer task calls this, and NEVER while
// frames are being written, so logging can't slow down a take
fn save_diagnostic(sd: &SdController, name: &str, report: &str) {
    let entry = alloc::format!(
        "uptime_ms={} file={name} {report}\n",
        Instant::now().as_millis()
    );

    if let Err(error) = sd.append_diagnostic(&entry) {
        error!("Could not append LOGS/RECORDER.TXT: {error:?}");
    }
}

// ================================== SD WRITER TASK (CORE 1) ==================================

#[embassy_executor::task]
pub async fn writer(mut spi: Spi<'static, Async>, mut cs: Output<'static>, delay: Delay) {
    use embedded_hal::spi::SpiBus;

    // An SD card needs at least 74 clock pulses with CS held HIGH before it listens to SPI
    // Give it 500 ms to power up, then send 128 clocks (16 bytes of 0xFF) to be safe
    cs.set_high();
    Timer::after_millis(500).await;

    if SpiBus::write(&mut spi, &[0xff; 16])
        .and_then(|_| SpiBus::flush(&mut spi))
        .is_err()
    {
        error!("SD power-up clock sequence failed");
        MEDIA_READY.signal(false);
        return;
    }

    // Find the highest numbered file already on the card so we never overwrite a recording
    // u16::MAX means the scan failed (no card, bad format, etc.)
    let mut sd = SdController::new(spi, cs, delay);
    let mut highest = sd.find_highest_numerical_file();
    MEDIA_READY.signal(highest != u16::MAX);

    if highest == u16::MAX {
        save_diagnostic(&sd, "-", "SD_SCAN");
        return;
    }

    // The card was brought up at 400 kHz. Now that it's mounted, speed up to 1 MHz for the data
    sd.set_recording_transfer_clock();
    let block = BLOCK.take();

    // One pass of this loop = one take = one .LEG file
    loop {
        // Wait for the switch to turn on. The only other message that can show up here is
        // the IMU startup fault, which we log before giving up
        match REQUESTS.receive().await {
            Request::InitFault(report) => {
                save_diagnostic(&sd, "-", &report);
                REPLY.signal(Err(()));
                return;
            }
            Request::Start => {}
            _ => unreachable!(),
        }

        // Pick the next file number. The display only has four digits and 8888 is our
        // fault code, so we skip 8888 and stop at 9999
        let number = if highest == 8887 {
            8889
        } else {
            highest.saturating_add(1)
        };

        if number > 9999 {
            error!("SD directory unavailable or four-digit filenames exhausted");
            save_diagnostic(&sd, "-", "FILE_NUMBERS_EXHAUSTED");
            REPLY.signal(Err(()));
            return;
        }

        // Create the file and write its 16-byte header BEFORE telling capture we're ready
        // That way a solid LED means the file really does exist on the card
        let name = alloc::format!("{number}.LEG");
        let file = match sd.create_recording(&name) {
            Ok(file) => file,
            Err(error) => {
                error!("Cannot start {name}: {error:?}");
                save_diagnostic(&sd, &name, &alloc::format!("SD_OPEN {error:?}"));
                REPLY.signal(Err(()));
                return;
            }
        };

        info!("Recording started: {name}");
        REPLY.signal(Ok(number));

        // Pack frames into the block until capture sends Stop. `flush` is true when the block
        // is full, or when Stop arrives and a partly filled block still has to go out
        //
        // After a write error we stop writing but KEEP emptying the queue until Stop shows up,
        // so capture never gets stuck waiting on us
        let mut sd_error = String::new();
        let mut report = loop {
            let request = REQUESTS.receive().await;

            let flush = match &request {
                Request::Frame(frame) if sd_error.is_empty() => block.push(frame),
                Request::Frame(_) => false,
                Request::Stop(_) => sd_error.is_empty(),
                _ => unreachable!(),
            };

            if flush
                && let Some(bytes) = block.take()
                && let Err(error) = file.append_block(bytes)
            {
                error!("SD write failed in {name}: {error:?}");
                let _ = write!(sd_error, " SD_WRITE {error:?}");
                WRITE_FAILED.store(true, Ordering::Release);
            }

            if let Request::Stop(report) = request {
                break report;
            }
        };

        // Close the file, then add this take to the card log with any SD errors attached
        if let Err(error) = file.close() {
            error!("Closing {name} failed: {error:?}");
            let _ = write!(sd_error, " SD_CLOSE {error:?}");
        }

        report.push_str(&sd_error);
        save_diagnostic(&sd, &name, &report);

        // An SD error ends the writer for good. Capture sees the Err and shows the fault
        if !sd_error.is_empty() {
            REPLY.signal(Err(()));
            return;
        }

        highest = number;
        info!("SD file closed: {name}");
        REPLY.signal(Ok(number));
    }
}

// ============================== SENSOR CAPTURE TASK (CORE 0) ===============================

// The dead end for every recorder fault: flag the error, show 8888 and blink the LED forever
// The only way out is a reset, after checking the serial log or LOGS/RECORDER.TXT
async fn fault(gpio: &mut RecordingGPIO) -> ! {
    error!("Recorder fault. Inspect the log and reset after correcting the fault.");
    *crate::SD_STATUS.lock().await = crate::SdStatus::Disabled;
    crate::GPIO_STATUS.lock().await.error_state = true;
    gpio.update_display(8888).await;

    loop {
        gpio.set_recording_light(Level::High);
        Timer::after_millis(200).await;
        gpio.set_recording_light(Level::Low);
        Timer::after_millis(200).await;
    }
}

#[embassy_executor::task]
pub async fn capture(
    mut sensors: SensorReader<'static>,
    bus: &'static SharedI2c,
    switch: Input<'static>,
    led: Output<'static>,
) {
    // Bring up the display and the IMUs. Each IMU gets up to three tries (see sensors/imu.rs)
    let mut gpio = RecordingGPIO::new(bus, led).await;
    let init = sensors.initialize().await;

    for (slot, status) in init.iter().enumerate() {
        info!("IMU slot {slot} initialization: {status:?}");
    }

    // No SD card, no recording
    if !MEDIA_READY.wait().await {
        fault(&mut gpio).await;
    }

    // Every required IMU has to be up before we allow a take. If one is missing, save
    // which one (and why) to the card log so it can be read back later, then fault
    if !sensors.all_required_imus_initialized() {
        let mut report = String::from("IMU_INIT");

        for (slot, result) in init.iter().enumerate() {
            let assignment = IMU_LAYOUT[slot];
            let _ = write!(
                report,
                "\n  slot={slot} {:?} {:?} 0x{:02x} {result:?}",
                assignment.slot, assignment.bus, assignment.address
            );
        }

        REQUESTS.send(Request::InitFault(report)).await;
        let _ = REPLY.wait().await;
        fault(&mut gpio).await;
    }

    // 0000 on the display = ready and waiting for the switch
    info!("Recorder ready. Set switch OFF, then ON to start.");
    gpio.update_display(0).await;

    // One quaternion filter per IMU (0.1 is the Madgwick gain). They keep running between
    // takes, so the orientation has already settled by the time a take starts
    let mut fusion = FrameFusion::new(0.1);

    // Frame counter. It keeps counting across takes and is NOT reset for each file
    let mut sequence = 0u32;
    let mut recording = false;

    // IMU dropout tracking, both cleared at the start of every take
    let mut watch = ImuWatch::default();
    let mut misses = IMU_LAYOUT.map(|_| PollMisses::default());

    // Switch debounce. `armed` only turns true once we have seen the switch OFF, so a switch
    // left ON (or a floating pin) at power-up can't start a file all by itself
    let mut armed = false;
    let mut candidate = false; // the switch level we are currently timing
    let mut since = Instant::now(); // when the switch last changed

    // Loop timing: one pass every 1/225 s
    let period = Duration::from_hz(SAMPLE_HZ);
    let mut deadline = Instant::now();

    loop {
        // ----------------- 1. Check the RECORD switch ----------------------

        // A new level only counts after it has held still for 30 ms
        let now = Instant::now();
        let on = switch.level() == board::SELECTED.recording_switch.active_level;

        if on != candidate {
            candidate = on;
            since = now;
        } else if now - since >= Duration::from_millis(30) {
            if !on && !armed {
                armed = true;
                info!("Recording switch OFF detected. Next ON starts a file.");
            }

            // The switch flipped: ask the writer to open or close the file, then wait for
            // its answer. No frames are lost while we wait, because on Start the take has
            // not begun yet and on Stop it is already over
            if armed && on != recording {
                REQUESTS
                    .send(if on {
                        Request::Start
                    } else {
                        Request::Stop(stop_report("SWITCH_OFF", sequence.wrapping_sub(1), &misses))
                    })
                    .await;

                let Ok(number) = REPLY.wait().await else {
                    fault(&mut gpio).await
                };

                *crate::SD_STATUS.lock().await = crate::SdStatus::Recording {
                    file_num: u32::from(number),
                    is_active: on,
                };

                recording = on;
                watch = ImuWatch::default();

                if on {
                    misses = IMU_LAYOUT.map(|_| PollMisses::default());
                } else {
                    log_misses(&misses);
                }

                // Solid LED + the file number on the display = the take is running
                gpio.set_recording_light(if on { Level::High } else { Level::Low });
                gpio.update_display(number).await;
            }
        }

        // -------------- 2. Read the sensors and fill in the quaternions -------------------------

        // read -> pack into the 120-byte frame -> add the quaternions -> pack again
        // This runs ALL the time, not just during a take, so the latest frame is always fresh
        let sample = sensors.read().await;
        let mut fused = FusedFrame::decode_le(&frame::encode(&sample, sequence));
        fusion.update(&mut fused);
        let bytes = fused.encode_le();
        sequence = sequence.wrapping_add(1);
        *crate::LATEST_SENSOR_FRAME.lock().await = Some(bytes);

        // ------------ 3. During a take: count misses, catch dropouts, queue the frame ----------------

        if recording {
            for (counts, reading) in misses.iter_mut().zip(&sample.imus) {
                match reading {
                    ImuReading::NotReady => counts.not_ready += 1,
                    ImuReading::Failed(ImuError::Bus(error)) => {
                        counts.bus_errors += 1;
                        counts.last_bus_error = Some(*error);
                    }
                    _ => {}
                }
            }

            // Has any required IMU gone a full second without fresh data? (bit n = slot n)
            let overdue = watch.overdue(
                sample.read_started_us,
                sample.fresh_imu_mask(),
                crate::ACQUISITION_MODE.enabled_imu_mask(),
            );

            for (slot, assignment) in IMU_LAYOUT.iter().enumerate() {
                if overdue & (1 << slot) != 0 {
                    error!(
                        "No fresh {:?} (slot {slot}, {:?} 0x{:02x}) for 1 s at sequence {}. Latest poll: {:?}",
                        assignment.slot,
                        assignment.bus,
                        assignment.address,
                        sequence.wrapping_sub(1),
                        sample.imus[slot]
                    );
                }
            }

            // Hand the frame to the writer. try_send never waits: if the queue is full,
            // the card has fallen about a second behind and this take is over
            let writer_failed = WRITE_FAILED.load(Ordering::Acquire);
            let queue_full = !writer_failed && REQUESTS.try_send(Request::Frame(bytes)).is_err();
            let media_failed = writer_failed || queue_full;

            if media_failed {
                error!(
                    "Recording interrupted by SD failure or a full frame queue at sequence {}",
                    sequence.wrapping_sub(1)
                );
            }

            // Either problem ends the take. Tell the writer why, wait until the file is
            // closed (so everything recorded up to here is kept), then fault
            if media_failed || overdue != 0 {
                let mut reason = String::new();

                if overdue != 0 {
                    let _ = write!(reason, "IMU_STALE mask=0x{overdue:02x}");

                    for (slot, reading) in sample.imus.iter().enumerate() {
                        if overdue & (1 << slot) != 0 {
                            let _ = write!(reason, " slot{slot}_last_poll={reading:?}");
                        }
                    }
                }

                if queue_full {
                    reason.push_str(" QUEUE_FULL");
                }

                if writer_failed {
                    reason.push_str(" WRITER_FAILED");
                }

                let report = stop_report(reason.trim_start(), sequence.wrapping_sub(1), &misses);
                REQUESTS.send(Request::Stop(report)).await;
                let _ = REPLY.wait().await;
                log_misses(&misses);
                fault(&mut gpio).await;
            }
        }

        // ------------------- 4. Sleep until the next sample is due ---------------------------

        // If we fell behind (opening a file takes a while), restart the schedule from
        // now instead of racing through a burst of reads to catch up
        deadline += period;

        if deadline < Instant::now() {
            deadline = Instant::now();
        }

        Timer::at(deadline).await;
    }
}
