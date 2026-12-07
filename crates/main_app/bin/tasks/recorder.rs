//! Core 0 owns the sensors and switch. Core 1 owns the FAT file from open to close.
use crate::bin::{
    board,
    gpio_controller::RecordingGPIO,
    sd_controller::SdController,
    sensors::{
        SensorReader,
        config::SAMPLE_HZ,
        frame::{self, SensorFrame},
        imu::SharedI2c,
    },
};
use core::sync::atomic::{AtomicBool, Ordering};
use embassy_sync::{
    blocking_mutex::raw::CriticalSectionRawMutex, channel::Channel, signal::Signal,
};
use embassy_time::{Duration, Instant, Timer};
use esp_hal::{
    Async,
    delay::Delay,
    gpio::{Input, Level, Output},
    spi::master::Spi,
};
use legday_core::{fused::FusedFrame, leg_file::RecordingBlock};
use legday_fusion::frame::FrameFusion;
use log::{error, info};
use static_cell::ConstStaticCell;

enum Request {
    Start,
    Frame(SensorFrame),
    Stop,
}

// About one second of slack while the card is busy. Stop follows the last queued frame.
static REQUESTS: Channel<CriticalSectionRawMutex, Request, { SAMPLE_HZ as usize }> = Channel::new();
static REPLY: Signal<CriticalSectionRawMutex, Result<u16, ()>> = Signal::new();
static MEDIA_READY: Signal<CriticalSectionRawMutex, bool> = Signal::new();
static WRITE_FAILED: AtomicBool = AtomicBool::new(false);
static BLOCK: ConstStaticCell<RecordingBlock> = ConstStaticCell::new(RecordingBlock::new());

#[embassy_executor::task]
pub async fn writer(mut spi: Spi<'static, Async>, mut cs: Output<'static>, delay: Delay) {
    use embedded_hal::spi::SpiBus;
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
    let mut sd = SdController::new(spi, cs, delay);
    let mut highest = sd.find_highest_numerical_file();
    MEDIA_READY.signal(highest != u16::MAX);
    if highest == u16::MAX {
        return;
    }
    sd.set_recording_transfer_clock();
    let block = BLOCK.take();
    loop {
        let Request::Start = REQUESTS.receive().await else {
            unreachable!()
        };

        // Four display digits, with 8888 reserved for faults.
        let number = if highest == 8887 {
            8889
        } else {
            highest.saturating_add(1)
        };
        if number > 9999 {
            error!("SD directory unavailable or four-digit filenames exhausted");
            REPLY.signal(Err(()));
            return;
        }
        let name = alloc::format!("{number}.LEG");
        let file = match sd.create_recording(&name) {
            Ok(file) => file,
            Err(error) => {
                error!("Cannot start {name}: {error:?}");
                REPLY.signal(Err(()));
                return;
            }
        };
        info!("Recording started: {name}");
        REPLY.signal(Ok(number));
        let mut failed = false;
        loop {
            let request = REQUESTS.receive().await;
            let stopping = matches!(request, Request::Stop);
            let flush = match request {
                Request::Frame(frame) if !failed => block.push(&frame),
                Request::Frame(_) => false,
                Request::Stop => !failed,
                Request::Start => unreachable!(),
            };
            if flush
                && let Some(bytes) = block.take()
                && let Err(error) = file.append_block(bytes)
            {
                error!("SD write failed in {name}: {error:?}");
                failed = true;
                WRITE_FAILED.store(true, Ordering::Release);
            }
            if stopping {
                break;
            }
        }
        if let Err(error) = file.close() {
            error!("Closing {name} failed: {error:?}");
            failed = true;
        }
        if failed {
            REPLY.signal(Err(()));
            return;
        }
        highest = number;
        info!("SD file closed: {name}");
        REPLY.signal(Ok(number));
    }
}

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
    let mut gpio = RecordingGPIO::new(bus, led).await;
    for (slot, status) in sensors.initialize().await.iter().enumerate() {
        info!("IMU slot {slot} initialization: {status:?}");
    }
    if !sensors.all_required_imus_initialized() || !MEDIA_READY.wait().await {
        fault(&mut gpio).await;
    }
    info!("Recorder ready. Set switch OFF, then ON to start.");
    gpio.update_display(0).await;
    let mut fusion = FrameFusion::new(0.1);
    let mut sequence = 0u32;
    let mut recording = false;
    let mut armed = false;
    let mut candidate = false;
    let mut since = Instant::now();
    let period = Duration::from_hz(SAMPLE_HZ);
    let mut deadline = Instant::now();
    loop {
        let now = Instant::now();
        let on = switch.level() == board::SELECTED.recording_switch.active_level;
        if on != candidate {
            candidate = on;
            since = now;
        } else if now - since >= Duration::from_millis(30) {
            if !on {
                armed = true;
            }
            if armed && on != recording {
                REQUESTS
                    .send(if on { Request::Start } else { Request::Stop })
                    .await;
                let Ok(number) = REPLY.wait().await else {
                    fault(&mut gpio).await
                };
                *crate::SD_STATUS.lock().await = crate::SdStatus::Recording {
                    file_num: u32::from(number),
                    is_active: on,
                };
                recording = on;
                gpio.set_recording_light(if on { Level::High } else { Level::Low });
                gpio.update_display(number).await;
            }
        }

        let sample = sensors.read().await;
        let mut fused = FusedFrame::decode_le(&frame::encode(&sample, sequence));
        fusion.update(&mut fused);
        let bytes = fused.encode_le();
        sequence = sequence.wrapping_add(1);
        *crate::LATEST_SENSOR_FRAME.lock().await = Some(bytes);
        if recording
            && (WRITE_FAILED.load(Ordering::Acquire)
                || REQUESTS.try_send(Request::Frame(bytes)).is_err())
        {
            error!(
                "Recording interrupted by SD failure or a full frame queue at sequence {}",
                sequence.wrapping_sub(1)
            );
            REQUESTS.send(Request::Stop).await;
            let _ = REPLY.wait().await;
            fault(&mut gpio).await;
        }
        deadline += period;
        if deadline < Instant::now() {
            deadline = Instant::now();
        }
        Timer::at(deadline).await;
    }
}
