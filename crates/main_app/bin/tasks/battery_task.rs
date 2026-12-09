//! Battery monitor for the custom PCB (the protoboard has no battery divider)
//!
//! Every 5 seconds this takes a burst of 32 readings of the battery divider on D2 / GPIO5,
//! averages and filters them, and prints the voltage + estimated percentage over serial
//! The math lives in sensors/battery.rs. This file is only the task that paces it
//!
//! The battery pin sits on the same ADC as the four pressure sensors, so the two take
//! turns through a lock. We only hold it for one battery reading at a time, which keeps
//! the 225 Hz sensor loop from ever waiting long

use crate::bin::sensors::{
    SharedAdc,
    battery::{BATT_CAL_K_PPM, BatteryMonitor, BatteryStatus, REPORT_PERIOD_US},
    config::SAMPLE_HZ,
};
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, mutex::Mutex};
use embassy_time::{Duration, Instant, Timer};
use log::{info, warn};

// The most recent finished measurement. None until the first burst completes after boot
static LATEST: Mutex<CriticalSectionRawMutex, Option<BatteryStatus>> = Mutex::new(None);

// For any other task that wants the battery level later on (display, Wi-Fi, ...)
// Nothing calls this yet
pub async fn latest_battery_status() -> Option<BatteryStatus> {
    *LATEST.lock().await
}

#[embassy_executor::task]
pub async fn monitor(adc: &'static SharedAdc<'static>) {
    let mut monitor = BatteryMonitor::new();

    loop {
        // Take the ADC lock just long enough for one reading. It is released at the end
        // of this line, BEFORE any logging or sleeping
        let sense_mv = adc.lock().await.read_battery_sample_mv();
        let now = Instant::now().as_micros();

        // push_sample() returns a result only once the burst of 32 readings is complete
        if let Some(status) = monitor.push_sample(now, sense_mv) {
            *LATEST.lock().await = Some(status);

            info!(
                "Battery D2/GPIO5: ~{}%, {} mV filtered (instant {} mV; pre-K {} mV; sense {} mV; K {} ppm; charging unknown)",
                status.estimated_percent,
                status.filtered_mv,
                status.reading.battery_mv,
                status.reading.uncalibrated_mv,
                status.reading.sense_mv,
                BATT_CAL_K_PPM
            );

            if status.low_voltage_confirmed {
                warn!("LOW BATTERY: sustained low filtered voltage");
            }

            // Burst finished, rest until the next report is due
            Timer::after_micros(REPORT_PERIOD_US).await;
        } else {
            // Mid-burst: space the readings one sensor period apart, even when recording is off
            Timer::after(Duration::from_hz(SAMPLE_HZ)).await;
        }
    }
}
