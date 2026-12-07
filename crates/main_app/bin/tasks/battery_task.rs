//! Custom PCB telemetry. Only ADC conversions share a lock with the pressure reader.
use crate::bin::sensors::{
    SharedAdc,
    battery::{BATT_CAL_K_PPM, BatteryMonitor, BatteryStatus, REPORT_PERIOD_US},
    config::SAMPLE_HZ,
};
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, mutex::Mutex};
use embassy_time::{Duration, Instant, Timer};
use log::{info, warn};

static LATEST: Mutex<CriticalSectionRawMutex, Option<BatteryStatus>> = Mutex::new(None);

pub async fn latest_battery_status() -> Option<BatteryStatus> {
    *LATEST.lock().await
}

#[embassy_executor::task]
pub async fn monitor(adc: &'static SharedAdc<'static>) {
    let mut monitor = BatteryMonitor::new();
    loop {
        let sense_mv = adc.lock().await.read_battery_sample_mv();
        let now = Instant::now().as_micros();
        if let Some(status) = monitor.push_sample(now, sense_mv) {
            *LATEST.lock().await = Some(status);
            info!(
                "Battery D2/GPIO5: ~{}%, {} mV filtered (instant {} mV; pre-K {} mV; sense {} mV; K {} ppm; charging unknown)",
                status.estimated_percent, status.filtered_mv, status.reading.battery_mv,
                status.reading.uncalibrated_mv, status.reading.sense_mv, BATT_CAL_K_PPM
            );
            if status.low_voltage_confirmed {
                warn!("LOW BATTERY: sustained low filtered voltage");
            }
            Timer::after_micros(REPORT_PERIOD_US).await;
        } else {
            // Spread each batch over the nominal sensor polls, even when recording is off.
            Timer::after(Duration::from_hz(SAMPLE_HZ)).await;
        }
    }
}
