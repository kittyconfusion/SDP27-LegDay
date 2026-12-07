use crate::bin::gpio_controller;
use crate::bin::tasks::shared_status::{
    ClassifierStatus, GlobalConfig, GpioStatus, NetworkStatus, SensorStatus,
};
use alloc::string::String;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::mutex::Mutex;
use embassy_time::Timer;
use esp_hal::{
    Async,
    gpio::{Input, Output},
    i2c,
    i2c::master::I2c,
};

// Initialize a gpio_controller which contains all the associated helper functions
// With low priority, poll inputs and change global state accordingly
// Update any display with status and error information
#[embassy_executor::task]
pub async fn gpio_loop(
    global_config: GlobalConfig,
    gpio_status: &'static Mutex<CriticalSectionRawMutex, GpioStatus>,
    network_status: &'static Mutex<CriticalSectionRawMutex, NetworkStatus>,
    sensor_status: &'static Mutex<CriticalSectionRawMutex, SensorStatus>,
    classifier_status: &'static Mutex<CriticalSectionRawMutex, ClassifierStatus>,

    power_light: Option<Output<'static>>,
    network_light: Option<Output<'static>>,
    classifier_light: Option<Output<'static>>,
    recording_light: Output<'static>,
    on_switch: Input<'static>,
    bus: &'static Mutex<CriticalSectionRawMutex, I2c<'static, Async>>,
) {
    /*
    *sd_status.lock().await = SdStatus::Readback {
        file_name: String::new(),
        phase: ReadbackPhase::Idle,
    };
    */
    loop {
        Timer::after_millis(100).await;
    }
}
