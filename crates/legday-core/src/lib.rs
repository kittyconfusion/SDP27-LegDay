#![no_std]

// The old IMU driver needs the ESP HAL, so it only builds with the "esp32s3" feature
#[cfg(feature = "esp32s3")]
pub mod imu_controller;
// pub mod sd_controller;

pub mod lib_recording;
pub mod recording;
pub mod leg_file;

pub mod clock;
pub mod fused;

// Re-export the raw frame types at the crate root, so legday_core::SensorFrame and
// legday_core::lib_recording::SensorFrame are the SAME type (there is only one layout)
pub use lib_recording::*;
