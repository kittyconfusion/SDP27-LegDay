pub mod gpio_task;
pub mod sd_readback_task;
pub mod shared_status;

// SD recorder: the capture + writer tasks, and the check for an IMU that goes quiet mid-take
#[cfg(feature = "recording")]
mod imu_watch;
#[cfg(feature = "recording")]
pub mod recorder;

// Battery voltage readout. Only the custom PCB has the divider for it
#[cfg(feature = "board-custom-pcb")]
pub mod battery_task;
