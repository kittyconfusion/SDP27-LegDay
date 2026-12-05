use embassy_time::Instant;
use heapless::String;

// Do we want a global ErrorType enum for errors that we want to display / report to the end user?
// Could have a short buffer of ErrorTypes that can be read out by both GPIO and Networking threads

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct GlobalConfig {
    pub is_sd_recording: bool,                // SD card recording enabled
    pub is_sd_readback: bool,                 // Reading back sensor data from the sd card
    pub is_serial_classifier_recording: bool, // Are we dumping classification data to the serial bus
    pub is_networking: bool,                  // Is the network thread running
    pub is_classifying: bool,                 // Is the classification thread running
    pub is_gpio_connected: bool,              // Is there an external gpio info board attached
}
// sd_recording and sd_readback cannot both be on.
// sd_recording cannot be concurrent with is_classifying nor is_networking

// Run real-time classifications without the networking component
pub const fn preset_classifying_no_network() -> GlobalConfig {
    GlobalConfig {
        is_sd_recording: false,
        is_sd_readback: false,
        is_serial_classifier_recording: true,
        is_networking: false,
        is_classifying: true,
        is_gpio_connected: true,
    }
}

// Only run the sensors, to test sensor code independently
pub const fn preset_sensors() -> GlobalConfig {
    GlobalConfig {
        is_sd_recording: false,
        is_sd_readback: false,
        is_serial_classifier_recording: false,
        is_networking: false,
        is_classifying: false,
        is_gpio_connected: false,
    }
}

// Run everything in real-time, as per out demo day setup
pub const fn preset_demo_day() -> GlobalConfig {
    GlobalConfig {
        is_sd_recording: false,
        is_sd_readback: false,
        is_serial_classifier_recording: false,
        is_networking: true,
        is_classifying: true,
        is_gpio_connected: true,
    }
}

// For data collection, with the end goal of having similar functionality to record_app
pub const fn preset_sd_recording() -> GlobalConfig {
    GlobalConfig {
        is_sd_recording: true,
        is_sd_readback: false,
        is_serial_classifier_recording: false,
        is_networking: false,
        is_classifying: false,
        is_gpio_connected: true,
    }
}

// For testing classification
pub const fn preset_sd_readout() -> GlobalConfig {
    GlobalConfig {
        is_sd_recording: false,
        is_sd_readback: true,
        is_serial_classifier_recording: true,
        is_networking: true,
        is_classifying: true,
        is_gpio_connected: true,
    }
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum ReadbackPhase {
    Idle,
    StartInitiated,
    Reading,
    Finished,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum SdStatus {
    Disabled,
    Recording {
        file_num: u32,
        is_active: bool,
    },
    Readback {
        file_name: String<12>, // ShortFileNames are used (8.3 standard with no need for extra null terminator)
        phase: ReadbackPhase,
        time_left_ms: u32,
        playback_hz: u16,
    },
}

impl SdStatus {}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct GpioStatus {
    pub is_power_on: bool,          // On or in a long-term sleep state
    pub error_state: bool,          // Should we be warned visually about an error
    pub error_timeout: Option<u64>, // When should this error end?
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum NetworkStatus {
    Disabled,
    Pairing,
    Connected,
}

// Insert a generic IMU status enum / struct here?
// Or maybe move some IMU errors into here so that everything can read them

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum SensorStatus {
    Placeholder,
}

// Insert classification status

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum ClassifierStatus {
    Placeholder,
}
