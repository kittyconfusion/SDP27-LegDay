#![no_std]
#![no_main]
#![deny(clippy::mem_forget)] // Should not be used so deny
#![deny(clippy::large_stack_frames)] // General compiler error if allocate > 512kb at a time (main function given exemption)

#[cfg(feature = "esp32c6")]
compile_error!("main-app will only compile on an esp32s3");

mod bin;

use bin::board;
use bin::sensors::{
    ImuReader, PressureReader, SensorReader,
    config::{AcquisitionMode, BusId, I2C_BUS_KHZ, SAMPLE_HZ},
    frame::{self, SensorFrame},
};
use bin::ulp_controller;

use bin::tasks::gpio_task;
use bin::tasks::shared_status;
use bin::tasks::shared_status::{
    ClassifierStatus, GlobalConfig, GpioStatus, NetworkStatus, SdStatus, SensorStatus,
};

// With what functionality do we want to run with
// Change the preset to configure which and how tasks should run
//
// (Tim) Building with `--features recording` picks the SD recording preset by itself,
// so nobody has to edit this line just to flash a recorder
#[cfg(feature = "recording")]
static GLOBAL_CONFIG: GlobalConfig = shared_status::preset_sd_recording();
#[cfg(not(feature = "recording"))]
static GLOBAL_CONFIG: GlobalConfig = shared_status::preset_classifying_no_network();

// Only used when actually in readback mode
// Uses FRAME_BYTES * BATCH_SIZE * 2 bytes of ram in total for double-buffer setup
const READBACK_BATCH_SIZE: usize = 92;

// One shared rate sets both polling and the hardware divider in config.rs.
// TODO(Nathan, Tim): verify sustained fresh counts and synchronization on hardware;
// a nominal 225-Hz setting does not guarantee every frame has four fresh IMUs.
const RECORD_HZ: u64 = SAMPLE_HZ;
const BYTES_PER_FRAME: usize = frame::FRAME_BYTES;
// Change to Demo to omit only the removable non-prosthetic lower reference.
// TODO(Nathan, Tim): agree how the final application selects training/demo.
// NATHAN: I am still confused about what this does. Can it be merged with the preset system now in place?
//         I added a present_demo_day option for GLOBAL_CONFIG which could be checked against?
const ACQUISITION_MODE: AcquisitionMode = AcquisitionMode::Training;
// How long (in seconds) will the circular ringbuffer store?
const FRAME_BUFFER_IN_SECONDS: f32 = 1.00 as f32;

// THREADING
use embassy_executor::Spawner;
use embassy_time::{Duration, Instant, Ticker, Timer};
use esp_rtos::embassy::{Executor, InterruptExecutor};

// HARDWARE INTERFACES
use esp_hal::{
    Async,
    clock::CpuClock,
    delay::Delay,
    gpio::{Input, InputConfig, Level, Output, OutputConfig},
    i2c,
    i2c::master::I2c,
    interrupt::Priority,
    lp_core::UlpCore,
    spi,
    spi::master::Spi,
    system::Stack,
    time::Rate,
    timer::timg::TimerGroup,
};

// SHARED DATA
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::mutex::Mutex;

// RESERVE LARGE MEMORY BLOCKS
use static_cell::StaticCell;

// SHARED BUFFER
use ringbuffer::{AllocRingBuffer, ConstGenericRingBuffer, RingBuffer};

use esp_backtrace as _;
use log::{self, debug, error, info, warn};

extern crate alloc;

// FANCY STRING FORMATTING
use alloc::format;

use crate::bin::tasks::sd_readback_task::{sd_readback_task, sd_sensor_upload_task};

// ======================= THREAD-SAFE VARIABLES =========================================
static GPIO_STATUS: Mutex<CriticalSectionRawMutex, GpioStatus> = Mutex::new(GpioStatus {
    is_power_on: false,
    error_state: false,
    error_timeout: None,
});
static NETWORK_STATUS: Mutex<CriticalSectionRawMutex, NetworkStatus> =
    Mutex::new(NetworkStatus::Disabled);
static CLASSIFIER_STATUS: Mutex<CriticalSectionRawMutex, ClassifierStatus> =
    Mutex::new(ClassifierStatus::Placeholder);
static SENSOR_STATUS: Mutex<CriticalSectionRawMutex, SensorStatus> =
    Mutex::new(SensorStatus::Placeholder);
static SD_STATUS: Mutex<CriticalSectionRawMutex, SdStatus> = Mutex::new(SdStatus::Disabled);

// Acquisition continues while SD recording is off. A future simulation transport
// can copy this snapshot without owning/reinitializing the hardware reader.
// TODO(Nathan, Tim): this is latest-only, not a lossless stream. Transport and
// quaternion generation remain their owners' work; use sequence to spot gaps.
static LATEST_SENSOR_FRAME: Mutex<CriticalSectionRawMutex, Option<SensorFrame>> = Mutex::new(None);

pub async fn latest_sensor_frame() -> Option<SensorFrame> {
    *LATEST_SENSOR_FRAME.lock().await
}

// Main thread-shared data buffer. RingBuffer loops around instead of overflowing and handles a whole lot for us, round up
const RING_SIZE: usize = (FRAME_BUFFER_IN_SECONDS * RECORD_HZ as f32 + 0.9999 as f32) as usize;
static RING: Mutex<CriticalSectionRawMutex, ConstGenericRingBuffer<SensorFrame, RING_SIZE>> =
    Mutex::new(ConstGenericRingBuffer::new());

// NOTE: Be careful about passing this BETWEEN cores because can end up in spinloop, just take care
// For other things may want to use critical_section mutex that is caveated
// CriticalSectionRawMutex may be needed for other circumstances
// Note that SPI0 and SPI1 are reserved for Flash and PSRAM so use SPI2 and SPI3
//      SPI2 is reserved for exclusive use by the sd card
static I2C0_BUS: StaticCell<Mutex<CriticalSectionRawMutex, I2c<'static, Async>>> =
    StaticCell::new();
static I2C1_BUS: StaticCell<Mutex<CriticalSectionRawMutex, I2c<'static, Async>>> =
    StaticCell::new();
static SPI2_BUS: StaticCell<Mutex<CriticalSectionRawMutex, Spi<'static, Async>>> =
    StaticCell::new();

// CORE 1 HAS 32 K OF STACK SPACE
// ESP-RADIO recommends 16K + 16K for classifier
static CORE1_STACK: StaticCell<Stack<{ 1024 * 16 * 2 }>> = StaticCell::new();

// Creates a default app-descriptor required by the esp-idf bootloader. aka makes things work right.
esp_bootloader_esp_idf::esp_app_desc!();

// suppress compiler complaining about memory allocation
#[allow(clippy::large_stack_frames)]
#[esp_rtos::main]
async fn main(spawner: Spawner) -> ! {
    esp_println::logger::init_logger_from_env(); // Makes error!, info!, etc. work
    info!("Start'er up");

    // ================== BOILERPLACE INITIALIZATION =================================

    let config = esp_hal::Config::default().with_cpu_clock(CpuClock::max());
    let peripherals = esp_hal::init(config);
    let delay = Delay::new();

    // Reclaim RAM used for startup
    esp_alloc::heap_allocator!(#[esp_hal::ram(reclaimed)] size: 73744);

    // Start RTOS
    let timg0 = TimerGroup::new(peripherals.TIMG0);
    esp_rtos::start(timg0.timer0, peripherals.FROM_CPU_INTR0);

    // Enable the use of extenal 8 mb psram
    let psram_config = esp_hal::psram::PsramConfig {
        ram_frequency: esp_hal::psram::SpiRamFreq::Freq80m,
        ..Default::default()
    };

    esp_alloc::psram_allocator!(peripherals.PSRAM, esp_hal::psram, psram_config);

    // Currently a stub. Low power coprocessor
    let mut ulp_core = UlpCore::new(peripherals.ULP_RISCV_CORE);
    ulp_controller::init(&mut ulp_core);

    // ======================== GPIO PINS ========================================
    // SPI 2    HARDWIRED AND EXCLUSIVE TO SD CARD
    //
    // (Tim) The pin numbers now live in bin/board.rs, which holds the protoboard and
    // custom PCB wiring. We hand it every pin that ANY of the boards might use, and it
    // gives back the right one for each job on the board this build was made for
    let pins = board::take_pins([
        peripherals.GPIO7.into(),
        peripherals.GPIO11.into(),
        peripherals.GPIO12.into(),
        peripherals.GPIO13.into(),
        peripherals.GPIO14.into(),
        peripherals.GPIO17.into(),
        peripherals.GPIO18.into(),
        peripherals.GPIO21.into(),
        peripherals.GPIO38.into(),
        peripherals.GPIO47.into(),
        peripherals.GPIO48.into(),
    ]);

    // Print the selected wiring at boot, so a wrong board build is obvious in the serial log
    info!(
        "Board {}: SD CLK{}, MISO{}, MOSI{}, CS{}; recording input GPIO{} ({:?}); display {:?}; battery ADC {:?}",
        board::SELECTED.name,
        board::SELECTED.sd.clock,
        board::SELECTED.sd.miso,
        board::SELECTED.sd.mosi,
        board::SELECTED.sd.chip_select,
        board::SELECTED.recording_switch.gpio,
        board::SELECTED.recording_switch.active_level,
        board::SELECTED.display_bus,
        board::SELECTED.battery_sense_gpio,
    );

    let sclk2 = pins.sd_clock;
    let miso2 = pins.sd_miso;
    let mosi2 = pins.sd_mosi;
    let cs2 = pins.sd_chip_select;

    // I2C 0
    let sda0 = pins.i2c0_sda;
    let scl0 = pins.i2c0_scl;

    // I2C 1
    let sda1 = pins.i2c1_sda;
    let scl1 = pins.i2c1_scl;

    // The pressure reader sits behind a lock, because on the custom PCB the battery
    // monitor borrows the same ADC between sensor reads
    static ADC: StaticCell<bin::sensors::SharedAdc<'static>> = StaticCell::new();
    let pressure = ADC.init(Mutex::new(PressureReader::new(
        peripherals.ADC1,
        peripherals.GPIO1,
        peripherals.GPIO2,
        peripherals.GPIO3,
        peripherals.GPIO4,
        #[cfg(feature = "board-custom-pcb")]
        peripherals.GPIO5,
    )));

    // Only the custom PCB has a battery divider to read
    #[cfg(feature = "board-custom-pcb")]
    spawner.spawn(bin::tasks::battery_task::monitor(pressure).unwrap());

    // The SPI bus has to be created ON the core that will use it. Wrapping the setup in a
    // closure lets recording mode run it later on Core 1 (where the SD writer lives)
    // while every other mode still runs it right here on Core 0
    //
    // Recording starts the card at 400 kHz, the safe speed for SD power-up. The recorder
    // raises it to 1 MHz once the card is mounted
    let init_sd_bus = move || {
        let clock_khz = if cfg!(feature = "recording") {
            400
        } else {
            1000
        };
        let spi2 = Spi::new(
            peripherals.SPI2, // SPI 0 and 1 are for Flash and PSRAM
            spi::master::Config::default()
                .with_frequency(Rate::from_khz(clock_khz))
                .with_mode(spi::Mode::_0),
        )
        .unwrap()
        .with_sck(sclk2)
        .with_miso(miso2)
        .with_mosi(mosi2)
        .into_async();

        let cs2 = Output::new(cs2, Level::High, OutputConfig::default());

        (spi2, cs2)
    };

    #[cfg(not(feature = "recording"))]
    let (spi2, cs2) = init_sd_bus();

    // GPIO
    // (Tim) The power / network / classifier LEDs don't have agreed wiring yet, so they
    // are left out (None) for now. They used to drive GPIO30, which belongs to the
    // module's memory, and GPIO17, which is the RECORD switch on the custom PCB
    #[cfg(not(feature = "recording"))]
    let power_light = None;
    #[cfg(not(feature = "recording"))]
    let network_connect_light = None;
    #[cfg(not(feature = "recording"))]
    let classifier_light = None;

    // The LED, switch pin and switch pull direction all come from the selected board
    let recording_light = Output::new(pins.recording_led, Level::Low, OutputConfig::default());
    let on_switch = Input::new(
        pins.recording_switch,
        InputConfig::default().with_pull(board::SELECTED.recording_switch.pull),
    );

    // ============================= THREAD SETUP ===================================================
    // Core 0 needs to setup both I2C busses
    // THREAD: Sensors and Data -> Classifier Buffer
    // THREAD: GPIO             -> Global enum and status display
    //
    // Core 1
    // THREAD: Network
    // THREAD: Classifier       -> Pass data to network

    // Start Core 1, create SPI bus, and start SD thread
    esp_rtos::start_second_core(
        peripherals.CPU_CTRL,
        peripherals.FROM_CPU_INTR1,
        CORE1_STACK.init(Stack::new()),
        move || {
            // Core 1 needs its own executor so that Core 0 can still spawn tasks
            // For the future: Executors can have special interrupt-driven priorities to ensure they run on time
            static EXECUTOR: StaticCell<Executor> = StaticCell::new();
            let executor = EXECUTOR.init(Executor::new());
            executor.run(|spawner: Spawner| {
                if GLOBAL_CONFIG.is_classifying {
                    // Create the classifying task thread
                }
                if GLOBAL_CONFIG.is_networking {
                    // Create the network task thread
                }
                if GLOBAL_CONFIG.is_sd_recording {
                    // Create the sd card recorder on Core 1 because it is blocking
                    // This core will have the SPI2 bus
                    #[cfg(feature = "recording")]
                    {
                        // The SD writer owns the card from here on (see tasks/recorder.rs)
                        let (spi2, cs2) = init_sd_bus();
                        spawner.spawn(bin::tasks::recorder::writer(spi2, cs2, delay).unwrap());
                    }
                }
                info!("Core 1 fully initialized");
            });
        },
    );

    // =========================== CORE 0 THREADING ================================
    // Setup async I2C busses and add them to their mutex to allow multiple-thread use
    let i2c0 = I2c::new(
        peripherals.I2C0,
        i2c::master::Config::default().with_frequency(Rate::from_khz(I2C_BUS_KHZ)),
    )
    .unwrap()
    .with_sda(sda0)
    .with_scl(scl0)
    .into_async();

    let i2c1 = I2c::new(
        peripherals.I2C1,
        i2c::master::Config::default().with_frequency(Rate::from_khz(I2C_BUS_KHZ)),
    )
    .unwrap()
    .with_sda(sda1)
    .with_scl(scl1)
    .into_async();

    // These are currently only used by 1 thread but it should be trivial to share usage
    let shared_i2c0 = I2C0_BUS.init(Mutex::new(i2c0));
    let shared_i2c1 = I2C1_BUS.init(Mutex::new(i2c1));

    // The 7-seg display is on I2C 0 on the protoboard, but on I2C 1 on the custom PCB
    let display_bus = match board::SELECTED.display_bus {
        BusId::I2c0 => &*shared_i2c0,
        BusId::I2c1 => &*shared_i2c1,
    };

    //let rec_switch = Input::new(recording_switch, InputConfig::default().with_pull(Pull::Up));
    //let rec_light = Output::new(recording_light, Level::Low, OutputConfig::default());

    // We want the sensor readout to run with high (preemptive) priority
    // This is also used with the Core 0 sd readback to preempt 20-30 ms blocks of file reads
    // All other tasks spawned on Core 0 should be flexible in their timing
    static HIGH_PRIORITY_EXECUTOR: StaticCell<InterruptExecutor<2>> = StaticCell::new();
    let high_priority_spawner = HIGH_PRIORITY_EXECUTOR
        .init(InterruptExecutor::new(peripherals.FROM_CPU_INTR2))
        .start(Priority::Priority3);

    // Recording mode: the capture task reads the sensors, watches the switch and drives
    // the LED + display by itself, so the gpio task below is NOT started in this mode
    #[cfg(feature = "recording")]
    {
        let imus = ImuReader::new(shared_i2c0, shared_i2c1, ACQUISITION_MODE);
        let sensors = SensorReader::new(imus, pressure);
        spawner.spawn(
            bin::tasks::recorder::capture(sensors, display_bus, on_switch, recording_light)
                .unwrap(),
        );
    }

    #[cfg(not(feature = "recording"))]
    if GLOBAL_CONFIG.is_sd_readback == false {
        // Start up sensor thread task with InterruptExecutor
    } else if !GLOBAL_CONFIG.is_sd_recording {
        // AllocRingBuffer is used so that this ram is only used if actually in readback mode (unlike ConstRingBuffer)
        static READBACK_BUFFERS_CELL: StaticCell<
            [Mutex<CriticalSectionRawMutex, AllocRingBuffer<SensorFrame>>; 2],
        > = StaticCell::new();
        let readback_buffers = READBACK_BUFFERS_CELL.init([
            Mutex::new(AllocRingBuffer::new(READBACK_BATCH_SIZE)),
            Mutex::new(AllocRingBuffer::new(READBACK_BATCH_SIZE)),
        ]);
        static ACTIVE_INDEX: Mutex<CriticalSectionRawMutex, usize> = Mutex::new(0);

        // This core will have the SPI2 bus

        // Start up sd card reader
        spawner.spawn(
            sd_readback_task(
                spi2,
                cs2,
                delay,
                &SD_STATUS,
                readback_buffers,
                &ACTIVE_INDEX,
            )
            .unwrap(),
        );

        // Start up sd card uploader with with InterruptExecutor
        high_priority_spawner.spawn(
            sd_sensor_upload_task(&SD_STATUS, &RING, readback_buffers, &ACTIVE_INDEX).unwrap(),
        );
    }
    #[cfg(not(feature = "recording"))]
    if GLOBAL_CONFIG.is_gpio_connected {
        // Start up gpio thread task
        spawner.spawn(
            gpio_task::gpio_loop(
                GLOBAL_CONFIG,
                &GPIO_STATUS,
                &NETWORK_STATUS,
                &SENSOR_STATUS,
                &CLASSIFIER_STATUS,
                power_light,
                network_connect_light,
                classifier_light,
                recording_light,
                on_switch,
                display_bus,
            )
            .expect("Unable to create the spawn task gpio_loop :((("),
        );
    }

    info!("Core 0 fully initialized");

    // Core 0 cannot return from main. This makes sure that idle time is spent in
    // yielding sleep as opposed to a spinlock
    // In the future, a sleep mode communicating with the ulpcore will likely have logic here
    loop {
        Timer::after_secs(1).await;
    }
}
