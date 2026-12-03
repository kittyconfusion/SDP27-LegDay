// In the future we could use SpiDMA for more efficient writing (but it's not usually writing much while doing other things)
use embedded_sdmmc::{
    Directory, File, Mode, SdCard, SdCardError, TimeSource, Timestamp, Volume, VolumeIdx,
    VolumeManager,
};
use ringbuffer::{AllocRingBuffer, RingBuffer};
// Used to control fancy iterative loop
use alloc::string::String;
use core::ops::ControlFlow;
use core::str;
use embedded_hal_bus::spi::ExclusiveDevice;
use esp_hal::gpio::Output;
use esp_hal::{Async, delay::Delay, spi::master::Spi};
use log::{debug, error, info, warn};

use crate::bin::sensors::frame::{FRAME_BYTES, SensorFrame};

// These types shorten function declarations later on in the file

type SdVolume<'a> = Option<
    Volume<
        'a,
        SdCard<ExclusiveDevice<Spi<'static, Async>, Output<'static>, Delay>, Delay>,
        DummyTimeSource,
        1,
        1,
        1,
    >,
>;

type SdDirectory<'a> = Option<
    Directory<
        'a,
        SdCard<ExclusiveDevice<Spi<'static, Async>, Output<'static>, Delay>, Delay>,
        DummyTimeSource,
        1,
        1,
        1,
    >,
>;

type SdFile<'a> = Option<
    File<
        'a,
        SdCard<ExclusiveDevice<Spi<'static, Async>, Output<'static>, Delay>, Delay>,
        DummyTimeSource,
        1,
        1,
        1,
    >,
>;

// All functions run synchronously because sdmmc does not, and has no plans to, support async
pub struct SdController {
    // ExclusiveDevice allows us to only have one CS (chip select) pin because we have one SPI device
    volume_manager: VolumeManager<
        SdCard<ExclusiveDevice<Spi<'static, Async>, Output<'static>, Delay>, Delay>,
        DummyTimeSource,
        1,
        1,
        1,
    >,
}

// This entire controller is a whole lot of error checks and logging because the SD card could be
// momentarily disconnected and we need it to not explode the entire program
impl SdController {
    pub fn new(spi: Spi<'static, Async>, cs: Output<'static>, delay: Delay) -> Self {
        let device = ExclusiveDevice::new(spi, cs, delay)
            .expect("SD exclusive device init failed. This should not be possible.");
        let sdcard = SdCard::new(device, delay);
        let time_source = DummyTimeSource;
        let volume_manager = VolumeManager::new_with_limits(sdcard, time_source, 0);

        // Run a boot check to log and see if we can open up an SD card
        {
            let volume = match volume_manager.open_volume(VolumeIdx(0)) {
                Ok(vol) => {
                    info!("SD Card Partition 0 is readable at boot");
                    Some(vol)
                }
                Err(e) => {
                    error!("Initialization failure: {:#?}", e);
                    None
                }
            };
            // Close the open partition (if it opened in the first place)
            if let Some(vol) = volume {
                let _ = volume_manager.close_volume(vol.to_raw_volume());
            }
        }
        Self { volume_manager }
    }

    pub fn close_whats_open<'a>(
        &self,
        volume: SdVolume<'a>,
        directory: SdDirectory<'a>,
        file: SdFile<'a>,
    ) {
        // Close everything in reverse order of creation
        if file.is_some() {
            let _ = self.volume_manager.close_file(file.unwrap().to_raw_file());
        }
        if directory.is_some() {
            let _ = self
                .volume_manager
                .close_dir(directory.unwrap().to_raw_directory());
        }
        if volume.is_some() {
            let _ = self
                .volume_manager
                .close_volume(volume.unwrap().to_raw_volume());
        }
    }

    pub fn open_dir_in_root(
        &self,
    ) -> (
        Result<(), embedded_sdmmc::Error<SdCardError>>,
        SdVolume<'_>,
        SdDirectory<'_>,
    ) {
        let vol = match self.volume_manager.open_volume(VolumeIdx(0)) {
            Ok(vol) => vol,
            Err(e) => {
                error!("Unable to open volume: {:#?}", e);
                return (Err(e), None, None);
            }
        };

        let dir = match vol.open_root_dir() {
            Ok(dir) => dir,
            Err(e) => {
                error!("Unable to open root dir: {:#?}", e);
                return (Err(e), Some(vol), None);
            }
        };

        (Ok(()), Some(vol), Some(dir))
    }

    // 'a is needed because using two references (self and name), and lifetime stuff freaks out
    pub fn open_file_in_root<'a>(
        &'a self,
        name: &str,
        mode: embedded_sdmmc::filesystem::Mode,
    ) -> (
        Result<(), embedded_sdmmc::Error<SdCardError>>,
        SdVolume<'a>,
        SdDirectory<'a>,
        SdFile<'a>,
    ) {
        // Open the requested file
        let (result, volume, directory) = self.open_dir_in_root();

        if result.is_err() {
            return (result, volume, directory, None);
        }

        let file = match directory.as_ref().unwrap().open_file_in_dir(name, mode) {
            Ok(open_file) => open_file,
            Err(e) => {
                error!("Unable to open file: {:#?}", e);
                return (Err(e), volume, directory, None);
            }
        };

        (Ok(()), volume, directory, Some(file))
    }

    // Adds up to num_frames SensorFrames to the input ringbuffer from a file
    // Returns the next offset to read from or u32::MAX if at the end of file
    pub fn read_sensorframes_from_file(
        &mut self,
        mut buffer: AllocRingBuffer<SensorFrame>,
        name: &str,
        num_frames: u16,
        starting_offset: u32,
    ) -> u32 {
        // Open Partition 0
        let volume = match self.volume_manager.open_volume(VolumeIdx(0)) {
            Ok(vol) => Some(vol),
            Err(e) => {
                error!("Unable to open volume: {:#?}", e);

                // Nothing to close if failed
                return starting_offset;
            }
        };

        let volume = volume.unwrap();

        // Open the root directory
        let dir = match volume.open_root_dir() {
            Ok(direc) => Some(direc),
            Err(e) => {
                error!("Unable to open root directory: {:#?}", e);

                // Close the volume if failed
                let __ = self.volume_manager.close_volume(volume.to_raw_volume());
                return starting_offset;
            }
        };
        let dir = dir.unwrap();

        // Open the requested file
        let file = match dir.open_file_in_dir(name, Mode::ReadOnly) {
            Ok(open_file) => Some(open_file),
            Err(e) => {
                error!("Unable to open file: {:#?}", e);
                // Close directory and volume if failed
                let _ = self.volume_manager.close_dir(dir.to_raw_directory());
                let _ = self.volume_manager.close_volume(volume.to_raw_volume());
                return starting_offset;
            }
        };

        // Read the file one frame at a time with checks for eof boundaries
        let file = file.unwrap();
        let mut read_frame: SensorFrame = [0u8; FRAME_BYTES];
        let mut current_block_size_buffer = [0u8; 2];
        // This is currently never changed within record.rs even though the code supports variable
        // In the future, a recording file should begin with this important information!
        const FILE_BLOCK_SIZE: u16 = 8192;

        // Our absolute location within the file
        let mut current_file_offset = starting_offset;
        // Our current location within the 8 kb file block
        let mut current_block_offset = (starting_offset % FILE_BLOCK_SIZE as u32) as u16;
        // How big is the current block (less than 8 kb if partially full or frames don't perfectly fit)
        let mut current_block_size: u16 = 0;

        // Figure out how large the starting block is, read a sensorframe, and check if need to fast-forward
        // to the next block or if we're at the end of the file
        let result: Result<_, embedded_sdmmc::Error<embedded_sdmmc::SdCardError>> = (|| {
            file.seek_from_start(starting_offset - current_block_offset as u32)?;

            file.read(&mut current_block_size_buffer)?;
            current_block_size = u16::from_be_bytes(current_block_size_buffer);
            // Hope our current max size 64 k block isn't larger than 2 GB !
            file.seek_from_current(current_block_offset as i32 - 2)?;

            for _ in 0..num_frames {
                file.read(&mut read_frame)?;
                buffer.enqueue(read_frame);

                current_block_offset += FRAME_BYTES as u16;

                if current_block_offset >= current_block_size {
                    current_file_offset += FILE_BLOCK_SIZE as u32;
                    // get to the next 8 kb block
                    file.seek_from_current((FILE_BLOCK_SIZE - current_block_offset) as i32)?;

                    if file.is_eof() {
                        current_file_offset = u32::MAX;
                        break;
                    }
                    file.read(&mut current_block_size_buffer)?;
                    current_block_size = u16::from_be_bytes(current_block_size_buffer);
                    current_block_offset = 2;
                }
            }
            current_file_offset = current_file_offset.saturating_add(current_block_offset as u32);

            Ok(())
        })();

        if let Err(e) = result {
            info!("Reading from SD failed {:#?}", e);
        }

        // Close everything in reverse order of creation
        let _ = self.volume_manager.close_file(file.to_raw_file());
        let _ = self.volume_manager.close_dir(dir.to_raw_directory());
        let _ = self.volume_manager.close_volume(volume.to_raw_volume());

        return current_file_offset;
    }

    // Finds the highest existing file number in the root
    // returns u16::MAX if there is any error. Since this is only run at initialization it is
    // retried until success in the main function.
    pub fn find_last_numerical_file(&mut self) -> u16 {
        let (result, volume, directory) = self.open_dir_in_root();

        if result.is_err() {
            self.close_whats_open(volume, directory, None);
            return u16::MAX;
        }

        let mut highest_numerical = 0;

        // Loop through all names and, if possible, treat them as numbers to compare agsinst
        let _ = directory.as_ref().unwrap().iterate_dir(|entry| {
            if let Ok(num_str) = str::from_utf8(entry.name.base_name()) {
                if let Ok(num) = num_str.parse::<u16>() {
                    if num > highest_numerical {
                        highest_numerical = num;
                    }
                }
            }
            // Needed to iterate through this special type of loop
            ControlFlow::Continue(())
        });
        info!("Found highest file number as {highest_numerical}.LEG");

        // Close directory and volume in reverse order of opening
        self.close_whats_open(volume, directory, None);

        return highest_numerical;
    }

    pub fn write(&self, data: &[u8], name: &str) -> Result<(), embedded_sdmmc::Error<SdCardError>> {
        debug!(
            "Attempting to write {} kb to file {}",
            data.len() / 1024,
            name
        );

        // Open Partition 0
        let volume = match self.volume_manager.open_volume(VolumeIdx(0)) {
            Ok(vol) => Some(vol),
            Err(e) => {
                error!("Unable to open volume: {:#?}", e);
                return Ok(());
            }
        };

        let volume = volume.unwrap();

        // Open the root directory
        let dir = match volume.open_root_dir() {
            Ok(direc) => Some(direc),
            Err(e) => {
                error!("Unable to open root directory: {:#?}", e);
                // Close the partition if failed
                let __ = self.volume_manager.close_volume(volume.to_raw_volume());
                return Ok(());
            }
        };

        let dir = dir.unwrap();

        // Open the requested file
        let file = match dir.open_file_in_dir(name, Mode::ReadWriteCreateOrAppend) {
            Ok(open_file) => Some(open_file),
            Err(e) => {
                error!("Unable to open file: {:#?}", e);
                // Close directory and volume if failed
                let _ = self.volume_manager.close_dir(dir.to_raw_directory());
                let _ = self.volume_manager.close_volume(volume.to_raw_volume());
                return Ok(());
            }
        };

        // Create the file if need be, open it, and append new data
        let file = file.unwrap();
        if let Err(e) = file.write(&data) {
            error!(
                "Failed to write data but how did we even get this far? {:#?}",
                e
            );
        }
        // Close everything in reverse order of creation
        let _ = self.volume_manager.close_file(file.to_raw_file());
        let _ = self.volume_manager.close_dir(dir.to_raw_directory());
        let _ = self.volume_manager.close_volume(volume.to_raw_volume());
        Ok(()) // Give a good result no matter what
    }
}

// SD card library needs a timekeeper for metadata
// luckily it's not picky so this crummy one works
// Can replace this with RTC module or internet thing if we really want to later
#[derive(Clone, Copy)]
struct DummyTimeSource;

impl TimeSource for DummyTimeSource {
    fn get_timestamp(&self) -> Timestamp {
        Timestamp {
            year_since_1970: 56,
            zero_indexed_month: 0,
            zero_indexed_day: 0,
            hours: 01,
            minutes: 23,
            seconds: 45,
        }
    }
}
