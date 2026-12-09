use embedded_io::Read;
// In the future we could use SpiDMA for more efficient writing (but it's not usually writing much while doing other things)
use embedded_sdmmc::{
    Directory, File, Mode, SdCard, SdCardError, TimeSource, Timestamp, Volume, VolumeIdx,
    VolumeManager,
};
use legday_core::leg_file::{self, BLOCK_BYTES};
use ringbuffer::{AllocRingBuffer, RingBuffer};

// Used to control fancy iterative loop
use core::ops::ControlFlow;

use core::str;
use embedded_hal_bus::spi::ExclusiveDevice;
use esp_hal::gpio::Output;
use esp_hal::{Async, delay::Delay, spi::master::Spi};
use log::{debug, error, info, warn};

use crate::bin::sensors::config::SAMPLE_HZ;
use crate::bin::sensors::frame::{FRAME_BYTES, SensorFrame};

// This entire controller is a whole lot of error checks and logging because the SD card could be
// momentarily disconnected or things could not exist and we need it to not explode the entire program
// It should be difficult to cause an outright crash (fingers crossed I worked really hard on it) -Nathan

// These types shorten function declarations later on in the file

// (Tim) The full type names were written out three times below, so they got short names
type Card = SdCard<ExclusiveDevice<Spi<'static, Async>, Output<'static>, Delay>, Delay>;

// Two directories can be open together now (root + LOGS, for the recorder's log file)
// Still only ONE file open at a time
const MAX_DIRS: usize = 2;

type CardVolume<'a> = Volume<'a, Card, DummyTimeSource, MAX_DIRS, 1, 1>;
type CardDirectory<'a> = Directory<'a, Card, DummyTimeSource, MAX_DIRS, 1, 1>;
type CardFile<'a> = File<'a, Card, DummyTimeSource, MAX_DIRS, 1, 1>;

type SdVolume<'a> = Option<CardVolume<'a>>;
type SdDirectory<'a> = Option<CardDirectory<'a>>;
type SdFile<'a> = Option<CardFile<'a>>;

// (Tim) One open .LEG file for the recorder. The file, its directory and the volume all
// stay open for the whole take, so appending a block doesn't have to reopen anything
pub struct RecordingFile<'a> {
    file: CardFile<'a>,
    directory: CardDirectory<'a>,
    volume: CardVolume<'a>,
}

impl RecordingFile<'_> {
    // Writes one 12 kB block and flushes it, so a power cut loses at most the block
    // that was still being filled in RAM
    pub fn append_block(
        &self,
        block: &[u8; BLOCK_BYTES],
    ) -> Result<(), embedded_sdmmc::Error<SdCardError>> {
        let before = self.file.length();
        self.file.write(block)?;

        // Double check that the file really grew by a whole block (catches a full card)
        if self.file.length().checked_sub(before) != Some(BLOCK_BYTES as u32) {
            return Err(embedded_sdmmc::Error::NotEnoughSpace);
        }

        self.file.flush()
    }

    // Closes everything in reverse order of opening. All three get closed even if one of
    // them fails, and the first error is the one reported
    pub fn close(self) -> Result<(), embedded_sdmmc::Error<SdCardError>> {
        let file = self.file.close();
        let dir = self.directory.close();
        let vol = self.volume.close();
        file.and(dir).and(vol)
    }
}

// All functions run synchronously because sdmmc does not, and has no plans to, support async
pub struct SdController {
    // ExclusiveDevice allows us to only have one CS (chip select) pin because we have one SPI device
    volume_manager: VolumeManager<
        SdCard<ExclusiveDevice<Spi<'static, Async>, Output<'static>, Delay>, Delay>,
        DummyTimeSource,
        MAX_DIRS,
        1,
        1,
    >,
}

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

    // This needs to ALWAYS be called before returning from any function that uses a file, directory, or volume
    // For some reason the current sdmmc implementation on esp_hal, in opposition to documentation, does not allow
    // for auto dropping and closing files, etc when returning from a function scope.
    // Instead they stay open permanently and cause zombie errors despite being inaccessible
    fn close_whats_open<'a>(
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

    fn open_dir_in_root(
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
    fn open_file_in_root<'a>(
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

    // Returns what length of time is represented in the file, as estimated from the header and file size
    // Returns u32::MAX upon error, should be externally handled
    pub fn file_length_milli(&mut self, name: &str) -> u32 {
        let (result, volume, directory, file) = self.open_file_in_root(name, Mode::ReadOnly);

        if result.is_err() {
            self.close_whats_open(volume, directory, file);
            error!("Unable to open file for read {:#?}", result.unwrap_err());
            return u32::MAX;
        }

        let file = file.unwrap();

        if file.length() <= 16 {
            self.close_whats_open(volume, directory, Some(file));
            error!("No file header exists for {name}");
            return u32::MAX;
        }

        // Read data in from file header
        let mut block_buffer = [0u8; 2];
        let mut sample_rate_buffer = [0u8; 2];
        let file_length = file.length();

        let _ = file.seek_from_start(2);
        let _ = file.read(&mut block_buffer);
        let _ = file.read(&mut sample_rate_buffer);

        self.close_whats_open(volume, directory, Some(file));

        // Calculations
        let block_size = u16::from_be_bytes(block_buffer);
        let sample_rate = u16::from_be_bytes(sample_rate_buffer);

        if block_size <= 2 || sample_rate == 0 {
            error!(
                "Invalid header for {}, block_size = {}, sample_rate = {}",
                name, block_size, sample_rate
            );
            return u32::MAX;
        }

        let num_blocks = 1 + (file_length - 16) / block_size as u32;
        let blocks_per_second: f32 =
            (sample_rate as usize * FRAME_BYTES) as f32 / (block_size - 2) as f32;

        return ((num_blocks as f32 / blocks_per_second) * 1000.0) as u32;
    }

    // Adds up to num_frames SensorFrames to the input ringbuffer from a given file
    // Returns the next offset to read from or u32::MAX if at EOF (end of file)
    // The beginning of file data is at starting_file_offset = 18
    pub fn read_sensorframes_from_file(
        &mut self,
        buffer: &mut AllocRingBuffer<SensorFrame>,
        name: &str,
        num_frames: u16,
        starting_file_offset: u32,
    ) -> u32 {
        let (result, volume, directory, file) = self.open_file_in_root(name, Mode::ReadOnly);

        if result.is_err() {
            self.close_whats_open(volume, directory, file);
            return starting_file_offset;
        }
        let mut file = file.unwrap();

        if file.length() < 18 {
            error!(
                "Tried to read {} with starting_offset {} but minimum allowed is 18.",
                name, starting_file_offset
            );
            self.close_whats_open(volume, directory, Some(file));
            return u32::MAX;
        }

        if file.length() < starting_file_offset {
            error!(
                "Trying to read file {} at offset {} but only {} long",
                name,
                starting_file_offset,
                file.length()
            );
            self.close_whats_open(volume, directory, Some(file));
            return u32::MAX;
        }

        // Buffers to read data into
        let mut read_frame: SensorFrame = [0u8; FRAME_BYTES];
        let mut file_header_buffer: [u8; 16] = [0u8; 16];
        let mut current_block_size_buffer = [0u8; 2];

        // Read in from the LEG header what block size (8 kb, 12 kb, etc, up to 64 kb) is being used
        let file_block_size = match file.read_exact(&mut file_header_buffer) {
            Ok(_) => u16::from_be_bytes(file_header_buffer[2..4].try_into().unwrap()),
            Err(e) => {
                error!("Unable to open file for read {:#?}", e);
                self.close_whats_open(volume, directory, Some(file));
                return starting_file_offset;
            }
        };
        // Our current location within the 8 kb file block, offset for size of file header
        let mut current_block_offset =
            ((starting_file_offset - 16) % file_block_size as u32) as u16;
        // Our absolute location within the file, beginning of the current block
        let mut current_file_offset = starting_file_offset - current_block_offset as u32;
        // How big is the current block (less than 8 kb if partially full or frames don't perfectly fit)
        let mut current_block_size: u16 = 0;

        // Figure out how large the starting block is, read a sensorframe, and check if need to fast-forward
        // to the next block (and read in that block size) or if we're at EOF.
        let result: Result<_, embedded_sdmmc::Error<embedded_sdmmc::SdCardError>> = (|| {
            // Start by figuring out the current block size
            file.seek_from_start(current_file_offset as u32)?;
            file.read(&mut current_block_size_buffer)?;
            current_block_size = u16::from_be_bytes(current_block_size_buffer);

            // We just read in 2 bytes from the current block so account for those
            file.seek_from_current(current_block_offset as i32 - 2)?;

            for _ in 0..num_frames {
                // Check if we are at the end of a block
                if current_block_offset >= current_block_size {
                    current_file_offset += file_block_size as u32;

                    // Check if we are currently at, or at the end of the block will be at, the end of file
                    if file
                        .seek_from_current((current_file_offset - file.offset()) as i32)
                        .is_err()
                        || file.is_eof()
                    {
                        current_file_offset = u32::MAX;
                        return Ok(());
                    }

                    // Figure out the new current block size
                    file.read(&mut current_block_size_buffer)?;
                    current_block_size = u16::from_be_bytes(current_block_size_buffer);
                    current_block_offset = 2;
                }

                // Check (before reading in the next sensorframe) if at EOF without being at end of block
                if current_file_offset + current_block_offset as u32 + FRAME_BYTES as u32
                    > file.length()
                {
                    warn!("Unexpectantly at end of file {name} before reaching an end of block");
                    current_file_offset = u32::MAX;
                    return Ok(());
                }

                // Read a sensorframe in
                file.read(&mut read_frame)?;
                buffer.enqueue(read_frame);

                // In case current block is ~64 kb, want to saturate
                current_block_offset = current_block_offset.saturating_add(FRAME_BYTES as u16);
            }

            current_file_offset = file.offset();
            Ok(())
        })();

        if let Err(e) = result {
            info!("Reading from SD card failed {:#?}", e);
        }

        self.close_whats_open(volume, directory, Some(file));

        return current_file_offset;
    }

    // Finds the highest existing file number in the root
    // returns u16::MAX if there is any error. Since this is only run at initialization it is
    // retried until success in the main function.
    pub fn find_highest_numerical_file(&mut self) -> u16 {
        let (result, volume, directory) = self.open_dir_in_root();

        if result.is_err() {
            self.close_whats_open(volume, directory, None);
            return u16::MAX;
        }

        let mut highest_numerical = 0;

        // Loop through all names and, if possible, treat them as numbers to compare agsinst
        let scan = directory.as_ref().unwrap().iterate_dir(|entry| {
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

        // Close directory and volume in reverse order of opening
        self.close_whats_open(volume, directory, None);

        // (Tim) A failed scan used to be ignored, which could hand back a number that is
        // too low and risk overwriting a recording. Now it counts as an error
        if let Err(error) = scan {
            error!("SD directory scan failed: {error:?}");
            return u16::MAX;
        }

        info!("Found highest file number as {highest_numerical}.LEG");
        return highest_numerical;
    }

    // 16-byte header at the beginning of sensor recordings
    fn create_header() -> [u8; 16] {
        // (Tim) Moved into legday-core so the firmware and the test code build the same header
        leg_file::header(SAMPLE_HZ as u16)
    }

    fn get_file_header(&mut self, name: &str) -> Result<[u8; 16], ()> {
        let (result, volume, directory, file) = self.open_file_in_root(name, Mode::ReadOnly);

        if result.is_err() {
            self.close_whats_open(volume, directory, file);
            return Err(());
        }
        let mut file = file.unwrap();

        let mut file_header_buffer: [u8; 16] = [0u8; 16];
        let result = file.read_exact(&mut file_header_buffer);

        self.close_whats_open(volume, directory, Some(file));

        if result.is_ok() {
            Ok(file_header_buffer)
        } else {
            error!("Error reading the header of {name}");
            Err(())
        }
    }

    pub fn get_header_information(&mut self, name: &str) -> (bool, u16, u16) {
        let header = self.get_file_header(name);
        if header.is_err() {
            return (false, 1, 1);
        }
        let header = header.unwrap();

        let initials: [u8; 2] = header[0..2].try_into().unwrap();
        let file_block_size = u16::from_be_bytes(header[2..4].try_into().unwrap());
        let sample_hz = u16::from_be_bytes(header[4..6].try_into().unwrap());

        let is_valid = initials == [78u8, 87u8] && file_block_size > 2 && sample_hz > 0;

        (is_valid, file_block_size, sample_hz)
    }

    // (Tim) The card gets initialised at 400 kHz. Once it is mounted, the recorder calls
    // this to switch the SPI bus up to 1 MHz for the actual data
    #[cfg(feature = "recording")]
    pub fn set_recording_transfer_clock(&self) {
        self.volume_manager.device(|card| {
            card.spi(|device| {
                device
                    .bus_mut()
                    .apply_config(
                        &esp_hal::spi::master::Config::default()
                            .with_frequency(esp_hal::time::Rate::from_mhz(1)),
                    )
                    .expect("SD transfer clock configuration failed");
            })
        });
    }

    // (Tim) Adds one line of text to LOGS/RECORDER.TXT, creating the LOGS folder the first
    // time. The recorder only calls this between takes, never while frames are being written
    #[cfg(feature = "recording")]
    pub fn append_diagnostic(&self, entry: &str) -> Result<(), embedded_sdmmc::Error<SdCardError>> {
        let vol = self.volume_manager.open_volume(VolumeIdx(0))?;
        let root = vol.open_root_dir()?;

        let logs = match root.open_dir("LOGS") {
            Err(embedded_sdmmc::Error::NotFound) => {
                root.make_dir_in_dir("LOGS")?;
                root.open_dir("LOGS")?
            }
            result => result?,
        };

        let file = logs.open_file_in_dir("RECORDER.TXT", Mode::ReadWriteCreateOrAppend)?;
        let before = file.length();
        file.write(entry.as_bytes())?;

        if file.length().checked_sub(before) != Some(entry.len() as u32) {
            return Err(embedded_sdmmc::Error::NotEnoughSpace);
        }

        file.close()?;
        logs.close()?;
        root.close()?;
        vol.close()
    }

    // (Tim) Starts a new recording: creates the file (this FAILS if the name already
    // exists, so nothing can be overwritten), then writes and flushes the 16-byte header
    // The returned file stays open until the recorder closes it at the end of the take
    pub fn create_recording(
        &self,
        name: &str,
    ) -> Result<RecordingFile<'_>, embedded_sdmmc::Error<SdCardError>> {
        let (result, volume, directory, file) = self.open_file_in_root(name, Mode::ReadWriteCreate);

        if let Err(error) = result {
            self.close_whats_open(volume, directory, file);
            return Err(error);
        }

        let session = RecordingFile {
            file: file.unwrap(),
            directory: directory.unwrap(),
            volume: volume.unwrap(),
        };

        let result = session
            .file
            .write(&Self::create_header())
            .and_then(|_| session.file.flush());

        if let Err(error) = result {
            let _ = session.close();
            return Err(error);
        }

        Ok(session)
    }

    pub fn write(
        &self,
        data: &[u8],
        filename: &str,
    ) -> Result<(), embedded_sdmmc::Error<SdCardError>> {
        debug!(
            "Attempting to write {} kb to file {}",
            data.len() / 1024,
            filename
        );

        let (result, volume, directory, file) =
            self.open_file_in_root(filename, Mode::ReadWriteCreateOrAppend);

        if result.is_err() {
            self.close_whats_open(volume, directory, file);
            return Err(result.unwrap_err());
        }
        let file = file.unwrap();

        // If creating a new file, first write the 16-byte header on top
        if file.length() == 0 {
            if let Err(e) = file.write(&Self::create_header()) {
                error!("Unable to write header to {}. {:#?}", filename, e);
                self.close_whats_open(volume, directory, Some(file));
                return Err(e);
            }
        }

        if let Err(e) = file.write(&data) {
            error!("Unable to write data to {}. {:#?}", filename, e);
            self.close_whats_open(volume, directory, Some(file));
            return Err(e);
        }

        self.close_whats_open(volume, directory, Some(file));
        Ok(())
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
