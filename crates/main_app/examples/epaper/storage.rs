//! FAT services for the display demo. No RTC is connected on the breadboard.
use embedded_sdmmc::{TimeSource, Timestamp};

pub struct Clock;

impl TimeSource for Clock {
    fn get_timestamp(&self) -> Timestamp {
        Timestamp {
            year_since_1970: 10,
            zero_indexed_month: 0,
            zero_indexed_day: 0,
            hours: 0,
            minutes: 0,
            seconds: 0,
        }
    }
}

use core::ops::ControlFlow;
use embedded_sdmmc::{BlockDevice, Directory, Error, File, Mode, ShortFileName};
use legday_core::{
    fused::{FUSED_FRAME_WIRE_BYTES, FusedFrame, status},
    leg_file::{self, BLOCK_BYTES, HEADER_BYTES, RecordingBlock},
};

const HZ: u16 = 225;
const TRASH: &str = "LEGTRASH";
type Root<'a, D> = Directory<'a, D, Clock, 4, 4, 1>;
type Handle<'a, D> = File<'a, D, Clock, 4, 4, 1>;
pub type Result<T> = core::result::Result<T, &'static str>;

// All names in the browser are FAT short names. Keep a stable copy of the
// selected name, so resorting the list cannot change a pending operation.
#[derive(Default, Debug, Copy, Clone, PartialEq, Eq, PartialOrd, Ord)]
pub struct Name([u8; 12]);

impl Name {
    pub fn text(&self) -> &str {
        let end = self.0.iter().position(|&c| c == 0).unwrap_or(12);
        core::str::from_utf8(&self.0[..end]).unwrap_or("")
    }

    fn leg(sfn: ShortFileName) -> Self {
        let mut name = Self::default();
        let n = sfn.base_name().len();
        name.0[..n].copy_from_slice(sfn.base_name());
        name.0[n..n + 4].copy_from_slice(b".LEG");
        name
    }

    fn marker(mut self) -> Self {
        let n = self.text().len();
        self.0[n - 3..n].copy_from_slice(b"DEL");
        self
    }

    fn demo(id: u32) -> Self {
        let mut name = Self(*b"DEMO0000.LEG");
        for (i, byte) in name.0[4..8].iter_mut().rev().enumerate() {
            *byte += ((id / 10u32.pow(i as u32)) % 10) as u8;
        }
        name
    }
}

pub const LIMIT: usize = 512;
pub struct Catalog {
    names: [Name; LIMIT],
    pub count: usize,
    pub trashed: usize,
}

impl Catalog {
    pub const fn new() -> Self {
        Self {
            names: [Name([0; 12]); LIMIT],
            count: 0,
            trashed: 0,
        }
    }

    pub fn list(&self, trash: bool) -> &[Name] {
        if trash {
            &self.names[self.count..self.count + self.trashed]
        } else {
            &self.names[..self.count]
        }
    }

    pub fn next_name(&self) -> Result<Name> {
        let all = &self.names[..self.count + self.trashed];
        if all.len() == LIMIT {
            return Err("LIST FULL");
        }
        let last = all
            .iter()
            .filter_map(|n| {
                n.text()
                    .strip_prefix("DEMO")?
                    .strip_suffix(".LEG")?
                    .parse::<u32>()
                    .ok()
            })
            .max()
            .unwrap_or(0);
        if last >= 9999 {
            return Err("NO FREE NAME");
        }
        Ok(Name::demo(last + 1))
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Header {
    #[default]
    Legacy,
    Nw {
        block: u16,
        hz: u16,
    },
    Invalid,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Info {
    pub bytes: u32,
    pub header: Header,
    pub first: Option<(u32, u8, u8, bool)>,
}

pub struct Storage<'a, D: BlockDevice> {
    pub root: Option<Root<'a, D>>,
    pub catalog: &'a mut Catalog,
    writer: Option<Handle<'a, D>>,
    block: &'a mut RecordingBlock,
    pub frames: u32,
}

fn write_check<D: BlockDevice>(file: &Handle<'_, D>, bytes: &[u8]) -> Result<()> {
    let end = file
        .length()
        .checked_add(bytes.len() as u32)
        .ok_or("FILE TOO LARGE")?;
    file.write(bytes).map_err(|_| "WRITE FAILED")?;
    if file.length() != end {
        return Err("CARD FULL");
    }
    file.flush().map_err(|_| "FLUSH FAILED")
}

fn read_exact<D: BlockDevice>(file: &Handle<'_, D>, mut bytes: &mut [u8]) -> Result<()> {
    while !bytes.is_empty() {
        let n = file.read(bytes).map_err(|_| "READ FAILED")?;
        if n == 0 {
            return Err("SHORT FILE");
        }
        bytes = &mut bytes[n..];
    }
    Ok(())
}

impl<'a, D: BlockDevice> Storage<'a, D> {
    pub fn new(
        root: Option<Root<'a, D>>,
        catalog: &'a mut Catalog,
        block: &'a mut RecordingBlock,
    ) -> Self {
        Self {
            root,
            catalog,
            block,
            writer: None,
            frames: 0,
        }
    }

    fn dir(&self) -> Result<&Root<'a, D>> {
        self.root.as_ref().ok_or("SD OFFLINE")
    }

    pub fn scan(&mut self) -> Result<()> {
        let root = self.root.as_ref().ok_or("SD OFFLINE")?;
        let list = &mut *self.catalog;
        list.count = 0;
        list.trashed = 0;
        let mut overflow = false;
        root.iterate_dir(|entry| {
            if !entry.attributes.is_directory()
                && !entry.attributes.is_volume()
                && !entry.attributes.is_hidden()
                && entry.name.extension().eq_ignore_ascii_case(b"LEG")
                && entry.name.base_name().is_ascii()
            {
                if list.count == LIMIT {
                    overflow = true;
                    return ControlFlow::Break(());
                }
                list.names[list.count] = Name::leg(entry.name);
                list.count += 1;
            }
            ControlFlow::Continue(())
        })
        .map_err(|_| "LIST FAILED")?;
        if overflow {
            return Err("OVER 512 FILES");
        }
        // A zero-byte marker hides a take from the normal list. Never unlink
        // or truncate a recording, even on a failed retake or power loss.
        match root.open_dir(TRASH) {
            Ok(dir) => {
                dir.iterate_dir(|e| {
                    if e.name.extension() == b"DEL" && e.size == 0 && !e.attributes.is_directory() {
                        let name = Name::leg(e.name);
                        if let Some(i) = list.names[..list.count].iter().position(|n| *n == name) {
                            list.count -= 1;
                            list.names.swap(i, list.count);
                            list.trashed += 1;
                        }
                    }
                    ControlFlow::Continue(())
                })
                .map_err(|_| "TRASH READ ERROR")?;
                dir.close().map_err(|_| "TRASH CLOSE ERROR")?;
            }
            Err(Error::NotFound) => {}
            Err(_) => return Err("TRASH UNAVAILABLE"),
        }
        // Demo takes first, then numbered recordings in descending numeric order.
        list.names[..list.count].sort_unstable_by_key(|n| {
            core::cmp::Reverse((n.text().starts_with("DEMO"), n.text().len(), *n))
        });
        list.names[list.count..list.count + list.trashed].sort_unstable();
        Ok(())
    }

    pub fn trash(&mut self, name: Name, restore: bool) -> Result<()> {
        let root = self.dir()?;
        if !self.catalog.list(restore).contains(&name) {
            return Err("FILE LIST CHANGED");
        }
        let dir = match root.open_dir(TRASH) {
            Ok(dir) => dir,
            Err(Error::NotFound) if !restore => {
                root.make_dir_in_dir(TRASH)
                    .map_err(|_| "TRASH CREATE ERR")?;
                root.open_dir(TRASH).map_err(|_| "TRASH OPEN ERROR")?
            }
            Err(_) => return Err("TRASH OPEN ERROR"),
        };
        let marker = name.marker();
        if restore {
            let entry = dir
                .find_directory_entry(marker.text())
                .map_err(|_| "MARKER MISSING")?;
            if entry.size != 0 || entry.attributes.is_directory() || entry.attributes.is_read_only()
            {
                return Err("INVALID MARKER");
            }
            dir.delete_entry_in_dir(marker.text())
                .map_err(|_| "RESTORE FAILED")?;
        } else {
            dir.open_file_in_dir(marker.text(), Mode::ReadWriteCreate)
                .map_err(|_| "TRASH FAILED")?
                .close()
                .map_err(|_| "MARKER CLOSE ERR")?;
        }
        dir.close().map_err(|_| "TRASH CLOSE ERROR")?;
        self.scan()?;
        if !self.catalog.list(!restore).contains(&name) {
            return Err("CHECK TRASH");
        }
        Ok(())
    }

    pub fn info(&self, name: Name) -> Result<Info> {
        let file = self
            .dir()?
            .open_file_in_dir(name.text(), Mode::ReadOnly)
            .map_err(|_| "FILE OPEN FAILED")?;
        let mut info = Info {
            bytes: file.length(),
            ..Info::default()
        };
        let mut bytes = [0u8; HEADER_BYTES];
        let n = bytes.len().min(info.bytes as usize);
        read_exact(&file, &mut bytes[..n])?;
        let (start, block) = if bytes.starts_with(b"NW") {
            let block = u16::from_be_bytes([bytes[2], bytes[3]]);
            let hz = u16::from_be_bytes([bytes[4], bytes[5]]);
            if n < HEADER_BYTES
                || (block as usize) < FUSED_FRAME_WIRE_BYTES + 2
                || hz == 0
                || bytes[6..].iter().any(|b| *b != 0)
            {
                info.header = Header::Invalid;
                file.close().map_err(|_| "FILE CLOSE ERROR")?;
                return Ok(info);
            }
            info.header = Header::Nw { block, hz };
            (HEADER_BYTES, block as usize)
        } else {
            (0, BLOCK_BYTES)
        };
        if info.bytes as usize >= start + block {
            file.seek_from_start(start as u32)
                .map_err(|_| "SEEK FAILED")?;
            let mut size = [0; 2];
            read_exact(&file, &mut size)?;
            let used = u16::from_be_bytes(size) as usize;
            if used > 2 && used <= block && (used - 2) % FUSED_FRAME_WIRE_BYTES == 0 {
                let mut data = [0; FUSED_FRAME_WIRE_BYTES];
                read_exact(&file, &mut data)?;
                let raw = FusedFrame::decode_le(&data).raw;
                info.first = Some((
                    raw.sequence,
                    raw.valid_imu_mask,
                    raw.valid_pressure_mask,
                    raw.status_flags & status::SYNTHETIC != 0,
                ));
            }
        }
        file.close().map_err(|_| "FILE CLOSE ERROR")?;
        Ok(info)
    }

    pub fn start(&mut self, name: Name) -> Result<()> {
        if self.writer.is_some() || self.catalog.next_name()? != name {
            return Err("CHECK FILENAME");
        }
        let file = self
            .dir()?
            .open_file_in_dir(name.text(), Mode::ReadWriteCreate)
            .map_err(|_| "CREATE FAILED")?;
        write_check(&file, &leg_file::header(HZ))?;
        self.frames = 0;
        self.writer = Some(file);
        Ok(())
    }

    // Synthetic frames use a fixed sample clock. Catch up after a display or FAT
    // transfer without pretending a hardware sensor was sampled during that time.
    pub fn tick(&mut self, elapsed_ms: u64) -> Result<()> {
        let file = self.writer.as_ref().ok_or("NO OPEN FILE")?;
        let due = (elapsed_ms * u64::from(HZ)).div_ceil(1000).max(1);
        if due > 35_000_000 {
            return Err("FILE TOO LARGE");
        }
        while u64::from(self.frames) < due {
            let mut frame = FusedFrame::ZERO;
            frame.raw.sequence = self.frames;
            frame.raw.timestamp_us = u64::from(self.frames) * 1_000_000 / u64::from(HZ);
            frame.raw.status_flags = status::SYNTHETIC;
            self.frames += 1;
            if self.block.push(&frame.encode_le()) {
                write_check(file, self.block.take().ok_or("EMPTY BLOCK")?)?;
            }
        }
        Ok(())
    }

    pub fn stop(&mut self, name: Name, ms: u64) -> Result<Info> {
        self.tick(ms)?;
        let file = self.writer.take().ok_or("NO OPEN FILE")?;
        if let Some(tail) = self.block.take() {
            write_check(&file, tail)?
        }
        let size = file.length();
        file.close().map_err(|_| "CLOSE FAILED")?;
        let info = self.info(name)?;
        let per = (BLOCK_BYTES - 2) / FUSED_FRAME_WIRE_BYTES;
        let expected = HEADER_BYTES + (self.frames as usize).div_ceil(per) * BLOCK_BYTES;
        if size as usize != expected
            || info.bytes != size
            || info.header
                != (Header::Nw {
                    block: BLOCK_BYTES as u16,
                    hz: HZ,
                })
            || info.first != Some((0, 0, 0, true))
        {
            return Err("VERIFY FAILED");
        }
        self.scan()?;
        Ok(info)
    }

    pub fn abort(&mut self) {
        if let Some(file) = self.writer.take() {
            let _ = file.close();
        }
        self.block.take();
    }
}
