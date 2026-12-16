//! Read-only views of the selected .LEG file. Rows are formatted on demand
//! from one cached frame. Moving the cursor never opens or reads the card.
use super::{
    navigation::{Menu, Page},
    storage::Header,
};
use core::fmt::{self, Write};
use legday_core::{
    fused::{FUSED_FRAME_WIRE_BYTES, status},
    leg_file::{BLOCK_BYTES, HEADER_BYTES},
};

pub const IMUS: [&str; 4] = [
    "IMU 1 NP UPPER",
    "IMU 2 NP LOWER",
    "IMU 3 P UPPER",
    "IMU 4 P LOWER",
];

// 18 glyphs fit between the selection arrow and the right edge of
// the partial-refresh area. Never draw into the fixed red badge.
#[derive(Default)]
pub struct Line {
    bytes: [u8; 18],
    len: usize,
}

impl Line {
    pub fn text(&self) -> &str {
        core::str::from_utf8(&self.bytes[..self.len]).unwrap_or("")
    }
}

impl Write for Line {
    fn write_str(&mut self, text: &str) -> fmt::Result {
        let end = self.len + text.len();
        if end > self.bytes.len() || !text.is_ascii() {
            return Err(fmt::Error);
        }
        self.bytes[self.len..end].copy_from_slice(text.as_bytes());
        self.len = end;
        Ok(())
    }
}

#[derive(Clone, Copy)]
pub enum Field {
    Back,
    Format,
    Rate,
    BlockSize,
    Bytes,
    Blocks,
    Frames,
    Span,
    Check,
    FrameSize,
    HeaderSize,
    Sequence,
    ImuMask,
    PressureMask,
    Seconds,
    Micros,
    Status,
    Source,
    Imu(usize),
    Pressure,
    Fresh,
    Accel(usize),
    Gyro(usize),
    Quat,
    Q(usize),
    Adc(usize),
    Missing,
}

use Field::*;

impl Menu {
    pub fn fields(&self) -> &'static [Field] {
        match self.page {
            Page::Info => &[
                Back, Rate, BlockSize, Bytes, Blocks, Frames, Span, Check, Format, HeaderSize,
                FrameSize, Back,
            ],
            Page::Readback if self.info.first.is_none() => &[Back, Missing],
            Page::Readback => &[
                Back,
                Sequence,
                ImuMask,
                PressureMask,
                Seconds,
                Micros,
                Status,
                Source,
                Imu(0),
                Imu(1),
                Imu(2),
                Imu(3),
                Pressure,
                Back,
            ],
            Page::Imu(_) => &[
                Back,
                Fresh,
                Accel(0),
                Accel(1),
                Accel(2),
                Gyro(0),
                Gyro(1),
                Gyro(2),
                Quat,
                Q(0),
                Q(1),
                Q(2),
                Back,
            ],
            Page::Pressure => &[Back, PressureMask, Adc(0), Adc(1), Adc(2), Adc(3), Back],
            _ => &[],
        }
    }

    pub fn line(&self, index: usize) -> Line {
        let mut line = Line::default();
        let result = if let Some(&field) = self.fields().get(index) {
            self.describe(field, &mut line)
        } else {
            line.write_str(self.item(index))
        };
        if result.is_err() {
            line = Line::default();
            let _ = line.write_str("VALUE TOO LONG");
        }
        line
    }

    fn describe(&self, field: Field, out: &mut Line) -> fmt::Result {
        let info = &self.info;
        let totals = &self.totals;
        let nw = matches!(info.header, Header::Nw { .. });
        match field {
            Back => out.write_str("BACK"),
            Rate => match info.header {
                Header::Nw { hz, .. } => write!(out, "NW HZ {hz}"),
                Header::Legacy => out.write_str("HZ UNKNOWN"),
                Header::Invalid => out.write_str("INVALID NW HEADER"),
            },
            BlockSize => match info.header {
                Header::Nw { block, .. } => write!(out, "BLOCK {block}"),
                Header::Legacy => write!(out, "ASSUME BLOCK {BLOCK_BYTES}"),
                Header::Invalid => out.write_str("BLOCK UNKNOWN"),
            },
            Bytes => write!(out, "BYTES {}", info.bytes),
            Blocks if info.header == Header::Invalid => out.write_str("BLOCKS UNKNOWN"),
            Blocks => write!(out, "BLOCKS {}", totals.blocks),
            Frames => match totals.frames {
                Some(n) => write!(out, "FRAMES {n}"),
                None => out.write_str("FRAMES UNKNOWN"),
            },
            Span => match totals.span_us {
                Some(us) if us / 1000 < 10_000_000_000 => write!(out, "SPAN MS {}", us / 1000),
                Some(_) => out.write_str("SPAN OUT OF RANGE"),
                None => out.write_str("SPAN UNKNOWN"),
            },
            Check => out.write_str(totals.issue.unwrap_or("BLOCK LENGTHS OK")),
            Format => out.write_str(match info.header {
                Header::Legacy => "NO NW HEADER",
                Header::Invalid => "INVALID NW HEADER",
                Header::Nw { .. } => "FORMAT NW",
            }),
            HeaderSize if info.header == Header::Invalid => out.write_str("CHECK HEADER"),
            HeaderSize => write!(out, "HEADER BYTES {}", if nw { HEADER_BYTES } else { 0 }),
            FrameSize => write!(out, "FRAME BYTES {FUSED_FRAME_WIRE_BYTES}"),
            Missing => out.write_str("NO VALID FRAME"),
            _ => self.sample_line(field, out),
        }
    }

    fn sample_line(&self, field: Field, out: &mut Line) -> fmt::Result {
        let Some(frame) = self.info.first.as_ref() else {
            return out.write_str("NO VALID FRAME");
        };
        let raw = &frame.raw;
        let flags = raw.status_flags;
        let slot = if let Page::Imu(i) = self.page { i } else { 0 };
        let fresh = raw.valid_imu_mask & (1 << slot) != 0;
        let sample = &raw.imus[slot];
        let q = frame.quat6[slot];
        let source = flags & status::ORIENTATION_SOURCE_MASK;
        let axis = ["X", "Y", "Z"];
        match field {
            Sequence => write!(out, "SEQ {}", raw.sequence),
            ImuMask => write!(out, "IMU MASK {:04b}", raw.valid_imu_mask),
            PressureMask => write!(out, "FSR MASK {:04b}", raw.valid_pressure_mask),
            // Splitting preserves every microsecond, even with long uptimes.
            Seconds => {
                let sec = raw.timestamp_us / 1_000_000;
                if sec < 1_000_000_000 {
                    write!(out, "TIME SEC {sec}")
                } else {
                    write!(out, "T S {sec}")
                }
            }
            Micros => write!(out, "PLUS US {:06}", raw.timestamp_us % 1_000_000),
            Status => write!(out, "STATUS 0X{flags:04X}"),
            Source => out.write_str(if flags & status::SYNTHETIC != 0 {
                "SYNTHETIC FRAME"
            } else {
                match source {
                    status::ORIENTATION_DMP => "FUSION DMP",
                    status::ORIENTATION_SOFTWARE => "FUSION SOFTWARE",
                    status::ORIENTATION_NONE => "NO FUSION",
                    _ => "UNKNOWN FUSION",
                }
            }),
            Imu(i) => write!(out, "{} >", IMUS[i]),
            Pressure => out.write_str("PRESSURES >"),
            Fresh => write!(
                out,
                "SLOT {slot} {}",
                if fresh { "FRESH" } else { "NOT FRESH" }
            ),
            Accel(i) => write!(out, "ACC {} {}", axis[i], sample.accel[i]),
            Gyro(i) => write!(out, "GYRO {} {}", axis[i], sample.gyro[i]),
            Quat => out.write_str(
                if fresh
                    && matches!(
                        source,
                        status::ORIENTATION_DMP | status::ORIENTATION_SOFTWARE
                    )
                {
                    "QUAT Q30 PRESENT"
                } else {
                    "QUAT Q30 UNAVAIL"
                },
            ),
            Q(i) => write!(out, "Q{} {}", axis[i], [q.x, q.y, q.z][i]),
            Adc(i) => write!(
                out,
                "A{i} {} {}",
                raw.pressure_adc[i],
                if raw.valid_pressure_mask & (1 << i) != 0 {
                    "SAMPLED"
                } else {
                    "INVALID"
                }
            ),
            _ => Err(fmt::Error),
        }
    }
}
