//! How a .LEG recording is laid out on the SD card
//!
//! ```text
//!   [ 16-byte file header ][ 12 kB block ][ 12 kB block ] ... [ last 12 kB block ]
//! ```
//!
//! Every block starts with a 2-byte "used length" (which counts those 2 bytes too),
//! followed by whole 120-byte sensor frames and then zero padding up to 12 kB. A frame is
//! never split across two blocks. 102 frames fit in a block, so a full one has a used
//! length of 2 + 102 x 120 = 12,242
//!
//! Careful with byte order: the header fields and the used length are BIG-endian, while
//! everything inside a sensor frame is little-endian
//!
//! The firmware writer and the Python decoders (tools/leg_header.py) both follow this file

use crate::fused::FUSED_FRAME_WIRE_BYTES;

pub const BLOCK_BYTES: usize = 12 * 1024;
pub const HEADER_BYTES: usize = 16;

// The block size has to fit in the header's 2-byte field
const _: () = assert!(BLOCK_BYTES <= u16::MAX as usize);

// The 16-byte file header (Nathan's format):
//
//   bytes 0-1     "NW"  marks the file as one of our recordings
//   bytes 2-3     block size in bytes, so the decoders never have to guess it
//   bytes 4-5     nominal sample rate in Hz
//   bytes 6-15    zero, spare
pub fn header(sample_hz: u16) -> [u8; HEADER_BYTES] {
    let mut header = [0; HEADER_BYTES];

    header[..2].copy_from_slice(b"NW");
    header[2..4].copy_from_slice(&(BLOCK_BYTES as u16).to_be_bytes());
    header[4..6].copy_from_slice(&sample_hz.to_be_bytes());

    header
}

// One block being filled with frames in RAM, before it gets written to the card in one go
pub struct RecordingBlock {
    bytes: [u8; BLOCK_BYTES],

    // Where the next frame goes. Starts at 2 because bytes 0-1 hold the used length
    used: usize,
}

impl RecordingBlock {
    pub const fn new() -> Self {
        Self {
            bytes: [0; BLOCK_BYTES],
            used: 2,
        }
    }

    /// Adds one frame. Returns true when there is NO room left for another frame, which
    /// means the caller has to take() the block and write it out before pushing again.
    pub fn push(&mut self, frame: &[u8; FUSED_FRAME_WIRE_BYTES]) -> bool {
        let end = self.used + frame.len();

        self.bytes[self.used..end].copy_from_slice(frame);
        self.used = end;

        end + frame.len() > BLOCK_BYTES
    }

    /// Finishes the block so it is ready to write: fills in the used length, zeroes the
    /// leftover space and starts over for the next block. Returns None if no frames were
    /// pushed, so an empty block never gets written. Used for full blocks and for the
    /// partly filled last block of a take.
    pub fn take(&mut self) -> Option<&[u8; BLOCK_BYTES]> {
        if self.used == 2 {
            return None;
        }

        self.bytes[..2].copy_from_slice(&(self.used as u16).to_be_bytes());

        // Without this, the tail of a short last block would still hold old frames
        self.bytes[self.used..].fill(0);
        self.used = 2;

        Some(&self.bytes)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn full_block_then_partial_block_has_no_stale_frames() {
        // "NW", block size 12288 = 0x3000, sample rate 225 = 0x00E1
        assert_eq!(&header(225)[..6], b"NW\x30\x00\x00\xe1");

        let mut block = RecordingBlock::new();
        let frame = [0xff; FUSED_FRAME_WIRE_BYTES];

        // Only the 102nd frame should report the block as full
        for index in 0..102 {
            assert_eq!(block.push(&frame), index == 101);
        }

        let full = block.take().unwrap();
        assert_eq!(&full[..2], &12242_u16.to_be_bytes());
        assert!(full[12242..].iter().all(|&v| v == 0));

        // A one-frame last block must not carry leftovers from the full block before it
        block.push(&frame);
        let tail = block.take().unwrap();
        assert_eq!(&tail[..2], &122_u16.to_be_bytes());
        assert!(tail[122..].iter().all(|&v| v == 0));

        assert!(block.take().is_none());
    }
}
