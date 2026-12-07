//! On-card envelope around the little-endian sensor frames.
use crate::fused::FUSED_FRAME_WIRE_BYTES;

pub const BLOCK_BYTES: usize = 12 * 1024;
pub const HEADER_BYTES: usize = 16;
const _: () = assert!(BLOCK_BYTES <= u16::MAX as usize);

pub fn header(sample_hz: u16) -> [u8; HEADER_BYTES] {
    let mut header = [0; HEADER_BYTES];
    header[..2].copy_from_slice(b"NW");
    header[2..4].copy_from_slice(&(BLOCK_BYTES as u16).to_be_bytes());
    header[4..6].copy_from_slice(&sample_hz.to_be_bytes());
    header
}

pub struct RecordingBlock {
    bytes: [u8; BLOCK_BYTES],
    used: usize,
}

impl RecordingBlock {
    pub const fn new() -> Self {
        Self {
            bytes: [0; BLOCK_BYTES],
            used: 2,
        }
    }

    /// Returns true when the caller needs to flush before pushing another frame.
    pub fn push(&mut self, frame: &[u8; FUSED_FRAME_WIRE_BYTES]) -> bool {
        let end = self.used + frame.len();
        self.bytes[self.used..end].copy_from_slice(frame);
        self.used = end;
        end + frame.len() > BLOCK_BYTES
    }

    /// Seal a full or final block and reset the cursor for the next write.
    pub fn take(&mut self) -> Option<&[u8; BLOCK_BYTES]> {
        if self.used == 2 {
            return None;
        }
        self.bytes[..2].copy_from_slice(&(self.used as u16).to_be_bytes());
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
        assert_eq!(&header(225)[..6], b"NW\x30\x00\x00\xe1");
        let mut block = RecordingBlock::new();
        let frame = [0xff; FUSED_FRAME_WIRE_BYTES];
        for index in 0..102 {
            assert_eq!(block.push(&frame), index == 101);
        }
        let full = block.take().unwrap();
        assert_eq!(&full[..2], &12242_u16.to_be_bytes());
        assert!(full[12242..].iter().all(|&v| v == 0));
        block.push(&frame);
        let tail = block.take().unwrap();
        assert_eq!(&tail[..2], &122_u16.to_be_bytes());
        assert!(tail[122..].iter().all(|&v| v == 0));
        assert!(block.take().is_none());
    }
}
