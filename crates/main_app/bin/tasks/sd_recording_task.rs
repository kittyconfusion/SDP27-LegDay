pub struct Recording {
    // STRUCTURE
    // 2  bytes Block Size in bytes, inclusive
    // Followed by whole 120-byte little-endian frames, then zero padding.
    // TODO(Nathan, Tim): agree on file version/decoder. The outer inclusive
    // length stays BIG endian for Nathan's existing SD block convention.
    // A .leg file is not a flat stream of 120-byte frames. Old 40-byte files
    // are incompatible; decoders must explicitly select this new format.
    // .............................
    // end padded with 0 until BUFFER_SIZE
    write_buffer: [u8; BUFFER_SIZE],
    // Current place in the write_buffer
    // don't need > 64k block so even though usize is u32, will cast to u16 when transcribing
    cursor: usize,
    currently_recording: bool,
    file_num: u16,
}

impl Recording {
    pub const fn new() -> Self {
        Self {
            write_buffer: [0; BUFFER_SIZE],
            cursor: 2,
            currently_recording: false,
            file_num: 0,
        }
    }

    pub async fn stop_recording(&mut self) {
        self.currently_recording = false;

        // always upload remaining data to buffer
        if self.cursor > 2 {
            self.upload_buffer().await;
        }
    }

    pub fn start_recording(&mut self, file_num: u16) {
        self.write_buffer.fill(0);
        self.file_num = file_num;
        self.cursor = 2;
        self.currently_recording = true;
    }

    // Transcribe the final write_buffer used length and upload its data to the thread-shared ring buffer
    pub async fn upload_buffer(&mut self) {
        self.write_buffer[0..2].copy_from_slice(&(self.cursor as u16).to_be_bytes());

        {
            let mut ring = RING.lock().await;
            // Never silently overwrite an older block in a full ring.
            // TODO(Nathan, Tim): agree overflow policy/backpressure. Currently
            // drop the new block, log it, and leave frame sequence gaps visible.
            if ring.is_full() {
                warn!(
                    "Sensor SD queue full: dropping block for session {}",
                    self.file_num
                );
            } else {
                ring.enqueue((self.file_num, self.write_buffer));
            }
        }

        self.write_buffer.fill(0); // Partial final blocks must not retain old samples.
        self.cursor = 2; // Reserved for final write_buffer length
    }

    // Writes to the write_buffer an input sensor record and initiate an "upload" if almost full
    pub async fn write_to_buffer(&mut self, data: &[u8]) {
        let end = self.cursor + data.len();

        if end < self.write_buffer.len() {
            self.write_buffer[self.cursor..end].copy_from_slice(data);
            self.cursor = end;
        } else {
            error!("Write to buffer is attempting to overflow!");
        }

        // let's initiate a write due to a full (or about to be full) buffer!
        if end + BYTES_PER_RECORD >= self.write_buffer.len() {
            self.upload_buffer().await;
        }
    }
}
