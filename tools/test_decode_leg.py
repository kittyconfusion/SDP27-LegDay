import csv
import hashlib
import json
from pathlib import Path
import struct
import tempfile
import unittest

from decode_leg import CSV_FIELDS, decode, detect_block_size


def frame(timestamp=1000, sequence=0, imu_mask=13, pressure_mask=5, flags=0x1a02):
    # Construct independent wire fixtures, including signed extrema and an
    # unavailable slot with nonzero bytes to check that CSV does not sanitize it.
    imu = [-32768, 32767, 0, 12345, -987, 1] + [99] * 6 + [42] * 12
    pressure = [0, 4095, 2048, 1234]
    quat = [123456789, -22222222, 33333333] + [99, 100, 101] + [0] * 6
    return struct.pack("<QIBBH24h4H12i", timestamp, sequence, imu_mask,
                       pressure_mask, flags, *imu, *pressure, *quat)


def block(payload, size):
    used = len(payload) + 2
    return used.to_bytes(2, "big") + payload + bytes(size - used)


class DecoderTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.root = Path(self.directory.name)
        self.source = self.root / "capture.LEG"

    def test_raw_signed_fields_offsets_flags_and_automatic_block_detection(self):
        self.source.write_bytes(block(frame(), 12288) + block(frame(5444, 1), 12288))
        self.assertEqual(detect_block_size(self.source), 12288)
        summary = decode(self.source)
        with self.source.with_suffix(".csv").open(newline="") as source:
            rows = list(csv.DictReader(source))
        self.assertEqual(list(rows[0]), CSV_FIELDS)
        self.assertEqual(rows[0]["imu0_ax"], "-32768")
        self.assertEqual(rows[0]["imu0_gx"], "12345")
        self.assertEqual(rows[0]["imu1_ax"], "99")
        self.assertEqual(rows[0]["imu1_valid"], "0")
        self.assertEqual(rows[0]["imu0_qx_q30"], "123456789")
        self.assertEqual(rows[0]["imu0_qy_q30"], "-22222222")
        self.assertEqual(rows[0]["status_flags"], "6658")
        self.assertEqual(rows[0]["status_flags_hex"], "0x1A02")
        self.assertEqual(rows[0]["pressure2_adc"], "2048")
        self.assertEqual(rows[0]["file_offset"], "2")
        self.assertEqual(rows[1]["file_offset"], "12290")
        self.assertEqual(rows[1]["dt_us"], "4444")
        self.assertEqual(summary["fresh_frames_per_imu"], [2, 0, 2, 2])
        self.assertTrue(any("slot 1 is never marked fresh" in note for note in summary["warnings"]))
        self.assertNotIn("imu1_ax", summary["channel_raw_ranges"])
        self.assertEqual(summary["available_quaternion_frames_per_imu"], [2, 0, 2, 2])
        self.assertEqual(summary["range_settings"][0]["accel_range_g"], 8)
        self.assertEqual(summary["range_settings"][0]["gyro_range_dps"], 1000)
        self.assertEqual(summary["frame_intervals_us"]["median"], 4444)
        self.assertEqual(json.loads(self.source.with_suffix(".summary.json").read_text()), summary)

    def test_nw_header_uses_declared_layout_and_absolute_offsets(self):
        prefix = b"NW" + struct.pack(">HH", 1000, 180) + bytes(10)
        data = prefix + block(frame(), 1000) + block(frame(6555, 1), 1000)
        self.source.write_bytes(data)
        self.assertEqual(detect_block_size(self.source), 1000)
        summary = decode(self.source)
        self.assertEqual(summary["block_bytes"], 1000)
        self.assertEqual(summary["nominal_sample_hz"], 180)
        self.assertEqual(summary["file_header_bytes"], 16)
        self.assertEqual(summary["input_sha256"], hashlib.sha256(data).hexdigest())
        with self.source.with_suffix(".csv").open() as source:
            self.assertEqual([r["file_offset"] for r in csv.DictReader(source)], ["18", "1018"])
        with self.assertRaisesRegex(ValueError, "conflicts"):
            decode(self.source, block_bytes=512, force=True)

    def test_nw_truncated_header_invalid_fields_and_partial_physical_block(self):
        for data in (b"NW", b"NW" + bytes(14),
                     b"NW" + struct.pack(">HH", 512, 225) + bytes(9) + b"x",
                     b"NW" + struct.pack(">HH", 512, 225) + bytes(10) + block(frame(), 512)[:-1]):
            with self.subTest(data=data[:16]), self.assertRaises(ValueError):
                self.source.write_bytes(data)
                decode(self.source)

    def test_sequence_wrap_gaps_duplicates_backward_time_and_even_median(self):
        payload = b"".join([
            frame(1000, 0xffffffff), frame(5000, 0), frame(11000, 3),
            frame(11000, 3), frame(9000, 1),
        ])
        self.source.write_bytes(block(payload, 8192))
        summary = decode(self.source)
        self.assertEqual(summary["sequence_wraps"], 1)
        self.assertEqual(summary["missing_frame_sequence_numbers"], 2)
        self.assertEqual(summary["duplicate_sequences"], 1)
        self.assertEqual(summary["backward_sequence_jumps"], 1)
        self.assertEqual(summary["nonincreasing_timestamps"], 2)
        self.assertIsNone(summary["frame_rate_hz"])
        self.assertEqual(summary["frame_intervals_us"]["median"], 2000)
        self.assertEqual(summary["frame_intervals_us"]["above_5000_us"], 1)

    def test_unavailable_quaternions_are_not_interpreted_as_valid(self):
        self.source.write_bytes(block(frame(flags=0x1a00), 8192))
        summary = decode(self.source)
        self.assertEqual(summary["available_quaternion_frames_per_imu"], [0] * 4)
        self.assertTrue(any("No available quaternions" in note for note in summary["warnings"]))

    def test_rejects_truncation_bad_lengths_and_padding_without_partial_outputs(self):
        valid = block(frame(), 8192)
        for data in [valid[:-1], b"\x00\x2a" + valid[2:], valid[:-1] + b"x", b""]:
            with self.subTest(length=len(data)):
                self.source.write_bytes(data)
                with self.assertRaises(ValueError):
                    decode(self.source, block_bytes=8192)
                self.assertFalse(self.source.with_suffix(".csv").exists())
                self.assertFalse(self.source.with_suffix(".summary.json").exists())

    def test_refuses_existing_outputs_and_input_overwrite(self):
        original = block(frame(), 8192)
        self.source.write_bytes(original)
        decode(self.source)
        with self.assertRaises(ValueError):
            decode(self.source)
        decode(self.source, force=True)
        with self.assertRaises(ValueError):
            decode(self.source, self.source, force=True)
        self.assertEqual(self.source.read_bytes(), original)

    def test_full_and_partial_blocks_preserve_frame_order(self):
        first = b"".join(frame(1000 + i * 4444, i) for i in range(68))
        self.source.write_bytes(block(first, 8192) + block(frame(400000, 68), 8192))
        summary = decode(self.source)
        self.assertEqual(summary["frames"], 69)
        self.assertEqual(summary["last_sequence"], 68)
        self.assertEqual(summary["missing_frame_sequence_numbers"], 0)


if __name__ == "__main__":
    unittest.main()
