import unittest

from unpack_leg import FRAME_BYTES, detect_block_bytes, unpack


class UnpackTests(unittest.TestCase):
    def block(self, payload, block_bytes=8192):
        used = len(payload) + 2
        return used.to_bytes(2, "big") + payload + bytes(block_bytes - used)

    def test_preserves_frames_across_block_boundaries_and_removes_padding(self):
        first = bytes(range(FRAME_BYTES)) * 68
        last = bytes(reversed(range(FRAME_BYTES)))
        self.assertEqual(unpack(self.block(first) + self.block(last)), first + last)

    def test_finds_the_block_size_from_the_file(self):
        frames = bytes(range(FRAME_BYTES)) * 102
        last = bytes(FRAME_BYTES)
        for block_bytes in (8192, 12288):
            data = self.block(frames[: 68 * FRAME_BYTES], block_bytes) + self.block(last, block_bytes)
            with self.subTest(block_bytes=block_bytes):
                self.assertEqual(detect_block_bytes(data), block_bytes)
        data = self.block(frames, 12288) + self.block(last, 12288)
        self.assertEqual(unpack(data), frames + last)

    def test_nw_extraction_uses_declared_block_size(self):
        header = b"NW" + (1000).to_bytes(2, "big") + (225).to_bytes(2, "big") + bytes(10)
        payload = bytes(range(120))
        self.assertEqual(unpack(header + self.block(payload, 1000)), payload)
        with self.assertRaises(ValueError):
            unpack(header[:8])
        with self.assertRaises(ValueError):
            unpack(header + self.block(payload, 1000)[:-1])

    def test_rejects_truncation_misalignment_and_wrong_padding(self):
        for data in [bytes(1), self.block(bytes(40)), self.block(bytes(120))[:-1] + b"x"]:
            with self.subTest(length=len(data)), self.assertRaises(ValueError):
                unpack(data)


if __name__ == "__main__":
    unittest.main()
