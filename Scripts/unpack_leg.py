#!/usr/bin/env python3
"""Extract 120-byte frames from the current recorder's padded .leg blocks.

Usage: python3 Scripts/unpack_leg.py input.leg output.Q6B
This preserves measurements and flags; it does not resample, fuse, or label data.
Old 40-byte recordings do not use this format and must not be passed here.
"""

import argparse
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from leg_header import HEADER_BYTES, parse_header

SECTOR_BYTES = 512
MAX_BLOCK_BYTES = 65536
FRAME_BYTES = 120


def unpack_blocks(data: bytes, block_bytes: int) -> bytes:
    """Extract the frames from data made of padded blocks of a known size."""
    if not data or len(data) % block_bytes:
        raise ValueError(f"Truncated .leg file: expected whole {block_bytes}-byte blocks")
    payload = bytearray()
    for offset in range(0, len(data), block_bytes):
        block = data[offset : offset + block_bytes]
        used = int.from_bytes(block[:2], "big")
        if not 2 <= used <= block_bytes or (used - 2) % FRAME_BYTES:
            raise ValueError(f"Invalid 120-byte-frame block at byte {offset}: used={used}")
        if any(block[used:]):
            raise ValueError(f"Nonzero padding at byte {offset}; check recorder format")
        payload.extend(block[2:used])
    return bytes(payload)


def detect_block_bytes(data: bytes) -> int:
    """Find the recorder's block size (its BUFFER_SIZE) from the file itself.

    Every sector-multiple size is tried against all block lengths and padding;
    exactly one must fit. This search is used for headerless recordings.
    """
    header = parse_header(data[:HEADER_BYTES])
    if header:
        return header[0]
    fits = []
    for candidate in range(SECTOR_BYTES, min(len(data), MAX_BLOCK_BYTES) + 1, SECTOR_BYTES):
        try:
            unpack_blocks(data, candidate)
        except ValueError:
            continue
        fits.append(candidate)
    if len(fits) != 1:
        found = f"several block sizes fit: {fits}" if fits else "no block size fits"
        raise ValueError(f"Not a current 120-byte-frame .leg file ({found})")
    return fits[0]


def unpack(data: bytes) -> bytes:
    header = parse_header(data[:HEADER_BYTES])
    if header:
        return unpack_blocks(data[HEADER_BYTES:], header[0])
    return unpack_blocks(data, detect_block_bytes(data))


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    try:
        payload = unpack(args.input.read_bytes())
        with args.output.open("xb") as output:
            output.write(payload)
    except (OSError, ValueError) as error:
        parser.exit(1, f"{error}\n")
    print(f"Extracted {len(payload) // FRAME_BYTES} frames into {args.output}")


if __name__ == "__main__":
    main()
