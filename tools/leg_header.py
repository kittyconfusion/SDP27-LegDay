"""Nathan's NW file header. Multibyte header fields use big endian."""

import struct

HEADER_BYTES = 16


def parse_header(prefix):
    """Return (block bytes, nominal Hz), or None for a headerless recording."""
    if prefix[:2] != b"NW":
        return None
    if len(prefix) < HEADER_BYTES:
        raise ValueError("Truncated NW file header")
    block_bytes, rate = struct.unpack_from(">HH", prefix, 2)
    if block_bytes < 122 or not rate:
        raise ValueError(f"Invalid NW header: block size {block_bytes}, sample rate {rate}")
    if any(prefix[6:HEADER_BYTES]):
        raise ValueError("Unsupported NW header with nonzero reserved fields")
    return block_bytes, rate
