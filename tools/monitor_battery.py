#!/usr/bin/env python3
"""Passive Unix USB serial reader; defaults to battery-only output. No pyserial needed."""

import argparse
import glob
import os
import re
import select
import sys
import termios
import tty

ANSI = re.compile(r"\x1b\[[0-?]*[ -/]*[@-~]")
BATTERY = re.compile(
    r"Battery D2/GPIO5: ~(\d+)%, (\d+) mV filtered "
    r"\(instant (\d+) mV; pre-K (\d+) mV;"
)


def display_line(raw, show_all=False):
    line = ANSI.sub("", raw.decode(errors="replace")).strip()
    match = BATTERY.search(line)
    if match:
        percent, filtered, instant, pre_k = match.groups()
        return f"Battery ~{percent}% | pre-K {pre_k} mV | corrected {instant} mV | filtered {filtered} mV"
    if show_all or "Battery D2/GPIO5:" in line or "LOW BATTERY" in line:
        return line
    return None


def emit(line):
    # Explicit carriage return avoids screen-style stair-stepping on LF-only firmware logs.
    sys.stdout.write("\r" + line + "\r\n")
    sys.stdout.flush()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", nargs="?", help="e.g. /dev/cu.usbmodem214101; auto-detects a single Nano port")
    parser.add_argument("--all", action="store_true", help="Show other diagnostics too; disables battery-only filtering")
    args = parser.parse_args()
    ports = [args.port] if args.port else glob.glob("/dev/cu.usbmodem*")
    if len(ports) != 1:
        parser.error("Specify a serial port explicitly; no unique /dev/cu.usbmodem* port found")
    fd = None
    original = None
    try:
        # No serial writes, reset ioctls, or bootloader handshake.
        fd = os.open(ports[0], os.O_RDONLY | os.O_NOCTTY | os.O_NONBLOCK)
        original = termios.tcgetattr(fd)
        tty.setraw(fd, when=termios.TCSANOW)
        attrs = termios.tcgetattr(fd)
        attrs[2] = (attrs[2] | termios.CLOCAL) & ~termios.HUPCL
        attrs[4] = attrs[5] = termios.B115200
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
        emit(f"Reading {ports[0]} — Ctrl+C to exit. Close other serial monitors first.")
        if not args.all:
            emit("Battery-only view: other diagnostics are hidden. A completed battery batch takes about five seconds.")
        pending = b""
        while True:
            if not select.select([fd], [], [], 0.25)[0]:
                continue
            chunk = os.read(fd, 16384)
            if not chunk:
                raise OSError("USB serial device disconnected")
            pending += chunk
            while b"\n" in pending:
                raw, pending = pending.split(b"\n", 1)
                line = display_line(raw, args.all)
                if line:
                    emit(line)
            # Bound memory even if serial bytes contain no newlines.
            pending = pending[-16384:]
    except KeyboardInterrupt:
        emit("Reader closed.")
    except (OSError, termios.error) as error:
        emit(f"Serial connection ended: {error}. Close screen/other readers before retrying.")
        return 1
    finally:
        if fd is not None:
            if original is not None:
                try:
                    termios.tcsetattr(fd, termios.TCSANOW, original)
                except (OSError, termios.error):
                    pass
            os.close(fd)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
