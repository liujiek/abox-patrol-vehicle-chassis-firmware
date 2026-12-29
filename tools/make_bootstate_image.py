#!/usr/bin/env python3
"""Create deterministic A/B BootState pages for a field-test baseline."""
from __future__ import annotations

import argparse
import struct
import zlib
from pathlib import Path


MAGIC = 0x42535632
VERSION = 3
CONFIRMED = 4
PAGE_SIZE = 0x800
FORMAT = '<IHHIIBBBBII32sII32sIBB2sI'


def crc(data: bytes) -> int:
    return zlib.crc32(data) & 0xFFFFFFFF


def make_record(app: Path, version: str) -> bytes:
    payload = app.read_bytes()
    image_crc = crc(payload)
    if not version or len(version) > 31 or '\0' in version:
        raise ValueError("BootState requires a complete version of 1 to 31 ASCII bytes")
    version_bytes = version.encode('ascii').ljust(32, b'\0')
    record = struct.pack(
        FORMAT, MAGIC, VERSION, struct.calcsize(FORMAT), 1, CONFIRMED,
        0, 0, 0, 0, len(payload), image_crc, version_bytes,
        len(payload), image_crc, version_bytes, 0, 0, 0, b'\0\0', 0,
    )
    record = record[:-4] + struct.pack('<I', crc(record[:-4]))
    return record


def make_pages(app: Path, version: str) -> tuple[bytes, bytes]:
    """Page A holds the confirmed baseline. Page B starts erased."""
    return make_record(app, version).ljust(PAGE_SIZE, b'\xFF'), b'\xFF' * PAGE_SIZE


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument('--app', required=True, type=Path)
    parser.add_argument('--version', required=True)
    parser.add_argument('--state-a', required=True, type=Path)
    parser.add_argument('--state-b', required=True, type=Path)
    args = parser.parse_args()
    page_a, page_b = make_pages(args.app, args.version)
    args.state_a.parent.mkdir(parents=True, exist_ok=True)
    args.state_b.parent.mkdir(parents=True, exist_ok=True)
    args.state_a.write_bytes(page_a)
    args.state_b.write_bytes(page_b)
    print(f'BootState A: {args.state_a} size={len(page_a)} crc={crc(page_a[:struct.calcsize(FORMAT)-4]):08X}')
    print(f'BootState B: {args.state_b} size={PAGE_SIZE} erased=1')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
