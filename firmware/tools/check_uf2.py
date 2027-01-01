#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Check the project's RP2040 UF2 blocks against a fresh extraction from the tested ELF."""
import argparse
import os
from pathlib import Path
import struct
import subprocess
import sys
import tempfile


def verify(image, binary):
    count = (len(binary) + 255) // 256
    if not count or count * 256 > 0x1C0000:
        raise ValueError("empty program or payload extends into persistent storage")
    if len(image) != count * 512:
        raise ValueError(f"expected {count} blocks of 512 bytes, got {len(image)} bytes")
    for i in range(count):
        block = image[i * 512:(i + 1) * 512]
        offset = i * 256
        # The local converter writes contiguous 256-byte pages, in order,
        # with only the family-ID flag, no skipped pages or extension tags.
        header = struct.unpack_from("<8I", block)
        if header != (0x0A324655, 0x9E5D5157, 0x2000, 0x10000000 + offset,
                      256, i, count, 0xE48BFF56):
            raise ValueError(f"block {i} has an invalid RP2040 header or target address")
        if block[32:288] != binary[offset:offset + 256].ljust(256, b"\0"):
            raise ValueError(f"block {i} differs from the ELF at flash offset {offset:#x}")
        if any(block[288:508]) or struct.unpack_from("<I", block, 508)[0] != 0x0AB16F30:
            raise ValueError(f"block {i} has unexpected padding or end magic")


def publish(destination, image, mode):
    # Keep a previously checked file intact if a build or the copy fails.
    if destination.suffix.lower() != ".uf2":
        raise ValueError("the output must be a .uf2 file")
    with tempfile.TemporaryDirectory(dir=destination.parent) as staging:
        path = Path(staging) / "image.uf2"
        path.write_bytes(image)
        path.chmod(mode & 0o666)
        path.replace(destination)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("elf", type=Path)
    parser.add_argument("uf2", type=Path)
    parser.add_argument("--publish", type=Path, help="atomically copy the verified bytes to this path")
    args = parser.parse_args()
    try:
        with tempfile.TemporaryDirectory() as work:
            raw = Path(work) / "program.bin"
            subprocess.run([os.environ.get("ARM_OBJCOPY", "arm-none-eabi-objcopy"),
                            "-O", "binary", args.elf, raw], check=True)
            image = args.uf2.read_bytes()
            verify(image, raw.read_bytes())
        if args.publish:
            publish(args.publish, image, args.uf2.stat().st_mode)
    except (ValueError, OSError, subprocess.CalledProcessError) as exc:
        sys.exit(f"check_uf2: FAIL {args.uf2}: {exc}")
    print(f"check_uf2: PASS {args.uf2} ({len(image) // 512} blocks match {args.elf})")


if __name__ == "__main__":
    main()
