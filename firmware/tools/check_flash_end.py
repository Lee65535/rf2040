#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""check_flash_end.py - flash layout gate (docs/m3-design.md §12.3, §4.1; M3-S1b).

usage: check_flash_end.py <elf> [--end OFFSET]

The image's flash end (the highest load address + file size of any PT_LOAD segment whose load address is
in XIP flash, i.e. code, .rodata and the .data initialisers) must lie below the store area that starts at
flash offset --end (default 0x1C0000 = RF_FLASH_SLOTS_OFF, rf_flash_log.h: slots, logs, settings and the
FAT volume live above it). Exit status 1 when the code reaches the store, 2 on a setup error.
"""
import struct
import sys

XIP = 0x10000000


def main(argv):
    elf, end_off, i = None, 0x1C0000, 1
    while i < len(argv):
        if argv[i] == '--end':
            i += 1
            end_off = int(argv[i], 0)
        elif elf is None:
            elf = argv[i]
        else:
            sys.exit(__doc__)
        i += 1
    if elf is None:
        sys.exit(__doc__)
    d = open(elf, 'rb').read()
    if d[:4] != b'\x7fELF' or d[4] != 1 or d[5] != 1:
        print('check_flash_end: %s: not a 32-bit little-endian ELF' % elf, file=sys.stderr)
        return 2
    phoff, = struct.unpack_from('<I', d, 0x1C)
    phentsize, phnum = struct.unpack_from('<HH', d, 0x2A)
    top = None
    for k in range(phnum):
        typ, off, vaddr, paddr, filesz, memsz, flags, align = struct.unpack_from('<IIIIIIII', d,
                                                                                 phoff + k * phentsize)
        if typ == 1 and filesz and XIP <= paddr < XIP + 0x1000000:
            e = paddr + filesz
            top = e if top is None or e > top else top
    if top is None:
        print('check_flash_end: no flash segment in %s' % elf, file=sys.stderr)
        return 2
    used = top - XIP
    ok = used < end_off
    print('check_flash_end: %s: flash image ends at offset 0x%06x (%d B), store starts at 0x%06x: %s '
          '(%d B free)' % (elf, used, used, end_off, 'OK' if ok else 'FAILED', end_off - used))
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main(sys.argv))
