#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Post-build guard for BEH-CLK-5 / test-plan T1.6.

Scans the 256-byte boot2 at the start of a flat RP2040 image for the
SSI BAUDR write (Thumb `movs rT, #imm` ... `str rT, [rN, #0x14]`) and fails
unless the immediate equals the expected QSPI clock divider (CMake passes
RF2040_FLASH_SPI_CLKDIV: 4 at clock ratio 25, 2 at ratio 10; see
docs/clk-ratio-design.md). Catches a build that silently falls back to the
stock boot2 (divider 2 -> clk_sys / 2 SCK, 169.5 MHz at ratio 25). At ratio
10 the expected divider equals the stock one, so a fallback cannot be told
apart there; it is harmless (67.8 MHz SCK). With --sys-per-fc N the tool
also asserts 13.56 MHz x N / divider <= 133 MHz (the flash rating).

usage: check_boot2.py <image.bin> --expect <clkdiv> [--sys-per-fc <N>]
       check_boot2.py <image.bin> <clkdiv>          (legacy form)
"""
import struct
import sys

SSI_BAUDR_OFFSET = 0x14


def baudr_writes(boot2: bytes):
    hw = struct.unpack("<%dH" % (len(boot2) // 2), boot2)
    last_movs = {}   # reg -> (index, imm)
    found = []
    for i, h in enumerate(hw):
        if (h >> 11) == 0b00100:                     # MOVS Rd, #imm8
            last_movs[(h >> 8) & 7] = (i, h & 0xFF)
        elif (h >> 11) == 0b01100:                   # STR Rt, [Rn, #imm5*4]
            rt, imm5 = h & 7, (h >> 6) & 0x1F
            if imm5 * 4 == SSI_BAUDR_OFFSET and rt in last_movs:
                j, imm = last_movs[rt]
                if i - j <= 4:
                    found.append((i * 2, imm))
    return found


FC_KHZ = 13560
FLASH_MAX_KHZ = 133000


def parse_args(argv):
    path, expected, ratio = None, None, None
    i = 0
    while i < len(argv):
        a = argv[i]
        if a in ("--expect", "--sys-per-fc"):
            if i + 1 >= len(argv):
                sys.exit(__doc__)
            v = int(argv[i + 1], 0)
            if a == "--expect":
                expected = v
            else:
                ratio = v
            i += 2
            continue
        if a.startswith("-"):
            sys.exit(__doc__)
        if path is None:
            path = a
        elif expected is None:
            expected = int(a, 0)        # legacy positional divider
        else:
            sys.exit(__doc__)
        i += 1
    if path is None or expected is None or expected <= 0:
        sys.exit(__doc__)
    return path, expected, ratio


def main():
    path, expected, ratio = parse_args(sys.argv[1:])
    sck = ""
    if ratio is not None:
        sys_khz = FC_KHZ * ratio
        sck_khz = sys_khz / expected
        if sck_khz > FLASH_MAX_KHZ:
            sys.exit("check_boot2: divider %d at clk_sys %.1f MHz gives QSPI SCK %.2f MHz "
                     "> 133 MHz (BEH-CLK-5)" % (expected, sys_khz / 1000.0, sck_khz / 1000.0))
        sck = ", SCK %.2f MHz at clk_sys 13.56 MHz x %d" % (sck_khz / 1000.0, ratio)
    with open(path, "rb") as f:
        boot2 = f.read(256)
    writes = baudr_writes(boot2)
    if not writes:
        sys.exit("check_boot2: no SSI BAUDR write found in boot2 of %s" % path)
    bad = [w for w in writes if w[1] != expected]
    if bad:
        sys.exit("check_boot2: boot2 sets SSI BAUDR=%d at offset 0x%x, expected %d "
                 "(BEH-CLK-5: QSPI SCK must stay <= 133 MHz)"
                 % (bad[0][1], bad[0][0], expected))
    print("check_boot2: boot2 SSI BAUDR=%d (offset 0x%x%s) OK" % (expected, writes[0][0], sck))


if __name__ == "__main__":
    main()
