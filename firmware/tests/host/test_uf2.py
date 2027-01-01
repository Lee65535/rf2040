#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Exercise UF2 checks independently of the ARM toolchain."""
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
from check_uf2 import verify
import uf2conv


class TestImage(unittest.TestCase):
    def setUp(self):
        uf2conv.appstartaddr = 0x10000000
        uf2conv.familyid = 0xE48BFF56
        self.binary = bytes(range(256)) + b"another page"
        self.image = uf2conv.convert_to_uf2(self.binary)

    def test_converter(self):
        verify(self.image, self.binary)
        verify(uf2conv.convert_to_uf2(self.binary[:256]), self.binary[:256])

    def test_reject_modified_blocks(self):
        for offset in (0, 4, 8, 12, 16, 20, 24, 28, 32, 287, 288, 507, 508):
            with self.subTest(offset=offset):
                changed = bytearray(self.image)
                changed[512 + offset] ^= 1
                with self.assertRaises(ValueError):
                    verify(changed, self.binary)

    def test_whole_blocks(self):
        a, b = self.image[:512], self.image[512:]
        for image in (a, a + a, b + a, a + b + b, self.image[:-1]):
            with self.assertRaises(ValueError):
                verify(image, self.binary)

    def test_mismatched_build(self):
        with self.assertRaisesRegex(ValueError, "differs from the ELF"):
            verify(self.image, self.binary[:-1] + b"?")
        for binary in (b"", bytes(0x1C0001)):
            with self.assertRaisesRegex(ValueError, "persistent storage"):
                verify(b"", binary)


if __name__ == "__main__":
    unittest.main()
