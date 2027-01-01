#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Exercise the SNF1 loader before the DMA replay and its timestamp searches."""
from pathlib import Path
import struct
import sys
from tempfile import TemporaryDirectory
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'tools' / 'm0sim'))
from check_sniff import SimError, load_capture


class SniffCapture(unittest.TestCase):
    def test_meter_and_frame_bounds(self):
        header = struct.pack('<4sIIII', b'SNF1', 10, 2, 1, 1)
        first = struct.pack('<QI', 10, 0x80000000)
        second = struct.pack('<QI', 22, 3)
        pause = struct.pack('<QI', 35, 7)
        frame = struct.pack('<QBBHB', 35, 0, 0, 7, 0x26)
        good = header + first + second + pause + frame
        with TemporaryDirectory() as directory:
            path = Path(directory) / 'capture.bin'
            path.write_bytes(good)
            self.assertEqual(load_capture(path), (10, [(10, 0x80000000), (22, 3)],
                                                  [(35, 7)], [(35, 0, 0, 7, b'\x26')]))
            for blob in (b'SNF1', good[:30], good[:-1], good + b'x',
                         header + second + first + pause + frame,
                         struct.pack('<4sIIII', b'SNF1', 10, 2, 0, 1) + first + second + frame):
                with self.subTest(blob=blob), self.assertRaises(SimError):
                    path.write_bytes(blob)
                    load_capture(path)


if __name__ == '__main__':
    unittest.main()
