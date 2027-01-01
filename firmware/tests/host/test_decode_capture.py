#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Exercise RDC1 decoding and the timing tools' numeric controls."""
from contextlib import redirect_stderr
from io import StringIO
from pathlib import Path
import struct
import sys
from tempfile import TemporaryDirectory
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'tools' / 'm0sim'))
import check_budget
import check_decode
import m0sim


class ReaderCapture(unittest.TestCase):
    # A one-byte job and a two-byte result, both padded to 4 bytes.
    valid = (struct.pack('<4s9I', b'RDC1', 10, 1, 3, 4, 0, 0, 1, 2, 0) + b'\x26\0\0\0' +
             struct.pack('<8I', 16, 4000, 750, 30, 1, 2, 800, 0) +
             struct.pack('<2IiI', 17, 18, -1, 2) + b'\x04\0\0\0')

    def setUp(self):
        directory = TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.path = Path(directory.name) / 'rd_test_r10.cap'

    def test_capture_boundaries(self):
        self.path.write_bytes(self.valid)
        cap = check_decode.Cap(self.path)
        self.assertEqual((cap.name, cap.ratio, cap.tx, cap.words, cap.host_st, cap.host_rx),
                         ('test', 10, b'\x26', (17, 18), -1, b'\x04\0'))
        for length in range(len(self.valid)):
            with self.subTest(length=length), self.assertRaises(m0sim.SimError):
                self.path.write_bytes(self.valid[:length])
                check_decode.Cap(self.path)
        self.path.write_bytes(self.valid + b'\0')
        with self.assertRaisesRegex(m0sim.SimError, 'trailing'):
            check_decode.Cap(self.path)
        self.path.write_bytes(bytes(check_decode.RD_CAP_BYTES_MAX + 1))
        with self.assertRaisesRegex(m0sim.SimError, 'replay buffers'):
            check_decode.Cap(self.path)

    def test_invalid_lengths_and_fields(self):
        for offset, value, reason in [(8, 257, 'byte field'), (28, 257, 'replay buffers'),
                                      (32, 1025, 'replay buffers'), (64, 17, 'engine count'),
                                      (64, 0xffffffff, 'engine count'), (72, 2, 'overflow'),
                                      (88, 3, 'host result')]:
            data = bytearray(self.valid)
            struct.pack_into('<I', data, offset, value)
            with self.subTest(offset=offset, value=value), self.assertRaisesRegex(m0sim.SimError, reason):
                self.path.write_bytes(data)
                check_decode.Cap(self.path)

    def test_isr_period(self):
        self.assertEqual(m0sim.isr_period_clk(1000, 135.6), 135600)
        for us in (-1, 0.0001, float('inf'), float('nan')):
            with self.subTest(us=us), self.assertRaises(m0sim.SimError):
                m0sim.isr_period_clk(us, 339)

    def test_invalid_overrides(self):
        for main, args, flag, val in [
            (check_budget.main, ['check_budget'], '--gap-us', 'nan'),
            (check_budget.main, ['check_budget'], '--gap-us', '1e308'),
            (check_budget.main, ['check_budget'], '--chunk-ms', '-1'),
            (check_budget.main, ['check_budget'], '--rssi', '4096'),
            (check_decode.main, ['app', '--caps', 'caps'], '--limit-us', 'nan'),
            (check_decode.main, ['app', '--caps', 'caps'], '--limit-us', 'inf'),
        ]:
            with self.subTest(flag=flag, value=val), redirect_stderr(StringIO()) as log:
                with self.assertRaises(SystemExit) as err:
                    main(args + [flag, val])
                self.assertEqual(err.exception.code, 2)
                self.assertIn('error: ' + flag, log.getvalue())


if __name__ == '__main__':
    unittest.main()
