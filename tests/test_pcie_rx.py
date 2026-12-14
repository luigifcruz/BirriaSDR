# SPDX-License-Identifier: MIT
# Copyright (c) 2026 m8n6
"""Check PCIe conversion against known signed values without either adapter."""

import struct
import subprocess
import sys
import unittest


READER = sys.argv.pop(1)
# Visit every 14-bit code in each lane and vary the pair order between blocks.
PAIRS = [(i % 16384 - 8192, (5 * i + 17) % 16384 - 8192) for i in range(65536)]
RAW = b"".join(struct.pack("<HH", q & 16383, i & 16383) for i, q in PAIRS)
EXPECTED = b"".join(struct.pack("=hh", i, q) for i, q in PAIRS)


def convert(data):
    return subprocess.run([READER], input=data, capture_output=True, timeout=5)


class Payloads(unittest.TestCase):
    def test_signed_order_and_wrap(self):
        data = RAW[8192:] + RAW[:8192]
        run = convert(RAW + data)
        self.assertEqual(run.returncode, 0, run.stderr)
        self.assertEqual(run.stdout, EXPECTED + EXPECTED[8192:] + EXPECTED[:8192])

    def test_invalid_slots_never_emit_a_partial_revolution(self):
        for index in (1, 3, len(RAW) - 3, len(RAW) - 1):
            for mask in (0x40, 0x80):
                bad = bytearray(RAW)
                bad[index] |= mask
                run = convert(RAW + bad)
                self.assertNotEqual(run.returncode, 0)
                self.assertEqual(run.stdout, EXPECTED)

    def test_reject_empty_and_short_input(self):
        for data in (b"", RAW[:-1], RAW[:8192], RAW + b"!"):
            run = convert(data)
            self.assertNotEqual(run.returncode, 0)
            self.assertEqual(run.stdout, EXPECTED if len(data) > len(RAW) else b"")


if __name__ == "__main__":
    unittest.main()
