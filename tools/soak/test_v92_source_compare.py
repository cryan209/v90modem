#!/usr/bin/env python3
"""Regression tests for offline V.92 source-bit alignment."""
import random
import unittest

from v92_source_compare import compare, descramble


class SourceCompareTests(unittest.TestCase):
    def test_gpa_inverse(self):
        rng = random.Random(5)
        expected = [rng.randrange(2) for _ in range(1000)]
        reg = 0
        raw = bytearray()
        for value in expected:
            bit = value ^ ((reg >> 4) & 1) ^ ((reg >> 22) & 1)
            raw.append(bit | (254 if rng.randrange(2) else 0))
            reg = ((reg << 1) | bit) & 0x7fffff
        self.assertEqual(descramble(raw), bytes(48+b for b in expected))

    def test_alignment_and_error_count(self):
        rng = random.Random(42)
        source = bytes(48+rng.randrange(2) for _ in range(100000))
        rx = bytearray(source[62*18:62*1200])
        for pos in (5, 10003, 50312):
            rx[pos] ^= 1
        result = compare(source, bytes(rx), 62)
        self.assertEqual(result['status'], 'aligned')
        self.assertEqual(result['offset'], 1116)
        self.assertEqual(result['incorrect_bits'], 3)
        self.assertEqual(result['frames_with_errors'], 3)
        slipped = compare(source, bytes(rx[:30000]+rx[30001:]), 62)
        self.assertTrue(slipped['status'].startswith('multiple offsets'))

    def test_repetitive_input_cannot_establish_alignment(self):
        result = compare(b'01111110'*10000, b'01111110'*5000, 62)
        self.assertTrue(result['status'].startswith('insufficient'))


if __name__ == '__main__':
    unittest.main()
