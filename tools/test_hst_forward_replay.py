#!/usr/bin/env python3
"""Check both channels before and after one uncompressed Courier reversal."""

from pathlib import Path
import unittest

from hst_backchannel_replay import decode as back, read_window
from hst_forward_replay import decode as forward

DATA = Path(__file__).resolve().parents[1] / "reference-data/hst-forward"


def audio(name):
    return read_window(DATA / (name + ".wav"), 0, 1)


class ForwardReplayTest(unittest.TestCase):
    def test_before_reversal(self):
        caller = audio("before-0")
        answer = audio("before-1")
        result = forward(*answer)
        self.assertEqual(result.trellis_errors, 0)
        self.assertEqual(result.frames, (bytes.fromhex("0500083973"), bytes.fromhex("0701c653")))
        self.assertEqual(back(*caller, 450).frames, (bytes.fromhex("060104e94f"),))
        self.assertFalse(forward(*caller).frames)
        self.assertFalse(back(*answer, 450).frames)

    def test_after_reversal(self):
        caller = audio("after-0")
        answer = audio("after-1")
        result = forward(*caller)
        headers = ("040b", "040c", "040d", "040e", "040f", "08100408", "0411")
        checksums = ("668b", "9ee5", "35b0", "0446", "4033", "d0d3", "5c34")
        tx = (DATA / "tx-0.bin").read_bytes()
        expected = tuple(bytes.fromhex(h) + tx[64*i:64*(i+1)] + bytes.fromhex(fcs)
                         for i, (h, fcs) in enumerate(zip(headers, checksums)))
        self.assertLess(result.rms, 0.1)
        self.assertEqual(result.trellis_errors, 0)
        self.assertEqual(result.frames, expected)
        self.assertEqual(back(*answer, 450).frames, (bytes.fromhex("08040f08") +
                         (DATA / "tx-1.bin").read_bytes() + bytes.fromhex("109c"),))
        self.assertFalse(forward(*answer).frames)
        self.assertFalse(back(*caller, 450).frames)


if __name__ == "__main__":
    unittest.main()
