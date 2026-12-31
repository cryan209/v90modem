#!/usr/bin/env python3
"""Independent Courier firmware audio, not a loopback of our decoder."""

from pathlib import Path
import unittest

from hst_backchannel_replay import checked_frame, decode, read_window

DATA = Path(__file__).resolve().parents[1] / "reference-data/hst-backchannel"


class BackchannelReplayTest(unittest.TestCase):
    def test_courier_answerer_after_reversal(self):
        samples, fs = read_window(DATA / "answer-9600.wav", 0, 1)
        self.assertEqual(decode(samples, fs, 450).frames, (
            bytes.fromhex("04 01 ff 0d b3"),
            bytes.fromhex("08 02 07 08 fe fd fc fb fa f9 f8 f7 ed 13"),
        ))
        self.assertFalse(decode(samples, fs, 300).frames)

    def test_courier_caller_after_pcmu(self):
        samples, fs = read_window(DATA / "caller-pcmu-8000.wav", 0, 1)
        self.assertEqual(decode(samples, fs, 450).frames, tuple(map(bytes.fromhex, (
            "050b089197", "050e0829e9", "05110870ff",
            "051408c881", "05160878b2", "051908b031",
        ))))
        # Differential decisions must not depend on the carrier's polarity.
        self.assertEqual(decode([-x for x in samples], fs, 450), decode(samples, fs, 450))
        self.assertFalse(decode([0] * len(samples), fs, 450).frames)

    def test_fcs_and_stuffing(self):
        # LSB first, including the stuffed zero in ff.
        raw = "00100000" "10000000" "111110111" "10110000" "11001101"
        self.assertEqual(checked_frame(raw), bytes.fromhex("04 01 ff 0d b3"))
        self.assertIsNone(checked_frame("1" + raw[1:]))  # Bad FCS.
        self.assertIsNone(checked_frame(raw[:21] + "1" + raw[22:]))  # Six ones.


if __name__ == "__main__":
    unittest.main()
