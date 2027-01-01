#!/usr/bin/env python3
"""Check trained forward RX on a native answerer joined to our 450 bps TX."""
from pathlib import Path
import subprocess
import unittest

import numpy as np
from scipy import interpolate, signal

from hst_forward_training import decode, read_window

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / "reference-data/hst-training"


class ForwardTrainingTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        pcm, cls.fs = read_window(DATA / "native-answer-forward.wav", 0, 1.8)
        cls.pcm = np.array(pcm)

    def check_stream(self, audio, no_training=False):
        args = [str(ROOT / "hst_forward_rx_test")]
        if no_training:
            args.append("--no-training")
        pcm = np.rint(audio).clip(-32768, 32767).astype("<i2")
        run = subprocess.run(args, input=pcm.tobytes(), capture_output=True, timeout=10)
        self.assertEqual(run.returncode, 0, run.stdout.decode() + run.stderr.decode())

    def check_frame(self, audio):
        self.check_stream(audio)
        result = decode(audio, self.fs)
        self.assertIsNotNone(result)
        self.assertEqual(result.training_errors, 0)
        self.assertLess(result.training_rms, 0.12)
        self.assertEqual(result.trellis_errors, 0)
        self.assertEqual(result.frames, (bytes.fromhex("0500083973"),))
        return result

    def test_native(self):
        # A shifted acquisition window must not change the acquired frame.
        result = self.check_frame(self.pcm[583:])
        self.assertAlmostEqual(result.start_seconds + 583/self.fs, 0.124, delta=0.001)

    def test_fixed_clock_and_carrier_offsets(self):
        # Bandlimited interpolation for clock error; analytic mixing adds
        # CFO without also moving the negative-frequency image onto the band.
        t = np.arange(len(self.pcm))
        dense = signal.resample_poly(signal.hilbert(self.pcm), 8, 1, window=("kaiser", 8.0))
        interp = interpolate.CubicSpline(np.arange(len(dense))/8, dense)
        for ppm, hz in ((200, 4), (-200, -4)):
            with self.subTest(ppm=ppm, hz=hz):
                skew = 1 + ppm/1e6
                x = (interp(t/skew) * np.exp(2j*np.pi*hz*t/self.fs)).real
                result = self.check_frame(x)
                self.assertAlmostEqual(result.clock_ppm, ppm, delta=8)
                self.assertAlmostEqual(result.carrier_hz, 1800/skew + hz, delta=0.03)

    def test_arq(self):
        for arm in ("--arq", "--back-arq"):
            with self.subTest(arm=arm):
                subprocess.run([str(ROOT / "hst_forward_rx_test"), arm], check=True, timeout=10)

    def test_no_training(self):
        silence = np.zeros_like(self.pcm)
        self.check_stream(silence, no_training=True)
        self.assertIsNone(decode(silence, self.fs))
        other = self.pcm.copy()
        other[:int(1.42*self.fs)] = 0  # Keep data, remove the training.
        self.check_stream(other, no_training=True)
        self.assertIsNone(decode(other, self.fs))


if __name__ == "__main__":
    unittest.main()
