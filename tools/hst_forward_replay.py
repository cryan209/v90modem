#!/usr/bin/env python3
"""Recover 14400-bit/s HST forward-channel frames from steady Courier audio.

Requires numpy and scipy (requirements-tools.txt). This offline receiver works
on windows wholly inside the forward channel; it is not a training detector or
a timing/carrier tracker. See docs/hst_implementation.md.
"""

import argparse
from dataclasses import dataclass
from pathlib import Path
import re
import wave

import numpy as np
from numpy.lib.stride_tricks import sliding_window_view
from scipy import optimize, signal
from scipy.spatial import cKDTree

from hst_backchannel_replay import hdlc_frames, read_window

MAP = Path(__file__).resolve().parents[1] / "spandsp-master/src/v17_v32bis_tx_constellation_maps.h"
# V.32bis §5, matches v17tx.c and the Courier DSP coding in courier-emu docs/hst.md.
CONV = ((0, 2, 3, 1), (4, 7, 5, 6), (1, 3, 2, 0), (7, 4, 6, 5),
        (2, 0, 1, 3), (6, 5, 7, 4), (3, 1, 0, 2), (5, 6, 4, 7))
WORD_BITS = tuple(f"{v:06b}"[::-1] for v in range(64))


@dataclass(frozen=True)
class Replay:
    symbols: int
    rms: float                 # In units of the constellation lattice.
    trellis_errors: int        # Hard-sliced labels; not corrected by a Viterbi decoder.
    flags: int
    frames: tuple[bytes, ...]  # Includes FCS octets.


def constellation():
    """Use the vendored V.32bis 14400 mapping, in index order."""
    table = MAP.read_text().split("v17_v32bis_14400_constellation", 1)[1].split("};", 1)[0]
    number = r"\s*([-\d.]+)f"
    pairs = re.findall(rf"FP_CONSTELLATION_SCALE\({number}\), FP_CONSTELLATION_SCALE\({number}\)", table)
    if len(pairs) != 128:
        raise ValueError("expected 128 points in the vendored V.32bis map")
    return np.array([complex(float(i), float(q)) for i, q in pairs])


def hard_decode(labels):
    diff = (labels >> 1) & 3
    redo = (diff[1:] - diff[:-1]) & 3  # Phase rotation cancels in the difference.
    words = ((labels[1:] >> 3) << 2) | redo
    bits = "".join(WORD_BITS[w] for w in words)
    # GPC, 1 + x^-18 + x^-23, independent of which modem owns the channel.
    return "".join(str(int(a) ^ int(b) ^ int(c))
                   for a, b, c in zip(bits[23:], bits[5:], bits))


def trellis_errors(labels):
    # Account for unknown initial state, without assuming a known data prefix.
    costs = [0] * 8
    for label in labels:
        diff, parity = (label >> 1) & 3, label & 1
        after = [0] * 8
        for s, cost in enumerate(costs):
            # For fixed diff each column permutes the eight states.
            n = CONV[s][diff]
            after[n] = cost + int((n >> 2) != parity)
        costs = after
    return min(costs)


def cma(basis, seed):
    """Blind constant-modulus equalizer on a truncated, whitened tap basis."""
    count, rank = basis.shape
    h = basis.conj().T

    def loss(k):
        z = basis @ (k[:rank] + 1j*k[rank:])
        p = abs(z)**2
        power = p.mean()
        ratio = np.mean(p*p) / power**2
        grad = (4/count) * (h @ (z * (p/power**2 - ratio/power)))
        return ratio, np.r_[grad.real, grad.imag]

    v = h @ seed / count
    v /= np.linalg.norm(v)
    result = optimize.minimize(loss, np.r_[v.real, v.imag], method="L-BFGS-B",
                               jac=True, options={"maxiter": 100})
    return basis @ (result.x[:rank] + 1j*result.x[rank:])


def slicer_fit(baseband, points, phase):
    # Two samples per symbol; use eleven symbols of tap context. Discard the
    # WAV/filter edge (50 symbols per side) before fitting or grading.
    taps = sliding_window_view(baseband[phase::2], 21)[::2][50:-50].copy()
    u, singular, _ = np.linalg.svd(taps, full_matrices=False)
    basis = u[:, singular > singular[0]*0.012] * np.sqrt(len(taps))
    projection = basis.conj().T / len(taps)
    tree = cKDTree(np.c_[points.real, points.imag])

    def slice_points(z):
        return tree.query(np.c_[z.real, z.imag])

    for delay in (10, 11):
        z = cma(basis, taps[:, delay])
        z *= np.sqrt(np.mean(abs(points)**2) / np.mean(abs(z)**2))
        # Rotation is arbitrary after CMA. The 4th moment gives an initial
        # angle; search around it for finite-window bias before hard slicing.
        angle = -np.angle(np.mean(z**4))/4
        best = None
        for offset in np.linspace(-0.16, 0.16, 17):
            for gain in (0.94, 0.97, 1.0, 1.03, 1.06):
                dist, labels = slice_points(z * (gain*np.exp(1j*(angle+offset))))
                error = np.mean(dist**2)
                if best is None or error < best[0]:
                    best = error, labels
        labels = best[1]
        for _ in range(8):
            fitted = basis @ (projection @ points[labels])
            _, sliced = slice_points(fitted)
            if np.array_equal(labels, sliced):
                break
            labels = sliced
        yield fitted


def decode(samples, fs):
    samples = np.asarray(samples, dtype=float)
    empty = Replay(0, float("inf"), 0, 0, ())
    if len(samples) < fs//8 or not np.any(samples - samples[0]):
        return empty
    # Replay only: normalize 8 kHz input to four samples/symbol. The modem's
    # RTP path is not involved. Use the analytic signal before mixing down.
    if fs == 8000:
        samples = signal.resample_poly(samples, 6, 5)
        fs = 9600
    if fs != 9600:
        raise ValueError("expected 8000 or 9600 Hz samples")
    z = signal.hilbert(samples) * np.exp(-2j*np.pi*1800*np.arange(len(samples))/fs)
    baseband = signal.sosfiltfilt(signal.butter(7, 1550, fs=fs, output="sos"), z)
    points = constellation()
    tree = cKDTree(np.c_[points.real, points.imag])
    best = empty
    best_score = (0, -float("inf"), 0, -float("inf"))
    for phase in range(2):
        for fitted in slicer_fit(baseband, points, phase):
            for oriented in (fitted, fitted.conj()):
                dist, labels = tree.query(np.c_[oriented.real, oriented.imag])
                rms = float(np.sqrt(np.mean(dist**2)))
                errors = trellis_errors(labels)
                flags, frames = hdlc_frames(hard_decode(labels))
                score = (len(frames), -errors/len(labels), flags, -rms)
                if score > best_score:
                    best_score = score
                    best = Replay(len(labels), rms, errors, flags, frames)
    return best


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("wav")
    p.add_argument("--start", type=float, default=0, help="start time in seconds")
    p.add_argument("--duration", type=float, default=1, help="window in seconds")
    args = p.parse_args()
    try:
        samples, fs = read_window(args.wav, args.start, args.duration)
        result = decode(samples, fs)
    except (OSError, ValueError, EOFError, wave.Error) as exc:
        p.error(str(exc))
    print(f"14400 bps: symbols={result.symbols}, rms={result.rms:.3f}, "
          f"trellis errors={result.trellis_errors}, flags={result.flags}, "
          f"FCS-valid frames={len(result.frames)}")
    for frame in result.frames:
        print(f"{frame[:-2].hex(' ')}  fcs={frame[-2:].hex()}")
    return 0 if result.frames else 1


if __name__ == "__main__":
    raise SystemExit(main())
