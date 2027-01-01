#!/usr/bin/env python3
"""Training-directed replay of the SUP0305 14400 bps HST forward channel.

Give it a window including the forward training, followed by data. Unlike
hst_forward_replay, this fits timing, carrier and equalization on training
only. It is a capture receiver, not a streaming datapump.
"""
import argparse
from dataclasses import dataclass
import wave

import numpy as np
from scipy import interpolate, optimize, signal
from scipy.spatial import cKDTree

from hst_backchannel_replay import hdlc_frames, read_window
from hst_forward_replay import constellation, hard_decode, trellis_errors

BAUD = 2400
WORK_RATE = 4 * BAUD
TRAIN_SYMBOLS = 3096
RATE_PROBE_SYMBOLS = 24
TRAIN_POINTS = np.array([-6-2j, -2+6j, 2-6j, 6+2j])


@dataclass(frozen=True)
class Result:
    start_seconds: float
    clock_ppm: float
    carrier_hz: float
    lock_score: float
    training_rms: float      # Disjoint holdout, in constellation units.
    training_errors: int
    data_symbols: int
    data_rms: float
    trellis_errors: int
    flags: int
    frames: tuple[bytes, ...]  # Includes FCS octets.


def training_points():
    """Native 14400 training: scrambled marks map directly to four points."""
    reg = 0x1f7310
    labels = []
    for _ in range(TRAIN_SYMBOLS):
        word = (3 ^ reg ^ (reg >> 5)) & 3  # 1 + D^18 + D^23, LSB first
        reg = (reg >> 2) | (word << 21)
        labels.append(word)
    return TRAIN_POINTS[labels]


def coarse_start(z, target):
    """Find the beginning of known training, with unknown carrier phase."""
    skip = 16
    ref = target[skip:skip+160]
    best = (0., 0)
    for residue in range(4):
        samples = z[residue::4]
        corr = abs(signal.correlate(samples, ref, mode="valid"))
        power = signal.convolve(abs(samples)**2, np.ones(len(ref)), mode="valid")
        # Suppress near-silence, where roundoff can give a meaningless score.
        minimum = 0.01 * power.max()
        score = np.divide(corr, np.sqrt(np.maximum(power, 0)*np.vdot(ref, ref).real),
                          out=np.zeros_like(corr), where=power > max(minimum, 1e-9))
        idx = np.argmax(score)
        best = max(best, (float(score[idx]), int(4*(idx-skip)+residue)))
    return best


def decode(samples, fs):
    samples = np.asarray(samples, dtype=float)
    if fs not in (8000, WORK_RATE):
        raise ValueError("expected 8000 or 9600 Hz samples")
    if len(samples) < fs*(TRAIN_SYMBOLS + RATE_PROBE_SYMBOLS)/BAUD:
        return None
    if fs == 8000:
        samples = signal.resample_poly(samples, 6, 5)
    seconds = np.arange(len(samples))/WORK_RATE
    mixed = signal.hilbert(samples) * np.exp(-2j*np.pi*1800*seconds)
    z = signal.sosfiltfilt(signal.butter(7, 1550, fs=WORK_RATE, output="sos"), mixed)
    # Evaluate fractions on a denser bandlimited grid so a changing clock
    # estimate does not introduce symbol-dependent interpolation distortion.
    dense = signal.resample_poly(z, 4, 1, window=("kaiser", 8.0))
    sample_z = interpolate.CubicSpline(np.arange(len(dense))/4, dense, extrapolate=False)
    target = training_points()
    score, start = coarse_start(z, target)
    if score < 0.8 or start < 8 or start + (TRAIN_SYMBOLS + RATE_PROBE_SYMBOLS + 8)*4 >= len(z):
        return None

    # Refine symbol-clock and carrier slopes from short known blocks. Their
    # local correlations give fractional timing and phase independently of
    # the data. This experiment covers near-nominal clocks, not arbitrary CFO.
    anchors = np.arange(240, 1841, 200)
    shifts = np.linspace(-4, 4, 65)
    offsets, phases = [], []
    for center in anchors:
        indices = np.arange(center-80, center+80)
        observed = sample_z(start + 4*indices[:, None] + shifts)
        corr = target[indices].conj() @ observed
        power = np.sum(abs(observed)**2, axis=0)
        if not np.all(np.isfinite(power)) or np.any(power <= 0):
            return None
        best = np.argmax(abs(corr)**2/power)
        offsets.append(shifts[best])
        phases.append(np.angle(corr[best]))
    step_delta, offset = np.polyfit(anchors, offsets, 1)
    phase_step, phase = np.polyfit(anchors, np.unwrap(phases), 1)
    start += offset

    def taps(symbols, step, phase_step):
        # 21 half-symbol-spaced taps centered at the symbol under decision.
        # Use the same fixed correction for both validation and data.
        offsets = symbols[:, None] + np.arange(-10, 11)/2
        return sample_z(start + step*offsets) * np.exp(-1j*(phase + phase_step*offsets))

    fit = np.arange(32, 2048)
    target_fit = target[fit]

    def fit_taps(params):
        a = taps(fit, 4 + params[0]/2048, params[1]/2048)
        # The over-sampled input is bandlimited. Drop near-zero singular
        # values rather than amplify quantization noise on the data.
        eq = np.linalg.lstsq(a, target_fit, rcond=0.002)[0]
        return eq, np.mean(abs(a @ eq - target_fit)**2)

    # Refine both slopes by requiring a single equalizer to fit the full
    # training interval. Units are sample/phase drift over ~2048 symbols.
    seed = np.array([step_delta, phase_step])*2048
    result = optimize.minimize(lambda p: fit_taps(p)[1], seed, method="Nelder-Mead",
                               bounds=list(zip(seed-1, seed+1)),
                               options={"initial_simplex": seed + [[0, 0], [.1, 0], [0, .1]],
                                        "maxiter": 50, "xatol": 0.001})
    step_delta, phase_step = result.x/2048
    step = 4 + step_delta
    if start + (TRAIN_SYMBOLS + RATE_PROBE_SYMBOLS + 8)*step >= len(z):
        return None
    eq, _ = fit_taps(result.x)
    check = np.arange(2240, TRAIN_SYMBOLS-12)
    validated = taps(check, step, phase_step) @ eq
    d = abs(validated[:, None] - TRAIN_POINTS)
    sliced = TRAIN_POINTS[d.argmin(axis=1)]
    errors = int(np.count_nonzero(sliced != target[check]))
    train_rms = float(np.sqrt(np.mean(abs(validated - target[check])**2)))
    if train_rms >= 1 or errors > len(check)//100:
        return None

    end = int((len(z)-1-start)/step)-5
    # Start after the native rate-point probe. hard_decode self-synchronizes
    # differential and scrambler state in the first few data symbols.
    data = np.arange(TRAIN_SYMBOLS + RATE_PROBE_SYMBOLS, end)
    points = constellation()
    if not len(data):
        return None
    v = taps(data, step, phase_step) @ eq
    dist, labels = cKDTree(np.c_[points.real, points.imag]).query(np.c_[v.real, v.imag])
    flags, frames = hdlc_frames(hard_decode(labels))
    return Result(start/WORK_RATE, step_delta/4*1e6, 1800+phase_step*BAUD/(2*np.pi),
                  score, train_rms, errors, len(v), float(np.sqrt(np.mean(dist**2))),
                  trellis_errors(labels), flags, frames)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("wav")
    parser.add_argument("--start", type=float, default=0, help="capture window start, seconds")
    parser.add_argument("--duration", type=float, default=3, help="capture window length, seconds")
    args = parser.parse_args()
    try:
        samples, fs = read_window(args.wav, args.start, args.duration)
        result = decode(samples, fs)
    except (OSError, ValueError, EOFError, wave.Error) as exc:
        parser.error(str(exc))
    if result is None:
        print("No validated 14400 bps training")
        return 1
    print(f"Training starts at {args.start+result.start_seconds:.6f}s, "
          f"score={result.lock_score:.3f}, clock={result.clock_ppm:+.1f} ppm, "
          f"carrier={result.carrier_hz:.3f} Hz, holdout RMS={result.training_rms:.3f}, "
          f"holdout errors={result.training_errors}")
    print(f"Data: symbols={result.data_symbols}, rms={result.data_rms:.3f}, "
          f"trellis errors={result.trellis_errors}, flags={result.flags}, "
          f"FCS-valid frames={len(result.frames)}")
    for frame in result.frames:
        print(f"{frame[:-2].hex(' ')}  fcs={frame[-2:].hex()}")
    return 0 if result.frames else 1


if __name__ == "__main__":
    raise SystemExit(main())
