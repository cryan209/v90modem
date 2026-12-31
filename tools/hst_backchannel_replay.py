#!/usr/bin/env python3
"""Recover FCS-valid HST back-channel frames from a short mono PCM WAV excerpt.

Offline diagnostic: select a steady interval, not an entire call. The phase
search assumes a fixed baud clock; it does not track slips or role reversals.
See docs/hst_implementation.md for the reference and the format.
"""

import argparse
import cmath
import math
import re
import struct
import wave
from dataclasses import dataclass

# Courier HST back channel (courier-emu docs/hst.md, "Back channel").
# Data uses every other symbol; the inserted zero carries no state or bits.
RATES = {300: (350, 100), 450: (375, 150)}
STEP_TO_TRIBIT = (4, 0, 2, 6, 7, 3, 1, 5)
TRIBIT_BITS = tuple(f"{v:03b}"[::-1] for v in range(8))
FLAG = re.compile(r"(?=01111110)")  # Also recognize flags sharing a zero.


@dataclass(frozen=True)
class Replay:
    phase_samples: int
    flags: int
    frames: tuple[bytes, ...]  # Includes each frame's two FCS octets.


def lowpass(samples, fs, cutoff):
    """Offline, zero-phase two-pass Butterworth biquad."""
    w = math.tau * cutoff / fs
    alpha = math.sin(w) / math.sqrt(2)
    b = (1 - math.cos(w)) / (2 * (1 + alpha))
    a1 = -2 * math.cos(w) / (1 + alpha)
    a2 = (1 - alpha) / (1 + alpha)

    def run(seq):
        x1 = x2 = y1 = y2 = 0j
        out = []
        for x in seq:
            y = b * (x + 2 * x1 + x2) - a1 * y1 - a2 * y2
            x1, x2, y1, y2 = x, x1, y, y1
            out.append(y)
        return out

    return run(reversed(run(samples)))[::-1]


def descramble(bits):
    # Self-synchronizing 1 + x^-14 + x^-17, LSB first, no training seed
    # required. Drop the first 17 decoded bits with unknown input history.
    return "".join(str(int(a) ^ int(b) ^ int(c))
                   for a, b, c in zip(bits[17:], bits[3:], bits))


def checked_frame(raw):
    """HDLC zero removal and reflected CRC-16 (ITU-T V.42 §8.1)."""
    bits = []
    ones = 0
    for bit in raw:
        if ones == 5:
            if bit != "0":
                return None
            ones = 0
            continue
        bits.append(bit)
        ones = ones + 1 if bit == "1" else 0
    if ones == 5 or len(bits) < 24 or len(bits) % 8:
        return None
    frame = bytes(int("".join(bits[i:i + 8][::-1]), 2)
                  for i in range(0, len(bits), 8))
    fcs = 0xffff
    for byte in frame:
        fcs ^= byte
        for _ in range(8):
            fcs = (fcs >> 1) ^ (0x8408 if fcs & 1 else 0)
    return frame if fcs == 0xf0b8 else None


def hdlc_frames(bits):
    flags = [m.start() for m in FLAG.finditer(bits)]
    frames = tuple(frame for a, b in zip(flags, flags[1:])
                   if (frame := checked_frame(bits[a + 8:b])) is not None)
    return len(flags), frames


def decode(samples, fs, rate):
    carrier, active_baud = RATES[rate]
    baseband = lowpass((x * cmath.exp(-1j * math.tau * carrier * i / fs)
                        for i, x in enumerate(samples)), fs, active_baud)
    best = Replay(0, 0, ())
    best_score = (0, 0, -math.inf)
    for phase in range((fs + active_baud - 1) // active_baud):
        prev = None
        error = 0.0
        tribits = []
        for k in range(len(baseband) * active_baud // fs + 1):
            i, rem = divmod(phase * active_baud + k * fs, active_baud)
            if i + 1 >= len(baseband):
                break
            point = baseband[i] + (baseband[i + 1] - baseband[i]) * (rem / active_baud)
            if prev is not None:
                angle = cmath.phase(point * prev.conjugate()) * (4 / math.pi)
                step = round(angle)
                error += (angle - step) ** 2
                tribits.append(TRIBIT_BITS[STEP_TO_TRIBIT[step % 8]])
            prev = point
        if not tribits:
            continue
        flags, frames = hdlc_frames(descramble("".join(tribits)))
        score = (len(frames), flags, -error / len(tribits))
        if score > best_score:
            best = Replay(phase, flags, frames)
            best_score = score
    return best


def read_window(path, start, duration):
    if not math.isfinite(start) or not 0 <= start:
        raise ValueError("start must be a finite, nonnegative time")
    if not 0 < duration <= 10:
        raise ValueError("duration must be between 0 and 10 seconds")
    with wave.open(str(path), "rb") as f:
        fs = f.getframerate()
        if f.getnchannels() != 1 or f.getsampwidth() != 2 or fs not in (8000, 9600):
            raise ValueError("expected mono 16-bit PCM WAV at 8000 or 9600 Hz")
        if start >= f.getnframes() / fs:
            raise ValueError("start is past the end of the WAV")
        f.setpos(round(start * fs))
        raw = f.readframes(round(duration * fs))
    if not raw:
        raise ValueError("empty replay window")
    return [v for (v,) in struct.iter_unpack("<h", raw)], fs


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("wav")
    p.add_argument("--start", type=float, default=0, help="start time in seconds")
    p.add_argument("--duration", type=float, default=1, help="window in seconds")
    p.add_argument("--rate", type=int, choices=RATES, default=450)
    args = p.parse_args()
    try:
        samples, fs = read_window(args.wav, args.start, args.duration)
    except (OSError, ValueError, EOFError, wave.Error) as exc:
        p.error(str(exc))
    result = decode(samples, fs, args.rate)
    print(f"{args.rate} bps: phase={result.phase_samples} samples, "
          f"flags={result.flags}, FCS-valid frames={len(result.frames)}")
    for frame in result.frames:
        print(f"{frame[:-2].hex(' ')}  fcs={frame[-2:].hex()}")
    return 0 if result.frames else 1


if __name__ == "__main__":
    raise SystemExit(main())
