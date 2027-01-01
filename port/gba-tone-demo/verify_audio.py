#!/usr/bin/env python3
"""Independently grade the PCM captured from mGBA's emulated FIFO DAC."""
import cmath
import math
import struct
import sys
import wave

with wave.open(sys.argv[1], "rb") as f:
    assert f.getnchannels() == 1 and f.getsampwidth() == 2
    rate = f.getframerate()
    samples = struct.unpack("<%dh" % f.getnframes(), f.readframes(f.getnframes()))
assert rate == 32768
# 8192 Hz GBA producer; 32768 Hz emulator output. Align to audible onset.
start = next(i for i, x in enumerate(samples) if abs(x) > 500) + 8
dur_ms = [800, 640, 1800, 2700, 900, 900, 100, 240, 240, 160, 400]
offset = [start]
for n in dur_ms:
    offset.append(offset[-1] + ((n * 8192 + 500) // 1000) * 4)
for n in (384,48,8004):
    offset.append(offset[-1]+((n*8192+7999)//8000)*4)

def amp(s, freq, t0=0):
    step = cmath.exp(-2j * math.pi * freq / rate)
    phase = step ** t0
    value = 0j
    for x in s:
        value += x * phase
        phase *= step
    return value / len(s)

def segment(stage, delay, length):
    p = offset[stage] + round(delay * rate)
    return samples[p:p + round(length * rate)]

def decode(stage, count, f0, f1):
    out = []
    for i in range(count):
        a = offset[stage] + round(i * rate / 300) + 5
        b = offset[stage] + round((i + 1) * rate / 300) - 5
        s = samples[a:b]
        out.append(int(abs(amp(s, f1)) > abs(amp(s, f0))))
    return out

def frame(message):
    return [1] * 10 + [bit for byte in message
                       for bit in [0] + [(byte >> i) & 1 for i in range(8)] + [1]]

cm = frame([0xe0, 0xc1, 0x65, 0x13, 0x10, 0x2a, 0x27, 0x0d]) * 3
jm = frame([0xe0, 0xc1, 0x65, 0x10, 0x10, 0x2a, 0x47, 0x8d]) * 3
cj = ([0] * 9 + [1]) * 3
for stage, bits, f0, f1 in ((4, cm,1180,980), (5,jm,1850,1650), (6,cj,1180,980)):
    assert decode(stage,len(bits),f0,f1) == bits, ("V.21 error",stage)
print("V.21 actual speaker: 570/570 V.8 CM/JM/CJ bits exact")

s = segment(3,.02,.40)
carrier = abs(amp(s,2100))
side = [abs(amp(s,f))/carrier for f in (2085,2115)]
assert all(.08 < r < .12 for r in side)
phases = [amp(segment(3,.03+i*.45,.25),2100,round((.03+i*.45)*rate))
          for i in range(6)]
for a,b in zip(phases,phases[1:]):
    assert (a*b.conjugate()).real / (abs(a)*abs(b)) < -.99
print("ANSam/: 2100 Hz, 15 Hz sidebands %.3f/%.3f; five phase reversals" % tuple(side))

probe = [150,300,450,600,750,1050,1350,1500,1650,1950,2100,2250,
         2550,2700,2850,3000,3150,3300,3450,3600,3750]
rms = []
for stage in (9,10):
    s = segment(stage,.02,.10)
    lines = [abs(amp(s,f)) for f in probe]
    notches = [abs(amp(s,f)) for f in (900,1200,1800,2400)]
    assert min(lines) > 10*max(notches)
    rms.append(math.sqrt(sum(x*x for x in s)/len(s)))
assert 1.9 < rms[0]/rms[1] < 2.1
print("V.34 probe: 21 tones, four spectral nulls, L1/L2 level %.2f dB" % (20*math.log10(rms[0]/rms[1])))
