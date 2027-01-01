#!/usr/bin/env python3
"""Independently grade the PCM captured from mGBA's emulated FIFO DAC."""
import cmath
import math
import struct
import re
from pathlib import Path
import sys
import wave

with wave.open(sys.argv[1], "rb") as f:
    assert f.getnchannels() == 1 and f.getsampwidth() == 2
    rate = f.getframerate()
    samples = struct.unpack("<%dh" % f.getnframes(), f.readframes(f.getnframes()))
assert rate == 32768
# 8192 Hz GBA producer; 32768 Hz emulator output. Align to audible onset.
start = next(i for i, x in enumerate(samples) if abs(x) > 500) + 8
def ms(n):
    return (n*8192+500)//1000
def info(n):
    return ((n+9)*8192+599)//600
def pcm(n):
    return (n*8192+7999)//8000
lengths = [ms(n) for n in (800,640,1800,2700,900,900,100)]
lengths += [info(49),info(62),ms(240),ms(240),ms(160),ms(400),
            pcm(1280),pcm(3200),info(109),info(70)]
offset=[start]
for n in lengths:
    offset.append(offset[-1]+4*n)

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
for stage in (11,12):
    s = segment(stage,.02,.10)
    lines = [abs(amp(s,f)) for f in probe]
    notches = [abs(amp(s,f)) for f in (900,1200,1800,2400)]
    assert min(lines) > 10*max(notches)
    rms.append(math.sqrt(sum(x*x for x in s)/len(s)))
assert 1.9 < rms[0]/rms[1] < 2.1
print("V.34 probe: 21 tones, four spectral nulls, L1/L2 level %.2f dB" % (20*math.log10(rms[0]/rms[1])))

# The V.34 CC modulator is a 600-baud differential BPSK control channel.
# Its nine-tap RRC impulse response delays the bit centres ~4 symbols.
# Absolute polarity is not meaningful for differential PSK: use the known
# initial fill symbol as reference and check every subsequent transition.
fixture=(Path(__file__).parent/"protocol_fixture.h").read_text()
info_count=0
for stage,name,freq in ((7,"INFO0A",2400),(8,"INFO0D",1200),
                        (15,"INFO1D",1200),(16,"INFO1A",2400)):
    body=re.search(r"static const uint8_t "+name+r"\[\d+\]=\{(.*?)\};",fixture,re.S)[1]
    bits=list(map(int,re.findall("[01]",body)))
    ph=[]
    for i in range(len(bits)):
        center=offset[stage]+round((i+3.5)*rate/600)
        a=center-15;b=center+15
        ph.append(amp(samples[a:b],freq,a))
    decoded=[int((ph[i]*ph[i-1].conjugate()).real<0) for i in range(1,len(bits))]
    assert decoded==bits[1:], (name,sum(a!=b for a,b in zip(decoded,bits[1:])))
    recovered=[1]+decoded
    # V.34 INFO bitwise CRC covers payload + CRC, excluding fill/sync.
    crc=0xffff
    for bit in recovered[12:-4]:
        crc=(crc>>1)^(0x8408 if (crc^bit)&1 else 0)
    assert crc==0,(name,hex(crc))
    info_count+=len(decoded)
print("INFO0a/d + INFO1a/d actual speaker: %d/%d differential bits exact, all four CRCs valid"%(info_count,info_count))
# Digital PCM probing is companded at the source and resampled for listening.
# Quantisation adds noise, but the deliberate nulls must remain below the lines.
rms=[]
for stage in (13,14):
    s=segment(stage,.02,.10)
    lines=[abs(amp(s,f)) for f in probe]
    nulls=[abs(amp(s,f)) for f in (900,1200,1800,2400)]
    assert min(lines)>3*max(nulls), (min(lines),max(nulls))
    rms.append(math.sqrt(sum(x*x for x in s)/len(s)))
assert 1.8<rms[0]/rms[1]<2.2
print("Digital probe: 21 lines, 4 nulls, L1/L2 %.2f dB"%(20*math.log10(rms[0]/rms[1])))
