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
profile=int(sys.argv[2]) if len(sys.argv)>2 else 0
bis=int(sys.argv[3]) if len(sys.argv)>3 else 0
fixture=(Path(__file__).parent/f"protocol_fixture_{profile}.h").read_text()
def fixture_bits(name):
    body=re.search(r"static const uint8_t "+name+r"\[\d+\]=\{(.*?)\};",fixture,re.S)[1]
    return list(map(int,re.findall("[01]",body)))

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

if bis:
    # MRe begins after its mandatory preceding silence. ESR seg2 is the
    # 30 mark-bit preamble of MS, not an extra 100ms added on.
    ms_bits=fixture_bits("BIS_MS")
    ack_bits=fixture_bits("BIS_ACK")
    lengths=[ms(500),ms(75),ms(400),(len(ms_bits)*8192+299)//300,
             ms(75),(len(ack_bits)*8192+299)//300]
    offset=[start]
    for n in lengths:offset.append(offset[-1]+4*n)
    for stage,delay,duration,freqs in ((0,.02,.34,(1375,2002)),(0,.415,.07,(650,)),
                                      (2,.02,.34,(1529,2225)),(3,.01,.08,(1650,))):
        x=segment(stage,delay,duration)
        for f in freqs:
            assert abs(amp(x,f))>10*max(abs(amp(x,f-100)),abs(amp(x,f+100))), (stage,f)
    def validate_frame(bits):
        assert bits[:30]==[1]*30
        assert bits[30:46]==[0,1,1,1,1,1,1,0]*2
        assert bits[-8:]==[0,1,1,1,1,1,1,0]
        raw=[];ones=0
        for bit in bits[46:-8]:
            if ones==5:
                assert bit==0;ones=0;continue
            raw.append(bit);ones=ones+1 if bit else 0
        assert len(raw)%8==0
        reg=0xffff
        for bit in raw:
            fb=((reg>>15)&1)^bit
            reg=((reg<<1)&0xffff)^(0x1021 if fb else 0)
        assert reg==0x1d0f,hex(reg)
    for stage,bits,f0,f1 in ((3,ms_bits,1850,1650),(5,ack_bits,1180,980)):
        recovered=decode(stage,len(bits),f0,f1)
        assert recovered==bits,(stage,sum(a!=b for a,b in zip(recovered,bits)))
        validate_frame(recovered)
    print(f"V.8bis actual speaker: MRe and ESr tones, {len(ms_bits)+len(ack_bits)} frame bits exact, MS/ACK(1) FCS valid")
    sys.exit(0)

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
# Check the actual captured DIL audio against the descriptor, not a recording.
# This is independent of the source CRC in test_mgba. Account for the
# emulator's DAC delay by searching a tiny alignment window.
def define(name):
    return int(re.search(r"#define "+name+r" (\d+)",fixture)[1])
def array(name):
    body=re.search(r"static const uint8_t "+name+r"\[\d+\]=\{(.*?)\};",fixture,re.S)[1]
    return [int(v) for v in re.findall(r"\d+",body)]
def up(n):
    return (n*8192+3199)//3200
extra=[up(128),up(16),up(288),up(2048),up(define("JA_REPS")*define("JA_BITS_N")//2),
       pcm(384),pcm(48),pcm(define("TRN1_SAMPLES")),pcm(32*72),up(128),pcm(12),up(16)]
dil_start=offset[-1]+4*sum(extra)
h,ref,sp,tp,train=(array(n) for n in ("DIL_H","DIL_REF","DIL_SP","DIL_TP","DIL_TRAIN"))
ds=[]
for u in train:
    for j in range((h[u>>4]+1)*6):
        v=u if tp[j%len(tp)] else ref[u>>4]
        linear=(((v&15)*8+132)<<(v>>4))-132
        ds.append(linear if sp[j%len(sp)] else -linear)
ds=(ds*((define("DIL_SAMPLES")+len(ds)-1)//len(ds)))[:define("DIL_SAMPLES")]
z=[0,0]+ds
filtered=[(z[i+2]+6*z[i+1]+z[i])>>3 for i in range(len(ds))]
def quant(x):return (1 if x>=0 else -1)*((abs(x)+128)>>8)
expected=[quant(filtered[(i*8000)//8192]) for i in range(pcm(len(ds)))]
# Capture is 4x the GBA sample rate; sparse correlation still covers the
# full profile, even for the long CX and SmartLink cycles.
indices=range(24,len(expected)-24,3)
energy=sum(expected[i]**2 for i in indices)
def corr(delay):
    got=[samples[dil_start+4*i+delay] for i in indices]
    dot=sum(expected[i]*v for i,v in zip(indices,got))
    return dot/math.sqrt(energy*sum(v*v for v in got))
best=max(corr(d) for d in range(-20,21))
assert best>.85,(profile,best)
print("DIL actual speaker: %d DS0s, correlation %.3f against generated descriptor"%(len(ds),best))
# The digital side must remain audible under CPt. Check Ri's 1333 1/3 Hz
# line during the concurrent primary-modulated upstream message.
cpt_symbols=8*define("CPT_BITS_N")//2
cpt_samples=up(cpt_symbols)
cpt_ds0=((cpt_samples-1)*8000)//8192+1
ri_lead=384+(6-cpt_ds0%6)%6
cpt_at=dil_start+4*(pcm(len(ds))+up(128)+up(16)+pcm(ri_lead))
overlap=samples[cpt_at+round(.03*rate):cpt_at+round(.30*rate)]
ri_line=abs(amp(overlap,8000/6))
near=max(abs(amp(overlap,f)) for f in (1290,1310,1360,1380))
assert ri_line>2*near,(ri_line,near)
print("Concurrent CPt/Ri: digital Ri line %.1fx adjacent spectrum"%(ri_line/near))
