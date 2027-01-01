#!/usr/bin/env python3
"""Verify independent stereo FIFO signals and overlapping data from mGBA."""
import cmath
import csv
import math
import re
import struct
import sys
import wave
from pathlib import Path

path=Path(sys.argv[1])
with wave.open(str(path),'rb') as f:
    assert f.getnchannels()==2 and f.getsampwidth()==2 and f.getframerate()==32768
    values=struct.unpack('<%dh'%(2*f.getnframes()),f.readframes(f.getnframes()))
left,right=values[::2],values[1::2]
rate=32768
start=next(i for i,x in enumerate(left) if abs(x)>500)+8
events={}
for row in csv.DictReader(open(str(path)+'.timeline.csv')):
    lane,stage,a,b=map(int,(row[k] for k in ('lane','stage','start','end')))
    events[lane,stage]=(start+4*a,start+4*b)
channels=[left,right]
def amp(s,f):
    phase=1+0j
    step=cmath.exp(-2j*math.pi*f/rate)
    result=0j
    for x in s:
        result+=x*phase;phase*=step
    return result/len(s)
def rms(s):return math.sqrt(sum(x*x for x in s)/len(s))
def decode(lane,stage,n,f0,f1):
    a,b=events[lane,stage]
    s=channels[lane]
    result=[]
    for i in range(n):
        p=a+round(i*rate/300)+5;q=a+round((i+1)*rate/300)-5
        result.append(int(abs(amp(s[p:q],f1))>abs(amp(s[p:q],f0))))
    return result
def frame(msg):
    return [1]*10+[bit for byte in msg for bit in [0]+[(byte>>i)&1 for i in range(8)]+[1]]
cm=frame([0xe0,0xc1,0x65,0x13,0x10,0x2a,0x27,0x0d])*3
jm=frame([0xe0,0xc1,0x65,0x10,0x10,0x2a,0x47,0x8d])*3
cj=([0]*9+[1])*3
ci=frame([0x00,0xc1])*4
for lane,stage,bits,f0,f1 in ((0,55,ci,1180,980),(0,4,cm,1180,980),(1,5,jm,1850,1650),(0,6,cj,1180,980)):
    got=decode(lane,stage,len(bits),f0,f1)
    assert got==bits,(lane,stage,sum(a!=b for a,b in zip(got,bits)))
a,b=events[0,4];c,d=events[1,3]
p=max(a,c)+int(.02*rate);q=min(b,d)-int(.02*rate)
assert q-p>rate*.4
assert abs(amp(right[p:q],2100))>8*abs(amp(left[p:q],2100))
print("Stereo V.8: 690/690 bits, answer tone overlaps caller CM without channel leakage")
# Both phase 2 channels carry real INFO messages, independently demodulate.
fixture=(Path(__file__).parent/'protocol_fixture_4.h').read_text()
def bits(name):
    body=re.search(r"static const uint8_t "+name+r"\[\d+\]=\{(.*?)\};",fixture,re.S)[1]
    return list(map(int,re.findall("[01]",body)))
n=0
for lane,stage,name,freq in ((0,7,'INFO0A',2400),(1,8,'INFO0D',1200),(1,15,'INFO1D',1200),(0,16,'INFO1A',2400)):
    a,b=events[lane,stage];s=channels[lane];ph=[]
    # use absolute phase correction since centres have different start times
    expect=bits(name)
    for i in range(len(expect)):
        center=a+round((i+3.5)*rate/600);p=center-15;q=center+15
        ph.append(amp(s[p:q],freq)*cmath.exp(-2j*math.pi*freq*p/rate))
    recovered=[int((ph[i]*ph[i-1].conjugate()).real<0) for i in range(1,len(ph))]
    assert recovered==expect[1:],(name,sum(a!=b for a,b in zip(recovered,expect[1:])))
    n+=len(recovered)
print("Stereo INFO: %d differential bits exact"%n)
# On the answer channel, DIL duration/shape must correspond to the actual
# native descriptor, not just a scheduled event whose audio is absent.
def array(name):
    body=re.search(r"static const uint8_t "+name+r"\[\d+\]=\{(.*?)\};",fixture,re.S)[1]
    return list(map(int,re.findall(r"\d+",body)))
h,ref,sp,tp,train=(array(k) for k in ('DIL_H','DIL_REF','DIL_SP','DIL_TP','DIL_TRAIN'))
ds=[]
for u in train:
    for j in range((h[u>>4]+1)*6):
        v=u if tp[j%len(tp)] else ref[u>>4]
        lin=(((v&15)*8+132)<<(v>>4))-132
        ds.append(lin if sp[j%len(sp)] else -lin)
a,b=events[1,29]
assert len(ds)==7920
z=[0,0]+ds
fil=[(z[i+2]+6*z[i+1]+z[i])>>3 for i in range(len(ds))]
expected=[(1 if f>=0 else -1)*((abs(f)+128)>>8) for f in fil]
exp=[expected[i*8000//8192] for i in range((b-a)//4)]
inds=range(24,len(exp)-24,3)
def correlation(delay):
    x=[exp[i] for i in inds];y=[right[a+4*i+delay] for i in inds]
    return sum(i*j for i,j in zip(x,y))/math.sqrt(sum(i*i for i in x)*sum(j*j for j in y))
best=max(correlation(d) for d in range(-20,21))
assert best>.85,best
print("Stereo DIL: %d codeword positions, waveform correlation %.3f"%(len(ds),best))
# Verify that the actual PCM signals run at the same time during data.
a,b=events[0,54];c,d=events[1,44]
p=max(a,c)+int(.03*rate);q=min(b,d)-int(.03*rate)
assert q-p>1.9*rate
x,y=left[p:q],right[p:q]
assert rms(x)>1000 and rms(y)>1000
corr=sum(i*j for i,j in zip(x,y))/math.sqrt(sum(i*i for i in x)*sum(j*j for j in y))
assert abs(corr)<.2,corr
# Distinct streams unlike a single mono buffer routed to both channels.
print("Stereo data: %.3f s simultaneous audio, RMS %.0f/%.0f, correlation %.4f"%((q-p)/rate,rms(x),rms(y),corr))
