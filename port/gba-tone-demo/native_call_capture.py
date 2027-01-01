#!/usr/bin/env python3
"""Capture a real two-engine call, through DTE bytes and orderly LAPM release.

No dial tone or external telephone line is present in the closed-loop bearer.
The WAV simply expands the exact transmitted µ-law codewords; no fabricated
training, time stretching, or concatenated canned tones.
"""
import argparse
import hashlib
import json
from pathlib import Path
import random
import re
import struct
import sys
import time
import wave

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'tools'))
from test_lapm_orderly_release import Peer, write_all, FRAME

def ulaw(code):
    u=~code&255
    m=(((u&15)*8+132)<<((u>>4)&7))-132
    return -m if u&128 else m

def run(directory):
    directory.mkdir(parents=True,exist_ok=False)
    peers=[]
    capture=[bytearray(),bytearray()]
    report={}
    try:
        for side in ("caller","answerer"):
            p=Peer(directory,side,"v90",False,"v42bis",True)
            peers.append(p)
            p.command(b"AT+PIG=0")
        caller,answerer=peers
        tx=[bytes([255])*FRAME]*2
        def pump(n=1):
            nonlocal tx
            for _ in range(n):
                tx=[caller.step(tx[1]),answerer.step(tx[0])]
                for i,p in enumerate(peers):
                    capture[i].extend(tx[i]);p.poll()
        for _ in range(60*50):
            pump()
            if all(b"CONNECT" in p.ctrl_rx for p in peers):
                break
        else:
            raise AssertionError("no CONNECT")
        report["connect_s"]=len(capture[0])/8000
        rates=[int(re.search(rb"CONNECT\s+(\d+)",p.ctrl_rx)[1]) for p in peers]
        report["upstream"],report["downstream"]=rates
        assert rates==[31200,56000],rates
        payload=[random.Random(seed).randbytes(8192) for seed in (0x90,0x92)]
        for off in (0,4096):
            for i,p in enumerate(peers):
                write_all(p.data,payload[i][off:off+4096])
            for i in range(1000):
                pump()
                if all(len(p.data_rx)>=off+4096 for p in peers):
                    break
                if i%8==0:time.sleep(.001)
            for i,p in enumerate(peers):
                assert p.data_rx==payload[1-i][:off+4096], (i,len(p.data_rx))
        pump(100)
        assert all(p.data_rx==payload[1-i] for i,p in enumerate(peers))
        report["payload_each_direction"]=8192
        report["payload_sha256"]=[hashlib.sha256(x).hexdigest() for x in payload]
        report["ath_s"]=len(capture[0])/8000
        caller.command(b"ATH")
        for i in range(1500):
            pump()
            if b"NO CARRIER" in answerer.ctrl_rx:
                break
            if i%8==0:time.sleep(.001)
        else:
            raise AssertionError("no remote NO CARRIER")
        pump(25)
        assert all(p.data_rx==payload[1-i] for i,p in enumerate(peers))
        report["release_s"]=len(capture[0])/8000
    finally:
        for p in peers:p.close()
    log=[p.log.read_text(errors="replace") for p in peers]
    assert all("V.42 LAPM connected" in x for x in log)
    assert "V.42 LAPM DISC confirmed" in log[0] and "V.42 LAPM peer DISC answered with UA" in log[1]
    report["orderly_lapm_release"]=True
    report["samples"]=len(capture[0])
    assert len(capture[0])==len(capture[1])
    for i,name in enumerate(("caller","answerer")):
        (directory/(name+".ulaw")).write_bytes(capture[i])
    with wave.open(str(directory/"native-call-stereo.wav"),"wb") as f:
        f.setnchannels(2);f.setsampwidth(2);f.setframerate(8000)
        f.writeframes(b''.join(struct.pack('<hh',ulaw(a),ulaw(b)) for a,b in zip(*capture)))
    with wave.open(str(directory/"native-call-mono.wav"),"wb") as f:
        f.setnchannels(1);f.setsampwidth(2);f.setframerate(8000)
        f.writeframes(b''.join(struct.pack('<h',(ulaw(a)+ulaw(b))//2) for a,b in zip(*capture)))
    (directory/"result.json").write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2))
if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__);p.add_argument("out",type=Path)
    run(p.parse_args().out)
