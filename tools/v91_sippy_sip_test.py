#!/usr/bin/env python3
"""Unregistered, loopback-only calls between independent SIP modem frontends."""
import argparse, os, pathlib, random, re, select, signal, subprocess, time, tty, hashlib
p=argparse.ArgumentParser()
p.add_argument('--mode',choices=['v91','v92'],default='v91')
p.add_argument('--law',choices=['PCMU','PCMA'],default='PCMU')
p.add_argument('--caller',choices=['v90','sippy'],default='v90')
p.add_argument('--trellis',type=int,choices=[16,32,64],help='require digital v90modem receiver to select this V.92 trellis')
p.add_argument('--size',type=int,default=65536)
p.add_argument('--calls',type=int,default=2)
p.add_argument('--raw',action='store_true')
p.add_argument('--drop',action='store_true',help='require one dropped RTP packet per call from an instrumented Sippymodem peer')
p.add_argument('--drop-after',type=float,default=2.0,help='seconds of payload traffic before requesting the drop')
p.add_argument('--port',type=int,default=15490)
p.add_argument('--out',required=True)
p.add_argument('--v90',required=True);p.add_argument('--sippy',required=True)
a=p.parse_args()
if a.trellis and (a.mode != "v92" or a.caller != "sippy"): p.error("--trellis requires V.92 and Sippymodem as caller")
if a.drop and a.raw: p.error("--drop requires LAPM error correction")
if a.size <= 0 or a.calls <= 0 or a.drop_after < 0: p.error("invalid transfer size, calls or drop delay")
r=pathlib.Path(a.out).resolve();r.mkdir(parents=True,exist_ok=False)
processes=[];fds=[]
def read(fd):
    try: return os.read(fd,65536)
    except BlockingIOError: return b''
def until(fd, needle, timeout=5):
    b=b''; end=time.monotonic()+timeout
    while time.monotonic()<end:
        ready,_,_=select.select([fd],[],[],.1)
        if ready: b+=read(fd)
        if needle in b:return b
        if b'ERROR' in b or b'NO CARRIER' in b and needle!=b'NO CARRIER': break
    raise RuntimeError((needle,b))
def cmd(fd,c):
    os.write(fd,c.encode()+b'\r')
    print(c,until(fd,b'OK'),flush=True)
def raw(path):
    fd=os.open(path,os.O_RDWR|os.O_NOCTTY|os.O_NONBLOCK);tty.setraw(fd);fds.append(fd);return fd
def drain():
    for fd in fds: read(fd)
def run(name,args,env,pipe=False):
    proc=subprocess.Popen(args,cwd=r,env=env,stdout=subprocess.PIPE if pipe else open(r/(name+'.out'),'wb'),stderr=open(r/(name+'.log'),'wb'))
    processes.append(proc);return proc
def transfer(caller,answerer,k):
    tx=[random.Random(91+k*10+i).randbytes(a.size) for i in range(2)]
    ix=[0,0];rx=[bytearray(),bytearray()];ss=[caller,answerer]
    t=time.monotonic();dropped=False;deadline=t+max(30,a.size/3500+30)
    next_report=t+30
    while time.monotonic()<deadline and any(len(b)<a.size for b in rx):
        now=time.monotonic()
        if now >= next_report:
            print('PROGRESS',k,list(map(len,rx)),f'{now-t:.1f}s',flush=True)
            next_report=now+30
        if a.drop and not dropped and now-t>a.drop_after:
            (r/'drop-one-rtp').touch();dropped=True
        rr,ww,_=select.select(ss,[ss[i] for i in range(2) if ix[i]<a.size and ix[i]-len(rx[1-i])<8192],[],.1)
        for f in ww:
            i=ss.index(f)
            try: ix[i]+=os.write(f,tx[i][ix[i]:ix[i]+1024])
            except BlockingIOError: pass
        for f in rr: rx[ss.index(f)].extend(read(f))
    for i in range(2):
        (r/f'{k}-{i}.tx').write_bytes(tx[i]);(r/f'{k}-{i}.rx').write_bytes(rx[1-i])
    duration=time.monotonic()-t
    print('TRANSFER',k,'sent',ix,'received',list(map(len,rx)),f'{duration:.3f}s', [hashlib.sha256(x).hexdigest() for x in tx],flush=True)
    assert all(rx[1-i]==tx[i] for i in range(2)), 'not byte exact'
    return dropped, duration
try:
    ve=os.environ.copy();ve.update(ME_JB_MS='120',SIP_FORCE_PCMA=str(int(a.law=='PCMA')),SIP_FORCE_PCMU=str(int(a.law=='PCMU')))
    if a.mode=='v91': ve['ME_V91_SIPPY_COMPAT']='1'
    else: ve.update(ME_V90_ROLE='analogue' if a.caller=='v90' else 'digital',ME_V92_SIPPY_COMPAT='1')
    if a.trellis: ve['ME_V92_TRELLIS']=str(a.trellis)
    v=run('v90',[a.v90,'--mode',a.mode,'--bind-addr','127.0.0.1','--local-port',str(a.port),'--rtp-port',str(a.port+100),'--sip-server',f'127.0.0.1:{a.port+1}','--no-register','--rtp-ptime','20','--auto-answer','1','--pty-link',str(r/'v90-pty'),'--verbose'],ve)
    se={k:v for k,v in os.environ.items() if not k.startswith('SIP_')}
    se.update(SIP_REGISTER='0',SIP_BOUND_ADDR='127.0.0.1',SIP_PUBLIC_ADDR='127.0.0.1',SIP_PORT=str(a.port+1),SIP_RTP_PORT=str(a.port+200),SIP_CODEC=a.law,SIP_FRAME_MS='20',SIP_REMOTE_CLOCK='0',SIP_JB_MS='120',SIP_TRACE='1',SIP_PCM_CODEC_GRID='1',SIP_TARGET=f'sip:v90@127.0.0.1:{a.port}')
    s=run('sippy',[a.sippy],se,True)
    assert select.select([s.stdout],[],[],15)[0], 'no Sippy PTY'
    path=s.stdout.readline().decode().strip();print('Sippy PTY',path,flush=True)
    for _ in range(100):
        if (r/'v90-pty').exists():break
        time.sleep(.1)
    vf=raw(r/'v90-pty');sf=raw(path)
    vinit=['AT+MS=V91,0,0,64000,0,64000'] if a.mode=='v91' else ['AT+MS=V92,0,0,56000,0,56000','AT+PIG=0']
    sinit=['AT+MS=91,0,64000,64000'] if a.mode=='v91' else ['AT+MS=92,0,300,56000','AT+V90D='+('1' if a.caller=='v90' else '0')+'+V92U=1']
    for f,commands in [(vf,['ATE0',*vinit,'AT\\N0' if a.raw else 'AT\\N4','ATS0=1']),(sf,['ATE0',*sinit,'AT\\N0' if a.raw else 'AT\\N4','AT+DS=0','ATS0=1'])]:
        for c in commands:cmd(f,c)
    cf,af=(vf,sf) if a.caller=='v90' else (sf,vf)
    for k in range(a.calls):
        log_offset=(r/'sippy.log').stat().st_size
        v90_offset=(r/'v90.log').stat().st_size
        drain();os.write(cf,(f'ATD{a.port+1}\r' if a.caller=='v90' else 'ATDT\r').encode())
        buf={cf:b'',af:b''};end=time.monotonic()+100
        while time.monotonic()<end:
            rr,_,_=select.select([cf,af],[],[],.1)
            for f in rr:
                if b'CONNECT' not in buf[f]:buf[f]+=read(f)
            if all(b'CONNECT' in b for b in buf.values()):break
            if any(b'NO CARRIER' in b or b'ERROR' in b for b in buf.values()):break
        print('CONNECT',k,buf,flush=True)
        assert all(b'CONNECT' in b for b in buf.values())
        if a.mode=='v92':
            assert b'Modulation: V92' in buf[sf] and b'Upstream: PCM' in buf[sf]
            assert b'TxRate: '+(b'56000' if a.caller=='v90' else b'48000')+b'\r\n' in buf[sf]
            assert b'CONNECT '+(b'48000' if a.caller=='v90' else b'56000')+b'\r\n' in buf[sf]
        else:
            assert all(b'CONNECT 64000' in b for b in buf.values())
        if a.trellis:
            with (r/'v90.log').open('rb') as log:
                log.seek(v90_offset); rx_log=log.read()
            armed=re.findall(rb'B1u receiver armed[^\n]*rate=48000 bps, trellis=(\d+),',rx_log)
            assert armed and int(armed[-1])==a.trellis, 'requested V.92 trellis was not selected'
            assert b'V92 B1u locked' in rx_log, 'no V.92 B1u lock'
            print('TRELLIS VERIFIED',a.trellis,flush=True)
        if not a.raw:
            assert b'Protocol: LAPM\r\n' in buf[sf] and b'Compression: NONE\r\n' in buf[sf]
        time.sleep(.5);drain();dropped,duration=transfer(cf,af,k)
        time.sleep(1.3)
        with (r/'sippy.log').open('rb') as log:
            log.seek(log_offset); call_log=log.read()
        if a.mode=='v92':
            online=re.findall(rb'CALL sip=connected phase=online [^\n]+',call_log)
            rates=re.findall(rb'phase=online datapump=PCM V.90/V.92 step=data/PCM-both-directions TX=(\d+)bps/8000baud RX=(\d+)bps/8000baud',call_log)
            expected=(b'56000',b'48000') if a.caller=='v90' else (b'48000',b'56000')
            assert rates and len(online)==len(rates) and all(x==expected for x in rates), 'online V.92 PCM rates changed or were not observable'
            print('ONLINE PCM RATE VERIFIED',len(rates),'samples',flush=True)
        if a.drop:
            drops=re.findall(rb'TEST RTP drop seq=\d+ timestamp=\d+ bytes=172\b',call_log)
            assert dropped and not (r/'drop-one-rtp').exists() and len(drops)==1, 'expected exactly one confirmed RTP drop'
            assert sum(map(int,re.findall(rb'concealed=(\d+)',call_log.partition(drops[0])[2]))) >= 160, 'missing RTP concealment evidence'
            print('LOSS VERIFIED',drops[0].decode(),flush=True)
        print('EXACT',f'{a.size*8/duration:.0f} bit/s each direction',flush=True)
        os.write(cf,b'+++');time.sleep(1.3);print('escape',until(cf,b'OK'),flush=True)
        os.write(cf,b'ATH\r')
        print('hangup peer',until(af,b'NO CARRIER',15),flush=True)
        time.sleep(1);drain()
finally:
    for f in fds:os.close(f)
    for proc in processes:
        if proc.poll() is None:proc.send_signal(signal.SIGTERM)
    for proc in processes:
        try:proc.wait(timeout=5)
        except subprocess.TimeoutExpired:proc.kill();proc.wait()
