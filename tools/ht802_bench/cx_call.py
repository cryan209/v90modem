#!/usr/bin/env python3
"""CX93001 on /dev/ttyACM0 dialling v90d through the HT802's second port.
usage: cx_call.py <tag> [hold_s=25] [dial=1] [ms=AT+MS=V90]   (dial=0: ATI/AT&V only)
Writes <tag>.cx.log; prints one summary line."""
import os, sys, time, termios, select, re
tag=sys.argv[1]; hold=int(sys.argv[2]) if len(sys.argv)>2 else 25
dial=(sys.argv[3]!='0') if len(sys.argv)>3 else True
ms=sys.argv[4] if len(sys.argv)>4 else 'AT+MS=V90'
NUM=os.environ.get('APPLE_BENCH_NUMBER','')   # same digital modem as the Apple bench
fd=os.open('/dev/ttyACM0',os.O_RDWR|os.O_NOCTTY|os.O_NONBLOCK)
a=termios.tcgetattr(fd); a[0]=0; a[1]=0; a[3]=0
a[2]=termios.CS8|termios.CREAD|termios.CLOCAL|termios.CRTSCTS
a[4]=a[5]=termios.B115200; a[6][termios.VMIN]=0; a[6][termios.VTIME]=0
termios.tcsetattr(fd,termios.TCSANOW,a)
log=open(tag+'.cx.log','wb'); buf=bytearray(); t0=time.monotonic()
def rd(sec,until=None):
    end=time.monotonic()+sec; start=len(buf)   # match only replies to this command
    while time.monotonic()<end:
        if select.select([fd],[],[],0.2)[0]:
            try: b=os.read(fd,4096)
            except OSError: b=b''
            if b:
                buf.extend(b); log.write(b); log.flush()
                if until and re.search(until,bytes(buf[start:])): return True
    return False
def cmd(c,sec=2,until=rb'OK\r|ERROR'):
    log.write(f'\n[{time.monotonic()-t0:7.2f}] >> {c}\n'.encode()); os.write(fd,(c+'\r').encode()); return rd(sec,until)
cmd('ATZ',3); cmd('ATE1V1Q0X4'); cmd('ATM0'); cmd('ATW2')
if not dial:
    cmd('ATI3'); cmd('AT+MS?'); print(tag,'probe',bytes(buf).decode(errors='replace').replace('\r','').replace('\n',' | ')[-300:]); sys.exit(0)
if not NUM.isdigit(): sys.exit('set APPLE_BENCH_NUMBER to the number to dial')
cmd(ms); cmd('AT&K3'); cmd('AT\\N3')
mark=len(buf); log.write(f'\n[{time.monotonic()-t0:7.2f}] >> ATDT{NUM}\n'.encode()); os.write(fd,f'ATDT{NUM}\r'.encode())
got=rd(90,rb'CONNECT[^\r]*\r|NO CARRIER|BUSY|NO DIALTONE|NO ANSWER|ERROR')
res=bytes(buf[mark:]); m=re.search(rb'(CONNECT[^\r]*|NO CARRIER|BUSY|NO DIALTONE|NO ANSWER|ERROR)',res)
result=m.group(1).decode() if m else 'TIMEOUT'; tc=time.monotonic()-t0
data=0; flags=0; lost=''
if result.startswith('CONNECT'):
    m0=len(buf); end=time.monotonic()+hold
    while time.monotonic()<end:
        if rd(1,rb'NO CARRIER'): lost=f' LOST@{time.monotonic()-t0:.0f}s'; break
    d=bytes(buf[m0:]); data=len(d); flags=d.count(b'\x7e')
    time.sleep(1.2); os.write(fd,b'+++'); rd(2.5,rb'OK'); cmd('ATH',4)
else:
    cmd('ATH',3)
cmd('AT&V1',4,None)
st=bytes(buf).decode(errors='replace')
def f(k):
    m=re.search(k+r'[^\r\n]*?([0-9]+)',st); return m.group(1) if m else '?'
mod=re.search(r'MODULATION[^\r\n]*',st); proto=re.search(r'PROTOCOL[^\r\n]*',st)
term=re.search(r"TERMINATION REASON[^\r\n]*",st)
term=term.group(0).strip() if term else "?"
modv=mod.group(0).strip() if mod else ""
protov=proto.group(0).strip() if proto else ""
print(f'{tag} {result} at {tc:.1f}s{lost} rx_bytes={data} ppp_flags={flags} | TX {f("LAST TX rate")} RX {f("LAST RX rate")} | {modv} | {protov} | retrains L{f("Local Retrain")} R{f("Remote Retrain")} | term {term}')
