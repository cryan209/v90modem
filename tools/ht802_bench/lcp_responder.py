#!/usr/bin/env python3
"""lcp_responder.py <pty> [seconds]: a minimal PPP LCP peer (RFC 1661, RFC 1662).

Acknowledges Configure-Requests, sends its own until acknowledged, answers
Echo-Requests.  Stands at the digital modem's DTE for hwloop.h calls."""
import os, select, sys, time, tty

T = []
for i in range(256):
    for _ in range(8):
        i = (i >> 1) ^ (0x8408 if i & 1 else 0)
    T.append(i)

def fcs(b):
    f = 0xffff
    for x in b:
        f = (f >> 8) ^ T[(f ^ x) & 255]
    return f

def frame(lcp):
    b = b'\xff\x03\xc0\x21' + lcp
    f = fcs(b) ^ 0xffff
    b += bytes((f & 255, f >> 8))
    return b'~' + b''.join(bytes((0x7d, x ^ 0x20)) if x < 32 or x in (0x7d, 0x7e) else bytes((x,)) for x in b) + b'~'

def main():
    end = time.time() + float(sys.argv[2] if len(sys.argv) > 2 else 600)
    while not os.path.exists(sys.argv[1]):
        if time.time() > end:
            return
        time.sleep(0.1)
    fd = os.open(sys.argv[1], os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    tty.setraw(fd)
    out, buf, acked, seen, nxt = b'', b'', False, False, 0
    good = bad = 0
    req = bytes((1, 1, 0, 10, 5, 6, 0x11, 0x22, 0x33, 0x44))
    while time.time() < end:
        r, w, _ = select.select([fd], [fd] if out else [], [], 0.2)
        try:
            if r:
                buf += os.read(fd, 4096)
            if w:
                out = out[os.write(fd, out[:512]):]
        except BlockingIOError:
            pass
        except OSError:
            break
        *fr, buf = buf.split(b'~')
        for f in fr:
            m, esc = bytearray(), False
            for x in f:
                if esc:
                    m.append(x ^ 0x20); esc = False
                elif x == 0x7d:
                    esc = True
                else:
                    m.append(x)
            if len(m) < 10 or m[:4] != b'\xff\x03\xc0\x21':
                continue
            if fcs(m) != 0xf0b8:
                bad += 1
                continue
            good += 1; seen = True
            p = m[4:-2]
            if p[0] == 1:
                out += frame(bytes((2,)) + bytes(p[1:]))
            elif p[0] == 2:
                acked = True
            elif p[0] == 9:
                out += frame(bytes((10,)) + bytes(p[1:]))
        if seen and not acked and time.time() > nxt:
            out += frame(req); nxt = time.time() + 1
    print('responder: good frames %d, bad FCS %d' % (good, bad), file=sys.stderr)

main()
