#!/usr/bin/env python3
"""Does pppd survive a peer that repeats its LCP ConfReq just after LCP opened?

An ESS caller's second V.90 9.6 rate renegotiation lands inside LCP and delays
its ConfReq by 3-4 s, so the repeat arrives after LCP is open (RFC 1661 4.3
restarts LCP then).  pppd 2.5.2 with "multilink" and a peer that rejects MRRU
exits there: "Couldn't attach to PPP unit".

Runs pppd on a scratch PTY as root on the server, with its own interface and
addresses, and plays that peer.  Extra arguments are passed to pppd.
Exit 0: IPCP opened after the restart and pppd is alive.  1: it is not."""
import os, pty, select, struct, subprocess, sys, time, tty

PPPD = os.environ.get('PPPD', '/usr/sbin/pppd')
REPEATS = int(os.environ.get('REPEATS', '1'))
LCP, IPCP = 0xc021, 0x8021


def fcs(data):
    v = 0xffff
    for b in data:
        v ^= b
        for _ in range(8):
            v = (v >> 1) ^ 0x8408 if v & 1 else v >> 1
    return v


def frame(proto, code, ident, body=b''):
    p = b'\xff\x03' + struct.pack('!HBBH', proto, code, ident, 4 + len(body)) + body
    p += struct.pack('<H', fcs(p) ^ 0xffff)
    out = b'~'
    for b in p:
        out += bytes([0x7d, b ^ 0x20]) if b < 0x20 or b in (0x7d, 0x7e) else bytes([b])
    return out + b'~'


def options(body):
    while len(body) >= 2 and body[1] >= 2:
        yield body[0], body[:body[1]]
        body = body[body[1]:]


m, s = pty.openpty()
tty.setraw(s)
p = subprocess.Popen([PPPD, os.ttyname(s), '115200', 'local', 'nocrtscts', 'nolock', 'nodetach',
                      'nopersist', 'maxfail', '1', 'noauth', 'passive', 'nodefaultroute',
                      'noproxyarp', 'noipv6', 'noccp', 'novj', 'asyncmap', '0', 'debug',
                      'ifname', 'lcptest0', '10.254.250.1:10.254.250.2'] + sys.argv[1:],
                     stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
send = lambda *a: os.write(m, frame(*a))
buf, repeats, acked, ours, theirs, done_at = b'', 0, False, False, False, None
sent_req = False
end = time.time() + 15
while time.time() < end and p.poll() is None:
    if done_at and time.time() - done_at > 2:
        break
    if not select.select([m], [], [], 0.1)[0]:
        continue
    try:
        buf += os.read(m, 4096)
    except OSError:
        break
    while b'~' in buf:
        f, buf = buf.split(b'~', 1)
        raw, esc = bytearray(), False
        for b in f:
            if b == 0x7d:
                esc = True
            else:
                raw.append(b ^ 0x20 if esc else b)
                esc = False
        if len(raw) < 6 or fcs(raw) != 0xf0b8:
            continue
        d = bytes(raw[:-2])
        if d[:2] == b'\xff\x03':
            d = d[2:]
        proto, code, ident, n = struct.unpack('!HBBH', d[:6])
        body = d[6:2 + n]
        if proto == LCP and code == 1:
            rej = b''.join(o for t, o in options(body) if t in (17, 18, 19))
            send(LCP, 4 if rej else 2, ident, rej or body)
            if not rej and not sent_req:
                sent_req = True
                send(LCP, 1, 1)
        elif proto == LCP and code == 2:
            pass
        elif proto == LCP and code == 9:
            send(LCP, 10, ident, b'\0\0\0\0' + body[4:])
        elif proto == IPCP and code == 1:
            if repeats < REPEATS:       # LCP is open: the late duplicate
                repeats += 1
                ours = theirs = False
                send(LCP, 1, 1)
                continue
            ours = True
            send(IPCP, 2, ident, body)
            send(IPCP, 1, 7, b'\x03\x06' + bytes([10, 254, 250, 2]))
        elif proto == IPCP and code == 2:
            theirs = True
        if ours and theirs and not done_at:
            done_at = time.time()
ok = bool(done_at) and p.poll() is None
if ok:
    print(subprocess.run(['ip', '-br', 'addr', 'show', 'lcptest0'], capture_output=True, text=True).stdout.strip())
if p.poll() is None:
    p.terminate()
log = p.communicate(timeout=20)[0].decode(errors='replace')
if '-v' in os.environ.get('SHOW', '') or not ok:
    print(log[-2500:])
print('PASS' if ok else 'FAIL', 'repeats=%d' % repeats, 'pppd exit', p.returncode)
sys.exit(0 if ok else 1)
