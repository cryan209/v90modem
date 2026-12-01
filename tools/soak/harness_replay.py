#!/usr/bin/env python3
"""harness_replay.py: replay what a D-Modem harness heard on a live call.

half_sip_call.py records the harness's line both ways (line-rx.g711: the
network into the harness; line-tx.g711: the harness out).  This feeds
line-rx.g711 back into a fresh half_<peer> harness, 160 samples a tick
exactly as the bridge does, after the same ATZ / --at / ATD, and writes
what the harness sends (u-law) to <out>, its DTE output to <out>.dte and
its stdout to <out>.log.  Nothing answers it, so it is only faithful while
the peer does what it did live: check by correlating <out> against the
call's line-tx.g711.  The HSF's start-up timing varies by a few samples
from run to run; --shift moves the recording against it.

Run it from the harness's directory (D-Modem's build/dsp/test):

  harness_replay.py --harness ./half_hsf --at 'ATX3;AT+MS=V90' \\
      --shift 135 --post 'ATH;AT#UD' /root/live/c1/line-rx.g711 /tmp/rep.g711

--post sends AT commands after the recording and 10 s of silence.  Conexant
modems (HSF) answer AT#UD with V.250-style diagnostic tags: 31 is the rate
renegotiations, 32 the retrains this modem requested, 33 the retrains it
granted the far end (see docs/dmodem_interop.md).
"""
import argparse
import audioop
import os
import re
import subprocess
import sys

ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
ap.add_argument('rx', help="the call's line-rx.g711 (u-law, network -> harness)")
ap.add_argument('out', help='u-law file for the harness output')
ap.add_argument('--harness', required=True)
ap.add_argument('--at', default='ATX3;AT+MS=V90', help='set-up commands, ;-separated')
ap.add_argument('--shift', type=int, default=0,
                help='>0: that many silent samples before the recording; <0: drop that many')
ap.add_argument('--post', default='', help='AT commands after the recording, ;-separated')
args = ap.parse_args()

SILENCE = b'\xff' * 160
# The harness's line is fds 3 and 4: the pipes must land above 4, or
# dup2() in the child overwrites one end with the other.
_hold = [os.open(os.devnull, os.O_RDONLY) for _ in range(4)]
r3, w3 = os.pipe()
r4, w4 = os.pipe()


def child_fds():
    os.dup2(r3, 3)
    os.dup2(w4, 4)
    for fd in (r3, w4, w3, r4):
        if fd > 4:
            os.close(fd)


proc = subprocess.Popen([args.harness], preexec_fn=child_fds, close_fds=False,
                        stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
os.close(r3)
os.close(w4)
log = open(args.out + '.log', 'wb')
pty = None
while pty is None:
    line = proc.stdout.readline()
    if not line:
        sys.exit('harness ended before its pty: see %s.log' % args.out)
    log.write(line)
    m = re.search(rb'created \w+: (\S+)', line)
    if m:
        pty = m.group(1).decode()
os.set_blocking(proc.stdout.fileno(), False)
dte = os.open(pty, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
dte_out = open(args.out + '.dte', 'wb')


def tick(frame):
    """one 20 ms frame through the harness; its 160 samples out"""
    os.write(w3, audioop.ulaw2lin(frame, 2))
    out = b''
    while len(out) < 320:
        chunk = os.read(r4, 320 - len(out))
        if not chunk:
            sys.exit('harness line closed')
        out += chunk
    return audioop.lin2ulaw(out, 2)


def drain():
    got = b''
    try:
        got = os.read(dte, 4096)
        dte_out.write(got)
    except BlockingIOError:
        pass
    try:
        log.write(proc.stdout.read() or b'')
    except (BlockingIOError, TypeError):
        pass
    return got


def command(c, ticks=100):
    """an AT command on silence, as the bridge sends it before the call is up"""
    os.write(dte, (c + '\r').encode())
    got = b''
    for _ in range(ticks):
        tick(SILENCE)
        got += drain()
        if b'OK' in got or b'ERROR' in got:
            break
    return got


for c in ['ATZ'] + [c for c in args.at.split(';') if c]:
    if b'OK' not in command(c):
        sys.exit('%s: no OK' % c)
os.write(dte, b'ATD\r')
data = open(args.rx, 'rb').read()
data = b'\xff' * args.shift + data if args.shift >= 0 else data[-args.shift:]
with open(args.out, 'wb') as tx:
    for i in range(0, len(data) - 159, 160):
        tx.write(tick(data[i:i + 160]))
        drain()
if args.post:
    for _ in range(500):
        tick(SILENCE)
        drain()
    for c in args.post.split(';'):
        command(c, 150)
proc.kill()
dte_out.close()
sys.stdout.write(open(args.out + '.dte', 'rb').read().decode(errors='replace'))
