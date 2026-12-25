#!/usr/bin/env python3
"""Exercise actual ATH over separate command/data PTYs with a queued payload.

Uses the same v90_engine_peer media interface as engine_pair_test. Temporarily
pause the simulated bearer while admitting DTE bytes, then issue ATH before
the sender can transmit them. No bypass of the original modem/DSP/LAPM path.
"""
import argparse
import os
from pathlib import Path
import random
import re
import select
import struct
import subprocess
import tempfile
import time

ROOT = Path(__file__).resolve().parents[1]
FRAME = 160


def read_available(fd):
    chunks = []
    while True:
        try:
            b = os.read(fd, 65536)
            if not b:
                break
            chunks.append(b)
        except BlockingIOError:
            break
    return b"".join(chunks)


def write_all(fd, data, seconds=5):
    end = time.monotonic() + seconds
    while data:
        left = end - time.monotonic()
        if left <= 0 or not select.select([], [fd], [], left)[1]:
            raise RuntimeError("PTY write stalled")
        try:
            n = os.write(fd, data)
            data = data[n:]
        except BlockingIOError:
            pass


class Peer:
    def __init__(self, directory, side, mode, alaw, compression, release, classic=False):
        self.log = directory / f"{side}.log"
        self.f = self.log.open("wb")
        ctrl = directory / f"{side}.ctrl"
        data = directory / f"{side}.data"
        env = dict(os.environ, ME_MEDIA_CLOCK="1", ME_MODE="v22" if mode == "v22bis" else mode,
                   ME_LAPM_ORDERLY_RELEASE="1" if release else "0",
                   V42_FRAME_LOG="1")
        if side == "caller" and mode == "v90":
            env["ME_V90_ROLE"] = "analogue"
        if mode == "v90" and side == "answerer":
            env["ME_V90_ROLE"] = "digital"
        self.classic = classic
        cmd = [str(ROOT / "v90_engine_peer"), str(ctrl)]
        if not classic:
            cmd += ["--data-pty", str(data)]
        if side == "caller":
            cmd.append("--call")
        if alaw:
            cmd.append("--alaw")
        self.proc = subprocess.Popen(cmd, cwd=ROOT, env=env,
                                     stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                     stderr=self.f)
        self.ctrl = self.data = None
        self.ctrl_rx = bytearray()
        self.data_rx = bytearray()
        for path, attr in ((ctrl, "ctrl"),) if classic else ((ctrl, "ctrl"), (data, "data")):
            end = time.monotonic() + 10
            while time.monotonic() < end:
                try:
                    setattr(self, attr, os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK))
                    break
                except FileNotFoundError:
                    if self.proc.poll() is not None:
                        raise RuntimeError(f"peer exited: {side}")
                    time.sleep(.01)
            if getattr(self, attr) is None:
                raise RuntimeError(f"no PTY: {path}")
        if classic:
            self.data = self.ctrl
        self.command(b"AT")
        if compression == "none":
            self.command(b"AT+DS=0")
        elif compression == "v44":
            self.command(b"AT+DS44=3")
        else:
            self.command(b"AT+DS=3")

    def poll(self):
        self.ctrl_rx.extend(read_available(self.ctrl))
        if not self.classic:
            self.data_rx.extend(read_available(self.data))

    def command(self, cmd):
        self.poll()
        mark = len(self.ctrl_rx)
        write_all(self.ctrl, cmd + b"\r")
        end = time.monotonic() + 3
        while time.monotonic() < end:
            self.poll()
            tail = self.ctrl_rx[mark:]
            if b"OK" in tail:
                return
            if b"ERROR" in tail:
                break
            time.sleep(.01)
        raise RuntimeError(f"AT response: {cmd!r}: {self.ctrl_rx[mark:]!r}")

    def step(self, rx):
        self.proc.stdin.write(struct.pack("<H", FRAME) + rx)
        self.proc.stdin.flush()
        tx = self.proc.stdout.read(FRAME)
        if len(tx) != FRAME:
            raise RuntimeError("peer frame pipe closed")
        return tx

    def close(self):
        if self.proc.poll() is None:
            self.proc.stdin.close()
            try:
                self.proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                self.proc.kill()
                self.proc.wait(timeout=5)
        for fd in {self.ctrl, self.data}:
            if fd is not None:
                os.close(fd)
        self.f.close()


def run(directory, mode, alaw, compression, case, classic_caller=False, initiator="caller"):
    peers = []
    try:
        for side in ("caller", "answerer"):
            peers.append(Peer(directory, side, mode, alaw, compression,
                              release=True, classic=classic_caller and side == "caller"))
        caller, answer = peers
        sender, receiver = (caller,answer) if initiator == "caller" else (answer,caller)
        assert not classic_caller or initiator == "caller"
        tx = [bytes([0xd5 if alaw else 0xff]) * FRAME] * 2

        def pump(n=1):
            nonlocal tx
            for _ in range(n):
                tx = [caller.step(tx[1]), answer.step(tx[0])]
                for p in peers:
                    p.poll()

        for _ in range(60 * 50):
            pump()
            if all(b"CONNECT" in p.ctrl_rx for p in peers):
                break
        else:
            raise AssertionError("no CONNECT")
        # Deterministic full-octet payload. Pause the media while the
        # DTE reader accepts it; no I-frame can be sent during this wait.
        payload = random.Random(0x42).randbytes(16384)
        if case != "empty":
            # The DTE ring holds 8191 bytes. Move four chunks into the
            # much larger engine ring, pumping only one 20 ms frame each.
            for off in range(0,len(payload),4096):
                write_all(sender.data, payload[off:off+4096])
                time.sleep(.10)
                if off + 4096 < len(payload):
                    pump(1)
            assert len(receiver.data_rx) < len(payload), "already transferred before ATH"
        else:
            payload = b""
        if classic_caller:
            # Hayes guard times are wall-clock at the DTE. Keep the line
            # paused, so +++ does not accidentally let the queue drain.
            time.sleep(1.15)
            sender.poll()
            mark = len(sender.ctrl_rx)
            write_all(sender.ctrl,b"+++")
            end = time.monotonic() + 3
            while time.monotonic() < end:
                sender.poll()
                if b"OK" in sender.ctrl_rx[mark:]:
                    break
                time.sleep(.01)
            else:
                raise AssertionError("classic caller did not enter command mode")
        sender.command(b"ATH")
        if case == "force":
            sender.command(b"ATH")
        for frame in range(35 * 50):
            pump()
            if b"NO CARRIER" in receiver.ctrl_rx:
                break
            if frame % 8 == 0:
                time.sleep(.001)
        # Allow all residual DTE output to be consumed before grading.
        pump(20)
        c = sender.log.read_text(errors="replace")
        a = receiver.log.read_text(errors="replace")
        assert "V.42 LAPM connected" in c and "V.42 LAPM connected" in a
        if compression == "v44":
            assert "XID negotiated: V.44 P0=3" in c and "XID negotiated: V.44 P0=3" in a
        elif compression == "none":
            assert "XID negotiated: V.42bis P0=0" in c and "XID negotiated: V.42bis P0=0" in a
        else:
            assert "XID negotiated: V.42bis P0=3" in c and "XID negotiated: V.42bis P0=3" in a
        assert "V.42 LAPM orderly release: draining" in c
        assert b"NO CARRIER" not in sender.ctrl_rx, sender.ctrl_rx
        if case == "force":
            assert "TX drained; transmitting DISC" not in c, c[-4000:]
            assert "V.42 LAPM DISC confirmed" not in c
            assert "orderly release superseded by immediate hangup" in c
            assert "SIP disconnected:" in c
        elif case == "stalled":
            assert "V.42 LAPM drain timed out; releasing bearer" in c, c[-4000:]
            assert "TX drained; transmitting DISC" not in c
            assert 0 < len(receiver.data_rx) < len(payload)
            assert payload.startswith(receiver.data_rx)
        else:
            assert receiver.data_rx == payload, (len(receiver.data_rx), len(payload))
            assert b"NO CARRIER" in receiver.ctrl_rx, receiver.ctrl_rx
            assert "V.42 LAPM TX drained; transmitting DISC" in c, c[-4000:]
            assert "V.42 LAPM DISC confirmed" in c, c[-4000:]
            assert "V.42 LAPM peer DISC answered with UA" in a, a[-4000:]
            assert "tx U DISC" in c and "rx U UA" in c
            assert c.index("TX drained; transmitting DISC") < c.index("tx U DISC")
            assert c.index("tx U DISC") < c.index("DISC confirmed")
        m = re.search(r"draining DTE and I frames \(DTE=(\d+) engine=(\d+)\)", c)
        print(f"PASS {initiator} {mode} {'A' if alaw else 'mu'} {compression} {case}: "
              f"{len(receiver.data_rx)}/{len(payload)} bytes received, "
              f"ATH pending={m.groups() if m else 'unknown'}, "
              f"{(frame+1)*.020:.2f}s after ATH")
        if case == "queued":
            assert m and int(m[1]) > 0 and int(m[2]) > 0, "ATH did not exercise both input queues"
    finally:
        for p in peers:
            p.close()


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--mode", choices=("v22bis", "v34", "v90"), default="v34")
    p.add_argument("--alaw", action="store_true")
    p.add_argument("--compression", choices=("none", "v42bis", "v44"), default="v42bis")
    p.add_argument("--case", choices=("queued", "empty", "force", "stalled"), default="queued")
    p.add_argument("--classic-caller", action="store_true")
    p.add_argument("--initiator", choices=("caller","answerer"), default="caller")
    p.add_argument("--logs", type=Path)
    args = p.parse_args()
    if args.logs:
        args.logs.mkdir(parents=True, exist_ok=False)
        run(args.logs, args.mode, args.alaw, args.compression, args.case, args.classic_caller,args.initiator)
    else:
        with tempfile.TemporaryDirectory(prefix="lapm-release-") as tmp:
            run(Path(tmp), args.mode, args.alaw, args.compression, args.case, args.classic_caller,args.initiator)


if __name__ == "__main__":
    main()
