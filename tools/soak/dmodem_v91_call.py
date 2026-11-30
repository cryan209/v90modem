#!/usr/bin/env python3
"""dmodem_v91_call.py: one live V.91 call between D-Modem's dmodemd (the
caller, a foreign V.91 implementation) and our sip_v90_modem (the
answerer), over SIP/RTP on one Linux host, with no registrar: dmodemd
dials our answerer's SIP URI directly.  Runs where both are built (CT 128).

Rows (--row):
  baseline         V.91 data, LAPM, lines both ways byte-exact
  peer-retrain     D-Modem retrains 3 s into data (DSP_V91_RETRAIN=3000c);
                   we answer its INFO (8.4) and V.42 carries on
  our-retrain      we retrain 1.5 s into data (V91_TEST_RETRAIN_AFTER_MS);
                   D-Modem answers ours
  peer-escape      D-Modem sends nothing in V.91 (DSP_V91_MUTE=c); both
                   escape to V.34 (8.3) and reach V.34 data mode
  our-escape       we abandon V.91 start-up (V91_TEST_ESCAPE_AFTER_MS);
                   both escape to V.34 (8.3) and reach V.34 data mode
                   (the escape rows report their lines but are not graded on
                   them: plain V.34 against D-Modem's pump loses data with no
                   V.91 in the call at all -- see the v34 row)
  transparent      we request transparent mode (INFO bit 40); D-Modem
                   never grants it, so the call goes on at a PCM rate (8.7)
  transparent-cd   the same with bit 41: the call ends with no data mode
                   (8.7).  D-Modem hangs up as soon as it reads our INFO
                   rather than sending CP drn 0 (8.6); either path passes
  v34              control for the escape rows: D-Modem limited to V.34
                   (AT+MS=V34), so V.8 picks plain V.34 and no escape happens

Our side binds --ip (the host's LAN address by default; never a VPN's, see
docs/v91_conformance_audit.md).  Prints one result line, exit 0 on PASS.
"""
from __future__ import annotations

import argparse
import os
import pathlib
import re
import select
import signal
import subprocess
import sys
import time
import tty

ROWS = ("baseline", "peer-retrain", "our-retrain", "peer-escape",
        "our-escape", "transparent", "transparent-cd", "v34")


def open_raw(path: str) -> int:
    fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    tty.setraw(fd)
    return fd


def drain(fds: list[int], seconds: float = 0.5) -> dict[int, bytes]:
    out = {fd: b"" for fd in fds}
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        ready, _, _ = select.select(fds, [], [], 0.05)
        for fd in ready:
            try:
                out[fd] += os.read(fd, 65536)
            except (BlockingIOError, OSError):
                pass
    return out


def wait_for(fd: int, want: bytes, timeout: float, seen: bytes = b"") -> bytes:
    end = time.monotonic() + timeout
    while time.monotonic() < end and want not in seen:
        seen += drain([fd], 0.2)[fd]
    return seen


def lines_exact(src: int, dst: int, tag: str, count: int, interval: float) -> tuple[int, bytes]:
    """Send count numbered lines src -> dst; return (exact lines, all received)."""
    got = b""
    sent = []
    for i in range(count):
        line = f"{tag}-{i:03d}-0123456789abcdefghijklmnopqrstuvwxyz\r\n".encode()
        sent.append(line)
        os.write(src, line)
        got += drain([dst], interval)[dst]
    got += drain([dst], 3.0)[dst]
    return sum(1 for line in sent if line in got), got


def kill(proc: subprocess.Popen | None) -> None:
    if proc is None or proc.poll() is not None:
        return
    proc.send_signal(signal.SIGTERM)
    try:
        proc.wait(timeout=5)
    except subprocess.TimeoutExpired:
        proc.kill()
        proc.wait()


def lan_ip() -> str:
    out = subprocess.run(["hostname", "-I"], capture_output=True, text=True).stdout.split()
    return out[0] if out else "127.0.0.1"


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--row", choices=ROWS, default="baseline")
    ap.add_argument("--binary", default="./sip_v90_modem")
    ap.add_argument("--dmodemd", default="/root/D-Modem/build/dmodemd/dmodemd")
    ap.add_argument("--ip", default=None)
    ap.add_argument("--our-port", type=int, default=5098)
    ap.add_argument("--our-rtp", type=int, default=41980)
    ap.add_argument("--dm-port", type=int, default=5096)
    ap.add_argument("--dm-name", default="dmodem9")
    ap.add_argument("--lines", type=int, default=20)
    ap.add_argument("--out", required=True)
    args = ap.parse_args()

    out = pathlib.Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    ip = args.ip or lan_ip()
    our_env = dict(os.environ, VPCM_G711_TAP_DIR=str(out / "taps"))
    dm_env = dict(os.environ, SIP_PORT=str(args.dm_port))
    dm_env["SIP_LOGIN"] = "anonymous"   # no account: it dials our URI directly
    row = args.row
    if row == "peer-retrain":
        dm_env["DSP_V91_RETRAIN"] = "3000c"
    elif row == "our-retrain":
        our_env["V91_TEST_RETRAIN_AFTER_MS"] = "1500"
    elif row == "peer-escape":
        dm_env["DSP_V91_MUTE"] = "c"
    elif row == "our-escape":
        our_env["V91_TEST_ESCAPE_AFTER_MS"] = "700"
    elif row == "transparent":
        our_env["ME_V91_TRANSPARENT"] = "1"
    elif row == "transparent-cd":
        our_env["ME_V91_TRANSPARENT"] = "2"

    our_log = out / "ours.log"
    dm_log = out / "dmodemd.log"
    our_pty = str(out / "our-pty")
    dm_pty = "/dev/ttyDM" + re.sub(r"\D", "", args.dm_name)
    ours = dm = None
    verdict, detail = "FAIL", ""
    try:
        ours = subprocess.Popen(
            [os.path.abspath(args.binary), "--mode", "v91", "--bind-addr", ip,
             "--local-port", str(args.our_port), "--rtp-port", str(args.our_rtp),
             "--pty-link", our_pty, "--verbose"],
            stdout=open(our_log, "wb"), stderr=subprocess.STDOUT, env=our_env)
        dm = subprocess.Popen(
            [args.dmodemd, "-n", "-d", "3", args.dm_name],
            stdout=open(dm_log, "wb"), stderr=subprocess.STDOUT, env=dm_env, cwd=out)
        end = time.monotonic() + 10
        while time.monotonic() < end and not (os.path.exists(our_pty) and os.path.exists(dm_pty)):
            time.sleep(0.1)
        ofd, dfd = open_raw(our_pty), open_raw(dm_pty)
        drain([ofd, dfd], 1.0)
        setup = [b"ATZ\r", b"ATE0\r", b"ATX3\r"]
        if row == "v34":
            setup.append(b"AT+MS=V34\r")
        for cmd in setup:
            os.write(dfd, cmd)
            if b"OK" not in wait_for(dfd, b"OK", 3):
                raise RuntimeError(f"dmodemd did not answer {cmd!r}")
        os.write(dfd, f"ATDsip:v91@{ip}:{args.our_port}\r".encode())
        t0 = time.monotonic()
        dseen = wait_for(dfd, b"CONNECT", 90)
        oseen = wait_for(ofd, b"CONNECT", 5)
        ourtext = lambda: our_log.read_text(errors="replace")
        if row == "transparent-cd":
            # 8.7: neither modem may carry on; both hang up instead.
            dseen = wait_for(dfd, b"NO CARRIER", 30, dseen)
            log = ourtext()
            ours_cd = "transparent denied, cleardown" in log
            ok = (b"CONNECT" not in dseen and b"NO CARRIER" in dseen
                  and b"CONNECT" not in oseen and "V91 enter DATA" not in log)
            verdict = "PASS" if ok else "FAIL"
            detail = (f"D-Modem: {dseen.decode(errors='replace').split()!r}; "
                      f"ended by {'our CP drn 0' if ours_cd else 'the peer hanging up'}; "
                      f"entered data: {'V91 enter DATA' in log}")
            return 0 if ok else 1
        if b"CONNECT" not in dseen or b"CONNECT" not in oseen:
            raise RuntimeError(f"no CONNECT: dmodemd={dseen[-200:]!r} ours={oseen[-200:]!r}")
        dconn = re.search(rb"CONNECT[^\r\n]*", dseen).group().decode()
        oconn = re.search(rb"CONNECT[^\r\n]*", oseen).group().decode()
        if row in ("peer-retrain", "our-retrain"):
            drain([ofd, dfd], 14.0)          # the retrain and a full re-startup
        n1, _ = lines_exact(dfd, ofd, "D2O", args.lines, 0.15)
        n2, _ = lines_exact(ofd, dfd, "O2D", args.lines, 0.15)
        log = ourtext()
        datas = re.findall(r"V91 enter DATA: rate=(\d+)", log)
        checks = {}
        if row not in ("peer-escape", "our-escape"):
            checks["lines"] = n1 == args.lines and n2 == args.lines
        if row == "peer-retrain":
            checks["we answered its retrain"] = len(datas) >= 2
        elif row == "our-retrain":
            checks["we retrained"] = "V91 retrain #" in log and len(datas) >= 2
        elif row == "v34":
            checks["plain V.34"] = "V34 enter DATA" in log and not datas
        elif row in ("peer-escape", "our-escape"):
            checks["escaped to V.34"] = "V91 escape to V34" in log and not datas
            checks["V.34 data mode"] = "V34 enter DATA" in log
        elif row == "transparent":
            checks["data at a PCM rate"] = bool(datas) and "64000" not in datas
        ok = all(checks.values())
        verdict = "PASS" if ok else "FAIL"
        detail = (f"D-Modem '{dconn}', ours '{oconn}' after {time.monotonic() - t0:.1f} s; "
                  f"lines D->us {n1}/{args.lines}, us->D {n2}/{args.lines}; "
                  f"V91 data entries {datas}; "
                  + ", ".join(f"{k}: {'yes' if v else 'NO'}" for k, v in checks.items()))
        return 0 if ok else 1
    except Exception as exc:  # noqa: BLE001 -- one result line per call
        detail = str(exc)
        return 1
    finally:
        print(f"{row} {verdict} {detail} | logs {out}", flush=True)
        kill(dm)
        kill(ours)


if __name__ == "__main__":
    sys.exit(main())
