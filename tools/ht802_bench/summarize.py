"""Compare completed txlevel_ab.sh and cx_call.py logs offline."""
import argparse
from collections import Counter
from pathlib import Path
import re
import sys


def apple(raw):
    log = raw.decode(errors="replace")
    attempts = re.split(r"(?m)^\[BENCH\] attempt \d+\r?$", log)[1:]
    if not attempts:
        raise ValueError("expected txlevel_ab.sh attempt markers")
    last = attempts[-1]
    rates = re.findall(r"startup complete after B1d \(upstream V\.34 (\d+) bps, "
                       r"downstream PCM (\d+) bps\)", last)
    up, down = rates[-1] if rates else (None, None)
    # Count the engine's restart once, excluding the parallel TRACE and warnings.
    retrains = len(re.findall(r"\[ME\] V\.9[02] analogue: .*; §9\.[57]\.2 retrain \d+", log))
    return dict(ppp="exact_echo_cookie=1" in last, down=down, up=up,
                attempts=len(attempts), silent=log.count("USB IN silent at start; resetting"),
                resets=log.count("usb reset ok"),
                burst=sum("TX bursts in " in a for a in attempts[:-1]),
                sit=sum("SIT before answer (misdial); redialling" in a for a in attempts[:-1]),
                retrains=retrains, incomplete="PPP verified:" not in last)


def valid_frame(frame):
    # RFC 1662 §§4.2, 4.3 and Appendix C.2, asynchronous PPP with default ACCM.
    data = bytearray()
    escape = False
    for b in frame:
        if b < 32:
            continue
        if escape:
            data.append(b ^ 32)
            escape = False
        elif b == 0x7d:
            escape = True
        else:
            data.append(b)
    if escape or len(data) < 4:
        return False
    fcs = 0xffff
    for b in data:
        fcs ^= b
        for _ in range(8):
            fcs = (fcs >> 1) ^ (0x8408 if fcs & 1 else 0)
    return fcs == 0xf0b8


def cx(raw):
    # Keep serial bytes intact. AT&V1 can describe a previous call after BUSY.
    dial = re.search(rb"\n\[ *[\d.]+\] >> ATDT\d+\n", raw)
    if not dial:
        raise ValueError("expected cx_call.py dial log (exclude probes)")
    call, *stats = re.split(rb"\n\[ *[\d.]+\] >> AT&V1\n", raw[dial.end():], 1)
    connect = re.search(rb"(?:^|[\r\n])CONNECT[^\r\n]*[\r\n]", call)
    payload = call[connect.end():] if connect else b""
    report = stats[0] if connect and stats else b""

    def field(name):
        match = re.search(name + rb"[^\r\n\d]*(\d+)", report, re.I)
        return int(match[1]) if match else None

    return dict(ppp=any(valid_frame(f) for f in payload.split(b"~")[1:-1]),
                flags=b"~" in payload, connected=bool(connect),
                down=field(b"LAST RX rate"), up=field(b"LAST TX rate"),
                local=field(b"Local Retrain"), remote=field(b"Remote Retrain"),
                incomplete=not stats or not stats[0].strip())


def summarize(name, rows):
    def total(key):
        return sum(r[key] or 0 for r in rows)

    def events(key):
        affected = sum(bool(r[key]) for r in rows)
        return f"{total(key)} on {affected} call" + ("" if affected == 1 else "s")

    print(f"{name}: {len(rows)} calls, PPP {total('ppp')}/{len(rows)}", end=" ")
    if name == "Apple":
        print("(exact echo)")
        print(f"  attempts {total('attempts')}, confirmed USB resets {total('resets')}, "
              f"silent-start reset requests {events('silent')}")
        print(f"  burst redials {events('burst')}, SIT redials {events('sit')}")
        print(f"  analogue retrains {events('retrains')}")
    else:
        print(f"(valid RX frame), CONNECT {total('connected')}, flags seen {total('flags')}")
        print("  resets/redials not performed by cx_call.py")
        print(f"  retrains local {total('local')}, remote {total('remote')}")
        for key in ('local', 'remote'):
            missing = sum(r['connected'] and r[key] is None for r in rows)
            if missing:
                print(f"  {key} retrain count unknown on {missing} connected calls")
    for key in ("down", "up"):
        counts = Counter(int(r[key]) for r in rows if r[key])
        rates = [f"{rate} x{n}" for rate, n in sorted(counts.items())]
        print(f"  {key} bps: {', '.join(rates) or '-'} (missing {len(rows)-sum(counts.values())})")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--apple", nargs="+", type=Path, required=True)
    parser.add_argument("--cx", nargs="+", type=Path, required=True)
    args = parser.parse_args()
    batches = {}
    seen = set()
    for name, paths, parse in (("Apple", args.apple, apple), ("CX93001", args.cx, cx)):
        rows = batches[name] = []
        for path in paths:
            try:
                if path.resolve() in seen:
                    parser.error(f"duplicate log: {path}")
                seen.add(path.resolve())
                row = parse(path.read_bytes())
            except (OSError, ValueError) as exc:
                parser.error(f"{path}: {exc}")
            if row["incomplete"]:
                print(f"warning: {path}: missing final report, included", file=sys.stderr)
            rows.append(row)
    if len(args.apple) != len(args.cx):
        print("warning: unequal batch sizes", file=sys.stderr)
    for name, rows in batches.items():
        summarize(name, rows)


if __name__ == "__main__":
    main()
