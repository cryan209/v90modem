#!/usr/bin/env python3
"""Compare the actual digital TX codewords from first and retrained V.92 attempts.

Use only a complete, single-call G.711 tap from the native Courier fixture.
Trace boundaries are block-quantized, so fit alignment on a short prefix and
measure a disjoint held-out interior. Never align on the received data or
modify either waveform. Report evidence, not a conformance verdict.
"""
import argparse
import json
import re
from pathlib import Path

# The engine trace changes at 20 ms processing boundaries. Leave at least
# one block on either side of the interior, including the alignment search.
BLOCK = 160
PHASES = ("TRN1d", "DIL", "TRN2d")


def capture(path):
    raw = path.read_bytes()
    status = json.loads(path.with_suffix(path.suffix + ".status.json").read_text())
    if (status.get("state") != "complete" or status.get("error") != 0
            or status.get("rejected_bytes") != 0
            or status.get("offered_bytes") != len(raw)
            or status.get("accepted_bytes") != len(raw)
            or status.get("written_bytes") != len(raw)):
        raise ValueError("Incomplete or inconsistent G.711 transmit tap")
    return raw


def attempts(log):
    marks = list(re.finditer(r"\[TRACE \+(\d+)ms\] V90 tx stage -> (\S+)", log))
    result = []
    current = None
    count = 0
    for pos, mark in enumerate(marks):
        start, phase = int(mark[1])*8, mark[2]
        if phase == "Sd":
            count += 1
            current = {"number": count, "start": mark.start(), "phases": {}}
        if current is None:
            continue
        if phase in PHASES and pos+1 < len(marks):
            current["phases"].setdefault(phase, (start, int(marks[pos+1][1])*8))
        elif phase == "DATA":
            # A new Sd without DATA is a failed attempt. A later rate
            # renegotiation without Sd is not a new training attempt.
            length = re.search(r"CPt accepted; TRN2d \((\d+) mapped symbols",
                               log[current["start"]:mark.start()])
            if length and all(p in current["phases"] for p in PHASES):
                current["trn2d"] = int(length[1])
                result.append(current)
            current = None
    return result


def compare(raw, first, second, limit=None):
    a, ae = first
    b, be = second
    n = min(ae-a, be-b, limit if limit is not None else len(raw)) - 4*BLOCK
    if n < 64 or min(a, b) < 0 or max(ae, be) > len(raw):
        raise ValueError("Training phase outside tap or too short")
    a += 2*BLOCK
    b += 2*BLOCK
    fit = min(4096, n//3)
    prefix = raw[a:a+fit]
    def score(offset):
        y = raw[b+offset:b+offset+fit]
        return sum(x == z for x, z in zip(prefix, y))
    scores = [(score(off), -abs(off), off) for off in range(-BLOCK, BLOCK+1)]
    best, _, off = max(scores)
    x = raw[a+fit:a+n]
    y = raw[b+off+fit:b+off+n]
    return {"alignment_samples": off, "fit_matches": best, "fit_samples": fit,
            "held_out_matches": sum(m == z for m, z in zip(x,y)),
            "held_out_samples": len(x)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("call", type=Path, help="native fixture output directory")
    parser.add_argument("--tap", type=Path, help="complete TX tap (default call/taps/live-tx.g711)")
    args = parser.parse_args()
    log = (args.call / "engine.log").read_text()
    raw = capture(args.tap or args.call / "taps" / "live-tx.g711")
    a = attempts(log)
    if len(a) < 2:
        parser.error("Need two complete Phase 3/4 attempts in a single call")
    # TRN2d trace can extend through SUVd/CPd, so bound the measurement
    # by the actual lengths printed by the transmitter, not the next trace.
    for other in a[1:]:
        report = {p: compare(raw, a[0]["phases"][p], other["phases"][p],
                             min(a[0]["trn2d"], other["trn2d"]) if p == "TRN2d" else None)
                  for p in PHASES}
        print(json.dumps({"attempt": other["number"], "compared_to": a[0]["number"],
                          "phases": report}, sort_keys=True))



if __name__ == "__main__":
    main()
