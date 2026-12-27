#!/usr/bin/env python3
"""Compare SmartLink Phase-4 GPA input against our pre-LAPM ASCII bit dump.

Input is one byte per already-scrambled bit from P4BITS_FILE. V.92 §6.3
uses the V.34 originating GPA polynomial (5 and 23 bit delays).
Require unique high-entropy exact anchors at multiple positions; if the
offset changes, do not report a misleading single aligned BER.
"""
import argparse
import collections
import json
from pathlib import Path


def descramble(raw):
    """GPA inverse; initialize delay register to zero at B1u."""
    reg = 0
    out = bytearray()
    for value in raw:
        bit = value & 1
        out.append(48 + (bit ^ ((reg >> 4) & 1) ^ ((reg >> 22) & 1)))
        reg = ((reg << 1) | bit) & 0x7fffff
    return bytes(out)


def compare(source, rx, frame_bits, step=8192):
    if frame_bits < 1 or step < 64:
        raise ValueError("frame bits must be positive and step >= 64")
    if set(source) - {48, 49} or set(rx) - {48, 49}:
        raise ValueError("expected binary ASCII streams")
    anchors = []
    # Exclude repetitive flags/B1u and repeated payload retransmissions.
    # Search several nearby anchors at each sampling point so occasional
    # bit errors don't obscure an otherwise strong match.
    for i in range(0, len(rx) - 64, step):
        for j in range(i, min(i + 1024, len(rx) - 63), 64):
            key = rx[j:j+64]
            if not 16 <= key.count(b'1') <= 48:
                continue
            p = source.find(key)
            if p >= 0 and source.find(key, p + 1) < 0:
                anchors.append((j, p-j))
                break
    counts = collections.Counter(offset for _, offset in anchors)
    report = {"source_bits": len(source), "rx_bits": len(rx),
              "unique_anchors": len(anchors), "offset_counts": dict(counts)}
    if len(anchors) < 3 or anchors[-1][0] - anchors[0][0] < step:
        report["status"] = "insufficient unique anchors"
        return report
    if len(counts) != 1:
        report["status"] = "multiple offsets; inspect for slips/restarts"
        report["offset_runs"] = [[j, o] for n, (j, o) in enumerate(anchors)
                                 if n == 0 or anchors[n-1][1] != o]
        return report
    offset = anchors[0][1]
    first = max(0, -offset)
    stop = min(len(rx), len(source)-offset)
    first += (-first) % frame_bits
    stop -= stop % frame_bits
    # Only compare complete frames in the intersection; keep per-frame
    # distribution to distinguish many small errors from burst losses.
    histogram = collections.Counter()
    bins = []
    errors = total = 0
    bucket = [0, 0]
    for pos in range(first, stop, frame_bits):
        n = sum(a != b for a, b in zip(rx[pos:pos+frame_bits],
                  source[pos+offset:pos+offset+frame_bits]))
        histogram[n] += 1
        errors += n
        total += frame_bits
        bucket[0] += n
        bucket[1] += frame_bits
        if bucket[1] >= 40000:
            bins.append(bucket)
            bucket = [0, 0]
    if bucket[1]:
        bins.append(bucket)
    lo, hi = anchors[0][0], anchors[-1][0]+64
    bracket_errors = sum(a != b for a, b in zip(rx[lo:hi],
                               source[lo+offset:hi+offset]))
    report.update(status="aligned", offset=offset, compared_bits=total,
                  incorrect_bits=errors, ber=errors/total if total else None,
                  frames_with_errors=sum(v for k,v in histogram.items() if k),
                  frame_error_histogram=dict(sorted(histogram.items())),
                  errors_per_approximately_one_second=bins,
                  first_anchor=lo, last_anchor=anchors[-1][0],
                  anchor_bracket_bits=hi-lo,
                  anchor_bracket_errors=bracket_errors,
                  anchor_bracket_ber=bracket_errors/(hi-lo))
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("rx", type=Path)
    parser.add_argument("--frame-bits", type=int, required=True)
    args = parser.parse_args()
    source = descramble(args.source.read_bytes())
    rx = b"".join(args.rx.read_bytes().split())
    report = compare(source, rx, args.frame_bits)
    print(json.dumps(report, indent=2))
    if report["status"] != "aligned":
        raise SystemExit(1)


if __name__ == "__main__":
    main()
