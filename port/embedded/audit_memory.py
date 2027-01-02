#!/usr/bin/env python3
"""Inventory linked ARM32 RAM and byte-identical immutable ELF objects.

No address-identity assumptions: duplicates are candidates, not a claim
that a compiler can automatically merge every object safely.
"""
import argparse
from collections import defaultdict
import hashlib
from pathlib import Path
import struct
import subprocess

p = argparse.ArgumentParser(description=__doc__)
p.add_argument("elf", type=Path)
p.add_argument("--tool-prefix", default="arm-none-eabi-")
p.add_argument("--heap-high", type=int, help="Maximum measured newlib arena bytes")
p.add_argument("--minimum", type=int, default=64, help="Minimum duplicate object size")
p.add_argument("--top", type=int, default=25)
a = p.parse_args()
raw = a.elf.read_bytes()
if raw[:6] != b"\x7fELF\x01\x01":
    p.error("expected little-endian ELF32")
phoff = struct.unpack_from("<I", raw, 28)[0]
phentsize, phnum = struct.unpack_from("<HH", raw, 42)
loads = []
for i in range(phnum):
    typ, off, addr, _, filesz, _, _, _ = struct.unpack_from("<8I", raw, phoff + i*phentsize)
    if typ == 1:
        loads.append((addr, addr + filesz, off))
symbols = []
for line in subprocess.check_output(
        [a.tool_prefix + "nm", "-S", "--size-sort", str(a.elf)], text=True).splitlines():
    fields = line.split(maxsplit=3)
    if len(fields) != 4:
        continue
    addr, size, typ, name = fields
    symbols.append((int(addr, 16), int(size, 16), typ, name))
size = subprocess.check_output([a.tool_prefix+"size", str(a.elf)], text=True)
print(size.rstrip())
text_bytes, data_bytes, bss_bytes = map(int, size.splitlines()[-1].split()[:3])
linked = text_bytes+data_bytes+bss_bytes
heaps = [n for _, n, typ, name in symbols if name == "heap" and typ in "bB"]
if len(heaps) == 1:
    writable = data_bytes+bss_bytes-heaps[0]
    print("Reserved heap:", heaps[0], "nonheap linked bytes:", linked-heaps[0])
    print("Static writable bytes excluding heap:", writable,
          "code/read-only bytes:", text_bytes)
    if a.heap_high is not None:
        print("Estimated working RAM (writable + arena high-water, before stack):",
              writable+a.heap_high)
        print("Estimated live footprint before stack/padding:", linked-heaps[0]+a.heap_high)
print("\nLargest writable symbols (bytes):")
for addr, n, typ, name in sorted(symbols, key=lambda x: -x[1]):
    if typ in "bBdD" and n >= 4096:
        print(f"{n:10,d}  {name}")
groups = defaultdict(dict)
for addr, n, typ, name in symbols:
    if typ not in "rR" or n < a.minimum:
        continue
    for lo, hi, off in loads:
        if lo <= addr and addr+n <= hi:
            digest = hashlib.sha256(raw[off+addr-lo:off+addr-lo+n]).hexdigest()
            groups[(n, digest)][addr] = name
            break
dups = [(n*(len(rows)-1), n, rows) for (n, _), rows in groups.items()
        if len(rows) > 1]
dups.sort(key=lambda x: -x[0])
print(f"\nByte-identical read-only symbol groups (>= {a.minimum} bytes):")
for savings, n, rows in dups[:a.top]:
    print(f"{savings:10,d}  {n:,} x {len(rows)}: " + ", ".join(rows.values()))
print("Candidate duplicate bytes (excludes same-address aliases):",
      sum(row[0] for row in dups))
