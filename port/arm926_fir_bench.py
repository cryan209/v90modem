#!/usr/bin/env python3
"""Bit-exact RRC regression and ARM926 instruction-slot count.

Requires Unicorn 2, Clang with arm-none-eabi target, and ARM bare-metal
binutils. Run with the repo's Python venv; CLANG may override clang.
Counts emulated ARM instructions, NOT hardware cycles or real-time speed.
No modem, OS, or device is modified. The comparison retains the old loop.
"""
import os
from pathlib import Path
import random
import struct
import subprocess
import tempfile
from statistics import mean

from unicorn import Uc, UC_ARCH_ARM, UC_MODE_ARM, UC_HOOK_BLOCK
from unicorn.arm_const import (UC_CPU_ARM_926, UC_ARM_REG_R0, UC_ARM_REG_R1,
                               UC_ARM_REG_R2, UC_ARM_REG_R3, UC_ARM_REG_SP,
                               UC_ARM_REG_LR, UC_ARM_REG_PC)

PORT = Path(__file__).resolve().parent
SIZES = (1, 21, 97, 128)
REFERENCE = r'''
#include "v34_fixed.h"
static inline v34_fx_complex_t old_fir(const int32_t *c,
                                      const v34_fx_complex_t *h,int pos,int n) {
    int64_t ar=0, ai=0;
    for(int k=0;k<n;k++) {
        int p=pos-1-k;
        if(p<0) p+=n;
        ar+=(int64_t)c[k]*h[p].re;
        ai+=(int64_t)c[k]*h[p].im;
    }
    return (v34_fx_complex_t){(int32_t)(ar>>30),(int32_t)(ai>>30)};
}
#define WRAP(name, fn, n) void name(const int32_t *c, const v34_fx_complex_t *h, \
    int p, v34_fx_complex_t *out) { *out=fn(c,h,p,n); }
'''


def run():
    with tempfile.TemporaryDirectory(prefix="arm926-fir-") as tmp:
        work = Path(tmp)
        # Only declarations needed by unused inline helpers; no libm code is
        # linked or emulated. Keeps the integer kernel benchmark freestanding.
        (work / "math.h").write_text("#define M_PI 3.14159265358979323846\n"
                                    "double sin(double); double log2(double); "
                                    "long long llround(double);\n")
        (work / "bench.c").write_text(REFERENCE + "\n".join(
            f"WRAP(old{n},old_fir,{n})\nWRAP(new{n},v34_fx_fir,{n})" for n in SIZES))
        subprocess.run([os.environ.get("CLANG", "clang"), "--target=arm-none-eabi",
                        "-mcpu=arm926ej-s", "-marm", "-O3", "-ffreestanding",
                        "-I" + str(work), "-I" + str(PORT), "-c", "bench.c", "-o", "bench.o"],
                       cwd=work, check=True)
        subprocess.run(["arm-none-eabi-ld", "-Ttext=0x10000", "-e", "old97",
                        "bench.o", "-o", "bench.elf"], cwd=work, check=True)
        subprocess.run(["arm-none-eabi-objcopy", "-O", "binary", "bench.elf", "bench.bin"],
                       cwd=work, check=True)
        syms = {s.split()[-1]: int(s.split()[0], 16) for s in subprocess.check_output(
            ["arm-none-eabi-nm", "-n", "bench.elf"], cwd=work, text=True).splitlines() if " T " in s}
        cpu = Uc(UC_ARCH_ARM, UC_MODE_ARM)
        cpu.ctl_set_cpu_model(UC_CPU_ARM_926)
        cpu.mem_map(0x10000, 0x10000)
        cpu.mem_write(0x10000, (work / "bench.bin").read_bytes())
        cpu.mem_map(0x20000, 0x10000)
        count = 0

        def block(_cpu, _addr, size, _data):
            nonlocal count
            count += size // 4

        cpu.hook_add(UC_HOOK_BLOCK, block)
        rng = random.Random(381)
        total = 0
        for n in SIZES:
            results = {"old": [], "new": []}
            for _ in range(8):
                # Signed values, safely inside full 64-bit accumulation range.
                coeff = [rng.randint(-2**24, 2**24) for _ in range(n)]
                hist = [(rng.randint(-2**28, 2**28), rng.randint(-2**28, 2**28))
                        for _ in range(n)]
                cpu.mem_write(0x20000, struct.pack(f"<{n}i", *coeff))
                cpu.mem_write(0x21000, struct.pack(f"<{2*n}i", *(x for h in hist for x in h)))
                for pos in range(n):
                    expected = tuple(sum(coeff[k]*hist[(pos-1-k) % n][j]
                                         for k in range(n)) >> 30 for j in range(2))
                    for version in results:
                        count = 0
                        for reg, val in ((UC_ARM_REG_R0, 0x20000), (UC_ARM_REG_R1, 0x21000),
                                         (UC_ARM_REG_R2, pos), (UC_ARM_REG_R3, 0x22000),
                                         (UC_ARM_REG_SP, 0x2fff0), (UC_ARM_REG_LR, 0x1fff0)):
                            cpu.reg_write(reg, val)
                        cpu.emu_start(syms[f"{version}{n}"], 0x1fff0, count=5000)
                        assert cpu.reg_read(UC_ARM_REG_PC) == 0x1fff0, "kernel did not return"
                        actual = struct.unpack('<2i', cpu.mem_read(0x22000, 8))
                        assert actual == expected, (version, n, pos, actual, expected)
                        results[version].append(count)
                    total += 1
            old, new = mean(results["old"]), mean(results["new"])
            print(f"{n:3d} taps {len(results['old']):4d} exact pairs: {old:7.1f} -> {new:7.1f} "
                  f"ARM instruction slots ({100*(1-new/old):+.1f}% fewer); "
                  f"max {max(results['old'])} -> {max(results['new'])}")
            if n == 97:
                assert new < old, "97-tap kernel instruction count regressed"
        print(f"{total} input cases, all circular positions, both kernels bit-exact")


if __name__ == "__main__":
    run()
