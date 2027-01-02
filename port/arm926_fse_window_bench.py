#!/usr/bin/env python3
"""Real V.90 T/3 FSE input-window kernel, ARM926 instruction-slot benchmark.

Requires Unicorn 2, Clang and ARM bare-metal binutils. Counts instructions,
not cycles; uses independent integer sample interpolation as the oracle.
Set ARM_CPU=arm7tdmi for the ARMv4T instruction-count comparison.
"""
import os
from pathlib import Path
import random
import struct
import subprocess
import tempfile
from statistics import mean

from unicorn import Uc, UC_ARCH_ARM, UC_MODE_ARM, UC_HOOK_BLOCK
from unicorn.arm_const import (UC_CPU_ARM_926, UC_CPU_ARM_TI925T, UC_ARM_REG_R0, UC_ARM_REG_R1,
                               UC_ARM_REG_R2, UC_ARM_REG_SP, UC_ARM_REG_LR,
                               UC_ARM_REG_PC)

PORT = Path(__file__).resolve().parent
ARCH = os.environ.get("ARM_CPU", "arm926ej-s")
MODELS = {"arm926ej-s": UC_CPU_ARM_926, "arm7tdmi": UC_CPU_ARM_TI925T}
SRC = r'''
#define V34_FX_NO_LIBM
#include "v34_fixed.h"
typedef struct { int64_t index, count; int32_t frac, n, conj; } args_t;
#define SIZE 131072
void old(const args_t *a, const v34_fx_complex_t *h, v34_fx_complex_t *out)
{
    for (int k=0; k<a->n; k++) {
        out[k] = v34_fx_ring_get_frac(h, a->index+k, a->frac, a->count, SIZE, SIZE-1);
        if (a->conj) out[k].im = -out[k].im;
    }
}
void new(const args_t *a, const v34_fx_complex_t *h, v34_fx_complex_t *out)
{
    v34_fx_ring_window(out,h,a->index,a->frac,a->count,SIZE,SIZE-1,a->n,a->conj);
}
'''


def run():
    with tempfile.TemporaryDirectory(prefix="arm926-window-") as tmp:
        p = Path(tmp)
        (p / "bench.c").write_text(SRC)
        subprocess.run([os.environ.get("CLANG", "clang"), "--target=arm-none-eabi",
                        "-mcpu="+ARCH, "-marm", "-O3", "-ffreestanding",
                        "-I"+str(PORT), "-c", "bench.c", "-o", "bench.o"], cwd=p, check=True)
        subprocess.run(["arm-none-eabi-ld", "-Ttext=0x10000", "-e", "old",
                        "bench.o", "-o", "bench.elf"], cwd=p, check=True)
        subprocess.run(["arm-none-eabi-objcopy", "-O", "binary", "bench.elf",
                        "bench.bin"], cwd=p, check=True)
        syms = {l.split()[-1]: int(l.split()[0],16) for l in subprocess.check_output(
            ["arm-none-eabi-nm","-n","bench.elf"], cwd=p, text=True).splitlines() if " T " in l}
        u=Uc(UC_ARCH_ARM,UC_MODE_ARM)
        u.ctl_set_cpu_model(MODELS[ARCH])
        print(f"Target {ARCH}")
        u.mem_map(0x10000,0x10000)
        u.mem_write(0x10000,(p/"bench.bin").read_bytes())
        u.mem_map(0x20000,0x120000)
        size=131072
        rng=random.Random(1302)
        hist=[(rng.randint(-2**29,2**29),rng.randint(-2**29,2**29)) for _ in range(size)]
        u.mem_write(0x30000,struct.pack(f"<{2*size}i",*(v for h in hist for v in h)))
        slots=0
        def block(_cpu,_addr,nbytes,_data):
            nonlocal slots
            slots+=nbytes//4
        u.hook_add(UC_HOOK_BLOCK,block)
        results={}
        for n in (1,21,41):
            for count in (17, size+100, 2**33+100):
                for index in (count-80,count-50,count-n,count-n+1,count-1,count,
                              count-size-1,count-size,count-size+1,
                              (count//size)*size-n//2, -2,0):
                    for frac in (-131073,-65536,-32001,-1,0,6,7,32768,65535,65536,131071):
                        for conj in (0,1):
                            whole,f=divmod(frac,65536)
                            start=index+whole
                            interp=f>6
                            status=("contiguous" if start>=0 and start>=count-size
                                    and start<=count-n-interp
                                    and start%size<=size-n-interp else "edge")
                            def get(i):
                                return hist[i%size] if max(0,count-size)<=i<count else (0,0)
                            expected=[]
                            for k in range(n):
                                a,b=get(start+k),get(start+k+1)
                                x,y=(a[j]+((f*(b[j]-a[j]))>>16) if interp else a[j]
                                     for j in (0,1))
                                expected.extend((x,-y if conj else y))
                            u.mem_write(0x20000,struct.pack("<qqiii",index,count,frac,n,conj))
                            for ver in ("old","new"):
                                slots=0
                                for reg,val in ((UC_ARM_REG_R0,0x20000),(UC_ARM_REG_R1,0x30000),
                                                (UC_ARM_REG_R2,0x21000),(UC_ARM_REG_SP,0x2fff0),
                                                (UC_ARM_REG_LR,0x1fff0)):
                                    u.reg_write(reg,val)
                                u.emu_start(syms[ver],0x1fff0,count=20000)
                                assert u.reg_read(UC_ARM_REG_PC)==0x1fff0
                                got=struct.unpack(f"<{2*n}i",u.mem_read(0x21000,8*n))
                                assert got==tuple(expected),(ver,n,count,index,frac,conj)
                                results.setdefault((n,status,ver),[]).append(slots)
        total=0
        for (n,status,ver),a in results.items():
            if ver!="old": continue
            b=results[n,status,"new"]
            total+=len(a)
            if n in (21,41) and status=="contiguous":
                assert mean(b)<mean(a), "window kernel instruction count regressed"
            print(f"{n:2d} taps {status:10s} {len(a):4d} exact pairs: {mean(a):.1f} -> "
                  f"{mean(b):.1f} slots ({100*(1-mean(b)/mean(a)):+.1f}% fewer); "
                  f"max {max(a)} -> {max(b)}")
        print(f"PASS: {total} windows against independent oracle")

if __name__=="__main__":
    run()
