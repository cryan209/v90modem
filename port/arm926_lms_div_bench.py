#!/usr/bin/env python3
"""Exact shared-denominator NLMS on emulated ARM926.
Requires Clang, ARM binutils, Unicorn 2, and ARM EABI libgcc.a
(ARM_LIBGCC environment variable). Uses actual EABI division helpers,
counts executed ARM instruction slots, not elapsed device cycles.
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
                               UC_ARM_REG_R2, UC_ARM_REG_SP, UC_ARM_REG_LR,
                               UC_ARM_REG_PC)

PORT=Path(__file__).resolve().parent
SRC=r'''
#define V34_FX_NO_LIBM
#include "v34_fixed.h"
typedef struct { int64_t energy; int32_t n, er, ei, mu, shift; } args_t;
void FUNC(const args_t *a, const v34_fx_complex_t *ring, v34_fx_acc_t *acc)
{
    v34_fx_lms_update(acc,ring,a->n,a->er,a->ei,a->mu,a->energy,a->shift);
}
#if V34_FX_RECIP_DIV
void quotient(const int64_t *a, int64_t *out)
{
    uint64_t d=(uint64_t)a[1];
    *out=v34_fx_div_recip(a[0],d,UINT64_MAX/d);
}
#endif
'''
STUB=r'''
/* Positive denominators only; a call to the divide-by-zero/raise path
 * must fail visibly rather than return a plausible quotient. */
void raise(void) { __builtin_trap(); }
void abort(void) { __builtin_trap(); }
'''

def div_trunc(v,d):
    return (-1 if v<0 else 1)*(abs(v)//d)

def run():
    with tempfile.TemporaryDirectory(prefix="arm926-lms-") as tmp:
        p=Path(tmp)
        (p/"bench.c").write_text(SRC)
        (p/"stub.c").write_text(STUB)
        cc=[os.environ.get("CLANG","clang"),"--target=arm-none-eabi",
            "-mcpu=arm926ej-s","-marm","-O3","-ffreestanding","-I"+str(PORT)]
        for i,name in enumerate(("old","new")):
            flags=["-DV34_FX_RECIP_DIV=0"] if i==0 else []
            subprocess.run(cc+flags+["-DFUNC="+name,
                                     "-c","bench.c","-o",name+".o"],cwd=p,check=True)
        subprocess.run(cc+["-c","stub.c","-o","stub.o"],cwd=p,check=True)
        subprocess.run(["arm-none-eabi-ld","-Ttext=0x10000","-e","old",
                        "old.o","new.o","stub.o",os.environ["ARM_LIBGCC"],
                        "-o","bench.elf"],cwd=p,check=True)
        subprocess.run(["arm-none-eabi-objcopy","-O","binary","bench.elf",
                        "bench.bin"],cwd=p,check=True)
        syms={l.split()[-1]:int(l.split()[0],16) for l in subprocess.check_output(
            ["arm-none-eabi-nm","-n","bench.elf"],cwd=p,text=True).splitlines() if " T " in l}
        u=Uc(UC_ARCH_ARM,UC_MODE_ARM)
        u.ctl_set_cpu_model(UC_CPU_ARM_926)
        u.mem_map(0x10000,0x10000)
        u.mem_write(0x10000,(p/"bench.bin").read_bytes())
        u.mem_map(0x20000,0x10000)
        slots=0
        def block(_cpu,_addr,size,_data):
            nonlocal slots
            slots+=size//4
        u.hook_add(UC_HOOK_BLOCK,block)
        def call(name, r1, r2):
            nonlocal slots
            slots=0
            for reg,val in ((UC_ARM_REG_R0,0x20000),(UC_ARM_REG_R1,r1),
                            (UC_ARM_REG_R2,r2),(UC_ARM_REG_SP,0x2fff0),
                            (UC_ARM_REG_LR,0x1fff0)):
                u.reg_write(reg,val)
            u.emu_start(syms[name],0x1fff0,count=200000)
            assert u.reg_read(UC_ARM_REG_PC)==0x1fff0,name
            return slots
        rng=random.Random(712)
        limit=2**63
        # Quotient edge cases independent of LMS scaling.
        pairs=[(v,d) for d in [1,2,3,7,2**31-1,2**31,2**32-1,2**32,
                              2**32+1,2**62,limit-1]
               for v in [-limit,-limit+1,-d,-d+1,-1,0,1,d-1,d,limit-1]]
        for bit in range(63):
            d=1<<bit
            pairs.extend((v,d) for v in (-limit,-d,-d+1,d-1,d,limit-1))
        pairs += [(rng.randrange(-limit,limit),rng.randrange(1,limit)) for _ in range(10000)]
        pairs += [(rng.randrange(-limit,limit),rng.randrange(1,2**32)) for _ in range(10000)]
        for v,d in pairs:
            u.mem_write(0x20000,struct.pack("<qq",v,d))
            call("quotient",0x21000,0)
            got=struct.unpack("<q",u.mem_read(0x21000,8))[0]
            assert got==div_trunc(v,d),(v,d,got)
        print(f"{len(pairs)} full-range signed quotients exactly match Python")
        for n in (21,41):
            results={"old":[],"new":[]}
            for shift in (6,10,14,16,20,24,26):
                for amplitude in (12,100,1000,8000,32000):
                    if amplitude*(1<<shift)>2**30:continue
                    for _ in range(10):
                        ring=[(rng.randrange(-amplitude*(1<<shift),amplitude*(1<<shift)),
                               rng.randrange(-amplitude*(1<<shift),amplitude*(1<<shift))) for _ in range(n)]
                        energy=max(1,sum(x*x+y*y for x,y in ring)>>(2*shift))
                        er,ei=(rng.randrange(-(1<<shift),1<<shift) for _ in range(2))
                        mu=21474836
                        initial=[(rng.randrange(-2**45,2**45),rng.randrange(-2**45,2**45)) for _ in range(n)]
                        d=max(0,2*shift-28)
                        expected=[]
                        for (x,y),(ar,ai) in zip(ring,initial):
                            pr=(er*x+ei*y)>>d
                            pi=(ei*x-er*y)>>d
                            assert -limit<=pr*65536<limit and -limit<=pi*65536<limit
                            dr=div_trunc(pr*65536,energy)*mu
                            di=div_trunc(pi*65536,energy)*mu
                            assert -limit<=dr<limit and -limit<=di<limit
                            expected.extend((ar+(dr>>28),ai+(di>>28)))
                        u.mem_write(0x20000,struct.pack("<qiiiii",energy,n,er,ei,mu,shift))
                        u.mem_write(0x21000,struct.pack(f"<{2*n}i",*(v for r in ring for v in r)))
                        for ver in results:
                            u.mem_write(0x22000,struct.pack(f"<{2*n}q",*(v for r in initial for v in r)))
                            results[ver].append(call(ver,0x21000,0x22000))
                            got=struct.unpack(f"<{2*n}q",u.mem_read(0x22000,16*n))
                            assert got==tuple(expected),(ver,n,shift,amplitude)
            a,b=results["old"],results["new"]
            print(f"{n} taps: {len(a)} exact NLMS updates, {mean(a):.1f} -> {mean(b):.1f} slots "
                  f"({100*(1-mean(b)/mean(a)):+.1f}% fewer), max {max(a)} -> {max(b)}")
            assert mean(b)<mean(a),"did not reduce mean instruction count"
        print("PASS")

if __name__=="__main__":run()
