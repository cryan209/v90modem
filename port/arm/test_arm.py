"""Exercise the actual AAPCS binaries against an independent T/3 reference."""
import math
from pathlib import Path
import random
import struct
import sys

from unicorn import Uc, UC_ARCH_ARM, UC_MODE_ARM
from unicorn.arm_const import (UC_CPU_ARM_926, UC_CPU_ARM_TI925T, UC_ARM_REG_R0,
    UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3, UC_ARM_REG_SP, UC_ARM_REG_LR,
    UC_ARM_REG_PC)

BASE, STATE, OUT, SP, STOP = 0x10000, 0x20000, 0x21000, 0x2f000, 0x2ff00
MASK = (1 << 32) - 1


def f32(x):
    return struct.unpack('<f', struct.pack('<f', x))[0]


def coefficients():
    beta = 0.12
    h = []
    for k in range(-48, 49):
        t = k / 3
        a = math.pi * t
        h.append((math.sin(a*(1-beta)) + 4*beta*t*math.cos(a*(1+beta))) /
                 (a*(1-(4*beta*t)**2)) if k else 1-beta+4*beta/math.pi)
    scale = f32(math.sqrt(sum(x*x for x in h)))
    # Tap conversion rounds half away from zero, not Python's ties-to-even.
    return [int(math.copysign(abs(f32(f32(x)/scale)) * 2**30 + 0.5, x)) for x in h]


def sine(phase):
    # The oscillator floors the positive half-wave before restoring sign.
    index, rem = divmod(phase & 0x7fffffff, 1 << 20)
    def point(i):
        return round(math.sin(i*math.tau/4096) * 2**30)
    a = point(index)
    b = point(index+1)
    value = a + ((b-a)*(rem >> 4) >> 16)
    return -value if phase & 0x80000000 else value


def run(cpu):
    image = Path('build', cpu + '.bin')
    symbols = {line.split()[-1]: int(line.split()[0], 16)
               for line in Path(str(image)+'.symbols').read_text().splitlines() if ' T ' in line}
    emu = Uc(UC_ARCH_ARM, UC_MODE_ARM)
    # Unicorn has no ARM7TDMI; TI925T implements the same ARMv4T ISA.
    emu.ctl_set_cpu_model(UC_CPU_ARM_TI925T if cpu == 'arm7tdmi' else UC_CPU_ARM_926)
    emu.mem_map(BASE, 0x20000)
    emu.mem_write(BASE, image.read_bytes())
    emu.mem_write(STATE, b'\xa5'*800)

    def call(name, *args):
        for r, x in zip((UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3), args):
            emu.reg_write(r, x & MASK)
        emu.reg_write(UC_ARM_REG_SP, SP)
        emu.reg_write(UC_ARM_REG_LR, STOP)
        emu.emu_start(symbols[name], STOP, count=10000)
        assert emu.reg_read(UC_ARM_REG_PC) == STOP and emu.reg_read(UC_ARM_REG_SP) == SP

    taps = coefficients()
    rng = random.Random(34)
    for step in (0, 1 << 30, 0xffffffff, round(-1828.571411/9600 * 2**32)):
        call('v34_arm_init', STATE, step)
        history = []
        for k in range(512):
            x, y = (-2**27, 2**27-1) if k < 100 else (rng.randrange(-2**27, 2**27) for _ in range(2))
            phase = k*step
            c, s = sine(phase + 2**30), sine(phase)
            z = ((x*c-y*s+2**29) >> 30, (x*s+y*c+2**29) >> 30)
            history.insert(0, z)
            expected = z + tuple(sum(h*v[i] for h, v in zip(taps, history)) >> 30 for i in (0, 1))
            emu.mem_write(SP, struct.pack('<I', OUT+8))
            call('v34_arm_push', STATE, x, y, OUT)
            actual = struct.unpack('<4i', emu.mem_read(OUT, 16))
            assert actual == expected, (cpu, step, k, actual, expected)
    print(cpu, '2048 mixed and matched pairs bit-exact')


for target in sys.argv[1:]:
    run(target)
