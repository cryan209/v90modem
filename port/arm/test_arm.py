"""Exercise the actual AAPCS binaries against an independent T/3 reference."""
import math
from pathlib import Path
import random
import struct
import subprocess
import sys
import tempfile

from unicorn import Uc, UC_ARCH_ARM, UC_MODE_ARM, UC_HOOK_BLOCK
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


def check_mapper(cpu, emu, call, bits, tap):
    # Construct the input *before* scrambling so the 9600 test visits every
    # shell rank, and the 4800 test every possible group of four I triples.
    decoder, iq, result = STATE+64, OUT+64, OUT+96
    call('v34_arm_mapper_init', STATE, bits, tap)
    call('v34_arm_decoder_init', decoder, bits, tap)
    reg = received = 0
    words, source, raw = [], [], bytearray()
    for frame in range(16 + 4096 + 4):
        rank = (frame-16) & 4095
        target = rank | (((rank*293+97) & 4095) << 12)
        word = 0
        for i in range(bits):
            feedback = ((reg >> tap) ^ (reg >> 22)) & 1
            bit = 1 if frame < 16 else ((target >> i) & 1) ^ feedback
            source.append(str(bit))
            word |= bit << i
            reg = ((reg << 1) | (bit ^ feedback)) & 0x7fffff
        words.append(word)
        call('v34_arm_map', STATE, word, OUT)
        points = struct.unpack('<16h', emu.mem_read(OUT, 32))
        raw.extend(struct.pack('<16h', *(v*128 for v in points)))
        for k in range(0, 16, 4):
            emu.mem_write(iq, struct.pack('<4i', *(v*4096 for v in points[k:k+4])))
            call('v34_arm_decode', decoder, iq, result)
            status = emu.reg_read(UC_ARM_REG_R0)
            if status:
                actual = int.from_bytes(emu.mem_read(result, 4), 'little')
                assert status == bits and actual == words[received], (cpu, frame, status, actual)
                received += 1
    assert received == 16+4096
    # Independent implementation of V.34 §§7, 9.1, 9.3–9.6, 10.1.3.1.
    with tempfile.TemporaryDirectory() as tmp:
        src, capture = Path(tmp, 'bits'), Path(tmp, 'points')
        src.write_text(''.join(source))
        capture.write_bytes(raw)
        subprocess.run([sys.executable, '../../tools/v34_encoder_oracle.py', src, capture,
                        '--bps', str(bits*400), '--scrambler', 'gpa' if tap == 4 else 'gpc',
                        '--includes-b1', '--frames', str(len(words)), '--coefficients', *(['0']*6)],
                       check=True)
    print(cpu, bits*400, 'bps: 4096 payload frames decoded and TX oracle passed')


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

    def call(name, *args, budget=10000):
        for r, x in zip((UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3), args):
            emu.reg_write(r, x & MASK)
        emu.reg_write(UC_ARM_REG_SP, SP)
        emu.reg_write(UC_ARM_REG_LR, STOP)
        emu.emu_start(symbols[name], STOP, count=budget)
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
    call('v34_arm_selftest', budget=350000000)
    status = emu.reg_read(UC_ARM_REG_R0)
    assert status == 0, (cpu, 'symbol loopback', status)
    print(cpu, 'symbol loopback, ±8 Hz carrier and ±61 ppm tracking passed')

    call('v34_payload_selftest', budget=100000000)
    status = emu.reg_read(UC_ARM_REG_R0)
    assert status == 0, (cpu, 'payload loopback', status)
    check_mapper(cpu, emu, call, 12, 17)
    check_mapper(cpu, emu, call, 24, 4)

    # Count ARM instruction slots, not CPU cycles. Keep the host-side channel
    # and AAPCS argument setup outside the measured TX and RX routines.
    tx, ref, decision = STATE + 3072, STATE + 3584, OUT + 32
    symbols_iq = [struct.pack('<hh', rng.choice((-3, -1, 1, 3)), rng.choice((-3, -1, 1, 3)))
                  for _ in range(192)]
    emu.mem_write(ref, b''.join(symbols_iq[:32]))
    call('v34_arm_tx_init', tx, 818089009)
    call('v34_arm_link_init', STATE, -818089009, 96)
    emu.mem_write(SP, struct.pack('<II', 1, decision))
    slots = 0

    def count_block(uc, address, size, data):
        nonlocal slots
        slots += size // 4

    for i, packed in enumerate(symbols_iq):
        if i == 128:
            emu.hook_add(UC_HOOK_BLOCK, count_block)
            emu.ctl_flush_tb()  # retranslate cached code with the hook installed
        call('v34_arm_send', tx, int.from_bytes(packed, 'little'), OUT)
        for j in range(3):
            x, y = struct.unpack('<ii', emu.mem_read(OUT + j*8, 8))
            # Final prefix sample also performs the one-off two-tap fit.
            call('v34_arm_receive', STATE, x, y, ref, budget=50000)
            status = emu.reg_read(UC_ARM_REG_R0)
            assert status == int(i >= 68 and j == 0), (cpu, i, j, status)
            if status:
                assert emu.mem_read(decision, 4) == symbols_iq[i-36]
    assert slots > 0
    print(cpu, f'{slots/64:.1f} ARM instruction slots per TX+RX symbol (not cycles)')

    # Measure the optional payload stages separately on a steady-state
    # stream; count both directions, not the channel or Python conversions.
    for bits in (12, 24):
        call('v34_arm_mapper_init', STATE, bits, 17)
        call('v34_arm_decoder_init', STATE+64, bits, 17)
        for i in range(80):
            if i == 16:
                slots = 0
            call('v34_arm_map', STATE, (1 << bits)-1 if i < 16 else rng.getrandbits(bits), OUT)
            points = struct.unpack('<16h', emu.mem_read(OUT, 32))
            for k in range(0, 16, 4):
                emu.mem_write(OUT+64, struct.pack('<4i', *(v*4096 for v in points[k:k+4])))
                call('v34_arm_decode', STATE+64, OUT+64, OUT+96)
        print(cpu, bits*400, f'bps mapper+decoder: {slots/512:.1f} extra slots per symbol')


for target in sys.argv[1:]:
    run(target)
