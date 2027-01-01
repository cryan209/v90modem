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


def check_projection(emu, call, raw, bits, states, tap, words):
    # Independent §9.7 polynomial, then a direct zero-stuffed convolution.
    samples = list(struct.iter_unpack('<hh', raw))
    energy = round(sum(x*x+y*y for x, y in samples) / len(samples))
    call('v34_arm_projection_gain', energy)
    gain = emu.reg_read(UC_ARM_REG_R0)
    assert abs(gain - 5120*2**32/energy) <= 0.5
    tx, decoder, predictor, pair, result = OUT+512, STATE+64, STATE, OUT+64, OUT+96
    call('v34_arm_tx_init', tx, 0)
    call('v34_arm_decoder_setup', decoder, bits, tap, states)
    call('v34_arm_precoder_init', predictor, OUT+160)
    received = 0
    taps, history = coefficients(), []
    for i, (x, y) in enumerate(samples):
        packed = (x & 65535) | ((y & 65535) << 16)
        call('v34_arm_project', packed, gain, OUT)
        assert emu.reg_read(UC_ARM_REG_R0) == 1
        projected = struct.unpack('<ii', emu.mem_read(OUT, 8))
        zeta = 0.3125*(x*x+y*y)/energy
        scale = 32*(1+zeta/6+zeta*zeta/120)
        assert max(abs(a-b*scale) for a, b in zip(projected, (x, y))) < 1.5
        dest = pair + 8*(i&1)
        call('v34_arm_unproject', *projected, gain, dest)
        assert emu.reg_read(UC_ARM_REG_R0) == 1
        a, b = struct.unpack('<ii', emu.mem_read(dest, 8))
        assert max(abs(a-32*x), abs(b-32*y)) <= 2
        if i&1:
            call('v34_arm_decode_precoded', decoder, predictor, pair, result, budget=200000)
            status = emu.reg_read(UC_ARM_REG_R0)
            if status:
                actual = int.from_bytes(emu.mem_read(result, 12), 'little')
                assert (status, actual) == words[received], (bits, states, received, status, actual, words[received])
                received += 1
        if i >= 96:
            continue
        call('v34_arm_project', packed, 0, OUT)
        assert struct.unpack('<ii', emu.mem_read(OUT, 8)) == (32*x, 32*y)
        call('v34_arm_send_q12', tx, *projected, OUT)
        history.insert(0, projected)
        expected = tuple((sum(h*v[j] for h, v in zip(taps[p::3], history)) + 2**29) >> 30
                         for p in range(3) for j in range(2))
        assert struct.unpack('<6i', emu.mem_read(OUT, 24)) == expected
    assert received == len(words)-4


def check_mapper(cpu, emu, call, bits, tap, states, coeff=None):
    # Construct the input *before* scrambling so the 9600 test visits every
    # shell rank, and the 4800 test every possible group of four I triples.
    decoder, iq, result = STATE+64, OUT+64, OUT+96
    call('v34_arm_mapper_setup', STATE, bits, tap, states)
    assert emu.reg_read(UC_ARM_REG_R0) == 1
    call('v34_arm_decoder_setup', decoder, bits, tap, states)
    assert emu.reg_read(UC_ARM_REG_R0) == 1
    baud, rate, b1 = (3429, 33600, 15) if bits == 79 else (3200, bits*400, 16)
    frames = 4096 if not coeff and bits in (12, 24) and states == 16 else 128
    if coeff:
        emu.mem_write(OUT+160, struct.pack('<6h', *coeff))
        emu.mem_write(decoder, b'\xa5'*32)
        call('v34_arm_precoder_init', decoder, OUT+160)
    rng = random.Random(rate+states)
    reg = received = 0
    words, source, raw = [], [], bytearray()
    for frame in range(b1 + frames + 4):
        n = bits if baud == 3200 else 78 + ((frame+1)*6//15 - frame*6//15)
        call('v34_arm_frame_bits', STATE)
        assert emu.reg_read(UC_ARM_REG_R0) == n
        rank = (frame-b1) & 4095
        if frames == 4096:
            target = rank | (((rank*293+97) & 4095) << 12)
        else:
            target = (1 << n)-1 if frame == b1 else rng.getrandbits(n)
        word = 0
        for i in range(n):
            feedback = ((reg >> tap) ^ (reg >> 22)) & 1
            bit = 1 if frame < b1 else ((target >> i) & 1) ^ feedback
            source.append(str(bit))
            word |= bit << i
            reg = ((reg << 1) | (bit ^ feedback)) & 0x7fffff
        words.append((n, word))
        emu.mem_write(OUT+128, word.to_bytes(12, 'little'))
        if coeff:
            call('v34_arm_map_precoded', STATE, decoder, OUT+128, OUT)
            raw.extend(emu.mem_read(OUT, 32))
            continue
        call('v34_arm_map_frame', STATE, OUT+128, OUT)
        points = struct.unpack('<16h', emu.mem_read(OUT, 32))
        raw.extend(struct.pack('<16h', *(v*128 for v in points)))
        for k in range(0, 16, 4):
            emu.mem_write(iq, struct.pack('<4i', *(v*4096 for v in points[k:k+4])))
            call('v34_arm_decode_frame', decoder, iq, result, budget=200000)
            status = emu.reg_read(UC_ARM_REG_R0)
            if status:
                actual = int.from_bytes(emu.mem_read(result, 12), 'little')
                assert (status, actual) == words[received], (cpu, rate, states, frame, status, actual, words[received])
                received += 1
    if not coeff:
        assert received == b1+frames
    # Independent implementation of V.34 §§7, 9.1, 9.3–9.6, 10.1.3.1.
    with tempfile.TemporaryDirectory() as tmp:
        src, capture = Path(tmp, 'bits'), Path(tmp, 'points')
        src.write_text(''.join(source))
        capture.write_bytes(raw)
        oracle = subprocess.run([sys.executable, '../../tools/v34_encoder_oracle.py', src, capture,
                                 '--bps', str(rate), '--baud', str(baud), '--states', str(states),
                                 '--scrambler', 'gpa' if tap == 4 else 'gpc', '--includes-b1',
                                 '--frames', str(len(words)), '--coefficients', *map(str, coeff or [0]*6)],
                                stdout=subprocess.PIPE, text=True)
        assert oracle.returncode == 0, (rate, states, coeff, oracle.stdout)
    if coeff:
        check_projection(emu, call, raw, bits, states, tap, words)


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

    call('v34_payload_selftest', budget=300000000)
    status = emu.reg_read(UC_ARM_REG_R0)
    assert status == 0, (cpu, 'payload loopback', status)
    for states in (16, 32, 64):
        for bits in (*range(12, 79, 6), 79):
            check_mapper(cpu, emu, call, bits, 17 if bits == 12 else 4, states)
        print(cpu, states, 'states: 13 rates decoded and TX oracle passed')
        for bits in (30, 54, 60, 78, 79):
            check_mapper(cpu, emu, call, bits, 4, states, (6894, 776, -1643, 101, 3552, -457))
    print(cpu, 'precoder, nonlinear projection and fractional pulse shaping passed')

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
    for bits, states in ((12, 16), (24, 16), (78, 16), (79, 32), (79, 64)):
        call('v34_arm_mapper_setup', STATE, bits, 17, states)
        call('v34_arm_decoder_setup', STATE+64, bits, 17, states)
        for i in range(80):
            if i == 16:
                slots = 0
            word = (1 << bits)-1 if i < 16 else rng.getrandbits(bits)
            emu.mem_write(OUT+128, word.to_bytes(12, 'little'))
            call('v34_arm_map_frame', STATE, OUT+128, OUT)
            points = struct.unpack('<16h', emu.mem_read(OUT, 32))
            for k in range(0, 16, 4):
                emu.mem_write(OUT+64, struct.pack('<4i', *(v*4096 for v in points[k:k+4])))
                call('v34_arm_decode_frame', STATE+64, OUT+64, OUT+96, budget=200000)
        rate = 33600 if bits == 79 else bits*400
        print(cpu, rate, f'bps {states}-state mapper+decoder: {slots/512:.1f} extra slots per symbol')


for target in sys.argv[1:]:
    run(target)
