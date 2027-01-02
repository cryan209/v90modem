#!/usr/bin/env python3
"""Smoke-test the actual TWL mailbox ELF on an ARM946 CPU model.
Requires Unicorn 2.x; not a full DSi hardware or timing emulator.
"""
import argparse
import struct
from pathlib import Path
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_ARM, UC_HOOK_MEM_WRITE
from unicorn.arm_const import UC_ARM_REG_PC, UC_CPU_ARM_946

p=argparse.ArgumentParser()
p.add_argument('elf',type=Path)
p.add_argument('--mode',type=int,choices=(32,34,90,91,92),default=90)
a=p.parse_args()
image=a.elf.read_bytes()
assert image[:6]==b'\x7fELF\x01\x01'
entry,phoff=struct.unpack_from('<II',image,24)
phentsize,phnum=struct.unpack_from('<HH',image,42)
u=Uc(UC_ARCH_ARM,UC_MODE_ARM)
u.ctl_set_cpu_model(UC_CPU_ARM_946)
u.mem_map(0x02000000,0x01000000)
for i in range(phnum):
    typ,off,addr,_,filesz,memsz,_,_=struct.unpack_from('<8I',image,phoff+i*phentsize)
    if typ==1:
        assert 0x02000000<=addr<=addr+memsz<=0x03000000
        u.mem_write(addr,image[off:off+filesz])
M=0x02fe0000
def read_word(idx):return struct.unpack('<I',u.mem_read(M+idx*4,4))[0]
def write_word(idx,v):u.mem_write(M+idx*4,struct.pack('<I',v))
def run_until(idx,want,pc):
    hit=[]
    def hook(uc,access,addr,size,value,user):
        if value==want:
            hit.append(True)
    h=u.hook_add(UC_HOOK_MEM_WRITE,hook,begin=M+idx*4,end=M+idx*4+3)
    for _ in range(200):
        u.emu_start(pc,0x03000000,count=100000)
        pc=u.reg_read(UC_ARM_REG_PC)
        if hit and read_word(idx)==want:break
    else:raise RuntimeError(f'mailbox did not reach {idx}={want}')
    u.hook_del(h)
    return pc
pc=run_until(0,0x4d4f444d,entry)
seq=0
def request(cmd,n=0):
    global seq,pc
    seq+=1
    write_word(3,cmd);write_word(6,n);write_word(1,seq)
    pc=run_until(2,seq,pc)
    return struct.unpack('<i',u.mem_read(M+28,4))[0]
write_word(4,33);write_word(5,1)
assert request(1)==-1 # Unsupported mode must not initialize the engine.
write_word(4,a.mode)
assert request(1)==0
assert request(6)==0
samples=[]
for _ in range(200):
    u.mem_write(M+64,b'\xff'*80)
    assert request(2,80)>=0
    assert read_word(14)==80
    samples.extend(u.mem_read(M+64+16384,80))
assert len(set(samples))>1,'no generated audio'
assert request(2,321)==-1
assert request(5)==0
name='V.32bis' if a.mode==32 else f'V.{a.mode}'
print(f'PASS: ARM946 TWL ELF boot, {name} init, 200 PCM blocks, rejected invalid mode/length, close')
