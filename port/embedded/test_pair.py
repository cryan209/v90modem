#!/usr/bin/env python3
"""Run the freestanding ARM926/946 engine pair over byte-exact DS0 blocks.
Uses Linux syscalls in the test transport only, not the modem core."""
import argparse, hashlib, pathlib, random, struct, subprocess, os, sys
p=argparse.ArgumentParser()
p.add_argument('qemu');p.add_argument('peer')
p.add_argument('--cpu',default='arm946')
p.add_argument('--mode',type=int,choices=(32,34,90,91,92),default=90)
p.add_argument('--peer-env',action='append',default=[],metavar='NAME=VALUE',help='Set a newlib peer test environment variable')
p.add_argument('--next-mode',type=int,choices=(32,34,90,91,92),action='append',default=[],help='Close and reinitialise in the same processes and allocator')
p.add_argument('--samples',type=int,choices=(80,160),default=80)
p.add_argument('--bytes',type=int,default=2048)
a=p.parse_args()
if not 1<=a.bytes<=16384:p.error('--bytes must be in 1..16384')
class Peer:
 def __init__(self,role):
  self.role=role
  self.log=open(f'{role}.log','wb')
  self.p=subprocess.Popen([a.qemu,'-cpu',a.cpu,a.peer,role,str(a.mode),*a.peer_env],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=self.log)
 def header(self,op,n=0):return struct.pack('<BBH',op,0,n)
 def read(self,n):
  buf=self.p.stdout.read(n)
  if len(buf)!=n:raise RuntimeError(f'{self.role}: short pipe {len(buf)}/{n}; return {self.p.poll()}')
  return buf
 def step(self,pcm):
  self.p.stdin.write(self.header(1,len(pcm))+pcm);self.p.stdin.flush()
  return self.read(len(pcm))
 def send(self,p):
  self.p.stdin.write(self.header(2,len(p))+p);self.p.stdin.flush()
  return struct.unpack('<i',self.read(4))[0]
 def status(self):
  self.p.stdin.write(self.header(3));self.p.stdin.flush()
  rate,rx,tx,n,heap,lapm,pcm=struct.unpack('<7I',self.read(28))
  return (rate,rx,tx,heap,lapm,pcm),self.read(n)
 def restart(self,mode):
  self.p.stdin.write(self.header(5,mode));self.p.stdin.flush()
  return struct.unpack('<3I',self.read(12))
 def close(self):
  if self.p.poll() is None:
   self.p.stdin.write(self.header(4));self.p.stdin.flush()
   self.p.wait(timeout=10)
  self.log.close()
peers=[Peer('call'),Peer('answer')]
def run_call(mode):
 rng=[random.Random(12345),random.Random(98765)]
 source=[r.randbytes(a.bytes) for r in rng]
 rx=[bytearray(),bytearray()]; sent=[0,0]; prev=[b'\xff'*a.samples]*2
 pcm_hash=[hashlib.sha256(),hashlib.sha256()]
 for i in range(60*8000//a.samples):
  # Both outputs derive from previous block of the other endpoint.
  new=[peers[k].step(prev[1-k]) for k in range(2)]; prev=new
  for k in range(2):pcm_hash[k].update(new[k])
  stats=[]
  for k in range(2):
   st,packet=peers[k].status();stats.append(st);rx[k].extend(packet)
   if st[0] and sent[k]<len(source[k]):
    sent[k]+=peers[k].send(source[k][sent[k]:])
  if i%(8000//a.samples)==0:print('seconds',i*a.samples/8000,stats,'bytes',list(map(len,rx)),flush=True)
  if all(sent[k]==a.bytes and len(rx[1-k])>=a.bytes for k in range(2)):
   assert all(rx[1-k]==source[k] for k in range(2)), 'wrong payload'
   assert all(s[0] for s in stats), 'not a negotiated call'
   if mode!=91:assert all(s[4] for s in stats), 'not a negotiated LAPM call'
   if mode==91:
    # V.91 digital-to-digital default 52 kbit/s, synchronous raw framing.
    assert all(s[5] and s[0]==52000 for s in stats),stats
   elif mode in (90,92):
    assert all(s[5] for s in stats), 'not a negotiated PCM call'
    assert stats[0][0]==(48000 if mode==92 else 31200),stats
    assert stats[1][0]==56000,stats
   else:
    # V.32bis and V.34 are non-PCM modes; verify expected rate and payload.
    assert all(not s[5] for s in stats), 'unexpected PCM call'
    assert all(s[0]==(14400 if mode==32 else 33600) for s in stats),stats
   print('PASS',stats,'bytes each direction',a.bytes,'samples',(i+1)*a.samples,
         'PCM SHA256',[h.hexdigest() for h in pcm_hash],flush=True);break
 else:raise RuntimeError('call or payload timed out')
try:
 run_call(a.mode)
 for mode in a.next_mode:
  for peer in peers:
   before,closed,reopened=peer.restart(mode)
   print('restart',peer.role,'mode',mode,'live heap before/closed/reopened',before,closed,reopened,flush=True)
  run_call(mode)
finally:
 for p in peers:p.close()
