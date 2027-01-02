#!/usr/bin/env python3
"""Build the single-thread/newlib modem core plus the ARM Linux pipe test.
Do this in a fresh checkout so no desktop-generated SpanDSP configuration
can leak into the ARM receiver layout. The core is not a DS ROM yet."""
import argparse
import concurrent.futures
import os
from pathlib import Path
import re
import shlex
import subprocess
import sys

R=Path(__file__).resolve().parents[2]
S=R/'spandsp-master/src'
P=R/'port/embedded'
p=argparse.ArgumentParser()
p.add_argument('--output',required=True,type=Path)
p.add_argument('--cc',default=os.getenv('ARM_CC','arm-none-eabi-gcc'))
p.add_argument('--newlib-include',default=os.getenv('ARM_NEWLIB_INCLUDE'))
p.add_argument('--newlib-lib',default=os.getenv('ARM_NEWLIB_LIB'))
p.add_argument('--jobs',type=int,default=4)
p.add_argument('--compact-fx-cache',action='store_true',help='Keep full float history with a 1024-sample integer cache')
p.add_argument('--compact-scratch',action='store_true',help='Reuse single-threaded V.92 least-squares temporary matrices')
p.add_argument('--compact-b1-capture',action='store_true',help='Deduplicate V.92 B1u whole-sample capture windows')
p.add_argument('--compact-cp-filter',action='store_true',help='Stream V.90 CP direct mixer/FIR rather than storing two full mixer arrays')
p.add_argument('--compact-engine',action='store_true',help='Share mutually exclusive line echo state and borrow inline CP capture')
p.add_argument('--lazy-rx-history',action='store_true',help='Allocate full-length V.34 receive history only on active primary receivers')
p.add_argument('--size-opt',action='store_true',help='Optimize non-receiver core code for size; retain -O2 for the V.34 RX hot path')
p.add_argument('--history-samples',type=int,choices=(16384,32768,65536,131072),default=131072,help='Experimental constrained observation ring; shorter than 131072 may lose late-B1 interoperability')
p.add_argument('--shared-rrc',action='store_true',help='One exact set of V.34 RRC coefficients shared by the primary RX and Phase 3 demodulator')
p.add_argument('--tx-ring-bytes',type=int,choices=(4096,8192,16384,65536),default=65536,help='Bounded DTE transmit queue; keep full receive reserve for worst-case decompression')
p.add_argument('--compact-anspcm',action='store_true',help='Sparse exact ANSpcm candidate buckets instead of a padded dense index')
p.add_argument('--stream-cp-timing',action='store_true',help='Stream CP carrier/16 timing trials with packed quadrant histories and exact candidate-score replay')
p.add_argument('--rolling-cp-capture',action='store_true',help='Retain a rolling six-second CP capture (experimental direct-only profile)')
p.add_argument('--compact-p3-result',action='store_true',help='Tight proven demod symbol capacity and grow segment storage only when used')
p.add_argument('--adaptive-workspace',action='store_true',help='Allocate training state and least-squares scratch by active protocol and solve size')
p.add_argument('--heap-mib',type=int,choices=range(1,9),default=8,help='Size of reserved newlib heap (MiB)')
a=p.parse_args()
if a.rolling_cp_capture and not (a.compact_engine and a.stream_cp_timing):
    p.error('--rolling-cp-capture requires --compact-engine and --stream-cp-timing')
if a.history_samples!=131072 and not a.lazy_rx_history:
    p.error('--history-samples requires --lazy-rx-history for a constrained receiver profile')
D=a.output.resolve(); G=D/'gen'; O=D/'obj'
if (S/'config.h').exists() or (S/'spandsp.h').exists():
    sys.exit('Use a fresh checkout without a configured native SpanDSP tree.')
G.mkdir(parents=True,exist_ok=True);O.mkdir(parents=True,exist_ok=True)
cc=shlex.split(a.cc);host=shlex.split(os.getenv('CC','cc'))
def run(cmd,**kw):
    return subprocess.run([str(t) for t in cmd],check=True,**kw)
def generate(exe,cmd,name):
    with (G/name).open('wb') as f:run([G/exe,*cmd],stdout=f,cwd=G)
# SpanDSP uses these generated tables; several root-level names are
# placeholder recipe files, not actual coefficient headers.
wasm=R/'web/modem-lab/wasm'
(G/'config.h').write_text((wasm/'config.h').read_text())
(G/'tiffio.h').write_text((wasm/'tiffio.h').read_text())
defines={'SPANDSP_SUPPORT_V32BIS':'#define SPANDSP_SUPPORT_V32BIS 1',
         'SPANDSP_SUPPORT_V34':'#define SPANDSP_SUPPORT_V34 1',
         'SPANDSP_MISALIGNED_ACCESS_FAILS':'#define SPANDSP_MISALIGNED_ACCESS_FAILS 1',
         'SPANDSP_USE_EXPORT_CAPABILITY':'#define SPANDSP_USE_EXPORT_CAPABILITY 1',
         'INSERT_INTTYPES_HEADER':'#include <inttypes.h>',
         'INSERT_MATH_HEADER':'#include <math.h>','INSERT_STDBOOL_HEADER':'#include <stdbool.h>'}
(G/'spandsp.h').write_text(re.sub(r'@([A-Z0-9_]+)@',lambda m:defines.get(m[1],''),(S/'spandsp.h.in').read_text()))
hostflags=['-O2','-DHAVE_CONFIG_H','-I'+str(G),'-I'+str(S)]
run([*host,*hostflags,S/'make_modem_filter.c',S/'filter_tools.c','-lm','-o',G/'filter'])
for name,mode,direction in [
 ('v17_v32bis_rx_rrc.h','V.17','r'),('v17_v32bis_tx_rrc.h','V.17','t'),
 ('v22bis_rx_1200_rrc.h','V.22bis1200','r'),('v22bis_rx_2400_rrc.h','V.22bis2400','r'),('v22bis_tx_rrc.h','V.22bis','t'),
 ('v27ter_rx_2400_rrc.h','V.27ter2400','r'),('v27ter_rx_4800_rrc.h','V.27ter4800','r'),
 ('v27ter_tx_2400_rrc.h','V.27ter2400','t'),('v27ter_tx_4800_rrc.h','V.27ter4800','t'),
 ('v29rx_rrc.h','V.29','r'),('v29tx_rrc.h','V.29','t')]:
    generate('filter',['-m',mode,'-'+direction],name)
run([*host,*hostflags,S/'make_math_fixed_tables.c','-lm','-o',G/'mathgen'])
generate('mathgen',[],'math_fixed_tables.h')
run([*host,*hostflags,'-I'+str(S.parent/'tools'),S/'make_v34_tx_pre_emphasis_filters.c',S.parent/'tools/meteor-engine.c','-lm','-o',G/'pregen'])
run([G/'pregen'],cwd=G,stdout=subprocess.DEVNULL)
engine=[]
for line in (R/'makefile').read_text().splitlines():
    if re.match(r'^SRCS\s*(?:=|\+=)',line):engine.extend(line.split('=',1)[1].split())
exclude={'sip_modem.c','data_interface.c','fax_class2.c','line_supervisor.c','dsvd_audio_dev.c','async_capture.c','v34_stubs.c'}
names='''alloc async bit_operations bitstream complex_filters complex_vector_float
complex_vector_int crc dds_float dds_int echo fsk g711 godard hdlc logging
math_fixed modem_echo modem_connect_tones power_meter queue silence_gen g726
gsm0610_decode gsm0610_encode gsm0610_long_term gsm0610_lpc gsm0610_preprocess
gsm0610_rpe gsm0610_short_term v17rx v17tx v22bis_rx v22bis_tx v27ter_rx v27ter_tx
v29rx v29tx v32bis v34rx v34rx_data v34rx_phase3 v34rx_phase4_trn v34tx v34_logging
v42 v42bis v8 vector_float vector_int'''.split()
sources=[R/s for s in engine if s not in exclude]+[S/(n+'.c') for n in names]+[P/'peer.c',P/'capture_disabled.c',P/'platform.c']
if len(set(sources))!=len(sources):sys.exit('Duplicate source')
arch=['-mcpu=arm946e-s','-marm','-mfloat-abi=soft']
newlibinc=['-isystem',a.newlib_include] if a.newlib_include else []
newliblib=['-L'+a.newlib_lib] if a.newlib_lib else []
flags=[*arch,'-std=gnu11','-ffp-contract=off','-ffunction-sections','-fdata-sections',
       '-DV34_FIXED_POINT','-DHAVE_CONFIG_H','-I'+str(P/'include'),'-I'+str(G),
       '-I'+str(R),'-I'+str(S),'-I'+str(R/'port'),*newlibinc,'-include',str(G/'config.h')]
flags+=['-DEMBEDDED_HEAP_BYTES='+str(a.heap_mib*1024*1024)]
if a.compact_fx_cache:
    flags+=['-DV34_V90_T3_FX_SIZE=1024']
if a.adaptive_workspace:
    flags+=['-DEMBEDDED_ADAPTIVE_WORKSPACE']
if a.compact_scratch and not a.adaptive_workspace:
    flags+=['-DEMBEDDED_SHARED_LS_SCRATCH']
    sources.append(P/'scratch.c')
if a.compact_b1_capture:
    flags+=['-DEMBEDDED_COMPACT_B1_CAPTURE']
if a.compact_cp_filter:
    flags+=['-DEMBEDDED_COMPACT_CP_FILTER']
if a.compact_engine:
    flags+=['-DEMBEDDED_COMPACT_ENGINE']
if a.lazy_rx_history:
    flags+=['-DEMBEDDED_LAZY_RX_HISTORY']
if a.history_samples!=131072:
    flags+=['-DV34_V90_T3_RAW_SIZE='+str(a.history_samples)]
if a.shared_rrc:
    # The headers are the authoritative generated 192x27 coefficients. Make
    # one external definition and declarations WITHOUT re-rounding any values.
    # V.34 Table 1 and 11.3.1: both receiver paths use the same pulse shapes.
    stems=[f'{baud}_{carrier}_carrier' for baud in (2400,2743,2800,3000,3200)
           for carrier in ('low','high')]+['3429']
    pattern=re.compile(r'(static const (?:int16_t|float) rx_pulseshaper_\w+\[RX_PULSESHAPER_\w+_COEFF_SETS\]\[27\]) =')
    defs=[];decls=[]
    for stem in stems:
        original=(S/f'v34_rx_{stem}_rrc.h').read_text()
        # Keep preprocessor choices, scale/gain macros and size declarations.
        # The values only appear in the definition translation unit.
        if len(pattern.findall(original))!=4:
            sys.exit(f'Unexpected RRC declaration format: {stem}')
        defs.append(pattern.sub(lambda m:m[1].removeprefix('static ')+' =',original))
        decl=pattern.sub(lambda m:'extern '+m[1].removeprefix('static ')+';',original)
        decl,n=re.subn(r'(?ms)^\{\n.*?^\};\n?','',decl)
        if n!=2:
            sys.exit(f'Unexpected RRC initializer format: {stem}')
        decls.append(decl)
    (G/'embedded_rrc_definitions.h').write_text('\n'.join(defs))
    (G/'embedded_rrc_declarations.h').write_text('\n'.join(decls))
    flags+=['-DEMBEDDED_SHARED_RRC']
    sources.append(P/'shared_rrc.c')
if a.tx_ring_bytes!=65536:
    flags+=['-DEMBEDDED_TX_RING_BYTES='+str(a.tx_ring_bytes)]
if a.compact_anspcm:
    flags+=['-DEMBEDDED_COMPACT_ANSPCM']
if a.stream_cp_timing:
    flags+=['-DEMBEDDED_STREAM_CP_TIMING']
if a.rolling_cp_capture:
    flags+=['-DEMBEDDED_ROLLING_CP_CAPTURE']
if a.compact_p3_result:
    flags+=['-DEMBEDDED_COMPACT_P3_RESULT']
def compile(src):
    obj=O/(str(src.relative_to(R)).replace('/','_')+'.o')
    opts=['-O2'] if src.parent!=S or src.name=='v34rx.c' else ['-O0']
    if a.size_opt and src.name!='v34rx.c':opts=['-Os']
    if src.name=='v34rx.c':opts+=['-DV34RX_WHOLE_FILE_OPTIMIZE']
    cp=subprocess.run([*cc,*flags,*opts,'-c',str(src),'-o',str(obj)],capture_output=True,text=True)
    if cp.returncode:raise RuntimeError(str(src)+'\n'+cp.stderr)
    return obj
# Always rebuild: V34_FIXED_POINT changes private structure layouts.
with concurrent.futures.ThreadPoolExecutor(max_workers=a.jobs) as pool:
    objects=list(pool.map(compile,sources))
rt=O/'test_runtime.o';start=O/'test_start.o'
run([*cc,*arch,'-O2','-I'+str(P/'include'),*newlibinc,'-c',P/'test_runtime.c','-o',rt])
run([*cc,*arch,'-c',P/'test_start.S','-o',start])
run([*cc,*arch,'-nostartfiles','-Wl,-e,_start,-Ttext=0x02000000,--gc-sections,-Map,'+str(D/'peer.map'),
     start,rt,*objects,*newliblib,'-lm','-lc','-lgcc','-o',D/'peer.elf'])
print('Built',D/'peer.elf',len(objects),'core objects')

# The TWL endpoint is not an NDS cartridge. Its memory map requires DSi mode.
fw=O/'dsi_firmware.o'; boot=O/'dsi_start.o'
run([*cc,*arch,'-O2','-I'+str(P/'include'),*newlibinc,'-c',P/'dsi_firmware.c','-o',fw])
run([*cc,*arch,'-c',P/'dsi_start.S','-o',boot])
run([*cc,*arch,'-nostartfiles','-Wl,--gc-sections,-Map,'+str(D/'dsi_peer.map'),'-T',P/'dsi.ld',
     boot,fw,*objects,*newliblib,'-lm','-lc','-lgcc','-o',D/'dsi_peer.elf'])
print('Built experimental 16 MiB TWL ARM9 mailbox endpoint',D/'dsi_peer.elf')
