# Freestanding ARM946 modem core (experimental)

This is the real v90modem engine, not the scripted GBA/DS audio demo. It uses
single-threaded inline CP processing, newlib and a sample clock, with no
SIP, Linux libc, PTY, asynchronous capture or host diagnostic files.
The existing desktop build and standards behavior are unchanged.

## Build

Use an unconfigured checkout (no generated native SpanDSP config.h or
spandsp.h). Requires a host C compiler, Python 3 and arm-none-eabi GCC/newlib.
For example:

```sh
python3 port/embedded/build.py --output /tmp/modem-arm9
mkdir -p /tmp/modem-v90-test /tmp/modem-v92-test
(cd /tmp/modem-v90-test; python3 /path/to/v90modem/port/embedded/test_pair.py \
  "$(command -v qemu-arm)" /tmp/modem-arm9/peer.elf --mode 90 --bytes 8192)
(cd /tmp/modem-v92-test; python3 /path/to/v90modem/port/embedded/test_pair.py \
  "$(command -v qemu-arm)" /tmp/modem-arm9/peer.elf --mode 92 --bytes 8192)
python3 port/embedded/test_dsi_mailbox.py /tmp/modem-arm9/dsi_peer.elf
```

Tested with GCC 14.2.1, newlib 4.5, QEMU 10.0.13 (ARM946 CPU)
and Unicorn 2.1.4. Optional --cc, --newlib-include and --newlib-lib
select nonstandard toolchain locations. The pipe-test executable uses
Linux EABI syscalls solely for its test driver; the firmware does not.
Run the pair tests in scratch directories (each writes call.log and
answer.log). The mailbox test requires Unicorn.

## Results

Two isolated ARM946 processes exchange 80 G.711 codewords every 10 ms
of sample time, negotiate independently, then exchange seeded random
binary payloads through actual DTE/LAPM. V.90 connects at 56,000/31,200;
V.92 at 56,000/48,000. Both directions transfer 8,192 exact bytes per mode.
The sample-clock timestamps are not CPU timings: zero performance-clock
readings are not evidence of real-time operation.

The separate dsi_peer.elf targets 16 MiB TWL main RAM and boots in a
flat-memory ARM946 model, processes 200 blocks and closes. It is NOT a
bootable .nds cartridge or a physical DSi test. The mailbox is at
0x02fe0000; see dsi_mailbox.h for protocol. Stack tops at 0x02fd0000.
ARM7 audio/PCM transport, TWL-loader integration and physical timing remain
to be implemented and verified. Firmware currently has no cache-enabled
DMA path. Keep execution on one CPU.

## Memory

The linked firmware occupies about 15.5 MB including an 8 MiB reserved
newlib heap. Live V.90 peak memory is about 14.2 MB before stack/padding;
V.92 requires less. This cannot fit on the original 4 MiB DS. A DSi-mode
loader must actually expose all 16 MiB and respect the reserved addresses.
Do not shorten the V.34 receive history globally: slow physical peers can
depend on its long observation window. Role-specific state, memory
lifetime reuse and a constrained receiver profile need separate
qualification before attempting original-DS support.

## Compact memory profile (experimental)

Build with `--compact-fx-cache --compact-scratch --heap-mib 6`.
Normal builds retain the full integer mirror and separate V.92 scratch
matrices. The constrained profile does NOT shorten the full 131,072-sample
floating-point B1 observation history.

* V.90 9.4.2.4–.5: a 1,024-complex-sample integer cache replaces the
  131,072-complex-sample fixed-point mirror; older windows are reconstructed
  with the identical BFP rounding and Q16 interpolator. This saves 1,040,384
  bytes per V.34 receiver and cuts re-prime conversions by 128x. It does not
  remove/insert DS0 samples or alter the original running receive filter.
* V.92 6.4.2/9.6.1: eight separate temporary least-squares matrices can
  share a 256 KiB workspace because these routines execute sequentially
  without callbacks on this single-threaded target. Persistent channel
  estimates, trained taps and normal equations remain independent.
  Never enable this scratch profile for concurrent/reentrant execution.
* The 6 MiB reserved newlib heap is independent of the two optimizations.
  Lower reservations have not been qualified for every mode or physical peer.

Reproduce cache and scratch equivalence tests using a host C compiler:

```sh
cc -O2 -Iport port/embedded/test_fx_cache.c -lm -o /tmp/fx-cache-test
/tmp/fx-cache-test
cc -O2 -I. -Iport port/embedded/test_ls_scratch.c v92_prefilter.c \
  -lm -o /tmp/pf-reference
cc -O2 -I. -Iport -DEMBEDDED_SHARED_LS_SCRATCH \
  port/embedded/test_ls_scratch.c v92_prefilter.c port/embedded/scratch.c \
  -lm -o /tmp/pf-compact
/tmp/pf-reference >/tmp/pf-reference.log
/tmp/pf-compact >/tmp/pf-compact.log
diff /tmp/pf-reference.log /tmp/pf-compact.log
```

The test checks 98,304 exact integer windows including late history,
wraparound, cache boundaries, negative fractional positions, invalid
samples and varying BFP scales. Eight independent prefilter designs and
the existing V.92 refit guard emitted identical coefficients/diagnostics.
The compact DSi endpoint passed the same ARM946 mailbox smoke test.
The paired-call test now prints SHA-256 of both complete PCM streams
as well as checking both DTE payloads, rates and LAPM.

Measured ARM946 results with GCC 14.2.1/newlib 4.5/QEMU 10.0.13:

| Profile | Linked DSi bytes incl. reserved heap | V.90 peak heap | V.92 peak heap |
|---|---:|---:|---:|
| Full | 15,516,204 | 7,122,768 | 3,948,368 |
| Compact cache + scratch + 6 MiB | 13,022,908 | 5,040,832 | 2,919,104 |

V.90 estimated live footprint (linked excluding reserved heap plus used
heap) dropped from 14,250,364 to 11,772,284 bytes before stack/padding.
Both profiles negotiated V.90 56,000/31,200 and V.92 56,000/48,000
with 8 KiB exact each direction per mode. The two complete PCM streams
per call had identical SHA-256 across profiles: 123,520 codewords per
direction in V.90 and 105,520 in V.92. No physical peer or real-time
hardware timing is claimed. Original DS 4 MiB remains out of reach.

### Compact training captures

Add `--compact-b1-capture --compact-cp-filter` to the compact build.

* V.92 (8.7.1, 9.6.1): B1u's whole-sample equaliser windows overlap.
  Keep each indexed input value once, plus each row's exact output, start
  offset and 64-bit validity mask. The mask is per row so future/expired
  samples remain zero at the moment of capture, even when another row
  retained the value. The standard engine still uses its original full-row
  layout. The compact capture needs 39,696 bytes instead of 716,800
  (677,104 bytes of arrays saved); no double-to-float quantisation.
  An unexpected discontinuity outside the allocated span rejects the
  reference solve while preserving the old outputs for the existing B1u
  fallback; normal capture advances one sample per symbol, or repeats
  during the seed. No shorter capture or training timeout is imposed.
* V.90 (9.4.1.1): direct CP recovery mixes and matches the received PCM
  in one pass using a mirrored 55-complex-sample ring. Both output arrays
  remain available to the complete timing search. This removes two full
  float mixer arrays (320,000 bytes for a normal five-second search),
  trading them for 880 bytes of temporary stack. NCO update/normalisation
  and FIR accumulation order are unchanged. The fallback receiver and
  full CP search history are untouched.

Tests:

```sh
cc -O2 -I. -Iport port/embedded/test_b1_capture.c v92_p3_eq.c \
  -lm -o /tmp/b1-capture-test
/tmp/b1-capture-test
cc -O2 -ffp-contract=off -Iport port/embedded/test_cp_filter.c \
  -lm -o /tmp/cp-filter-test
/tmp/cp-filter-test
```

28,000 B1u rows (20 captures) replayed every tap bit-exactly against
the full row layout; 18 successful reference fits matched all coefficients
and residuals. Covered repeated seed windows, future/expired samples, large
history indices and the discontinuous-span fallback. The existing
`v92_refit_guard_test` also remained unchanged. The CP filter test
compares 544,188 complex samples bit-for-bit across 96 cases,
including the 1,024-sample NCO normalisation boundaries.

The four compact flags together (6 MiB heap) produced a linked DSi
image footprint of 12,349,620 bytes including the reserved heap.
Measured V.90 peak heap 5,042,376 bytes, V.92 peak 2,908,360 bytes.
V.90 live-footprint estimate before stack/padding: 11,100,540 bytes
(about 22% below the original 14,250,364). The direct filter removes
temporary allocations but newlib arena high-water is essentially
unchanged; the measured additional savings are primarily static capture
storage. Both 10 ms paired calls retain identical full-call PCM SHA-256
and exact 8 KiB each way at 56,000/31,200 and 56,000/48,000 with LAPM.
The compact TWL ELF passed the 200-block ARM946 mailbox smoke again.
Still not a physical DS/DSi real-time or bootable cartridge result.

Repeated both modulations with 160-codeword (20 ms) blocks: full rates,
LAPM, 8 KiB per direction byte-perfect again. This adds block-latency
coverage but not a physical bearer or direct comparison of 20 ms PCM
against the 10 ms waveform.

### Shared engine state and inline CP capture

Add `--compact-engine` to all four compact flags above. The compiler
rejects this option unless the embedded single-thread pthread shim is in
use. V.32bis (6.1/6.2) and V.34 (11.3.1.2.4), V.90, x2 and K56flex
line echo cancellation use the same storage only in this profile: the
engine selects one active modulation, and each training entry point
resets the state. This saves one 287,192-byte canceller. Desktop builds
retain both instances. The synchronous strict V.90 CP search (9.4.1.1)
can also borrow the immutable capture between media callbacks instead of
allocating/copying the entire prefix. No training samples or CP timing
hypotheses are discarded. Desktop asynchronous workers still take their
own snapshots.

The combined profile's DSi ELF occupies 12,062,284 bytes including the
6 MiB heap. Measured peak V.90 heap: 5,038,912; estimated live footprint
before stack/padding: 10,809,740 bytes (24.1% below the original full
profile). V.92 peak heap: 2,908,992. The saved memory is predominantly
the static echo instance; the removed CP snapshot allocation does not
translate directly to a smaller allocator high-water mark. Four CRC-valid
CPt batch recoveries were observed in the V.90 call.

The paired-call harness now accepts V.32bis and V.34 in addition to
V.90/V.92, verifies actual LAPM payloads and negotiated rates, and
checks that the legacy calls did not negotiate PCM. V.32bis at 14,400
and V.34 at 33,600 each transferred 2,048 seeded random bytes in each
direction; V.90 and V.92 retained their full rates and each transferred
8,192 bytes in each direction. The TWL mailbox initializer now accepts
all four modes (32 means V.32bis). Each passed a separate ARM946
boot/init/200-PCM-block/close smoke test, including rejection of invalid
mode 33 and oversized PCM requests. The paired calls use the pipe
transport, not the mailbox, and do not establish physical real-time speed.

Fresh matched baseline/candidate tests retained both complete PCM stream
SHA-256 hashes and sample counts **in all four modes**, not just data.
The baseline and compact V.90 answerer both recovered four CRC-valid CPt
frames through the strict batch path. In total the four candidate calls
transferred 40,960 bytes exactly (both directions combined).

### Receiver allocation and size-aware profile

See [the ARM9 memory audit](../../docs/embedded_memory_audit.md) for
the full allocation breakdown, exact ARM946 results and remaining
inefficiencies, including duplicate coefficient tables. Add
`--lazy-rx-history --size-opt --heap-mib 4` to the five compact flags.
The full 131,072-sample receive windows are allocated only by receivers
that actually use them; TX-only models reserve neither ring. Normal
builds retain the original layout and compiler flags. The experimental
`--history-samples 32768 --heap-mib 3` profile reduces history retention
and may fail on peers with late E/B1 detection; it is not a general
interoperability replacement.

### Table sharing and bounded DTE queue

Add `--shared-rrc --compact-anspcm --tx-ring-bytes 8192` to the
full-history memory profile. This shares the exact RRC constants between
the two receiver paths, packs the ANSpcm reverse lookup without dropping
candidates, and reduces only the outgoing FIFO. The large incoming
decompression reserve is unchanged. See [the memory audit](../../docs/embedded_memory_audit.md)
for the per-mode evidence and the proposed 500 KiB mutable-state budget.

### Bounded CP / Phase-3 acquisition experiments

Add `--stream-cp-timing --compact-p3-result` to stream the direct
CP timing hypotheses and bound Phase-3 result allocation without
reducing their sample history. The separate `--rolling-cp-capture`
option additionally discards old received samples; use only for the
explicit constrained profile, not physical-interoperability default.
The experimental build uses `--history-samples 16384 --heap-mib 2`.
See [the memory audit](../../docs/embedded_memory_audit.md).

Regression commands from a repo root (replace build path):

```sh
cc -O2 -ffp-contract=off -ffunction-sections -fdata-sections -DHAVE_CONFIG_H \
  -I. -I/path/to/build/gen -Ispandsp-master/src -Iport \
  port/embedded/test_cp_stream_timing.c vpcm_cp.c spandsp-master/src/crc.c \
  -Wl,--gc-sections -lm -o /tmp/cp-stream-test
/tmp/cp-stream-test
cc -O2 -ffp-contract=off -ffunction-sections -fdata-sections -I. \
  port/embedded/test_p3_memory.c -Wl,--gc-sections -lm -o /tmp/p3-dense
cc -O2 -ffp-contract=off -ffunction-sections -fdata-sections -I. \
  -DEMBEDDED_COMPACT_P3_RESULT port/embedded/test_p3_memory.c \
  -Wl,--gc-sections -lm -o /tmp/p3-compact
/tmp/p3-dense >/tmp/p3-dense.txt
/tmp/p3-compact >/tmp/p3-compact.txt
diff /tmp/p3-dense.txt /tmp/p3-compact.txt
```

### Adaptive workspace

Add `--adaptive-workspace` to the constrained build to allocate the V.92
digital training receiver, V.91 startup buffer, least-squares solves and
optional V.92 diagnostics and line echo solve/tracking buffers according
to their actual lifetimes. Unlike a
fixed mode build this keeps all the modem choices. It supersedes the
fixed `--compact-scratch` arena. The echo solver snapshots exact int16
PCM instead of expanded doubles, packs the symmetric Cholesky matrix,
and releases the snapshot at fit completion or abort. Delay tracking
storage is allocated only while tracking a fitted echo. Full delay,
training and movement ranges are retained.

```sh
# Reuse each peer's allocator across modulation changes (2048 B per direction).
python3 port/embedded/test_pair.py qemu-arm /tmp/modem-arm9/peer.elf \
  --mode 92 --next-mode 91 --next-mode 32 --bytes 2048
# V.91 direct digital, 52 kbit/s default, no LAPM requirement.
python3 port/embedded/test_pair.py qemu-arm /tmp/modem-arm9/peer.elf \
  --mode 91 --bytes 8192
# Exercise forced V.91 retrain and the optional V.92 diagnostic allocations.
python3 port/embedded/test_pair.py qemu-arm /tmp/modem-arm9/peer.elf \
  --mode 91 --peer-env V91_TEST_RETRAIN_AFTER_MS=100 --bytes 16384
python3 port/embedded/test_pair.py qemu-arm /tmp/modem-arm9/peer.elf \
  --mode 92 --peer-env ME_V92_PF_LOG=1 --bytes 8192
```

`--peer-env` passes explicit settings through argv to the freestanding
newlib test peer (the test's minimal startup does not initialise a
Linux environment). It does not change the firmware ABI. See
[embedded memory audit](../../docs/embedded_memory_audit.md) for sizes,
limitations, and the remaining working set.

Echo regression (compare the complete logs, including PCM hashes):
```sh
cc -O2 -ffp-contract=off v34_line_ec_test.c v34_line_ec.c -lm -o /tmp/lec-default
cc -O2 -ffp-contract=off -DEMBEDDED_ADAPTIVE_WORKSPACE \
  v34_line_ec_test.c v34_line_ec.c -lm -o /tmp/lec-adaptive
/tmp/lec-default > /tmp/lec-default.log
/tmp/lec-adaptive > /tmp/lec-adaptive.log
diff -u /tmp/lec-default.log /tmp/lec-adaptive.log
```
