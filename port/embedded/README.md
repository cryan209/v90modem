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
