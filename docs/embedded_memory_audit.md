# ARM9 modem memory audit

The actual v90modem engine was originally designed for a desktop SIP
server and offline interoperability debugging. Its sample histories,
template generators, parallel worker copies and diagnostic tools are
not representative of the memory a small dedicated modem DSP needs.
This inventory distinguishes removable overhead from protocol state.
All measurements below are for the freestanding ARM946/newlib build
(GCC 14.2.1) and a negotiated two-process G.711/LAPM call in QEMU
10.0.13; they are **not** physical DS/DSi timing measurements.

## Where the memory went

Decimal bytes, not MiB. Peak is the linked text/data/BSS minus the
reserved heap plus the measured newlib arena high-water, **per modem**,
not both peers together; stack, alignment and loader margin are extra.
Arena high-water includes allocator slack and is not the exact number
of live allocated bytes at any one instant.

| ARM946 profile | Linked bytes incl. reserved heap | V.90 peak heap | Estimated V.90 peak footprint |
|---|---:|---:|---:|
| Original full (8 MiB heap) | 15,516,204 | 7,122,768 | 14,250,364 |
| Fixed cache + LS scratch (6 MiB heap) | 13,022,908 | 5,040,832 | 11,772,284 |
| Compact B1 + CP filter (6 MiB heap) | 12,349,620 | 5,042,376 | 11,100,540 |
| Shared echo + inline CP snapshot (6 MiB heap) | 12,062,284 | 5,038,912 | 10,809,740 |
| Lazy full receive histories (6 MiB heap) | 12,053,156 | 2,942,704 | 8,704,404 |
| Lazy full history + size optimization (4 MiB heap) | 9,594,076 | 2,944,176 | 8,343,948 |
| Experimental 32,768-sample history (3 MiB heap) | 8,545,500 | 1,989,808 | 7,389,580 |

The full-history build is 41.4% smaller than its original estimated
peak, without reducing the retained sample window. The last row is
48.1% smaller but **not an equivalent interoperability profile**.

## Identified inefficiencies and corrected storage

| Location / purpose | Former cost | Change and remaining cost |
|---|---:|---|
| `v34_rx_state_t.v90_t3_raw_fx`: fixed-point copy of float raw ring | 1,048,576 per context | 8,192-byte recent cache, exact older conversions from retained float data; saves 1,040,384 per context. |
| `v34_rx_state_t.v90_t3_raw` and `v90_t3_matched`: complex float signal history | 2,097,152 per context, even TX-only B1 model and constellation normalization probe | Lazy allocation of the raw ring on primary RX; matched ring only when T/3 starts. Each remains 1,048,576 bytes when needed. TX-only states no longer allocate or clear either ring. |
| V.92 least-squares refit scratch | Separate temporary matrices in eight routines | Shared sequential 262,144-byte arena; saves 398,600 static bytes. |
| `v92_p3_eq` B1u capture | 716,800 bytes of heavily overlapping input windows and outputs | Deduplicate indexed samples while preserving validity per row: 39,696 bytes; saves 677,104. |
| `v90_cp_live` direct CP path | 320,000 bytes of temporary mixer arrays for a 5 s search | Mirrored 55-complex-sample streaming FIR, 880 bytes of stack. Output arrays still retained. |
| `g_v32bis_lec` and `g_lec` | Two 287,192-byte line echo states | Active modulation selects one; reset at training entry. Saves 287,192 static bytes. |
| Inline CP batch worker | Another copy of up to 640,000-byte received capture | Single-thread path borrows the immutable prefix; desktop worker still copies for thread safety. |
| Nonreceiver code generation | Mixture of -O2 and unoptimized -O0 objects | -Os for other files, -O2 preserved for V.34 RX; linked text falls from 2,791,324 to 2,429,724 bytes. No actual cycle claim. |

The large TX-only allocation was particularly wasteful: a B1 template
references only the transmit encoder state but `v34_init()` previously
zeroed the entire two-megabyte receive observation history as well.
`v34_normalise_data_symbol_scale()` also makes a TX probe. The
new allocation lifetime avoids both allocation and zero-fill of those
rings. A genuine primary-channel receiver still gets its full history,
including the long V.90 9.4.2.4–.5 B1 search. Both allocations are
released with their owner, and allocation failure cannot turn an
unobserved signal into valid training.

## Remaining largest opportunities

The 4 MiB-heap full-history size-optimized ELF has **5,399,772 bytes
of linked nonheap state and code**, even before a call. Its 2,429,724
bytes of text includes read-only tables (not just ARM instructions).

* **Duplicate fixed lookup tables:** the exact ELF contains 22 V.34
  receive pulse-shaper arrays of 20,736 bytes each twice, one in
  `p3_demod.c` and one in `spandsp-master/src/v34rx.c`: **456,192
  removable candidate bytes**. Across all read-only objects >=64 bytes,
  grouping the actual bytes by SHA-256 finds 479,492 duplicate bytes
  (excluding same-address aliases). Coefficients are identical; use one
  shared constant definition, not a lower-quality filter or altered
  ITU coefficient. Verify both Phase 3 paths and whole-call waveforms.
* **640,000-byte `g_v90_cp_live_samples`:** a 40-second raw 8 kHz int16
  capture. CP processing already uses a bounded search starting up to
  14 seconds before the Phase 4 hint. A streaming/acquisition-state
  approach should carry forward timing and equalizer hypotheses; blindly
  dropping old samples harms late peers. Its batch filter/search produces
  additional heap and unpredictable execution spikes.
* **Full T/3 raw/matched rings:** even after lazy allocation, the digital
  V.90 endpoint really does occupy 2 MiB for 13.65 s at 3200 baud.
  Reconstructing matched history from stored raw/PCM samples and a
  checkpointed FIR/NCO is worth investigating. Must preserve exact
  historical scale/phase or prove physical interoperability again.
  Do not equate observation history with the protocol's required sample
  pipeline; the long ring is a recovery mechanism for late detection.
* **Mode-specific live state:** `g_v92_p3_rx` 375,656 B,
  `g_v91_startup_tx` 199,936 B, `g_x2_hold_at` 65,536 B,
  `g_v92_upstream_rx` 67,176 B; investigate explicit lifecycle
  overlays rather than reserving all modulation state on every call.
  V.90/V.92 share parts of training so overlap needs evidence.
* **Echo and link state:** 287,192 B shared line echo state, 262,144 B
  shared LS scratch, 147,456 B ANSpcm reference lookup (`v92_anspcm_decode.c:byte_refs`),
  73,728 B K56flex Cholesky workspace (`k56flex_rxfe.c:L`),
  two 65,548 B upstream/downstream DTE rings and 66,816 B
  `g_data_stack`. Inspect each lifetime and maximum real negotiated
  window before reducing it. The long echo canceller supports SIP and
  long hybrid returns; a direct DS0 profile may need much less.
* **Original DS:** 4 MiB total includes ARM7/ARM9 buffers, executable
  and stack, so the remaining work is structural. Eliminate unused
  mode/code state with a selected modulation build first, then make
  the DSP acquisition incremental and profile cycles on actual hardware.
  DSi has 16 MiB, but a flat-memory ELF is not a tested cartridge.

## Reproduction and limits

`port/embedded/audit_memory.py dsi_peer.elf --heap-high 2944176`
prints the ELF section totals, large writable objects and duplicate
read-only objects by actual bytes. The numbers above are from the
full-history size-optimized profile. Use `--tool-prefix` for a
nonstandard ARM binutils path.

Build with the five existing compact flags and
`--lazy-rx-history --size-opt --heap-mib 4`. The explicit experimental
profile additionally uses `--history-samples 32768 --heap-mib 3` in
place of the 4 MiB reservation. At 9600 T/3 samples/s the observation
window is now 3.41 seconds instead of 13.65. A reference Apple USB
modem call previously detected E over six seconds late; the longer
history was added for exactly that reason. This short profile may
lose B1 on a slow real peer and must never become the desktop default.

All three new profiles ran fresh ARM946 V.32bis (14,400), V.34
(33,600), V.90 (56,000/31,200), and V.92 (56,000/48,000) paired
calls: 40,960 bytes of randomized duplex DTE data per profile with
LAPM intact. Every mode's complete two PCM streams and sample counts
matched the previous full compact build byte-for-byte. All three
V.90 calls recovered four CRC-valid CPt frames. The two size-optimized
profiles additionally passed four independent TWL ELF boot/init/200
PCM blocks/close tests each. Full-history and shorter-history results
are valid for these emulated peers, not physical hardware or CPU speed.

## Toward a 500 KiB working-RAM target

500 KiB (512,000 bytes) is a design target for **mutable modem working
state**, distinct from code and immutable coefficient tables. It is
not yet a supported build limit. On a DSP with separate program ROM
the coefficient tables do not have to compete with the receive/DTE
state; on DS ARM9 the ELF text/rodata also occupies main RAM.

### Exact table and queue reductions

The `--shared-rrc` build generates one definition and external
declarations from the eleven authoritative SpanDSP receive RRC headers.
Both V.34 primary RX and the Phase 3 demodulator reference the same 22
arrays. The generated coefficients are not transformed or regenerated;
all 456,192 bytes in each original copy matched the single shared set
in the final ELF. The audit script now finds only 23,300 bytes of other
duplicate read-only objects >=64 B, down from 479,492.

The V.92 ANSpcm inverse index (8.3.1) used 24,576 padded slots for
4,816 real candidates. `--compact-anspcm` replaces that with 4,816
packed uint16 entries, 257 uint16 offsets and 256 byte counts:
10,402 bytes instead of 148,480 including counts (138,078 bytes saved).
The exact insertion order and 96-entry-per-byte cap are preserved.
An exhaustive dense-versus-sparse test compares every bucket/candidate
and the actual decoder result for all eight law/level combinations,
with and without robbed bits and a phase reversal; the results are
identical, and both reject a non-ANSpcm input.

The `--tx-ring-bytes 8192` option reduces the outgoing DTE FIFO from
64 KiB to 8 KiB (57,344 bytes of payload capacity saved) using the
existing partial-write/backpressure contract. The **receive** FIFO
remains 64 KiB. One already-accepted 128-octet V.42bis frame can expand
to roughly 28 KB, so trimming RX the same way without fixing
decompression flow control would risk discarding valid data.

Reproduce the index equivalence test (generate SpanDSP headers by
building the embedded target first; substitute its `gen` directory):

```sh
cc -O2 -ffunction-sections -fdata-sections -DHAVE_CONFIG_H -I. \
  -I/path/to/build/gen -Ispandsp-master/src \
  port/embedded/test_anspcm_index.c v91.c -Wl,--gc-sections -lm -o /tmp/anspcm-dense
cc -O2 -ffunction-sections -fdata-sections -DHAVE_CONFIG_H -I. \
  -I/path/to/build/gen -Ispandsp-master/src -DEMBEDDED_COMPACT_ANSPCM \
  port/embedded/test_anspcm_index.c v91.c -Wl,--gc-sections -lm -o /tmp/anspcm-compact
/tmp/anspcm-dense >/tmp/anspcm-dense.txt
/tmp/anspcm-compact >/tmp/anspcm-compact.txt
diff /tmp/anspcm-dense.txt /tmp/anspcm-compact.txt
```

### Proposed mutable-memory budget (not a measured result)

| Component, for one selected modem mode and role | Target |
|---|---:|
| Live DSP (TX/RX, timing, carrier, mapper, adaptive equalizers) | 96 KiB |
| Streaming acquisition / bounded sample and symbol windows | 64 KiB |
| Phase-specific fitting/solver workspace | 64 KiB |
| Echo cancellation and delay lines | 64 KiB |
| Data-link, compression and DTE queues | 96 KiB |
| Protocol state, peripherals, stack and allocator margin | 116 KiB |
| **Total** | **500 KiB** |

The key obstacle is the current batch acquisition architecture. The
V.90 CP capture alone reserves 640,000 bytes and the full T/3 histories
reserve 2 MiB. Even eliminating every duplicate table does not solve
that. Priorities are (1) select one modulation and role, exclude
unrelated live state and share phase scratch; (2) replace the full
capture with incremental carrier/clock and CP/B1 detection and keep
only short bounded windows; (3) convert the receive filters and
equalizers to compact fixed-point kernels; (4) redesign compression
and echo storage for the actual bearer, preserving interoperability.
Qualification must include a late-E/B1 physical-peer replay, noise,
clock offsets, both laws, retrain, and exact duplex payloads. Native
paired calls alone cannot establish that a small receive window works.

### Measured after sharing/index/queue changes

| Profile | Code/read-only | Static writable, excluding heap | Peak V.90 heap arena | Estimated working RAM | Estimated total |
|---|---:|---:|---:|---:|---:|
| Full 131,072-sample history; 4 MiB heap reserved | 1,973,612 | 2,774,640 | 2,944,440 | 5,719,080 | 7,692,692 |
| Experimental 16,384-sample history; 3 MiB heap reserved | 1,973,612 | 2,774,640 | 1,859,000 | 4,633,640 | 6,607,252 |

The latter retains just 1.71 s of T/3 observations at 3200 baud, not
the full 13.65 s delayed-detection recovery window. It remains a
clean-loop constrained experiment, not the recommended default.

Both profiles ran all four negotiated V.32bis/V.34/V.90/V.92 modes:
40,960 DTE bytes exact per profile, all eight PCM stream hashes
unchanged, four strict CRC-valid CPt recoveries in each V.90 run,
and four separate 200-block TWL mailbox boot tests per profile.
The previous table-sharing-plus-TX-queue-only build also passed all
four modes byte-identically. No actual DS/DSi real-time timing result.
Two additional full-history V.90/V.92 calls each transferred 16,384
bytes in both directions (65,536 exact DTE bytes total), exceeding the
8 KiB TX FIFO and exercising partial writes and repeated wraparound.

## Streaming acquisition and bounded Phase-3 result storage

The high-water trace exposed an even larger transient source:
`p3_demod_run_internal()` and the PP-trained pass reserved
`2 * sample_count + 100` symbols and a quarter as many segments for
**each timing trial**, then sometimes kept three results simultaneously.
For the 6,400-sample Ja window this meant 12,900 x 36 B symbols
and 3,241 x 96 B segments, over 775 KB per result before allocator
overhead. The RRC loops actually emit at most one half-baud sample
per input sample, and exactly alternate full-symbol strobes. They
cannot emit more than 3,200 full symbols for that window.

Changes (explicit embedded flags, normal data/physical peer defaults
remain unchanged):

* `--compact-p3-result`: compact four small integer decision fields
  to bytes (36 -> 24 bytes per symbol, all float values intact), cap
  full-symbol storage at ceil(n/2)+2 for the RRC front end; half-baud
  or legacy mode uses n+2. Grow segment storage from 32 records on
  demand to the previous segment limit. At the normal Ja window
  length the result's initial array allocation is now 79,920 bytes
  (3,202*24 + 32*96). Retain all observed symbols and segments;
  allocation failure rejects the trial, not a fabricated match.
* `--stream-cp-timing`: the CP RRC/mixer emits through a short mirrored
  FIR ring. All 16 timing candidates consume the stream immediately
  and retain only packed 2-bit quadrants, costing at most
  16*ceil(max_symbols/4) bytes. One candidate is expanded at a time
  for the unchanged strict CRC, reset, repeated vote and repair tests.
  A second stream pass ranks only valid candidates by exactly the
  previous float phase error; reconstruct the original float strobe
  timestamps rather than allocating two int sample indices per
  symbol. This trades some additional filter computation on valid
  frames for much less transient RAM, not a claimed speedup.
* `--rolling-cp-capture`: replace the 40-second/640,000-byte CP
  array with a rolling six-second/96,000-byte array (544,000 static
  bytes saved); slide a second at a time and retain the latest five
  seconds, preserving absolute scheduling and oscillator phase.
  The ordinary direct search examines a maximum five-second window.
  Early carrier/Phase-3 history can nevertheless expire; the
  long-history adaptive fallback is disabled in this **explicit
  constrained profile**. It is not equivalent to the full
  physical-interoperability profile, especially unusually early
  CPt or late E/slow peers.

### Equivalence tests

`port/embedded/test_cp_stream_timing.c` compares the original
batch and new streaming decoders on the checked-in **physical
Courier CP/E capture**, shifted and perturbed across two carrier
hypotheses and three absolute capture origins: 96/96 CRC-valid
results, decoded bits and timing metadata identical, including
adjacent E. Both reject the zero-signal control. The existing
`test_cp_filter.c` remains bit-exact over 544,188 complex samples.

`port/embedded/test_p3_memory.c` compares old/new symbol and segment
records for twelve 6,400-sample demodulation cases (random input,
intermittent silence and a tone; 3000/3200 baud, both carriers),
plus a deliberately fragmented sequence forcing segment capacity
growth. Complete output matches (33,378 lines); no signal discarded.
Tests can be built with a host compiler using the embedded build's
`gen` headers where SpanDSP is needed; see the commands in
`port/embedded/README.md`.

In the 16,384-sample experimental history profile, the standalone
stream CP and stream+rolling profiles each passed four independently
negotiated ARM946 calls with exact DTE and PCM (40,960 DTE bytes
per profile). This preserves real training and LAPM for these
emulated peers, not proof of physical interoperability or real-time
execution. The much smaller Ja-result allocation is the main
additional peak-heap improvement; the original high-water was
dominated by Phase-3 batches, not the direct CP filter alone.

With all three acquisition options enabled and the **short-history**
profile, the linked ELF is 6,297,012 bytes including a 2 MiB heap
reservation. Code/read-only: 1,969,220 B; static writable excluding
heap: 2,230,640 B; measured V.90 arena high-water: **1,108,952 B**
(previous short-history run: 1,989,808 B). Estimated mutable working
RAM **3,339,592 B**, total **5,308,812 B** before stack/padding;
the full 500 KiB goal is not yet reached. V.92 maximum heap
941,016 B. Again all four modes transferred 40,960 B total, both
complete PCM streams identical to the previous baseline; four
strict CRC-valid CPt hits in the V.90 call, and four independent
TWL mailbox boot/200-block/close checks passed. The next structural
target is the still-resident mode-specific state (2.23 MB static
writable before allocating any call context).

## Adaptive by protocol and solve lifetime

`--adaptive-workspace` is compatible with the other embedded options and
supersedes the fixed `--compact-scratch` allocation. It does not select a
modulation at build time or disable any negotiated modulation.

* V.92 §9.5.1 digital Phase 3 RX (375,656 B) is acquired when INFO1a
  selects PCM upstream, not before negotiation and not for the analogue
  role. Keep the trained equaliser through data mode and §9.8 rate
  renegotiation, release it on a call reset or a return to Phase 2.
* V.91 §8.2 startup TX (199,936 B) is acquired for startup/retrain and
  released once B1 has actually drained, or on fallback/close.
* V.92 §6.4.2 / §9.6 least-squares temporary storage is scoped to the
  solve. The 262,144 B shared static arena is replaced with one 72,960 B
  maximum equaliser matrix or a prefilter matrix sized to the actual
  requested tap count (two 64x64 doubles = 65,536 B, not two 128x128).
  The feed-forward refit workspace is freed before a feedback-limited
  solve. No change to precision, coefficients or normal equations.
* TRN2u diagnostic captures (65,536 B), and the diagnostic's linearised
  copy (65,536 B), are not reserved during normal calls. The raw ring is
  acquired when ME_V92_SIPPY_COMPAT=1 needs the codec-grid check, and both
  rings when ME_V92_PF_LOG asks for the optional prefilter design. The
  temporary linearised copy is allocated to the captured length.
  Allocation failure returns a failed solve or an explicit call failure;
  no capacity overflow silently discards signal information.

The resulting static working set is **1,261,848 B** excluding the 2 MiB
newlib heap reservation: 968,792 B (43.4%) less than the previous
2,230,640 B. Code/read-only bytes are 1,970,388; the TWL ELF links
5,329,388 B including the reserved heap. The main remaining reservation
is the 287,192 B line echo state, followed by CP capture, K56Flex solve
scratch, V.92 upstream state, X2 hold data, link buffers and other
always-present storage. The 500 KiB target needs more than lifecycle
changes: bounded streaming acquisition and genuinely smaller filter/link
state are still necessary. The existing short-history direct profile
remains experimental, not a replacement for the unrestricted desktop
profile.

The Linux pipe harness can now close and reinitialise different modes
within the same two emulator processes, reporting newlib's live allocated
bytes before close, after close and after reopening. Unlike the
`_sbrk` arena high-water, this number decreases when memory is freed.
V.91 digital 52 kbit/s startup and data are now independently tested as
well (synchronous framing, not a claim of LAPM). The TWL mailbox smoke
test accepts the fifth modulation. None of these tests measure physical
real-time ARM9 CPU usage.

Verified on ARM946 under QEMU: fresh V.32bis 14.4k, V.34 33.6k,
V.90 56k/31.2k, V.91 52k/52k, V.92 56k/48k; 57,344 bytes total
DTE, all full DS0 streams matching the corresponding nonadaptive
reference. The V.91 forced-retrain test with 16 KiB per direction
and the V.92 optional diagnostic-enabled 8 KiB per direction also
passed (the V.92 PCM hashes were unchanged). Host prefilter and
refit-guard outputs match their default builds exactly.

A same-process V.92 -> V.91 -> V.32bis sequence passed all three
2048-byte duplex transfers. The digital answerer's live allocated
heap dropped from 763,272 B to 952 B on closing V.92; V.91
reopened at 11,472 B and closed at 952 B again. The analogue
caller closed at 33,224 B in both cases (still-resident allocations
require a separate audit). Arena high-water was not reset and is
not a measure of currently allocated data. Five independent TWL
mailbox boot, 200 PCM block and close tests passed.

Fresh-call arena high-water and conservative estimated mutable RAM
(static writable + arena high-water, excluding stack) by modulation:

| Mode | Max arena (B) | Working (B) |
|---|---:|---:|
| V.32bis | 80,832 | 1,342,680 |
| V.34 | 551,872 | 1,813,720 |
| V.90 | 1,108,928 | 2,370,776 |
| V.91 | 216,000 | 1,477,848 |
| V.92 | 940,992 | 2,202,840 |

The worst fresh-call estimated working set fell 29.0% (3,339,592 to
2,370,776 B); combined with code/read-only bytes it is still 4,341,164
B before stack/padding. This profile does not yet qualify for 4 MiB DS
mode, let alone 500 KiB working RAM.

### Adaptive line echo fitting and tracking

V.34 clause 1 calls for echo cancellation for channel separation; the
existing 96-tap line filter and its full 750 ms lag search, one-second
training window, 300 ms tail trim and ±150 ms movement tracking are
unchanged. The embedded profile now acquires two separate workspaces:

* Deferred fit snapshot: signed 16-bit original PCM, not double.
  Allocate only `6000 + 96 + 16 + train_len` samples (at most
  28,224 B instead of 112,896 B). Every sample converts exactly to
  double at use; the correlations, covariance and solve are still double
  precision. Free when the fit finishes, is aborted or a new window
  supersedes it. Retain the previous filter if allocation fails.
* Delay tracker: 71,184 B only when a fitted echo is actively tracked.
  A direct line whose fit is rejected (<6 dB) never allocates it.
  Release when tracking is disabled or a new training window opens,
  and release both workspaces on reset/disconnect. The 96x96 Cholesky
  matrix also uses its lower triangle only (37,248 B, previously
  73,728 B on the stack). The covariance recurrence and solve visit
  each element in the same arithmetic order.

ARM32 shared line echo static state: 287,192 -> 103,120 B. Total
static writable excluding the heap: 1,261,848 -> **1,077,776 B**
(184,072 B saved). Text/read-only: 1,970,828 B. No reduction to echo
delay range or DSP precision.

Default vs adaptive host logs match exactly, including whole-stream
PCM fingerprints for six synthetic echo cases: 50 ms moves at 238 and
132 ms bulk delay, two 60-second stationary cases, periodic ambiguous
correlation, and a deferred fit. A seventh no-echo test checks a
tail-trimmed deferred fit, abort/restart, identical PCM and release of
the fit and tracker allocations. AddressSanitizer/UBSan passes with
leak detection disabled (the sandbox prevents LSan's ptrace).
All five ARM946 paired calls repeat the previous reference PCM SHA256
and 57,344 DTE bytes exactly at their expected rates. All five TWL
mailbox boot/200-block/close tests pass.

| Mode | Max arena (B) | Working (B) |
|---|---:|---:|
| V.32bis | 84,232 | 1,162,008 |
| V.34 | 563,464 | 1,641,240 |
| V.90 | 1,108,232 | 2,186,008 |
| V.91 | 215,304 | 1,293,080 |
| V.92 | 952,584 | 2,030,360 |

Worst measured working estimate drops 184,768 B to 2,186,008 B.
Adding code/read-only gives 4,156,836 B, just 37,468 B below 4 MiB
**before** stack, alignment, graphics/audio transport, and other DS
runtime requirements. This is not a DS fit or 500 KiB qualification.
The next large live-memory savings must come from streaming acquisition
and from avoiding unused PHY/link state, not from compromising echo
delay support. No physical real-time measurements.
