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
