# Non-standard modulations: what exists, what we lack

The capability summary below is current; the MICA investigation that follows
is a dated lab record. Sources: our `at_ms.c` carrier table, the Courier firmware
notes (`courier_firmware_analysis.md`), and the strings and loader stubs of the
Cisco MICA portware image (`MicaEmu/mica-portware-map.bin`).

## What the two vendor images say they implement

| Source | Modulations listed |
|---|---|
| Courier V.Everything (`SV25.XMD`, `ATI7`/`ATC8`) | HST, V.32bis, V.32terbo, V.FC, V.34+, x2, V.90 |
| MICA portware banner and `%15S` help | V.90, K56flex 1.1, V.34+ (with or without terbo), V.32terbo, V.22bis, V.22, V.21, V.23, Bell 103, Bell 212, V.110, X2, MNP 2-5, V.42, V.42bis, fax class 2/2.0, SS7/COT |

MICA `%15S` selector (portware help text): 0 V.34+ automode with terbo, 1 V.34+
without terbo, 2 V.32terbo automode, 3 V.34, 5 V.32, 6 V.90 automode, 7 V.22,
8 V.21, 9 V.23, 10 Bell 212, 11 Bell 103. `%15S2`/`%15S3` toggle V.90 / K56flex
in V.8bis. `%19S2` carries an X2 string.

## Where we stand

| Modulation | State here |
|---|---|
| K56flex | Integrated. Physical MT5634MU trials at 32/40/46 kbit/s had six exact 256 KiB transfers each way in nine attempts; the other three did not pass. Native HSF and our client have also exercised retrain; peer/rate/impairment limits remain ([k56flex_implementation.md](k56flex_implementation.md)). |
| x2 | Asymmetric digital server and byte-exact-bearer analogue client, plus symmetric DS0 mode. Checked traffic against original Courier/I-modem firmware, including client LAPM/V.42bis; rate and role limits remain (`x2_implementation.md`). |
| V.32bis, V.22(bis), V.21, V.23, Bell 103/212A, V.110, V.120 | wired |
| **V.32terbo** | No callable datapump. `AT+MS=V32TERBO` falls back to V.32bis. The 19200 probe TX and offline RX have passed data against emulated MICA; local 19200 RX and rate selection are not integrated. |
| **HST** (USR) | No callable engine datapump; same fallback. The streaming probe exchanges byte-exact 14400/450 bit/s DTE markers with the native Courier answerer. Its forward RX passes 36 KiB with sequence wrap and controlled loss recovery. Both roles pass the V.22bis handoff; only the answerer role has active HST data evidence. Offline replay covers a reversal ([hst_implementation.md](hst_implementation.md)). |
| **V.FC** (Rockwell V.Fast Class) | No callable datapump; same fallback. Original firmware peers exchange markers at 24000/26400 (3200 baud) and 28800 (3429 baud). Signature, frame and trellis code match native vectors; waveform startup and integration remain ([vfc_implementation.md](vfc_implementation.md)). |
| **MNP 2–5** | Integrated, including MNP5 compression. Independent HSF vectors pass and physical peers have carried byte-exact MNP5. V.42bis **over MNP** is still missing; ordinary V.42bis over LAPM is supported ([mnp.md](mnp.md)). |
| V.34 with terbo | not applicable to the datapump; it is a V.8/V.34 negotiation switch in MICA (`%15S0` vs `%15S1`) |

The three missing callable datapumps in this inventory are **V.32terbo, HST
and V.FC**. MNP is a protocol layer, not a modulation. x2 and K56flex have
checked peer data results, but not universal rate, role, bearer or hardware
qualification. Separate a native peer's CONNECT and marker exchange from
an engine interop result, and both from long byte-checked data.

## MICA overlay map (loader stubs in the C53 program)

The DSP overlays are chosen by small loader stubs between program `2BBA` and
`2C1D`; each picks an overlay pair, the second being the processor-role
companion, by testing a bit of `@05`/`DM 6F`:

| Stub | Overlay pair | Caller | Identified |
|---|---|---|---|
| `2BBA` | 7C / 7D | none found | 1-word files, empty |
| `2BC9` | 90 / 91 (10,020 B, largest) | `CBAC` | **no** |
| `2BD8` | 8A / 8B (6,800 B) | `07F8` | **no** (contains 1180, 600, 1200: V.21/V.22 constants?) |
| `2BE7` | 7E / 7F (5,798 B) | `C8BB` | **non-V.8 answer path**: loads when ANSam times out for S29 = 2-4 |
| `2BF6` | 8C / 8D | `0C7F` | K56flex PCM module |
| `2C05` | 80 / 81 if DM `2C` bit 10, else 8E / 8F | `1FB6`, `98F5`, `9DEB` | 8E/8F V.32bis; 80/81 **no** |

Overlays 7B (3.2 KB) and 85 have no stub in this range and are not yet
attributed; 88 is the K56flex carrier-rotation module (`mica_qam_firmware.md`).

Identification by constant scanning is **inconclusive** so far. A search of
the large overlays for rate words (19200, 16800 and so on) found only
false positives: `4B00` is a `bit 11,@00` opcode, not a rate. Carrier
constants (1920 in 7E, 3000 in 80, 1180/600 in 8A and 90) are weak hints,
not identifications. Do not read 7E as V.32terbo from this note.

## Live overlay probe (2026-10-12)

Setting: the "Modulation Standards" parameter is **S29** (`ATS29=n`; `%29M`
in the help strings). 0 V.34+ with terbo, 1 V.34+ no terbo, 2 V.32terbo,
3 V.32bis, 4 V.22bis, 5 K56flex 1.1, 6 V.90 (default). Probe: MicaEmu
`Module` with the linked C53, `ATS29=n`, `configure_call` + `start_answer`,
`core.set_coverage(True)`, then `first_exec()` of each loader stub. No peer
was attached, so this shows only what the answerer loads before negotiation.
**Caveat:** this used `start_answer` and mono framing, which the corrected
harness below replaces. The loader result (8E/8F first, 7E/7F at the ANSam
timeout for S29 = 2-4) did survive the correction; the timings did not.

| S29 | Stubs hit in 30M instructions |
|---|---|
| 0, 1, 2, 3, 4, 5, 6 | `2C05` only, taking the 8E/8F branch (cycle 21.50M for 2-4 and 6, 21.52M for 1 and 5) |
| 2 and 3, run 250M | additionally `2BE7` (7E/7F) at cycle 154,087,137, identical for both |

Conclusions, and their limits:

- **No terbo-specific overlay is selected by S29.** V.32terbo (2) and V.32bis
  (3) load the same overlays at the same cycles. Any terbo behaviour must live
  inside 8E/8F (rate mask or R-word table) or in a later stage.
- Every setting starts the answer in 8E/8F, so 8E is the generic answer
  overlay, not only V.32bis; the earlier "8E is V.32bis" wording is true of
  its transmitter and gates, not of how it is selected.
- 7E/7F loads at the same late cycle for both, which points to an
  answer-timeout/fallback path rather than a modulation. Not verified.
- Untested: a calling peer. With a V.32 AA/AC or V.8 CM tone fed in, the
  negotiated stage may load others. 90/91, 8A/8B and 80/81 never loaded here.

### Why the earlier injected-caller runs saw nothing (corrected)

The first caller injections (`inj.py`, `v8inj.py`, `tone.py`) were wrong, and
their conclusions ("the answerer never advances", "mirrored tone phases") are
withdrawn. Three harness errors, all visible in `mica_line.cpp`:

1. **Two lanes.** One C53 carries two channels as alternating G.711 octets.
   Channel 0 is the even lane of `g711_tx()`; the receive queue must get each
   sample duplicated into both lanes. Reading the interleaved stream as mono
   produced the mirrored spectra and a doubled time base.
2. **Call start.** The answer is `host.dsp_command(0, 0xA0, [0])` after
   `configure_call`, as `mica_peer_probe.py` does, not `start_answer`.
3. **V.8bis.** S53 (V.8bis) holds the first seconds of the answer; the
   answerer's first 2 s are silence either way.

`tools/mica_overlay_probe/call3.py` is the corrected harness.

### What the answerer actually does (S29, correct framing, 2026-10-12)

ANSam (2100 Hz, AM) starts at 2.0 s. Then it depends on S29:

| S29 | Answerer | Evidence |
|---|---|---|
| 0, 1 (V.34+ automode, with / without terbo), 5 (K56flex), 6 (V.90) | V.8: JM at ~4.1-4.4 s, modulations `0xA16` = V.21, V.22, V.23, V.32/V.32bis, V.34 | SpanDSP V.8 caller offering every modulation |
| 2 (V.32terbo), 3 (V.32bis), 4 (V.22bis) | **no V.8**: ANSam times out at 6.0 s, overlay 7E/7F loads (the non-V.8 answer path), V.8 caller fails at 8.6-9.4 s | same caller; loader trace |

Plain V.32bis caller (no V.8, SpanDSP, AC from 0 s or 3 s): start-up
completes against S29 = 0, 1, 2, 3, 5 and 6 at 14400, and not against S29 = 4.
The channel handler reaches `35d70` at about 10.5 s (about 9.5 s when the caller
starts at 0 s).

### V.32terbo is a V.32bis R-word extension (new)

`V32BIS_TRACE=1` prints the 16-bit words the caller decodes. MICA's opening
rate signal differs:

| S29 | R word from MICA |
|---|---|
| 2 (V.32terbo) | `0xFFF0` |
| 0, 1, 3 | `0x9FF0` |

Bits `0x2000` and `0x4000` are the difference: two extra bits in the rate
word, beyond V.32bis Table 5, which has five rates (4800, 7200, 9600, 12000,
14400; mask `0x1660`). SpanDSP ignores them (its decoder masks to the five
known bits). Two extra bits fit the two extra terbo rates, 16800 and 19200,
but that mapping is inferred, not read from a document.

DSP configuration agrees. Snapshots of DSP data memory 1.5M instructions after
`0xA0` (`cfg.py`) show S29 = 2 matching S29 = 0 (the "with terbo" setting)
and S29 = 1/3/4/6 matching each other across a block of words:

- `E6D0`: `0x00FF` (terbo, and `0x3FFF` for 0) against `0x003F` (V.32bis); two
  more bits set, which would fit the same two extra rates;
- `8D45`, `8D49`, `8E0E..8E4B` (including tables at `8E24..8E38`),
  `EC04..EC13` (a repeating four-word table), `EC80`, `EC84`, `D9FB`/`ED1D`,
  `DA63`, `E6CD`: terbo values for 0 and 2, standard values for the rest.

What is not known: the data-mode constellations and trellis for 16800 and
19200, the exact meaning of the two R bits, and how the caller echoes them.
SpanDSP cannot be the peer for that, because it will not offer those bits.
The `EC04..EC13` and `8E24..8E38` tables are the first place to look for the
terbo mapper, since they are the words that change.

### Echoing the terbo bits (patched caller, 2026-10-12)

`v32bis_set_rate_signal_extension(s, bits)` (vendored `v32bis.c`, default 0,
so the engine is unchanged; `v32bis_*` tests pass) ORs B13/B14 into the rate
signals the caller sends in the clause 6 dialogue. Against MICA, caller starts
at 3 s, `EXT` is the bits sent in R2:

| S29 | EXT | MICA R1 | R3 | Start-up |
|---|---|---|---|---|
| 2 | 0 | `0xFFF0` | `0x9990` (14400), E `0x999F` | completes |
| 2 | `0x2000`, `0x4000` or `0x6000` | `0xFFF0` | **none decodable** | does not complete |
| 3 | `0x6000` | `0x9FF0` | `0x9990` | completes, bits ignored |

- MICA keys on the **presence** of a terbo bit: each of B13 and B14 alone gives
  the same result as both. At S29 = 3 the bits make no difference, so this is a
  terbo-mode behaviour, not a general V.32bis one.
- After our R2, MICA at S29 = 2 leaves the standard sequence. Its signal is
  identical to the standard run until about 8.5 s, then 1.5 percent lower
  power in 20-28 s (rms 3292 against 3343, the same for all three EXT values),
  and the caller never frames an R3. SpanDSP can only frame the standard
  sequence, so what MICA sends after R2 is **not decoded**. I do not know
  whether it is a 16800/19200 R3, a longer training, or an error path.
- (Superseded by the demodulation below: what MICA sends is R3 `0xC990`.)
- So the handshake gate is found (terbo needs a terbo bit in the caller's
  R2) but the terbo continuation is not read. Next: capture MICA's lane-0
  audio for that call (`call3.py` writes `mono_<S29>_<EXT>.bin` as G.711) and
  analyse it by hand with a 4-point symbol demodulator at 2400 baud, 1800 Hz,
  starting around 8 s, to see what replaces R3.

### What replaces R3: `0xC990` (demodulated, 2026-10-12)

`tools/mica_overlay_probe/demod/` is a small pure-Python V.32bis demodulator
for MICA's lane-0 audio: mix down from 1800 Hz, 61-tap low-pass, symbol
timing from the 2400 Hz line in |z|^2 (sampling offset 0.75), 4th-power
carrier tracking kept continuous across blocks, then SpanDSP's own startup
word decoding (differential decoder, 23-bit self-synchronising descrambler,
tap 4 for the answerer). Validated on the standard run: S (`0xAAAA` x 21),
S-bar (`0x3333` x 29), **TRN matches the scrambled-ones sequence for 4400
consecutive symbols with no errors**, then `0x9990` (R3 selecting 14400)
exactly as SpanDSP's trace reports. Pitfalls found on the way: the state
numbering needs the mirrored constellation order (`[0,2,3,1]`; the obvious
order matches only 50 percent of TRN), and the per-block 4th-power
derotation must be unwrapped against the previous block or differential
decoding breaks at every block edge.

Timeline from the recordings (mono time, S29 = 2, caller started at 3 s):

| t | Standard run | Echoed bit (`0x6000`) |
|---|---|---|
| 3.5-7.0 s | first sequence: S, S-bar, TRN1, R1 (`0x9FF0`; `0xFFF0` at S29 = 2) | same |
| 7.0-8.0 s | MICA silent, waiting for our R2 | same |
| 8.4-8.6 s | second sequence: S, S-bar | same |
| 8.61-10.46 s | TRN2 (4400+ symbols, exact scrambled ones) | same, identical audio |
| 10.456 s | R3 `0x9990` x22, E `0x999F`, then dense data | R3 = **`0xC990` x502** if the caller never answers (4016 symbols, 1.67 s) |

`0xC990 ^ 0x9990 = 0x5000`: **the 14400 bit (B12) is cleared and B14 is set.**
So in terbo mode R3 names the extended rate by B14 instead of B12. Offering
B13 alone, B14 alone or both (`EXT` = `0x2000`, `0x4000`, `0x6000`) gave the
same MICA behaviour, and its power after 20 s was identical, so MICA picked
the same rate each time; with only B13 offered it still answered B14, which
means the answerer chose its own best terbo rate rather than echoing ours.
The most natural reading is B14 = 19200 and B13 = 16800 (higher rate on the
higher bit), but **that mapping is inferred, not observed**: nothing here
has measured the data rate.

(Corrected: an earlier version of this table put R1 and R3 in one sequence; the
caller's trace shows R1, a silence of about a second while MICA waits for R2,
then a second S/S-bar/TRN of 4464 symbols before R3. The audio agrees.)

MICA repeats R3 until it sees E and, getting none (SpanDSP does not accept
`0xC990` as a valid rate signal, so the caller never sends E), times out
after about 1.67 s. The caller side therefore stalls at R3, not at R1/R2: the
gate (a terbo bit in R2) and the answer (`0xC990`) are both understood now.

### Answering with E `0xC99F` (probe caller, 2026-10-12)

`v32bis_set_terbo_probe()` (default off) makes the caller accept an R3 that
names its rate by B13/B14 only, in the TRN-to-R framing stage and the E
stage, and answer with E = that word | `0xF`. The caller's receiver also
traces when it drops back to S search (`V32BIS_TRACE=1`: "rx power ... back to
S search"); that is the normal silence after R1, seen in the standard run too.

Against S29 = 2 with `EXT=0x6000`:

- the caller frames `0xC990` after 4464 symbols of TRN2, exactly as it frames
  `0x9990` in the standard run, and sends **E `0xC99F`**;
- MICA answers with its own **E `0xC99F`** at the same position as the
  standard `0x999F`. So MICA accepted the terbo rate selection and left the
  rate negotiation: E-for-E mirrors the standard dialogue;
- after E, MICA runs at 2400 baud like the standard run, and its audio is the
  standard run's until 10.456 s. The symbol-power kurtosis (E|s|^4 over
  (E|s|^2)^2 of the demodulated symbols, best sampling instant) is **1.363**
  for the standard 14400 run (what a 128-point cross constellation gives) and
  **1.41-1.42** for the terbo run: a different constellation, not noise at the
  same density. Uniform square QAM tops out near 1.40, so a value above that
  also says the points are not uniformly spread (non-uniform amplitudes, or
  our equalizer-less demodulator's ISI adding to it).

Not established: the data rate. SpanDSP has no constellation for it, so the
caller's data-mode receiver does not lock (`done` stays 0) and no payload is
read. The next measurement is an equalized, decision-directed constellation
of MICA's data signal, from which the number of points follows.

### Counting MICA's terbo constellation (equalized, 2026-10-12)

Method (`tools/mica_overlay_probe/demod/`, pure Python): resample the 1800 Hz
baseband to T/2 with a windowed sinc (the first cubic interpolator left too
much noise), train a 32-tap fractionally spaced LMS equalizer with a carrier
PLL on the **known** second TRN (4400 symbols, scrambled ones; mirror=True
state order; after aligning on a correlation peak 3 half-samples in, the
training MSE is 0.0002), keep those weights through the data that follows,
then refine them decision-directed against a lattice. Lattice parameters come
from a 2-D Fourier scan over spacing and rotation, which does not need the
carrier tracked first (the 4th-power tracker is unreliable on dense
constellations).

Control (the standard 14400 run, mono time 11.5-17.5 s):

| | |
|---|---|
| lattice spacing d | 0.2256, rotation 12-16 deg to the TRN frame, odd lattice (offset 0.5 d) |
| lattice score | 0.94 (1.0 = perfect); rms distance to nearest site 0.08 d |
| occupied sites | **128**, the same at every threshold from 0.1 to 0.5 of the mean |
| rows and columns | **12 and 12**, exactly the V.32bis 128-point cross |
| ranked-occupancy knee | at rank 126-128 |
| 6P/d^2 + 1 | 124 (3 percent under the true 128) |

Terbo run (S29 = 2, caller echoing B13/B14, after E `0xC99F`), same method:

| | |
|---|---|
| symbol rate, carrier | 2400 baud, 1800 Hz (unchanged) |
| lattice spacing d | **0.105-0.110**, same orientation (12 deg), same odd offset; the secondary peak at 0.075 and 57 deg is the lattice diagonal d/sqrt(2), not a finer lattice |
| mean power | 1.00 against 1.05 for the standard run (same equalizer scale) |
| 6P/d^2 + 1 | **525-545** (about 560 after the control's 3 percent) |
| rows / columns | about 28 blurred, edge counts taper over about 8 rows |
| sites above half the typical count | 513 (577 at 0.3, 603 at 0.1) |
| knee | none: occupancy falls smoothly from 41 to 9 between rank 0 and 580 |

So the data constellation has **roughly four times as many points as the
standard 128, most consistent with 512** (9 bits per symbol). 256 is excluded
(it would need d = 0.153) and so is 1024 (d = 0.077). With V.32bis's one
trellis bit that is 8 data bits per symbol: **8 x 2400 = 19200 bit/s**, which
fits B14 = 19200 and gives B13 = 16800 (7 data bits, 256 points) by elimination
of the neighbours. If MICA's terbo mode used no trellis, 9 data bits would be
21600; nothing here distinguishes the two.

What this does not show:

- **No cell-exact count.** The terbo clusters never resolve: rms distance to
  the nearest site stays at 0.3 d. Borrowing the equalizer that converged on
  the standard run changed nothing, so it is not equalizer error. A single
  uniform lattice may be the wrong model (warping, shaping or precoding would
  broaden every peak); I tried a radius-split spacing fit, but it is invalid
  for truncated sets and gave nothing.
- The estimate is a power/spacing one, good to about 5-10 percent, not a count.
- B13/B14 to 16800/19200 and the trellis question remain inferred.

### The terbo constellation is warped, not shaped (2026-10-12)

Why the earlier terbo clusters never resolved: the points do not sit on a
uniform lattice. A windowed local fit (Hann-weighted 1-D lattice spacing along
lattice rows and columns, `demod/warp2.py`) gives, for the same equalized
data:

| | standard 14400 (control) | terbo run |
|---|---|---|
| spacing at the centre | 0.2253 | 0.1011-0.1058 |
| spacing at \|x\| = 0.5 | 0.2253 | 0.1067 |
| spacing at \|x\| = 0.7 | 0.2253-0.2257 | 0.1094-0.1122 |
| spacing at \|x\| = 0.9-1.05 | 0.2253-0.2262 | 0.1145-0.1185 (clipped by the fit range) |
| local lattice score | 0.92-0.94 everywhere | 0.90 near the centre falling to 0.24 at the rim |

So the control is uniform to +-0.4 percent and the terbo spacing grows by
10-17 percent towards the edge, symmetrically on both axes. It is anisotropic:
the tangential spacing near r = 0.8 is 0.1055 against about 0.115-0.118
radially, which is what a radial map `r -> g(r)` of a uniform lattice gives.
Locally the lattice is crisp (score 0.9 on a single row), so the blur in the
global fits was the warp itself.

Fitting `g(r) = r (1 + a r^2 + b r^4)` (in the equalizer's unit-power scale)
by maximising the lattice score of the unwarped points (`demod/unwarp.py`,
`unwarp2.py`): the score goes **0.28 (no warp) -> 0.62** at a = 0.08-0.085,
b = 0, and the pre-warp lattice spacing is d0 = 0.1006. After unwarping:

- the ranked site occupancy now has a **knee at rank 510-525** (counts 21,
  19, 16, 13, 7, 1 at ranks 450, 480, 500, 510, 520, 540); before it only
  tapered;
- sites at or above 0.25, 0.35 and 0.50 of the mean count (27.3 for 14000
  symbols over 512 sites): **525, 517, 509**;
- the region is a **circle**: the farthest site in each of twelve 30-degree
  sectors is 12.7-12.8 cells from the centre (pi x 12.75^2 = 511), 26 rows
  and 26 columns, row lengths 5, 10, 14, 18, 20, 20, 22, 22, 24, 24, 26, 26,
  25, 25, 26, 26, 24, 24, 22, 22, 19, 20, 17, 13, 10, 5 (509 in all);
- **no probability shaping**: mean count per site in five radial bands is
  26.3, 27.1, 27.1, 28.1, 25.1 (expected 27.3 for 512 equiprobable points),
  and the control is flat as well (111.0 to 107.8). A shell-mapped
  (Gaussian-like) distribution would fall with radius; this does not.

So the data constellation is **about 512 equiprobable lattice points in a
circular region, with a radial warp that stretches the outer points by 10-17
percent**. 512 points is 9 bits per symbol, and the earlier 19200 bit/s
reading (8 data bits plus one trellis bit at 2400 baud) now rests on a count
(509-525 sites) and not only on a power estimate.

Limits: the cluster spread after unwarping is still 0.24 of the spacing, so
this is a threshold count, not a resolved one; the warp is a two-parameter
polynomial fitted by score, not a recovered formula (V.34's nonlinear
encoding is a similar idea, but nothing here identifies the function); and
trellis, rate-to-bits mapping and the B13 = 16800 reading are still inferred.

### Against V.34's nonlinear encoding (2026-10-12)

V.34's nonlinear encoder (clause 9, implemented in `v34tx.c` and exercised by
`v34_data_test.c`/`v34_phase4_16pt_test.c`) maps each point x to
`y = x * phi(zeta)`, `zeta = 0.3125 |x|^2 / E`, `phi = 1 + zeta/6 + zeta^2/120`
(the series of sinh(sqrt zeta)/sqrt zeta), with E the average energy of the
unwarped constellation. Tested as a one-parameter family `zeta = c r^2`
against the terbo data (`demod/v34nl*.py`, `v34curve.py`):

**The shape fits.** Measured spacing ratio to the centre (unclipped, Hann-
windowed local fit along central rows; the control gives 1.000 +-0.004 at every
radius) against the V.34 family at its best c = 0.48:

| radius (equalizer units) | 0.30 | 0.60 | 0.90 | 1.15 |
|---|---|---|---|---|
| measured, radial | 1.020 | 1.089 | 1.178 | 1.275 |
| V.34 form, c = 0.48 | 1.021 | 1.083 | 1.178 | 1.278 |
| V.34 form, c = 0.377 (the V.34 value, below) | 1.017 | 1.066 | 1.144 | 1.226 |

Four points, one parameter, agreement to 0.5 percent. The lattice-score fit
agrees: the best one-parameter V.34 family scores 0.614 (c = 0.46-0.54) against
0.616 for the free polynomial. The tangential spacing, measured more roughly,
is 1.015, 1.015 and 1.104 at 0.3, 0.6 and 1.15 against 1.007, 1.027 and 1.091
predicted at c = 0.48.

**The strength does not match V.34's constant.** V.34 fixes `c = 0.3125 / E`.
Measured on the unwarped constellation, E = 0.83 (a 512-point disc of radius
12.75 cells x 0.1010 = 1.288 has E = R^2/2 = 0.829; the unwarped data agree),
so V.34 predicts **c = 0.377** and a rim zeta of 0.625 for any equiprobable
disc. The fits want **c = 0.48 (0.46-0.50)**, rim zeta about 0.80, i.e. an
effective constant `c x E` of **0.40 +-0.03** instead of 0.3125, 27 percent
stronger. At c = 0.377 the radial misfit is 0.0044 in squared ratio against
0.0002 at the optimum, about twenty times worse, and the errors are 3-5
percent where the estimator is good to about 0.5 percent. The lattice score
alone cannot make this call (0.594 against 0.614, about 1.5 sigma), the
curves can.

So: **the same nonlinear-encoding family as V.34, with a larger constant
(about 0.40, perhaps 2/5)**. Not excluded: a bias in the local-spacing
estimator on a chirped lattice that the flat control cannot reveal, or an
equalizer scale error (it would shift r and c together); and the 0.40 is one
measurement from one call. The next test is a second recording, and the
V.34 field that signals the encoder in MP (Table 23's bit 31) has no terbo
counterpart that I know of.

### Second recording (2026-10-12): the warp constant replicates

A fresh terbo call, recorded with `EXT=0x4000 PROBE=1 call3.py 2 0 45 0 4.5`:
caller started at 4.5 s instead of 3 s, **B14 only** instead of B13+B14, so
the timing (TRN2 at 10.105 s instead of 8.607 s), the echoed word and the
random payload all differ. The caller framed R3 `0xC990`, answered E
`0xC99F`, and MICA answered `0xC99F`, exactly as before. `demod/gen.py` now
finds TRN2 and the lattice rotation itself (it reproduces the first
recording: TRN at 8.607 s, MSE 0.00017). Second recording: TRN match 300 of
300, training MSE 0.00017, lattice score 0.43 before refinement.

Radial spacing ratio to the centre, same windowed fit as before
(`demod/curve2.py`; four estimates per radius, x and y, both signs):

| radius | 0.30 | 0.60 | 0.90 | 1.15 | best V.34-family c |
|---|---|---|---|---|---|
| recording 1, original analysis | 1.021 | 1.084 | 1.178 | 1.272 | 0.47 (0.46-0.49) |
| recording 1, generalised pipeline | 1.025 | 1.089 | 1.184 | 1.279 | 0.49 (0.47-0.50) |
| recording 2 | 1.022 | 1.084 | 1.182 | 1.279 | 0.48 (0.47-0.50) |

Three fits of c from two different calls agree to 0.02, against V.34's
prediction of 0.377. The scale-independent product kappa = c x E (E is the
mean energy of the unwarped points, so an equalizer scale error cancels):

| | c | E (unwarped) | kappa = c x E |
|---|---|---|---|
| recording 1 | 0.49 | 0.826 | 0.405 |
| recording 2 | 0.48 | 0.827 | 0.397 |
| V.34 | | | 0.3125 |

So the effective constant is **0.40 +-0.01, 27 percent above V.34's 0.3125**,
and it is not an equalizer-scale artefact (kappa is invariant to it). That
disposes of the second explanation I left open; a bias in the local-spacing
estimator on a chirped lattice is still not excluded, but the estimator
reproduces a flat control and the same curve in two independent calls.

The constellation checks replicate too, and recording 2 is cleaner:

| | recording 1 | recording 2 |
|---|---|---|
| lattice score after unwarp | 0.62 | 0.77 |
| sites >= 0.25 / 0.35 / 0.5 of the mean count (27.3) | 525 / 517 / 509 | **512 / 512 / 512** |
| sites >= 0.65 | 494 | 499 |
| rows kept | 26 | 26 |
| farthest site per 30-degree sector (cells) | 12.7-12.8 | 12.7-12.7 |
| mean count per site, five radial bands | 26.3 27.1 27.1 28.0 25.8 | 26.3 27.1 27.1 28.2 26.8 |

A plateau of exactly 512 over a threshold range from 0.25 to 0.5 is a direct
count, not an estimate: **the terbo data constellation has 512 points**,
equiprobable, in a circular region of radius 12.75 cells, radially warped by
V.34's nonlinear-encoding function with kappa about 0.40.


### The terbo data is trellis-coded: 8 data bits + 1 code bit (2026-10-13)

Test (`demod/trellis*.py`, run on both recordings): unwarp with c = 0.48/0.49,
slice the 14000 equalized symbols to integer lattice sites (0.35 / 0.77
percent fall off the 512-site set), label each by its coset of an index-N
sublattice of Z^2, and measure block entropy of the label sequence
(Miller-Madow corrected).

- **No code at depth 2, a code at depth 3-4.** Every coset label is uniform and
  memoryless to three symbols (index 4: 2.000 bit, index 8: 2.997-3.000 of
  3.000, all 15 index-8 sublattices tried). Only the standard Ungerboeck
  partition Z^2 > 2RZ^2 (index 8, `L=<(2,2),(0,4)>`) drops at the fourth
  symbol: H(4th | previous 3) = **2.20 bit** (recording 2) and 2.52 (recording
  1, noisier), against 3.00 for the other partitions. A synthetic 8-state
  systematic code run through the same estimator gives 2.00, so the method is
  sensitive; a 0.35 percent slicing error rate accounts for the excess over 2.
- **What is constrained is the checkerboard parity** p = (i+j) mod 2 (the
  Z^2 > RZ^2 split). Given the previous three labels the next label lies in
  a set of about four labels (439 of 512 contexts, recording 2), and the
  supports seen most often are exactly the two parity classes {0,2,5,7} and
  {1,3,4,6} (438 of the 2570 four-label contexts show a clean one). p given the previous
  1 or 2 labels: 49 / 47 percent error (chance); given 3: **4.4 percent**
  (recording 1: 13.6), given 6: 0.2 (0.5). It is a function of the past,
  with a memory of three symbols.
- **Which bits matter.** Reducing each lagged label to a coarser class shows p
  depends on: the parity of the label 3 back; (a, b0) of the label 1 back; and
  (p, b1) of the label 2 back, where a = i mod 2 and b = (j - 2 floor(i/2))
  mod 4 = b0 + 2 b1. That is five bits of the past, 1 + 2 + 2, not a simple
  GF(2) sum in this basis (best linear fit only 73 percent: the labels form
  Z2 x Z4, so the differential encoding is mod 4).

So the 512-point constellation carries **one redundant (code) bit per symbol:
8 data bits x 2400 baud = 19200 bit/s**, and the B14 = 19200 reading no longer
rests on an assumed trellis. The 21600 alternative (no code) is excluded.
B13 = 16800 (7 data bits, 256 points + code bit) is still inferred; no
recording has used it.

Not established: the code's exact form (state count, polynomials, the
differential encoding of the data bits). The five-bit dependence is
consistent with an Ungerboeck-style coder on top of a mod-4 differential
encoder like V.32bis's, but I have not fitted one; V.32bis's own coder with
its 128-point lattice is the obvious first candidate to adapt. The scrambler
is not accounted for either (it sits before the coder, so it does not affect
this test).


### The coder is V.32bis's 8-state coder (2026-10-13)

Fitting (`demod/minimize.py`, `replay_rec1.py`, `cmp_map.py`). Not found by
guessing: a first fit of the spandsp table to the labels at chance (50 percent)
because it assumed a particular output bit and a fixed label-to-dibit map.
Found by inference instead:

1. Label each sliced symbol with Ungerboeck bits (z0, z1, z2) for the chain
   Z^2 > RZ^2 > 2Z^2 > 2RZ^2 (z0 is the checkerboard parity).
2. The next z0 is a deterministic function of the previous three full labels
   (128 histories; 620 of 13997 symbols disagree with the majority, the slicing
   noise).
3. Moore-minimise that function over the 8 possible next labels: **exactly 8
   states**, consistent for all 128 histories. Output z0 is a function of the
   state alone; the other two label bits (z1, z2) drive the transition, four
   ways from every state.
4. Compare with the V.17 / V.32bis coder in `spandsp-master/src/v32bis.c`
   (`convolutional[8][4]`, `s' = conv[s][d]`, Y0 = bit 2 of s' = bit 0 of s).
   The recovered machine is **isomorphic to it**: four isomorphisms exist
   (they differ only by the unobservable initial state and Y0 polarity), and
   they require the dibit d to be assigned to the lattice cosets with a
   different permutation in the Y0 = 0 and Y0 = 1 classes. With a single
   permutation for both classes there is no isomorphism, and the graph does not
   match with output bits 1 or 2 either.
5. Replaying `conv` directly on the sliced labels predicts Y0 correctly for
   **94.6 percent of 14000 symbols (recording 2) and 86.2 percent (recording 1,
   noisier slicing, after a 90-degree lattice rotation)**, against 51 percent
   for the same labels in shuffled order. The shortfall is the model's recovery
   after a mis-sliced symbol (memory three), not a different code: the 128
   history rows have no inconsistent entry.

So the terbo trellis is V.32bis's 8-state rate-2/3-style convolutional coder
operating on a 512-point lattice, with 8 data bits + 1 code bit = 19200 bit/s
(B14).

What differs from V.32bis, and what is not shown:

- V.32bis's own subset labelling is not periodic on any index-8 sublattice (its
  (d, Y0) labels are not a function of any coset: `demod/cmp_map.py`), whereas
  MICA's lattice is labelled by cosets of 2RZ^2. So the point-to-label map is not
  the V.32bis one, even though the coder is. The per-class dibit permutations
  are determined only up to the four isomorphisms.
- The differential encoder in front of the coder (V.32bis Table 3) and the
  scrambler are not yet checked; the replay uses d as read off the labels, so
  it tests the convolutional part only. Undoing the differential encoder is the
  next step, and the first test that the descrambled bit stream is sensible.
- Initial state, and the mapping of the remaining uncoded bits (the other 6 of
  8 data bits) to the position inside a coset, are unexamined.


### Differential decode and descrambling (2026-10-13)

`demod/descramble.py`, `register3.py`, `uncoded.py`. With the coder known, the
dibit d of each symbol is read off the coset labels, the differential encoder
(V.32bis Table 3, `d = d_prev + Q mod 4`) is undone as `Q = d[n] - d[n-1] mod 4`,
and Q1 = bit 0, Q2 = bit 1 are tested against the V.32bis scrambler.

- **Scrambler = GPA, 1 + x^-5 + x^-23 (the answerer's), on all-ones input.**
  For marks, the 8th power of the recursion gives a test that needs only Q1/Q2
  (the other six bits of each 8-bit group drop out): z[m] ^ z[m-5] ^ z[m-23]
  = 1. It holds for **both** bit streams (95.7 / 95.2 percent over the whole
  record, 86.4 / 86.6 percent in recording 1), against 49.7 percent for the
  caller's GPC (lags 18, 23) and 50 percent for neighbouring lag pairs.
- **After the start of the data it holds exactly.** The violation rate per 1000
  symbols is 0.476, 0.131, then **0.000 for the remaining 12000 symbols** in
  recording 2; recording 1 reaches zero after about 4000 symbols (0.49, 0.51,
  0.52, 0.38, then 0.000). The 95.7 percent above is therefore the
  pre-data stretch, not slicing noise: the sliced symbols and the coder and
  differential decode are error-free in the clean region. What those first
  1500 / 4000 symbols are (the tail of the startup, or data before the
  scrambler locks) is not examined.
- **The register is recoverable and reproduces everything.** On the clean
  region the 23-bit register solves by GF(2) elimination (RANSAC over the
  symbols, `register.py`); Q1/Q2 are then reproduced **23998 / 23998** bits
  (recording 2: register 0x2782f9) and 18998 / 18998 (recording 1:
  0x6e67e1). Any two adjacent bit positions k, k+1 fit equally (the position
  shift is absorbed by the register), so Q1 precedes Q2 and nothing else about
  the group order is fixed by marks.
- **The six uncoded bits are the next six scrambler bits, and select the
  point inside the coset.** The predicted word of each symbol is a function of
  the lattice site: **11999 / 11999 and 9499 / 9499 symbols** equal their
  site's word, 9.8 / 11.6 percent when the words are shuffled between
  symbols. All 512 sites are seen, the 64 sites of each coset carry 64
  distinct words, so the map site <-> (coset, 6-bit word) is a bijection
  (`terbo_site_words.json`, in each recording's own lattice frame, which are
  rotated 90 degrees relative to each other).

So the whole chain is now accounted for, at 8 data bits per symbol and 2400
baud: scrambled ones (GPA) -> 8-bit group (Q1Q2 then six uncoded bits) ->
differential encoder on Q1Q2 -> V.32bis 8-state coder -> coset (Y0, d) + the
six bits choosing 1 of 64 points -> the 512-point lattice with the radial warp.
MICA was sending marks, so the descrambled output is all ones; the payload
path (a descrambler on real data) is the same code with a different input.

Remaining: the structure of the six-bit point map (it is a table here, not a
formula; V.32bis's own mapping is the thing to compare), the unscrambled
stretch at the start, and a data run to test the descrambler on non-constant
input. B13 = 16800 is still untested.


### The six-bit point map (2026-10-13)

`demod/pointmap.py`, `pointmap_gen.py`. The measured table (site <-> 6-bit word,
per coset) has a closed form: **the word is the point's rank by energy inside
its coset.**

- With the centre at the middle of a unit cell ((0.5, 0.5) in recording 2's
  frame, (0.5, -0.5) in recording 1's), the word never leaves its equal-radius
  block: 0 of 512 words outside it, against 319-461 for any other centre. So
  points are numbered by increasing distance from the centre, 0..63, in each of
  the eight subsets.
- Ties (the points on one circle in one coset, 2-4 of them) are broken by
  **(x + y ascending, then x descending)**, and the frame for that rule is
  rotated by a multiple of 90 degrees that depends on the coset: all 16
  coset-recording cases fit exactly with one rotation each (no case fits two).
  In recording 2's frame the rotation is 2a + parity, with a = i mod 2 and
  parity = (i + j) mod 2; the other two bits of the coset do not matter, so
  four rotations serve eight cosets.
- **The 512-point set is generated by the same rule**: each coset takes its 64
  lowest points in that order. It is not the 512 points nearest the centre (the
  boundary shell r^2 = 162.5 holds 24 points and 16 are in, split by coset:
  that rule gets 501 / 512 words). Generated set and words match the measured
  ones **512 / 512 in both recordings**, with the rotation table above the
  only fitted constants. Because rank uses r^2 of the *unwarped* lattice, the
  radial warp does not change the order.

Why it looks like this: the six bits are uniform (scrambled marks), so every
point of a subset is equally likely; numbering by energy is how a mapper would
generate a 64-point subset from a rule rather than a table, and it explains the
circular outline and the absence of shaping measured earlier.

Why the rotation is 2a + parity: it is not an extra rule. **The point map is
invariant under a quarter turn about the cell centre**: with R(i, j) = (1 - j, i)
(recording 2's frame), word(R p) = word(p) for **512 / 512 points** in both
recordings. R carries each coset onto another coset with the identical word
layout, and the eight cosets fall into two 4-cycles under R, (0,0) > (1,0) >
(1,1) > (0,1) and (0,2) > (1,2) > (1,3) > (0,3). So only two cosets have
independent orderings, the cycle representatives (0,0) and (0,2), and every
other coset's order is the representative's turned through R^k. The "rotation
of the tie-break frame" is that k read backwards (4 - steps mod 4), and
2a + parity is just the position of (a, parity) along the cycle
(0,0), (1,1), (1,0), (0,1). The other bit of the coset (the one that
distinguishes the two cycles) does not enter, as measured.

In coder terms (recording 2's frame, the dibit d from the iso found earlier):
R flips Y0 and subtracts 1 from d (mod 4), for all eight cosets; R^2
keeps Y0 and adds 2. That is the V.32bis quadrant symmetry: a 90-degree phase
rotation of the received signal changes the dibit by a constant, which the
differential encoder absorbs, and the six-bit word is untouched. (Flipping Y0
is because the rotation is about a cell centre, i.e. the lattice is the
half-integer one, so a quarter turn exchanges the two checkerboard classes;
the code's invariance under that exchange is not tested here.) The tie-break
(x + y, then -x) only has to be stated once, on the two representatives.

Still open: the radial warp's strength (0.40, measured not derived), and a
non-constant data run to test the whole path on real traffic.


### The warp constant, measured against the exact constellation (2026-10-13)

`demod/warpfit.py`, `warpfit2.py`, `warpfit3.py`. With the unwarped constellation
known exactly (`pointmap_gen.py`), the warp is a regression instead of a
spacing estimate: the mean received point of each of the 512 sites (12-40
symbols each, clean region) against its ideal position x = (i - 0.5, j - 0.5),
`z = A x phi(c |x|^2) + o` with A and o complex (equalizer gain/rotation and
residual offset), phi the V.34 series of clause 9.7 (eq. 9-34).

| | recording 2 | recording 1 |
|---|---|---|
| E, mean unwarped energy (cell^2, exact for this set) | 81.59 | 81.59 |
| best c (per cell^2) | 0.00490 | 0.00490 |
| **kappa = c E** (V.34's Theta) | **0.3998 (0.3982-0.4006)** | 0.3998 (same band) |
| reduced chi-square, 512 sites | 1.01 | 1.06 |
| no-warp residual / best residual | 115x | |

- **The shape is V.34's, to the noise.** Reduced chi-square is 1.0 with the
  series phi = 1 + zeta/6 + zeta^2/120; the exact sinh(sqrt zeta)/sqrt zeta
  gives the same residual (6.60 against 6.60e-4), so the series is not the
  thing being tested. A free two-parameter phi = 1 + alpha u + beta u^2 prefers
  beta ~ 0 but the residual is flat in beta (the data constrain the first-order
  gain, which is what kappa is), so "the same function as V.34" rests on the
  curve fit of the previous section (0.5 percent over four radii) and not on
  this regression.
- **The constant is 2/5, not 5/16.** kappa = 0.3998 +- 0.0012; V.34's
  Theta = 0.3125 is 70 sigma away. The ratio is 1.280 +- 0.004 = 32/25.
- **Equivalent forms, indistinguishable on one constellation:** the warp at the
  rim is zeta = 0.797 +- 0.003 (0.8 gives kappa 0.4016, 1.5 sigma away); the
  peak amplitude gain is 1.138; the output energy is 1.193 x the input energy.
  A single constellation cannot say which of "Theta = 0.4", "rim zeta = 0.8" or
  "normalised to a different energy" is the design.

What I could not derive: *why* 0.4. I looked for an energy convention that turns
V.34's 0.3125 into 0.4, which needs a normalising energy of 0.78125 x E = 63.75
cell^2 (= 25/32 E). Mean energy of the lowest 256 / 384 / 448 points
(40.7 / 61.1 / 71.3), the median, the 128-point lattice's energy (20.4), the
rim (162.5), the output energy (97.3) and a disc of the same area (81.5)
give nothing near it. So the honest status is **measured, to 0.3 percent, as
Theta = 0.400, not derived**. The way to separate the three readings is another
constellation size: B13 (16800, 256 points) would put the rim at a different
fraction of E (a fixed Theta = 0.4 and a fixed rim zeta = 0.8 then differ by
several percent in gain).


### Non-constant data: not obtainable here; what was tested instead (2026-10-13)

**No recording carries non-constant MICA data.** Every recording is MICA
transmitting marks: `call3.py` hands the emulated answerer no host data, and
the caller (`v32caller.c`) also sends `get_bit() == 1`. The emulator has no
established path for host data into the DSP (the V.90 loopback work in the
MicaEmu `handoff.md` is the nearest, and nothing there feeds a terbo
transmit). So the descrambler has not been run on real non-constant MICA
traffic, and that is the one thing the recordings cannot answer.

What marks do and do not establish. Scrambled marks pass through the chain
as a pseudo-random bit stream, so the coder, differential encoder, point map
and bit order have all seen every transition (and the energy-rank structure of
the word is an independent check on the bit order). What they cannot tell
apart is a **self-synchronising** scrambler (V.32bis: output fed back) from an
**additive** one (an independent keystream XORed with the data): for in = 1
both satisfy `o[n] = 1 ^ o[n-5] ^ o[n-23]` (`model_loop.py` checks both on the
same register). V.32bis specifies the self-synchronising form, and the coder
and labelling matched V.32bis, so I take it as the form, but **this is
assumed, not measured**.

A model transmitter + receiver (`demod/model_loop.py`) built from the
recovered chain (GPA scrambler, differential encoder, V.32bis 8-state coder,
energy-rank point map, V.34 warp kappa = 0.40, Gaussian noise) was run on
20000 symbols (159816 data bits) each of random data, text-like data and
marks. Receiver: unwarp, nearest point, coset and word, dibit difference,
8-bit group, self-synchronising descrambler.

| noise per axis (cells; measured within-site 0.088) | random data | text-like | marks |
|---|---|---|---|
| 0 | 0 errors | 0 | 0 |
| 0.088 | 0 | 0 | 0 |
| 0.150 | 83 | 62 | 74 (about 3 per raw bit error, the descrambler's tap count) |

This shows the chain decodes arbitrary data and that the descrambler's error
multiplication is the expected 3x; it is a consistency test of the model
against itself, not evidence about MICA.

To test the real thing: a transmit with known non-constant data. Either feed
the emulated MICA host data in data mode (needs the i960's data path through
the queue, not mapped here), or find a state in which the real hardware echoes
the caller's data (the caller would then need `get_bit` returning a known
sequence, and the descrambled output compared against it; an additive
scrambler would then show as a descrambled stream that never matches).


### Known data out of the emulated MICA: the descrambler works (2026-10-13)

The previous section said no recording carried non-constant data. The emulated
MICA can be given some: MicaEmu's C++ board (`native/mica_line`) moves a call's
bytes between a TCP socket and the line (`handoff.md`, "The call's data").
Two small changes were needed, kept as `tools/mica_overlay_probe/micaemu-init-at.patch`
(MicaEmu itself is untouched): `--init-at ATS29=2` (the AT console before the
answer, as `call3.py`'s `converse`) and letting the DTE connect at
EC_NEGOTIATING. The far end is `terbo_peer.c` (the same SpanDSP caller as
`call3.py`, on mica_line's block protocol; build against the vendored
`libspandsp.a`); the DTE client is `dte_client.py`, which sends 4480 bytes of
`THE QUICK BROWN FOX JUMPS OVER THE LAZY DOG 0123456789\r\n` x 80.

```text
mica_line --map mica-portware-map.bin --seconds 30 --init-at ATS29=2 \
  --capture mica.g711 --dte-tcp 7013 -- terbo_peer 4.5 0x4000 1     # + dte_client.py 7013 out
```

(The call runs at about 5x real time, 7 s wall.) MICA reached TRAINUP at 4.68 s,
EC_NEGOTIATING at 11.99 s, STEADY at 17.07 s and SS_RETRAINING at 17.60 s. It
holds the input ring until STEADY, so the known bytes leave 17.07-17.60 s; the
retrain is because the SpanDSP caller never sends terbo-rate data, so MICA loses
its receiver. About half a second of data, then.

Decoding it (`gen.py rec.bin 9.5 2.0` with `dur=8`, `nsym=18000`, then
`live_decode.py`; the lattice frame is recording 2's, 100 percent of symbols on
the generated 512-point set; the delay of 2.0 s matters: a 5.0 s decision-
directed gap left the equalizer too noisy, 2 percent symbol errors):

- **Descrambled with the V.32bis self-synchronising GPA descrambler, the marks
  period reads as exactly 1.00 ones** from 14.3 s to 16.84 s, then falls to
  0.5 at 17.05 s: the data. The group bit order (Q1, Q2, then six word bits,
  LSB first) is therefore right too: with marks, a wrong order breaks the
  recursion.
- **The text comes out.** Async 8N1 framing (start 0, eight data bits LSB
  first, stop 1) on the descrambled bits starting at 17.0825 s decodes to
  `THE QUICK BROWN FOX JUMPS OVER THE LAZY DOG 0123456789` + CR LF, repeating:
  **993 bytes exact, from the first byte to 17.600 s**, which is the instant
  of the retrain. All 10 UART phases give the same text.
- **This settles the scrambler form.** An additive scrambler (independent
  keystream) would produce garbage through the self-synchronising descrambler
  used here; the text is recovered with no state hand-off at the start of
  data. V.32bis's self-synchronising GPA, the answerer's, on all eight bits of
  every symbol, is confirmed by real traffic.

So the receive chain is now verified end to end on known non-constant data:
samples -> equalizer -> unwarp -> nearest point -> coset and word ->
differential decode -> self-synchronising GPA descrambler -> async bytes.
The transmit direction (our own terbo encoder) is the model in `model_loop.py`.

Remaining: a longer data run (the caller needs terbo-rate transmit, or MICA's
retrain on lost receive has to be avoided), the caller's direction (MICA
receiving terbo data; the SpanDSP caller can only send 14400), and the B13
(16800) rate. The warp constant's origin is still open.


### A caller that sends the terbo constellation -- and the retrain is not the cause (2026-10-13)

`v32bis_set_terbo_tx(s, true, iso, quarter_turns, mirror)` (vendored SpanDSP,
float build, default off; `v32bis.c`, `v17tx.c`, table `v32bis_terbo_tx_map.h`
generated by `demod/terbo_tx_map.py`) makes the caller, after E, send what the
recovered chain says MICA sends: eight data bits per symbol through the same
self-synchronising scrambler (GPC for the caller) and differential encoder,
V.32bis's 8-state coder, then the energy-rank point map, the V.34 warp with
kappa = 0.40, scaled to the 14400 table's mean power. `v17tx.c` needed one
change, the uncoded-bit mask (0x78 -> 0x1F8 at eight bits per symbol). Four
tables cover the isomorphisms of the coder (their dibit permutations and Y0
polarity are not observable from MICA's transmission), and the frame is varied by
quarter turns and a mirror: the analysis equalizer trains on the TRN with
conjugated reference points, so the true frame is the mirror of the analysis
frame, rotated by 45 degrees plus a multiple of 90.

Own-tap check of the transmitter (`V32BIS_SYM_DUMP_TX`): 9827 data symbols, the
index stream obeys the coder exactly (Y0 against the state: 1.0000), and
descrambled with GPC (1 + x^-18 + x^-23) the marks come back as 1.0000 ones;
the existing SpanDSP V.32bis smoke test is unchanged.

**It does not stop the retrain, and the retrain does not depend on it.**

- All 32 variants (4 isos x 4 quarter turns x mirror) end in `SS_RETRAINING` at
  17.59-17.61 s, 0.53 s after STEADY at 17.07 s, with an identical event
  sequence from the C53 (`0x85` quality-style events 2c..28, then `0xAB` at
  STEADY, `0xA3`, `0x0884`). The `0x85` values do not differ between variants,
  so they are not a measure of the constellation match.
- **The control retrains too.** MICA at S29 = 3 (plain V.32bis) against the
  unmodified SpanDSP caller at 14400, which completes its start-up (`done = 1`),
  does the same: STEADY 17.06 s, `0xAB`, `0xA3` 17.576 s, `0x0884`, retrain,
  STEADY again at 24.89 s, retrain 0.75 s later. So a conforming caller gets the
  same behaviour; the terbo constellation was never the cause.
- **It needs the i960's data service.** With `--no-interrupts` (no 2 ms tick, no
  host queue, so no V.42 timeout and no STEADY) the C53 raises none of those
  events and the call stays in data mode for 40 s. With the tick, the retrain
  follows STEADY whatever the DTE or the delay (`--prime 4`: 17.29 -> 17.83 s;
  no DTE at all: unchanged).
- **A V.42 originator detection pattern does not help.** The caller sending ODP
  (V.42 7.2.1.2: DC1 even parity, 8-16 ones, DC1 odd parity, 8-16 ones, repeated)
  moved STEADY from 17.06 s to 22.13 s (MICA does see it: 1768 bytes came out
  of the line) and the retrain still followed 0.5 s later.
- Silence from the caller instead gives a different sequence (`0x0184`, `0x0086`
  1.5 s later: carrier loss), so MICA is looking at the signal, but nothing that
  was varied in its content changes the retrain.

So the half second of data per call is a property of how MicaEmu's i960 and the
C53 interact at the fall-back to async (or of something V.32bis-specific
there), not of the caller's constellation. The V.90 calls in `handoff.md` stay
up, so the cause is mode-specific. What would find it: the C53 code that posts
`0xA3` (the post routine at `0x84AA` is shared; its callers are not on the
8-deep stack), and what the i960 sends the DSP at STEADY that `--no-interrupts`
never does.

Consequence for the receive-chain result: the 993-byte decode stands (that
half-second is all the call gives), and a longer decode needs the retrain
understood first. Whether MICA's receiver accepts the terbo transmitter is
untested: nothing observable depends on it yet.


### What triggers the retrain at STEADY: MICA's own speed shift (2026-10-13)

`SS_RETRAINING` is a **speed shift**. MICA starts one about 0.5 s after STEADY
when it judges its receive quality at the negotiated rate to be too poor, and
the quality is poor because **its receiver cannot decode any trellis-coded
signal from the SpanDSP caller**. Nothing about the terbo constellation is
involved.

Evidence (all in MicaEmu's C++ board, S29 = 3 plain V.32bis unless said):

1. **Sequence.** The i960 sends the DSP commands `0x90` (17.050 s) and `0xAB`
   (17.060 s, with STEADY); the DSP echoes `0xAB`, 515 ms later posts `0xA3`,
   10 ms after that `0x0884` (`0x84`, parameter 8), and the i960 enters
   SS_RETRAINING. Sending `0x90` + `0xAB` by hand in `--no-interrupts` mode (no
   STEADY) does nothing: the commands are not sufficient, the DSP then
   decides from what it has measured. (`DSPCMD_AT=` in the patched mica_line.)
2. **What it received is garbage for every trellis rate and clean for 4800.**
   MICA's received words (C53 writes at `0xFEFFE98C...`, read with `mica_trace
   --events`) for a caller that sends scrambled marks: **4800 bit/s (no trellis):
   1.000 ones, exactly right**; 7200 / 9600 / 12000 / 14400: 0.65 / 0.62 / 0.59 /
   0.53 ones. The garbage has no linear relation to what was sent (cross-
   correlation against the transmitted scrambled bits at every lag: chance;
   Berlekamp-Massey linear complexity of 1200 bits: 599, i.e. random), so it is
   not a wrong descrambler, and it does not depend on the caller's level (gain
   0.5, 1, 2 give the same). MICA's own transmission is fine in the other
   direction: SpanDSP decodes MICA's 14400 data as all ones. So MICA's
   trellis/Viterbi receive path is the failing piece, either an emulation fault
   or a convention that differs from SpanDSP's transmitter. Same symptom as the
   V.90 upstream "open boundary" in `handoff.md`.
3. **Shift needs somewhere to go.** With the caller offering a single rate (5
   runs, 4800 / 7200 / 9600 / 12000 / 14400 each alone, 34 s) there is no
   retrain at all. Offering two: 12000 + 4800 shifts down once (STEADY at 17.06
   s, STEADY again at 17.74 s, then 43 s at 4800 with clean receive), 7200 + 4800
   likewise, and 14400 + 4800 / 9600 + 4800 / 14400 + 9600 + 4800 retrain every
   ~8 s, because SpanDSP's caller cannot follow a shift down and re-trains at
   the same rate.
4. **The terbo case.** With S29 = 2, the same caller offering no terbo bit and a
   single rate (14400) is steady for 36 s. Any terbo bit in R (B13, B14 or
   both, with or without a single plain rate, probe on or off) retrains: the
   terbo offer gives MICA lower rates to move to, and its receive is bad.

So the control that matters is the **rate set offered**: `RATES=0x1000` with no
extension keeps MICA up, but then it transmits plain V.32bis, not terbo. For a
long terbo-mode call the receiver fault has to be understood (why does MICA's
Viterbi path decode noise from a conforming caller?), or MICA's speed shift
disabled; a MICA setting for the latter has not been looked for.

(Aside, from the same runs: STEADY comes at 22.13 s instead of 17.06 s whenever
the caller's rate set is a single trellis rate of 14400, 9600 or 7200. That is
the 5 s V.42 detection running twice; not looked at.)


### Two MICAs on one line; and the retrain has a setting (2026-10-13)

**The retrain is S32/S35.** `AT%R` lists MICA's registers: S30 maximum connect
rate (33600), S31 minimum (300), **S32 signal-quality threshold = 2** ("2 = BER >=
1:1000"; 0 = no action on bit errors), S33 speed-change squelch 500 ms, S34
fall-forward timer 2000 (x10 ms), **S35 fallback timer = 50 (x10 ms) = 500 ms**.
That 500 ms is the gap between STEADY and `0x00A3`/`0x0884`. With `ATS32=0`
(S29 = 3, the default rate set, which retrained every ~8 s) the call is steady
from 22.15 s to the end of a 40 s run. So SS_RETRAINING is MICA's bit-error
fallback acting on its own (bad) receive, as the previous section inferred; the
setting turns it off.

**Long terbo transfer.** `ATS29=2`, `ATS32=0`, the terbo-transmitting caller and
`dte_client.py`'s 4480 bytes: STEADY at 17.08 s, no retrain through 40 s. Decoded
with the chain from the earlier sections (lattice frame: quarter-turn 3 of
recording 2's, found by trying the four): marks read 1.00 ones before and after,
and the data window, 17.073 s to about 19.4 s, async-decodes to
**4480 of 4480 bytes, exact** -- the whole message, not the half second the
retrain allowed. (The frame differs from the earlier calls' because the
equalizer's phase ambiguity differs per call, not because the chain does.)

**The trellis receiver, two MICAs against each other** (`mica_pair.cpp`, a second
board in the same process: A answers, B is given the answer command and a dial
string; its dial alone fails with event `0x41`, "digit generation failed", the
digital MICA has no tone dial-out, so B runs as the calling side after the answer
command; the audio of each is the other's input, 20 ms blocks). The two do a real
V.32bis start-up (A's AA tones at 3.5 s, B's 1800 Hz tone, B silent until its
training at 8 s) and reach data at 13 s. Per-second statistics of the words each
C53 delivers (`AT_BOTH="ATS30=<max>;ATS32=0"` on both boards):

| max rate | words/s | ones fraction, A / B | what the words are |
|---|---|---|---|
| 4800 (no trellis) | 272 | 0.741 / 0.741, constant | periodic: `00111111` repeated (the V.42 detection pattern), clean |
| 7200 | 406 | 0.54 / 0.54 | random |
| 9600 | 544 | 0.52 / 0.53 | random |
| 14400 | 816 | 0.55 / 0.54 | random |

So MICA's trellis receive path produces noise from **MICA's own transmitter**,
while its non-trellis path decodes cleanly. That clears SpanDSP's conventions as
the cause (MICA's TX is decoded correctly by SpanDSP; MICA's RX fails on SpanDSP's
TX and on MICA's own): it is the emulated C53's V.32bis trellis receiver, or the
board's handling of it. The V.34 overlay's trellis decode works in the same
emulator (16 000 bytes each way byte-identical over V.90, `handoff.md`), so the
fault is specific to overlay 8E's receiver. Not localised further.


### The instruction: XC over the end of an RPTB block (2026-10-13)

**Found, fixed and verified.** The emulated C53 (courier-emu's `op_xc`) mishandled
`XC` when the instruction it skips is the **last word of a block-repeat (RPTB)
body**: a false XC advanced the PC with `CHANGE_PC(m_pc + n)`, which bypasses the
fetch-time test that redirects the PC back to the block start, so the loop ended
after that pass. SPRU056D: a false XC executes NOPs in its place, and the fetch
still triggers the repeat. The V.32bis overlay's minimum-metric searches are
exactly that shape (`rptb c50b: ... crlt; lacc *+; xc 1,c; sar ar2,@21`), and the
first false condition cut every search short, so the trellis receiver chose wrong
paths and delivered noise. 4800 bit/s, which has no such search, was unaffected.

How it was found, for the method:

1. Coverage (`first_exec`) for PCs executed in a 14400 call but not a 4800 one:
   617 PCs, almost all in a few routines (`c44c-c795`, `5985-59b9`, ...).
2. Mnemonics in those routines, against the rest of the 4800 run: the rare ones
   are the Viterbi/search kit (`crlt`, `crgt`, `exar`, `xc`, `mpys`, `ltp`,
   `sqra`, `mads`, `addt`).
3. Each audited against SPRU056D (`docs/spru056d-c5x-users-guide.pdf` in
   courier-emu). `crlt`/`crgt`/`addt`/`adds`/`sbb`/`sfl`/`sfr`/`satl`/`neg` and the
   others read were correct. `XC` is modelled with a pipeline-condition quirk, and
   its skip path is the one that does not go through the fetch.
4. A 14-word test program: three RPTB passes, XC 1,C with C clear skipping the
   loop's last word: ACC = 1 (should be 3). A control that skips a middle word
   gives the right answer.

`courier-emu-xc-rptb.patch` (skipped words are fetched, which keeps the block-
repeat check) and `test_xc_rptb.py` (fails on the unpatched core with ACC = 1).
**courier-emu itself is not changed**; everything below was run on a patched
copy.

Results on the patched core:

| | before | after |
|---|---|---|
| MICA's received words, SpanDSP caller marks at 7200 / 14400 | 0.65 / 0.53 ones | **1.000 / 1.000** |
| two MICAs, 9600 / 14400 | 0.52 / 0.55 ones, random | 0.745 / 0.748, the V.42 pattern, both ends |
| plain V.32bis call, default `S32 = 2` | retrains 0.5 s after STEADY, then every ~8 s | steady (STEADY 17.06 s, nothing after) |
| terbo call, default `S32 = 2` | retrain at STEADY + 0.5 s | steady, no retrain |

So **`ATS32=0` is no longer needed** and the "speed shift" the previous sections
found was MICA's bit-error fallback acting on a receiver that really was broken;
S32/S35 remain the knobs that govern it.

**MICA's receiver now consumes our terbo transmitter, which tests it from the
other side.** All 16 `mirror = 0` variants of `v32bis_set_terbo_tx()` (4 coder
isomorphisms x 4 quarter turns) give 1.000 ones in MICA's received words; all 16
`mirror = 1` variants give 0.54 (random). So the transmitter's lattice, warp
(kappa 0.40), V.32bis coder, energy-rank point map and GPC scrambler are accepted
by MICA's own 512-point receiver, with the orientation not mirrored; the four
isomorphisms and quarter turns cannot be told apart this way (the receiver
resolves them itself). **Caller to MICA, data:** 4380 characters of known text,
sent by the caller as async frames through the terbo constellation, come out of
MICA's DTE as 4380 bytes, exact; **MICA to caller:** the earlier 4480-byte message
as before. Both directions, one call, no retrain.

Still open: which of the four isomorphisms/quarter-turns MICA itself uses (not
distinguishable from receive-side acceptance), the origin of kappa = 0.40, B13 =
16800, and whether courier-emu's other callers (the Courier modems) were
affected by the same `XC` skip.


### Which isomorphism: the first one (2026-10-13)

The label-to-dibit permutations and the polarity of Y0 were only fixed up to the
four isomorphisms of the recovered coder, which a receiver cannot tell apart. The
DSP itself can: with the emulated MICA transmitting terbo marks, its data memory
holds the transmitter's coder variables. `DM_TRACE` over 0.2 s (480 symbols) of
the cells that are written once per symbol, compared with the labels sliced from
that call's own audio (`demod/iso_find.py`):

- **cell `0x8C0C` is the differential-encoder state d.** Against the sliced
  symbols (transmission delay 33 symbols) it is consistent with the dibit of every
  isomorphism, and **identical to isomorphism 0's d** (`0->0, 1->1, 2->2, 3->3`,
  all 300 symbols); isomorphisms 1, 2 and 3 are the same series shifted by a
  constant (+1, +2, +3 mod 4).
- **cell `0x8C0E` is the convolutional state s** (8 values). Y0 is bit 2 of it
  (states 0-3 give 0, 4-7 give 1) for isomorphism 0 and the inverse for 1 and 3.
- **The DSP's own state follows SpanDSP's table.** `s[i] == CONV[s[i-1]][d[i]]` for
  **478 of 478** symbols (110 of 478 with the d cell one symbol off), using
  `v17tx.c`'s `v17_convolutional_encoder`.

So MICA uses **isomorphism 0**, which is also `CONV_ISO[0]` that
`v32bis_set_terbo_tx(..., iso = 0, ...)` and the analysis scripts took first: d is
the diff state as SpanDSP computes it, Y0 = `(convolution >> 2) & 1` after the
update, same table. The V.32terbo coder is V.32bis's, not merely isomorphic to it.

Not settled by this: the quarter turn of the constellation. The receiver resolves
it itself (all four are accepted) and I could not find a cell that carries the
transmitted I/Q coordinates (no data cell in 0x8000-0x9FFF correlates with the
warped site coordinates above |r| = 0.26), probably because the points are looked
up from a program-memory table in the modulator.

## Remaining first experiments

1. **HST:** add a send window and qualify sustained back-channel data.
   Qualify the opposite role and reversal separately; the 36 KiB forward
   proof is against a native answerer that retains the faster channel.
2. **V.32terbo:** put the measured 512-point receiver behind the existing
   V.32bis front end and keep the extended-R path probe-only until a local
   19200 modem passes bidirectional data with a native peer. `--inherit-v8
   --automode` in the Courier firmware probe still yields 19200/V32 with both
   markers (2400-baud envelope line at both TX taps); its strict V.FC gate
   correctly rejects that run. Use the emulated MICA 19200 experiments above
   as the coding reference. The 16800 rate word and receiver are not yet
   equivalent evidence; leave that rate off the initial probe.
3. **V.FC:** use the fixed 3200-baud native pairs as a first waveform target.
   Verify training transitions on captures before wiring any offer. V.FC is
   Courier overlay 7 (see sibling `courier-emu/docs/vfc.md`); do not reuse the
   V.34 startup or count a 19200/V32 fallback as a V.FC pass.
4. **V.42bis over MNP:** if pursued, use the CX93001's separate compression
   bits in LR and verify a peer selecting only V.42bis. An ordinary LAPM
   V.42bis pass or an MNP5 pass does not qualify that combination.
