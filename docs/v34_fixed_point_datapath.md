# The fixed-point V.34 datapath

The V.90 upstream receiver and the plain V.34 receiver share one per-symbol
chain.  On the desktop it runs in float; this note records the integer port of
that chain -- what is converted, what deliberately is not, how to build and
compare the two, and the measurements that decided each of those choices.

The motivation is a part without an FPU.  The load is dominated by the T/3
front end: 97 complex taps at 9600 Hz is 931k MAC/s, an order of magnitude
above the FSE's 67k, so the receive RRC is the kernel that decides whether
this receiver fits at all.

## Build

The flag changes both `v34rx.c` and `spandsp/private/v34.h`, so the two modes
cannot share objects -- the makefile targets do a full rebuild of spandsp as
well as the tree, and a stale `.o` here is the usual "impossible values at
runtime" failure this repo's makefile invites (see `CLAUDE.md`).

```bash
make fixed     # integer datapath
make float     # back to the default everything else assumes
```

`.build-mode` records which is current.  Each binary reports its own datapath
at startup:

```
[ME] V.34 datapath: fixed point
```

That line is read back **from libspandsp**, not from the flag the application
object saw, because `-DV34_FIXED_POINT` arriving through `CFLAGS` can leave the
library and the application disagreeing with no other symptom.  Any A/B of the
two arms should assert on it; `tools/soak/v90_datapath_ab.sh` does.

## What is integer, and what is not

Under `V34_FIXED_POINT`, in `v34rx.c`:

| site | kernel | format |
|---|---|---|
| NCO / carrier mix | incremental phase | integer phase accumulator |
| receive RRC | 97 complex taps at 9600 Hz | Q1.30 taps |
| ring conversion | once per **input** sample | block-floating (see below) |
| FSE | 21 taps per symbol | taps Q1.30, accumulator Q1.46 |
| NLMS tap update | decision-directed | wide accumulator |

The NCO is integer for a reason beyond cost: the float path recomputes the
angle from a running output count that reaches ~5.8M on a 600 s call, which a
float mantissa cannot hold -- those lines are `double` precisely because of
that, and an incremental integer phase is both cheaper and better conditioned.

**The B1 supervised least-squares solve stays in `double`, and that is a
measured decision, not an omission.**  Over three real 42x42 systems dumped
from a live acquisition the condition number is 2.8-2.9e5 -- 18.1 bits.  The
bit budget then leaves nothing: 63 bits, minus the pre-divide shift, minus
~11 bits of intra-solve growth, minus 18 bits of conditioning, is ~6 bits of
solution accuracy at the best usable format (Q24; above it the `a << SHIFT`
before the divide overflows int64, below it there are too few fractional
bits).  Measured against a float residual of 1.3e-13:

```
shift   relative residual   |x_fixed - x_float| / |x_float|
Q20     9.18e-03            5.4e+01
Q24     5.73e-04            3.1e+00
Q28     7.09e+03            1.3e+04
```

**Read the second column, not the first.**  Q24's residual of 5.7e-4 reads as
tolerable while its taps differ from the float solution by 310% -- an
18-bit-conditioned system has many `x` that fit B1 in-sample, and whether such
a tap set generalises is exactly what the receiver's own B1 out-of-sample
check exists to catch.  Judging this by residual alone would have shipped a
plausible number and a broken equalizer.

The hybrid is the engineering answer: per-symbol work integer, this solve in
double.  It runs once per acquisition -- 24 times in a 600 s call -- so it is
not on the path the FPU-less part cannot afford.

## Block floating point

A baked-in Q17.14 for the sample ring matched float on four of the five
recorded rate-matrix calls and regressed on `rate19200-r1`.  The cause is
dynamic range across the corpus, not across a call: formats derived from one
recording, where mean symbol power is 740, against a corpus spanning 740 to
1.75 -- 21:1 in amplitude.  The ring's binary point is now chosen **per
acquisition from the peak actually present in the ring**.  Taps stay Q1.30
(they scale inversely, and the largest seen reaches ~0.12 against that
format's limit of 2) and the FSE's output shift is unchanged, because the
product lands at Q(rshift) whatever rshift is.

```
call        FLOAT                 FIXED Q17.14          FIXED + BFP
19200-r1     820 / 0.383 / 40.2%  1109 / 0.656 / 22.1%   820 / 0.383 / 40.2%
24000-r1     578 / 0.038 /100.0%   578 / 0.038 /100.0%   578 / 0.038 /100.0%
26400-r1    1180 / 0.619 / 35.9%  1169 / 0.656 / 36.4%  1180 / 0.619 / 35.9%
28800-r1    1607 / 0.660 / 24.0%  1608 / 0.661 / 23.8%  1607 / 0.660 / 24.0%
31200-r1    2716 / 0.664 /  2.0%  2716 / 0.666 /  2.0%  2716 / 0.664 /  2.0%
```

(windows / median sym err / clean.)  That table is from commit 814eab3a.  It
does NOT reproduce: re-run against the tree it shipped in, the float arm
matches its float column on all five rows while the fixed arm reads
1117 / 0.658 on 19200-r1 -- the pre-BFP number.  The cause was the tap-copy
defect in the next section, not the ring format; BFP is still right and still
needed, but it was never what made 19200-r1 match.  Re-run a claim like this
against the tree that ships it.

## The integer taps are a SEPARATE COPY, and everything else must say so

The integer FSE does not read `v90_t3_fse[]`.  It reads `v90_t3_fse_fx[]`,
narrowed from the wide accumulator `v90_t3_fse_acc[]`, which is seeded from
the float array **once** -- at prime time, under `v90_t3_fx_primed` -- and
thereafter advanced only by the integer NLMS.

So any other code that replaces the float taps has no effect at all in a
fixed-point build unless it clears that flag.  There are five such writers,
and every one of them is a recovery mechanism:

- the equalizer restore, `memcpy(v90_t3_fse, v90_t3_fse_good, ...)`, three sites
- the blind CMA loop
- a fresh B1 acquisition, `memcpy(v90_t3_fse, best_coeff, ...)`

Until this was fixed, **the fixed-point receiver had no recovery at all** --
not a degraded one, none.  `v90_t3_fse_taps_replaced()` now clears the prime
flag at each of those sites, so the next symbol re-seeds the integer taps and
re-chooses the ring's binary point from the level now present.  It is a no-op
in a float build.

**The defect is invisible to every metric taken at acquisition.**  On
rate19200-r1 the two arms are identical there -- same sample 137539, 100% fit,
out-of-sample 0.015, symbol power 52.0, because the B1 solve is `double` in
both -- and they track each other to 0.01 of the lattice for nine tenths of
the call.  What differs only appears once something has gone wrong and the
receiver tries to fix it.  Per 20000-symbol block:

```
float  0.10 0.10 0.12 0.12 0.11 0.11 0.11 0.11 0.11 0.33 0.69 0.74 0.18 0.10 0.10 ...
fixed  0.12 0.10 0.12 0.12 0.11 0.11 0.11 0.11 0.11 0.38 0.77 0.76 0.76 0.76 0.76 ...
```

Both meet the same disturbance in the recording; float recovers and fixed
stays white for the remaining 150 s.

**Read a whole matrix before naming a cause.**  26400's fixed arm scored
BETTER than float (0.190 against 0.619) for exactly the reason 19200 scored
worse: a receiver that never restores keeps a filter float would have thrown
away, which flatters the row where the restore was the wrong call and destroys
the row where it was the right one.  A one-sided reading of that table sends
the search after an arithmetic defect that does not exist.

## Confirmation on a set that was not used to find the defects

The rows above are the recordings the debugging ran on, so on their own they
cannot rule out having tuned to them.  `goal-matrix-115515Z` also holds a
second capture of each rate, used for nothing during that work.  Both arms
built from the same tree, both pinned to the same handover per row:

    row               float          fixed          delta
    19200-r2@349.5     460/0.013      460/0.013     +0.000
    21600-r2@468.0    2068/0.664     1986/0.664     +0.000
    24000-r2@22.5     1107/0.656      973/0.617     -0.039
    26400-r2@86.5     2304/0.666     2304/0.668     +0.002
    28800-r2@22.5     1138/0.670     1138/0.669     -0.001
    31200-r2@86.5     2428/0.666     2451/0.666     +0.000

21600 does not appear in the r1 set at all, so that row is a rate the fixes
were never measured against.  **19200-r2 is the one to read**: the rate whose
r1 recording carried the entire regression decodes at 0.013 here, identically
in both arms.

**But most of this table cannot demonstrate a correct decode, and a delta of
+0.000 does not mean what it looks like.**  Four of the six rows sit at
0.664-0.670 in BOTH arms -- that is white (0.667 is the figure for symbols
unrelated to the lattice), so those rows say the two datapaths agree, not that
either works.  A receiver that fails exactly as float fails still scores
+0.000.  The rows carrying information are 19200-r2 and 24000-r2.

## Two method notes worth more than the fix

**A kernel test that passes is not evidence the kernel is right in situ.**
The synthetic LMS test *cannot* reproduce the Q17.14 failure -- sweeping its
amplitude 1000/250/50/20 gives identical results at Q17.14 and at a chosen
rshift, because at every level in that test Q17.14 still has ample bits.  It
passed at 114 dB while the receiver it feeds collapsed.  The confirmation had
to come from `rate19200-r1` itself.

**Keep the control arm and re-run it.**  The first attempt at parameterising
the LMS shift computed `>> -4` at rshift=14 -- undefined behaviour that
quietly destroyed the previously working case (residual 2.3e-09 -> 2.0, taps
114 dB -> 60 dB).  It showed up only because the R=14 control was re-run;
without it, it would have shipped.

## Live against the rig

The offline matrix is deterministic and is the instrument that finds defects.
The live A/B answers a different question -- whether the integer receiver
carries a real call -- and it does.  A fixed-point build reaches V.90 data
mode on the first Phase 4 attempt at 31200 upstream / 52000 downstream, zero
retrains, B1 fit 100%, and delivers ~21000 intact upstream lines.

Two alternated runs against the SmartLink rig, five calls a side, one binary
per arm, `ME_*` untouched.  Every call in both runs reached data mode, so
**the arithmetic does not affect the handshake**; what it affected was whether
a call that lost the eye ever got it back.

    run                       fixedpt                    floatpt
    before the two fixes      355.0s / 47875 lines       566.5s / 101697 lines
    after                     558.3s / 90860 lines       423.1s / 66467 lines

**Do not read the reversal as the integer path being better.**  It is not, and
the honest conclusion is that the two are no longer distinguishable here: the
float arm of the second run contains a 14.0 s call that delivered nothing, and
one bad call moves a five-call total more than any arithmetic does.  What the
rig contributes swamps what the datapath does, in both directions.

The mechanism is better evidence than the totals.  Before the fixes the fixed
arm's bad calls were TERMINAL -- 0.0 s clean, or one clean run and then white
for the rest of the call -- because nothing could put the equalizer back.
After them its imperfect calls break and RECOVER (109.8 s clean over an 86.3 s
longest hold; 104.9 s over 83.1 s), which is the restore, the blind loop and
re-acquisition doing their job.  The float arm shows the same shape, i.e. both
arms are now simply experiencing the line.

Read clean TIME and intact U-lines, never byte percentages: an unlocked
receiver emits garbage, which inflates the byte total on exactly the calls
that delivered least.

## Comparing the two

Offline, on a recording:

```bash
make fixed-compare REC=artifacts/<run>/live-rx.g711
```

The arithmetic differs, so the logs cannot be identical -- what has to match is
the acquisition structure (B1, E, DATA, Ja counts) and the decode quality
(median symbol error, bad shell frames).

Live, against the rig:

```bash
make fixed && cp sip_v90_modem /tmp/v90-datapath-bin/sip_v90_modem.fixedpt
make float && cp sip_v90_modem /tmp/v90-datapath-bin/sip_v90_modem.floatpt
tools/soak/v90_datapath_ab.sh artifacts/datapath-ab-$(date -u +%H%M%SZ) /tmp/v90-datapath-bin 3 3
```

Arms alternate rather than run in blocks, so a drifting rig cannot masquerade
as an effect, and each call asserts from the server log that the arm which ran
is the arm that was asked for.

## Bare-metal ARM7TDMI and ARM926EJ-S symbol transceiver

`make arm-fixed` builds `port/arm/build/libv34-arm7tdmi.a` (ARMv4T) and
`libv34-arm926ej-s.a` (ARMv5TE) with Clang and `arm-none-eabi-` binutils.
It does not switch the desktop build mode. The host compiler generates the
quarter-wave and 97-tap V.34 §9 RRC tables from the same functions as the
receiver. The ARM objects have no undefined symbols, including no soft-float,
libm or libc calls. The front-end-only object takes 5,048 and 5,044 bytes
respectively; adding the symbol path brings code plus ROM tables to 14,840 and
14,788 bytes. The ARM EABI state sizes are 276 bytes for `v34_arm_tx_t` and
2,496 bytes for `v34_arm_link_t` (includes the 788-byte front end). Allow
additional space for stack, training reference and board I/O buffers.

Include `port/arm/v34_arm.h`. At acquisition call `v34_arm_init(&rx, step)`
with the negative carrier increment in turns scaled by 2^32. For **each
analytic T/3 sample**, call `v34_arm_push(&rx, input, &mixed, &matched)`.
All three complex values use 12 fractional bits; input components must be in
[-32768, 32768) before scaling. The generator bounds the worst-case RRC gain
using the absolute tap sum. These are the low-level outputs. The hosted
receiver still uses its existing mixer and adaptive ring scale.

For **symbol I/O**, use the following instead of calling the front end directly:

* `v34_arm_tx_init` takes the opposite (positive) increment. `v34_arm_send`
  accepts one integer odd-lattice I/Q pair (each axis ±1, ±3, … ±127) and
  emits three Q12 analytic samples through a polyphase root-raised-cosine
  filter and carrier mixer. Send a known, varied 32-symbol prefix first.
* `v34_arm_link_init` takes the receive increment and the earliest expected
  matched-filter peak, including filter delays (48 samples at each end).
  Feed each sample once to `v34_arm_receive`. It searches **three** adjacent
  T/3 phases, not an arbitrary frame offset. A squared correlation below
  0.75, silence, or a required gain component outside Q30 fails acquisition.
  Normalize the input gain before this stage. After lock it returns hard
  coordinates from the first post-prefix symbol onwards with 12 samples of
  additional lookahead. See `port/arm/test_symbols.c` for the calling loop.
* Unlike the hosted B1 solver, this short-prefix path fits a complex gain
  and a one-symbol lag tap, then refines a 21-tap FSE by decision-directed NLMS.
  It rounds the energy up to a power of two and keeps Q46 corrections. The
  Q28 timing loop uses Mueller & Muller for two successive trusted decisions
  (squared distance below 0.20), otherwise Gardner with the midpoint through
  the same equalizer. Whole-sample adjustments move the interpolation window,
  never the input.
* During acquisition the residual carrier estimate comes from the angle
  between two half-prefix correlations, divided by the separation of their
  energy-weighted symbol times. A one-symbol echo biases the two angles
  differently. Keep the matched prefix in the 128-entry ring and repeat
  the estimate after fitting the lag tap. This runs once at the end of the
  prefix and consumes no extra input. In data mode, derotate before slicing
  and rotate the LMS error back with the same phase (V.90 §§8.5.2, 9.4.2.5).
  The PI gains and frequency limit match `v34_carrier.h`. `carrier_rate`
  is signed turns/symbol scaled by 2^32, not the per-sample NCO increment.
  Set `track=0` to freeze timing and adaptation and coast at the last rate;
  if disabled at acquisition only the nominal carrier and gain fit are used.

The caller supplies the coarse frame position, nominal carrier rate, training
sequence and analytic stream. The optional payload layer below accepts soft
symbols after acquisition. Neither layer negotiates a V.34 call, acquires B1
blindly, or implements a DS0 adapter, carrier reacquisition or board driver.

`make arm-fixed-test PYTHON="$PWD/.venv/bin/python"` needs Unicorn 2. Both
binaries matched an independent integer reference on 2,048 mixed and matched
pairs each, including full-scale corners, phase and history wrap, and repeated
initialization. Unicorn uses TI925T for ARMv4T and ARM926 for ARMv5TE. This
checks the compiled arithmetic, not board timing or end-to-end interoperability.

The symbol tests use a 16-point lattice subset. All three integer delays with
3/4 gain and a quarter-turn recovered 956/956 decisions each. With a one-symbol
echo of 1/6 amplitude the equalized squared error fell 90% between the first
and last 128 decisions (Q24 sums 27,794,490 to 2,739,303). At ±61 ppm and
±1 Hz residual the receiver recovered 4,932/4,932 decisions in each direction
and made one timing step of the expected sign.

At 3,200 baud with the same echo, start at ±8 Hz, step to ±8.4 Hz after
512 TX symbols and disable feedback for 32 symbols at TX symbol 2,048.
On the native 64-seed sweep, a single gain plus carrier loop passed only
18/64 cases; refitting after lag cancellation passed 64/64 (3,004 correct
decisions each, final frequency error <0.1 Hz). Seed 57 went from 2,630
wrong decisions to zero. The ARM tests include this case and both signs
for seed 1. This is a synthetic channel result, not a capture-range guarantee.

Across 64 steady-state symbols, Unicorn counted 9,301 and 9,302 ARM
instruction slots per TX+RX pair, or about 29.8 million slots/s at 3,200 baud,
before any framing or board I/O.
These are not cycles: in particular a 16.78 MHz ARM7 cannot run this duplex
path at that rate even at an optimistic one instruction per cycle.

### ARM payload: 4800 through 33600 bit/s, 16/32/64 states

`port/arm/v34_payload.h` selects V.34 §§7, 8.2 and 9.3–9.6 with expanded
shaping and no auxiliary channel. The default mapping path has no precoding
or nonlinear projection; the optional paths are described below.
4800–31200 in 2400 bit/s steps use 3200 baud, P=16 and J=7. **33600 requires
24000/7 baud**, P=15 and J=8: use the correct T/3 rate for the oscillator.
Six of its 15 frames carry 79 bits; the other nine carry 78. This is a
separate archive member. See `port/arm/test_payload.c` for the calling loop.

1. Use `v34_arm_mapper_setup` and `v34_arm_decoder_setup` per direction.
   Select the same `V34_ARM_<rate>` profile, transmitting role's §7 polynomial
   (GPC caller, GPA answerer) and trellis (16, 32 or 64). Send the acquisition
   prefix separately. Start at B1 (§10.1.3.1): P all-ones frames, then data,
   **without** restarting scrambler, differential rotation, trellis or V0.
2. Call `v34_arm_frame_bits` before each `v34_arm_map_frame`. Pack three
   uint32 words, earliest bit in word 0 bit 0. Feed the eight outputs to
   `v34_arm_send`. The original single-word wrappers support only b ≤ 32
   and 16 states. The shell tables are trimmed: reject sums beyond z8's
   generated length before indexing it, even for a damaged frame.
3. When `v34_arm_receive` returns 1, collect **`rx.corrected`**, not the hard
   decision. Pass each consecutive pair to `v34_arm_decode_frame`. Figures
   11 and 12 need both checkerboard parities per rotation. The decoder uses
   the nearest infinite-grid points only if present in the negotiated set;
   it searches the finite set at the edge. Traceback delays output 15 pairs.
   Zero means no frame yet; a positive result is the number of recovered bits.
   Check/discard the first P frame words as B1. Invalid rank returns -1;
   allow 23 feedback bits for descrambler recovery. Feed idle frames to drain.
4. For dense modes, initialize a second mapper locally to generate known B1
   points. Set `v34_arm_carrier_fit_t.count=0` and call `v34_arm_refine` on
   each of the first 64 received B1 symbols, with the corresponding reference.
   This measures the residual rotation against a free-running carrier and
   corrects future decisions only. It requires known B1 alignment.

`make arm-fixed-test` checks all 39 rate/trellis combinations on each ARM
binary against `tools/v34_encoder_oracle.py` (independent shell enumeration,
Table 13 and Figures 10–12). The 16-state 4800 and 9600 cases cover 32,928
raw points and 4,096 decoded payload frames each, exhausting the I triples
and 12-bit shell ranks respectively. Other cases cover 128 payload frames
plus B1 and drainage, including an all-ones scrambled rank. The separate +1 Hz filtered loopback recovered 2,880 and
5,760 payload bits with 33 and 26 intentionally wrong hard decisions
respectively (GPC 4800, GPA 9600). Those perturbations are injected at the
soft decoder input, not on the channel. An all-ring-3 frame (rank 65,535)
was rejected and the second subsequent frame decoded correctly.

Native filtered +1 Hz loopbacks (256 frames each) passed 76/78 with Gardner
alone, 77/78 with automatic decision-aided timing, and 78/78 with the B1
fit. The remaining 31200/GPA/16-state failure had started at 1,099,535
instead of 1,342,177 Q32 turns/symbol and accumulated 24 wrong decisions
by frame 31. Both ARM emulators run filtered 4800/16, 9600/16, 31200/32
and 33600/64 cases; the complete 78-case filtered matrix is host-only.

Code plus tables: 31,378 bytes ARM7TDMI, 31,270 ARM926EJ-S. Mapper state is
16 bytes, decoder 2,856 bytes including space for 64 states. Duplex state is
5,644 bytes excluding stack, buffers, optional predictors and training data
(64-byte carrier fit and 16-byte reference mapper). At 33600 the zero-precoder
ARM7 mapping + decoding cost 4,870 instruction slots per 2D symbol for 32
states and 9,037 for 64. These are emulated instruction counts, not board
cycles, and exclude nonlinear projection and its inverse.

### ARM §§9.6.2–9.7: optional precoding and nonlinear projection

* Initialize separate 32-byte `v34_arm_precoder_t` histories at B1 with
  `v34_arm_precoder_init`. Coefficients are the three complex Q2.14 values
  for that direction. Use all zeros for nonlinear projection alone.
* `v34_arm_map_precoded` returns Q9.7 x(n), not integer lattice coordinates.
  Figure 7 predicts from these unprojected values. The even corrections
  enter C0 and the trellis uses the translated y(n) subsets. For §9.7 use
  `v34_arm_projection_gain` once with the calibrated mean unprojected power
  in Q14. Zero gain bypasses projection. `v34_arm_project` evaluates the
  polynomial in Q20; pass its Q12 output to `v34_arm_send_q12`. Never feed
  projected samples back to the predictor. The caller must provide the
  power calibration, not estimate it from an already projected signal.
* For equalized Q12 x'(n), `v34_arm_unproject` inverts the monotone radial
  polynomial by bisection. Pass consecutive unprojected pairs to
  `v34_arm_decode_precoded`. It reconstructs the correction from the local
  history, translates subset metrics to y(n), then recovers the original
  rotation during traceback. Both projection functions reject incompatible
  scaling (supported zeta 0..8, projected axes within ±256).

On each emulated target, the independent raw encoder matched nonzero Q14
coefficients `(6894,776), (-1643,101), (3552,-457)` at 12000, 21600, 24000,
31200 and 33600 with all three trellises. The forward polynomial differed
from double by <1.5 Q12 counts per component, the round trip by ≤2 counts.
The separate filtered, coherent test used `(58,-2), (-41,3), (40,-7)` and
power from 1,024 independent synthetic points. All 39 native GPA cases and
the emulated 33600/64 case recovered 256 frames each including B1. **Timing
and carrier were known** (`track=0`): the existing integer-lattice decision
loop must not be assumed to track x'(n). The +1 Hz matrix above is for the
unprojected, zero-precoder path only.

## ARM926EJ-S: circular RRC instruction-count benchmark (2027-01-01)

For the DVF9918-based HT802, the first optimization is the complex 97-tap
receive RRC. The ARM926 has no hardware floating-point unit. Keep the full
64-bit integer MAC and the existing Q formats: lowering their precision would
risk the acquisition and adaptation behaviour described above. Split the ring
at its wrap instead, preserving the original coefficient/sample order and
removing the circular index and conditional wrap from each tap.

`python3 port/arm926_fir_bench.py` compiles the original and current kernels
for `arm-none-eabi`, `-mcpu=arm926ej-s -marm -O3`, then executes both on
Unicorn's ARM926 CPU model. It checks each result independently against a
Python integer dot product, at every circular position at 1, 21, 97 and 128
taps (eight seeded input sets: 1,976 pairs). Requires Clang, bare-metal ARM
binutils and Unicorn 2. `CLANG` can select a different compiler.

| Compiler | 97-tap old mean | New mean | Reduction | Old/new maximum |
|---|---:|---:|---:|---:|
| Clang 23.1.7 | 1180.0 | 699.9 | 40.7% | 1180 / 796 |
| Apple Clang 17 | 1182.0 | 749.9 | 36.6% | 1182 / 798 |

All results were bit-exact. The native 20,000-sample fixed RRC vs float test
still reports 128.3 dB SNR, and the 5.8-million-sample NCO check retains its
previous phase error. The NLMS test still converges at 114 dB tap-vector
agreement (200,000 symbols). These are ARM **instruction-slot counts**, not
cycle counts or measured on-device runtime; the PHY still has other hot
paths, and its least-squares acquisition remains in double. This does not
qualify the full modem for the ATA's 10 ms deadlines. Next: build a headless
ARM Linux replay with the complete modem, then measure on the actual CPU
without flashing or changing line settings.

Native fixed-versus-fixed receiver replay of the recorded `rate19200-r2`
call pinned at 349.5 seconds (3200 baud, 19200 bit/s, `ME_V90_DATA_LEAN=1`)
produced 2,206,992 identical published bits (the ASCII bit dump SHA-256
`34fa0b2f874de04f0d81068aaf0b5c79f594041dd6b7856f4b18d5cdc540b0bf` in both
builds). Diagnostic logs match after normalizing process addresses. This
is a regression comparison, not a claim that all decoded payload is correct.

### Cross-built Linux receiver under QEMU ARM926

The complete fixed-point upstream *receiver replay*, not just the kernels,
now cross-builds with the same Bootlin ARMv5 EABI/uClibc toolchain that v90d
pins (`armv5-eabi--uclibc--stable-2023.08-1`, GCC 12.3). It executes as a
statically linked 32-bit EABI5 ELF under QEMU user-mode `-cpu arm926`.
The NCO/RRC and 200,000-symbol NLMS tests run there too, retaining 128.3 dB
RRC SNR and 114.0 dB tap agreement.

Two original captured calls, replayed before and after the FIR change with
`ME_V90_DATA_LEAN=1 V90_REPLAY_QUIET=1 V90_REPLAY_BITS_OUT=<file>`:

| Fixture | Arguments after filename | Acquired / carrier lost | Published bits, old/new exact |
|---|---|---|---:|
| apple-direct-v90-b1/late-e-rx.ulaw | ulaw 3200 9600 6.2 6.2 | 1 / 0 | 60,696 |
| diva-v90d-reneg-b1/reneg-rx.ulaw | ulaw 3200 31200 4.6 4.6 | 1 / 0 | 90,402 |

Both pairs have identical ASCII bit dumps (respectively SHA-256
`6266a9769d2f4ec76a4679e758021b53a0370a0a5892cb8bb3cacf5613c2449f`,
`f50897934c20ffe39bac14e24c81e81a3861eeea583a44290dbb339b24e510b9`).
One million 97-tap FIR outputs, with a changing circular history, also
matched checksum `94b9864e` in three interleaved runs; median QEMU wall time
fell from 0.327 to 0.235 seconds (28% less). QEMU host time is not a
measurement of actual ARM926 cycles or of the ATA's realtime budget.

Native fixed-vs-fixed receiver replay was extended to four pinned captures
from `goal-matrix-115515Z`: rate19200-r2 (349.5 s), rate21600-r2 (468 s),
rate26400-r2 (86.5 s), rate28800-r2 (22.5 s). All 10,429,944 published bits
matched. The 24000-r2 baseline timed out and 31200-r2 did not run; no claim
is made about them. This compares deterministic receiver behaviour, not
verified payload correctness where the underlying call had errors.

Cross-build notes (separate scratch checkout on Linux): install/cross-build
static libjpeg and libtiff for the same toolchain; this run used IJG JPEG
9f and libtiff 4.7.0. Configure SpanDSP without `--disable-tests` (its
legacy configure checks whether that variable is set, even when set to no).
Use `--host=arm-buildroot-linux-uclibcgnueabi --enable-v34 --enable-v32bis
--disable-shared --enable-static`, target `CC=arm-linux-gcc`, and the target
include/library paths. The legacy auto-selection of
`SPANDSP_USE_FIXED_POINT` on ARM does not compile the modified V.34 sources;
set `ac_cv_fixed_point_machine_arm_buildroot_linux_uclibcgnueabi=no` so the
explicit `V34_FIXED_POINT` path is used instead. This does NOT make all
arithmetic fixed-point. Set `ac_cv_func_malloc_0_nonnull=yes` and
`ac_cv_func_realloc_0_nonnull=yes` only for the tested uClibc toolchain
(the actual zero-size allocation behaviour was checked under QEMU).
Build host table generators with `CC_FOR_BUILD=gcc`, keeping target-only
CPU options out of the common CFLAGS (this toolchain already targets ARMv5).
Generate `v17_v32bis_tx_rrc.h` and `v17_v32bis_rx_rrc.h` before building the
library in parallel. Build all objects with `-DV34_FIXED_POINT -I<repo>/port`;
rebuild `v34rx.lo` at `-O2 -DV34RX_WHOLE_FILE_OPTIMIZE -ffp-contract=off`,
then relink the library. `v90_upstream_replay.c` and `v34_line_ec.c` likewise
need `-DV34_FIXED_POINT` plus the SpanDSP and port include paths; link
statically to libspandsp, libtiff, libjpeg, libm and pthread. Keep the full
receiver, its remaining soft-float hot paths, and PJSIP-free DTE/PCM adapter
as separate milestones. No ATA was changed or flashed.

### ARM9 software-float conversion overhead

The fixed receiver still crosses between floats and Q-format integers many
times per sample, plus conversions for every LMS tap. On a soft-float ARM9,
the old `v34_fx_from_float` performs software double conversions and arithmetic,
and `v34_fx_to_float` calls software int-to-float and floating divide. For
binary32 with Q0..Q30, the exact rounded/saturated conversion can be done
using the sign, exponent and significand directly. The inverse conversion
uses CLZ and nearest-even rounding before the exponent adjustment. It does
not lower the ring or accumulator precision. ARM soft-float selects this
path by default; other platforms retain the previous path unless forced by
`V34_FX_INTEGER_CONVERT=1`.

`make port_v34_fixed_convert_test && ./port_v34_fixed_convert_test` forces
the integer path even on an FPU host. The test checks 7,379,747 cases against
the previous finite/inf conversion, including all 31 Q shifts, all float
exponents, signed zeros, rounding ties and integer edges. It passed both on
x86 Linux and on QEMU ARM926 using the Bootlin toolchain. Two million
from/to conversions (alternating three times on QEMU, compiled -O3) gave
the same checksum `220dcb82`; median host execution time fell from 0.362159
to 0.035949 seconds (90.1% less, 10.1x faster for this isolated loop).
Not a CPU-cycle measurement.

Both complete ARM receiver replays from the preceding section still acquire
without carrier loss and publish the exact same 60,696 Apple and 90,402 Diva
bits, respectively. NCO/RRC and NLMS tests retain 128.3 dB RRC and 114.0 dB tap
agreement. The whole-emulator playback time changed from 18.727 to 18.560s
(Apple) and 33.718 to 31.938s (Diva) in individual runs, so it would be
incorrect to claim a tenfold modem speedup. Acquisition/remaining float
arithmetic still dominate these short captures; real-time ATA qualification
remains open.

### Avoid redundant B1 coarse-scan power calculations on ARM9

The B1 template scan scores eight overlapping positions at once. Before,
each position recalculated every received sample's power (two soft-float
multiplies and an add), then widened and accumulated it. The soft-float
ARM path now computes the 128+7 distinct powers for an eight-by-128 block
once, instead of 8*128. The sum for the next position can also be calculated
with one subtract/add, **only** when every intermediate sum is exactly
representable in binary64: at most 256 positive binary32 terms, nonzero
exponent spread at most 20, so 24+20+8 = 52 significant bits. Otherwise
it accumulates the cached binary32 powers in the original order. Zeros and
subnormal powers are accounted for; nonfinite terms force the ordered path.
No thresholds, template selection, fit or precision changed. Other CPUs
keep the original correlation loop by default.

`make port_v34_coarse_power_test && ./port_v34_coarse_power_test` validates
all 3,072 blocks (49,152 scores across both orientations), 2,304 exact
sliding sums and 768 ordered fallbacks, bit-for-bit on native and ARM926
QEMU. The full correlation microbenchmark of 2,000 128-symbol blocks
(with changing samples, on the Bootlin ARMv5 compiler at the production
-O2 -ffast-math -ffp-contract=off settings) kept checksum `63626b60`
and reduced median emulated time from 0.940601 to 0.655828 seconds
(30.3%). At -O3 without fast-math the candidate was slower, so the result
is specifically for the measured production build, not all compiler flags.
The intermediate array is only (256+7)*8 bytes (2,104 B stack).

The Apple and Diva ARM receiver replays still acquire and deliver the
same 60,696 and 90,402 published bits as before, no carrier loss.
Individual whole-replay QEMU times changed 18.560 -> 17.902 s and
31.938 -> 30.268 s, respectively. This is not an on-device latency
qualification. The double least-squares solve remains unmodified.

### Experimental forward elimination (2027-01-01)

The supervised equaliser is deliberately still binary64. The ARM9 experiment
`-DV34_T3_FORWARD_SOLVE=1` replaces Gauss-Jordan's elimination of both
halves of the matrix with the same partial-pivot forward elimination, then
back-substitution on the normalized upper triangle. Pivot selection and
regularization are unchanged, but the solution's rounding order is not.
The existing Gauss-Jordan path remains the default on **all** platforms.
Set the flag when compiling SpanDSP itself; rebuild its receiver object when
switching. This is an experimental CPU-saving path, not a qualified modem
configuration.

`port_v34_t3_solve_test` compares both solvers against known solutions in 90
synthetic systems at dimensions 1, 2, 21, 42, 82 and 164 (including closely
correlated columns and smaller diagonal loading), plus pivot swap and singular
rejection. On ARM926 QEMU, the largest relative solution-vector difference was
2.69e-15, residual 1.84e-14 and relative error against the generating vector
9.16e-9. Native results also passed.

Bootlin GCC 12.3, -O2 -ffast-math -ffp-contract=off, static soft-float ARM
binary, QEMU `-cpu arm926`: median wall time for 100 solves (including
matrix/RHS copying), three runs per arm:

| Dimension | Gauss-Jordan | Forward | Reduction |
|---|---:|---:|---:|
| 42 | 0.250110 s | 0.178515 s | 28.6% |
| 82 | 1.737505 s | 1.194155 s | 31.3% |

Two full receiver replays, using the same Bootlin build and capture inputs as
the preceding ARM experiments, produced identical bit streams: Apple direct
V.90 (60,696 bits), Eicon renegotiation (90,402 bits). First published bit
timings matched (300 and 4,440 ms respectively) with no carrier loss.
Whole-replay wall times were 18.059 vs 17.902 s and 29.994 vs 30.268 s;
there is no demonstrated whole-receiver speedup. The solver is not the
dominant sustained cost. No physical ATA or live modem qualification is
implied. Keep the original solver enabled by default.

Two additional pinned MT9234ZBA receive recordings (high carrier 16,800 and
low carrier 14,400; same replay arguments as `tools/v90_b1_offset_test.py`)
also matched baseline bit-for-bit: 61,362 and 74,232 bits, both acquired, no
carrier loss, first bits at 1,860 ms. The selected symbol offsets (+6/+5)
and HDLC flag counts (5,576/8,346) also matched. Total across four recorded calls:
286,692 published bits unchanged. These recordings include failed historical
calls; exact replay agreement is not a claim of error-free live data.

Rebuilt default (flag omitted) receiver also reproduced the Apple and Eicon
bit streams exactly; the experiment does not change their default decoding.

## Full engine on 32-bit ARM9 Linux (2027-01-01)

The raw `v90_engine_peer`, `audio_sock_modem`, and `half_v90modem`
front ends now exclude the unused SIP and desktop DSVD sound-device objects.
They still use the same complete engine, LAPM, data compression and DSVD
codec/data path. The headless link no longer needs PJSIP. Optional DSVD
codec libraries remain included if enabled. ARM Linux also needs libatomic
for the 64-bit diagnostic/async-capture counters.

The 32-bit ARM compiler exposed a separate functional build blocker: V.92
§6.4.1's 36–72 bit source words and product of twelve uint8_t moduli used
`__uint128_t` unconditionally in the CPd builder and upstream data mapper.
`port/v90_wide.h` preserves native uint128 where supported, and uses four
32-bit limbs otherwise. Division by a modem modulus works in 16-bit digits
(24-bit numerator), without 64-bit software division. Arithmetic is exact,
including the wrapped invalid-word recovery path. The product is bounded by
255^12 < 2^96, so no 128-bit overflow is possible for valid profiles.

`make port_v92_wide_test && ./port_v92_wide_test` forces the portable path.
Ten thousand deterministic full-width arithmetic cases, 29,184 production
encode/decode frames across all 19 DRNs (1,575,936 bits), exact-power-of-two
capacity boundaries, 255-valued mixed radix, and transactional malformed
digit rejection passed. Native original source, rewritten native arithmetic,
forced portable x86-64, and ARM926 QEMU all produced checksum **1cb68ded**.
The native test also compares wide arithmetic independently to uint128.

### Repeatable cross build

Tested with Debian GCC 12.2 arm-linux-gnueabi (ARM926EJ-S, ARM mode, software
float, static glibc), QEMU 7.2 `-cpu arm926`, libtiff 4.7.0 and IJG JPEG 9f
static. This is not the v90d Bootlin/uClibc firmware toolchain; that still
needs separate whole-engine testing. Use a dedicated fresh checkout, not
mixed native/ARM objects. The earlier SpanDSP cross-build instructions still
apply: disable legacy SPANDSP_USE_FIXED_POINT via the configure cache
`ac_cv_fixed_point_machine_arm_unknown_linux_gnueabi=no` (use the actual
canonical host name); enable `V34_FIXED_POINT` in receiver and application.
Build the SpanDSP archive separately, with the receiver at -O2 and the
existing -ffp-contract=off. The top-level normal SpanDSP rule must not
rebuild/overwrite the archive in another arithmetic mode. With the archive
already cross-built, and DEPS pointing to the cross libtiff/jpeg installation:

```sh
make -j4 -o spandsp -o spandsp-master/src/.libs/libspandsp.a \
  v90_engine_peer audio_sock_modem half_v90modem \
  CC=arm-linux-gnueabi-gcc USE_LOCAL_PJPROJECT=0 \
  PJ_CFLAGS= PJ_LIBS= DSVD_CFLAGS= DSVD_LIBS= \
  CFLAGS="-O2 -mcpu=arm926ej-s -marm -mfloat-abi=soft -ffp-contract=off -DV34_FIXED_POINT -I. -Ispandsp-master/src -Ispandsp-master -Iport -I$DEPS/include" \
  HEADLESS_LDFLAGS="spandsp-master/src/.libs/libspandsp.a -static -L$DEPS/lib -ltiff -ljpeg -lm -lpthread -lutil -latomic"
```

This build disables the optional host DSVD codecs only. All three targets
linked as static ARM EABI executables. The peer logged **fixed point** from
the linked library in both processes. A mixed-layout stale-library build
logged floating point and failed training, so checking this is mandatory.

Build `engine_pair_test.c fdm_bank.c` on the native host with the SpanDSP
headers and `-lm`. In a scratch test directory put the native driver and a
wrapper named `v90_engine_peer` which execs
`qemu-arm-static -cpu arm926 /absolute/path/to/arm/v90_engine_peer "$@"`.
The driver uses the unchanged frame pipe and PTYs, not injected/replayed
payload. With `ENGINE_PAIR_KEEP_LOGS=1`:

```sh
./engine_pair_test --both-env ME_MODE=v90 \
  --both-env ME_V90_UPSTREAM_3429=0 --call-env ME_V90_ROLE=analogue \
  --both-at ATS2=255 --expect V90 --payload-random-bytes 2048 \
  --payload-exact --seconds 50

./engine_pair_test --both-env ME_MODE=v92 --call-env ME_V90_ROLE=analogue \
  --both-at AT+PIG=0 --both-at ATS2=255 --expect V90 \
  --call-log 'V.92 analogue B1u/B1d complete: upstream=48000 downstream=56000' \
  --answer-log 'V.92 startup complete (upstream PCM 48000 bps, downstream PCM 56000 bps)' \
  --both-log 'V.42 LAPM connected' --payload-random-bytes 8192 \
  --payload-exact --seconds 60
```

The diagnostic modulation enum reports V90 for V.92 too; the explicit
B1u and PCM upstream logs, rate, LAPM and exact payload assertions qualify
the V.92 call (not the enum alone). Both peer processes were emulated.

| Mode | Up/down negotiated | Exact bytes each way | Up/down payload goodput | Simulated call duration |
|---|---:|---:|---:|---:|
| V.90 | 31,200 / 56,000 | 2,048 | 25,600 / 45,511 bit/s | 14.50 s |
| V.92 | 48,000 / 56,000 | 8,192 | 43,116 / 50,412 bit/s | 13.88 s |

For these initial runs, answer-side RX data callbacks consumed 49.76 ms
(V.90) and 49.61 ms (V.92) mean wall time per 20 ms media frame under QEMU,
versus 0.41 and 0.39 ms TX; caller RX consumed 2.57 and 11.07 ms. These
are host emulation wall times including scheduling/logging, **not** target
cycles or physical ATA timing. The answer RX path is the next profiling
target. The native log format reports phase-separated callback statistics.

### GBA feasibility

The Nintendo AGB programming manual specifies an ARM7TDMI at 16.78 MHz
with 32 KiB internal and 256 KiB external work RAM
(https://www.manualslib.com/manual/3342081/Nintendo-Game-Boy-Advance.html?page=23).
The linked ARM Linux peer has 4,915,404 text/rodata bytes, 46,400 initialized
data bytes and 4,683,360 BSS bytes, before heap, stack or thread resources.
The writable static state alone exceeds GBA work RAM by about 16 times.
`g_v90_cp_live_samples` and `g_v92_b1u_capture` account for 640,000 and
716,800 bytes respectively; the two line echo states total 574,384 bytes.
Some buffers are mode-specific and could be overlaid or reduced in a tailored
single-protocol engine, but this is not an unchanged cartridge port.
The earlier 97-tap complex RRC alone needs ~700 ARM9 instructions per
9,600 Hz output (~6.7 million instructions/s), not counting ARM7's multi-cycle
multiply/loads or the rest of the receiver. No real-time GBA claim follows.
A small selected modem (e.g. V.22bis) with DMA audio/output and an external
codec/line interface is a much more realistic starting experiment.

A second V.90 pair enabled `ENGINE_PEER_QUIET=1` in both guests, increased
the exact binary transfer to 8,192 bytes each way and held DATA 3 seconds
after transfer. It stayed connected for 19.18 simulated seconds at
31,200/56,000, delivered 28,248/50,412 bit/s payload, and passed.
Digital-answer RX still averaged 47.28 ms per 20 ms data callback (318
callbacks, every one over the host-emulated deadline); TX averaged 0.41 ms.
This confirms verbose formatting alone is not the bottleneck. Do not
translate these timings into a physical ARM926 CPU utilization figure.

Native arm64 macOS also built all three headless targets; the portable
modulus regression checksum matched, and a 2,048-byte-each-way V.92
closed loop passed at 48,000/56,000 with LAPM.

## ARM9/ARM7: batched fractional T/3 equalizer input (2027-01-02)

The V.90 §9.4.2.5 fixed receive equalizer used the general, bounds-checked
fractional ring accessor once per tap (and again for a qualified NLMS
update). The taps read consecutive samples at one fractional phase.
Normalize that phase once and validate the retained window and physical
ring bounds once. In the common contiguous case reuse the adjacent
sample from the preceding linear interpolation; use the original
scalar accessor at the ring/history edges. The exact Q formats,
interpolation floor, conjugation, zero-fill and timing are unchanged.

`python3 port/arm926_fse_window_bench.py` executes the old and new kernels
on Unicorn ARM926 (Clang 23.1.7, ARM mode, -O3). Set
`ARM_CPU=arm7tdmi` for ARMv4T code on Unicorn's TI925T model. Each
target passed 2,376 windows against an independent Python integer
oracle, including negative and multi-sample phase offsets, conjugation,
wrap, initial zero-fill, stale and future samples, and absolute counts
beyond 32 bits. Representative contiguous windows:

| Target | Taps | Old slots | New slots | Reduction |
|---|---:|---:|---:|---:|
| ARM926 | 21 | 1526.9 | 339.7 | 77.7% |
| ARM926 | 41 | 2964.8 | 583.6 | 80.3% |
| ARMv4T | 21 | 1324.4 | 340.7 | 74.3% |
| ARMv4T | 41 | 2570.6 | 584.6 | 77.3% |

These are instruction slots per **window**, not whole-symbol DSP cycles
or physical CPU utilization. At 3200 symbols/s the ARM926 21-tap
contiguous window saves about 3.8 million instruction slots/s for
filtering alone, with additional savings when the NLMS update runs.
Edge windows are slower than the contiguous path, but the mean edge
cost for 21/41 taps also fell on both targets. The single-tap control is
not an improvement (the real equalizer uses 21 or 41 taps). No precision
reduction, sample buffering or modem timing change is involved.

Native fixed-versus-fixed receiver replay compiled the current
v34rx.c before and after this change, with the same fixed-point support
archive and replay entry point, -O2 and -ffp-contract=off. Four original
recordings produced identical published bit streams:

| Fixture | Rate | Forced handover | Identical bits |
|---|---:|---:|---:|
| apple-direct-v90-b1/late-e-rx.ulaw | 9600 | 6.2 s | 60,696 |
| diva-v90d-reneg-b1/reneg-rx.ulaw | 31200 | 4.6 s | 90,402 |
| goal-matrix-115515Z/rate28800-r2 | 28800 | 22.5 s | 1,863,288 |
| goal-matrix-115515Z/rate26400-r2 | 26400 | 86.5 s | 2,939,574 |

Total 4,953,960 bits. Both short captures acquire and do not lose
carrier. The long recordings acquire and retain their baseline
carrier-loss outcome, so bit equality does not mean all payload was
correct. No real ATA or modem was changed; the full echo canceller,
wide NLMS divisions, trellis and LAPM still need separate profiling.

## ARM926: exact shared-denominator NLMS (2027-01-02)

The decision-directed T/3 update (V.90 §9.4.2.5, implemented in
`v90_t3_emit_ready()` as a normalized LMS filter) divides both gradient
components of every tap by the SAME positive energy. On ARMv5, switch
from 42/82 software signed divisions per 21/41-tap update to one
unsigned division and exact quotient recovery. Define
`m = floor((2^64 - 1) / energy)`. The high half of the product
`abs(numerator) * m` gives a quotient no more than one low; testing
the residual against the denominator corrects it. Restore the sign
to reproduce C's truncation toward zero, including INT64_MIN. Retain
all wide Q1.46 tap accumulator precision and the existing multiply/
shift order. The optimization is default on ARMv5 only;
`-DV34_FX_RECIP_DIV=0` restores ordinary division, and 1 enables
the same code for portable testing. ARMv4T/GBA not yet qualified
with an ARMv4-specific division runtime.

`port/arm926_lms_div_bench.py` compares the real compiled update against
the old code and an independent Python integer oracle. It requires
Clang, Unicorn 2, ARM bare-metal binutils and `ARM_LIBGCC` pointing
to an ARM EABI libgcc archive (tested Debian armel GCC 12.2.0,
`libgcc-12-dev-armel-cross_12.2.0-14cross1_all.deb`).
It executes the actual EABI software division helpers, not a synthetic
divide cost. Target ARM926EJ-S, ARM mode, Clang 23.1.7 -O3:

| Taps | Independent updates | Old slots/update | New slots/update | Reduction |
|---|---:|---:|---:|---:|
| 21 | 240 | 13,716.6 | 3,515.0 | 74.4% |
| 41 | 240 | 26,118.1 | 6,387.5 | 75.5% |

All 480 updates (14,880 complex tap outputs) match exactly across
ring shifts 6–26, signed gradients, and a broad range of energies.
20,488 full-range signed quotient cases match Python, including
power-of-two and near-limit denominators. In the narrower initial
120-case-per-size Q14–24 matrix, the reductions were 77.9/79.1%;
the broader numbers above are the headline. A 21-tap update saves
about 10,202 instruction slots on this matrix, or up to 32.6M slots/s
*if* adaptation runs every symbol at 3200 baud. Actual adaptation is
gated by receiver quality and physical CPU timing is unmeasured.

Native convergence test: compile `port/v34_fixed_lms_test.c` with
`-O2 -ffp-contract=off -DV34_FX_LMS_DUMP_ACC` and set
`V34_FX_RECIP_DIV` to 0 and 1 in separate builds. With
`RSHIFT:AMPL` values 14:1000, 16:1000, 14:8000 and 20:100,
each 200,000-symbol run produces the same output and all 42 final
wide accumulator components. The default test has residual
2.2564e-9 and 114.0 dB tap agreement against float.

The four recordings in the previous section were rerun with the two
division choices forced on native macOS, using the same current
receive source and fixed-point support archive: all 4,953,960 published
bits matched. Separate candidate builds instrumented the actual NLMS
call site without changing published bits: 20,264 updates in the Apple
capture, 9,306 in Diva and 184,053 in rate28800-r2. This confirms the
replays exercise the adaptive code, not merely acquisition or frozen
taps. No protocol behavior, hardware, or line timing changed.


## Whole-engine ARM926: 10 ms G.711 blocks (2027-01-02)

Cross-built the complete headless engine again, using Bootlin
`armv5-eabi--glibc--stable-2024.05-1` (GCC 13.3, ARMv5TEJ soft float),
static IJG JPEG 9f and libtiff 4.7.0, and QEMU user-mode 10.0.13
`-cpu arm926`. Both modem processes execute the actual ARM binary.
The Linux native driver exchanges exactly 80 DS0 codewords per callback,
rather than its normal 160. This is a scratch build of
`engine_pair_test.c` with `#define FRAME 160` changed to 80: the
25-frame payload-start delay consequently becomes 250 ms. No impairment
or post-transfer AT commands were used. Use distinct scratch PTY/log
paths per invocation, especially when running in separate PID namespaces.

Build procedure is the earlier fixed-point headless recipe, with
`LIBS=-ljpeg` added to SpanDSP configure (static libtiff depends on it),
`ac_cv_fixed_point_machine_arm_buildroot_linux_gnueabi=no`, and
`--host=arm-buildroot-linux-gnueabi`. Build the library at -O0 except
`v34rx.lo` at -O2, with `-ffp-contract=off`. Compile the application
at -O2. With the full current engine at e5b548f7, replace only
`spandsp-master/src/v34rx.c` for the baseline with the file from
1793000a and compile that object with `-DV34_FX_RECIP_DIV=0`. Relink
the static library and peer; do not reuse a stale peer. The candidate
uses current v34rx.c and the ARMv5 reciprocal default. A third,
experimental build also compiles the current `v34rx_data.lo` at -O2
(no source edits; all other library objects remain -O0 except v34rx).
All peers logged the fixed-point datapath and ARM EABI5 static linkage.

For each build, use the native driver and the QEMU wrapper described
above; the long runs use 8192 independent binary bytes each way and
two seconds of DATA hold:

```sh
ENGINE_PAIR_KEEP_LOGS=1 ENGINE_PEER_QUIET=1 ME_V90_DATA_LEAN=1 \
./engine_pair_test --both-env ME_MODE=v90 \
  --both-env ME_V90_UPSTREAM_3429=0 --call-env ME_V90_ROLE=analogue \
  --both-at ATS2=255 --expect V90 --payload-random-bytes 8192 \
  --payload-exact --seconds 60 --hold-seconds 2
```

All five independently logged long runs passed 8192 bytes each
direction at 31,200 up / 56,000 down, with no loss of DATA during
the hold. A further 2048-byte-per-direction smoke call also passed.
Total qualified payload 84 KiB. CONNECT occurred at 13.02 s (caller)
and 13.05 s (answerer) in each long run; actual payload goodput was
28.49–28.62 kbit/s up and 51.2 kbit/s down. Both modem engines
consumed and transmitted equal sample counts. This qualifies the
10 ms clean digital loop, not a deployed ATA or an analogue line.

Digital answer-side receive wall-time per 10 ms media block, in ms
(the preexisting `[PERF]` histogram supplies approximate percentile
upper bounds; mean and maximum are measured):

| Variant | Data callbacks | Training mean | Training max | Data mean | Data p95 upper | Data p99 upper | Data max |
|---|---:|---:|---:|---:|---:|---:|---:|
| Baseline, regular diagnostics | 501 | 9.09 | 1574.35 | 32.86 | 49.15 | 65.54 | 818.84 |
| Current, regular diagnostics | 501 | 10.14 | 1802.30 | 35.53 | 49.15 | 65.54 | 885.55 |
| Baseline, lean | 502 | 8.68 | 1451.09 | 33.20 | 49.15 | 57.34 | 803.27 |
| Current, lean | 501 | 8.83 | 1521.55 | 31.99 | 40.96 | 57.34 | 790.83 |
| Current, lean + experimental data O2 | 502 | 8.37 | 1416.54 | 31.26 | 40.96 | 57.34 | 771.84 |

The two regular-diagnostic runs were on different CPU affinities;
the lean runs were sequential on the same two host CPUs. The regular
comparison does not establish a win; the lean mean improves by 3.6%,
and the extra -O2 experiment by a further 2.3%, too small to establish
a reliable speedup given host scheduling variance. All answer RX DATA
callbacks exceeded their 10 ms audio duration under this particular QEMU
host; answer TX averaged 0.32–0.36 ms. The current lean caller RX DATA
mean was 2.03 ms and its p99 upper bound 3.58 ms. The answer RX spikes,
rather than transmission, are the outstanding constraint.

These are host emulation wall times, **not ARM926 cycles**, silicon CPU
load, or a physical deadline qualification. In particular they include
soft-float emulation, worker scheduling and logging. The kernel
instruction-count wins are independently verified, but the full engine
has other hot paths and batch acquisition work. The `v34rx_data.lo`
optimization reduced executable text by 12,352 bytes, but has only
this clean V.90 qualification: do not change the global build default
until replay, V.34/V.92 and impairment matrices pass. Next isolate the
maximal RX callback by stage and subroutine, including training and
B1 acquisition, then measure on actual ARM926 hardware. No physical
ATA firmware or configuration was changed.
