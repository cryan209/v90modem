# V.92 PCM upstream against the d-modem/slmodemd rig — findings

**Historical investigation.** The July conclusion below that this rig cannot
validate PCM upstream was superseded by the later startup/receiver fixes in
[v92_quick_connect.md](v92_quick_connect.md). The November
[bit-level and trellis investigation](v92_upstream_trellis.md) reproduces the
peer's ideal transmitted symbols and identifies our higher-rate decoder limitation.
Do not treat the old malformed-transmitter conclusion as the current rig status.

Investigation of 2026-07-21. Outcome: **we can negotiate real V.92 with this rig, but
it cannot validate V.92 PCM upstream — its transmitter for that path is malformed.**
The startup work is sound and worth keeping; the upstream needs a different peer.

Related: `rig/slmodemd/README.md` (peer-side patch), `rig/d-modem/d-modem.c` (taps),
`docs/v92_short_phase1_plan.md`.

## 1. Why the peer always chose V.90

The peer confirmed V.92 capability at INFO0 and then selected V.90 every call. Its own
`-d9` log says why, in the same instant it consumes our INFO1d:

```
upstream selection: local cap - 1, remote cap - 1, requested in info1 - 32, isPCM - 0
P2 REPORT : V92 capabilities: local=1 , remote=1 , selected=90
```

PCM upstream is V.92's only data-pump gain over V.90, and INFO1d **Table 17 bit 70** —
the bit advertising it — was hardcoded to zero in `v34tx.c`. The peer correctly
concluded there was nothing left to select.

`v34_set_v92_pcm_upstream_capability()` now drives that bit, behind
`ME_V92_PCM_UPSTREAM`, **off by default**: our upstream data path is still V.34/V.22bis,
so setting it claims a data-mode receiver we do not have.

## 2. The peer's "V.92Lite" refusal is one hardcoded-clear bit

With bit 70 set, the peer refused and retrained:

```
we got PCM upstream under V.92Lite (after Info1d), retraining to V.34 upstream...
```

Disassembly of `V34GiveINFO1dBits` (slmodemd 0x2aa30):

```
isPCM = local_cap && remote_cap && (our INFO1d bits[0xe] & 0x20)
if (!isPCM) return 0
p = *(v34obj + 0xac3c)                    /* = m->dp_runtime */
if ((signed char)p[2] < 0) return 0       /* PCM upstream ACCEPTED */
log("... under V.92Lite ..."); InitiateRetrain(90); return 1
```

`dp_runtime` byte 2 is a flags bitfield: bit 4 = V.92 mode, bit 6 = `DSPINFO[8]&1`,
**bit 7 = PCM upstream permitted**. `dp_runtime_create` clears bit 7 unconditionally
(the `andb $0x7f` sits on the merge point of both branches) and nothing in the linked
binary ever sets it. So the blob's PCM-upstream path — including
`V34SetINFO1aBits`'s `PCM Upstream is selected (info1)...` — is complete but
**unreachable**. "V.92Lite" is one dead bit, not missing code.

`rig/slmodemd/v92-pcm-upstream.patch` sets it. With both sides advertising:

```
P2 REPORT : V92 capabilities: local=1 , remote=1 , selected=92
VPcmV34Main: PCM Upstream is selected (info1)...
```

## 3. The first real Table 19 INFO1a falsified three assumptions

`get_strict_v90_info1a_locked()` had been written from the spec text with no ground
truth. The first genuine Table 19 frame (raw `3f c0 89 fd 0f 09 44`):

| field | code expected | actual |
|-------|---------------|--------|
| `raw_12_17` | 0 | **63** |
| `raw_32_33` | 0x2 | **0** |
| upstream rate code | 3..5 | **6** |

Upstream rate code **6 = 8000 sym/s is the PCM upstream itself** — V.92 replaces the
V.34 upstream carrier rather than naming one. That makes 6 the one unambiguous marker
that the peer selected V.92. Anything else now falls through to the V.90 rules even
under a mutual-V.92 INFO0 contract, which is the demotion path.

## 4. Phase 3 fixes (clause 9.5.1.1)

- **MD=0 short flow (9.5.1.1.1).** `v92_p3_rx` had no knowledge of INFO1a's MD length
  and always ran the MD-bearing path, burning its 8000-sample timeout waiting for a
  second Ru/uR pair a peer signalling MD=0 never sends. Fixed; `md_timeout` 2 → 0.
- **Ja is a CRC-valid descriptor, not an energy edge (9.5.1.1.3).** The V.90
  energy-gap heuristic fired on the V.92 upstream's pre-Ja gaps and started Sd during
  the peer's own training — which is why the peer logged `Error Energy = -0.000` for
  entire calls. Gated off under V.92.
- **TRN1u minimum (9.5.1.1.3).** `TRN1U_MIN_SOFT_T` was 256 against the spec's 2040,
  so soft mode searched for Ja *inside* the peer's TRN1u.

## 5. What the upstream signal actually is

Measured over the Phase 3 window (10.0–14.5 s) with a **pre-interpolation tap** added
to `dmodem_get_frame` (`/tmp/dm_from_dsp_9600.raw`, the DSP's native 9600 Hz output —
`dm_from_dsp.raw` is written *after* the 6/5 resample and cannot separate "resampler
destroyed it" from "DSP never produced it"):

- Strong cyclostationary line at exactly **1600 Hz in x²**, with **no periodicity in
  x** (autocorrelation at lags 5/6/12 ≈ 0; 6-sample fold coherence 0.009). That
  signature is a linear modulation at **1600 symbols/second**.
- Band-limited ~600–3600 Hz. V.34 controls show 2333/2343 Hz lines by comparison.
- 1600 sym/s is neither a V.34 rate nor the 8000 sym/s V.92 PCM upstream requires.

**Conclusion:** we enabled a transmit path that had never executed in this build, and
it emits a signal matching neither the spec nor any receiver worth building. No
receiver work on our side will complete a V.92 PCM-upstream call against this rig.
Treat V.92 upstream captures from it as invalid truth data.

## 6. Hypotheses that were tested and refuted — do not re-chase

| hypothesis | how it died |
|---|---|
| Equalizer loses lock across TRN1u | `pll_alpha` is declared and never applied in `p3_demod.c` — a real latent bug — but wiring it in left the numbers **byte-identical**. Reverted. |
| Sd mistimed vs the peer's 2.6 s demodulator lag | `ME_V90_SD_DELAY_MS=2600` changed nothing; the peer's window was open ~15 s of an 18 s call. |
| Peer never transmits in Phase 3 | `txstate SILENCE` is only the **V.34 handshake** machine; the V92Modulator has the line. Measured RMS is a steady ~1250 throughout. |
| Signal is PCM-domain ±LU we mis-descramble | 8.5.7 does say TRN1u is **not** differentially encoded (contrast Jd/Jp in 8.6.2/8.6.3), and `trn1u_process()` differences anyway — a real doc/code discrepancy. But brute-forcing all four invert × differential combinations never exceeds **53%** ones where the spec demands ~100%. Reverted. |
| The 6/5 linear interpolator destroys the upstream | The 1600 Hz line is strongest **already at 9600 Hz pre-interpolation**. Exonerated. |
| The 1600 Hz line is Phase-3-specific | Present everywhere (+22 dB in V.34 controls). An earlier reading to the contrary came from listing only top-5 lines. |

## 7. Method notes

- **Work offline, not on the rig.** `tools/v92_p3_rx_smoketest.c` drives `v92_p3_rx`
  over a saved capture; `vpcm_decode --p3` and `--p3-symbol-export` give per-symbol
  I/Q. Seconds per iteration and deterministic, vs ~2 min per rig call with real
  run-to-run variance.
- `v92_p3_rx_smoketest.c` has no makefile target; build it by hand with
  `-I. -Ispandsp-master/src -Ispandsp-master/src/.. -I$(brew --prefix libtiff)/include`
  and link `spandsp-master/src/.libs/libspandsp.a -ltiff -lssl -lcrypto -lm`.
- The RTP path is transparent: DSP tap and our received capture match to 0.1 dB.

## 8. 2026-07-23: the upstream descrambler polynomial was wrong (GPC where GPA belongs)

Found during a V.90 §5 conformance audit and fixed tree-wide. V.92 §6.3 mandates
**GPA = eq 7-2/V.34 = 1 + x^-5 + x^-23** (delay taps 5/23 → `reg>>4 ^ reg>>22`)
for everything the analogue modem transmits, but every V.92-native upstream
descrambler in the tree — `gpa_descramble()` and `gpa_descramble_t17_bit()` in
`v92_p3_rx.c`, `v92_gpa_scramble()`/`v92_trn2u_descramble()` in `v92_trn2u.c`,
`ja_descramble_reg_bit()` in `v92_ja_decode.c` — read `reg>>17` = delay tap 18 =
**GPC**. Root cause: GPA's positive-power form x^23 + x^18 + 1 was misread as
having a delay tap at 18. In positive-power form the x^18 term corresponds to the
**5-symbol** delay (x^23 · x^-5); the degree-N-term-equals-tap reading is exactly
backwards. The `v92_trn2u.h` descrambler-mode enum had its GPA/GPC prefixes
swapped the same way (both register reflections).

**Validation.** The §6 TRN1u check cannot be re-run meaningfully: the forced-
upstream captures it was measured on are invalid truth data (§5 — 1600 sym/s
non-signal), so no polynomial decodes them. The decisive evidence is in-tree and
live-measured on the same peer family under the same analogue-modem-GPA mandate
(V.90 §6.5 ≡ V.92 §6.3): spandsp `v34rx.c`'s V.90 branch records that
SmartLink's real upstream resolves at **96–99% ones with tap 4 vs ~52% with
tap 17**, and spandsp's role assignment (`v34tx.c`: answerer tx tap = 4, caller
tx tap = 17) fixes the tap↔polynomial mapping. The §6 refuted-hypothesis row
("never exceeds 53% ones") brute-forced invert × differential **at fixed
tap 17** — the polynomial was never varied, and ~53% is the wrong-tap signature,
though on those captures the malformed transmitter suffices as explanation.

**State after the fix:** all upstream sites use taps 4/22; the enum labels now
mean what they say (results recorded against the old labels mean the other
polynomial); TX and RX moved together so the trn2u loopback tests still pass.
The offline Agere/Motorola/USR QC sweeps (`docs/v92_phase4_implementation.md`)
cannot discriminate the polynomial yet — they fail at symbol recovery upstream
of the descrambler — and live V.92 Phase 3 validation remains blocked by the
peer's V.90-form INFO1a, so a live all-ones TRN1u confirmation is still pending.

## A peer that rounds its precoder feedback or offsets its negative points (2026-11-24)

D-Modem's interop notes (d-modem.github.io/D-Modem/interop-details/, ESS
ES56H-PI) report two departures from §6.4.2 in that analogue modem, in CPd
point units where its grid step is 16: its precoder rounds the feedback down
to the grid, x(n) = u(n) + 16 floor(fb/16); and with no precoder
coefficients each negative point is sent one step (16) farther out. Before
they corrected for it, B1u had about 5% of its bits wrong. Our receiver has
no correction for either. `V92_UPSTREAM_QUIRK_FB_FLOOR` and
`V92_UPSTREAM_QUIRK_NEG_STEP` (`v92_upstream_data.h`; on our analogue
transmitter with `V92_TEST_UPSTREAM_QUIRKS=1/2/3`) reproduce them.

**Engine pair, no added noise:** all eight arms (quirks 0-3, precoder default
or forced with `ME_V92_PRECODER=2`) connect at 48000 up, lock B1u by
decoding, and pass a V.14 payload byte-exact. 16 point units are about 8 DS0
on that line; the CPd's closest spacing is 80 units (about 40 DS0) against
4.4 DS0 of noise. The engine pair's `--loop-noise-db` cannot test further:
it adds noise both ways and the V.14 start-up junk fails the payload check
without any quirk.

**Upstream alone:** the equalised B1u receiver, fed the engine's 96-point
CPd (4G = 22, drn 19, 48000) through mu-law with added Gaussian noise
(sigma in DS0), 400 data frames, six paired seeds per cell, gives these bit
error rates:

| | sigma 6 | 8 | 10 | 12 |
|---|---|---|---|---|
| no precoder, spec peer | 0 | 0 | 8.0e-4 | 6.2e-3 (2/6 no lock) |
| no precoder, negative points one step out | 0 | 7.2e-4 | 2.2e-3 | 4.2e-2 (2/6 no lock) |
| p1 = (0.0002, -0.0001), spec peer | 3.5e-2 | 3.8e-1 | no lock | no lock |
| p1 = (0.0002, -0.0001), feedback rounded down | 4.7e-1 | no lock | no lock | no lock |

Either departure costs about 2 DS0 of noise tolerance; the rounding also
starts errors at sigma 4 (1.2e-1) where the spec peer has none. The precoded
rows show something independent of ESS: with coefficients the receiver
decodes symbol by symbol (no Viterbi), and loses 4 DS0 against the same
peer. With p1 = (0.10, -0.05) and no channel ISI nothing locks at all,
because x(n) is then off the codec's levels (the reason the engine sends
coefficients only where the feedback pays, `modem_engine.c` near
`V92_PRECODER_MIN_GAIN`).

**Viterbi for precoded CPds (2026-11-24).** Every CPd we send has LZ1 = 0
and LP2 = 0, so the 6.4.2 feedback and the prefilter's feed-forward taps
depend only on past x(n), which the receiver has already observed: it
strips them before any decision (x = (v - sum z2(k) x(n-k)) / z2(0),
u = x - sum p1(k) x(n-k)) and runs the same 16-state trellis on u.
`v92_upstream_viterbi_supported()` names the CPds this covers; one with z1
or p2 taps still slices symbol by symbol. Same harness, same seeds:

| | sigma 6 | 8 | 10 | 12 |
|---|---|---|---|---|
| p1 = (0.0002, -0.0001), spec peer | 0 | 0 | 8.0e-4 | 6.0e-3 |
| p1 = (0.0002, -0.0001), feedback rounded down | 0 | 1.6e-4 | 3.0e-3 | 2.8e-2 |

The precoded spec-peer row now equals the unprecoded one, and the ESS
rounding costs the same 2 DS0 as the other quirk. **What this does not change:
live calls.** With the Phase 3 equaliser carried into data mode (every live
precoded call), the engine arms the receiver with the coefficients stripped
(`modem_engine.c`, `me_v92_arm_b1u_locked_locked()`): the channel's own
postcursor ISI, which the precoder was designed against, takes the feedback
back out before the equaliser's output, so that receiver already ran the
trellis. The harness above has no ISI, so it exercises the receiver only
on the raw path that skips the equaliser. Live slmodemd A/B the same day (3 calls a
side, alternated): identical precoded CPd, B1u locked by decoding, about
38000 lines each way on both builds. `v92_b1u_lock_test`
covers it with p1 = (0.10, -0.05) at two phases and two B1u lengths; the
old decoder got 686 bits wrong or never locked on those cases.

## The ESS modem itself, on D-Modem's offline rig (2026-11-24)

`half_v90modem` against D-Modem's `half_ess` (ESS's own driver,
`docs/dmodem_interop.md`) is the first time the receiver has met the real
peer rather than the quirks above. The B1u failure there began with two
separate problems.

**Ours: no Ed after a late acknowledgement (§9.6.1.1.4).** ESS's SUVu' came
more than 100 ms after our CPd, so §9.6.1.1.3 had us repeating CPd, and once
its CPu arrived every repeat was a CPd'. §9.6.1.1.4 sends Ed once we have
sent "a CPd or SUVd sequence with the acknowledgement bit set" and received
the peer's ack, but `v92_ack_sent` was only set by an SUVd', which the repeat
never sends. So the peer's SUVu' changed nothing: 275 CPd's went out until the
B1u deadline, and ESS sat in SUVu' waiting for Ed. Everything measured on
the upstream before this fix was ESS's SUVu', not B1u. A CPd' now counts
too (`v90_build_v92_cpd_native()`). `vpcm_loopback_test`'s "Ed after a late
acknowledgement" covers the timeout path: Ed now follows 60 symbols after
the SUVu', where before it stayed in CPd' past 1720 symbols. SmartLink acks
inside the window, so it never hit this.

**Then: ESS's precoder.** With Ed out, ESS sends E2u and B1u, but B1u still
never locks. The TRN2u equaliser is clean right up to that point (0.025-0.034
from the four levels with feedback, 0.12-0.17 feed-forward only, in ±1/±3
units). From B1u on, its output has no structure at all: rms 1.32, 0.075 from
the nearest of the CPd's levels where white is 0.090. Undoing the live p1,
either sign, does not help. Three CPd changes, all taken from D-Modem's own
ESS code (`dsp/v92.cpp`), did not lock it either:
- Moduli M with LC >= 2M and LC >= M(1 + sum |p1|) + 2 (`pf_rate()`), so the
  precoder has room inside the set (drn 2, 25333).
- Points on a uniform grid (2j + 1) x step, as D-Modem's precoder-only
  `design()` uses.
- Both together.

D-Modem's own modem fails the same way:
- **Precoder only** (`DSP_V92_PREFILTER=0`): its CPd at 41333, M 36,
  sum |b| 0.27, gave "B1u does not come through", with 1071 zeros in
  2976 bits at mse 0.0004. The signal lands on the grid but the bits are
  wrong. It then drops PCM upstream.
- **Prefilter** (64 taps, the default): 40000-41333, as its notes say.
- **No precoder** (`DSP_V92_PRECODE=0`): 29333, M 13, 52 points; B1u is
  clean after 2-3 frames, on three runs.

So against ESS, a precoded CPd without a real prefilter does not work for
either modem. An unprecoded one does, but ours cannot design one on this
line: our data mode keeps only the feed-forward taps (see
`me_v92_data_slicer_locked()` for why feedback on data decisions was taken
out against slmodemd), and those leave sigma 490 DS0 where the feedback
solve reads 98. The CPd design then gives up ("cannot arm B1u receiver").
The fix is one of two receiver features, neither of which we have:
- decision feedback in data mode for an unprecoded CPd;
- a prefilter design (z2 taps with the points on G.711 levels), D-Modem's
  route to 41333.

### Decision feedback in data mode, and answering ESS's Ru (2026-11-24)

The first of those two features is now built. Each part below was needed
before ESS's upstream carried data.

- **The fallback.** A precoded B1u that misses its deadline sets
  `g_v92_plain_upstream` for the rest of the call (`v92_b1u_deadline_expired_locked()`).
  From the retrain on, the CPd is unprecoded and data mode keeps the
  decision feedback on the data levels (`me_v92_plain_dfe()`;
  `ME_V92_PRECODER=3` forces it from the first attempt). The rate is priced
  on the feedback equaliser's sigma. The 2 s refits solve feed-forward and
  feedback taps together.
- **Refits wait for B1u's lock.** A decision-directed solve with feedback,
  run before lock, settles on its own decisions: 0.005 LU from the levels
  while nothing decodes.
- **The coefficient section must be present.** A CPd with Table 30's bit 20
  clear made ESS transmit exact silence after Ed. It reads the absent
  section as LZ2 = 0, so §6.4.2's prefilter output sums no taps. The CPd now
  carries D-Modem's identity section: LP1 = 4 zero taps, LZ2 = 4 with
  z2(0) = 32767, LZ1 = LP2 = 0 (`v90_set_v92_upstream_identity_filters()`).
  The B1u receiver treats that section as unprecoded.
- **§9.8.1.2: answering the analogue modem's renegotiation.** In μ-law the
  above passes the row at 29333-30666 up, with 71-76 DS0 from the levels
  over a 20 s stream. In A-law ESS sent Tone A about 9 s into every call.
  With D-Modem's own digital modem, ESS sends Ru and drops the downstream
  50666 -> 49333 (§9.8.2.1). We only looked for Ru after our own Rd, so its
  Ru went unanswered and ESS retrained. Capping our downstream at 44000 or
  48000 stopped the retrain (20 s streams both ways, 0 frames rejected), which
  confirmed it. Data mode now watches the equaliser output for Ru (48
  symbols of the period-6 sign pattern; `me_v92_ru_watch_symbol_locked()`).
  It clamps the decoder on Ru and answers R-bar-u with Rd (§9.8.1.2.2), then
  carries on as for our own renegotiation (§9.8.1.2.3 -> 9.8.1.1.2).
- **The renegotiation keeps the feedback.** `v92_p3_eq_restore_feedback()`
  zeroes the feedback taps, which suits the feed-forward-only data mode. In
  the feedback mode the feed-forward taps were solved together with the
  feedback, and zeroing it left TRN2u 1340 DS0 from its levels: rms 1.08 LU,
  no CPd buildable (drn < 1). `v92_p3_eq_reopen_feedback()` keeps the pair.
  The exchange then reaches TRN2u sigma 0.024 LU, CPu, CPd', SUVu', Ed and
  B1d.

### ESS A-law: the decision feedback ran away (2026-11-24)

In A-law, ESS's B1u used to fail in two ways:
- **On the levels, but nothing decoded.** This happened on about half of the
  startup attempts. The output sat 0.046-0.053 LU from the nearest level,
  against 0.020-0.025 on attempts that locked.
- **Far off the levels.** This happened on every attempt after a
  renegotiation. The output was 3.5-3.9 LU rms and 0.71 LU from the levels.

Neither was the CPd, ESS's mapping or a scale error. Identical CPds both
locked and failed, and no gain from 0.5 to 5 fits the failing values to the
constellation.

The dumps of the B1u search's input (the equaliser output from the CPd
acknowledgement on) show what happens. SUVu' sits on its four levels. Then,
within about 150 symbols, the output turns into a sign-alternating
oscillation that grows to ±5 LU. That is a decision-feedback runaway. On the
dense data levels a wrong decision goes back through the feedback taps. Where
the gain of sum fb_k z^-k is above 1, the error comes back larger.

The TRN2u joint solves came in two shapes:
- **One dominant tap**, fb ≈ (-0.74 or -0.82, small ...). These peaked at
  1.01-1.05 and locked, or missed narrowly at 1.085.
- **An alternating, slowly decaying tail**, fb ≈ (-0.20, +0.17, -0.18, +0.15,
  -0.14, +0.13, -0.10, +0.07). This peaked at 1.12-1.14 at fs/2 and never
  locked. Every renegotiation's solve had this shape, and so did some startup
  ones.

On four-level TRN2u, where every decision is right, both shapes fit equally
well (0.015-0.031 LU). Only the dense levels tell them apart.

**The fix.** When data mode keeps the feedback, the last joint solve is
solved again with ridge on its feedback columns, raised until the
feedback's peak gain is at most 0.9 (`V92_DATA_FB_GAIN_MAX`,
`v92_p3_eq_limit_feedback()`). Every later joint refit is held to the same
limit. Solves that peaked at 0.93-1.14 come out at 0.75-0.89, with
0.026-0.072 LU on TRN2u.

**Results.** Forced unprecoded at drn 6 (`ME_V92_PRECODER=3
ME_V92_UP_DRN=6`), 6 calls:
- 17 of 21 B1u attempts locked, after renegotiations as well. Before, about
  half of the startup attempts locked and none after a renegotiation.
- The 4 that missed were 0.028-0.054 LU from the levels.

On defaults, the precoded B1u still fails first, the retrain locks, and 2 of
3 calls passed the 20 s stream both ways at 48000-49333 down. The third
locked B1u, ran data, then failed on a B1u after a later renegotiation
(0.069 LU, limited peak gain 0.837) and fell back to V.34. On the same build
the SmartLink V.92 (both laws), SmartLink V.90, PCTel, SM56, Intel and ESS
μ-law rows pass.

**ESS's renegotiations are its own, not ours (2026-11-24).** Against
D-Modem's digital modem (`half_open8`) the same A-law row renegotiates 1-3
times a call too. The first Ru always comes at symbol 40091, about 5 s into
data, and each one steps the downstream down (50666 -> 49333 -> 48000).
D-Modem's upstream stays at about 40000 through all of them, and all 5 of
its calls passed. Against us, ESS steps the same way and sometimes back up
again (drn 17 -> 16 -> 17). Each call also has one renegotiation of our own,
asked for 6 s into data: the data-mode residual reads 112-150 DS0 against a
CPd designed on 71-110. That is the existing §9.8 redesign on the data-mode
figure, and those calls pass.

On a580829a's defaults 3 of 6 calls passed. The failures:
- A B1u after one of ESS's Rus misses (0.05-0.07 LU from the levels), the
  retrain falls back to V.34, and V.34 against ESS fails.
- Both startup B1u attempts miss, and PCM upstream is withdrawn.
- Three Rus come in quick succession at data start, LAPM never comes up, and
  ESS hangs up after 50 s.

So the gap is our upstream receiver: about 30000 where D-Modem gets about
40000, and too little margin for every B1u to lock.

Two things were tried, and neither helped:
- **Pricing the CPd on the gain-limited TRN2u solve.** The design sigma rose
  to 116 DS0, data mode then read 155-166, the rate did not change, and 1 of
  3 calls fell back to V.34.
- **A 3% B1u budget over the whole 16-frame window.** Every lock already
  reads 1.0000 ones, and the misses die with many errors, so no attempt was
  saved.

ESS's driver debug (`ESS_DEBUG=1`) shows only FIFO counters.

D-Modem does not run ESS's PCM upstream in A-law at all.

### The receiver gap was the A/D's sampling phase: Jp's Su extension (2026-11-24)

Our upstream against ESS was about 30000 where D-Modem's is about 40000
because **we always sent Jp with a zero Su extension** (Table 22 bits 18:33).
V.92 §8.6.4 says why that field exists: the digital modem cannot change the
central office A/D's sampling phase, so §9.5.1.1.6-8 has it measure the
phase on Su and ask the analogue modem, in Jp, to extend Su by a fraction of
a symbol. With zero, the A/D samples the analogue modem's pulse wherever its
clock happens to fall.

ESS's fell half a symbol off the peak. The channel fitted on TRN2u
(`ME_V92_PF_LOG=1`) had two equal taps where one belongs: -2761 and -3446
(the main tap 52% of the response's power). Interpolated half a sample later,
the same response is 97% one tap. Unequalised that is 0.4 dB of SNR. A 64-tap
prefilter would have reached only about 30 dB on it. The G.711 quantisation
of all that ISI (62 DS0 of the 63 DS0 fit error) is noise no receiver can
remove afterwards.

**The measurement.** Su's fundamental is 1333 1/3 Hz, and its phase on the
absolute six-slot clock of `v92_su` gives the channel's delay modulo one
symbol. Whole symbols are frame alignment, which TRN1u sets.
`v92_su_jp_phase()` sums the bin over the Su blocks before Su-bar.

**Su-bar's half symbol.** §9.5.2.1.7 sends Su-bar for 24.5T, so the analogue
modem's timing moves T/2 later there and stays moved. To check, fitted on
the line taps of two calls with Jp = 0 (TRN1u found by correlating against
§8.5.7's scrambled ones):

| | first Su | returned Su | TRN1u #1 | TRN1u #2 |
|---|---|---|---|---|
| SmartLink | 0.753 | 0.255 | 0.744 | 0.257 |
| ESS | 0.074 | 0.550 | 0.524 | 0.552 |

These are delay fractions in T. In both, the second TRN1u is the returned
Su's phase, which is the first Su's plus T/2. Measuring the returned Su
directly means holding Jd until enough of it has arrived (it starts 24.5T
after the Su-bar that ends Jd). One extra Jd repetition made SmartLink
Tone-A retrain in 4 of 4 calls, so we add the T/2 to the first Su instead.

**SmartLink applies the fraction backwards.** It advances where Table 22 says
extend. Asked for 0.247T, its second TRN1u came 0.247T earlier and its
response was nearly one tap (1362 with neighbours 23 and -225). ESS
extends, as the text says. Only 0 and T/2 mean the same both ways, so the
November implementation **rounded to 0 or T/2** (now opt-in:
`ME_V92_JP_PHASE=rounded`; see the December follow-up below). That leaves at
most T/4 on either kind of modem, a main tap of about 86% or more. Sent
exactly, the fraction put SmartLink T/2 off: 1159 against 558, and two
Tone A retrains. D-Modem's digital modem always sends 0x8000 ("back to the
phase of the first TRN1u"), which is the same robustness by another route,
but without the measurement. `ME_V92_JP_PHASE=exact` sends the fraction
unrounded, `=off` sends zero (as before), and a number in [0, 1) sends that
number.

**What ESS needed next.** On the peak, ESS's channel is one tap
(-4885, every other tap under 40) and the precoder has nothing to do. Two
things broke that case:
- The design then sent **no coefficient section**. ESS's data fitted our
  levels (0.021 LU) but never decoded (26 of 33 B1u ones, 4 of 4 calls). With
  an explicit identity section, as the fallback path already sent, it locks.
- The **feed-forward-only** data path ran the integer-timing B1u training.
  On that flat channel TRN2u's timing loop had wandered 11.6 samples, and
  rounding it left the taps 0.36 sample off, so the reference was never
  found. An unprecoded CPd now always keeps the decision feedback, held to
  the 0.9 peak gain. slmodemd always precodes (its 9600 Hz high-pass), so
  that path is unchanged for it.

**Results.** STREAM=10, D-Modem's rig:

| Row | Before | Now |
|---|---|---|
| ESS A-law | 3 of 6 calls, ~30000 up | 3 of 3, B1u at 37333 first time, 48000-52000 down |
| ESS μ-law | passes, 29333-30666 up | 3 of 3, 37333 up |

ESS's own renegotiations still step the rate down during a call (to 29333 at
worst). μ-law missed its first B1u in 2 of 3 calls (27 of 33 ones, 0.032 LU),
and the retrain locked 37333 both times. On the same build SmartLink V.92
(both laws, 34666 up, as before), SmartLink V.90, PCTel, SM56 and
both Intel rows pass, 9 of 9, twice. `v92_su_test` checks the measurement
over 120 delay, alignment, polarity and law cases.

**Live slmodemd check (Proxmox rig, aa6fcd24, 2026-11-24).** Eight 85 s V.92
calls, slmodemd dialling us (`vg_qc.sh`, PQC=0):
- Alternating the default against `ME_V92_JP_PHASE=off`, 3 calls each, all 6
  were identical: 36000 up, B1u locked on the first attempt, and Jd held 2
  repetitions for Jp's state 547923. slmodemd's Su measures 0.854T here, so
  the rounded extension is 0 and Jp is the same as before.
- Forced to T/2 (`ME_V92_JP_PHASE=0.5`), 2 of 2 calls trained the same way,
  at 36000. A nonzero Jp fraction does not upset slmodemd's Jp handling.

### 2026-12-30: exact Jp phase by default; two receiver fixes

V.92 Table 22 bits 18:33 and 9.5.2.1.8 specify a fractional extension
in [0,1)T. The original 3453C 2.3.33 Courier firmware benefits from
the measured extension. In six matched outbound cases at pre-call
delays 0..5 ms, all 32 KiB each way were exact on both settings:
old rounding selected 36,000 or 34,666 up (mean 35,555), exact selected
38,666 or 36,000 (mean 37,777). The first four calls improved 7.9 to
7.4 s for simultaneous 32 KiB payload, with unchanged 52,000 down.
Incoming calls were more mixed: 38,666 rounded, 36,000–38,666 exact,
all payloads exact. It is a timing correction, not a universal rate boost.

**Bug 1 (final Su-bar polarity detector):** our original comparison
required the final bar to be reversed by about 180 degrees relative
to returned Su; it ignored the actual Jp adjustment. On libv90modem
0.10.5 with a simulated analogue-to-digital 65-tap fractional-delay
filter (0.65T, 8 kHz samples, both G.711 laws), the returned Su's
fundamental was +129 degrees. Jp asked for 0.850T, so the final bar
was near 0 degrees, exactly the reversed phase plus 51 degrees.
The receiver missed it and searched in the middle of TRN1u instead:
raw sign correlation 0.414 at sample 76566. Independent correlation
against the actual GPA reference locates second TRN1u at 74690, all
256 signs agree (absolute polarity), within one sample of the old
rounded path. Pass the actual emitted Jp into `v92_su`; compare with
the intended extension and also the ignored/advanced alternatives.
The phase shift alone does not satisfy the reversal gate. The
retained 910-codeword excerpt reports the final bar at sample 761,
nine samples before the reference TRN1u start. 1,152 synthetic
extension/advance/ignored/negative-control cases pass.

**Bug 2 (moderate split-pulse timing basin):** under the 0.2T simulator,
Jp asks for 0.301T. TRN1u had a near-integer pulse at -0.020 samples
(83% of energy in its main tap), but the held equaliser's 0.24
neighbour ratio was below the old 0.35 split threshold. The resulting
159.2 DS0 residual meant no designable CPd, forcing V.90. For a genuine
fractional Jp, use 0.20 instead; the existing near-one-tap guard still
applies, and whole/half-symbol requests keep 0.35. Retiming to the
measured pulse and solving the taps restored V.92 on both laws.

| Simulated fractional delay | old rounded upstream (µ/A) | exact with both fixes (µ/A) |
|---|---:|---:|
| 0T | 28,000 / 28,000 | 28,000 / 28,000 |
| 0.2T | 24,000 / 28,000 | 32,000 / 32,000 |
| 0.65T | 32,000 / 32,000 | 32,000 / 32,000 |

All 12 calls transfer 16 KiB per direction byte-perfect and hold four
seconds, V.92 throughout the payload. Before the fixes, exact at
0.65T on both laws and 0.2T µ-law fell back to V.90. The current
default is exact; `ME_V92_JP_PHASE=rounded` preserves the existing
0/T/2 SmartLink workaround and the dedicated SmartLink test harnesses
opt in explicitly. With the final build, another eight matched native
3453C calls (both directions, pre-call delays 0 and 3 ms) transferred
64 KiB each way, exact on both timing policies. Both outbound exact
arms delivered the 64 KiB in 14.7 s versus 15.8 s rounded; one incoming
exact arm reached 36,000 rather than 38,666, so no general rate-increase
claim. The 79 focused V.92 engine, Su and Phase-3 line regressions all
pass with the exact default. No physical ATA/SIP line was changed or qualified.

### ESS μ-law's first B1u miss was the Phase 3 equaliser's timing basin (2026-11-24)

The first B1u missed in 2 of 3 μ-law calls (A-law sometimes too), and it was
decided before the CPd. The first TRN1u reaches us before Jp's extension, so
ESS's pulse is split across two samples there (0.524T), and the seed picks
main tap 30 or 31 more or less at random. Each case behaves the same way
every time it comes up:

| First TRN1u seed | Phase 3 equaliser at the CPd | Feed-forward sigma | CPd | B1u |
|---|---|---|---|---|
| main tap 31 | tau ≈ 0.05, one tap −1.01 | ≈ 58 DS0 | unprecoded | locks |
| main tap 30 | tau ≈ 0.52, taps −0.732 −0.540 (a split-pulse inverse, null at 4000 Hz) | 339-437 DS0 | precoded | misses, always |

The second TRN1u comes after Jp, so its pulse is on one sample (+0.044 to
+0.058 samples from its start, 88% of the power in one tap). But the gradient
timing detector (`e·dy/dy²`) minimises the error for the taps the equaliser
already has. Taps and tau have two joint minima, and the split-pulse taps hold
tau at the half sample. What we tried:
- **Snapping tau alone to the measured pulse.** The loop took it straight back
  (+83 ppm of wind-up by TRN2u).
- **Holding the loop until the TRN2u refit, with NLMS adapting the taps.** The
  second TRN1u's agreement gate refused the equaliser (86.3%).
- **Releasing the hold after a fixed 1536 symbols.** The loop ran to +324 ppm.

What works is moving both together. `v92_p3_eq_retime()` puts tau's fraction
on the measured pulse, starts a 1536-symbol least-squares refit inside the
second TRN1u's 2040T, and holds the timing loop open until that refit has
solved the taps (`v92_p3_rx.c`, `trn1u2_search`).

The pulse measure is good to the basin, not to the sample. On the clean
loopback (`engine_pair_test`) it reads 0.025 off the true instant. Moving
there left TRN2u at 13.5 DS0 instead of 4.3, so the CPd was designed on noise
that wasn't there, and the noise-forced §9.8 tests stopped renegotiating. So
the retime acts only when the taps are a split-pulse inverse: the larger
neighbour of the largest tap is ≥ 0.35 of it. Measured values: ESS main tap 30
0.48-0.49, main tap 31 0.14-0.21, the loopback 0.00.

Results, 16 ESS calls (8 per law) on D-Modem's rig: 16 of 16 pass, and every
B1u armed locked first time, 37333 up. Five calls were retimed. All five
trained the second TRN1u (97-98% agreement) and reached the CPd at
57.4-58.6 DS0, where main-tap-30 calls had reached it at 339-437 DS0. On the
same build the 9 regression rows pass (SmartLink V.92 both laws, SmartLink
V.90, ESS both laws, PCTel, SM56, both Intel rows).

Two ESS behaviours remain, and neither comes from this change:
- **Tone A about 21.4 s into the call (rx octet 171392-171904).** It comes
  after our first CPd and before ESS acknowledges it, and no B1u is armed.
  It hit 2 of 8 μ-law calls in this set; earlier it showed in f3, t6f, t8d and
  t8f, on builds without the retime and in calls the retime left alone. The
  retrain recovers it. ESS misses our CPd there; see "The 90 s ESS μ-law call"
  below.
- **A-law first TRN1u at about ±55 ppm and 26 dB.** This turned out to be
  ESS's transmitter. It is covered in the next section.

### ESS's transmit clock slews through its first TRN1u (2026-11-24)

About 1 A-law call in 8 passes our first TRN1u gate at 26 dB and ±55 ppm,
where the rest give 30-34 dB and ±2 ppm. Our timing loop then winds to about
±200 ppm, and tau reaches about −13 samples by the second TRN1u. Those calls
all have an odd TRN1u start sample; no μ-law call has done it.

The loop isn't biased. It is tracking a real slew:
- **ESS's pulse moves.** A 256-symbol channel fit across ESS's TRN1u
  (`live-rx.g711`, p6g) moves the pulse steadily from 2.94 to 0.83 samples
  over 11500 symbols, about −180 ppm. In a good call (p6e) it stays within
  2.83-2.92.
- **A fixed fit can't follow it.** One fit over the first 1800 symbols leaves
  780 error, against 63 in good calls, for the same channel shape.
- **The clock is free-running.** The digital modem is silent through the
  analogue modem's Ru, TRN1u and Ja (our transmit tap is at rms 8 from sample
  67000). ESS's transmit clock therefore runs on the frequency it estimated
  in Phase 2, and that estimate depends on how our Phase 2 signals line up
  with its samples.
- **It happens against D-Modem's own modem too.** With ESS against
  `half_open8` in A-law, `NET_DELAY` was swept over 16 one-sample steps.
  Delays of 1 and 4 samples gave `open8`'s first TRN1u fit 20.2-20.4 dB,
  against 36.9-38.0 dB at the other 14, with the main tap still 83-97% of
  the power. With no delay every run is identical, which is why it never
  showed there.

Since this happens with D-Modem's modem too, it isn't caused by anything we
transmit, and the receiver already copes with it. Of the 8 off-frequency calls
on the current receiver, 7 passed, and every one locked the first B1u at
57-64 DS0. The 8th (reg7) lost its upstream after ESS's third renegotiation.
Renegotiation TRN2u at 104-152 DS0 also occurs in calls without the slew, so
that problem belongs to ESS's renegotiations, not to this. It turned out to be
ours: see the next section.

### A renegotiation's TRN2u was our held frequency walking (2026-11-24)

ESS renegotiates (§9.8) one to four times a call. Each renegotiation's
TRN2u priced its CPd at 57-153 DS0, against 57-59 at startup, and the bad
ones cost the call rate (37333 → 28000-29333 upstream) and sometimes the
upstream itself. The raw channel was not the cause: the TRN2u channel fit
(`ME_V92_PF_LOG=1`) and D-Modem's `half_open8` both measure the
renegotiation's TRN2u the same as startup's (open8: 38.6 dB).

The sigma followed the magnitude of the equaliser's frozen frequency,
measured over 37 renegotiations:
- At |freq| ≤ 0.32 ppm the sigma was 57-65 DS0.
- At 0.54-1.69 ppm it was 73-153 DS0.

The frequency barely moves tau, so that alone didn't explain it. Logging the
gradient timing detector, which the held loop computes nothing with, showed
the mechanism:
- After the renegotiation's least-squares solve (v92_p3_eq_refit, §9.8.2.2.3),
  the equaliser's error started at 0.00015 LU² and rose ninefold over the
  next 13000 symbols.
- Over the same stretch the detector rose linearly, 0.0008 per 512 symbols
  at a frozen −1.54 ppm.
- ESS's real frequency against ours was about 0 ppm. Our frequency had frozen
  wrong at data start, after ESS's Phase 3 slew (previous section).
- Data mode holds the timing loop for good. NLMS and the loop on the dense
  data levels made the residual worse against slmodemd, and least-squares
  solves replace them.
- So nothing corrects the frequency, and the sampling instant walks about
  0.02 samples away from where the solve put it.
- A renegotiation measures its sigma over the 10000-14000 TRN2u symbols after
  its one solve, so it integrated that walk. Data mode's back-to-back 4000
  symbol solves keep re-fitting the taps over it.

Fix: `v92_p3_eq_track_frequency()`, switched on with the data slicer.
- **What it measures.** While held, the detector's output is regressed on
  the symbol index over each refit window. The taps are fixed there, and the
  decisions are the ones the solve trusts: TRN2u's four levels, or the data
  levels after B1u has locked.
- **The correction.** Each solve that lands corrects the frequency by the
  slope. It also moves tau by half a window's drift, because the solve fits
  the window's mean instant.
- **The gain.** It is 1 for the first correction, which removes the frozen
  error (for example −1.69 → +0.04 ppm), and 0.5 after that. A window's slope
  scatters about 0.35 ppm, and at full gain alternate windows went
  +0.6/−0.6 ppm.

ESS on D-Modem's rig, same build otherwise:

| | Calls | Renegotiations | TRN2u sigma (DS0) |
|---|---|---|---|
| Before | 8 | 13 | 57.6-153 (5 above 90) |
| After | 10 (all pass) | 15 | 57.0-60.8 |

The regression rows (SmartLink V.92 precoded in both laws, SmartLink, PCTel,
SM56 and Intel V.90, Intel V.92 offer) are unchanged, 9 of 9.

### The "90 s" ESS μ-law call: ESS misses our first CPd (2026-11-24)

One ESS μ-law call (rt2) showed CONNECT 31200 on our side only, with garbage
data, and `interop_call` reported 90.3 s to CONNECT. Its tap replays exactly (`v90_engine_replay live-rx.g711 ulaw
--sync --echo-ref --at "ATX3;AT+MS=V92;AT+PIG=0;AT+PQC=0"`; without `--at` the
replay trains V.90). There are two parts to it.

**ESS Tone A-retrains about 100 ms after our first CPd ends, twice** (rx
samples 169760 and 295360 in both the live call and the replay). This is the
"Tone A about 21.4 s into the call" behaviour above, twice in one call. ESS
sends SUVu only after it hears our SUVd (§9.6.2.1). In a good call its CPu
starts as soon as our CPd ends. In a bad one it sends Tone A instead, before
our §9.6.1.1.3 repeat could go out (100 ms + RTD after the CPd without an
acknowledgement). So ESS fails to decode the CPd, although it reliably finds
SUVd. Rates (D-Modem rig, `NET_LOOP=0.45 NET=8000:8000:ulaw`, NET_DELAY
varied):

| Digital side | Calls with this Tone A |
|---|---|
| Ours, defaults | 6 of 40 (5 of 49 in an earlier set) |
| Ours, CPd sent twice back to back (temporary hack) | 2 of 40 |
| D-Modem's `half_open8` | 0 of 48 |

The miss isn't deterministic in the line delay: the delay that gave rt2 failed
once, then passed twice. These were ruled out:
- The CPd's content. rt2's failing CPd (drn 11, 32 points, gain 27,
  unprecoded) is identical to a passing call's.
- The sigma push before it (error 0.0001), the Jp Su extension (0.500T in all
  49 calls), the TRN2d constellation, power-limit modification (off), and
  idle codewords (they come only after the Tone A).
- Downstream error rate in general. With error control off on both sides
  (`AT\N0`), ESS receives our data with 1-7 bad records a call
  (594-1042 byte errors in 10 s), and `half_open8`'s with 2-7 (157-959), so
  ESS's data receiver is about as unhappy with both.

What is left is how ESS receives a CPd, which differs: ours is one CPd of
about 1010 bits (48 data frames at d=21), sent after two SUVu; open8's is a
longer one (128 points, with prefilter and precoder sections). Sending ours
twice cuts the misses to a third, so a repeat is what ESS needs, but §9.6.1.1.2
sends a single CPd and §9.6.1.1.3 repeats only after the timeout ESS doesn't
wait for. Not fixed; the Tone A retrain recovers most calls.

**After the second miss ESS falls back to V.34, which nobody can decode, and we
CONNECT on it.** The "90 s" is `interop_call` giving up on ESS's CONNECT, not
the call's length: in TRACE time our CONNECT came 3.3 s in. On the third
attempt ESS sends a V.34 INFO1a (U_INFO 11, downstream code 4, reserved bits
01/02). Our strict check rejects it as V.90, and we carry on as plain V.34.
Phase 3 and 4 train at 37.8 dB, but B1 doesn't correlate (0.22; logged as
"receive SNR −12.7 dB") and the data is white. ESS answers OK to its ATD.
That isn't a bad gate of ours. ESS's plain V.34 fails against D-Modem's
`half_open8` too (`ATX3;AT+MS=V34`, NO CARRIER at both ends, ESS asking for a
64-state trellis and the nonlinear encoder), and against us B1 fails at every
symbol rate from 3429 down to 2800. Our V.90 fallback path skips the "did not
correlate" symbol-rate retrain (it is gated on `!g_v90_fallback_v34_logged`),
so we CONNECT anyway, but there was nothing to connect to.

The same fall to V.34 was the whole of ESS's V.90 row. That one was ours;
see row 12 of `docs/v90_phase3_4_spec_audit.md`.

### Rejected equaliser refits must not change the clock (2026-12-27)

The [libv90modem linear-receive work](https://github.com/v9x-labs/libv90modem/pull/182)
motivated checking our independent held-frequency estimator (above). Our SIP
path is byte-exact G.711, not the HT802's linear ADC, so its results are not
directly interchangeable. In §9.6/§9.8 data/renegotiation refits, the slope and
new tap solution represent the same window. We applied the slope before
testing the fit's residual and displaced the old taps' sampling instant even
when the fit was rejected.

`v92_refit_guard_test`: four seeds, 64 equally spaced linear PCM levels, 20 ms
noise burst late in a 4000-symbol refit, feed-forward-only and two-feedback-tap
variants. All eight noisy fits rejected, but old code made 831 errors across
the following 32,000 clean symbols; the matched control with frequency held
made none. Commit the timing change only with an accepted fit: zero subsequent
errors in all eight, and the eight matched clean fits still update the clock.
The patch also checks normal-equation solve success before reading coefficients.

Four full digital/analogue paired calls at 56000/48000, 32 KiB each way; eight
more at that CONNECT rate with 20 ms of upstream substituted silence at 2.3
or 5.1 seconds into data, 64 KiB each way; both laws, 16/64-state setting.
All byte-exact (1.25 MiB total), plus startup, line-fixture and B1u lock tests.
No live physical ATA test; no claims about real 48k performance yet.

A matched rebuild with the original equaliser (same remaining objects) also
passed all eight full-call gap rows, with identical simulated transfer times.
These rows guard against regression; the demonstrated improvement is the
post-burst receiver-level error count, not an observed throughput gain.

### Reject a grossly inconsistent B1u reference solve (2026-12-27)

Wired SmartLink call on vmhost CT 128 (server), CT 100 (caller), through
Asterisk on tinyprox, 64-state V.92. The initial clock-only build hit a normal
Phase 3 retrain, then negotiated 34666 upstream and did not find B1u with the
old whole-sample rounding (correlation 0.496). Combining the in-progress
main-checkout timing/capture and precoder corrections in an isolated build
preserved the fractional timing; now a B1u candidate correlated at 0.7297,
but its least-squares fit had a residual of **0.8247 LU** (the CPd-constrained
previous fit 0.0239 LU). The candidate replaced the good TRN2u taps, B1u failed
and the call fell to V.90. Correlation alone is not proof that the known
reference fit is valid. In §9.6.1, keep the prior trained taps if the residual
energy exceeds 25% of the reference energy (grossly inconsistent fit; a
conservative 6 dB bound). The existing outlier rejection still handles rare
alternate precoder class members. The failure is signalled as -2, leaving
the tap, feedback and timing state unchanged.

A separate 576-symbol, 7-tap synthetic test reaches correlation 0.7673 with
0.6533 LU residual: old code committed the bad fit, new code rejects and
preserves the previous taps. Matched clean reference (correlation 1.0,
0.0009 LU residual) still installs the new taps. This is not a physical modem
qualification by itself.

Wired retest with both guards plus the same in-progress main source delta
(SHA256 d6f5bfe2c5ab43ecf7dd98aa81de2966350c2c5d3cebae464892ec5debdf1e1b)
on isolated CT 128. Reproduced the same precoded 26-point 34666-bps upstream
profile and -0.537 sample timing; correlation 0.730 again. The gross reference
candidate was refused, old TRN2u fit/timing stayed active, and B1u decoded to
100% ones after 204 alignments. CONNECT 48000/ARQ/V92/LAPM/V42BIS, 34666 PCM
upstream. Independent SmartLink DSP and native engine over Asterisk passed
131072 bytes each direction, mutually acknowledged and independently compared
with the original deterministic data. 34.7 s payload interval (~30.7 kbit/s
verified upstream payload, ~30.3 kbit/s downstream on this symmetric test),
0 rejected upstream frames at 10/20/30 s, 60 accepted data equaliser solves,
0 refused. One retrain before CONNECT, none established during the payload.
The physical CX93001 call separately returned CONNECT 49333 on local v90d
with no INVITE to the registered SIP server; it cannot qualify this change.
No ATA configuration changed. Test-only processes stopped and account
unregistered. The offline suite (8 rows, including four 56/48 paired calls)
also passed. The in-progress checkout was read only; this branch contains
only the two independently developed guard changes.

### Wired repeat and rate sweep (2026-12-27, after the B1u guard)

Same isolated Linux build containing both guards and the in-progress main
delta, SHA256 fc859de30bace4a4ca9251446cec5481e5673bff5cffe4c63f470be9413ffac7.
CT 100 SmartLink DSP through Asterisk to CT 128; no ATA changes, PCMU,
64-state upstream. Every successful row received and mutually SHA-verified
deterministic binary payloads; the Mac independently compared both receive
files. Each outgoing call ended and the account unregistered.

| Test | Jp first attempt | Peer Phase 4 ratio first/second | V.92 downstream/upstream | Exact per direction | Upstream rejected frames |
|---|---|---|---|---|---|
| Repeat default | 547923 | 1.649/1.196 | 48000/34666 | 256 KiB | 0 over 70 s |
| No precoder | 547923 | 1.649/1.196 | fell to V.90 | no | n/a |
| First Jp 38969c | 38969c | 1.564/1.470 | 48000/34666 | 128 KiB | 0 over 30 s |
| Extra 2 whole Jd repetitions | 382005 | 3.035/1.367 | 48000/34666 | 128 KiB | 0 over 30 s |
| Extra 2 + diagnostic forced DRN 11 | 382005 | 3.035/1.367 | 48000/37333 | 256 KiB | 0 over 70 s |

All four successful calls still had one startup retrain; the SmartLink's
first downstream level-map evaluation exceeds its 1.5 ratio threshold
(see v92_quick_connect.md). Changing only the first Jp state did not remove
it. Extra two ordinary Jd repetitions on the retrained path produced a
clean B1u reference (correlation 0.9992/0.9995, 0.0156/0.0143 LU residual)
rather than the rejected mismatched reference found by the guards. The
DRN11 arm used 36 points, 25.66 DS0 design noise, 22.8–23.5 DS0 in data.
Its 256 KiB upstream took 66.92 s versus 68.455 s in the default control.
Confirmed actual peer upstream rate 37333, not only the offered CPd.
No data-mode retrains observed. 1.5 MiB exact payload aggregate.
Keep the existing default; DRN11 was forced using a test-only knob. Disabling
precoding stalled on no designable CPd, then fell back to V.90; no claim that
the no-precoder path works. Added CPd timeout telemetry (candidate LC, actual
alphabet capacity, sigma, LU, coefficients) to distinguish the next failure.
A two-law unit sweep verifies legal candidates and refusal at LC8: the three
LC/2 parity moduli reduce capacity from 36 to 33 bits; minimum even LC=10.
All eight offline regression rows passed after the diagnostic addition.

### 38.7/40 kbit/s wired boundary (2026-12-27)

Same isolated CT 128/100 SmartLink/Asterisk path, same 64-state PCMU
and two additional whole Jd repetitions with retrained Jp=38969c. The
CPd diagnostic-only patch was now included in the Linux executable
(SHA256 bf691d8de306b96f87ba06f051c1c2799384f5f5d51e9c5b63deb50f98643b6c);
startup fixture passed before the calls. This is the vendor DSP in a
software test rig, not an analogue hardware/ATA qualification.

| Forced DRN | Actual rate D/U | CPd LC | Exact each way | Sustained PCM | Upstream receive time |
|---|---|---:|---:|---|---:|
| 12 | 48000/38666 | 36 | 256 KiB | yes | 66.314 s |
| 13 | 48000/40000 → V.90 48000/31200 | 44 | 256 KiB | no | 113.178 s |

DRN12: both endpoints reported 38666 PCM upstream; TRN2u sigma 25.66 DS0,
B1u reference 0.9995 correlation and 0.0164 LU residual. Two rejected frames
in first 10 s, none additional through 70 s, 140 accepted equaliser refits.
No data retrain. Measured upstream payload 31.62 kbit/s; faster than the
37.333-kbit/s arm but still limited by full-duplex link/payload overhead.

DRN13: actual 40000 upstream accepted and B1u decoded all ones (reference
0.9992, residual 0.0151 LU), but 44-point alphabet produced 12 rejected frames
before the first rate-renegotiation request. Data refit residual 23.96 DS0,
TRN2u design 25.66 DS0; 9.8 request correctly raised the sigma floor to 34.21
DS0. Peer retrained via Tone A rather than completing renegotiation, then
failed to supply SUVu/CPu by the deadline and fell to V.90 (31200 upstream).
Both 256 KiB payloads still completed byte-exact with no DTE carrier loss,
but took 113 s instead of 66 s. This is **not** a sustained 40k qualification.
In particular, increasing the forced DRN is not a fix: the override ignores
noise-based rate choice, including a renegotiation floor. Keep default
adaptive design; do not deploy a forced rate. 38.666 kbit/s is now the highest
sustained PCM upstream measured on this test path. The next real improvement
is a better noise/constellation margin decision and peer renegotiation—not a
higher forced rate.

One MiB additional exact payload aggregate; all payloads compared independently.
Updated the local repeat harness to distinguish exact delivery from sustained
PCM and record every reported startup rate. Both test sessions completed;
no ATA/PBX changes, no production processes stopped.

### Minimal-alphabet CPd experiment and recent-error renegotiation (2026-12-27)

The 38.666k CPd was 36 points; 40k (K=60) needs at least 40 even
positive points with the three LC/2 parity intervals, but the discrete
G.711 greedy spacing stepped from 36 to 44. The actual minimum gap dropped
from about 128 to 96 DS0. The new opt-in `ME_V92_CPD_OPTIMIZE=1` searches
exactly the minimum legal LC for the forced DRN. A bounded fixed-length
path search on the codec grid minimizes a Gaussian adjacent-error proxy
with a power penalty, then rejects solutions over the existing
smaller-representative mean-square power surrogate, below the previous
minimum gap, or above the previous maximum magnitude. It retains the old
set if it cannot improve the proxy. This is not a BER prediction or a
change to the default adaptive design; the optimizer only runs with the
forced-rate experiment enabled.

Measured-profile unit regression (sigma 25.66, LU 1441.45, 8 feedback taps,
DRN13): PCMU LC44→40, decision-error proxy 0.019219→0.013448 (30% lower),
normalized mean square 0.883003, minimum gap 193→194 in CPd coordinates.
PCMA already had LC40 and remained unchanged. Both have legal product of
moduli, power/spacing bounds, deterministic repeated builds. Mac/Linux
spec-only and optimizer tests pass; both laws' default paired 56000/48000
64-state calls exchange 32 KiB in each direction exactly. Code a7885360.

Live isolated SmartLink/SIP PCMU 64-state, same two whole Jd repetitions
and Jp settings as the previous failed forced DRN13 test. Linux optimizer
build SHA256 43902eaf2563b76bff132b4af44e6515fe80e1ab3e853d6c19670d50db9a036b.
First 256 KiB test: actual 48000/40000, 40 points, B1u correlation 0.9991,
residual 0.0155 LU; 2 rejected frames in first 10 s and no further rejects
through 70 s, no in-data retrain. Both payloads exact. Upstream 70.697 s
(29.66 kbit/s), so higher negotiated speed did not establish higher net
throughput than the preceding 38.666k arm.

512 KiB repeat: same startup, two early rejected frames, then residual
crept upward from 23.3 to 25.6 DS0 by 130 s. Four *lifetime* rejected frames
triggered 9.8 even though the most recent residual (27.12) was below the
28.23 DS0 trigger threshold. SmartLink stalled after SIP retrain/fallback;
server verified 455809-byte prefix, client 517936 bytes, not full transfers.

Code d04239c4 timestamps rejected frames with receive symbol clocks and
counts four within the existing 6×4000-symbol (~3 s) residual window,
while preserving the full lifetime counter. This avoids using old isolated
errors as evidence of current line deterioration and does not disable the
residual trigger. The erasure tests confirm exact receive-clock boundary,
sparse four errors (two recent only), and clustered four (trigger); full
B1u lock test on Mac and Linux passed. The existing forced residual 9.8
paired-loop regression also completes renegotiation with no Tone A/no-E
fallback. Tested isolated Linux SHA256
df883cdc04cc6c9ab1ca5b0b96d2c829933a3792734d5273dba5b83e39d579bf.

512 KiB retest: identical rise in residual, but no premature trigger at
130 s. Actual residual criterion invoked at about 140 s (28.50 DS0, 3
recent / 7 lifetime rejects). SmartLink retransmission/retrain recovered
**V.92 48000/40000 again**, with no V.90 fallback; 524288 bytes each way
received and peer-verified, independently compared on the Mac. Upstream
179.678 s, downstream 133.077 s; both payloads exact, one in-data retrain
and one startup retrain. This is not a continuous 512 KiB 40k qualification;
clock/receiver residual drift and 9.8 peer interoperability are unresolved.
One and a half MiB complete exact payloads across these successful 40k
calls; no production or ATA configuration changes. Prefer adaptive rates
until longer wire testing is reliable.
## Independent Sippymodem PCM upstream (2026-12-26)

Peer aa3d8c515bc44e5fb0dde58a9985a887e44d16fe. The initial V.92-only
connection failures were not a trellis-64 issue. Three separate problems
were identified:

1. As analogue modem, our CPd validator rejected a compact 48 kbit/s
   constellation with 39 positive points. V.92 §6.4.2 uses signed indices
   [-LC, LC). Ordinary intervals require LC >= ceil(Mi/2); the fourth
   interval requires LC >= Mi for both convolutional parity values. The
   unconditional old LC >= Mi check was too tight. Corrected in e9819417.
2. After that correction, we sent B1u but the peer did not enter its B1u
   receiver. The actual upstream recording located the first B1u symbol at
   sample 105628 (correlation 0.999904 across four frames), so E2u was at
   105616..105627. The peer's E2u eligibility gate was still false until
   sample 105650; it had already received 22 B1u symbols. The initial
   marker was never eligible, rather than mistrained or decoded with
   incorrect trellis. One extra complete acknowledged SUVu (36 symbols
   in the 4-point TRN2u case) lets the gate open. The option preserves the
   continuous coder and the actual negotiated CPd; no manufactured E2u,
   B1u or forced CONNECT. It is confined to initial training, not §9.8
   renegotiation or §9.11 cleardown.
3. As digital modem, the peer received our SUVd and rejected every CPd as
   invalid (not CRC mismatch). Its CPd magnitude representation is signed
   int16_t; our positive values reached 60991. Using a 32767 magnitude
   bound in the design and recomputing G keeps the same physical codec
   targets with smaller coordinate values. The peer accepted CPd with 108
   positive points, maximum 31319 and gain 37 instead of 19 (4G in Q0.16).
   The received B1u decoded to known ones with correlation 1.000000.
   The independent receiver also completed a §9.8 renegotiation and
   preserved the LAPM payload.

The two peer accommodations are opt-in via `ME_V92_SIPPY_COMPAT=1`. They
do not modify default V.92 operation, declared trellis, rate ceiling,
or error-control protocol. Tests additionally verify the signed-bound
CPd retains the same point count, rate and physical levels within two
DS0 units on both laws, and reject missing ordinary/trellis equivalence
classes. Existing core/spec tests pass with default and compatibility
settings.

Four offline G.711 calls (both roles, both laws) negotiated genuine
56,000/48,000 bit/s V.92 PCM, LAPM/V.42bis, and transferred 65,536
pseudorandom bytes each direction exactly (512 KiB total). Analogue
v90modem also passed raw async 64 KiB each way on both laws. Live
localhost SIP calls in each direction passed 64 KiB each way with LAPM
and clean ATH, confirming genuine bidirectional PCM on the peer. These
are digital-path tests, not analogue-loop or physical ATA qualification.
Use `tools/v91_sippy_sip_test.py --mode v92` with the two executable
paths, caller/law options and a fresh output directory; the harness checks
the peer's explicit PCM-upstream and directional rate report before
testing the payload.

The final live matrix also covered the other law/role combinations:
PCMA v90modem caller (two calls including redial without restarting,
131,072 bytes each direction in 23.985/23.965 s) and PCMU Sippymodem
caller (131,072 each direction in 23.525 s). All five live calls negotiated
56,000/48,000 PCM, transferred an aggregate 1 MiB byte-perfect and cleared
down. The additional acknowledged SUVu occurred once on each of the two
successive analogue calls. Full default V.92 startup suite: 76 PASS lines;
opt-in core suite exit 0.

### Long-call drift: receiver clock versus peer transmit calibration (2026-12-27)

Instrumented the 10-second residual report with fractional interpolator
position, estimated ppm, tap energy/centroid/edge energy, and accepted timing
corrections. `ME_V92_HOLD_CLOCK=1` is a diagnostic control: it leaves data
refits enabled but disables their frequency corrections. Default tracking
remains unchanged. Linux isolated test executable SHA256
19dc4ba6c707807d5fc401f212eb3c0ee37e65ac3087848218f893c72b365d05,
with the same prior B1u capture/clock delta. All rows use optimized forced
DRN13 PCMU 64-state, same two whole Jd repetitions and retrained Jp=38969c;
actual peer 48000 down/40000 up, 512 KiB deterministic duplex target.

| Peer build, timing mode | Receiver tracking | Data results | Receiver measure |
|---|---|---|---|
| Ordinary slmodemd, native estimate | on | Complete after one data retrain back to V.92 40000; upload ~179.7 s | tau −0.027→−0.302 samples (10→140 s), residual 23.9→26.7 DS0, 7 rejected frames by 140 s |
| Ordinary slmodemd, native estimate | held | Failed full 512 KiB, 5 lifetime / 4 recent frames rejected by ~130 s triggered retrain; stalls | tau exactly zero, residual 23.5→25.2 DS0 (10→120 s); no rejected frames through 120 s |
| `slmodemd_map`, freeze 0 (shared-clock calibration) | on | 524288 exact both ways, no data retrain; upload 153.418 s | tau −0.999→−0.989 (10→150 s), 24.3–24.5 DS0 over latter 70 s; 4 rejected frames total at 150 s |
| Same `slmodemd_map`, native estimate (freeze unset) | on | Complete after one data retrain back to V.92 40000; upload 179.674 s | Float control exactly reproduces ordinary binary timing, residual and 9.8 trigger to displayed precision |

Found the test provenance flaw: ordinary `slmodemd` binary SHA256
0be7fdc95cf9343a52af381d7dabf23d54039e640e0f1d3b02c5d9db434bac6c
**does not contain `SLM_FREEZE_TX_TIMING`** despite the harness setting it.
`slmodemd_map` SHA256
f5914c79bc2d9c20084138ea7a0e2dfe222259ab828231ad1a23be956440a661
contains the hook described in `rig/slmodemd/README.md`. The controlled
same-binary A/B reproduces the prior ordinary peer's drift when unset,
while zero-offset calibration eliminates it for the full transfer. With
receiver tracking left on, no need to force the receiving clock. Therefore
our equaliser's moving sampling instant is not the root cause by itself;
peer transmit-resampler drift on the shared-clock software rig is causal
in this test. It corroborates the ground-truth findings of 2026-10-14
(`docs/v92_quick_connect.md`), not a new physical modem result. Freezing
transmit timing on unrelated physical clocks would be wrong. The calibrated
40k call did not demonstrate higher net payload throughput than all lower
rates (27.34 kbit/s in the upstream direction); it qualifies sustained link
and integrity. No default adaptive-rate changes or real ATA changes.

Prevent future mislabelled tests: `qc_slm_pve.sh` now checks the selected
binary and timing hook before launching calls. A requested freeze without
the hook fails; hooked default 0, explicit empty means native timing, and
ordinary binaries are identified as uncalibrated. Shell syntax and six
mocked preflights pass (ordinary, unsupported request, calibrated, floating,
invalid value, missing binary). Default 64-state PCMU 56000/48000 engine
pair also passes 32 KiB exact each way. Diagnostics and test-rig changes
only; keep receiver tracking on in production.

Calibrated peer DRN14 (41333 upstream) stretch: 44-point CPd, same hooked
peer freeze 0, 48000/41333 reached data. Timing remained near −1 sample
and residual ~25 DS0 for 180 s, but rejected frames accumulated from 3 at
10 s to 17 at 180 s, then 4 recent/21 total triggered 9.8 near the payload
deadline. Downstream complete 262144 bytes, upstream last measured exact
prefix 221076 bytes; no mutual verification and both harnesses timed out.
This is a failed throughput qualification despite the improved timing
stability. 40000 is the fastest sustained exact 512 KiB row on this rig;
41.333 requires better margin/decoder performance, not simply more DRN.

### 41.333k exact transfer, complete coset metrics and LAPM delay (2026-12-27)

Calibrated SmartLink (`slmodemd_map`, zero timing offset on shared-clock
software rig), forced DRN14, upstream 64 states and 48000 down. The 44-point
alphabet was already the minimum legal even LC, so the experimental CPd
optimizer had returned it without searching. Permit the same-count search
as well. At sigma 26.26 DS0, LU 1440, PCMU risk proxy 0.021624→0.020165,
normalized power 0.987723, minimum gap 194 CPd coordinates unchanged;
PCMA 0.021763→0.020095, normalized power 0.999847, same minimum gap.
Actual codec targets remain within the original magnitude and power bounds.
The earlier 40k/38.666k configurations and default unforced behavior are
unchanged. Commit 982d2f4f, Mac and Linux two-law DRN13/14 fixtures pass.

The streaming trellis previously kept two globally nearest points per
interval. A legal 4D branch depends on the mod-four residues of eta, not
only parity (V.92 6.4.3/6.4.4, V.34 Table 13). Optional
`ME_V92_FULL_TRELLIS=1` keeps the closest point in every residue class,
finds the best pair for each of eight 2D labels, and combines those additive
metrics by branch input and preceding state parity. This covers the legal
4D branches without a 4^4 search per predecessor. Default two-point
streaming path, B1u frame-local detector and waveform are unchanged.
Fixed-seed synthetic calibrated 41.333k class-member/AWGN test across all
three trellis widths and 50/65/80 CPd-coordinate noise units over 4000 frames
per row: 378965→378491 wrong bits aggregate; 64-state sigma50 482→386
(19.9% fewer), equal erasures. Some noisier rows are slightly worse despite
complete branch likelihood, so do not infer live throughput improvement.
Full B1u/stream lock suite with the experimental mode, default B1u/stream
suite, full-metric 64-state PCMU engine pair (56000/48000, 32 KiB each way),
CPd/spec-only tests pass. Commit 1a6eb39b. Experimental decoder remains off
by default.

Live isolated test calls (all 256 KiB duplex deterministic target, no ATA
or production config changes). Linux equal-LC build
bd570e0f68da194e16a09f53a70c9f59f15374079074a9f1c03e6a517789b26d,
full-metric build
84b72c1344ff454e9d648dd2436d493ff2338e7d19d3d0dacac992ac07afafeb

| Test | Upload s | Download s | REJ transmitted | Exact both ways / no data retrain |
|---|---:|---:|---:|---|
| Same-count optimized DRN14 | 174.697 | 68.737 | 235 | yes |
| Same alphabet, complete trellis metrics | 178.179 | 68.437 | 243 | yes |
| Same alphabet, original decoder, single-SREJ offered | 174.699 | 68.738 | 235 | yes |
| Same alphabet rules, 40 ms instead of 200 ms jitter buffer | 154.257 | 50.159 | 289 | yes |

All four are real SIP payload completions compared independently at both
ends, not merely CONNECT. This establishes sustained 41.333k nominal
upstream on the calibrated peer, but not useful 41.333k payload rate. The
same-count improvement from the previous incomplete 41.333k call is real;
full trellis metrics did not improve physical-layer or application
throughput here. SmartLink did not negotiate single-SREJ (no SREJ messages,
identical REJ/payload timings). LAPM stats on the 200 ms bearer show k=15
and N401=128 in both directions, mean ACK RTT ~480 ms. Reducing the isolated
server's jitter buffer to 40 ms lowers it to ~334 ms and improves verified
upstream 12.00→13.60 kbit/s and downstream 30.51→41.81 kbit/s. This is a
local wired bearer experiment: do not set 40 ms blindly on a WAN/ATA path.
Higher REJ count and different handshake CPd scaling show that a smaller
buffer is not itself a symbol-error correction.

Attempting `AT+EFRAM=128,64` on our answering DTE at 40 ms returned OK,
but the V.42 initiator offered the default 128/128 and the actual negotiated
value remained 128/128 with k=15/15. This is consistent with V.42 9.2.3's
responder restriction (between initiator offer and default inclusive), not
proof that 64-octet frames are unsuitable. Exact 256 KiB both ways, upload
154.258 s and download 50.157 s, 289 REJs, no data retrain: effectively the
same as the 40 ms control. A shorter frame size must be negotiated from the
initiator, not forced against the agreed values. Keep the default adaptive
rate, two-candidate decoder and normal LAPM options for deployment.
Five complete 41.333k calls (2.5 MiB exact aggregate); still more net
throughput at calibrated 40k. Next work should reduce the upstream decoded
error rate or qualify a peer that actually negotiates smaller frames/SREJ.

### Native transmitted-bit evidence at 41.333k (27 December)

The calibrated SmartLink diagnostic binary (same shared-clock test, not
a physical phone modem) now optionally captures the actual GPA-scrambled
input to its native V92Transmitter::process, before the DSP processes it.
This is **not** the random file payload, LAPM output reconstructed from the
receiver, or a decision-directed reference. The offline comparator
`tools/soak/v92_source_compare.py` undoes GPA (V.92 §6.3, delays 5/23) and
uses unique 64-bit non-idle anchors across the capture. It declines to
grade a single BER if offsets disagree or there are insufficient anchors.
The three included Python tests check scrambler inversion, alignment,
error counts, slip detection and repetitive input rejection.

Two instrumented 64 KiB/dir calls at PCMU 48000/41333 with the 40 ms jitter
buffer were exact both ways, without a data retrain. The explicit source
capture was independently aligned at 87 unique anchors, every offset
1736 bits (28 mapping frames). 1,716,842 compared source bits contained
23,152 wrong decoded bits (1.349%); within the first-to-last anchor span,
10,365/1,457,536 (0.711%). The full-span count includes the initial
unanchored startup interval; the anchor-bracketed count is the more
conservative steady-data measure. 1,070 of 27,691 mapping frames had
wrong source bits. The independent HDLC checker found 1,367 CRC-valid
complete transmitted frames, **zero invalid frames or aborts**. The
received stream contained 1,181 CRC-valid frames, 462 invalid segments
and 208 aborted segments (a corrupted flag may split one frame into
multiple segments). This locates the remaining loss before LAPM,
not in the peer's source framing. Receiver-side decoding, channel
distortion and their interaction remain to be separated.
Upload 35.977 s / download 12.660 s, 64 KiB each direction.

A controlled baseband depth sweep (same fixed random generator, 41.333k
alphabet, all trellis widths, both branch-metric modes) changes only the
traceback lookahead. For the original two-nearest decoder at 64 states,
sigma 50, 4/8/12/16 frames yield 482/319/356/356 wrong bits.
For 64-state sigma 65 the corresponding counts are
39569/36821/35424/35420. At sigma 80 a longer traceback makes little
difference. Aggregate wrong-bit counts across the nine noise/width cases
are 378965/373143/371294/370248; each arm has slightly different ending
flush length. This is neither a guaranteed live gain nor a reason to
increase the default automatically. The header permits an explicit
**whole-build** compile-time `V92_UPSTREAM_TRELLIS_DELAY_FRAMES`
override (1–16, default 4); all translation units must use the same value
because the survivor history changes size. Erasure tests now derive their
input length from that configured latency so they test clock preservation
for nondefault builds too.

The first 8-frame live experiment exposed a secondary implementation
constraint: the 64-row equaliser-aiding history is sufficient for 48-symbol
traceback plus a mapping frame and a four-symbol batch, but not for
96-symbol traceback. The 8-frame call still passed 64 KiB in each
direction; upload slowed 35.977→60.441 s and anchor-bracketed error rate
rose 0.711→1.733% (43,011/2,481,664, 79 unique anchors). The log shows
only one equaliser solve during data, versus 60 solves by 30 seconds
in the 4-frame control. The aided-row API rejects every too-old index
rather than corrupting the equaliser history, but its refit then never
completes. Size the ring from the chosen traceback + 12 intervals + four
batch slots: 64 rows at the unchanged default, 112 at 8 frames. The test
now explicitly checks the oldest needed row (traceback + 11 + 3) fits.

The corrected 8-frame isolated modem re-established 60 refits by 30 s,
and the fresh 64 KiB duplex capture gave 74 unique anchors (all offset
1736). In the bracketed region, 4,959/1,040,448 wrong bits, **0.477%**,
down from 0.711% (32.98% relative). Both directions remained byte-exact
without data retraining:

| Lookahead / aided ring | Upload time | Upload goodput | Download time | REJ sent | Bracketed BER |
|---|---:|---:|---:|---:|---:|
| 4 frames / 64 rows | 35.977 s | 14.57 kbit/s | 12.660 s | 65 | 0.711% |
| 8 frames / original 64 rows (broken refits) | 60.441 s | 8.67 kbit/s | 14.040 s | 118 | 1.733% |
| 8 frames / corrected 112 rows | 29.720 s | 17.64 kbit/s | 12.639 s | 46 | 0.477% |

Builds (SHA-256): 4-frame baseline
`84b72c1344ff454e9d648dd2436d493ff2338e7d19d3d0dacac992ac07afafeb`;
8-frame without ring expansion
`8a53915b7e924a71bf7a9b881355bfe992b09a2098e224d74a58e9f47bb2fbf3`;
8-frame corrected
`a66af901e50e937777ce2a1ba74f7d2b9534a94a9dc937a5b1188dce3652c881`.
All use the same isolated combined source snapshot and instrumented caller
`60a50cdde31678f8c59bfdc8704e7d9ee6c1887c515d69cb682eebbcba41f130`.
No production setting, cable, or ATA changed. Default depth is still 4:
one 64 KiB corrected-depth call is encouraging, not long-call qualification.
Full B1u/stream suite passed at 4, 8, 12 and 16 frames with the adjusted
erasure latency assertions; default startup suite also passed. Next,
repeat 256 KiB/512 KiB at 8 frames with matched 4-frame controls, then
compare real equalised symbol observations to ideal native-symbol decoding.

## USRobotics Courier 3453 (V.92), emulated (2026-12-27)

The 3453C and 3453B/C firmware, run by courieremulib and called over 86Box's
line, lost its first upstream attempt on every call: B1u was never found, the
retrain went unprecoded, and by then a calling Courier had given up V.42
detection (`CONNECT .../V92/NONE`). Its precoder is exact: x(n) minus the
6.4.2 feedback sum is a CPd point to the unit, with z2 = (32767, 0, 0, 0).
Three faults were ours.

- **B1u is not always the reference.** The 3453 does not start B1u from a zero
  scrambler (8.7.1), so its B1u decodes as ones and matches the CPd's 576
  symbols nowhere (correlation 0.13). `me_v92_data_slicer_locked()` had by then
  rounded the timing to whole samples for the reference solve (0.118 samples
  here), and left it so. That alone kept B1u from locking. The capture now
  takes its windows at whole samples while the live output keeps its timing;
  the timing changes only when the solve succeeds, and otherwise the
  captured live outputs are searched. `V92_TEST_UPSTREAM_QUIRKS=4` reproduces
  the peer; tests/fast.list has it.
- **9.8 threw the feedback away.** After a precoded CPd,
  `v92_p3_eq_restore_feedback()` zeroed taps that the feed-forward ones
  still assume: TRN2u read 450 DS0 against 41 at startup, no CPd could be
  built and the peer retrained. The taps `v92_p3_eq_drop_feedback()` removes are
  now put back.
- **Ed straight after a repeated CPd'.** 9.6.1.1.4 allows it, but the 3453 then
  stays in SUVu' and never sends B1u. One SUVd' goes out first.

The residuals behind the 9.8 trigger are also cleared by a retrain; they had
asked for a second renegotiation as soon as the retrained upstream locked.

After the changes 24 of 24 calls at default settings (both boards, both
directions, six start phases, 60,000 bytes each way) connect with LAPM/V.42bis,
34666-38666 up, and eight forced renegotiations complete. That was before the merge
with main; the merged build's calls from other peers are in the next section. No
hardware V.92 modem, and no real 3453, has been called with it.

**Precoded CPd without a B1u reference (fixed).** With `ME_V92_PRECODER=2` the
quirk-4 pair used to miss B1u and retrain once. The CPd carries the p1 last pushed,
which can be older than the TRN2u re-solve, while the data slicer took that solve's
feed-forward taps: 2.4% of the previous symbol was left in B1u, 78 DS0 rms against 2.
The B1u reference solve normally hides this, but it cannot find a B1u that starts with a
non-zero scrambler. `v92_p3_eq_solve_for_feedback()` now solves the feed-forward taps for
the p1 that was sent. Two rows in `tests/fast.list` cover it.

**Limit of the forced setting (left as it is).** With `ME_V92_PRECODER=2` a forced 9.8
renegotiation of the mu-law pair still ends in a retrain, and A-law reads 22-26 DS0
against a design of 7-8. On this clean line the renegotiation's p1 (about -0.025) buys
nothing (2.55 DS0 with or without feedback), but moves the levels off the codec grid. The
error grows with the level, 13, 27 and 54 rms, up to 128, half a codec step: rounding,
not a tap error. The default setting sends no p1 below a 10% gain, and does not do this.

## Live V.92 calls on c94a9e33 (2026-12-27)

The deployed binary (md5 `2b230bb0…`) as a separate V.92 answerer on vmhost CT 117:
u-law SIP, `ME_MODE=v92`, `AT+PIG=0`, `ME_JB_MS=40`. v90ras offers V.90 only, so its
dial-ins do not reach this code. Two calls per peer, the four peers at the same time.
No late TX packet, and every line sent arrived exactly once in both directions.

| Caller | Upstream | Downstream | Lines each way | Result |
|---|---|---|---|---|
| slmodemd | PCM 36000 | 56000 | 14,100-14,350 | 2 of 2 on V.92, B1u at the first attempt |
| ESS (D-Modem) | PCM 37333 | 52000 | 120 | 2 of 2 on V.92, B1u at the first attempt |
| HSF (D-Modem) | V.34 24000 | V.34 26400 | 120 | 0 of 2 on V.92, one retrain to V.34 |
| Intel (D-Modem) | V.34 31200 | V.34 31200 | 120 | 0 of 2 on V.92, one retrain to V.34 |

- **slmodemd** (`slmodemd_map`, echo canceller bypassed, `SLM_FREEZE_TX_TIMING=0`, so a
  calibrated clock): the reference solve found B1u at correlation 0.998. 23.8-24.6 DS0
  from the levels for 70 s against a design of 24.0, no frame rejected, no
  renegotiation or retrain.
- **ESS** opened four 9.8 renegotiations per call, as it does on V.90. All eight
  completed, 34666-37333 up and 46666 rising to 50666 down, with no retrain.
- **HSF**: no CPd can be designed from its TRN2u (870 DS0 of error on an LU of 2684, 33
  bits against the minimum 36), so 9.6.1.1.2 retrains. This is its known failure at
  our default -6 dBm0 (docs/dmodem_interop.md, "V.92 Phase 3 against the HSF"); -12 dBm0
  was not tried here.
- **Intel**: takes our CPd (34666), then sends Tone A instead of B1u. It never sends a CPu
  (docs/dmodem_interop.md, "Intel V.92"). The offline matrix row then lands on V.90; these
  calls landed on V.34 because we repeated CPd too early (fixed, next section).

**Not a regression.** dfa50dd1, the previous deployed build, called by the HSF and the
Intel twice each on the same setup, fails at the same steps and connects at the same rates.
slmodemd and ESS were not called on it.

**Not covered.** No caller starts B1u from a non-zero scrambler, so the search without a
reference is still tested only by `V92_TEST_UPSTREAM_QUIRKS=4`.

## CPd repeated before its acknowledgement could arrive (2026-12-27)

9.6.1.1.3 repeats CPd only if no acknowledgement has come 100 ms **plus a round-trip
delay** after its end. We passed `v34_get_round_trip_delay_samples()`, which only the
short Phase 2 sets, so after a full Phase 2 the round trip was always 0. We now pass
RTDEd (`v34_get_v90_rtded_samples()`, V.90 9.2.1.1.4) and use the old value only when
there is no RTDEd. The same value times 9.11's cleardown.

The Intel acknowledges the first CPd. If more reach it, it usually retrains about 0.2 s
after its SUVu' and asks for plain V.34. With one CPd it waits, we retrain with the PCM
upstream withdrawn, and it picks V.90. It never sends a CPu, so V.90 is its best result.

| Test | Round trip 0 | RTDEd |
|---|---|---|
| Intel offline, `NET_DELAY` 0-40, 14 calls | 8 V.90, 5 V.34, 1 no connection | 14 V.90, 52000-56000 down |
| CPds before the acknowledgement in those calls | 1-5 | 1 in all 14 |
| Our engine pair, 40-120 ms each way, both laws | repeats in all 6 | repeats in none |

`intel_v92_ulaw` missed this because it runs without `NET_DELAY`; `intel_v92_delay_ulaw`
adds 20. Two engine-pair rows in `tests/fast.list` (60 and 120 ms each way) check that no
repeat starts. A new log line marks the first repeat and prints the round trip used. All
19 V.90/V.92 matrix rows pass on the fixed build.

Live, u-law SIP to a separate V.92 server on CT 117, all lines exact, no late TX packet:

| Caller | Result | CPds before the acknowledgement |
|---|---|---|
| Intel | 3 of 3 V.90, 31200 up, 56000 down (was V.34 31200) | 1 (one earlier call sent 5) |
| ESS | 2 of 2 V.92, 37333 up, 52000 down | 1 |
| slmodemd | 2 of 2 V.92, 36000 up, 56000 down | 11 |
| HSF | 0 of 2 V.92, V.34 as before (no CPd designable) | none sent |

slmodemd's 11 are correct: its SUVu carried no acknowledgement for 0.6 s, and saved runs
from 2026-11-24 show 10-15. Our first repeat came 100 ms + 1423 symbols (178 ms) after
the CPd.

**Round trips over about 370 ms (fixed 28 December 2026).** `V34_TX_STAGE_FIRST_B_SILENCE`
waited 400 ms for the second Tone A reversal, where V.90 9.2.1.2.3 allows 2000 ms. From 180 ms
each way the cap expired first: the L1/L2 receiver was armed on Tone A, the rest of Phase 2 ran a
step early, RTDEd stayed 0 and CPd repeated early. Now, when both INFO0 carry the V.92
capability bit, a first Phase 2 keeps waiting while Tone A is still steady (the peer holds it until
it hears our reversal). Tone A gone means a missed reversal, and the 400 ms recovery runs as before
(`ME_V90_TEST_MISS_REVERSAL_2` tests it). A 9.5 retrain keeps the cap: SmartLink sends no second
reversal there and drops the link about 1.25 s in if our Tone B is late.

Vendor modems through D-Modem's netsim (CT 128), 180-300 ms each way, both directions exact:

| Calls | Before | After |
|---|---|---|
| V.92, six vendors, wait applied to every call | 43 of 57 | 52 of 57 |
| of which Intel | 8 of 17 | 14 of 17 |
| V.92, five vendors, the version committed | 24 of 25 | 23 of 25 |
| V.90 SmartLink, wait applied | 24 of 27 (4 at V.90) | 16 of 22 (none) |
| V.90 HSF, wait applied | 32 of 33 | 28 of 33 |

The last two rows are why the wait needs V.92 at both ends; why those two do worse is not known.
V.90-only calls keep the 400 ms cap; what it left broken on them is the next heading. On the engine
pair V.92 connects at 600 ms each way and fails at 700.
The runs are not repeatable call for call: single calls fail in both builds at any delay.

The V.92 deadlines that log "+5 x 0 ms round trip" read the same unset estimate. They were
left alone too: they start at 1 s and 5 s, and adding 5 x 178 ms would only make the Intel's
fallback to V.90 about 0.9 s slower.

**V.90 over the same round trips (fixed 28 December 2026).** V.90-only calls still leave RTDEd at 0
above about 370 ms, and two later waits read that as "no delay":

- 9.2.1.2.6 gives INFO1a 700 ms *plus a round trip*. It got 700 ms, so from 300 ms each way INFO1d
  went out again while INFO1a was arriving. Tone A still steady at the 400 ms cap now marks a
  long line, and the wait then allows 1000 ms for the round trip.
- 9.3.2.4 retrains the analogue modem 1500 ms after it starts Ja, and our default 250 ms wait before
  Sd was not cut to fit. The end of INFO1d to the end of INFO1a, less INFO1a's 72 bits, bounds
  the round trip (36 ms over the true value on the engine pair). It only shortens the
  wait; the hold for slmodemd still needs a measured RTDEd.

Engine pair, V.90, both laws, each way: 320-420 ms took 1-4 retrains (25-45 s to CONNECT, one
call of eight lost) and now connects without one (21.5-24.2 s). 180-300 ms connects 0.24 s sooner,
because the wait is now cut there too (the Courier's 950 ms arrival limit,
`docs/v90_hardware_interop.md`). Calls up to 160 ms are identical. 440 ms and above still fails: our
analogue role's 1260-bit Ja is 580 ms old when it parses, and with 880 ms of round trip and Sd's 48 ms that is
past 1500 ms with no wait at all.

Emulated 403 Courier (`tools/probe_x2_host_courier.py --modulation v90 --path-delay-ms N`), one call
each: 200 and 260 ms each way connect at 52000/31200 on both builds with exact data and no
retrain. The old build's Sd arrived about 1150 ms after Ja began at 200 ms, so the 950 ms limit did
not bite on this path. At 300, 340 and 400 ms both builds end in V.34 at 2400: after the 400 ms cap
our receiver takes the rest of Phase 2 a step early, and the Courier's INFO1a then asks for V.34 at
2400 baud, projected rate 1.

**V.90-only calls above about 290 ms each way (fixed 28 December 2026).** The cap is now lifted for them
too, but only on lines that long. RTDEd is not known at that point; how long our Tone B ran before the
first Tone A reversal is, and it follows the line (Courier: 360, 560, 720, 760, 840, 960 ms at 100, 200,
280, 300, 340, 400 ms each way). From 733 ms the wait runs to 9.2.1.2.3's 2000 ms while Tone A is steady.
A 9.5 retrain waits only where the first Phase 2 measured RTDEd of 5500 samples (688 ms) or more, and
then for that round trip plus 240 ms, since SmartLink sends no second reversal there. A reversal in
under half the known round trip is dropped (a retrain opened from both ends left one).

| Emulated Courier, each way | Before | After |
|---|---|---|
| 100-280 ms | V.90 52000/31200, exact | the same |
| 300 ms | V.34 2400 | V.90 52000/31200; text arrives, stray characters at later renegotiations |
| 320-600 ms | V.34 2400 (320, 340, 370, 400 tried) | V.34 31200, connected after 40-61 s |
| 370 ms | V.34 2400 after 18 s | V.34 2400 after 56 s: both ends open the retrain at once |

365 ms cannot be tried: the emulator stops there on both builds (C51 overlay block not acknowledged).
One call each; "after" is 320, 340, 350, 360, 375, 380, 400, 450, 500 and 600 ms, the last few of those on
the build before the early-reversal check. V.90 is out of reach from 320 ms because Sd cannot arrive
inside the Courier's fixed limit; it retrains and picks V.34. Applying the wait to every V.90 call also
put stray characters ahead of the text at 200 ms, one more reason to leave shorter lines alone. The
engine pair is unchanged up to 420 ms, and still fails from 440 ms. 290 ms is still V.34 2400 (one call).

**Vendor modems on both changes (28 December 2026).** D-Modem vendor code, V.90-only calls, 34442806
against 9877dba9, one call per delay and build, media clock:

| Each way | SmartLink before | SmartLink after | HSF before | HSF after |
|---|---|---|---|---|
| 10-136 ms | V.90 11/11 | V.90 11/11 | V.90 10/10 | V.90 10/10 |
| 150-178 ms | V.34 3/3 | V.34 3/3 | V.90 3/3 | V.90 3/3 |
| 181-249 ms | V.90 4, V.34 18, failed 2 | V.34 20, failed 4 | V.90 5/5 | V.90 5/5 |
| 250-309 ms | V.34 8, failed 11 | V.34 10, failed 9 | V.90 2, V.34 2 | V.90 2, V.34 2 |
| 318-416 ms | failed 8/8 | failed 8/8 | V.34 1, failed 7 | V.90 3 (332-360 ms), V.34 1, failed 4 |

HSF ran at `ME_V90_MAX_TX_DBM0_CODE=23`; at our default power it takes V.34 at any delay, as before.

SmartLink's lost V.90 calls (192-206 ms) are the shorter wait before Sd: Sd reaches it while it still adapts
its echo canceller, and it retrains 0.4 s into DIL. **Do not give the 250 ms back there.** Tried: cutting
the unmeasured-line wait only to 9.3.2.4's 1500 ms. SmartLink got V.90 on 2 of 18 calls at 181-249 ms (the
rest V.34 21600 or failed, now later, in Phase 4), but the emulated Courier fell from V.90 52000 to
V.34 at 180 (31200), 270 (7200) and 280 ms (2400). With the wait cut to its 950 ms limit it connects at 52000 at
180, 190, 210, 260, 270, 280 and 300 ms.
