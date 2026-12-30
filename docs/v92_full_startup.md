# V.92 full startup: digital and analogue modems

Reference: `ITU Docs/T-REC-V.92-200011-I!!PDF-E.pdf`, clauses 3, 6,
8.5–8.8 and 9.3–9.6, Tables 15–18, 20, 23, 27, 30 and 31. The local
Amendment 1, Amendment 2 and Corrigendum 1 were checked too. Amendment 1
retains Table 18's 276-symbol MD unit. This implements the full-training
procedure; Quick Connect's short Phase 1 for the answering digital modem is
in `docs/v92_quick_connect.md`.

## Endpoint interfaces

The digital modem is the existing `v90_state_t` with V.92 Phase 3, V.92
mode and native CPu reception enabled. `v90_phase3_tx_codewords()` produces
the actual G.711 DS0 without a decode/re-encode step. Its receivers consume
the network ADC's codewords. The analogue modem is `v92a_t`, declared in
`v92_analogue_phase3.h`; it owns `v92a4_t` for final training.

Use `v92a_audio_t` (`v92_analogue_audio.h`) for the analogue audio interface:
**16 kHz signed 16-bit linear PCM in both directions**, two samples per
8,000-baud symbol. V.92 6.2 specifies the symbol clock, not an 8 kHz sound
card interface. The PCM calibration is four core linear units per audio
sample unit, providing about **12 dB of amplitude headroom** above the
G.711 reconstruction levels. This calibration belongs to the analogue
interface; it is not gain applied to digital codewords.

The internal `v92a_t` protocol core still accepts calibrated, symbol-clock
8 kHz linear PCM and produces a 16 kHz timeline, which represents
9.5.2.1.7's 24.5T interval exactly. The default audio output uses that same
16 kHz timeline, with calibrated amplitude and sixteen half-symbol ticks
(eight symbols) of transmit lookahead. Its streaming windowed-sinc reader
supports fractional clock adjustments; at a synchronous clock its positions
fall on the original sample lattice. This filter is an implementation
choice, not a pulse shape prescribed by V.92.

The experimental analogue receiver acquires Sd and feeds a T/2 equalizer.
Its adaptive clock/equalizer path is not yet validated through complete audio
startup. The legacy `rx_phase` argument is accepted in 0–1 but acquisition
determines the phase itself. Clipping is counted by `v92a_audio_clipped()`.
`v92a_audio_init_rate()` retains explicit alternate-rate experiments; the
default interface and startup matrix use 16 kHz.

In the audio harness, the network DAC decodes each downstream G.711
codeword once and reconstructs it directly at 16 kHz with eight symbols of delay.
The network ADC samples upstream audio at 8 kHz and quantizes once to
G.711. The combined sixteen-symbol delay is supplied as the round-trip
delay. No G.711 codec operation occurs inside `v92a_audio_t`. The digital
transmitter still emits original DS0 codewords directly.

Phase 2 uses two independent SpanDSP instances with opposite roles.
`v34_set_v92_info0_capabilities()` selects the role-specific INFO0 bits;
`v34_set_v92_pcm_upstream_capability()` enables digital advertisement or
analogue selection of PCM upstream. The analogue side selects Table 18 only
after receiving the digital capability in INFO1d bit 70. Its reserved bits
40–49 are ones. Without mutual capability or local PCM support it retains
the V.90 upstream selection. Table 18's baseline filter capacities are
supported by the CPd codec and waveform core: 192 total coefficients,
128 per section.

At the end of INFO1a, supply its selected U_INFO, codec law, MD duration,
measured round-trip delay, upstream amplitude and local DIL descriptor to
`v92a_init()`. Continue calling `v92a_tx()` / `v92a_rx()` through Phases 3
and 4. `v92a_phase4()` exposes final-training state and the received CPd.
`V92A4_DATA` means local B1u was sent; `v92a4_downstream_ready()` separately
means all 48 received B1d frames passed validation. The current endpoint
can send application payload through `v92a4_set_data_source()` after B1u;
`v92a4_get_data_bits()` retrieves downstream payload. The audio endpoint's
`v92a_audio_core()` accessor exposes the controller for this configuration
and status. Do not drive the core's audio calls separately when using the
16 kHz front end.

## Startup behavior and fixes

- Full Phase 2 survives a unilateral short-start request: 9.4 requires both
  requests. INFO0a and INFO0d reverse the capability/request bit positions.
- Table 18 MD is measured in 276 samples, not 280. Ru2 acquisition waits out
  the advertised MD interval before starting its timeout.
- TRN1u uses absolute GPA-scrambled signs (8.5.7). Ja and CPt introduce
  differential signs, seeded by the final TRN1u sign.
- Ja acceptance requires an actual CRC-valid Table 20 frame. Diagnostic CRC
  repair cannot publish a native startup event. A negative ranking score
  cannot reject an otherwise valid zero-DIL descriptor.
- The analogue controller transmits Ru/Ru-bar, TRN1u and Ja, receives
  Sd/Sd-bar and Jd/Jp/Jp-prime, performs the four Su segments, receives DIL
  or SCR, and transmits CPt/E1u. Su polarity transitions preserve waveform
  phase. The digital detector cannot mistake the three-slot polarity alias
  for a reversal; it verifies the middle returned Su separately.
- With zero DIL, actual upstream TRN1u acquisition starts Ri. Waiting for CPt
  first deadlocks 9.5.1.1.13 against 9.5.2.1.10. With nonzero DIL, Ri-bar
  waits for E1u after a whole CRC-valid CPt, not another CPt frame.
- The analogue Phase 4 controller receives mapped SUVd/CPd through the shared
  downstream demapper and transmits TRN2u, SUVu, CPu, E2u and B1u. CPd must
  select an offered upstream rate and a supported waveform profile.
- The zero-DIL constellation excludes Ucode 0: positive and negative mu-law
  zero become indistinguishable after D/A, destroying the encoded sign.
- Digital CPd constellation points precede gain G (6.4.2). The offer uses
  inverse-scaled G.711 levels so applying G lands on distinct network ADC
  levels; the former offer attenuated low points into the same quantizer
  cell. Points exceeding Table 30's 16-bit range are excluded and the rate
  is bounded by the resulting modulus product.
- CPd/CPu retries are driven by a complete unacknowledged peer message after
  100 ms plus the configured round-trip delay (9.6.1.1.3 / 9.6.2.1.3).
  Acknowledged control-frame boundaries arm Ed detection; zero fields inside
  another CPd cannot masquerade as Ed. B1 resets the respective mapper,
  scrambler, trellis and filter memories.

## Verification

`make v92_startup_test && ./v92_startup_test` runs:

- Real Phase 2 waveform exchanges for both laws, including Table 18 PCM
  selection and independent capability / short-request fallback cases.
- Coupled Phases 3–4 through **both B1 directions**, on PCMU and PCMA with
  zero DIL and a measured DIL constellation. Events come from received
  waveforms, never injected from the other endpoint's intended state.
- Each startup/erasure case runs both at the original core seam and through
  reconstructed 16 kHz analogue audio, and grades at least **1,024 varied
  upstream payload bytes** against the source, with zero rejected frames
  and zero byte errors. Startup is no longer the only success condition.
- Audio checks bound reconstruction peaks for every possible int16 input
  history, verify 3 kHz waveform reconstruction, recover all 256 codeword
  levels for both G.711 laws at the DAC sampling lattice, and check arbitrary
  TX/RX callback boundaries. The full audio pairs assert zero clipping.
- Recovery when the network erases the first entire CPd, on both laws.
- Su phase/polarity ambiguity and silence rejection, linear amplitude and
  chunk continuity, an independent GPA/sign oracle, MD gating, and the
  baseline filter-capacity codec/waveform round trip.

Phase 2 and Phases 3–4 are joined in the harness by the decoded INFO1a
selection; this is not yet a single V.8-through-DTE session implementation.
The target is included in `make test`.

## Remaining limits

This is an ideal, calibrated bearer implementation. Nonzero analogue MD
waveforms and nonzero Jp fractional corrections fail explicitly. The
analogue front end now has finite windowed-sinc reconstruction, but still
needs continuous timing recovery and equalization for a physical two-wire
line. The tests use the known sampling instant; they do not establish
operation at an unknown fractional phase or with independent audio clocks.
The native initial Ja receiver now retains a rolling 6,144-symbol window:
9.5.1.1.3's 2040T arms acquisition rather than fixing the analogue peer's
Ja onset. Exact Table 20 decoding continues after the original training
history leaves the window; the equalizing fallback still requires that
original history. The call owner must supply 9.5.1.2.1's deadline from the
end of INFO1a plus measured round-trip delay; this receiver does not implement
that retrain procedure.

The live digital engine uses the receiver fixes. The new analogue controller
is linked into the server but is not yet wired into the SIP analogue role;
that role retains its existing V.90 behavior. V.8 integration, automatic
retrain/restart, DTE delivery and hardware interoperability remain to be
completed. The controller reports the 9.6.2.2.1 B1d timeout to its call owner
rather than pretending to complete or silently falling back.

Passing these tests establishes startup on the modeled bearer, not
interoperability with an external V.92 modem.

## 2026-09-08 acquisition regression checks

`./v92_startup_test --ja-only` sends 12,000T of analogue TRN1u through the
network ADC, followed by a CRC-damaged Table 20 descriptor and valid repeats.
Both G.711 laws must reject training and the damaged frame, accept the next
exact descriptor, and report its absolute sample index after multiple buffer
rolls. `--core-only` runs the six coupled core startup cases (both laws,
zero/measured DIL and first-CPd erasure), including payload grading.

The full startup suite fails in the PCMU zero-DIL audio case at the
analogue Phase-4 DATA assertion, both at the former 48 kHz rate and at the
current 16 kHz baseline. The earlier 48 kHz failure also reproduced with
the unchanged Ja receiver and after rebuilding the local objects. Therefore
the earlier audio-suite pass claims above are historical, not validation of
the current checkout. The current adaptive audio implementation needs further
work before its startup or independent-clock behavior can be claimed.

## Amendment audit

See [the amendment audit](v92_spec_amendment_audit.md) for item-by-item
coverage of both amendments and the corrigendum. The current fixes add
Amd.1's differential SCR, correct control-message CRC coverage in both
modem directions, and apply Table 31's reserved-bit receive rule. Run
`./v92_startup_test --spec-only` for independent wire checks; ordinary
encoder/decoder round trips did not expose these mismatches.

## 16 kHz baseline

`V92_AUDIO_RATE` is 16000 and `V92_AUDIO_PER_SYMBOL` is 2. The test network
DAC generates two samples directly per DS0 codeword; it does not generate
48 kHz audio and decimate it. All six default audio startup cases use this
baseline. The digital DS0 and its ADC sampling clock remain 8 kHz.

`./v92_startup_test --audio-checks` passes the 16 kHz reconstruction,
headroom, both G.711 ladders and arbitrary TX callback checks.
`./v92_startup_test --audio-case 16000` still fails at the analogue Phase-4
DATA assertion. The sample-rate change does not resolve that receiver gap.

## 2026-09-09: the Phase-4 stall was a repeated CPt resetting the transmitter

The preceding audio-failure attribution is superseded by this investigation.
The PCMU zero-DIL audio case receives two valid CPt sequences. The second
arrives after TRN2d begins. `v90_set_phase4_cp()` unconditionally called
`v90_configure_phase4_mapper()` for native V.92 CPt, resetting the scrambler,
differential/shaping memories and partial mapping frame in the running stream.
The V.90 branch already treated identical repeats idempotently.

The relevant specification is V.92 (11/2000) 9.5.2.1.10-.11 (printed
pages 48-49): the analogue modem finishes its current CPt after detecting
barred Ri. A repeat in flight is therefore normal. V.92 8.8.6 inherits
V.90 (09/1998) 8.6.5 (printed page 28), which initializes the mapper
memories before TRN2d, not again on each received CPt. The local amendments
and corrigendum do not replace these clauses.

Before the fix, the downstream receiver recovered 541 consecutive TRN2d
ones and then lost the sequence. Digital SUVd repeated with ack=0 forever.
Comparing the transmitter's TXRAW stream with the receiver's EQRAW/P4CW
stream, using their measured 3391-symbol index offset, found **zero sliced
codeword differences from the first TRN2d symbol through the end of the
20-second run**. Equalized levels were within three linear units. The low
approximately +/-64 levels were the requested zero-DIL constellation, not
equalizer collapse; the CMA dispersion metric near 1 is meaningless on
that multilevel signal. Accurate symbol reception could not undo the
transmitter's unannounced reset.

Native V.92 now accepts an identical repeated CPt without reconfiguring the
mapper and rejects changed or acknowledged CPt. All six core startup cases
explicitly inject a repeat 271 symbols into TRN2d, within a mapping frame,
and still validate both B1 directions and at least 1024 upstream payload
bytes without errors. They also check rejection of changed/acknowledged CPt.
The spec-only, audio reconstruction, full V.PCM loopback and V.92 procedure
evaluation suites pass.

The 16 kHz audio case now completes SUVd/CPd, both acknowledgements, Ed,
and validated B1d; both transmitters reach DATA. It subsequently fails
`sink.b1.locked`: digital upstream B1u acquisition remains unresolved,
with zero payload bytes delivered. The new failure summary reports
`analogue_p4=6 downstream_b1=1 digital_tx=21 cpt=2 cpu=1 upstream_b1=0 payload=0`.
This fixes the original control-exchange failure, not complete audio startup
or foreign-modem interoperability. Temporary symbol/callback diagnostics
used for the comparison were removed; existing `V92_AUDIO_TRACE` TX tracing
and EQRAW tracing can reproduce the waveform comparison.

## 2026-09-09: upstream B1u acquisition uses the data-mode trellis

The B1u failure exposed above is fixed. At the correct 576-symbol window,
the PCMU audio case had correlation 0.999999628, gain 1.000006013 and offset
0.013725371 against the generated B1u reference. Five network-ADC outputs
differed from that reference by one G.711 level. The scalar acquisition
branch used the hard-decision waveform decoder, which rejected frame 41
after sample 496 arrived as -16 instead of -8. A high correlation does not
guarantee that every nearest-point decision is correct.

V.92 8.7.1 sends B1u with the data-mode constellation and convolutional
encoder, initialized at its start. For the supported unfiltered 16-state
profile, acquisition now uses the same Viterbi decoder as payload reception.
The gain/correlation gates and the requirement to decode all 48 frames to
source ones are unchanged. Filtered profiles retain their existing decoder.
No bearer gain, G.711 conversion, symbol count or protocol timing changed.

The focused loopback regression introduces one wrong nearest-point decision
in B1u, then verifies 520 payload bytes and receiver state continuity. It
fails with the old acquisition decoder (no lock, zero bytes) and passes
with the correction. The existing fractional-channel equalizer case also
passes. The full V.PCM loopback suite and six core startup cases pass.

`./v92_startup_test --audio-zero-dil` separately exercises both laws, with
and without first-CPd erasure, through B1u/B1d and at least 1024 correct
upstream payload bytes. The full startup suite still encounters an earlier
Phase-3 `V90_RX_EVENT_SU` assertion in the PCMU measured-DIL audio case;
that case has not reached B1u and is a separate remaining startup failure.


### Sd acquisition after the Su gate correction (2026-09-09)

V.92 §9.5.1.1.4 arms Su detection when Jd begins. The live engine and
startup harness now leave the Su detector unprimed during Sd/Sd-bar, when
the analogue peer is still sending Ja. With that gate, the measured-DIL
PCMU audio case exposed an Sd-bar timeout instead of the false Su event.

The analogue acquisition accepted a 512-half-symbol window whose training
half was mostly silence. Its held-out fit score was 0.831, above the 0.80
threshold, but the steady output's nominal zero slots were 0.523 of the
normalized Sd level. The core's 0.20 zero-slot tolerance could not acquire
that pattern. This was a bad equalizer fit before the reversal, rather than
a missing reversal on the transmitted stream.

`v90a_sd_fit()` now requires the training half to meet the existing fit
threshold as well as retaining the independent held-out check. The sliding
hunt retries incomplete onset windows. The regression in
`v90_analogue_sd_test` rejects silence followed by Sd and acquires the later
window while the finite 384-symbol Sd preamble is still present. The rejection
fails against the previous implementation and passes with this change.

The measured-DIL PCMU audio case now detects Sd-bar, trains on TRN1d,
receives Jd, completes Su and reaches the Phase-4 control exchange. It still
fails downstream B1d validation; complete measured-DIL audio startup is not
established. The standalone Sd suite, all six core startup cases and the
four zero-DIL audio cases (both laws, with/without first-CPd erasure) pass.
`make test` reaches the same measured-DIL B1d validation failure in
`v92_startup_test`; the overall suite is therefore still failing. The
spec-only and audio reconstruction checks also pass.
No G.711 codewords, DSP constants or transmit timings changed in this fix.

### Measured-DIL B1d failure was a stale build (2026-09-27)

The failure above does not reproduce from a clean build of the same protocol
sources.  All four measured-DIL audio rows (PCMU/PCMA, with and without the
first CPd erased) complete the control exchange, receive Ed, validate all 48
B1d frames and deliver at least 1024 upstream payload bytes without error.

The source had been built with the makefile's header-dependency hole.  The
result therefore was not evidence of a malformed B1d waveform: translation
units could retain incompatible private-state layouts after a header edit.
The makefile now emits and includes compiler dependency files (`-MMD -MP`),
and `make clean` removes them.  `./v92_startup_test --audio-measured-b1d` is
the focused PCMU regression for the complete measured-DIL path through the
Ed-to-B1d handoff.  It follows V.92 8.8.1 and 9.6.1.1.5, which inherit V.90
8.6.1's 48 reset-state data-mode frames.  No G.711 conversion, DSP constant,
sample accounting or protocol timing changed.

## 2026-10-11: whole engines reach V.92 data mode, analogue against digital

Two complete engines (`engine_pair_test`, byte-exact G.711, both laws) now
run V.8, full Phase 2 with INFO0 bits 26/27, a Table 18 INFO1a, V.92
Phase 3 (Ru/TRN1u/Ja, Sd/TRN1d/Jd, Su, CPt), Phase 4 (SUVd/SUVu, CPd/CPu,
Ed, B1d/B1u) and data mode, and exchange DTE payload in both directions
over LAPM + V.42bis. Both ends report `Modulation V92` in ATI6.
mu-law connects at 34666 up / 56000 down, A-law at 24000 / 56000. The
regression rows are in `tests/fast.list`; the GUI loopback's V.92 profile
asserts the same over localhost SIP. Three things stood in the way, none of
them in the V.92 layer itself:

1. **+PIG.** PCM upstream is offered only with `AT+PIG=0` (or
   `ME_V92_PCM_UPSTREAM=1`); +PIG is factory 1 here, a documented deviation
   from 6.8.5's default of 0 (`docs/v250_command_conformance_audit.md`). With +PIG=1, V.92 mode still sets the INFO0
   capability bits and falls back to a V.90 INFO1a (V.92 9.3), which the
   third regression row checks. V.92 capability is negotiated in INFO0, not
   in the V.8 QC octet; the analogue role leaving that octet out is correct
   for full startup.
2. **A Phase 2 deadlock in the digital receiver (SpanDSP `v34rx.c`).** The
   2400 Hz spectral gate in `tone_a_carrier_present()` exists to stop the
   V.21 JM tail reading as Tone A before INFO0a arrives. It is measured over
   40 ms blocks and stayed active after INFO0a, so the block straddling
   INFO0a's tail read low and blanked the next 40 ms of real Tone A. V.90
   9.2.2.1.3 lets the analogue modem reverse after 50 ms of Tone A, which is
   the 30 bauds the detector needs anyway, so the reversal was lost and the
   analogue (FIRST_NOT_A) and digital (V90_PHASE2_B_INFO0_SEEN) waited on
   each other for ever. Whether the block landed on the wrong side depended
   on INFO0a's bit content: setting bit 26 was enough. The gate now applies
   only until INFO0a is received (V.90 9.2.1.1.2: Tone A follows INFO0a).
   Any analogue peer that reverses near the 50 ms minimum was exposed to
   this, V.92 or not.
3. **The analogue V.92 receive path never drained to the DTE.**
   `me_rx_audio()`'s `g_v92a` branch returned before reading
   `upstream_ring`. A digital-TX / analogue-RX bit dump
   (`DS_TX_BIT_DUMP`/`DS_RX_BIT_DUMP`) showed 626k downstream bits with
   zero errors, LAPM connected, and 0 octets reached the PTY.
   `v92_startup_test` grades upstream payload only, so nothing had graded
   downstream payload after B1d.

Still open: no foreign V.92 modem has been tried; the bearer here is
byte-exact, not an analogue loop. (The upstream rate is resolved below.)

## 2026-10-11: upstream 34666 -> 48000 -- the CPd design, not the channel

On the byte-exact engine pair the digital modem offered 34666 (A-law
24000) because its Table 30 constellation had 24 levels. Three limits in
`v90_build_v92_cpd_frame()` and its inputs compounded; a model of the
greedy level picker reproduces every observed rate from them:

| design | levels | rate |
|---|---|---|
| before: sigma 27.5, odd Ucodes, G = 0.125 | 24 | 34666 |
| sigma 4.4, every Ucode, G = 0.125 | 64 | 45333 |
| sigma 4.4, every Ucode, G = 0.25, power-bounded | 78 | 48000 |

1. **The noise figure was the network ADC's rounding of TRN2u.** Points are
   spaced 2 x 4 x sigma apart. Sigma was the equaliser output's distance to
   the ideal Table 28 level, but those levels (+/-LU/sqrt5, +/-3LU/sqrt5) are
   off the G.711 grid, so the ADC rounds each one by a fixed amount, and
   3LU/sqrt5 = 8050 clips at the top codeword. Table 30's data points are
   codec levels (6.4.2) and are never rounded. Sigma is now the spread
   *within* each decided level, which drops the fixed per-level offset:
   27.5 -> 4.4 DS0 units (A-law 5.9). A least-squares fit that also
   removed non-linear leakage into neighbours measured the same 4.4, so the
   simple estimator stays.
2. **Only odd Ucodes were candidates.** At most 64 levels; 12 log2 62 - 3 =
   68 bits per frame stops 6.4.1's product(Mi) >= 2^K at drn 17 (45333) even
   with sigma = 0. 48000 (K = 72) needs about 76 levels. Every Ucode is now a
   candidate and the spacing rule thins them.
3. **G = 0.125 cut off mu-law's top two segments.** Points are 16-bit and,
   in the convention our two ends share (the analogue sends G x v), G x point
   is the DS0 level, so 4G = 0x8000 capped levels at 8191. 4G now defaults
   to Table 30's largest (0xFFFF), and the top level is set by Table 30's
   power rule instead: the design assumes G x v at mean square 1 is the
   desired power, which 3.8 makes LU's, so the constellation's mean square is
   held at or below the received LU's.

Validated with `engine_pair_test --hold-seconds 60` and bit dumps
(`DS_TX_BIT_DUMP` on the analogue, `DS_RX_BIT_DUMP` on the digital): 48000 on
both laws, 2,915,280 upstream bits each, zero errors. With the spacing forced
to zero (94 levels, decision distance 4 DS0 units at the bottom) it was also
error-free, so the 4.4 still in sigma is not noise data mode sees on this
bearer; the remaining 4 x sigma margin is deliberate headroom for real lines.

The within-level sigma has only been checked on a byte-exact bearer; on an
analogue loop it includes linear ISI the data path also suffers, which is
intended. (The G x v gain convention used above was replaced the same day;
see the next section.)

## 2026-10-11: the spec's LU x G x v upstream convention, both ends

Table 30: the digital modem "shall design the modulation parameters
assuming that, when the prefilter output multiplied by G has a mean-square
value of 1, the analogue modem will transmit at the desired power", and 3.8
makes LU that power. A conforming analogue modem therefore transmits
LU x G x v, and a point reaches the network ADC as LU_rx x G x point. Ours
used to transmit G x v, a private convention that capped levels at
65535 x G; slmodemd follows the spec, and `ME_V92_CPD_GAIN_PER_LU=1` was the
opt-in that adapted our digital side to it. Now both ends follow the spec
and the knob is gone:

- **Analogue** (`v92_analogue_phase4.c`): data-mode samples are
  LU x (G x v); the wave core stays normalised, so the BER/loopback/B1u
  harnesses that exercise it directly are unchanged.
- **Digital** (`v90_build_v92_cpd_frame()`): once LU_rx (the received TRN2u
  rms) is known, G is derived -- the smallest 4G that still lets a 16-bit
  point reach the top codeword -- and points are placed so G x LU_rx x point
  is the codec level. The Table 30 power bound then sets the top level.
  Without LU_rx, G x point is taken as the DS0 level (LU_rx = 1).
  `v90_set_v92_upstream_lu()` reports LU_rx alone, keeping a pinned drn;
  `v92_startup_test` now measures it the way the engine does.
- `V90_V92_TX_QUEUE_BITS` was 2048. With every codec level in range a single
  128-point set is 2176 bits of points, and the CPd silently failed to
  encode. It is now `V92_CPD_MAX_BITS`.

Engine pair, both laws: 48000 up / 56000 down; 60 s holds carried
2,915,280 upstream and ~3.4 M downstream bits each, zero errors.

### The downstream twin: the analogue's CPu now follows TRN2d

The conversion changed CPd content and tipped one reconstructed-audio row
(PCMA, measured DIL): B1d frame 0 sliced A-law 136 as 152 (equaliser output
145, 88% of the way to the boundary), and the self-synchronising
descrambler carried that into frame 1. The digital sent identical B1d
codewords either way; the analogue's own CPu had offered A-law levels 16
apart. That CPu came from Phase 3's `v90_analogue_phase4_build_cp()`, which
applies 3 sigma, but with sigma measured on the DIL. The DIL holds each
level for a segment, so the equaliser's data-dependent noise on random
symbols never shows there. V.92 9.6.2 puts CPu after TRN2d, and TRN2d is
random mapped symbols, so `v92a4` now measures decision noise on TRN2d and,
just before its first CPu, thins each constellation to the same 3-sigma
separation and backs drn off until 5.4.3's 2^K <= prod(Mi) holds
(`v90_analogue_phase4_set_cp()` gives the receiver the same CP). Thinning
keeps CPu a subset of the Phase 3 CP. Result: byte-exact rows unchanged
(drn 22); the audio rows thin, PCMA from 92/93 to 66/77 points at the same
drn 22, PCMU to drn 21. The shared V.90 analogue role is not changed.

## 2026-10-11: V.92 PCM upstream against slmodemd, with payload

Live on the tower rig (`tools/soak/slm_call.sh`, slmodemd dialling us; our
build from a separate tree via the new `SRV_DIR`, because `/root/v90modem`
also runs a long-lived service):

```sh
SRV_DIR=/root/v90cpu/v90modem ORIG=slm MS=92,0,300,56000 \
SLMODEMD=/src/slmodemd/slmodemd_map SLM_V92_PCM_UPSTREAM=1 DM_V92EC_BYPASS=1 \
ME_MODE=v92 ME_V92_PCM_UPSTREAM=1 PAYLOAD=1 PAY_DELAY=50 ./slm_call.sh <name> 150
```

`v92lu-pay1`: slmodemd reports `Link: DP is V.92, rate: rx 56000, tx 24000`;
our B1u locked by decoding, LAPM + V.42bis came up, and **150,564 numbered
lines arrived upstream and 111,800 downstream with no gaps** until the
harness hung up at the end of the hold. This is the first V.92 PCM-upstream
call against a foreign modem to carry DTE data.

The first attempt under the LU x G x v convention (`v92lu-r1`) never sent a
CPd: the Table 30 power bound took every point as equally likely, which on
slmodemd's quiet upstream (LU_rx 1402) left too few points for drn 1, so the
peer waited in Phase 4 and retrained to V.90. Table 30's note has the
analogue modem minimise power at the precoder output, and with Mi = LC each
class is {p[K], -p[LC-1-K]}, so the power is the mean of
min(p[K], p[LC-1-K])^2. `v90_build_v92_cpd_frame()` now bounds that. A side
effect: `v92_startup_test`'s digital side had never reported noise, so it
designed against sigma = 0 and the densest set now reached the top codec
levels, which the reconstructed-audio transmitter's tracked-clock
interpolation cannot carry; `v90_set_v92_upstream_lu()` now takes the
within-level TRN2u spread too, as the engine measures it.

24000 is what this rig's upstream supports at the 4-sigma spacing and LU
power: sigma 53 against LU_rx 1402 (about 28 dB), and here sigma agrees with
the distance-based error (0.038 LU), so it is real impairment (slmodemd's
9600 Hz transmit FIR and d-modem's resampler), not codec rounding.

Not testable on this rig: A-law (d-modem offers only PCMU; a 2905 call came
up CLEARMODE and dropped at once), and us calling slmodemd in V.92 (its
answer-mode JM offers no PCM).

## 2026-10-11: slmodemd upstream 24000 -> 32000

What bound 24000 was our receiver, not the line. On the `v92lu-pay1` tap,
TRN2u fitted offline:

| fit | residual |
|---|---|
| best 63-tap linear equaliser (receiver) | 55.7 DS0 (0.040 LU) |
| linear channel model (transmitter-side bound) | 21.6 DS0 |
| least-squares DFE, 63 + 8 taps | 26.8 DS0 (0.019 LU) |

The engine's equaliser has that DFE structure (8 feedback taps) but its
decision-directed NLMS had stopped at the LINEAR equaliser's error (53).
Two changes, both receiver-only:

1. `v92_p3_eq_refit()` solves the feed-forward and feedback taps by least
   squares over a window of decided symbols, the same rows as the TRN1u
   seed. The engine runs one over 4000 TRN2u symbols and restarts the noise
   statistics afterwards, so the CPd is designed from the solved equaliser:
   sigma 53 -> 26.9, 10 -> 20 points, drn 1 -> 7, **24000 -> 32000**
   (`Link: DP is V.92, rate: rx 56000, tx 32000`).
2. **Data mode re-solves every 2 s instead of freezing.** At 32000 the frozen
   taps drifted off this channel at ~1.5 DS0 per 10 s (27.6 -> 43.7 over
   120 s; gain and offset steady), rejected frames rose to ~1300 and
   slmodemd hung up. Re-solving the same structure per window offline held
   26-44; its feed-forward centroid wanders by about a sample over 100 s
   (~1 ppm). NLMS with the timing loop on the dense data levels made it
   WORSE (46.8 by 70 s), and the timing loop alone did nothing. Live with
   back-to-back 16000-symbol least-squares solves (`v92ls-pay5`): distance
   to the data levels flat at 26.4-27.2 DS0 for 120 s, **zero rejected
   frames, 163,700 lines up and 108,600 down with no gaps**.

`[ME] V.92 upstream data:` now logs every 10 s of data: rms distance to the
nearest level, frames rejected, and a y = g d + c fit (gain, DC offset).

Precoding (Table 30 z2/p1, which slmodemd parses: `prefilterPrecoderPresent`)
was evaluated and not built: the rate here is bound by Table 30's power
(the levels must fit within LU_rx's mean square), and a transmit-side
prefilter's +1.9 dB power penalty eats most of what its lower noise buys
(modelled 28000 at best with a pessimistic precoder power, against 32000
from the receiver fixes).

## 2026-10-11: repeated runs against slmodemd at 32000

Three 10-call batches (slmodemd dialling us, V.92 PCM upstream, payload both
ways, 150 s holds; `v92_batch.sh` on tower, one summary line per call):
every call linked at V.92 tx 32000 / rx 56000 with sigma 26.87 and drn 7, and
every call delivered its lines with no gaps.

| outcome | calls |
|---|---|
| clean for the whole hold | 24 / 30 |
| ended by slmodemd's LAPM (2 x DISC, 3 x `EC UNLINK`) | 5 / 30 |
| slmodemd retrain, link survived | 1 / 30 |

The five LAPM endings all came with our modem layer healthy (level distance
~27 DS0, few rejects). On `v92b3-4` our transmit tap against what
slmodemd's DSP received (`/tmp/dm_to_dsp.raw`) shows the downstream intact to
the last second (lag 0, correlation constant), so the d-modem/RTP path is
cleared; slmodemd logs ~25 downstream FCS errors per V.92 call against 1-2 per
V.90 call on the same rig. A V.90 control batch (`v90c1`, 6 calls) held every
call -- but its V.34 upstream at 31200 delivered about a tenth of the lines
(we sent ~80 REJ per call; V.92 calls none).

Two defects of ours, fixed:

1. **The data-mode refit could ratchet.** One clean call went 26.8 -> 78.4 DS0
   in a single 10 s window; a fresh least-squares solve on the same samples
   stayed at 35-46, so the signal was fine and our solve had fitted a burst
   of wrong decisions. `v92_p3_eq_refit()` now keeps its current taps when a
   solve's own residual exceeds twice the first accepted one's
   (`v92_p3_eq_refits_rejected()`; the 10 s data log reports solves, refusals
   and the last residual).
2. **A retrain lost V.92.** slmodemd retrained once; we answered with V.90
   9.5.1.2's INFO0-less retrain, but `v34_restart()` had cleared its INFO0a
   bits and the engine its V.92 confirmation, so INFO1d went out in the V.90
   form and slmodemd logged "V92 capabilities: local=1, remote=1,
   selected=90 ... isPCM - 0": V.34 upstream at 31200 for the rest of the
   call. V.92 9.3: "any subsequent retrains shall use Phase 2 of V.92". The
   confirmation now survives `restart_v90_phase2_locked()` (all of whose
   callers are 9.5 retrains) and `v34_set_v90_peer_info0_flags()` restores
   the peer's bits in SpanDSP.

`ME_V90_RETRAIN_AFTER_MS` (test hook, the sibling of
`ME_V34_RETRAIN_AFTER_MS`) initiates a V.92 9.7.1.1 / 9.7.2.1 (or V.90
9.5.1.1) retrain n ms into data. The original tests here used slmodemd;
see below for V.92 engine-pair tests in both initiation directions.

### Retrains against slmodemd: one PCM-upstream attempt, then a V.34 upstream

With the V.92 INFO0 state kept across retrains (91bd8b55) a forced retrain
(`ME_V90_RETRAIN_AFTER_MS=40000`) does return to V.92 with PCM upstream
(slmodemd: `selected=92`, `isPCM - 1`) -- and then slmodemd's retrained V.92
startup fails, identically to the millisecond on every call: it never logs
`Jd Detected` in attempts 1 and 3 (in startup and attempt 2 it does, 0.54 s
after `waitForJd`), and in attempt 2 its Phase 4 evaluator retrains on
`ph4MeanErrorEnergyBeforeToAfterUpdateRatio = +1.825`.  Our Jd decodes
bit-identical and CRC-valid in every attempt, starts 0.63 s before slmodemd
waits for it in every attempt including the successful ones, and reaches its
DSP intact (`dm_to_dsp.raw` against our tap: lag 0 throughout).  After four
attempts slmodemd itself asks for DP 34 and the call ends on plain V.34
21600/24000 (`v92rt1`).

INFO1d bit 70 only OFFERS PCM upstream, so the engine now makes one
retrain attempt with it and, if the peer retrains again before data,
withdraws the offer for the rest of the call: the next retrain stays in
V.92's Phase 2, slmodemd selects a V.34 upstream, and the data link resumes.
Live (`v92rt2`, 3/3 calls): V.92 32000 -> forced retrain -> one failed
PCM attempt -> V.92 54667/31200, LAPM retained, payload gapless.

Open: why slmodemd's retrained V.92 Phase 3/4 fails where its startup one
succeeds on the same signals. (Answered 2026-11-23; see "Retrained V.92
attempts" below.)

### 2026-11-12: a retrained PCM-upstream attempt has to prove itself

On the Proxmox rig at 6d377c76, slmodemd V.92 (`+PQC=0`, `+MS=92,0,300,56000`,
PCM upstream offered) failed **7 calls of 7** with no `CONNECT` at either
DTE. Same pattern every time: Tone A retrain 2.5 s into our first TRN2d (the
known one), second attempt into PCM-upstream data at 34666 (TRN2u sigma 37.8,
B1u locked), a second Tone A retrain 2.5-11 s later with no error-control
link ever up, third attempt offered PCM upstream again because the second had
"reached data" (sigma 79, B1u never locks), hang-up at 70 s.

The offer is now withdrawn (INFO1d bit 70) when a retrained attempt's data
mode is retrained again before its error-control link came up
(`g_v92_data_since_ms`); the third attempt is then V.92 Phase 2 with a V.34
upstream. Live, the first version of the rule (10 s of data): 2 of 3 calls
`CONNECT 54666`, 68250-68350 lines up and 68550-68750 down in 240 s; the
third had 11 s of dead "data" and is what moved the criterion to the link.
With the link criterion: **5 of 5** `CONNECT 54666` (peer 54667), 68150-68650
lines up and 68450-68900 down in 240 s, no gaps. That is V.92 Phase 2 with a
V.90-form data mode, not PCM upstream.

Why PCM upstream does not come up on these calls: it is the Jd state again,
moved by our transmit scheduling, not by the V.92 code. f8d32c64 (5 November)
connects at 53333/36000 on the same rig (49350/49600 lines). The two builds
differ by whole RTP frames in short Phase 1 -- "7640 symbols" at f8d32c64,
1cb06bc6 and 63a0c4d8; 7960 at 809636b2; 7800 at 6d377c76 -- and the step
falls between 63a0c4d8 and 809636b2, where the only media-path changes are
89575b3e (transmit clock seeded from the caller's last call) and 0dfb67f6
(each frame sent at the next tick's start). A frame more or less of Phase 1
moves Jd from 4536 to 4752 symbols and the scrambler state Jp starts from
(35fa72 against 4da0f8), the state slmodemd's first-attempt retrain is
already known to depend on; at 4da0f8 the second attempt designs 34666 on a
TRN2u sigma of 37.8 instead of 36000 on 24.6, and slmodemd retrains it.
Ruled out as the cause: the vendored pjproject (current sources against the
5 November pjproject libraries still read 7800), a 192T Ri
(`V90_RI_MIN_SYMBOLS=192`) and `ME_V90_SD_RTD_HOLD=0` (both left Jd at 4752).
### Jd held for Jp's scrambler state (2026-11-12)

The Jp start state is a function of the Jd repetition count alone. TRN1d
starts the GPC scrambler from zero (8.4/V.90) and Jd continues it. 4368bf
came up both at 66 sent + 7 skipped repetitions and at 68 sent + 5
skipped.

slmodemd's verdict is a function of that state alone. One call per state
(`ME_V92_JD_SKIP_REPS`, Jd 4752 symbols), Phase 4 ratio against its 1.5
limit:

| Jp start state | ratio | result |
|---|---|---|
| 4da0f8 (66 reps, the default) | 2.39 | retrain, PCM offer withdrawn |
| 79fcae | 2.46 | retrain |
| **547923** (68 reps) | **1.354** | trained |
| **38969c** (69 reps) | **1.398** | trained |
| 382005 | 1.98 | retrain |
| 4368bf | 2.65 / 3.05 | retrain |
| 0caa85 | 2.43 | retrain |

V.92 9.5.1.1.8 leaves it to the digital modem when it "has determined the
proper phase adjustment" and completes Jd, so the repetition count is
ours. After Su-bar, Jd is now held one whole repetition (9 ms) at a time
until the scrambler reaches a listed state (547923, 38969c), and only when
one is within 8 repetitions; otherwise Jp starts as before
(`v92_jd_hold_for_jp()`). As of 2026-12-30 this is opt-in, not a general
default: `ME_V92_JP_STATES=smartlink` preserves these exact initial/retrain
lists. Other modems finish the current Jd; `none` explicitly disables the hold.

The obvious alternative was to load a fixed state into the scrambler at
Jp. 8.6.3 constrains only the differential encoder, and the analogue
modem's descrambler self-synchronises, so it is compliant on paper. But
the jump garbles Jp's first 23 descrambled bits. Our own V.92 analogue
receiver frames Jp once and never re-hunts, so it then never decodes Jp:
five `+PQC` engine-pair rows failed (B1d timeout). Holding Jd keeps the
scrambler continuous.

Live on the Proxmox rig (60ecf54c plus the hold, `+PQC=0`,
`+MS=92,0,300,56000`): **5 of 5** calls held 2 repetitions (Jd 4752 ->
4896), started Jp at 547923, read slmodemd's ratio at 1.317 every time,
and came up first attempt with **PCM upstream 36000 / downstream 54666**,
LAPM connected. The 6d377c76 baseline was 7 of 7 retrains into a withdrawn
offer. Two 240 s calls with numbered lines both ways were gapless: 87450
and 87550 lines up, 87950 and 87850 down (`qc_slm_pve.sh`, `PAY_DELAY=45`).
f8d32c64, on 5 November, carried 49350 / 49600 at 53333/36000.

The listed states are slmodemd's preference. Any state is equally valid to
a compliant analogue modem, and the hold only moves Jp by whole
repetitions. Another peer may prefer other states; this has been measured
against slmodemd only. The state also moves with TRN1d's length
(`ME_V90_TRN1D_SYMBOLS`), and when none is reachable the hold does nothing.

Bisecting on CT 117: extract only `*.c`, `*.h` and `makefile` from the
archive with `tar -x -m` (touching `Makefile.am` sends spandsp to automake,
which the container does not have, and the old binary is silently kept), and
check that the link succeeded before making the call.

### Retrained V.92 attempts: 250 ms Sd and Jp 38969c (2026-11-23)

The 12 November Jd hold fixed slmodemd's first attempt, but a forced retrain
(`ME_V90_RETRAIN_AFTER_MS=40000`, Proxmox rig, `+PQC=0`,
`+MS=92,0,300,56000`, PCM upstream offered) still failed 3/3. Every call
ran identically: startup ratio 1.445 (trained), retrained attempt 2.187
against slmodemd's 1.5 limit, offer withdrawn, V.92 Phase 2 with a V.34
upstream.

It is not our transmission. Our transmit tap is byte-identical in the two
attempts from Sd through Jd (4896 symbols, 2 held, Jp at 547923), Jp, DIL
and Ri: 9 s, 0 differing bytes. TRN2d then differs only because slmodemd
designed a different TRN2 constellation, {96,92,87,83,78,69,58,36} against
{95,91,...,77,...}, and we sent exactly that. Its own linearMapping shows
why: on the retrain every level carries a call-wide gain and offset error
(87: 5883 -> 5906, 83: 4856 -> 4878, 36: 536 -> 544). That is the symptom
the Jp state controlled at startup. Its Phase 2 also differs on the
retrain (probe gain 2152 against 2427; Tone A held 1.2 s against 0.42 s
before its INFO1a).

The levers are the Sd delay and the Jp state. Retrained-attempt ratio, one
call each (`ME_V92_JP_STATES_RETRAIN`, `ME_V90_RETRAIN_SD_DELAY_MS`,
diagnostics):

| Retrain Sd | Retrain Jp state (reps held) | Ratio |
|---|---|---|
| 0 ms | 547923 (2, the old default) | 2.187 (3/3) |
| 0 ms | 38969c (3) | 1.564 |
| 0 ms | 0caa85 (6) | 1.734 |
| 0 ms | 79fcae (1) | 2.054 |
| 0 ms | 4da0f8 (0) | 2.820 |
| 0 ms | 4368bf (7) | 2.877 |
| 0 ms | 382005 | 3.425 |
| 250 ms | 547923 | 1.809 |
| 500 ms | 547923 | 1.984 |
| 500 ms | 38969c | 1.781 |
| **250 ms** | **38969c** | **1.258, 1.196, 1.258, 1.258** |

Neither lever is enough alone; together they bring every retrain in under
the limit. Both are now the default for V.92 retrained attempts. The engine
sets a 250 ms §9.3.1.3 Sd delay when V.92 is active, and V.90 retrains keep
their 0/250/500 rotation. `v92_jp_states()` takes 38969c on a retrained
attempt (`v90_set_retrained_attempt()`), and startup keeps 547923/38969c.
Live with no knobs: 3/3 retrains trained (ratio 1.258), PCM upstream kept,
V.92 54667/36000 afterwards, 0 upstream frames rejected over 60 s and no
V.42 give-up. As with the startup states, this is slmodemd's preference
only. 9.3 requires only that a retrain use V.92 Phase 2; the Sd delay is
inside §9.3.1.3's 0-500 ms.

**B1u failed to lock after one retrain in 7 (ours, fixed 2026-11-23).** In
`combo2` slmodemd trained (ratio 1.196). Our B1u solve then reached only
0.289 LU (0.014-0.015 on every other attempt), B1u never locked, and the
call sat in data with no upstream for 40 s until V.42's T401 ran out.

The timing was not the cause. TRN2u timing was -0.340 samples, and
`combo1`'s retrain had -0.339 too and locked at 0.0149. The cause was the
target. `v90_engine_replay --sync --echo-ref` reproduces the call exactly.
Comparing the equalised B1u with our reference symbol by symbol, 550 of
552 targets fit within noise. Symbols 41 and 47 were 3.18 and 3.04 LU off,
one class spacing. Our model of slmodemd's 6.4.2 precoder had picked the
other member of a near-tied equivalence class, and those two targets alone
pulled the least-squares taps off. That retrain's p1 was unusually large
(p1(5) = +0.277). The decoder works modulo Mi and accepts either member, so
`v92_p3_eq_train_on_reference()` now leaves out any target more than six
rms residuals off and solves again: at most three passes and at most 1 in
16 rows. On the replay the retrain leaves 4 out, solves to 0.0159 LU and
locks B1u, with 0 frames rejected over the next 20 s. The startup attempt
is unchanged (0 left out, 0.0142). Live, 6/6 forced retrains locked B1u and
resumed V.92, with 0 upstream frames rejected over 60 s and no T401. One of
them repeated the failure case exactly (ratios 1.381/1.196, 4 targets left
out, 0.0159 LU). The other five left 0 out (0.0149).

A backstop covers whatever else stops a lock. If B1u has not locked
`ME_V92_B1U_DEADLINE_MS` (5000 ms, plus 5 round trips) after the CPd
acknowledgement, the engine starts a §9.5.1.1 retrain, sharing the
two-per-call cap of the "no upstream after E" retrain. A normal lock comes
about 120 ms after the acknowledgement. The §9.4.1 B1 deadline cannot cover
V.92, because INFO1a to B1u lock takes about 16 s, longer than its 15 s.

### Analogue response to a digital retrain (9.7.2.2)

The V.92 analogue PCM receiver bypasses SpanDSP after Phase 2, so it used
not to see the digital modem's Tone B and stayed in DATA while the digital
modem restarted Phase 2. The analogue PCM path now qualifies 1200 Hz Tone B
for more than 50 ms and hands the line back to the existing 70 ms silence / Tone A
Phase 2 sequence. It carries forward the peer's V.92 capability (9.3) and
resumes the established LAPM link after B1u/B1d instead of opening a new one.

Engine-pair tests force a digital-side retrain 1600 ms into data. Both ends
return to V.92 at 48000 upstream / 56000 downstream, with 32 KiB byte-exact
each way across the retrain in both laws (about 14 s for the slower direction,
including retraining). A third row reverses call direction and starts with
Quick Connect. The same test hook on the analogue modem exercises 9.7.2.1:
it sends Tone A, the digital modem detects it and responds under 9.7.1.2,
and both laws again transfer 32 KiB exact in each direction without reopening
LAPM. The probe uses received samples since data entry, not wall time.
These are software loopback checks, not hardware qualification.

### 2026-12-30: isolate the SmartLink Jd hold

The normal path now completes the current Jd after Su-bar rather than
searching for a preferred scrambler state. The SmartLink-only harnesses
explicitly select `ME_V92_JP_STATES=smartlink`, retaining both legacy lists
and the eight-repetition bound. `v92_startup_test --jp-policy` checks the
transmitted boundary at 4,752 symbols on the normal path and 4,896/4,968
for the initial/retrain SmartLink profile. The old default fails this test;
all 16 new policy cases and 81 focused V.92 regression rows passed.
The native CourierEmu both-role, both-law checks are recorded in
[the Courier peer fixture](../tools/courier_peer/README.md).

### 2026-12-30: first Su-bar phase acquisition (original Courier)

The first attempt from an original 3453C (2.3.33) to the digital engine
retrained in Phase 3, even though valid Su was on the wire. Sweeping the
initial Sd delay confirmed that the 24.5T burst was being missed at some
six-slot receiver alignments: 150 and 225/250 ms worked, whereas 0, 100,
175, 200, 275 and 300 ms needed a retrain on both G.711 laws. Changing Sd
merely moved the same Su waveform relative to the detector's clock.

The captured µ-law fundamental was about 172 degrees on initial Su,
about -38 degrees on the short reversal, and -158 degrees on returned
Su. The hard 180-degree polarity test with normalized dot < -0.85
missed the distorted 150-degree reversal. The old receiver measured 442
Su blocks and sent Jp only as the peer started retraining. For the
24.5T interval in 9.5.2.1.7, match a pure inversion or an inversion with
a +/- half-symbol (30-degree) phase shift, retaining the energy and
consecutive-window checks. This is a receiver tolerance, not a change
to the prescribed 8.5.6 transmitted sequence. Unchanged Su and a
half-symbol step alone cannot match the reversal hypotheses.

The captured waveform in `v92_su_test` (training tap's decoded µ-law)
failed four of six alignments on the old code; all six find the actual
short reversal at sample 198 after the correction. An additional 864
synthetic phase/law/alignment cases, including non-reversing phase
steps, pass. No extra Sd wait, changes to the scrambler or changes to
the G.711 media path are needed.

The same 81 focused V.92 regression rows also pass with the receiver correction.

The follow-up downstream rate investigation did not justify a new engine
default. TRN1d and TRN2d sweeps, fractional Jp overrides and a simulated
analogue-path gain sweep did not consistently improve the first CPu
request. The first and retrained digital TRN1d/DIL/TRN2d waveforms match
74,652 held-out G.711 codewords, yet the original Courier requests
52 kbit/s only after further adaptation. A fresh, unforced A-law call
then rate-shifted from 48 to 52 kbit/s in data mode, without full retrain,
and exchanged 1 MiB per direction exactly. See the
[Courier fixture results](../tools/courier_peer/README.md#first-attempt-downstream-rate-versus-receiver-adaptation)
for the controlled sweeps, tap comparator and repeatable tests.

### 2026-12-30: downstream interruption with healthy upstream

An original Courier's receive-side outage can leave LAPM deadlocked even
when the digital upstream receiver is still clean. In the offline fixture
a 20 ms downstream analogue mute left the Courier emitting RR polls
with an unchanged N(R), and our own RR queries unanswered. This is
timer recovery (V.42 8.4.8), not a reason to count a peer command as
a final response. A legal V.92 9.8 renegotiation restored both ends
and the same LAPM link.

The digital engine observes V.42's unanswered-poll count and V(A).
If three polls expire without acknowledgement progress, transmitted
I-frames are still outstanding and the peer is not busy, request one
physical renegotiation (9.8), using the existing per-call limit,
`ME_V92_RN` policy and other in-data guards. The watcher resets on a
cumulative ACK, poll recovery, phase restart or completed renegotiation.
No change to LAPM's sequence state, N400 or checkpoint rules; no
forced increase of upstream constellation spacing for a downstream
problem. See [the interruption fixture](../tools/courier_peer/README.md#interrupted-analogue-line).

#### Independent later outages (same call)

The initial LAPM recovery used the same lifetime counter as the
upstream-noise trigger, so a third downstream mute could exhaust it
despite substantial successful transfer between outages. Keep the
existing per-call noise limit, but apply `ME_V92_RN_MAX` to LAPM
physical recovery attempts per no-progress episode. The separate
watcher earns a new budget only after 16 actual cumulative I-frame
ACKs (including modulo-128 wrap). It does not clear the budget upon
new B1 or mere rate renegotiation, so an unresponsive receiver cannot
force unbounded renegotiations. The episode budget resets only
on the required verified ACK advancement or a new call, and the same 3-poll
trigger, busy exclusion and explicit disable remain.

Four native original-ROM calls surviving six successive downstream
outages without a full retrain ended at 52–54.666 kbit/s down and
38.666 kbit/s up; see the [repeat fixture](../tools/courier_peer/README.md#repeated-interruptions).
