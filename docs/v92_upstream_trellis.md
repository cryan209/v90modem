# V.92 upstream: trellis diagnosis, streaming receiver and wired qualification

Investigation: **5 November 2026**. Related: the
[binary rate sweep](v92_quick_connect.md#receiver-verified-binary-upstream-sweep-5-november-2026).

**A concrete limitation is in our receiver, not a demonstrated 36000 bit/s
channel ceiling.** On the same captured live 37333 decoder input, the existing
frame-local decoder makes **248957 wrong bits out of 3447416**, while an offline
continuous-trellis prototype with about **6 ms decision lookahead makes zero**.
That original experiment was receiver-only evidence, not a live higher-rate
interoperability pass. The subsequent production integration and wired binary
qualification are recorded in section 5. Rate-selection defaults remain unchanged.

## 1. Establish the peer's actual bits and symbols

Fresh calls on wired vmhost used the same isolated server/peer configuration
as the rate sweep: PCMU, 48000 downstream, PCM upstream enabled, sinc
resamplers, EC bypass and transmit timing offset held at zero on the shared-clock
rig. Calls sent 131072 deterministic pseudorandom application bytes per direction;
the instrumented 36000 control passed at **33.31 kbit/s verified upload**. The
37333 probes remained incomplete at the **90 s payload deadline**.

An observational native-DSP wrapper records the input to
`V92Transmitter::process` and its output symbols, together with Phase-4
`generateSymbol` states. It neither changes input/output buffers nor forces
acceptance of signalling. Important details:

- `process` input bytes are **already GPA-scrambled bits**, not application
  bytes. Values include 0, 1, 254 and 255; the significant bit is `byte & 1`.
- Undo GPA, V.92 §6.3 / V.34 equation 7-2, using the transmitted bits delayed
  by **5 and 23**. The initial state is zero at B1u (§8.7.1); the recovered
  initial B1u bits are all ones.
- The transmitter hook includes B1u. Select state-100 output records; the
  enclosing `generateSymbol` hook also observes B1u and must not be counted
  as another copy of those transmitted samples.
- Our bit dump starts partway through B1u: source offsets are **972 bits at
  36000** and **1008 at 37333**, both 18 data frames. High-entropy anchors
  establish alignment; repetitive idle flags are not sufficient.

| rate | live received bits compared | incorrect pre-LAPM source bits | ideal native-symbol decode |
|---|---:|---:|---|
| 36000 | 1314090 | **0** | 1326780 bits, **0 errors / 0 rejected frames** |
| 37333 | 3447640 | **249062 (7.224%)** | 3452232 bits, **0 errors / 0 rejected frames** |

The 37333 row repeats exactly in the subsequent input-frame-capture call.
These bit errors are **after trellis/modulus decoding and GPA descrambling,
before LAPM**, not the uncoded symbol-error rate. LAPM keeps delivered application
prefixes correct through rejection/retransmission; it cannot maintain useful
goodput with this many damaged frames.

### CPd and ideal waveform checks

The peer's decoded CPd agrees with ours on the selected drn, all constellation
points and all twelve moduli. There are **28 positive levels at 36000** and
**36 at 37333**. Moduli are LC at positions 0/1/2 of each four-symbol group,
LC/2 at position 3; their product satisfies §6.4.1's `product(Mi) >= 2^K`.
The peer has K=54 / 56, respectively, and trellis selection 0. Its gain field
is 90 (4G, Q0.16), LP1=8, LZ1=0, LZ2=4, LP2=0, and an identity prefilter
with z2(0)=32767/32768. The eight Q1.14 feedback coefficients are
`2819 5710 821 1808 -868 1870 261 360`.

Our §6.3/§6.4 reference encoder, with the native peer's permissible class-member
choice, reproduces its native transmitted samples with **0.577 native PCM-unit
RMS error and at most 1.001 units absolute error**, at both rates. Its inverse
decodes the ideal native samples without a single source-bit error as tabulated
above. Thus there is no observed gross CPd, gain, GPA, modulus, precoder or
convolutional-mapping mismatch in these captures. This is not an exhaustive
conformance audit, nor a claim that every peer or modulation parameter works.

## 2. Pre-fix: the decoder discarded trellis alternatives too early

`v92_upstream_wave_decode_viterbi_frame()` in `v92_upstream_data.c`:

1. Starts each twelve-symbol frame with only
   `state->convolutional_state` marked valid.
2. Runs the sixteen-state trellis for **three four-symbol transitions**.
3. Chooses one survivor, commits its source bits and end state, and discards
   all other metrics before the next frame.

Before this fix the engine used this path even with the upstream precoder:
it strips the CPd filter coefficients for decoding the already-equalised
u(n) levels. The frame-local function remains available for acquisition and
standalone callers; locked equalised reception now uses the streaming path.

This is a short block decision with a hard initial-state commitment, **not a
continuous trellis decoder retaining the competing state metrics**. A wrong
short-block decision can poison the next frame's starting state. Modulus and
differential decoding plus GPA spread symbol-decision errors into many source
bits. A wrong result can still be inside the valid source alphabet, so the
upstream `rejected_frames` counter remains zero despite substantial BER.

V.92 §6.4.4 incorporates the V.34 convolutional encoder with 4T delays. It does
not prescribe this receiver's Viterbi implementation or guarantee every rate
on every path. The finding is an inadequate receive implementation/coding gain,
not evidence of a newly identified mandatory wire-format violation.

## 3. Controlled experiment on the actual live decoder input

An isolated diagnostic build dumps the twelve `double` samples immediately
before `decode_frame_with()` in `v92_upstream_b1_rx_feed_values()`. It changes
no samples, decoder state, RTP accounting or protocol decisions. Re-running the
existing decoder on that captured input reproduces **every live output bit**
over the compared interval, including all **249062** incorrect bits.

The alternative offline decoder uses the **same two nearest constellation
candidates**, the same parity/transition tables and the same captured input.
It retains all sixteen state metrics between transitions and performs delayed
traceback rather than resetting to one state after every data frame. Its initial
state comes from known B1u; expected payload bits are used only for grading.
There is **no oracle payload training or replacement equalisation** in this
comparison.

| retained-metric traceback | nominal decision lookahead | compared bits | current decoder errors | continuous prototype errors |
|---|---:|---:|---:|---:|
| 3 four-symbol groups | 1.5 ms | 3447584 | 249031 | 2761, including 56 undecodable positions |
| 6 groups | 3 ms | 3447528 | 249007 | 521 |
| **12 groups** | **6 ms** | **3447416** | **248957** | **0** |
| 24 groups | 12 ms | 3447192 | 248957 | 0 |
| 48 groups | 24 ms | 3446744 | 248957 | 0 |

Each row excludes the terminal source frames that do not have the stated
lookahead; the current decoder is graded over precisely that same interval.
For 12 groups this is **224 terminal bits excluded**, not a discarded bad
interior segment. Without that guard, the prototype has 130 erroneous or
undecodable positions, all within the last four frames. The capture also has
**487 additional input frames after the last live-decoded frame** during
controlled termination; these have no corresponding output bits and are not
part of the equal-length comparison.

Retaining state metrics already produces a large gain at three groups;
allowing six milliseconds of traceback removes all measured errors in the
fully-looked-ahead interval. This directly implicates the frame-local trellis
commitments, without needing to attribute the failure to a peer defect or an
unavoidable analogue-channel limit.

## 4. Why denser constellations exposed it

The minimum positive-point spacing falls from **307 to 258 CPd units**
(approximately **152 to 128 received DS0 units** at the measured LU_rx=1442).
A separate diagnostic oracle fit uses the same 63 feed-forward taps as the
live equaliser, with known transmitted u(n) as training targets and disjoint
held-out samples. Its held-out residuals are **23.2–23.6 DS0 at 36000** and
**22.0–22.6 DS0 at 37333**, close to the live diagnostic distances.

Despite the similar residual magnitude, hard slicing in three 3996-symbol
held-out windows makes **1 / 1 / 1** symbol errors at 36000 versus
**49 / 41 / 46** at 37333. The denser constellation needs the coding gain the
short frame-local decoder gives away. These oracle fits are supporting
waveform diagnostics only; they are **not** the input used for the continuous
versus production decoder comparison above, and do not establish an absolute
best possible equaliser or channel capacity.

All three scored instrumented calls have **zero missing receive RTP packets,
nonunit sequence deltas or non-160 timestamp deltas**. The initial hook attempt
aborted because the privilege-dropped peer could not open a root-directory
output path; it is excluded. Using an owned writable temporary directory fixes
the instrumentation, and the subsequent 36000 payload control passes.

## 5. Production streaming receiver

`v92_upstream_trellis_init/feed()` now retain all **16 state metrics** across
frame boundaries, normalising every four-symbol transition. The bounded
survivor ring holds **15 groups**: the emitted twelve-symbol frame plus
**12 future groups / four frames / 48 symbols / 6 ms** of lookahead. This
is an implementation choice demonstrated by the experiment, not a delay
mandated by V.92 §6.4.4. No constellation, scrambler tap or rate margin changed.

`v92_upstream_b1_rx_feed_values()` seeds the decoder from the acquired B1u
end state. Latency-fill calls do not emit or reject source frames. Thereafter
modulus/differential/GPA state advances exactly once per emitted source frame.
A survivor outside §6.4.1's source alphabet is an erasure, not a valid frame:
advance the best available low-bit GPA/differential estimate and deliver K
idle-one bits to abort damaged HDLC without deleting bits from source time.
Invalid numerical input, which the trellis cannot consume, drops acquisition
instead of silently shifting later decisions onto the wrong input windows.
Profiles with filter coefficients retain the existing direct inverse.

The engine uses each decision's **earlier input-frame index**, not the current
frame, for trellis-aided equaliser rows. `decision_back()` includes both the
48-symbol delay and newer outputs already produced in the equaliser batch.
`refit_live()` marks the replay/live boundary without resetting pending
survivors; frames whose inputs overlap replay-only windows are excluded.
RTP/audio sample counts and buffering are unchanged. There is no synthetic
tail flush: idle symbols actually received from the peer supply lookahead.

### Deterministic regressions

The existing fast-tier `v92_b1u_lock_test` now covers:

- All **19 upstream drn values**, mixed-radix differential folding, exact delayed
  GPA/differential/trellis state, survivor-ring wrap and per-call reset.
- Existing B1u acquisition, class-member, noise, offset and no-B1u rejection
  cases, transmitting real trailing frames to drain decoder/byte-packer latency.
- Source-alphabet erasures followed by recovery; K=36/54/56 receiver tests
  require exact output bit counts, including non-byte-aligned residues.
- A retained **5000-frame live 37333** noisy-input fixture, portable Q20 samples
  and packed source bits under `reference-data/v92-upstream-trellis/`.
  The old frame-local decoder made **13637 errors / 279776 guarded bits**;
  streaming reception must emit **279776 bits with zero errors** for input
  chunks **1/37/160/320**, retaining exactly four terminal frames.
- Correct delayed refit-window indices, replay/live overlap exclusion and
  fail-closed numerical-input handling.

All **13 V.92 fast-tier cases** and both `vpcm_loopback_test` fast-tier
invocations pass on the isolated Linux build. The new B1u suite also passes
a standalone macOS build and Linux AddressSanitizer/UBSan with leak detection.
The fixture consumer has no dependency on expiring investigation artifacts.

### Wired slmodemd qualification

Fourteen bounded, sequential wired calls used the ordinary, unchanged
`slmodemd_map`, PCMU, **48000 downstream**, the same precoder/margin settings,
and CONNECT-gated deterministic binary payload with mutual receiver SHA-256
acknowledgements. Only the server binary changes in the 37333 new/old/new
comparison. Tests reuse role-specific payload prefixes; these are not
independent-seed or independent-noise trials.

| receiver / upstream bit/s | calls | payload requested per direction per call | verified upload goodput | result |
|---|---:|---|---|---|
| new / 36000 | 3 | 2 × 262144; 1 × 1048576 | **33.290–33.416 kbit/s** | all pass; long call unforced |
| new / 37333 | 4 | 2 × 262144; 2 × 1048576 | shorts **34.013 / 32.516**, longs **33.983 / 33.983 kbit/s** | all pass |
| new / 38666 | 2 | 262144; 1048576 | **34.281 / 34.344 kbit/s** | both pass |
| new / 40000 | 1 | 262144 | **30.141 kbit/s** | pass, 6 source-alphabet erasures |
| new / 41333 | 1 | 262144 | **30.030 kbit/s** | pass |
| old / 37333, between the two new short calls | 1 | 262144 | **149160 correct upload bytes / ~180 s, 6.626 kbit/s** | deadline, reproduces collapse |
| new / 42666 | 2 | 262144 | no DATA / no payload | B1u acquisition fails; first call transport-contaminated, repeat clean |

The **11 passing calls verify 6029312 bytes (5.75 MiB) in each direction**,
with both complete hashes acknowledged. The 37333 long receive times are
**246.849 / 246.850 s**; the 38666 long receive time is **244.252 s**. The
unforced selector still chooses **36000**, transferring 1 MiB each way with
**251.032 s** verified upload. Thus the fix removes the old higher-rate
collapse in real end-to-end traffic; it is not merely a replay improvement.
It does not make nominal 40000/41333 faster than 36000 on this path.

All passing calls and the old negative control have **zero missing RTP
packets, nonunit sequence deltas or non-160 timestamp deltas**, hold the
requested upstream and 48000 downstream rate, and have **no post-DATA
recovery/fallback**. Their initial startup retrain remains. Delivered hashes
do not measure pre-LAPM BER: LAPM may hide errors, and zero source-alphabet
erasures still do not establish zero BER.

The first 42666 attempt lost **16 incoming RTP packets in 14 discontinuities**
during startup and is excluded from rate-limit inference. A fresh repeat has
**zero RTP discontinuities** but still does not lock B1u: its reference fit's
best correlation is **0.188**, below the 0.5 acquisition threshold. No source
frame passes the initial ones test. This is **before the continuous data
receiver is engaged**, not another measured DATA-throughput collapse. The
first contaminated call's correlation was 0.173; do not attribute either
failure to the peer or a specification/channel ceiling without native taps.

### Remaining boundaries and build provenance

The direct native-bit/soft-input diagnosis remains at 37333; the higher-rate
binary passes are application-level qualification on this single peer/path,
not an exhaustive wire-format audit. 44000–48000 upstream remain unqualified;
untested constellations must not be assumed to fail monotonically. Investigate
42666 B1u/reference acquisition with own-transmit and native peer taps before
changing rate margins. Hardware V.92, profile-reuse Quick Connect, MOH and
live §9.8/§9.11 renegotiation gain no new qualification here.

The new server is an isolated Linux build from `1437f336` plus this receiver
change, reusing unchanged vendored libraries from the prior isolated build;
no pending Mac SpanDSP edits or system replacements were included. Qualified
server SHA-256:
`1179e176364a7a119c5497616b8fd80e295b46379c4d686f48b53d551c015c37`.
The old control remains
`bcb49335cf86e2e57dfa24005f2b15f8730ad7cac506a4cadd6a1793ec87179e`;
ordinary peer SHA-256 is
`f5914c79bc2d9c20084138ea7a0e2dfe222259ab828231ad1a23be956440a661`.
Neither ordinary rig binary was replaced. All owned live processes were
stopped after the final repeat.

Disposable evidence: `artifacts/v92-upstream-trellis-live/`, with individual
server/client archives, independent `grade_results.py` / `grading-report.json`,
source-under-test snapshot, drivers and manifest. Host copies are under
`/root/v92-trellis-live/`; redundant CT captures were removed only after host
archival and independent local grading to recover disk space.

## Original diagnostic provenance and cleanup

Disposable local evidence: `artifacts/v92-upstream-investigation/`:
`check_capture.py`, `ideal_peer_check.c`, `fit_oracle.py`, `stream_check.c`,
`compare_trellis.py`,
`probe2-36000`, `probe2-37333`, and `probe3-37333`; the latter contains
`bit-report.json`, `trellis-comparison.json`, and the actual receiver input
frames. vmhost results are under `/root/v92-upstream-investigation/`.

The first two scored calls use the original server SHA-256
`bcb49335cf86e2e57dfa24005f2b15f8730ad7cac506a4cadd6a1793ec87179e`.
The input-dump-only server is a separately named `v92_rx_probe`, SHA-256
`7fa08c0a1d3d9b7bff89131f0456488f978e24e16e6445722ba08c4a019175d0`.
The observational peer is `slm_up_probe`, SHA-256
`c4ae5ee2aa6d6599ac4b6834c0a265baf3a4ed9350f5d33ad42dcfaa5393e4a6`.
The ordinary server binary/source were restored after building the separate
probe; ordinary slmodemd_map was not replaced. No pending Mac SpanDSP edits
were included. Server, peer, endpoint and host-driver probe processes were
confirmed stopped after the final call.

## 6. CPd 32- and 64-state support (25 December 2026)

The PCM-upstream waveform encoder, hard inverse, frame-local Viterbi and
continuous streaming receiver now honour CPd trellis codes 0/1/2 (16/32/64
states). Code 3 is still rejected. The convolutional transitions follow
V.34 Figures 10–12 and Table 13 with V.92 §6.4.4's four-symbol clock.
The digital profile defaults to 16 states as before;
`ME_V92_TRELLIS=32` or `ME_V92_TRELLIS=64` selects a wider receive
trellis when V.92 PCM upstream is negotiated. An analogue modem honours
the trellis in received CPd without a local override.

When joining B1u midway through the scrambled ones, a three-transition
frame does not always distinguish all six state registers. The frame
decoder therefore preserves every end state consistent with the selected
symbol sequence, resolving ambiguity with subsequent parity observations.
The streaming decoder inherits that set if necessary. The four-frame
lookahead and payload bit clock are unchanged.

Regression evidence:
- All 1,792 state/input transitions match the independently generated
  V.34 convolutional tables already used by SpanDSP.
- All CPd rate indices 1–19 round-trip with 16, 32 and 64 states; the
  exact inverse, single-frame Viterbi with induced symbol errors, and
  continuous traceback tests pass.
- Equalised B1u acquisition (including starting 15 frames late) passes
  for 32 and 64 states, each delivering 400 exact payload frames in
  each positive case. Data-only inputs do not falsely acquire B1u.
- `vpcm_loopback_test --all-tests` and `v92_b1u_lock_test` pass.

### Independent D-Modem Go peer

Full-duplex 8 kHz G.711 waveform exchange with D-Modem Go
`dccd419cc5e0a0e5fca3add3e2b0324f6ff555b0` using Go 1.27.5.
The Go peer was locally adjusted to allow the longer V.42 detection
window and recognise the 24.5T Su-bar return phase; its default
64-state encoder/decoder was not changed. An optional test hook
selects 16 or 32 for controls. Neither peer bypassed modem training,
error correction or compression. This is software bearer evidence,
not an analogue hardware qualification.

| v90modem role | G.711 | CPd states | Down/up (bit/s) | Bytes transferred down/up, exact |
|---|---|---:|---|---|
| Analogue caller | μ-law | 64 | 56000/41333 | 65536/65549 |
| Analogue answerer | A-law | 64 | 56000/41333 | 65536/65549 |
| Analogue caller | μ-law | 32 | 56000/41333 | 32768/32781 |
| Analogue caller | A-law | 16 | 56000/41333 | 32768/32781 |

All four negotiated LAPM and V.42bis. The two 64-state runs decoded
all 2,976 B1u bits as ones. With v90modem as the digital answerer and
the Go analogue caller, the latter did not advertise the V.92 INFO0a
capability; that call transferred payload over V.90 (56000/31200)
instead, so it does **not** establish independent live 64-state
receive interoperability. The wider digital profile remains opt-in
until such testing is complete.

### Established vendor DSP and wired SIP rigs (25 December 2026)

The isolated x86-64 Linux build of `9eb687f2` on vmhost CT128 uses the
updated SpanDSP V.42 source plus the existing configured vendor libraries.
No production modem server or ATA firmware/configuration was replaced.
Binary SHA-256: `half_v90modem`
`1e1413f4af8375af4d5ce3177dcd85e7826f9a4f081adaffb14ee45c58a5292b`,
`sip_v90_modem`
`67a74d76009da100e12575bcad9ec7320016180f67359cf3378919612ce7aa12`.

The same binaries were tested with `ME_V92_TRELLIS=16`, 32 and 64 using
the established D-Modem vendor DSP matrix (paced G.711 network and
`STREAM=10`). Rates below are the actual final data mode in the engine
trace, not the DTE's CONNECT speed. Each passing row received 7,340 and
7,780 exact bytes respectively.

| Peer / law | 16-state selection | 32-state selection | 64-state selection |
|---|---|---|---|
| SmartLink μ | V.92 56000/34666 | V.92 56000/34666 | V.92 56000/34666 |
| SmartLink A | V.92 56000/34666 | V.92 56000/34666 | V.92 56000/34666 |
| ESS μ | V.92 52000/37333 | V.90 50666/31200 after V.92 | V.92 50666/37333 |
| ESS A | V.92 48000/37333 | V.92 52000/37333, initial payload failure | V.92 48000/37333 |
| Broadcom μ | V.92 50666/32000 | V.92 50666/32000 | V.92 50666/32000 |
| HSF μ | V.34 26400/24000 | not tested | V.34 26400/24000 |
| HSF A | no CONNECT | not tested | V.34 26400/24000 |
| Agere μ | V.90 53333/31200 | not tested | V.90 53333/31200 |
| Intel μ | V.90 52000/31200 | not tested | V.90 52000/31200 |

All nine 64-state-selected calls delivered exact data; five actually
entered V.92 PCM upstream with B1u lock. SmartLink independently reported
`CPObj->trellisState = 2` and `trellisType = 2` on both laws. The HSF
could not form CPd from TRN2u, and Intel did not send CPu; the same
problems occurred in the 16-state controls, so these are not evidence
of a regression caused by the new 64-state decoder. The ESS 32-state
A-law failure contained carrier-loss/command-mode text; two fresh
32-state calls subsequently passed at 48000/37333 and 52000/37333 and
the intervening fresh 64-state control passed at 52000/37333. No
universal 32-state stability or throughput gain is claimed.

For the wired SIP test, the isolated server temporarily registered the
unused internal test extension and slmodemd in CT100 called through
Asterisk over PCMU. The same actual 64-state selection was independently
logged by the caller. The first call reached V.92 48000/36000 after
one initial peer retrain, with B1u correlation 1.0; LAPM/V.42bis
transferred 65,536 independent pseudorandom bytes in each direction,
both SHA-256 acknowledgements matched, and the caller returned to AT/ATH.
The server verified upstream in 16.84 s; the caller verified downstream
in 17.36 s.

A physical Conexant CX93001 on the tinyprox HT802 rig was also tested
with V.92 and PCM upstream enabled. The DTE reported CONNECT 50667,
but the isolated v90modem SIP endpoint never rang and Asterisk saw no
call to that endpoint. This was not a qualifying test of our digital
receiver. The test was hung up, the modem's AT responsiveness and
`+PIG=1` restoration were confirmed, and no ATA changes were made.

A second fresh wired SIP call selected 64 states and held
48000/37333, again with B1u correlation 1.0 and only one initial
peer retrain before DATA. Both sides verified 262,144 independent
binary bytes and acknowledged matching hashes; receive times
65.999 s upstream (31.78 kbit/s payload) and 66.478 s downstream.
No subsequent retrain/fallback occurred in the server's data trace.
The caller returned to AT/ATH; the server disconnected and
unregistered. This is independent live digital-role qualification
via the actual SmartLink DSP and SIP bearer, not a physical modem
qualification. Retain the opt-in default until more hardware paths
are tested.

Evidence retained locally under
`artifacts/trellis64-rig-20261225/` and in the isolated rig directories.

## 7. Wider trellis against Sippymodem (26 December 2026)

With `ME_V92_SIPPY_COMPAT=1` and the previous signed-coordinate CPd
fix, the 32- and 64-state receive choices achieved 56,000/48,000 on A-law,
but both fell back to V.34 upstream on µ-law after two B1u timeouts.
Reducing the upstream cap to DRN 14 (41,333 bit/s) made both pass 256 KiB
duplex on µ-law. Simply widening the constellation spacing while keeping
DRN 19 did **not** fix the 48k case. A clean data transfer after fallback
does not count as V.92 PCM success.

A scratch peer transmitter trace (64-state CPd confirmed) recorded the
signed indices and linear samples for all 48 B1u frames. Correlation of
available received equalized samples with peer samples was very close to
one: for example 0.99999991 across frames 4–7. Nine of the 566 captured
B1u points nevertheless sliced to an adjacent index, all at two specific
magnitude levels. The nominal peer LU was 6908 DS0; the engine's
finite-window RMS estimate varied (e.g. 7020 DS0) because TRN2u's inner and
outer pairs are not exactly equally represented in a finite training
window. The small amplitude error put these points into adjacent µ-law
cells. This was not a different V.34 convolutional state machine.

### Direct grid evidence

Retain a candidate LU only from the successfully trained second TRN1u:
at least 252 of the last 256 **raw** samples must have a single exact
nonzero G.711 magnitude, including at least 32 of each polarity. Require
at least 256 raw TRN2u samples with ≥98% membership in the two G.711
reconstruction levels predicted by that LU (inner LU/sqrt(5), outer
3*LU/sqrt(5)); each must account for at least one eighth. Otherwise use the
existing RMS-based design unchanged. This test is part of the opt-in
Sippymodem compatibility profile, not unconditional analogue/gain
calibration. The digital receiver's equalizer retains its actual
normalization and applies the design-unit conversion already present.
No changes to trellis transitions, CPd rate, B1u threshold or line error
flags.

Peer TRN1u LU measured 6908 on µ-law (TRN2u clusters 3132/9340) and 7040
on A-law (3136/9472). All four final offline calls with the wider trellis
at 56,000/48,000, LAPM/V.42bis, delivered independently generated
262,144 bytes in **each** direction, exactly (2 MiB aggregate).
B1u locked with all ones. Both roles had already been qualified at
16 states; these calls specifically validate the digital receiver
selecting the wider trellis from CPd. Live localhost SIP PCMU with
64-state selection carried 131,072 bytes each way in 23.452 s, clean
hangup. No physical/WAN claim.

Unit checks cover confirmed raw clusters, insufficient count, missing
LU, corrupted samples and one-level-only input. Existing full startup,
core and Phase 3 fixture/modelled-loop suites run independently of the
external peer; the compatibility core test guards the optional path.

Final 16-state controls still negotiated PCM 56,000/48,000 and transferred
64 KiB each way on both laws. The final 64-state A-law live SIP call
explicitly logged trellis=64, DRN 19, zero B1u errors and transferred
262,144 bytes each way exactly in 46.938 s (44.68 kbit/s simultaneous
payload goodput), followed by clean ATH. Together with the PCMU live
test, 768 KiB exact over actual SIP. Full default startup suite logged
77 PASS rows; default/compatibility core, spec and physical-capture
Phase 3 line-model regression all exited zero.

### Sustained SIP and packet-loss qualification

The independent Sippymodem SIP receiver was instrumented to discard a
single accepted 172-byte RTP datagram (12-byte header, 160 G.711
samples) on a marker created during the payload transfer. This is an
actual UDP receive loss, not a forced DSP state change. With v90modem
as the digital answerer and the 64-state CPd selection, the following
full-rate (56,000 down / 48,000 up) LAPM, uncompressed calls completed:

| Law | Simultaneous bytes each way | Payload seconds | Recovery |
| --- | ---: | ---: | --- |
| PCMA | 262,144 | 47.129 | 160 concealed samples; no PHY retrain |
| PCMU | 131,072 | 23.812 | 160 concealed samples; no PHY retrain |
| PCMA | 65,536 | 12.134 | 160 concealed samples; no PHY retrain |
| PCMA (same processes, redial) | 65,536 | 12.151 | 160 concealed samples; no PHY retrain |

Every byte matched in both directions; all four calls hung up normally.
The reverse direction (v90modem analogue caller, peer digital CPd
selection, PCMU) also passed 131,072 bytes each way in 26.445 seconds.
The actual dropped RTP packet caused a §9.8 rate renegotiation, which
returned to 48,000 upstream and 56,000 downstream. The later renegotiation
during ATH is not counted as payload loss recovery. Rate reports during
the entire payload phase confirmed no fallback. The peer's CPd in the
reverse test was not a 64-state choice.

Use `tools/v91_sippy_sip_test.py --mode v92 --caller sippy --trellis 64
--law PCMA --drop --drop-after 2 --size 65536 --calls 2` with distinct
loopback ports, a fresh output directory, and the appropriate executable
paths. The drop switch requires a separately instrumented Sippymodem as
described in the V.91 conformance audit; a plain peer intentionally fails
the loss verification even if the traffic itself is exact. The harness
now checks the negotiated trellis, actual B1u lock, LAPM/no compression,
online PCM rates and actual drop/concealment log evidence. V.91 still
works with the same fixture (64,000 both ways, 65,536 bytes each way).
No hardware or analogue-loop claim; no production changes.

Two additional tests with the final harness checked loss direction and
trellis selection separately: PCMA analogue v90modem caller, 65,536
bytes each way in 15.039 s, and PCMU digital v90modem selecting 32
states, 65,536 each way in 11.731 s. Both logged the actual lost RTP
packet, 160 concealed samples, stable online 56,000/48,000 and clean
hangup. A rebuilt, uninstrumented peer with the same 64-state PCMU
configuration passed 65,536 each way in 11.830 s; its negative control
with `--drop` and no fixture correctly failed after an otherwise
exact transfer. This prevents clean runs from being counted as loss tests.

The PCMU 64-state endurance call passed **2,097,152 bytes in each
direction** in 373.860 seconds (6 min 13.860 s of payload, 44,876 bit/s
simultaneous goodput per direction). All 375 one-second online rate
reports were 48,000 transmit / 56,000 receive on the analogue peer;
zero RTP-concealed samples, zero V.92 upstream rejected frames in each
10-second receiver report, no rate renegotiations or retrains, and
clean ATH. This used the instrumented peer with the drop marker absent
throughout; a separate clean rebuild and negative control established
that the fixture cannot silently manufacture a packet-loss result.
The final test scripts and direct byte comparisons cover 5.625 MiB of
V.92 data across nine successful calls, excluding negative controls.

### True sample insertion/deletion compared with length-preserving fill

A packet lost with concealment is not equivalent to a shortened receive
stream. On a separate offline, sample-clocked path against the same
independent Sippymodem peer, the software digital receiver selected
64-state DRN 19 (48,000 upstream, 56,000 downstream, LAPM/V.42bis).
A 240-sample upstream FIFO supplied headroom for edits; both ends
continued consuming/emitting exactly 80 samples per iteration.
At receive sample 161,920 (20.240 s of call audio, roughly three seconds
after both terminals entered data mode), exactly one edit was made to
the upstream FIFO while payload was flowing. The contemporaneous
pre-edit transmit tap and post-edit receive tap were retained; replaying
the declared edit on the padded source reproduced the entire consumed
stream byte-for-byte, including the new sample offset. The existing
`tools/inject_sample_slips.py --lose/--conceal` independently reproduced
the 160-sample packet cases in both laws. The ±1 cases edit the first
sample of the next block, rather than the previous block's last sample
as the replay script's clock-slip switch does.

| Edit at receiver | Net sample offset | µ-law §9.8 negotiations | A-law §9.8 negotiations |
| --- | ---: | ---: | ---: |
| None | 0 | 0 | 0 |
| Replace 160 with G.711 silence | 0 | 1 | 0 |
| Remove 160 | -160 | 1 | 1 |
| Remove 168 (14 twelve-symbol frames) | -168 | 0 | 0 |
| Remove 1 | -1 | 1 | 1 |
| Duplicate 1 | +1 | 1 | 1 |

All twelve cases delivered **262,144 bytes each direction exactly**:
6 MiB total, no false connection or fallback; all seven in-call
renegotiations returned to 56,000/48,000, again with a decoded B1u
lock at correlation 1.000000. Each of the non-frame-aligned length
edits rejected 563–571 upstream frames before §9.8 recovered the
receiver; after recovery the ten-second reports showed zero rejected
frames. The 168-sample deletion instead left the frame phase coherent
and cost only one rejected frame in the µ-law call. This is specific
to the measured edit/peer and is NOT a claim that all frame-aligned
losses are harmless. The length-preserving fill's µ-law call also
renegotiated despite its unchanged sample count; on A-law it did not.

The whole-payload exact comparison includes bytes before and after
the edit, not just a CONNECT indication. These tests quantify true
stream-length changes versus erasures, not RTP jitter-buffer recovery;
the FIFO is an offline test fixture and does not modify a real media
path. No code changes to the modem or production ATA are required by
these results. A useful next stress case is repeated slips during a
long call, and a real bearer test should prove both intended SIP legs
and matching RTP before attributing failures to the DSP.
