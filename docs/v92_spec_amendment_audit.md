# V.92 specification and amendment audit

Checked 2026-09-08 against the local sources, in precedence order:

- [V.92 (11/2000)](../ITU%20Docs/T-REC-V.92-200011-I!!PDF-E.pdf).
- [Amendment 1 (07/2001)](../ITU%20Docs/T-REC-V.92-200107-I!Amd1!PDF-E.pdf).
- [Amendment 2 (03/2002)](../ITU%20Docs/T-REC-V.92-200203-I!Amd2!PDF-E.pdf).
- [Corrigendum 1 (07/2003)](../ITU%20Docs/T-REC-V.92-200307-I!Cor1!PDF-E.pdf).

Corrigendum 1 explicitly supersedes Amendment 1's 9.10.1 and Figure 20.
The CRC cross-reference was checked against V.34 (10/1996), 10.1.2.3.2,
including Figure 14. This is a source-level and modeled-waveform audit, not
an assertion of hardware interoperability or complete V.92 conformance.

## Implemented corrections

### SCR: Amendment 1 item 5, replacement 8.6.6

The digital transmitter sent absolute GPC scrambler output in SCR. The
amended procedure requires differential encoding, preserving the final
Jp-prime sign and continuing the existing scrambler. `V90_TX_SCR` in
`v90.c` now does that. U_INFO, G.711 codewords and the six-symbol termination
boundary retain their existing definitions.

`test_spec_scr()` in `v92_startup_test.c` observes transmitted Jp/Jp-prime
signs, reconstructs the scrambler history independently, and grades the next
96 SCR codewords on both laws. It fails on the old absolute-sign transmitter.
The analogue startup receiver currently does not grade SCR's scrambled-one
content; coupled startup alone could not reveal this defect.

### Control CRCs: base 8.5.1, 8.7 and 8.8, V.34 10.1.2.3.2

`v92_cp_rx.c` and `v92_phase4_decode.c` previously passed sync and start bits
through the CRC generator. The referenced V.34 procedure excludes them.
Both codecs now cover only the information words; omitted optional CPd
sections still preserve the 17-bit word cadence. This corrects analogue
CPt/CPu/CPus/SUVu transmission and digital reception, and digital CPd/SUVd
transmission and analogue reception. Existing V.90 CP, V.92 Ja, Jd and Jp
CRC code already excludes framing bits and was left unchanged.

The independent test uses a left-shifting 0x1021 polynomial register and
reflects the remainder for transmission, rather than calling the production
CRC helper. Coverage includes both acknowledgements, 2/4/8-point short-frame
alignment, CPt and CPu with one through six constellation sets and separate
codec masks, mandatory CPd, and all eight CPd optional-section combinations.
The former encoder and decoder agreed with each other and passed round-trip
tests despite being wrong on the wire. The old CRC fails the new oracle.

### SUVd reserved bits: Amendment 1 item 4, replacement Table 31

The digital encoder emits zero in bits 19:31. The analogue decoder now
reports nonzero reserved bits diagnostically without treating them as a
reason to reject a CRC-valid frame: the table says the receiver does not
interpret them. These bits still participate in the CRC. The regression
first corrupts one without updating CRC (rejected), then supplies its correct
CRC (accepted, with `reserved_ok=false`). Other message decoders still need
a separate review of their reserved-field acceptance rules.

## Amendment coverage and remaining work

| Source | Requirement | Implementation evidence or remaining gap |
| --- | --- | --- |
| Amd.1 item 1, Table 18 | PCM INFO1a filter capacities; 276-symbol MD units; reserved ones in 40:49 | `prepare_v90_info1a()` selects Table 18 after mutual capability, emits the baseline filter capabilities and reserved ones. `modem_engine.c` converts MD with 276. Startup tests cover the selection and MD receiver gating. Analogue MD generation remains zero-only. |
| Amd.1 item 2, Table 19 | V.34 upstream during short Phase 2 uses 35 ms MD units and -512 in 40:49 | The short-phase analyzer is offline. No complete live short-start analogue/digital session is established; do not apply Table 18's 276-symbol unit indiscriminately to Table 19. |
| Amd.1 item 3, 8.7.6 | TRN2u resets scrambler except second TRN2u of a silent renegotiation; context-specific differential seed | `v92_trn2u_tx_start_context()`: INITIAL (reset, E1u sign), RENEG_FIRST (reset, zero), RENEG_SECOND (scrambler continues through E2u, E2u sign). `test_spec_trn2u_contexts()` grades the transmitted signs against an independent GPA/differential model, with the reset-at-the-wrong-place control disagreeing. |
| Amd.1 item 4, Table 31 | Silent-period request at bit 32, CPu acknowledgement at 33, reserved receive behavior | Codec supports both fields; reserved acceptance fixed here. Digital initial startup requests no silence. Analogue controller explicitly rejects a silence request; renegotiation remains absent. |
| Amd.1 item 5, 8.6.6 | Differential SCR with Jp-prime continuity | Fixed and independently waveform-tested here. |
| Amd.1 item 6, 9.11 | drn=0 cleardown in CPt/CPu/CPus/CPd, acknowledgement and role-dependent waits, no silence request | `v92_rn.c`: cleardown through 9.8 or 9.9 from either role, silence refused to its initiator, initiator on-hook on the acknowledged CP or 100 ms + RTD, responder 100 ms + RTD/2 after its acknowledged CP -- graded in `v92_rn_test` (1122 T against 1120 minimum; 1266 T against 1440 maximum). Also through the real Phase 4 of both sides: `v90_v92_request_cleardown()` / a CPu with drn=0 in `v90.c`, `v92a_config_t.cleardown` / a CPd with drn=0 in `v92_analogue_phase4.c` (which rejected drn=0 as an unsupported profile, and whose `v90_analogue_phase4_init()` rejected a drn=0 CP's K). `test_cleardown_pair()`: both initiators, both laws, no E or B1, both on-hook. The engine now runs data-mode `ATH` through 9.8; see below. |
| Amd.1 item 7, Table 32 | MH sequence fields, denial reasons and reserved codes | `v92_mh.c` codec + framer, graded by an independent CRC oracle in `v92_mh_test` (every signal x info, every single-bit error, undefined signal ignored, reserved info flagged not rejected). Not yet wired to the INFO-modulation line signals. |
| Amd.1 items 8/9, 9.10.1/Figure 20 | MH transition timing | Superseded by Cor.1; do not implement the earlier unconditional optional-Tone-RT rule. |
| Amd.2, new 9.10.3 | Suspend and resume error correction; preserve original V.42 C/R roles; no new XID or link establishment | `v42_suspend()`/`v42_resume()` in vendored SpanDSP, `ds_suspend_link()`/`ds_resume_link()` in `data_stack.h`. Timer frozen in ms (rescaled to the new rate), cut-off frame discarded both ends, immediate RR/RNR P=1 checkpoint if I-frames are outstanding. `v42_link_test`: 30 s clocked hold with noise, resume 9600->4800 and 4800->28800, byte-exact, one XID, worst 296 ms to data; the same test with suspend removed disconnects. Not yet called by the engine. |
| Cor.1 item 1, 9.7.1.2 | Digital retrain response: qualified Tone A, silence, Tone B; distinguish MH signals from a reversal | On a call that selected V.92 the engine never answered a retrain: the response was gated on `!g_v92_active` and the V.34 receiver's watcher does not see a PCM upstream. `v92_tone_a.c` detects >50 ms of Tone A on the PCM upstream (Phase 3, 4 and data) and the engine answers with the 70 ms silence / Tone B restart, carrying the call's INFO0 results across it (the retrain omits INFO0; the restart cleared them, which would have demoted the call to V.90). `v92_tone_a_test`: detected 51-67 ms after onset in both laws and under a -20 dB echo, not for 40 ms, nor over 10 s each of TRN2u, random PCM and upstream data. MH discrimination: `v92_mh_retrain_test`. No recording here replays as a V.92 call, so the engine path is not exercised end to end. |
| Cor.1 item 2, 9.10.1 | Initiator sends silence then Tone RT; skip RT only if peer RT was detected during silence; finish each MH sequence | `v92_mh_ctrl_t`: 70 ms silence, RT >= 50 ms (20 after an MH), skip only on peer RT during the silence, every transition deferred to a sequence boundary. Tested: Cor.1 skip, and every MH run in every scenario is a multiple of 40 bits. |
| Cor.1 item 3, 9.10.2.1 | Physical-role reversal preserves negotiated link-layer state | Satisfied by construction if the engine resumes rather than re-initialises: the C/R addresses are fixed at `ds_init_v42*()`, and `ds_resume_link()` does not touch them. Documented in `data_stack.h`. |
| Cor.1 item 4, Figure 20 | Corrected MH request/acknowledgement timing | Procedure-level: Figures 20-24, 9.10.1.1's 2 s + round-trip timeout, responder retrain discrimination, T1, and on-hold exit to Phase 1 run two controllers against each other over a delayed 600 bit/s line in `v92_mh_test` (in `make test`). Waveform level and engine integration still open. |

## Verification for this change

- `./v92_startup_test --spec-only`: passes the independent CRC, reserved-bit
  and SCR tests. Each actual wire defect was reproduced before its fix.
- `./v92_startup_test --core-only`: all six core pairs pass (both laws,
  zero/measured DIL, first-CPd erasure), including payload checks.
- `./vpcm_loopback_test --all-tests`: passes.
- `./v92_proc_eval_test`: passes the offline clause 9.2 evaluation suite.
- Full `./v92_startup_test`: still fails in the 48 kHz PCMU zero-DIL audio
  case at the analogue Phase-4 DATA assertion. This was already reproduced
  before these changes and remains unresolved. The source/bitstream fixes
  do not establish analogue audio convergence.

The immediate physical-bearer gap remains the adaptive analogue receiver.
The next protocol audit should cover 9.6 failure/recovery and 9.7 retrain,
then add 9.8/9.9 renegotiation and parameter exchange before connecting
9.11 cleardown or 9.10 modem-on-hold to a live session. The modem-on-hold
work must include the link layer from the outset, per Amd.2 and Cor.1.

## Follow-up: 16 kHz analogue baseline

The analogue default and audio startup matrix now use 16 kHz, with direct
8-to-16 kHz network-DAC reconstruction. The reconstruction/chunk checks pass;
the PCMU zero-DIL audio startup still fails at the analogue Phase-4 DATA
assertion. The historical 48 kHz result above is retained as the audit's
baseline evidence, not the current configured audio rate.

## Follow-up: modem-on-hold controller (2026-10-03)

`v92_mh.c` implements 8.9.2 (Table 32 per Amd.1, Tables 33/34) and the
9.10.1/9.10.2 transactions per Cor.1, as a controller with no audio: it takes
detector states (peer RT, silence, ANSam, Tone B reversal, QC/CM) and MH
bits, and reports what to transmit and an action FIFO (`SUSPEND_LINK`,
`ON_HOLD`, `PHASE1_ANSWER`, `PHASE1_CALL`, `RETRAIN`, `DISCONNECT`).

One interpretation is fixed in one place: Table 32/33's 4-bit entries are
read as numbers with the lower-numbered bit least significant, the reading
under which Table 33 is monotonic and every signal code is odd.  No foreign
MH capture exists to confirm it.

Still open: modulating/demodulating MH on the INFO channel and RT in the
engine, connecting the controller's `SUSPEND_LINK` to `ds_suspend_link()` and
Phase 1-4 completion after a hold to `ds_resume_link()`,
the null-CM/JM cleardown from on-hold (flagged as `null_cm`), and 9.11's
drn=0 cleardown.

## Follow-up: engine integration (2026-10-03)

`modem_engine.c` drives the controller through `v92_mh_line` when
`ME_V92_MH=1`, on the digital side of a call whose INFO0s were mutually
V.92.  Receive: every codeword goes to the MH demodulator first; once a
transaction starts, MH owns the line.  Transmit: MH supplies the codewords
while engaged.  Actions: `SUSPEND_LINK` -> `ds_suspend_link()`;
`PHASE1_ANSWER`/`PHASE1_CALL` and the on-hold state -> V.8 restarted in the
same SIP call, with `data_stack_start_online()` resuming the suspended link;
`RETRAIN` -> `restart_v90_phase2_locked()`; `DISCONNECT` -> hangup.

Not established: any of it against a real V.92 modem.  A Tone RT that is a
retrain is recognised by the peer's first Tone A reversal; Phase 2 is then
re-armed past it and the MH layer answers it per V.34 11.2.1.1.3 (Tone B
reversal 40 ms later) before V.34 takes over at the 11.2.1.1.4 silence --
`v92_mh_retrain_test`, 6/6, ~400 ms faster than the old hand-over.  Short Phase 1
(QC) after a hold is not used; reconnection runs full V.8.

## Follow-up: fast reconnect with the optional Tone RT skip

Cor.1 9.10.1's optional RT skip applies to MHfrr as well as MHreq and
MHclrd. The skip branch sent MHfrr in `INIT_SEND`, whose only exit was the
2 s + round-trip timeout; it never accepted ANSam. It now enters
`INIT_AWAIT_ANSAM`, like the normal RT-bearing path, and requires 1 s of
ANSam before requesting Phase 1 per 9.10.2.3.

`v92_mh_test` reproduces the wrong-state assertion before the fix and passes
all four combinations of early/normal peer RT and skip enabled/disabled
afterwards, over a 60 ms one-way delayed 600 bit/s line. Each case verifies
Phase 1 at both endpoints, at least 1 s of received ANSam, no initiator
retrain, and complete 40-bit transmitted sequences. `v92_mh_line_test` and
all six law/delay cases of `v92_mh_retrain_test` also pass. These are offline
controller/waveform checks, not external-modem interoperability evidence.

## Follow-up: T1 also bounds the repeated-MHack interval

V.92 9.10.2.1 starts T1 at the end of the first MHack, not at entry into
ANSam. The controller previously enforced expiry only in `ON_HOLD` (the
ANSam state), so continued MHreq could keep it sending MHack indefinitely.
It now checks T1 while sending MHack as well, and completes the open
40-bit sequence before disconnecting, as required by Cor.1 9.10.1.

`v92_mh_test` checks the 10 s, 20 s and 960 s grants one millisecond before
and at expiry, including a repeated MHreq and a partially transmitted
MHack. It also checks that the no-limit code remains active after 1000 s.
A separate two-controller test keeps transmitting MHreq over the 60 ms
one-way delayed 600 bit/s line: the responder disconnects within one
sequence (67 ms) of its 10 s deadline, without ever entering ANSam. The
new boundary test fails before the fix. All three `v92_mh*` tests pass via
`tools/run_tests.py`; this remains offline, not hardware validation.

## Follow-up: 9.8 / 9.9 / 9.11 procedure controller (2026-10-03)

`v92_rn.c` runs rate renegotiation, fast parameter exchange and cleardown
for both roles at the level of units on the line (R signals, TRN, SUV, CP,
E, FB1, B1) and received events, with the 9.6 Phase 4 exchange as the
shared core.  `v92_rn_test` (in `make test`) runs a digital and an analogue
controller against each other over a delayed line and grades each modem's
actual sequence: Figures 15-19 (including both silent-period variants and
Figure 18's analogue-requested silence), FPE from each side, cleardown via
each procedure with Amd.1's waits, 9.6.1.1.3's CP repetition when a CPd is
lost, and 9.9.1.1.2's FPE initiator following a peer's Ru.  Two defects the
figures caught on the first run: a CP sent with no SUV before it (9.8.1.1.2
requires TRN2d "followed by SUVd sequences"), and E sent without ever having
transmitted an acknowledged frame (9.6.x.1.4).

Not done: signal generation and detection for Rd/Ru/Rf/RM/Rt, frame
encoding through the existing codecs, data-frame-boundary alignment, the
Amd.1 item 3 TRN2u differential-encoder seed for the second TRN2u of a
silent renegotiation, and any engine integration -- V.92 data mode itself is
not reached live.

## Follow-up: repeated CPs cannot renew the cleardown deadline

Amd.1 item 6 (9.11) gives the cleardown responder a wait of 100 ms plus
half the round-trip delay after its acknowledged CP. If the first received
peer CP arrives late, 9.6.1.1.3 / 9.6.2.1.3 may already have put the local
transmitter into repeated-CP mode. When that late CP carries drn=0, the
controller used to move `disconnect_at` forward on every acknowledged CP:
at the test's 80 ms round trip, each 300T digital / 450T analogue CP renewed
a 1120T wait indefinitely. The deadline is now armed only once.

`v92_rn_test` drives both roles through the FPE R/bar and SUV exchange,
receives an unacknowledged SUV after the 100 ms + round-trip threshold,
then receives a late drn=0 CP. It requires two subsequent acknowledged
CPs to leave the deadline unchanged, no disconnect one symbol before it,
and exactly one disconnect action at it. This assertion fails before the
fix. The complete `v92_rn_test` and all three modem-on-hold suites pass
through `tools/run_tests.py`. This procedure-level test does not establish
live integration or external-modem interoperability.

## Follow-up: silent renegotiation must send its own acknowledged SUV

V.92 9.8.1.1.3 and 9.8.2.1.4 require transmitting SUV sequences with bit
33 set before E and the silent interval / second TRN2u. If a peer SUV with
bit 33 set, or a peer E, arrived before the local controller entered
`SUV_ACK`, the controller skipped its own acknowledged SUV and sent E
immediately. Entry into `SUV_ACK` now clears the phase-local `suv_sent`
flag, and E requires a completed local SUV from that phase. Peer
acknowledgements remain durable, so the correction does not wait for a
second peer acknowledgement.

`v92_rn_test` covers 12 cases: both roles, silence requested locally / by
the peer / by both, and early acknowledgement by SUV or E. Each follows
the transmitted R/bar/TRN/SUV units, requires a complete local SUV with
bit 33 set and the correct local bit 32, then permits E. The regression
fails on the original code. All existing rate-renegotiation figures and
the three modem-on-hold suites still pass via `tools/run_tests.py`.
These are procedure-level tests, not live or foreign-modem validation.

## Wired slmodemd checks of f8d32c64 (vmhost CT117 / CT100)

Built committed `f8d32c64` in an isolated CT117 worktree with its vendored
SpanDSP and pjproject, without the pending Mac or CT117 DSP/engine edits.
Linux `sip_v90_modem` SHA-256:
`67d11b4a9f0c64122b3cb957c8d607ce93dac2934f87d0e7988ef0255c0b3b41`.
The four `v92_rn_test` / `v92_mh*` suites pass on that Linux build too.
CT100 used `slmodemd_map`, `SLM_V92_PCM_UPSTREAM=1`,
`DM_V92EC_BYPASS=1`, frozen transmit timing 0, and the prescribed sinc
resamplers / 0.25 headroom. Our server used `ME_V92_PCM_UPSTREAM=1`,
PCMU and `AT+PQC=0`. Calls originated from slmodemd on wired vmhost,
6003 to 6002; no modem processes were active before the runs or left after.

Two fresh baseline calls (the second with `ME_V92_MH=1`) both selected
V.92 PCM upstream and reached **53333 downstream / 36000 upstream**.
Both needed one startup retrain: Tone A at **21.460 s**, then B1u and DATA
at **39.751 / 39.748 s**. Thus these are data-path passes, not clean-start
passes. Numbered payload began only after CONNECT, at the 80 s harness
boundary:

| call | received at slmodemd DTE | received at our DTE |
|---|---:|---:|
| baseline | 23300 lines, 0..23299 | 23300 lines, 0..23299 |
| MH detection armed | 23100 lines, 0..23099 | 23150 lines, 0..23149 |

All four received streams have zero sequence discontinuities and zero
malformed payload-prefixed lines. Counts differ because the writers are
independently wall-clock bounded; this is numbered-line validation, not a
binary-throughput benchmark or proof of delivery of an unrecorded sender
tail. Both calls log **zero upstream rejected frames** through 90 s of
data, nearest-level RMS about **24 DS0** after settling. Receive RTP traces
contain **6840 / 6830 packets**, no missing packets, nonunit sequence deltas
or non-160 timestamp deltas.

A third, payload-free call provoked `ME_V92_MH_INITIATE=frr` 20 s after
DATA. MH engaged at **59.740 s**, suspended V.42 and transmitted MHfrr.
Replaying **our own transmit tap** through the opposite-role MH receiver
accepts **32 CRC-valid MHfrr frames**, first by tap time **60.280 s**.
This confirms local frame emission, not foreign receiver acceptance.
The peer did not return ANSam; our controller took its retrain path at
**62.440 s**, and the peer eventually linked V.34 **21600/31200**, then
**21600/21600**. **Fast reconnect failed**; no Phase-1 restart caused by
received ANSam or retained-V.92 reconnect was established. This call's
5620 received RTP packets also have no sequence/timestamp gaps. Do not
attribute the failure to the peer without comparing the transmitted
waveform at its DSP input and confirming its MH capability/configuration.

The optional-tone-skip and T1 changes remain covered by offline regressions;
this live MHfrr call did not exercise either special boundary. The §9.8 /
§9.11 `v92_rn` controller is still not wired into the engine, so these calls
cannot validate its new ordering/deadline fixes against slmodemd.

Disposable provenance: `artifacts/v92-spec-slm-f8d32c64/` locally,
`/root/qc/spec-f8d-*` in CT117 and `/tmp/qc-spec-f8d-*` on vmhost. The local
bundle contains server/peer logs, DS0/RTP taps, DTE captures, the bounded
runner, transmit-tap probe and `summary.json`. No new regression fixture
was retained. The runner gated payload on CONNECT, used PID/exact-name
cleanup, and finished each call before grading it.

## Follow-up: MOH silence and minimum RT must use the transmit clock

The saved `spec-f8d-mhfrr` **transmit tap** contains exactly **480 silent
samples (60 ms)** at samples 477760..478239, followed by Tone B. Cor.1
9.10.1 requires 70 ± 5 ms. The MH controller counted the current RX block
before that block's TX callback had emitted any silence, so its 70 ms
receive-clock interval did not produce 70 ms on the wire. Controller-only
and TX-before-RX loopbacks had not checked the emitted duration.

The waveform front end now selects an explicit TX-sample clock for the
initial silence and the minimum Tone RT duration. It emits exactly **560
silent samples**, switches to RT within the TX callback at that boundary,
and cannot finish the initial RT until **400 tone samples** have left.
The receive clock continues to drive detector qualifications and response
timeouts. This changes generated MH signalling only; DS0 byte counts,
callback sizes and normal G.711 forwarding are unchanged. Controller-only
users retain their tick-clock interface.

`v92_mh_line_test` first fails on the original implementation, then checks
both callback orders with chunks of **1, 37, 160 and 320 samples**. It
asserts all first 560 samples are silent, sample 560 begins RT, and even
an early qualified peer RT cannot release our tone after 399 samples;
400 transmitted tone samples permit the transition. The four `v92_rn` /
`v92_mh*` suites pass on macOS and on the isolated CT117 Linux build.
This fixes a measured conformance defect; it does not by itself establish
that the foreign peer accepts our MOH procedure.

The patched Linux binary (SHA-256
`bcb49335cf86e2e57dfa24005f2b15f8730ad7cac506a4cadd6a1793ec87179e`)
was retried against slmodemd on the same wired rig. Its `spec-wirefixed-mhfrr`
TX tap now measures **560 silent samples (70 ms)** at 477760..478319,
versus the original 480. Nevertheless, **MHfrr reconnection still fails**:
no ANSam, then retrain and V.34 fallback. A diagnostic receiver accepts
**32 CRC-valid MHfrr frames from our DS0 tap**, and **33 CRC-valid MHfrr
frames from the peer's actual 9600 Hz DSP-input tap**, using offline
linear interpolation to the diagnostic receiver's 8 kHz clock. Thus
transport through the resampler is not destroying all the control frames.
This is our receiver grading both taps, not proof that slmodemd's receiver
accepts their modulation, CRC or timing. The peer log reports `REMOTE
RETRAIN - Energy Drop detected` and takes ordinary Phase 2 rather than
logging an MH message. Its MH entry/configuration and native INFO receiver
still need investigation; no peer patch was made to force acceptance.
Provenance is in the same disposable artifact bundle, including
`wirefixed-mh-tap-probes.log` and the saved native DSP taps.

## Follow-up: the R signals (2026-10-03)

- **RM / RM' (8.7.4, Tables 25/26)**: `v92_upstream_rm_ki()` builds the Ki
  patterns from the data-mode moduli; `v92_upstream_wave_encode_ki()` /
  `_decode_ki()` are the waveform path from the modulus encoder on (split
  out of the data-frame functions, which now call them).  Table 25's last
  row prints "u11 = 0" and is read as K11 = 0.  `test_v92_upstream_rm()`:
  data, 32 RM, 2 RM', data, through the trellis and precoder/prefilter --
  every frame classified as itself, data either side bit-exact.
- **Rf / R-bar-f (8.8.4)**: `v92_rf_ucodes()` takes each data frame
  interval's highest Ucode from the CPu, `v92_rf_codewords()` signs them
  + + - - (bar - - + +).
- **Detection**: `v92_rsig_rx` locks a period-6 (Rd/Rt/Ru) or period-4 (Rf)
  sign pattern and reports the bar as a sustained half-period shift -- the
  events `v92_rn` consumes.  `v92_rsig_test`: both laws, the bar to the exact
  symbol at 24 start offsets, nothing from 200000 random symbols, no false
  bar from data after a lock.  RM is recognised in the Ki domain instead.

Still not connected: these generators and detectors to `v92_rn`'s units and
events, or any of it to the engine.

MD (8.5.3) is V.34 10.1.3.5's manufacturer-defined signal: an analogue
modem that always declares a zero-length MD is conformant, so "analogue MD
generation remains zero-only" is not a gap.  The digital side's handling of
a peer's non-zero MD is covered by the startup tests.

## Data-mode ATH uses V.92 §9.11 cleardown

For an established PCM-upstream call, `ATH` now opens a §9.8 exchange on
its next data-frame boundary. The digital modem starts with Rd and sends
CPd with drn=0; the analogue modem starts with Ru and sends the short
CPus with drn=0 (Table 24). The digital modem now honors drn=0 on either
CPu or CPus. Previously CPus with drn=0 was decoded but treated as an
unchanged-rate renegotiation, and the digital endpoint waited for S10
instead of acknowledging cleardown. The peer sends an acknowledged CP and waits 100 ms plus half the round
trip after that CP. The initiator releases on a valid acknowledged CP or
100 ms plus a round trip after its own CP. Repeated CPs cannot postpone the
release deadline. Neither direction enters E or B1 during cleardown.

If the peer never completes the exchange, a local ATH still disconnects
rather than retraining. Aside from earlier line-loss or exchange timeouts,
there is an 8 s local guard. A second ATH still disconnects immediately.

Engine pairs completed 4/4 ATH exchanges (both initiators in µ-law and
A-law, with an 80 ms simulated round trip on A-law). From ATH to the last
modem's release took 2.32–2.44 s. Both DTEs received the payload before
ATH. Only the remote DTE got NO CARRIER. With the peer's upstream muted
and S10 disabled, the digital initiator released at the unanswered-exchange
timeout rather than retraining. These are engine tests, not qualification
against foreign modems or a live SIP BYE timing test. This path uses the
native datapumps, not the standalone `v92_rn` controller or §9.9 FPE.
