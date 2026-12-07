# V.92 Quick Connect: short Phase 1 and short Phase 2

Reference: `ITU Docs/T-REC-V.92-200011-I!!PDF-E.pdf`, 8.2.5 (TONEq), 8.3.1
(ANSpcm), 8.3.6 (QTS), Tables 2-5, 9.2.4 (answer modem is digital modem),
9.2.5 (ODP/ADP bypass); V.250 6.8.7/6.8.8 (`+PQC`, `+PSS`).

`+PQC` (V.250 6.8.7) selects what is on: **0** short Phase 1 and 2, **1**
short Phase 1, **2** short Phase 2, **3** neither (the factory value, because
no foreign peer has been qualified). `+PSS=2` forces the full startup. Both
need V.92 on offer (`AT+MS=V92`).

## Short Phase 1: what is implemented

The **digital modem answering a V.8 call** (clause 9.2.4.1), with `+PQC` 0 or
1. It needs the digital V.90/V.92 role and a G.711 bearer.

The chain, in `v92_qc.c` (a pure codeword-in/codeword-out module) and driven
from `modem_engine.c`:

1. V.8 decodes the caller's QC1a while ANSam is still playing. spandsp's
   `v8.c` reports a new `V8_STATUS_V92_QUICK_CONNECT` the moment that frame
   completes (QC1a is followed by CM, but the 9.2.4.1 response does not wait
   for it), gated by the new `v8_parms.v92_quick_connect`.
2. The engine stops feeding V.8 and `v92_qc_t` owns the line:
   QCA1d (Table 5: 70 bits, V.21(H), P = our LAPM offer, LM = ANSpcm level),
   75 ms silence, QTS (128 x 6 symbols at the UQTS the caller's WXYZ selected,
   Table 2), QTS\ (8 x 6), then ANSpcm (Tables 6-10, -12 dBm0) until TONEq.
3. TONEq (980 Hz, 50 ms of 10 ms blocks holding at least 70 % of their energy
   in the 980 Hz bin and at least about -38 dBm0) stops ANSpcm; 75 ms of
   silence follows (600 codewords exactly: the module returns the short
   count, so the silence is not rounded up to an RTP frame), and the engine
   enters Phase 2 as if V.8 had just reported V.90/V.34 (the V.8 result
   handler is called with a synthetic result carrying the caller's QC octet,
   so INFO0d still advertises V.92).
4. No TONEq within 2 s of the end of QCA1d (9.2.4.3): the engine restarts V.8
   (ANSam). A second QC1a on the same call is not answered.

Frame alignment (8.3.6): the first QTS codeword is frame interval 0 and the
digital modem keeps that alignment. `v90_set_tx_frame_phase()` tells the Phase
3 generator which interval each codeword is in, and Sd (whose first symbol is
+W) waits for interval 0.

`make` builds `v92_qc_test` (each signal against the decoders already
validated on captures: strict QCA1d on V.21(H), `v92_detect_qts_sequence`,
`v92_anspcm_table_decode`, TONEq detection, the 2 s limit, Sd alignment) and
`v92_qc_engine_test`, which runs the whole answering engine against a scripted
analogue modem in both laws, with TONEq, without TONEq, and with `+PQC=3`
(the QC1a must be ignored). Both are in `tests/fast.list`.

## Short Phase 1, analogue caller (9.2.1.1, 9.2.1.3)

With `+PQC` 0 or 1 and the analogue role (`ME_V90_ROLE=analogue`), V.8's
caller sends QC1a (Table 2: analogue, QC, P = our LAPM offer, WXYZ = 0101, so
UQTS 70) ahead of CM. When QCA1d (Table 5) comes back, V.8 reports it and the
engine stops CM and goes silent (`v92_qca_t`): once ANSpcm has been heard for
1 s it sends TONEq (980 Hz) for as long as ANSpcm lasts; when ANSpcm has gone
(three 10 ms blocks without it; its phase reversals smear one or two), 75 ms of
silence, then Phase 2 as the analogue role starts it after V.8, with the
received-audio history kept for the digital modem's early INFO0d. No ANSpcm
within 6 s of QCA1d returns to V.8.

The one trap: a digital answerer that has Quick Connect off still answers a
QC1a with the older V.8-embedded QCA octet, ahead of its JM. V.8 therefore
reports QCA1d only when the carrier drops after it (Table 5 ends in ten ONEs
and then silence, 9.2.4.1); a JM preamble following cancels it.

Between two of our engines the whole of Quick Connect (short Phase 1 and 2)
now runs: `engine_pair_test ... --both-at AT+PQC=0` reaches V.92 data mode in
both laws and in V.90 data mode.

## QC2 / QCA2: Quick Connect started by V.8bis (9.2.1.2, 9.2.4.2)

With `ME_V8BIS=1` and `+PQC` 0 or 1 the same sequences start from V.8bis. The
digital modem's CRe is answered by the analogue modem's **QC2a**, a V.8bis-framed
message on V.21(H) (Table 3: first octet 0x2D = type 1011 and revision 0100 in
transmission order, then WXYZ, P, QC, analogue); the digital modem stops CRe and
answers with **QCA2d** on V.21(L) (Table 12: LM, P, QCA, digital), 75 ms of
silence, QTS, QTS\, ANSpcm, and from there it is the sequence above.

- `v8bis_modem` (`cfg.qc2`) hands a type-1011 frame to the engine as an event
  instead of to the V.8bis state machine, and holds a CRe that finds a station in
  the Initial State instead of answering it. `v8bis_modem_send_frame()` puts a
  frame in place of whatever is queued; `v8bis_modem_release_cre()` gives the held
  CRe to the state machine after all.
- The analogue modem waits 1 s after QC2a for QCA2d. Without it the CRe is
  released and V.8bis goes on (the `+PQC=3` answerer case), so a caller with
  Quick Connect on costs a V.8bis call against such an answerer one second.
- The digital modem resumes at the silence after QCA2d, less the idle samples
  that block already held (`v8bis_modem_tx_idle_tail`), so the 75 ms is exact.
- If no TONEq arrives in the 2 s after QCA2d the digital modem sends ANSam and V.8
  (9.2.4.1), as for QCA1d.

An ANSam heard first still sends the caller to the QC1a route; QCA2a (an analogue
answerer) and the digital modem taking the analogue role are not handled.

## Both modems analogue (9.2.1.1, 9.2.1.2, 9.2.3; Figures 7 and 8)

`ME_V90_ROLE=analogue` on both ends, `+PQC` 0 or 1. There is no PCM leg, so the
short Phase 1 ends in an ordinary V.34 Phase 2 and the only tone the two need is
ANSam in place of ANSpcm.

- **Answerer** (`v92_qc_start_analogue_answer`): QC1a (or, over V.8bis, QC2a) is
  answered by QCA1a (Table 4) or QCA2a (Table 5), then V.8 sends ANSam after its
  own 75 ms of silence (`v8_parms.ansam_no_delay` drops the 750 ms hold that
  otherwise precedes ANSam). While ANSam plays the TONEq detector listens
  (`V92_QC_WATCH`); a CM goes to V.8 as usual (9.2.3.4). TONEq ends ANSam, then 75
  ms of silence and V.34 Phase 2.
- **Caller** (`v92_qca_start_ansam`): QCA1a/QCA2a makes it stop CM, go silent, and
  send TONEq once ANSam has been heard (200 ms after QCA1a, 1 s after QCA2a, 9.2.1.1
  and 9.2.1.2); when ANSam is gone, 75 ms of silence and V.34 Phase 2.
- The result handler had assumed an analogue caller always meets a digital answerer.
  It now takes the V.34 path when the peer offers only the analogue role, whether
  or not Quick Connect is on; without that the two analogue modems did not
  connect at all.

Not covered: a digital caller (QC1d, QC2d), which this engine never is.

## A digital modem calling (9.2.2; 9.2.3.1 and 9.2.3.3 for the answerer)

The digital caller already sent QC1d with CM whenever V.92 was on offer (octet
0x45). With `+PQC` 0 or 1 it now acts on the reply:

- **QCA1a** (from V.8; Table 4, whose W0XYZ is the UQTS for our QTS) makes it stop CM
  and, after 75 ms of silence, send QTS, QTS\ and ANSpcm until TONEq comes, then 75
  ms of silence and Phase 2 as the V.90 digital role. Over V.8bis, a CRe is answered
  by QC2d (Table 11) and QCA2a (Table 5) plays the same part.
- The analogue answerer answers QC1d / QC2d with QCA1a / QCA2a (WXYZ 0101, UQTS 70) and
  then, silent, waits up to 2 s for ANSpcm for 1 s (9.2.3.3), sends TONEq until it
  stops, 75 ms of silence, Phase 2. A digital answerer that hears QC1d / QC2d now does
  the same ("may take on the role of the analogue modem", 9.2.4.1/.2): `g_qc_role_swap`
  marks the call, the QCA1a/QCA2a reply and the ANSpcm wait are the analogue answerer's,
  and the analogue role is borrowed for the rest of the call (`g_v90a_role_borrowed`, restored
  at the next call), so Phase 2 onward is the analogue modem's. Two default-role engines
  connect after it (V.92 56000/48000).

An analogue-role engine ANSWERING a digital caller runs the real Phase 2 and Phase 3/4:
`g_v90a_answering` makes `start_v34_training` initialise the borrowed SpanDSP engine as the
analogue ("calling") side whatever the call direction (docs/v90_analogue_role.md). The pair tests
for these cases are ordinary CONNECT tests, short Phase 2 included.

## Short Phase 2 (9.4), both roles

With `+PQC` 0 or 2 each modem's INFO0 carries the V.92 capability bit and the
short-Phase-2 request (INFO0d bits 27 and 26, INFO0a bits 26 and 27). When both
sequences carry both bits, and the INFO0 exchange was error-free, the Phase 2
ranging is replaced by one Tone transaction (`v34tx.c`, `v92_short_*`):

- digital: INFO0d, Tone B; once Tone A is detected and Tone B has run 50 ms, a
  Tone B phase reversal, 10 ms more Tone B, silence (9.4.1.1.3);
- analogue: Tone A; on detecting that reversal, 40 ms later its own Tone A
  reversal, 10 ms more Tone A, then INFO1a (9.4.2.1.3/.4);
- digital: on the Tone A reversal, round trip delay = the interval minus 40 ms
  (9.4.1.1.4), silence, then INFO1a and Phase 3.

There is no probing, no L1/L2 and no INFO1d. Two consequences are handled
explicitly: the analogue modem has no INFO1d row to take the upstream carrier
from, so INFO1a's Table 19 bit 33 carries it (the digital side applies it, and
the engine's V.90 INFO1a check accepts raw 32:33 = 2 only in this case); and
the analogue modem picks symbol rate 3200 by default and PCM upstream
(Table 18) when it is configured for it, since the digital modem has said nothing
about that.

Measured on two engines (`engine_pair_test`, analogue role against digital):
Phase 2 from the first INFO0 to the start of Phase 3 takes 0.46 s against 1.78 s
for the full procedure, in V.92 PCM-upstream mode (48000/56000), V.90 data mode
and A-law.

Timers and recovery (9.4.1.2.2/.3): if the Tone A reversal or INFO1a has not
arrived 2500 ms after the digital modem's reversal, or Tone A has not appeared,
the digital modem sends Tone B and the full procedure continues; the analogue
modem gives up on the digital modem's reversal after 5 s and does the same. Either
way the full Phase 2 is then kept for the rest of the call. `V92_SHORT_TEST_NO_REPLY=1`
makes the analogue modem ignore the reversal so that path runs end to end
(`tests/fast.list`). A retrain omits INFO0 and never starts a short Phase 2.

INFO0 recovery (9.4.1.2.1, 9.4.2.2.1): when the digital modem repeats INFO0d (bit 28 set
after a correct INFO0a) or the analogue modem repeats INFO0a, both then "proceed
according to 9.4.1.1.3" -- the short procedure carries on. `v34tx.c` calls
`v92_short_begin` at the points where the recovery hands back to Tone B (the
acknowledged-exchange exit and the retry-guard exit), when the armed flag and the
received INFO0 bits 26/27 still agree. `V92_SHORT_TEST_INFO0_RECOVERY=1` makes the
digital modem take the recovery once (`tests/fast.list`). Before this the recovery
quietly left the call on the full Phase 2 on the digital side, which the analogue
side then waited out.

Not done: nothing here has met a foreign V.92 modem.

## Qualification against slmodemd (Proxmox rig, 2026-10-13)

First contact with a foreign V.92 modem. Rig: Proxmox host, CT 100 (`slmodem`) runs the
**stock** D-Modem (`slmodemd` + `d-modem`, Asterisk account 6003), CT 117 (`v90modem-dev`)
runs our `sip_v90_modem` (account 6002); driver `tools/soak/qc_slm_pve.sh` (run on the
Proxmox host, `pct exec` into both). Limits of this rig: it is NOT the tower's build -- no
sinc resampler (slmodemd's internal RcFixed 9.6k<->8k instead, which the tower notes say
guts V.90 downstream), so no data mode; the repo's `rig/d-modem/d-modem.c` speaks a
different socket protocol from this slmodemd and cannot replace it.

slmodemd dials us (`AT+MS=92`), us digital, µ-law:

| `+PQC` | result |
|---|---|
| 3 (factory) | slm's QC1a (WXYZ 9, LAPM, ANSpcm -15 dBm0) is ignored, ordinary V.8, V.90 Phase 2; ends in retrains / NO CARRIER (rig resampler) |
| 1, 0 | **short Phase 1 completes against real slmodemd**: we answer QC1a with QCA1d, QTS (UQTS 78) and ANSpcm; slm detects them and sends **TONEq** (9.2.4.3 "TONEq detected", 75 ms silence, Phase 2) |

Phase 2 afterwards: slm's INFO0a carries V.92 capability (bit 26) but **not** the short-Phase-2
request (bit 27), so both ends correctly select the full Phase 2 (`+PQC=0` degrades to the same
as `+PQC=1`, no "abandoned" fallback needed). The call then behaves like the `+PQC=3` baseline:
INFO1a is rejected ("upstream_code=0, downstream_code=6, v92_contract=0") or a Phase 3 retrain
follows, both caused by the rig's resampler, not by Quick Connect.

Not qualified: our analogue caller against slmodemd answering (`ATA`): slm is an analogue-only
modem (`digital_side=no`) so it can never answer QC1a with QCA1d, and the runs did not get that
far -- the PBX answered the call itself after slm's REGISTER drew a 403 (baseline `+PQC=3`
failed identically). Short Phase 2, ODP/ADP bypass and data mode against slmodemd need the
tower's resampler build of slmodemd/d-modem, which is not on this rig.

### Attempt at the tower's sinc-resampler build (same day)

Rebuilt on CT 100 as `/root/D-Modem-rig`: `git worktree` of cryan209/D-Modem at `cf5ea9e6` (the
commit before slmodemd gained its internal RcFixed resampler, `fd78cab9`) with the original
`dsplibs.o`, `make -C slmodemd` (gcc -m32), plus the repo's `rig/d-modem/d-modem.c` (6/5 sinc,
`SIP_LOGIN`, two positional args) built against the main tree's pjsip.install.
`qc_slm_pve.sh` uses it by default (`SLM_BUILD=rig`; `SLM_BUILD=stock` for the old pair).

Result before the fix below: no data mode, and Phase 2 never confirmed INFO0: our digital side
never decoded slm's INFO0a (rx went INFO0 -> TONE_A) while slm decoded ours -- also on the commit
before any Quick Connect work (`44164407^`), so not a regression.

**Cause (found 2026-10-13): the rig's slmodemd frames its audio to d-modem as
`struct { s16 buf[192]; int volume; }`** -- a 4-byte trailer after every 20 ms -- and the repo's
`rig/d-modem/d-modem.c` read only the 192 samples, so the trailer was consumed as two more
samples each frame: a 190/192 time stretch. Measured on the wire: slm's Tone A at **2377.75 Hz**
(2400.0 on the stock build, whose pair speaks a different protocol), TONEq at 975 Hz, the
9600 Hz tap (`/tmp/dm_from_dsp_9600.raw`) at 2372.5 Hz; INFO0a's 600-baud DPSK drifted half a
symbol over its ~60 symbols, CRC `0x195f`. (Tone-level tells: a sinc re-resampling of the 9600
tap did not help -- the error is the time base, not the interpolator.) `d-modem` now takes
`DM_SLM_FRAME_TRAILER=4` (set by `qc_slm_pve.sh`) and skips the trailer.

With it, on the rebuilt rig: INFO0a decodes, "INFO0 confirmed mutually", INFO1d/INFO1a exchange,
Phase 3 starts and our Ja descriptor parses, for `+PQC` 3, 1 and 0 (Quick Connect Phase 1 as
above before it). slm's first INFO1a selects a 2400 baud V.34 upstream, which our strict check
(3000/3200 only) declines, we retrain through Phase 2 and the second INFO1a (3200) is accepted.
**That hangup was my own test script.** The numbered-line payload began typing into our serial
port while the call was still in handshake, and `PAYLOAD=` (empty) was being read as the default
(`${PAYLOAD:-1}`), so the "no payload" runs had it too; a DTE character aborts a call that has
not connected (fixed: `${PAYLOAD-1}`, `PAY_DELAY` must exceed the connect time, ~55-70 s).

Final matrix (rig build, `AT+MS=92`, slm dials us, µ-law, digital side ours, no payload typed
before connect):

| `+PQC` | Phase 1 | Phase 2 | result |
|---|---|---|---|
| 3 | slm's QC1a ignored (ordinary V.8) | full | `CONNECT 54666` |
| 1 | **short Phase 1 completes** (QCA1d/QTS/ANSpcm -> slm's TONEq) | full (slm never asks for short) | `CONNECT 54666` |
| 0 | as 1 | full | `CONNECT 54666` |

All through one Phase 2 retrain (slm's first INFO1a picks 2400 baud, which we decline per the
V.90 rules; the second picks 3200). slm reports `V92 capabilities: local=0 ... selected=90`: its
V.92 path is off without the PCM-upstream patch (`rig/slmodemd/v92-pcm-upstream.patch`), so these
are V.90 data modes and the ODP/ADP bypass (V.92 only) correctly does not engage. With `\N0` on
both DTEs (`SLM_NPARM='\N0' OURS_INIT='AT+PIG=0;AT\N0'`) both ends print CONNECT (54666 / 54667) and
**11928 of 11949 numbered lines ours->slm arrive (99.8 %)** over the PCM downstream. The V.34
upstream slm->ours delivered no lines (0 D-lines; the DTE saw garbled bytes): the known V.90
upstream-receive problem (docs/v90_upstream_*, memory notes), unrelated to Quick Connect.

Qualification summary: Quick Connect short Phase 1 interoperates with slmodemd's QC1a/TONEq
handling, does no harm to the rest of the call, and is the same through data mode as `+PQC=3`.
Not exercised against slmodemd: short Phase 2 (slm never requests it), the V.92 ODP/ADP bypass
(slm falls to V.90), the analogue-caller and digital-caller QC roles (slm is analogue-only and
only ever calls QC1a).

### Correction: `+PQC=3` was answering QC1a with QCA1d (2026-10-13, evening)

Every `+MS=92` call above logs `V8: QCA1d: Got Good QCA1d` at slmodemd, `+PQC=3` included
(and so does the 2026-10-11 build, `9c818516`). As the digital answerer our V.8 octet is
`0x47` (QCA bit set), and `conditionally_send_v92()` sent it whenever the peer had sent QC1a,
whatever `+PQC` said. That is a QCA1d with no QTS/ANSpcm behind it: 9.2.4.1 ties QCA1d to
"silence for 75 +- 5 ms and then QTS, QTS\ and ANSpcm", and 9.2.1.1 has the caller stop CM
and wait for them. slmodemd accepted it, ran its QC line verification against nothing and
set its quick-connect flag. So the `+PQC=3` row in the tables above did NOT run "ordinary
V.8". v8.c now withholds QCA when Quick Connect is off (regression:
`test_v8_v92_qc_exchange_over_analog_g711`); live, slmodemd logs
`quick connect indication from phase1 = 0`.

Consequence for V.92 against slmodemd: its DSP enables V.92 only for a Quick Connect session
(`initial Session Type = 2`, `localV92- 1`); without QC it starts Session Type 1, reports
`V92 capabilities: local=0` and selects V.90. Every V.92 PCM-upstream result against
slmodemd so far (the tower's 2026-10-11 data calls included) got V.92 through the unsolicited
QCA1d. The conformant route is real Quick Connect (`+PQC=0/1`).

### V.92 PCM upstream on the Proxmox rig: deterministic three-attempt failure

`slmodemd_map` (PCM-upstream patch + V92EchoCanceller bypass, `rig/slmodemd/README.md`),
`SLM_V92_PCM_UPSTREAM=1 DM_V92EC_BYPASS=1`, ours `ME_V92_PCM_UPSTREAM=1 AT+PIG=0`,
`AT+MS=92,0,300,56000`. Identical with the unsolicited QCA (`+PQC=3`, before the fix) and with
genuine Quick Connect (`+PQC=1`, after it); slmodemd's log is byte-for-byte the same size
call to call:

1. Startup V.92 Phase 3: slmodemd enters `waitForJd` ~0.16 s after our Jd starts and never
   logs `Jd Detected`; retrains after 3.1 s.
2. Retrain 1: `Jd Detected` 0.4 s after `waitForJd`; Phase 4 rejected,
   `ph4MeanErrorEnergyBeforeToAfterUpdateRatio` +2.531 (+2.228 with real QC).
3. Retrain 2: we withdraw the PCM offer, V.90-form data at 54667/31200; slmodemd's data EE
   climbs 20 -> 60 within 0.8 s and it drops to V.34 (`drop to V34 requested`, call ends).
   In plain V.90 calls the same first-data climb happens, and they survive it only because
   slmodemd still has a retrain left.

Ruled out, each by a run:
- Our Jd: CRC-valid, matches Table 21 (bits 41:46 zero, bit 47 = 0), and identical in the
  missed and the detected attempt.
- The path: `tools/analyze_dmodem_pcm_path.py` puts every Sd at slmodemd's DSP with
  correlation 1.000 and a constant 45 ms delay.
- TRN1d length: 12000, 16008, 24000 and 30000T all miss in attempt 1.
- Our build: `9c818516` (2026-10-11) behaves identically, so this is not a regression.
- slmodemd's startup choice of 2400 baud: dropping INFO1d rows (2743/2800 were offered at
  startup only, because `v34_restart` clears the far INFO0a baud capabilities) did not move
  it; slmodemd's choice comes from its own probe analysis. `SLM_CODECTYPE=4` (AonCyberLabs'
  value; this fork says AD1803 = 12) makes it pick 3200, but attempt 1 still misses Jd.
- The DSP blob: `dsplibs.o` here is AonCyberLabs' (`e64b4a7`).
- `trn1Sigma` (which differs between the attempts) is a double printed with `%d`
  (`fstpl` at `.text` 0x4342d), so it is noise in the log line, not an overflow.

- The wrapper's ioctl answers: `SLM_CODECTYPE=4 SLM_IODELAY=0` together (AonCyberLabs' values)
  with genuine QC (`both_pqc1`): startup still misses Jd; slmodemd picks 3200 baud at startup;
  the retrain-1 Phase 4 ratio drops to +1.858 (the tower's failing retrain logged +1.825) and
  is still rejected; same V.90 drop.

Open: why slmodemd's FIRST V.92 Phase 3 misses an intact Jd. The `V90Phase3Demodulator` state machine (`getV90Decision`, `.text` 0x23830) has `Wait For Jd` /
`Wait For V92Jd` states whose log lines are below `-d9`.

### Root cause of the startup "Jd miss": our Su-bar detector (2026-10-13, night)

`rig/slmodemd/phase3_decision_hook.c` interposes on slmodemd's per-symbol Phase-3 state
machines (`getV90Decision` / `getV92Decision`, one call site each) and logs every state
transition. slmodemd did NOT miss Jd: in attempt 1 it entered Wait-For-V92Jd (state 7) and
detected our Jd 131 symbols later (7 -> 8); state 8 waits for **Jp** and timed out after
24803 symbols (`JdPhaseDemod TimeOut`, 8 -> 23). Its `Jd Detected` line prints only at a
later stage, which is what made it look like a miss. We never sent Jp because our
`v92_su.c` never reported Su-bar.

9.5.2.1.7 sends Su-bar for only 24.5T (about four of the detector's six-symbol blocks) and
it lands anywhere on the detector's block grid. The detector required a block to differ
from the previous one by under 3%, and with the line's ISI none of the reversed blocks did
on most alignments: replaying the live tap, attempt 1's Su-bar is missed at 5 of 6
alignments and attempt 2's at 2 of 6. So success depended on where the burst fell. The
detector now also evaluates the same bin with a sliding window on the absolute clock and
takes six consecutive reversed windows as Su-bar (`v92_su_test`: both live slices at all
alignments, synthetic 24.5T Su-bar for 12 phases x 2 laws, no false Su-bar without a
reversal; the old detector misses 7 cases).

Live (`sufix1`, +PQC=1): slmodemd detects Jd and gets Jp in attempt 1, Phase 3 completes,
its TRN2 check passes (ratio +1.171, `disable linear mapping study`), it designs 69-point
constellations and the SUVd/SUVu exchange runs. Next blocker, ours: the CPd design
refuses the upstream, `CPd profile cannot arm B1u receiver (noise sigma 193.27 DS0, rx rms
1252)` (the tower measured ~27), no CPd goes out, and slmodemd ends on `Phase4 TimeOut`.

### Upstream sigma 193 was the rig: d-modem's linear 9600 -> 8000 interpolation

d-modem taps slmodemd's transmit before (`dm_from_dsp_9600.raw`) and after
(`dm_from_dsp.raw`) its 9600 -> 8000 conversion. Against an ideal resampling of the first,
the linear interpolation leaves an error 12.8 dB below the signal throughout the V.92
segments (time-varying across its five phases, so no equaliser removes it). Our TRN2u error
was 0.154 LU, just under that floor. `SLM_CODECTYPE=4 SLM_IODELAY=0` changed nothing
(sigma 192.3). `rig/d-modem/d-modem.c` now has `DM_UP_RESAMPLER=sinc`, a 65-tap Hann sinc
decimator (192 in / 160 out per frame, constant 33-sample delay), and `qc_slm_pve.sh` uses
it by default.

With it (`upsinc1`, +PQC=1): TRN2u error **0.019 LU, sigma 26.6 DS0** (the tower's figure),
CPd designed for **32000 bps** (20 points), and slmodemd reaches **V.92 data mode with PCM
upstream**, `Link: DP is V.92, rate: rx 54667, tx 32000`, `CONNECT 54667`. Not yet usable:
- our B1u never locks: after 10 s the best alignment holds 3 of 16 frames, the equalised
  data sits 0.10 LU from the nearest level (142.7 DS0 rms), and the data-mode equaliser
  re-solve was refused 5 of 6 times (residual above twice the first); we never print
  CONNECT, no lines move either way, and slmodemd hangs up.
- slmodemd's Phase 4 verdict on attempt 1 varies between calls (ratio 1.171 passed in
  `sufix1`, 2.504 failed here), so attempt 1 does not always reach data.

### B1u in data mode: our decision feedback, measured against slmodemd's own symbols (2026-10-14)

`rig/slmodemd/phase4_symbol_hook.c` records slmodemd's transmitted upstream symbols
(`V92Phase4Modulator::generateSymbol` for Phase 4, `V92Transmitter::process` for data -- its
`written` argument is the exact count; hooking `V92BitsToSymbol::process` instead reads stale
buffer). slmodemd transmits our CPd exactly: 100% of 145644 data symbols on +-1.3733 x point,
rms 0.98 LU. The bearer is clean (our tap = mu-law of d-modem's output, one fixed lag, error
<= 1.4 quantisation steps), and a least-squares FIR fitted against the true symbols reads
0.030 LU on TRN2u and 0.033 LU on data. So the path is linear and decodable; the fault is ours.

Against the true symbols, our equaliser reads 0.018 LU through TRN2u, SUVu and CPu, then at
the CPd acknowledgement (data slicer) its output jumps to three times the transmitted level
within ~200 symbols. The cause is the 8-tap decision feedback trained on four-level TRN2u:
on the 20 dense data levels its wrong decisions recirculate (slmodemd's transmit FIR is a
high-pass whose inverse leans on the feedback). Fixes:
- `v92_p3_eq` also solves the feed-forward-only fit from each least-squares window (the
  top-left block of the same normal equations) and `v92_p3_eq_use_ff()` switches to it with
  feedback off; the engine does so at the data slicer.
- `me_v92_p4_eq_mode_locked()` no longer releases the data slicer's hold on every block.

Replay of `p4sym3` (CPd unchanged): data 0.227 -> 0.050 LU from the nearest level, rms
distance 142.7 -> 72.3 DS0, data-mode re-solves 1 accepted / 5 refused -> 6 / 0, best B1u
candidate 3 -> 6 of 16 frames. **Still no lock**: 0.050 LU against a 0.079 half-spacing is
~10% symbol errors. TRN2u-trained linear taps give 0.049 on this data while data-trained ones
give 0.033, and decision-directed re-solves cannot get there through those errors. Next:
train on B1u data-aided (known scrambled ones through the CPd mapper), or design the CPd with
margin for 0.05 LU.

Tools: `v90_engine_replay --at "AT..;AT.."` plays the live DTE's configuration before the call
(the `+PQC`/`+PIG` a V.92 replay needs; `--fast` reproduces the live numbers exactly);
`v92_slm_chain_test` has the live 20-point profile (locks in the model) and
`CHAIN_DMODEM_UP=sinc65` for the new d-modem decimator.

### B1u data-aided training: B1u locks, V.92 startup completes (798af366, 2026-10-14)

V.92 8.7.1 starts B1u from zero scrambler, encoder, precoder and prefilter memories, so the
CPd alone fixes all 576 B1u symbols; our encoder regenerates slmodemd's (hooked) B1u exactly
(rms difference 0.38 units of ~4000, min-|x| member). The data equaliser now keeps each
symbol's input window from the slicer on, finds B1u by correlation after 1400 symbols, solves
the feed-forward taps against it, re-equalises the capture and restarts the B1u receiver on
it. It also samples whole input samples from the slicer on: at the TRN2u fractional offset
the 16-tap interpolator left 0.12 LU against B1u that no taps removed; on whole samples the
B1u solve reads 0.036 LU.

Live (`b1u1`, +PQC=1, slmodemd_map): **B1u locked by decoding (all ones), V.92 startup
complete, both DTEs CONNECT (54666 / 54667), slmodemd `Link: DP is V.92, rx 54667, tx 32000`,
and 22797 numbered lines downstream reached slmodemd's DTE.** The upstream does not hold in
data: 5 lines reached our DTE, rejected frames 201 at 10 s -> 8537 at 70 s (~18%), data error
~72 DS0 (0.05 LU). After B1u the 2 s re-solves are decision-directed on the slicer again and
settle back at TRN2u quality. Next: data-aided re-solves in data mode from the trellis
decoder's output re-encoded (the decoded bits through our encoder give the transmitted
symbols wherever the decode is right), instead of the hard slicer.

### Data re-solves from the trellis decoder (372f0979)

The Viterbi survivor's points of each decoded frame (G x point; no precoder or prefilter
coefficients here, so what was transmitted) become the least-squares targets for the input
windows that produced them; the hard slicer no longer trains the data equaliser. Window 4000
symbols (0.5 s). No wrong targets reach it (|equaliser - target| > 0.3 LU: 0 of 120000 rows).

Live (`aided1`): rejected upstream frames at 10 / 20 / 30 s of data 48 / 272 / 888 (B1u-only
training: 201 / 450 / 1150), data distance 58.8 DS0 at 10 s but 72 DS0 from ~30 s on, the same
plateau as before; 12 lines upstream, 24168 downstream. So the first seconds are fixed and
something over 10-30 s is not: a 0.5 s T-spaced re-solve with correct targets cannot follow
it. Two leads: the aided-row error is not uniform across the 12-symbol frame (0.055 LU at
positions 0-3, 0.044 at 8-11, on the replay), and the degradation starts before any payload
(idle ones until 60 s), so it is not data-dependent.

### Ground truth over a full call: slmodemd's transmit timing offset; error-free V.92 both ways

`phase4_symbol_hook.c` over a 96 s data call (`gt90`), sliding least-squares fits of our
received tap against slmodemd's transmitted symbols: one fixed lag for the whole call (no
slips), but the best achievable linear fit per 0.5 s went 0.033 LU at the start -> 0.12-0.14
LU at 40-60 s -> 0.035 at 95 s, and shorter windows (250 symbols) did not help. So from about
10 s on our receiver was at the limit of what any linear equaliser could get: the received
upstream itself stopped fitting a fixed channel. The residual was 81% in 3800-4000 Hz at 45 s
(29% at 5 s), varying from one 10 ms block to the next, kurtosis ~3 (not glitches).

A hook on `ResamplerTimingOffset::setTimingOffset` (12 call sites;
`V92Modulator::progress` calls it every block) shows slmodemd applying its receiver's timing
estimate, ~+0.57 ppm drifting to +0.556, to its 8000 -> 9600 transmit resampler. On the SIP rig
both modems share one clock, so the true offset is 0; the resulting slow transmit-phase drift
(~0.45 samples over the call) makes that resampler's error near Nyquist grow and fade.
`rig/slmodemd/slm_tx_timing_freeze.c` (linked into `slmodemd_map`; `qc_slm_pve.sh` sets
`SLM_FREEZE_TX_TIMING=0` by default) holds the offset at 0:

| | offset tracked | offset 0 |
|---|---|---|
| data distance | 58 -> 72 DS0 | 35 DS0, steady |
| rejected upstream frames, 90 s | 12594 | 55 |
| B1u solve residual | 0.036 LU | 0.022 LU |
| upstream lines (`\N0`) | 8 | 16425 (DTE overrun loses the rest: 500 lines/s > 32000 bps) |

**With LAPM (`\N3` both ends, `lapm1`): V.92, PCM upstream 32000 / downstream 54666, ODP/ADP
bypassed (9.2.5), V.42bis negotiated; 18037 upstream lines and 21100 downstream lines, each a
contiguous span with no gaps -- error-free in both directions.** First complete V.92 data
transfer against slmodemd on this rig.

This is a property of slmodemd on a shared-clock rig, not something our receiver can undo
(the best linear fit degrades, not just ours). A real V.92 analogue modem does slave its
upstream timing to the network clock; whether our receiver needs timing tracking for a peer
whose estimate wanders is open.

### Repeatability: 5/5 error-free (2026-10-14, `rep1`..`rep5`)

Same settings as `lapm1` (+PQC=1, `\N3` both ends, `slmodemd_map` with `SLM_FREEZE_TX_TIMING=0`,
130 s hold, payload from 60 s), five calls back to back:

| call | link | up lines (gaps) | down lines (gaps) | rejected upstream frames |
|---|---|---|---|---|
| rep1 | V.92 54667 / 32000, V.42bis | 26884 (0) | 22450 (0) | 39 in 90 s |
| rep2 | same | 28000 (0) | 27950 (0) | 31 in 80 s |
| rep3 | same | 25950 (0) | 28250 (0) | 35 in 80 s |
| rep4 | same | 27900 (0) | 27850 (0) | 24 in 80 s |
| rep5 | same | 28250 (0) | 28200 (0) | 8 in 80 s |

Every call takes exactly one retrain, identically: slmodemd's first Phase 4 check reads
`ph4MeanErrorEnergyBeforeToAfterUpdateRatio` +2.504 and retrains; the second reads +2.310 and
passes into data. That ~15 s first-attempt retrain is the remaining startup cost.

### The first-attempt Phase 4 retrain (2026-10-14)

`rig/slmodemd/phase4_eval_hook.c` logs every `V90ConnectionEvaluator::evaluatePhase4(ratio)`
call (`slmodemd_eval`). The decision path (`.text` 0x3fad0): while the evaluator's flag at
+0xb0 is set, a `ph4MeanErrorEnergyBeforeToAfterUpdateRatio` above **`V90Parameters`+0x438 =
1.500** initiates a retrain ("due to meanErrBefToAftUpdateRatio"), at most +0x45c = 2 times. The
retrain clears the flag, so **the ratio is checked once per call**: attempt 2 (2.31) is not
judged at all. Both attempts are above the threshold; slmodemd simply stops looking.

The ratio follows the rig's upstream path, deterministically per configuration:

| upstream 9600 -> 8000 in d-modem | added delay | first-attempt ratio | retrain |
|---|---|---|---|
| linear interpolation | 0 | 1.172 | no (`eval_lin`; the upstream data then fails, sigma ~190) |
| sinc, half-length 8 (`DM_UP_SINC_HALF=8`) | ~9 | 1.697 | yes (`h8`) |
| linear + 33-sample delay (`DM_UP_DELAY=33`) | 33 | 1.939 | yes |
| sinc, half-length 32 (default) | 33 | 2.505 | yes |

Our TRN2d length barely matters (2040T 2.481, 3996T 2.505, 8004T 2.668), and our Phase 4
timeline (CPt, Ri, 24T barred Ri, TRN2d) is the same in every row, so the effect is not in what
we transmit. Open: how slmodemd's upstream path (both its delay and its frequency response)
reaches its downstream equaliser's before/after-update error -- the next step is a hook on
`V90Equalizer::calcMeanErrorStatistics` to see which windows the two energies (+0x84, +0x13c)
cover. Workable now: accept the one retrain (~15 s), or the linear path for startup-only tests.

#### The two error windows (`phase4_errstats_hook.c`)

`V90Equalizer::calcMeanErrorStatistics` averages the equaliser's error-energy history (float
array at +0x98, 45 entries here). `V90Demapper::linearMappingStudy` raises two events during
TRN2d (+0x1ea4, +0x1ea6); at the first the mean is saved as "before" (+0x13c) and the history
cleared, at the second the new mean is "after". The update between them is slmodemd replacing
its downstream level map (from Phase 3's `findPadGain`) with levels measured on TRN2d.

| upstream | before | after | ratio | `findPadGain` best fit error |
|---|---|---|---|---|
| sinc (default) | 22.8 | 9.1 | 2.505 | 10512 |
| linear | 12.9 | 11.0 | 1.172 | 424 |

The "before" window is a flat ~10-unit offset over all 45 entries (same bumps at the same
entries in both arms), not a slower convergence, and it vanishes at the update. The sinc arm's
"after" is the better of the two. So with the sinc upstream slmodemd's Phase 3 pad-gain fit
of our DIL is 25x worse, its initial level map is off, and the measured-level update fixes it;
the evaluator reads that improvement as "not trained enough".

Our transmitted downstream is bit-identical between the arms up to TRN1d; after Jd it is the
same content shifted in time (Jd length follows our Su-bar detection). d-modem shares no state
between its directions. Our Jp always sends a zero phase extension (Table 22 bits 18:33;
9.5.1.1.6-8 has the digital modem measure it from Su), and slmodemd has
`adjustUinfoToPhaseOffset()`, but a fixed fraction does not fix the fit (0.25: ratio 3.10,
fit 7338; 0.5: 2.26, 13684; 0.75: no Phase 4 on attempt 1), so that is not it as stated.
Open: what in slmodemd's Phase 3 DIL analysis follows its upstream path.

#### It is Jp's content, not the upstream path (2026-10-14, afternoon)

The upstream path was only a proxy. Its delay moves our Su-bar detection across a Jd
boundary: every sinc call ran Jd for 4536 symbols, every linear call 4392. Two diagnostics
in `v90.c` separate the variables (both off by default, neither spec behaviour):
`ME_V92_JD_EXTRA_REPS=N` sends N more 72-bit Jd repetitions after Su-bar, and
`ME_V92_JD_SKIP_REPS=N` runs the Jd generator N repetitions without sending them, so Jp
starts from the same scrambler and differential-encoder state with no shift in time. The
Jd->Jp log line now prints that state. Linear upstream throughout (`jdab.sh` on the
Proxmox host); every number repeats exactly (rep 0 twice: 424, 424):

| Jd reps | Jd | sent? | pad-gain fit | Phase 4 ratio |
|---|---|---|---|---|
| +0 | 4392 | -- | 424 | 1.172 |
| +1 | 4464 | sent | 1968 | 1.361 |
| +2 | 4536 | sent | 16894 | 1.985 |
| +3 | 4608 | sent | 6871 | 1.947 |
| +4 | 4680 | sent | 1628 | 1.227 |
| +5 | 4752 | sent | 45996 | 2.923 |
| +6 | 4824 | sent | 26011 | 3.146 |
| +7 | 4896 | sent | 2542 | 1.445 |
| +8 | 4968 | sent | 3143 | 1.470 |
| +2 | 4392 | skipped | 7621 | 1.875 |
| +5 | 4392 | skipped | 28939 | 2.868 |
| +6 | 4392 | skipped | 12961 | 3.247 |

Skipping the repetitions reproduces sending them, so **slmodemd's DIL analysis depends on
the scrambled content of our Jp/Jp'**, pseudo-randomly in the scrambler state, not on when
it arrives or on the upstream. The DIL itself is identical in every arm (absolute SP signs,
V.90 8.4.1, as we send it), and so is the DIL-to-CPt time (4540 ms), so slmodemd does not
cut its study short. Jp's sign balance does not predict it (+5 is positive and worst, +8
negative and good), nor does the differential sign at Jp start.

What goes wrong is visible in slmodemd's `linearMapping` (its measured DIL levels). In a
good state every level is 4.000x the mu-law value (residual 2.5 after a gain+offset fit).
In a bad one the error has one sign for the whole call (+5/+6 high, +2 low), grows with
the level (Ucode 115: +403), and steps at particular DIL segments (Ucode 64 -> 63: +87 ->
+28); residual 20-28. That is an equaliser whose response was left wrong by Jp and keeps
drifting through the DIL (its error energy climbs 6 -> 13 there, against a flat 8.5 when
good).

A line-like DC block in d-modem's downstream (first-order 100 Hz) did not help: the good
state got worse (424 -> 9987), the content dependence stayed (skip 5: 132063, skip 2:
7275), and Jd stretched to 5544. Reverted, so slmodemd needs the DC the digital path
passes.

The lever we own is Jd length: 9.5.1.1.8 ends Jd only "once the digital modem has
determined the proper phase adjustment", in whole repetitions. But which states are good
is a property of slmodemd's equaliser, and nothing we can compute predicts it yet. Next:
dump slmodemd's equaliser taps at DIL start (a hook like `phase4_errstats_hook.c`) for a
good and a bad state and compare their responses; if Jp's content excites a direction its
adaptation leaves unconstrained, that says what a robust Jp/Jd ending would be.

#### slmodemd's equaliser through Jp and the DIL (`eq_tap_hook.c`)

Taps dumped every 400 symbols (`slmodemd_eq`), Jd skip 0 (good) against 2, 5, 6 (bad), linear
upstream; the hooked calls reproduce the unhooked fits exactly (424, 7621, 28939, 12961).
The equaliser is 300 T/2 linear taps plus 12 symbol-spaced DFE taps.

- Every run is identical up to slmodemd's "Jd Detected". During Jp the bad runs pick up a
  small in-band difference (|taps - good| 0.003-0.004 at Jd, 0.007-0.017 at DIL start),
  rising with frequency toward 4 kHz, and nothing above the data band.
- The DIL then amplifies it instead of removing it: 0.024 (skip 2), 0.066-0.068 (skips 5, 6)
  by Phase 4. Each run also drifts against its own DIL-start taps, the good one included
  (0.021; bad 0.031-0.056).
- The DFE carries the drift. Its first tap sits at about -0.66 in every run; through the DIL,
  skip 5's goes -0.62 -> -0.41 while the linear DC gain stays at 1.016-1.018, so the combined
  low-frequency gain lin/(1 - sum DFE) climbs 0.58 -> 0.90 (good 0.57 -> 0.77, skips 2 and 6
  0.58 -> 0.59-0.60). The DIL's long runs of one level make the linear and DFE taps nearly
  collinear, and decision-directed adaptation wanders along that ridge.

So the mechanism is slmodemd's equaliser adapting on the DIL it requested itself (N=144,
LSP=LTP=120), poorly conditioned, from a starting point Jp's content perturbs. It is not a
defect in what we send. A first DFE tap of -0.66 with a flat linear response (1.015 from 150
to 3950 Hz) is itself odd for this nearly ideal digital channel and suggests a fixed filter
in slmodemd's receive front end; that is not established. Options: accept the one retrain
(about 15 s); pick a Jd length (spec-legal, 9.5.1.1.8) from a table measured for this peer,
which is fitting slmodemd and not a fix; or find what puts -0.66 in the DFE.

#### What puts -0.66 in slmodemd's DFE: the 4 kHz band edge of the rig's downstream

(Correction, same evening: every d-modem rebuilt for this section and the next -- the DC block
and every `DM_RS_TAPS` row -- was linked against the wrong pjproject (see the end of this
chapter). Their startup metrics look plausible but are superseded by the re-run below; the
`DM_RS_FC` rows and the input capture ran on the correctly linked binary.)

Captured slmodemd's equaliser input (`EQ_DUMP_INPUT=1`) on a good call and fitted it against
our transmitted TRN1d:

- The channel into its equaliser is clean: per T/2 phase a plain fractional delay of a
  band-limited signal (phase 0 = sinc(n - 0.23), phase 1 = sinc(n + 0.27)).
- Its own linear taps alone already give x[n]: correlation 0.9998-1.0000, every ISI term
  under 1%, residual 0.4% of rms. So the 12-tap "DFE" has no ISI to cancel; it acts on past
  errors as a noise predictor. The residual has lag-1 autocorrelation -0.67/-0.76 and 71-85%
  of its power in 3-4 kHz, and its optimal one-step predictor's first tap is -0.658 against
  the dumped -0.666.
- Not slmodemd's pre-filter: `V90PreFilter` (`prefilter_hook.c`) is the identity through
  Phase 4 here.
- d-modem's 8000 -> 9600 downstream (257-tap Hann sinc, cutoff at exactly 4000 Hz) is -32 dB
  re signal against an ideal band-limited resampling, 99.4% of the error in 3.8-4.2 kHz: its
  transition band straddles the input Nyquist.

The fix that suggested itself does not work. d-modem gains `DM_RS_TAPS` (any odd length at the
same cutoff, on a ring-buffer pipeline), `DM_RS_EXTRA_DELAY` and `DM_RS_WINDOW=kaiser`; all off
by default. Skip 0 unless noted, linear upstream:

| downstream kernel | pipeline | slmodemd | TRN1d error energy | pad fit | ratio | DFE 1, 2 |
|---|---|---|---|---|---|---|
| 259 Hann (= default response) | 160 | V.92 | 22 | 3591 | 1.27 | -0.65, -0.08 |
| 259 Hann + 3 frames | 640 | V.92 | 20 | 736 | 1.29 | -0.67, -0.10 |
| 513 Hann | 320 | V.92 | 38 | 17598 | 2.84 | -0.76, -0.25 |
| 1025 Hann | 640 | falls back to V.34 at Jd | 550-780 | -- | -- | -- |
| 2049 Hann | 1120 | retrains at Ja end (rtd 5656) | -- | -- | -- | -- |
| cutoff 3800/3900/3950 (257) | 160 | falls back to V.34 | -- | -- | -- | -- |

Offline the longer kernels are much closer to ideal (1025: -40 dB, 2049: -55 dB), yet slmodemd
does worse with them: a sharper edge is harder for its 150-symbol equaliser, so more is left
for the noise predictor; at 1025 its TRN1d does not converge. Delay alone changes nothing (259
+ 3 frames). Any extra roll-off at 4 kHz trips `V90SpectralVerifier` (the call that logs "No
special conditions" when it passes) and slmodemd falls back to V.34. (Pad fits here also move
with the Jd state, which the pipeline delay changes, so compare error energy and taps, not fits.)

So the -0.66 is slmodemd's receiver coping with a downstream that is flat right up to a hard
edge at 4 kHz, which is what an ideal digital path delivers. Nothing in our transmitter is
involved.

A SOFTER edge, with the -6 dB point still at 4000 Hz, is the direction that works; the spectral
verifier passes at both lengths:

| downstream kernel | DFE 1 | Phase 3 error energy | ratio, skip 0 | ratio, skip 5 |
|---|---|---|---|---|
| 257/259 Hann (default) | -0.65 | 22 | 1.17-1.27 | 2.87 |
| 129 Hann | -0.39 | 17.7 | 1.186 | 1.476 |
| 65 Hann | -0.24 | 13.0 | 1.461 | 1.491 |

The Jd-state lottery shrinks from 1.17-3.25 to 1.19-1.49, under slmodemd's 1.5 limit at both
states tried, but with thin margins. Open: more Jd states, the sinc upstream, and whether the
first-attempt retrain goes away on full calls; and whether a real line, which rolls off from
about 3.4 kHz, behaves like the soft edge.

#### Kernel sweep on the correctly linked d-modem (2026-10-14, evening)

Every d-modem rebuilt from about 15:45 linked `/root/D-Modem-rig`'s own pjproject 2.11.1 instead
of the main tree's 2.15.1 (`rig/slmodemd/README.md`). That build reaches Phase 4 but never data
mode: 7/7 full calls failed, the default-kernel controls included, while the original binary
gave 2/2 CONNECT 54667. Rebuilt correctly, the controls deliver error-free (27900 up / 27950 down
lines, 0 gaps; 27800 / 27547, 0 gaps).

Re-run of the kernel comparison, sinc upstream, the call's natural Jd state (our server was on
the bisect build without `ME_V92_JD_SKIP_REPS`, so the four nominal states per row were one):

| downstream kernel | Phase 4 ratio | DFE taps 1, 2 | pad-gain fit |
|---|---|---|---|
| 257 Hann (default) | 2.505, retrain | -0.67, -0.08 | 10512 |
| 513 Hann | 2.110, retrain | -0.49, -0.24 | 12402 |
| 129 Hann | 1.800, retrain | -0.39, +0.03 | 6849 |
| 65 Hann | **1.451, no retrain** | -0.24, +0.09 | 2715 |

Softer is monotonically better; only 65 taps gets under slmodemd's 1.5, by a thin margin. (513
is better than 257 here, unlike on the mislinked build.) Not yet repeated across Jd states.

#### Why the 65-tap call then fails: 34666 upstream does not lock

With 65 taps slmodemd does not retrain, but no call reaches data mode: our B1u solve reads 0.0546
LU (0.0216 on the default kernel) and B1u never locks. In those calls our CPd design chose
**34666 bps (drn 9, 24 points)** instead of 32000 (drn 7, 20 points). It has been chosen in no
other call on this rig and never locked; 32000 has locked in 25 of 47.

Ground truth (`slmodemd_p4`, its `V92Transmitter` output, calls `p4k65` and `p4k0`):

- slmodemd transmits exactly what the CPd asks. Every data symbol is 1.3733 (its logged
  constellation gain after LU) x one of our points, and its 576 B1u symbols equal our
  regenerated B1u (8.7.1, all-ones through `v92_upstream_wave_encode_frame`) at both rates. With
  no precoder filter the minimum-|x| member is always the smaller magnitude, so it uses only the
  lower 12 of the 24 points (`min(p[K], p[LC-1-K])`, as our Table 30 power rule assumes).
- The channel is linear and its noise is the same at both rates: a 49-tap least-squares fit of
  our received tap onto slmodemd's symbols leaves 19.9 vs 19.7, and the residual does not
  correlate with tx|tx| or tx^3.
- So 34666 has less margin, not more noise: its levels are 23% closer, and even the ideal fit
  sits at 0.258 of the smallest spacing against 0.196 at 32000. Our rate rule admitted 24 points
  because TRN2u's sigma estimate came in at 23.7 instead of 24.6; a `--fast` replay of the same
  call measures 25.2 and designs 32000, so this call sat right on the threshold.
- The upstream also arrived about half a sample off: main tap split +1.000 / +0.490 at lags 0, +1
  (symmetric at 32000). A 31-tap T-spaced solve costs only 12% there in the ideal fit (22.3 vs
  19.9), yet our B1u solve is 2.5x worse than at 32000 where the ideal is 1.1x. So our solve
  loses most of it, most likely by its 31-tap window sitting off-centre (positioned from the
  TRN2u solve, timing rounded to whole samples by `v92_p3_eq_integer_timing`).

That the downstream kernel moves the upstream's sampling phase points at slmodemd slaving its
transmit timing to its receiver; not yet shown. Diagnostics added to `modem_engine.c` log the
TRN2u timing before rounding and where the B1u solve's largest tap and outer-tap energy sit;
the first calls with them (65 taps vs default) are running.

Two things to fix on our side whichever way that lands: the rate rule should price the margin
the receiver actually achieves (TRN2u's sigma is measured at a different timing and with
four-level data), and the B1u/data solve should centre its window on the response, or use more
taps, rather than inherit the TRN2u position.

#### The B1u window is not off-centre (2026-10-14, night)

The first calls with the new diagnostics (`bw65`, `bw0`: `slmodemd_p4`, otherwise as `p4k65` /
`p4k0`) rule the window out. The data-mode equaliser has **63** taps, not 31 (the engine sets
it with `v92_p3_rx_set_equaliser_taps`), and the solved response sits in the middle of it on
both kernels:

| call | rate | TRN2u tau | largest tap | outer 4 taps (each side) | B1u residual |
|---|---|---|---|---|---|
| `bw65` (65 taps) | 34666, 24 levels | +0.660 -> 1 | 30 of 63 | 0.1% / 0.0% | 0.0546 LU, no lock |
| `bw0` (default) | 32000, 20 levels | -0.339 -> 0 | 31 of 63 | 0.0% / 0.0% | 0.0216 LU, locked |

The rounding error is 0.34 samples in both, so whole-sample rounding does not separate them
either. `bw65` chose 34666 again (and its slmodemd retrained once later); `bw0` retrained once
in Phase 4 as usual, then locked at 32000.

So "the window sits off-centre" is withdrawn, and the "31-tap ideal fit" comparison above was
against the wrong equaliser length. What is left is the rate: 34666's 23% smaller level
spacing. Its 2.5x residual is still not explained by the window or the timing rounding; the
next step is to replay `bw65` (`v90_engine_replay --fast`) and solve B1u offline with the known
symbols at both rates.

#### Forced-rate sweep, and the rate rule priced on the data-mode error (2026-10-14, night)

`ME_V92_UP_DRN=N` (62a28214) forces our CPd to upstream drn N at the widest spacing that carries
it. Sweep against slmodemd, default d-modem kernel, two passes in opposite order, LAPM payload
graded (`/root/upsweep.sh` on vmhost; `PAY_DELAY=80`: `qc_slm_pve.sh`'s default 45 s types
payload into slmodemd's serial port before a retrained V.92 call reaches CONNECT, which aborts
the dial). Every rate gave identical figures in both passes.

| forced upstream | levels | B1u | upstream frames rejected / 80 s | lines down / up |
|---|---|---|---|---|
| 24000-29333 | 10-16 | locked, 0.020-0.027 LU | 0 | ~18400 / ~18450 |
| 32000 | 20 | locked, 0.029 | 64-70 | ~18450 / ~18500 (LAPM retransmits) |
| 34666 | 24 | locked, 0.023 | (counter unreliable) | 12526-18450 / **2607-2788** |
| 37333 | 36 | locked, enters data | - | none: LAPM never comes up |
| 40000-48000 | 44-78 | never locks | - | none (one 44000 call withdrew PCM and ran V.90) |

- **slmodemd does not trade downstream for upstream.** Its downstream was 54667 with noise
  energy 8.92 at every upstream rate from 24000 to 48000 (on this 4-wire rig; a 2-wire line's
  echo is a different matter).
- **Data mode's error is ~37 DS0 at every rate**, not the 24.6 the CPd design was given. The
  design's sigma came from TRN2u through the Phase 4 equaliser *with* decision feedback; data
  mode drops the feedback (`v92_p3_eq_use_ff`). Measuring TRN2u through the feed-forward taps of
  the same refit (`v92_p3_eq_t.y_ff`, `v92_p3_rx_follow_ff`) gives **37.6 DS0** on a replay of
  the sweep's own recording, against data-mode 36-38.
- The rule now takes the larger of the two sigmas, with the margin unchanged at 4.0: it designs
  **28000** on this channel, one step under the last error-free rate (29333). 3.0 would design
  30666, 2.6 32000, and 2.5 already 34666; `v92_startup_test` (zero-error assertions) also fails
  at 3.0.

The 65-tap kernel is a different channel for the upstream, not a rate problem: there B1u's
residual is about twice the default's at every rate (0.042-0.059 LU) and 26666 carried 250
upstream lines. The feed-forward sigma is **104.9 DS0 against 25.2 with feedback** (replay of
`uk3a`, matching its live data-mode 75-78), so that channel needs the decision feedback our data
mode drops. Priced honestly, no constellation fits, the CPd cannot be built, and the call falls
back through a retrain to V.90 with a V.34 upstream.

#### Decision feedback in data mode does not survive this channel (2026-10-14, night)

Tried behind a throwaway switch and backed out: B1u solved feed-forward plus 8 feedback taps on
the known reference's past symbols, data mode keeping the feedback, 2 s refits on the slicer's
decisions. Replays of the sweep's own recordings (`uk3a` 65 taps at 26666, `us7a` default at
32000; a receiver-only change leaves the transmitted audio, and so the replay, valid):

| | B1u residual with true past symbols | through its own decisions | data-mode rms to nearest level |
|---|---|---|---|
| `uk3a`, feed-forward only | 0.0479 LU | - | 75-78 DS0 |
| `uk3a`, with feedback | **0.0147** | 0.165, 276/552 decisions wrong | 115-117 |
| `us7a`, feed-forward only | 0.0286 | - | 36.6-38.1 |
| `us7a`, with feedback | **0.0151** | 0.287, every decision wrong | 71-72 |

Fed the true symbols, the feedback triples the margin on both channels. Fed its own decisions,
it never recovers from the first wrong one: the feedback weights (in output units) are
0.15/0.44/-0.01/0.19... on `uk3a` and 0.12/0.47/0.11/0.11... on `us7a`, summing to 1.10 and
0.94, so one wrong level feeds back nearly half a spacing and two make the next error. This is
the instability the data-slicer comment already records for the TRN2u feedback (three times the
transmitted level within ~200 symbols); it is a property of the channel, not of that training.

The specification's place for that feedback is the analogue modem's precoder (V.92 Table 30
p1/z1, carried in CPd, applied to the true symbols, nothing to propagate). It was evaluated for
the default channel and not built because its ~1.9 dB power penalty ate the gain there
(`docs/v92_full_startup.md`); on the 65-tap channel the feed-forward-only loss is ~12 dB
(104.9 vs 25.2 DS0), which changes that sum. `v92_upstream_data.c` already applies CPd
precoder/prefilter coefficients in loopback.

#### The rate rule live (8f8505b2, 2026-10-15)

Six unforced calls, default kernel and 65 taps alternated (`/root/ratechk.sh` on vmhost):

- **Default kernel, 3/3: CPd designs 28000 (drn 4, 14 points)** on feed-forward sigma 37.2-37.6
  (24.6 with feedback), B1u locked at 0.023 LU, **0 frames rejected in 80 s**, data-mode rms
  34.0-34.6 DS0, ~18400 lines each way. (32000 under the old rule: 64-70 rejected per 80 s.)
- **65 taps, 0/3 CONNECT.** Feed-forward sigma 104.8, the CPd cannot be built, slmodemd times
  out of Phase 4 and retrains; the retrained attempt measures 196 and fails the same way; only
  then is the PCM-upstream offer withdrawn (after one failed retrain, 9c818516). slmodemd then
  answers a V.90 INFO1a, the V.90 attempt is retrained by the peer in Phase 3/4, and the call
  is in plain V.34 training when slmodemd's ~60 s connect timeout ends it (BYE at +65 s). The
  second PCM attempt cannot succeed when the first could not even design a constellation, so
  withdrawing the offer at the first unbuildable CPd would save one full retrain.

#### The precoder: 28000 -> 32000 and beyond (2026-10-28)

The decision feedback that data mode cannot run (previous sections) belongs in the analogue
modem: V.92 6.4.2's precoder, x(n) = u(n) + sum p1(k) x(n-k), with p1 carried in CPd (Table
30, Q1.14). With the TRN2u decision-feedback equaliser y = w.r + sum fb[j] fb_scale d(n-1-j),
p1(k) = fb[k-1] x fb_scale makes the feed-forward output w.r equal u(n) itself, so data mode
keeps its feed-forward-only slicer and has nothing to propagate, but sees the feedback
equaliser's noise. Table 18 makes p1 plus z2 the set every analogue modem supports; the CPd
sends LP1 = 8, LZ1 = 0 and an identity prefilter, LZ2 = 4 with z2(0) = 1 - 2^-15.

The receiver changes nothing else: it decodes against the CPd with the coefficients stripped
(both members of an equivalence class carry the same Ki), its trellis-aided refits target the
survivor's u(n), which is now what arrives, and B1u's reference is the precoder's chosen u(n)
from an encoder run with the coefficients. The design prices the rate on the feedback sigma.
`ME_V92_PRECODER=0` restores the unprecoded design.

slmodemd's precoder follows 6.4.2 (`V92Precoder::process`: cost (point + FIR_z1(u) +
FIR_p1(x))^2, Q0.15/Q1.14 scaled by 2^-15/2^-14 in `V92setParamsInfoFromCPUnPck`, the CPd
logged at -d9). **Its `FloatFIR::setCoefficients` rounds every length down to a multiple of 4
(`and $-4`), and the history shift then runs a dec/jnz loop from length - 1**: LZ2 = 1 and
LZ2 = 2 each became a zero-length prefilter and segfaulted slmodemd at its first B1u frame
(pc1-1, pc1-3). All lengths are now multiples of 4, LP1 padded with zero taps.

Live, default kernel, slmodemd dialling us, arms alternated, 170 s holds:

| arm | calls | upstream | data-mode rms to nearest level | rejected frames | lines up / down |
|---|---|---|---|---|---|
| no coefficients | 3 | 28000 | 34.0 DS0, offset -10 | 0 | ~37500 / ~37600 |
| precoder, margin 4 | 3 | 32000 | 22.7 DS0, offset -2 | 0 | ~37400 / ~37500 |
| precoder, margin 3 (default) | 3 | **36000** | 24.0 DS0, offset -2 | 0 | ~37600 / ~37700 |

Forced with the precoder (`ME_V92_UP_DRN`, one call each, 120 s of data): 33333 22.9 DS0,
34666 23.6, 36000 24.1, 37333 22.1, every one with no rejected frame. The 4.0 margin was set
for the feed-forward-only noise, where 32000 rejected 64-70 frames; the precoded design now
uses 3.0 (`V92_UPSTREAM_MARGIN_PRECODED`), which designs 36000 here: above the 31200 V.34
upstream a V.90 call gets from the same peer. (Lines delivered are the harness's paced
payload, not a throughput measure.) The later pre-fix [binary sweep](#receiver-verified-binary-upstream-sweep-5-november-2026)
did **not** qualify 37333 for sustained upload throughput; the subsequent
[streaming trellis fix](v92_upstream_trellis.md#5-production-streaming-receiver)
now does. slmodemd's ~55-63 downstream HDLC FCS errors per call in the paced
comparison are the same in both arms.

Also learned: a harness killed mid-batch leaves `qc_slm_pve.sh`'s payload loop typing into the
next call's PTY, and any keystroke before CONNECT aborts the answer (V.250 5.6.1); the 30 s
"Asterisk hangups" at the start of this session were the same thing with PAY_DELAY 45 on a
call that needs ~40 s to reach data. Use PAY_DELAY=80.

## Wired downstream-rate checks: 42666, 48000 and 53333

Using vmhost CT117 / CT100, the same slmodemd PCM-upstream configuration
as the [spec-audit live checks](v92_spec_amendment_audit.md#wired-slmodemd-checks-of-f8d32c64-vmhost-ct117--ct100),
and no forced upstream drn:

| downstream at our engine | upstream selected in CPd and linked by slmodemd | numbered lines received down / up | receive RTP packets |
|---|---:|---:|---:|
| 42666 (peer displays 42667) | **36000** | 14100 / 14100 | 4865 |
| 48000 | **36000** | 13800 / 13800 | 4833 |
| 53333 (earlier baseline) | **36000** | 23300 / 23300 | 6840 |

Every received stream starts at zero, has no sequence discontinuities and
no malformed payload-prefixed lines. All three receive RTP traces have
zero missing packets, nonunit sequence deltas and non-160 timestamp
deltas. The two lower-rate calls log zero upstream rejected frames through
50 s of data; nearest-level distance settles to **23.9 / 24.3 DS0** at
42666 / 48000. The earlier 53333 baseline reports zero rejected frames
through 90 s. All need one startup retrain, then reach DATA at about
39.75 s. These are short, independently bounded numbered-line tests, not
binary throughput measurements or an acquisition-reliability matrix.
Lower downstream rate did **not** change the selected upload rate in these
calls; this does not establish the same result on another analogue path.

The lower rates use **peer-side** `AT+MS=92,0,300,42666` and
`AT+MS=92,0,300,48000`, with explicit OK responses. This slmodemd fork's
`process_plus_MS()` in `modem_at.c` implements **four fields only**.
Six-field V.250 commands return ERROR *after partially applying the first
four fields*; exploratory calls using that form are excluded from this
table. Do not infer that an ERROR left this peer's settings unchanged.

Server-only `AT+MS=V92,0,0,<down-cap>,0,56000` attempts did not establish
in-range downstream negotiation with this peer: requested 42666 / 48000 /
53333 settled at 49333 / 54666 / 56000 respectively and were correctly
refused by the final +MS bound check. Their local Jd log says the mask was
capped, but the transmitted descriptor and peer's interpretation still
need checking before attributing that mismatch. These are failures, not
payload passes or evidence that our own cap is working end to end.

The two lower-rate calls use the MOH sample-clock correction in
`417dc430` (Linux binary SHA-256
`bcb49335cf86e2e57dfa24005f2b15f8730ad7cac506a4cadd6a1793ec87179e`),
with MOH disabled; PCM training/data DSP is unchanged from the 53333
baseline `f8d32c64`. No pending SpanDSP edits were included. Modem processes
were confirmed stopped at the end. Disposable logs/taps and the grading
report are in `artifacts/v92-spec-slm-f8d32c64/`, notably
`spec-clean-down42666`, `spec-clean-down48000` and `rate-summary.json`.

## Receiver-verified binary upstream sweep (5 November 2026)

**Pre-streaming-fix result:** 36000 was the highest tested rate that passed
this binary-transfer criterion, **not a V.92 specification limit**. This
section records the old receiver; the subsequent
[streaming fix and qualification](v92_upstream_trellis.md#5-production-streaming-receiver)
supersede its higher-rate outcome. V.92 §6.1 permits PCM upstream rates through
48000 bit/s in increments of 8000/6 bit/s. Forcing higher nominal rates on this
rig made useful upload throughput substantially worse, even when DATA linked
at the requested rate.

Nine fresh, sequential calls used vmhost CT117 (digital server) and CT100
(slmodemd), with downstream fixed at **48000** by the peer's accepted four-field
`AT+MS=92,0,300,48000`. The server used `AT+MS=V92,0`, `AT+PIG=0`,
`AT+PQC=0`, `ME_V92_PCM_UPSTREAM=1`; the peer used
`SLM_V92_PCM_UPSTREAM=1 DM_V92EC_BYPASS=1`, the sinc resamplers and 0.25
headroom. `+PQC=0` permits short Phase 1/2, but this batch did not test
profile-reuse Quick Connect; MOH was not enabled. Diagnostic
`ME_V92_UP_DRN=10..13` selected the forced rates; a final **unforced** control
(`ME_V92_UP_DRN=0`, the noise-selection rule) independently selected 36000.

Each CONNECT-gated call sent simultaneous, deterministic pseudorandom binary
streams in both directions. Each receiver compared every byte against its
role-specific SHAKE-256 stream and required a final mutual SHA-256 verification
acknowledgement before reporting success. The same stream prefixes were reused across fresh calls;
these are repeatability tests, not independent random-seed coverage. Escape
recognition was disabled during binary traffic. Passes require the requested
upstream / 48000 downstream, complete mutual payload verification and no
post-DATA retrain or fallback. Short calls had a **180 s payload deadline**;
bytes below are **received and verified**, not queued to the PTY.

| upstream bit/s | calls | requested bytes per direction per call | verified upload bytes per call | upload measurement | result |
|---|---:|---:|---:|---|---|
| 36000, short baseline / post-sweep control / unforced control | 3 | 262144 | 262144 | ~63.0 s, **33.29 kbit/s** | all pass |
| 36000, long repeats | 2 | 1048576 | 1048576 | **250.489 / 250.011 s**, **33.49 / 33.55 kbit/s** | both pass |
| 37333 | 2 | 262144 | **149160** | ~180.09 s, **6.63 kbit/s** | both time out |
| 38666 | 1 | 262144 | **102351** | ~180.05 s, **4.55 kbit/s** | times out |
| 40000 | 1 | 262144 | **27143** | ~180.06 s, **1.21 kbit/s** | times out |

The five passing calls verify **2883584 bytes (2.75 MiB) in each direction**,
with complete mutual SHA-256 acknowledgements. The two long calls carry
binary payload for over four minutes each. All five report zero upstream
rejected frames and have no post-DATA recovery. The unforced control's
33.29 kbit/s upload agrees with the forced 36000 short controls; no rate-rule
margin or production default was changed.

The four failed calls **did negotiate their requested upstream rates**, kept
48000 downstream, and their downstream receivers each matched all 262144 bytes.
They failed because upload delivery remained incomplete at the deadline,
not because a received application byte differed from the reference. Their
saved upload prefixes independently match the expected binary stream. The
harness then terminated its owned modem processes; these are bounded
throughput failures, not claims that the peer spontaneously hung up.

All nine calls have **zero missing receive RTP packets, nonunit sequence
deltas and non-160 timestamp deltas**. All need one startup retrain near
21.44–21.46 s and enter DATA at 39.59–39.75 s; none retrains or falls back after
DATA. This rules out receive-RTP loss in these captures, not every possible
DSP or peer interoperability defect. Periodic LAPM statistics in the 38666
and 40000 calls show REJ transmissions and T401 expirations. The 37333
and 38666 calls still report **zero upstream rejected frames**: that diagnostic
counter is not proof of low BER or useful throughput. In particular, the
older paced/numbered-line 37333 result above did not establish sustained
incompressible-payload capacity.

Rates 41333 through 48000 were not qualified in this batch after all three
tested steps above 36000 degraded. These results establish the best-performing
tested setting on this build/peer/path, not an absolute hardware or implementation
ceiling; different constellation design, equalisation or interoperability fixes
could change it. They do not qualify Quick Connect, live §9.8/§9.11 renegotiation
or modem-on-hold.

The subsequent [bit-level investigation](v92_upstream_trellis.md) identifies a
concrete limitation in our frame-local trellis decoder: retaining state metrics
and about 6 ms of traceback removes all observed errors over a matched
3447416-bit interval of the **actual live 37333 decoder input**. That is an
offline receiver result. The **production streaming fix is now live-qualified**:
2 × 1 MiB each direction at 37333 and 1 MiB each direction at 38666, about
**33.98 / 34.34 kbit/s verified upload**, plus short passes at 40000/41333
(~30 kbit/s). Across eleven passing calls it verifies **5.75 MiB per direction**.
The clean 42666 repeat fails before B1u lock, not in the streaming decoder;
the first 42666 attempt was transport-contaminated. The normal selector and
margins are unchanged, and an unforced long control still selects 36000.
See the topic note for the complete matrix, negative control, RTP accounting
and remaining acquisition/hardware/MOH/renegotiation boundaries.

The isolated Linux executable **for the pre-fix sweep above** is the same MOH-clock-fixed build documented
above, SHA-256
`bcb49335cf86e2e57dfa24005f2b15f8730ad7cac506a4cadd6a1793ec87179e`:
`f8d32c64` plus the `417dc430` signalling correction, without the Mac's pending
SpanDSP edits. Local disposable provenance is
`artifacts/v92-upstream-sweep/` (`grading-report.json`, `grade_results.py`,
endpoint/driver scripts and per-call server/client archives); vmhost keeps
`/root/v92-upstream-sweep/`. Independent archive grading rechecks payload
bytes, rates, recovery traces and RTP accounting. Server, peer, endpoint and
host-driver processes were confirmed stopped after the final unforced control.

## Precoded upstream margin raised to 4σ (2026-11-19)

*Superseded the same day by the section below: the precoder now has to earn
its place, and `V92_UPSTREAM_MARGIN_PRECODED` is 3.0 again.*

`V92_UPSTREAM_MARGIN_PRECODED` (v90.c) is now 4.0, up from 3.0, matching
the unprecoded margin. The digital side designs the CPd from the TRN2u σ.
TRN2u is 4-point PAM at high levels, where G.711's steps are wide enough
that loop noise ahead of the network A/D rarely moves a codeword, so that σ
can be mostly equaliser residual. Data's small points take the whole noise.

In the browser lab, with −66 dBm0 of analogue-loop noise and Quick Connect,
the CPd was designed on σ 4.39 DS0 and data measured 6.7 DS0. At 3.0 the
48000 upstream rejected 2,105 frames in 350 s, and a 64 KB file never
finished in 600 s. At 4.0 it kept 48000, rejected no frames, and moved the
file in 20.4 s. An 8.0 scratch build also rejected none, which is how
spacing was confirmed as the lever. Clean and −76 dBm0 lines keep
48000/56000.

**Live cost, measured 2026-11-19 against slmodemd** (Proxmox rig, CT 100
slmodemd_map vs CT 117, `/root/margin_ab.sh`, 3 alternated pairs, 150 s,
PQC=0, \N3, payload both ways). Every call connected V.92 54666/54667, and
both arms rejected 0 upstream frames in 120 s of data (rms distance to the
nearest level 23.0–23.6 DS0). Lines carried were the same: A 28,200–28,400,
B 28,150–28,550 each way. The only difference was the PCM upstream rate: A
(3.0) chose 36000 on all three calls and B (4.0) chose 34666 on all three,
one step lower (−3.7%), not the 32000 the old comment predicted.

**No pre-CPd upstream signal sees the data-level noise (measured
2026-11-19).** The plan was to measure σ at the levels data uses and return
to 3.0. It can't be done before the CPd. In the lab, the TRN2u σ read 4.39
DS0 clean, 4.39 at −86, 4.38 at −76, 4.39 at −66 and 4.25 at −61 dBm0. The
lab's TRN2u arrives at LU_rx 5959 DS0, so both levels (2665, 7995) sit in
µ-law segments with 128- and 256-step widths. Counting the loop model's
effect per second at −61 dBm0 (noise rms 14 DS0): during TRN2u it changed
0.000 of the upstream codewords. In data it changed 27%, with a rms move
of 12.7 DS0. Splitting TRN2u's within-level spread by level doesn't help:
the inner level read 4.36 against 4.39 pooled, at every noise level.
TRN1u (±LU) and SUVu/CPu sit at the same high levels. TRN2u is a 4- or
8-point constellation (8.7.6, Tables 28/29), with no small levels to read.

The noise first shows in data: the data-mode refit residual is 1.4 DS0 on a
clean line and 5.8 DS0 at −66 dBm0. Designing on it would take a V.92
rate renegotiation (9.8) that carries the data-mode σ into a new CPd, and
the engine does not run V.92 renegotiation yet. The erasure itself
depends on the lab's flat, sample-aligned loop. The analogue modem's TRN2u
codewords reach the network quantiser unchanged, so noise smaller than half
a step disappears. A real loop smears TRN2u across the quantiser, so its σ
there also carries quantisation error. The margin stays at 4.0.

## V.92 9.8 rate renegotiation, and the precoder only where it gains (2026-11-19)

**What is built.** The digital modem now starts V.92 9.8 rate
renegotiation itself (`modem_engine.c`, `me_v92_rn_*`; `v90.c`), and our
analogue role answers it (`v92_analogue_phase4.c`, 9.8.2.2).

- **Trigger** (`me_v92_rn_check_locked()`). Data mode re-solves the upstream
  equaliser every 2 s, and each solve's residual is the data-mode σ. After
  B1u's two solves, the mean of six is compared with what the CPd's spacing
  holds at the least margin any design uses:
  2 × margin used × design σ = 2 × 3.0 × allowed σ. The trigger fires above
  1.10 × allowed σ, or on 4 rejected frames, at most `ME_V92_RN_MAX` (2)
  times a call.
- **Digital side** (9.8.1.1).
  - Rd starts on a data-frame boundary. V.92 data frames don't start on our
    160-sample blocks, so the mapper runs up to the boundary mid-block first.
  - The receiver re-arms for TRN2u: four-level decisions with the decision
    feedback restored (`v92_p3_eq_restore_feedback()`).
  - Ru/R̄u are found with `v92_rsig` (V.92 8.5.5). A least-squares refit over
    4000 TRN2u symbols starts just after R̄u, and the SUVu/CPu decoder is
    fresh.
  - SUVd holds the CPd (up to `V92_RN_SIGMA_WAIT_SYMBOLS`) until the fresh
    TRN2u σ is in. The CPd is then designed on max(TRN2u σ, data-mode σ),
    since `v90_set_v92_upstream_sigma_floor()` carries the data-mode figure
    across.
  - A CPu or CPus (Table 24) arms B1u. B1u's lock ends the exchange.
- **Analogue side** (9.8.2.2). On the Rd-to-R̄d transition in data mode it
  sends Ru for 384T and R̄u for 24T on a frame boundary. TRN2u follows from a
  reset scrambler and differential encoder (8.7.6 as amended); it may end
  after 2400T once SUVd is in. Then SUVu/CPu, E2u and B1u.

**The null precoder (finding).** The 2,105 frames the −66 dBm0 lab line
rejected at margin 3.0 weren't the margin's fault. On that loop the feedback
equaliser gains nothing: σ reads 4.32 DS0 with and without it. Even so,
TRN2u's feedback taps came out at ±1 LSB, `lp1 = 8`, and the CPd took the
*precoded* 3.0 margin on a σ that never earned it.

After a renegotiation, the refit's taps were fitted to noise
(|p1| ≤ 0.025). The analogue modem precoded with them, which moved x(n) off
the codec grid that the CPd points sit on and added the network A/D's
quantisation noise. B1u's feed-forward solve then left 0.0039 LU (23 DS0)
against 0.0007 LU unprecoded. B1u never locked, and the §9.6.1 E timeout
retrained the call.

The precoder now goes into the CPd only where the feedback equaliser's σ is
at most 0.9 × the feed-forward one (`V92_PRECODER_MIN_GAIN`). Below that the
CPd carries no coefficients and the unprecoded 4.0 margin applies.
`ME_V92_PRECODER=2` precodes whatever the gain; fast.list uses it to keep
the precoded path covered on a clean loop. Against slmodemd the gate is
nowhere near: σ is 23.66 DS0 with feedback against 104.63 without. So
`V92_UPSTREAM_MARGIN_PRECODED` is back at 3.0.

**Offline (engine_pair_test `--loop-noise-db`, the lab's loop, 40 s holds).**
- On defaults:
  - −66 dBm0 needs no renegotiation: 48000/56000, 0 upstream frames
    rejected. The residual is 5.2 DS0 against an allowed 4.32 × 4/3 = 5.76.
  - −76 dBm0 and clean are the same (residual 2.0 and 1.9).
- Forced with `ME_V92_RN_RATIO=0.5`:
  - At −65 and −69 dBm0, two renegotiations each completed both ways at
    48000/56000, with 0 frames rejected afterwards (rms distance to the
    nearest level 6.0 and 3.5 DS0).
  - At −66 and −67 dBm0 the renegotiation completed on our side, but the
    analogue role failed its strict B1d check and retrained (one adjacent
    codeword, `d9` sent as `db`). That's a downstream issue of the analogue
    role, not 9.8: the loop's noise reaches the analogue receiver only as
    whole-codeword flips at small levels, so its TRN2d decision error reads
    0.0 and CPu thinning never sees the noise.

**Browser lab** (WASM rebuilt, `test-reliability.mjs` 7/7). −66 dBm0 V.92
Quick passes with the 64 KB file, as do the −86/−76 dBm0 rows and the rest.

**Live against slmodemd** (Proxmox rig, CT 100 slmodemd_map vs CT 117,
`/root/margin_ab.sh rn98 3`: 3 alternated pairs, 150 s, PQC=0, payload both
ways). A is this change and B is the 4.0 build. Every call connected V.92
54666/54667 and rejected 0 upstream frames in 120 s of data (rms distance to
the nearest level 23.1–23.3 DS0, last residual 22.7–23.3 against a design σ
of 23.66). A chose 36000 on all three calls and B chose 34666 on all three.
Lines carried were the same: A 28,250–28,600 and B 28,350–28,500 at the
peer DTE. No call renegotiated or retrained. slmodemd's data residual sits on
the design figure, so a live 9.8 exchange is still unexercised; it has only
run in the engine pair.

## The analogue role behind a codec: noise as codeword flips (2026-11-19)

**Symptom.** Forced 9.8 renegotiation (`ME_V92_RN_RATIO=0.5`) at
`--loop-noise-db` 50 and 51: the digital side completed, but the analogue
role's B1d frame 47 had 12 bit errors (`d9` sent, `db` decided) and the call
retrained. 49 and 53 passed by luck of the draw.

**Cause 1: TRN2d can't see this noise.** `engine_pair_test`'s `bearer()` adds
the loop noise and requantises it to G.711, as an ATA's codec does. So every
sample the analogue receiver gets is a codec level. A decision on a grid point
reads e = 0 exactly, and the noise only shows when a whole codeword moves to
its neighbour. V.90 §8.6.5 maps TRN2d through CPt, which uses loud points.
Their codec step is many times the noise, so over 20,202 TRN2d symbols at
noise 50 the decision error was 0.0 with zero off-grid samples.
`design_cpu()` (V.92 9.6.2) therefore never thinned the CPu, and the
renegotiation offered the Phase 3 CP unchanged.

**Cause 2: the margin is to the codec's threshold, not the midpoint.**
`d9`/`db` are Ucodes 38/36, 64 apart (step 32), with `da` between them and
off the grid. A noise of more than half a step (16, ≈ 2σ) turns `d9` into
`da`. That's a tie between the two grid points, and `slice_ucode()` gives ties
to the smaller magnitude, so it comes out as `db`. Measured against
the midpoint, the same pair looks 4σ safe. That is the spacing rule
`build_cp()`'s DIL plan uses (§8.5.2).

**Fix** (`v92_analogue_phase4.c`).
- `count_flip()` runs on every symbol sliced on CPt or CP: TRN2d, MP, B1d and
  data mode. It counts, per decided Ucode, the decisions that could show a
  flip up or down (the neighbour is off the grid) and the flips seen.
  `flip_sigma()` solves Σ count × Q(h/σ) = flips for σ, where h is the
  half-step to that neighbour. The counts are kept across a 9.8 exchange, so
  the data mode before Rd (9.8.2.2.1) feeds the new CPu.
- It reads 7.86 at noise 50 (the loop's rms is 2500 × 10^(−50/20) = 7.91) and
  6.93–7.04 at noise 51 (7.04). No flips gives 0, so a clean loop loses
  nothing.
- When the flip σ exceeds the TRN2d σ, `design_cpu()` uses it and measures
  each pair of neighbours with `pair_margin()`: the distance to the codec
  threshold, with ties counted as lost. On a linear input the TRN2d σ
  governs and the margin stays half the spacing. The margin is still 3σ.

**Result** (engine pair, forced renegotiation, 18 s hold, two renegotiations).
- Noise 45, 47–53 and 55 all complete both renegotiations with no B1d failure
  or retrain, and the payload is intact.
- At noise 50 the CPu kept 466 of 479 points (drn stays 22, 56000). At 45 it
  kept 359 of 383 (drn 21, 54666), and at 55 it kept 514 of 515.
- The initial CPu is unchanged: TRN2d shows no flips, so σ is 0 there, as
  before.
- fast.list rows at noise 50 and 51 require "codec thresholds" and forbid
  "B1d validation failed".

**Open.**
- ~~`v90_analogue_phase4_build_cp()` plans the Phase 3 CP from the DIL with
  midpoint margins.~~ Done the same day: the DIL planner now uses the codec
  thresholds too, and its noise floor had been reading 0.60σ
  (docs/v90_constellation_selection.md, "Behind a codec"). With Phase 3
  planning the margin, the 9.8 CPu redesign now finds nothing to thin at
  −45 to −55 dB. On defaults, V.92 at −50 dB no longer retrains.
- ~~The V.90 analogue role's §9.6 renegotiation re-offers the Phase 3
  CP.~~ It now redesigns the CP on the same measurement
  (docs/v90_analogue_role.md, "§9.6 renegotiation CP redesigned on codeword
  flips").

### Late rate renegotiation and the startup B1d deadline

The analogue side used current downstream readiness to decide whether the
9.6.2.2.1 startup watchdog was still armed. The 9.8.2.2 Rd-to-R̄d transition
clears that readiness while waiting for the new B1d, so a late renegotiation
immediately expired the old timer and retrained. The engine now latches the
first successful B1d for the startup deadline and reports renegotiation
complete only when the new downstream B1d is ready too.

With Rd forced 16 s into data (about 21 s after Phase 3 started), the engine
pair completes the exchange without retraining, in both µ-law and A-law.
Each regression transfers 64 KiB exact in each direction. The answering DTE
stops reading for 18 s to keep the upstream transfer pending across Rd.

### Delayed SUVd must not extend TRN2u past 16008T

In a 9.8.2.2 response, the analogue transmitter used to send TRN2u until
it decoded SUVd, with no upper bound. 9.8.2.2.3 caps TRN2u at 16008T
(2.001 s); 9.8.2.1.3 then sends SUVu while waiting for SUVd. CPu still
waits for SUVd. This does not change the normal early transition when SUVd
is available or the 12000T bound during startup.

The regression silences the downstream for 2.4 s after Rd with S10
disabled. In both laws SUVu begins at 16008T without SUVd, renegotiation
finishes once the signal returns, and 64 KiB in each direction arrive
byte-exact without a retrain.
