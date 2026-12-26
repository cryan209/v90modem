# V.91 conformance audit (ITU-T V.91, 05/99)

**Update 2026-10-17: every row of the table below is closed (the sections after it are the original 2026-10-16 audit, kept for the reasoning; "Progress" at the end says what was done). The only open items are things no in-tree test can confirm: see "Still not verifiable here".**

Audited 2026-10-16 by reading the whole Recommendation (`ITU Docs/T-REC-V.91-199905-I!!PDF-E.pdf`,
~870 lines of text, 14 pages) against `v91.c`, `vpcm_v91_session.c`,
`vpcm_cp.c` and the live path in `modem_engine.c` (`v91_live_*`).  Code was
read, not run; no test was executed for this note.

## Headline

The start-up *signals* are mostly right.  The **data-mode line encoding is not
V.91** -- it is a bring-up codec that only interoperates with itself -- and the
control channel, retrain, escape-to-V.34 and timers are absent from the live
engine.  Nothing has met a foreign V.91 implementation; I know of none to
test against.

Rough scoring by clause (done = matches the text, partial = right shape or
only on the loopback/session path, missing = not there):

| Clause | Subject | State |
|---|---|---|
| 6.1 / 6.2 | Rates 28000..64000 step 8000/6, K 15..42, 8000 baud | done (`vpcm_cp_drn_to_k`: K = drn+14, drn 1..28) |
| 6.3.1 | GPC scrambler on the primary channel | done: the V.90 5.4 encoder scrambles with GPC in data mode (`v91_tx_codewords`) |
| 6.3.3 - 6.3.8 | V.90 5.4 encoder: bit parsing, modulus encoder, mapper, differential encoding of sign bits, sign assignment, mux | done: `v90_map_sr0_frame` / `v90_demap_mapped_frame`, Sr = 0, S = 6 |
| 6.3.9 / 6.4 | Control channel (96-bit sequence, Table 3) | done (slip pattern, cleardown bit 16, retrain bit 17, CRC); checked by the spec decoder |
| 6.5 | Transparent mode | done, live 2026-10-17 (`ME_V91_TRANSPARENT`); data bits are the codewords, no control channel |
| 7.1 | B1 = 12 codewords from mapping binary ones through the data encoder | done (two frames of ones through the encoder) |
| 7.2 | CP (Table 4) | done: reserved bits zero, multiple-of-6 length, variable gamma read live; spec decoder checks every CP |
| 7.3 | DIL; default DIL (Table 5) | done (`v91_default_dil_init` matches N=125, LSP/LTP 12, SP 0FC0, TP 0FFF, H=1, training 124,0,123,1...62) |
| 7.4 - 7.7 | Eu / Es / Ez / Em lengths and initialisation | done (12/12/24/12 symbols); init rules covered by loopback tests only |
| 7.8 | INFO (Table 6) | done, all bits live (26 DIL, 27 control channel, 40/41 transparent) |
| 7.7 / 7.9 / 7.10 | Em / J / PHIL | done, live behind `ME_V91_SPECIFY_DIL=1` (2026-10-17); default start-up still asks for the default DIL |
| 7.11 | SCR, multiple of 6 symbols | done |
| 8.1 | V.8 selection, 75 +/- 5 ms silence | done (V.8 `V8_PSTN_PCM_MODEM_V91` picks it; `V91_PHASE1_SILENCE_SYMBOLS` 600) |
| 8.2 | Start-up Figures 1-3 | Figures 1-3 live (Figure 3's zero-length DIL on the transmit side only) |
| 8.3 | Escape to V.34 (no INFO' in 1.5 s, no B1 in 10 s, INFO0a/c handshake) | done: 1.5 s INFO' and 10 s B1 timers escape to V.34 |
| 8.4 - 8.5 | Retrain, 10 s timer, loss of frame sync | done: retrain from data mode with a 10 s timer; reacquiring the grid without a retrain (8.5 "by another means") not attempted |
| 8.6 | Cleardown via drn=0 or control channel bit 16 | done: control channel bit 16 and CP drn = 0 (a peer's drn 0 now ends the call instead of escaping to V.34) |
| 8.7 | Transparent grant needs verified unrestricted 64k channel | done for what a DIL can show: codeword-exact DIL (polarity or any change fails it) and no robbed LSBs; both CPs must grant, bit 41 clears down |
| 8.8 | 4-wire leased line | n/a (same start-up) |
| 9 | Test loop 3 (V.54) | done 2026-10-17: `AT&T3` (circuit 141) / `AT&T0`; circuit 142 reported in the trace |
| 5 | Circuits, DTE interface | PTY via `data_interface.c` with V.14/V.42 covers 5.2 |

## Data-mode encoding is not V.91 (the important gap)

6.3 says the encoder "is defined in 5.4/V.90 and Figure 1/V.90" with Sr = 0,
S = 6.  `v91_tx_codewords` / `v91_rx_codewords` (`v91.c`, ~1560-1700) instead:

- split K as evenly as possible over the six frame intervals
  (`v91_bits_per_interval`: `k/6` plus one for the first `k%6`), where V.90
  5.4.2 parses by the modulus-encoder shell structure;
- feed those bits straight in as an **ordinal into the CP mask** -- no
  modulus encoder (5.4.3);
- use the sign bit as raw user data -- no differential encoding of sign bits
  (6.3.6: "applied continuously to all sign bits"), no sign-assignment
  (5.4.6), no mux (5.4.7);
- apply **no scrambler** to the data (6.3.1).

`v91_select_b1_ucode` is labelled "Bring-up mapper" in the source: it picks a
codeword from K/interval/position arithmetic rather than "binary ones mapped
using the selected data mode" (7.1).

Net effect: the two-instance call at 52000 proves our own TX and RX agree
with each other, and the robbed-bit alignment work sits on top of that.  A
spec-conformant peer would see a differently coded, unscrambled stream.  The
fix is mostly reuse: V.90 already has the 5.4 encoder (`v90.c`, `V90_TX_DATA`
modulus encoder) and V.91 only differs in Sr = 0, S = 6 and symmetric use, so
this should be a wiring job, not a new DSP block -- the same pattern the
`vpcm_*` layer already uses for V.92.

## CP layout

`vpcm_cp_encode_bits_fixed_fill` writes the **V.90 Table 14 CP**.  V.91
Table 4 keeps the same sync/drn/ack/constellation structure but:

- bits 30:32, 35:50, 52:67, 69:84, 86:101, 129:135 are "reserved, set to 0 by
  the transmitter".  We drive them with V.90 content (silence request,
  shaping redundancy, codec A-law at 35, upstream rate mask 36:48, TRN1d
  gain 52:67, shaping coefficients).  A conformant receiver ignores them, so
  this is tolerable on the wire, but a V.91 CP should have them zero.
- the live engine **repurposes `upstream_rate_mask` (bits 36:48) for the
  robbed-cadence alignment request**.  That is our private extension inside
  reserved bits; only our own receiver understands it.
- the length is wrong: Table 4 runs `272+gamma` start bit, 16 CRC bits, one
  fill bit, then zeros "to the next multiple of 6 bits" (SCR/CP are mapped six
  symbols at a time).  The shared encoder pads a fixed 3 bits
  (`156 + 136 n` total), which for one constellation is 292 against the
  spec's 294.  `v91_live_rx_*` also requires the exact length, so a peer's CP
  would not parse.
- the CRC span (which bits are excluded) was written for V.90 and has not
  been checked against the V.91 text.

## Control channel (6.3.9, 6.4, Table 3)

Not implemented at all.  INFO bit 27 (request control channel) is encoded and
decoded but nothing honours it, and the spec requires the peer to supply it
"if and only if" requested.  That removes: digital-slip detection (the 16-bit
pattern 0111011111111010), in-band cleardown (bit 16), retrain warning
(bit 17), the 54-bit secondary channel, and the 125 bit/s it costs (every 64th
data frame, all six sign bits, differentially encoded but not scrambled).

This is also why sample slips are fatal to our live alignment: V.91 itself
expects a slip detector, and our robbed-cadence phase tracking
(`g_v91_*_abs_pos`) is the stand-in.

## Procedures

- 8.2.1.8: CP within 1.5 s of Eu/Em -- not enforced.
- 8.3: INFO' within 1.5 s and B1 within 10 s, else escape to V.34 with
  INFO0a/INFO0c -- not present; `v91_live_rx_fail_locked` retrains the V.91
  state flag and sets `ME_HANGUP`.
- 8.4/8.5: 10 s recovery timer exists as a boolean only.
- 8.7: the live INFO never sets bit 40/41, so transparent 64k is never
  requested live.  The session path negotiates it and denies it on a detected
  robbed trunk.

## What is solid

Start-up signal construction and parsing (Ez/INFO/Eu/DIL/SCR/CP/Es/B1 as
signals), the INFO frame, the default DIL, DIL-driven DRN selection, and
undeclared robbed-bit detection with odd-ucode restriction are all coded
against the text and exercised by the loopback tests
(`vpcm_loopback_test.c`) and `make v91-serial-pair-test`.

## Suggested order of work

1. Replace the bring-up data mapper with the V.90 5.4 encoder (Sr=0, S=6),
   scrambled and differentially coded per 6.3, and make B1 real.  Highest
   value: without it nothing else can interoperate.
2. Fix the CP: V.91 Table 4 field set, reserved bits zero, multiple-of-6
   length; move our robbed-cadence request out of the reserved CP bits (send
   it in the control channel's secondary data or a private INFO bit nobody
   else reads).
3. Control channel (Table 3) with slip detection, then retrain/cleardown on it.
4. 8.3 timers and escape to V.34, 8.4/8.5 recovery timer, transparent request live.  (J/PHIL/Em: live 2026-10-17.)
5. V.54 loop 3 (clause 9) last.

## Peer availability

The V.91 text pins the data-mode encoder to V.90's by reference (6.3.2 -
6.3.8), uses V.90's DIL (7.3, 7.9) and the V.90 INFO0 handshake for the V.34
escape, and its CP is V.90's with the V.90-only fields reserved.  It is
V.90's downstream applied in both directions over a 4-wire digital path
(Appendix I: ISDN or T1/E1 end to end).  No third-party V.91 implementation
is known to us; the only on-wire reference is the text, so the way to
validate 6.3 without a peer is a spec-only decoder in the style of
`tools/v90_trn2d_spec_decode.py`, run on our own transmit tap.

## Progress (2026-10-16)

Closed in the code, with the loopback suite (`vpcm_loopback_test --all-tests`),
`make test-fast` (550 passed) and the live two-instance call
(`tools/v91_serial_pair_test.py`, now `--mode v91` and `AT\N0`) all green:

- **Data-mode encoder (6.3, DONE).**  `v90_map_sr0_frame()` (new, `v90.c`) is the
  transmit twin of `v90_demap_mapped_frame()`: GPC scrambler, first six bits as
  signs, the rest through the 5.4.3 modulus encoder, descending-label mapper,
  differentially coded signs.  `v91_tx_codewords` / `v91_rx_codewords` use them;
  the bring-up ordinal mapper is gone.  The capacity rule is now 5.4.3's
  2^K <= prod(Mi) rather than "each interval carries K/6 bits".
- **B1 (7.1, DONE).**  Two frames of binary ones through the encoder, with the
  scrambler and differential state running on from Es.  Receive side demaps and
  checks ones; it skips the first 23 bits only when it has no descrambler
  history.
- **CP length (7.2, DONE).**  `vpcm_cp_encode_bits_v91` / `vpcm_cp_decode_bits_v91`
  pad to a multiple of 6 (`vpcm_cp_v91_length_for`).  The live receiver now reads
  the length from the dfi field (variable gamma) instead of assuming the
  template's.  Correction to the audit above: the reserved CP fields were
  already zero (`vpcm_cp_init` zeroes them); the only stray bits were CP bit 35
  (codec law, now 0 -- INFO bit 39 carries it) and the `upstream_rate_mask`
  alignment hack, which is gone.
- **Live CP exchange (8.2.1.8-8.2.1.10, DONE).**  CP repeats, CP' (ack bit) once
  the peer's CP is in, Es+B1 after a CP' sent and a CP'/Es received.  The CP we
  send names the constellation and rate for the PEER's transmitter (7.2), so it
  carries the robbed intervals seen on our receive path
  (`vpcm_cp_apply_robbed_bit_safe_slots`); our transmitter and B1 follow the
  peer's CP, our receiver follows ours.  Each direction therefore runs its own
  rate.  The old robbed-cadence "alignment" (TX padding to a cadence phase,
  carried in a reserved CP field) is deleted: the spec's per-interval
  constellations do the job.  Live robbed-trunk simulation passes at phases 1-5
  (phase 0 still fails occasionally at the DIL stage, receive code unchanged by
  this work).
- **Robbed LSB written as 1 (2026-11-19, FIXED).**  Every simulation used to
  *clear* the robbed LSB, but a trunk writes its A/B signalling bit there, often
  1.  Odd Ucodes have LSB 0 in both laws (checked over all 64 in each), so a 1
  turned U into U-1 on the robbed interval: `V91_SIM_ROBBED_LSB=1` failed every
  attempt at B1 (the other side then escaping to V.34 showed up as a CP decode
  failure).  The `v91.c` decoders (`v91_rx_b1_codewords`, `v91_rx_codewords`)
  now clear the LSB in every interval whose CP constellation is odd-only
  (`vpcm_cp_odd_only_intervals`) before demapping.  A 1 there can only be the
  trunk's, so this is exact, needs no alignment between the DIL and the data
  framing, and serves the live engine and the offline harness alike (a first
  version folded by absolute position in `modem_engine.c` and was removed).
  Live, `make v91-serial-pair-test` runs phase 2 with LSB 0, 1 and alternating
  (A/B bits that differ): over 4 runs each no attempt failed in V.91
  start-up, and the harness's other failures (control-channel cleardown not
  seen, CONNECT timeouts, a missing payload) hit all three arms, the LSB=0 arm
  most (7 of 10 attempts).  Offline, every robbed-bit simulation goes through
  `vpcm_v91_rob_codewords`, and `vpcm_loopback_test --robbed-tests` (13 cases,
  both laws) runs in `tests/fast.list` with `V91_SIM_ROBBED_LSB=1` and `=2`;
  `--all-tests` keeps the cleared case.  The same three bit values run through
  the live engine in `tests/fast.list` as `engine_pair_test` V.91 calls over a
  robbed trunk (phase 2, both laws, 16 KiB each way, ~0.4 s each); with the
  fold disabled the set and alternating rows fail.  Before the decoder change those runs
  failed at B1/Es, and one test asserted that robbing changes no codeword at
  all, which holds only when the trunk clears the bit; it now checks that
  only the robbed slot's LSB changes and that the data still decodes.  Not
  covered: no real robbed-bit trunk has been tested.
- The harness: `tools/v91_serial_pair_test.py` had silently stopped selecting
  V.91 (the V.8 offer no longer advertises it by default) and passed only about
  half the time at baseline because V.42 detection raced on loopback.  It now
  forces `--mode v91` and `AT\N0`.  Remaining failures are V.8 timeouts on
  loopback, before any V.91 code runs.

Still open: control channel (6.3.9/6.4), 8.3 escape to V.34 and its 1.5 s / 10 s
timers, 8.4/8.5 retrain and the recovery timer, J/PHIL/Em and the transparent
request on the live path, V.54 loop 3, and a spec-only decoder run on our own
tap (the only validation available without a peer).  Test-only note: the
robbed-bit startup test no longer asserts that B1 survives an unrestricted
constellation under robbing (it is real scrambled ones now and does not).

### Control channel (6.3.9, 6.4) -- added 2026-10-16

- `v90_map_sr0_frame_cc` / `v90_demap_mapped_frame_cc` carry the six control
  bits in the sign positions: differentially coded, not scrambled, and the
  scrambler/descrambler do not advance over them.
- `v91.c`: Table 3 sequence (slip pattern `0111011111111010`, cleardown bit 16,
  retrain bit 17, 54 secondary bits, CRC over bits 0:77), one six-bit chunk
  every 64th data frame starting with the first data frame; a receiver that
  counts frames verifies pattern + CRC per 96 bits and flags a slip after two
  bad sequences in a row (`v91_cc_slip_suspected`).  The CRC span (bits 0:77,
  INFO-style init and bit order) is read from the text by analogy with the INFO
  CRC; there is no peer to confirm it.
- Supply-iff-requested is honoured: the transmitter inserts the channel when
  the peer set INFO bit 27; we request it by default (`ME_V91_CONTROL_CHANNEL=0`
  turns the request off).  Primary rate drops by 125 bit/s; the live block fill
  asks `v91_tx_bytes_for_frames()` for exactly what 8 frames need.
- 8.6: a local hangup from data mode sets bit 16, waits for the current
  sequence to finish plus 0.5 s, then drops the bearer; the receiving side
  clears down on the bit.  A peer retrain warning (bit 17) currently ends the
  call (no retrain procedure yet), and a slip ends it too (8.5 without a
  re-acquisition attempt).
- Tests: `test_v91_control_channel` (data byte-exact across CC frames, flags,
  secondary bits, slip) and the live pair test, which now also hangs up and
  checks the peer saw the bit.

### Escape to V.34 and retrain (8.3, 8.4, 8.5) -- added 2026-10-16

- **Start-up (8.2.1.2-8.2.1.4).**  INFO now repeats until the peer's INFO has
  been received, then INFO', Eu and the DIL follow (the old script was a fixed
  Ez/INFO/INFO'/Eu/DIL burst, which only works when both ends start together).
  The receiver also finds INFO by its onset (sliding 62-symbol window gated on
  the `1111 01110010` opening in time order and checked by CRC), so a peer that started first
  or is retraining under us (8.4.2) is picked up without seeing its Ez.
- **Escape (8.3).**  On the TX clock from the start of INFO sending: no INFO'
  within 1.5 s, or no B1 within 10 s, or any start-up receive failure, calls
  `start_v34_training()`; V.34's Phase 2 then supplies INFO0a/INFO0c.  Live
  with `V91_TEST_ESCAPE_AFTER_MS` (both ends escape, V.34 connects, payload
  flows).  The natural deadline decisions are now covered by the deterministic
  bearer-clock tests described below; these do not replace a live stalled-peer
  test.
- **Retrain (8.4, 8.5).**  A frame decode failure, a control-channel slip, or a
  peer retrain warning (bit 17) re-runs the start-up from data mode with the
  data stack paused (not restarted, so LAPM survives) and a 10 s timer; a
  retrain that cannot complete ends the connection, as does a fifth in one call.
  A local request warns the peer on bit 17 first and starts once that sequence
  is out (`V91_TEST_RETRAIN_AFTER_MS` drives it).  Reacquiring the frame grid
  without a retrain (8.5 "by another means") is not attempted: after a slip
  the control-channel phase is lost as well, so a retrain is the honest answer.
- **Live evidence.**  A real media glitch (an RTP gap of idle codewords inside a
  data block) used to hang the call up; in these runs it now shows up as
  "retrain #1: frame decode failed" on both ends and the call survives.
- Pair test: `make v91-serial-pair-test` now also runs `--retrain` and
  `--escape`.  Still open: transparent-mode request on the live
  path, V.54 loop 3.

### Spec-only decoder (`tools/v91_spec_decode.py`) -- added 2026-10-16

A receiver written from the Recommendation text that imports nothing from the
tree.  `tools/v91_serial_pair_test.py` records both transmit taps
(`VPCM_G711_TAP_DIR`) and runs it on every default pair call; the decoder
applies each stream to the CP that the OTHER stream sent (7.2: a CP configures
the peer's transmitter).  It checks Ez, every INFO frame (sync, CRC, fill), Eu,
the default DIL symbol by symbol against Table 5 / V.90 8.4.1 (1500 symbols, 0
mismatches), SCR as descrambled ones, every CP (start bits, reserved bits,
length a multiple of 6, CRC), Es, B1 as descrambled ones, every data frame
against the CP constellations, every control-channel sequence (slip pattern +
CRC) and the test payload as 8N1 characters in the primary bit stream.  It
accepts our transmit side of a real call on all of those.  Sensitivity checked
by corrupting taps: one flipped DIL symbol, one flipped SCR sign and a flipped
data byte are each reported.

What that does and does not establish: the Ucode/sign mapping, scrambler,
mixed-radix descending-label encoder, differential signs, DIL, CP layout and
length are checked against the text.  The CRC conventions are not independent:
CP uses the V.90 convention validated against a real analogue modem's CPt;
the INFO CRC span (bits 12:41) and the control-channel CRC span (bits 0:77)
are our reading by analogy, so a peer could still disagree on those two.

**Finding.**  The decoder shows an idle gap of about 3000 symbols between B1
and the first data frame (3270 in one run).  V.91 has data follow B1 directly
(8.2.1.11, 7.1), so a conformant peer would try to decode our idle as data and
lose frame sync.  The gap is an artefact of the live engine (the RX discards
the packet after B1 while it waits for the local TX to finish, then the TX
inserts a guard packet); removing it needs B1 followed immediately by the first
data block and the receiver switching to data in the same codeword stream.
That is the next conformance fix.

### B1 to data with no gap (8.2.1.11, 8.2.1.12, 7.1) -- fixed 2026-10-16

The spec decoder showed ~3000 idle symbols between B1 and the first data frame.
Cause: the engine entered DATA only when BOTH directions were done, discarded
the rest of the RX packet after B1, sent a guard packet and padded to a frame
boundary.  Now each direction goes live on its own: the transmitter starts data
in the next codeword after B1 (in the same RTP packet when B1 ends mid-packet)
and the receiver decodes the codeword after the peer's B1 as the first data
frame (frame grid = B1's end).  The data stack goes online once both are live;
bytes decoded before that are the peer's idle marks and are dropped.  The
decoder now requires zero idle symbols there and passes on every pair call.

Things found on the way:
- The `V91_TEST_RETRAIN_AFTER_MS` hook had been consumed before the call was in
  DATA, so `--retrain` had never exercised a locally requested retrain; fixed.
- The host (a busy Mac) stalls both processes for 100-224 ms at the same
  instants, which empties the default 200 ms jitter buffer and puts idle
  codewords into the stream; the engine then retrains, as designed.  The pair
  test now runs with `ME_JB_MS=320`, retries a failed attempt in a fresh
  process (a real bug fails all three), and the `--escape` variant checks the
  escape and the start of V.34 Phase 2 on both ends rather than a finished V.34
  call (which is slow and timing-sensitive here).

### J / PHIL / Em on the live path -- 2026-10-17

`ME_V91_SPECIFY_DIL=1` sets INFO bit 26 and runs the specified-DIL start-up of
8.2.1.5-8.2.1.7 (Figures 2 and 3) in `modem_engine.c`: the TX script builder
chooses Eu+DIL (both default), J then Em+DIL (peer default), or J/nothing
followed by PHIL until the peer's J is in (`V91_LIVE_TX_PHIL`, escape to V.34 if
it never arrives); the receiver gains J and PHIL/Em stages
(`v91_j_length_from_prefix()` finds the end of J from its header, so no length
is assumed).  The descriptor we request is the default one, so the DIL check
and rate selection are unchanged -- only the sequence differs.  A zero-length
DIL from the peer is handled on the transmit side (Em alone), but we never
request one, so that path has no test.

`tools/v91_serial_pair_test.py --specify-dil {caller,answerer,both}` (in
`make v91-serial-pair-test`) passes with data both ways, and
`tools/v91_spec_decode.py` checks J (framing, Table 12 CRC span, descriptor
fields), PHIL (none when the DIL is already known, some when waiting) and Em on
our taps.  Both ends are this tree, so a foreign peer's J is still unverified;
the decoder's J CRC span mirrors `v90_dil_crc16_bits`, not an independent read.

#### Specified-DIL role tracing and regression checks -- 2026-10-18

The serial pair harness puts `ME_V91_SPECIFY_DIL` in each child's environment.
After V.8 selects V.91, both roles enter `v91_live_start_locked()` and
`v91_live_begin_startup_locked()`. The latter resets per-call state, reads the
option, sets `g_v91_local_specify` and selects `g_v91_rx_dil_expect`.
`v91_live_fill_info()` advertises the request in Table 6 bit 26;
`v91_live_build_info_ack_eu_dil()` sends J for the local request, while
`V91_LIVE_TX_PHIL` waits for the peer's J before sending Em and that peer's DIL
(7.7, 7.9, 7.10, 8.2.1.5-8.2.1.7). The RX J stage uses
`v91_j_length_from_prefix()` on descrambled bits, validates the complete
descriptor using a saved coder state, and preserves the live coder state for
PHIL/Em. Each end's request governs its own received DIL.

The harness now explicitly sets the option to zero on unselected ends, so an
inherited environment cannot change a caller-only or answerer-only test.
It passes the expected roles to the transmit-tap decoder, which checks INFO
bit 26 against the test arm as well as decoding J/PHIL/Em, payload and
cleardown. Primitive tests exercise incremental J acquisition through its exact
end in both laws, malformed synchronization, and prefix lengths for zero,
odd/even and maximum segment counts and pattern block boundaries. These
changes preserve raw G.711 octets, sample accounting and the DSP constants.

Validation: the rebuilt `sip_v90_modem` passed `--specify-dil caller`,
`--specify-dil answerer` and `--specify-dil both`, each with `--attempts 1`.
All three passed bidirectional PTY payload, transmit-tap decoding (including
the expected INFO flags), and control-channel cleardown. The rebuilt
`vpcm_loopback_test --primitive-tests` passed in both laws. These are local
pair/primitive checks, not hardware or foreign-peer interoperability evidence.
An additional caller-only run with inherited `ME_V91_SPECIFY_DIL=1` passed
in isolation, including the tap's role assertions. Its first run alongside
other pairs reached data mode with the intended per-role settings, then hit
data-frame decode failures and failed the cleardown check; that failure is
retained as a separate outcome, not a negotiation pass.

### Transparent mode and V.54 loop 3 -- 2026-10-17

**Transparent (6.5, 8.7).**  `ME_V91_TRANSPARENT=1` sets INFO bit 40, `=2` also
bit 41.  A request from either end is granted (CP bit 18, drn 28) when the DIL
we received was codeword-exact with no robbed LSBs; transparent mode runs only
when both CPs grant, otherwise the CP parameters are used non-transparently, or
both ends clear down if a requester set bit 41.  B1 is 12 codewords of ones and
data bytes are the codewords themselves (64000 bit/s); there is no control
channel and no 8.4-8.6 machinery.  `v91_serial_pair_test.py --transparent
{caller,answerer,both}` covers grant, refusal on a robbed trunk
(`--robbed-phase 2`) and bit-41 cleardown; the spec decoder checks B1 and the
raw data stream on our taps.  What a DIL cannot show (a gain or an A/D pad that
preserves codeword identity does not exist, so this is complete for the DIL
itself) is a channel that degrades only data patterns; nothing checks that.

**Loop 3 (clause 9).**  `AT&T3` is V.24 circuit 141 asserted by the DTE (`AT&T0`
releases it; other `&T` values are ERROR, as the analogue and remote loops do
not exist here).  The decoded line data goes back to the transmitter instead of
the data stack, the DTE's own data waits, and underrun is padded with binary
ones.  Circuit 142 (test indicator) is on while the loop is closed; there is no
physical or AT-visible circuit for it, so it is reported only in the trace
(`V91 loop 3 ON/OFF`).  `--loop3` in the pair test closes the loop at the
answerer, checks the caller gets its data back, the answerer's DTE sees none, and
normal data resumes after `AT&T0`.  The loop is below error control, so with
V.42 the peer would see its own frames reflected: use it without EC.

**Still not verifiable here.**  The INFO and control-channel CRC spans are
checked by `tools/v91_spec_decode.py` (written from the text), but no foreign
V.91 peer exists to confirm them, and the same holds for J.  Nothing else in the
audit table is open.

### 8.6 and the closing pass -- 2026-10-17

A peer CP with drn = 0 used to be reported as a start-up receive failure, which
escaped to V.34 and kept the call up; it is now cleardown (`ME_HANGUP`).  A local hangup in
non-transparent mode without a control channel now takes the other 8.6 route:
retrain (8.4.1), then CP with drn = 0 (sent twice, then the line is held about
1 s so the peer's jitter buffer drains them before the bearer drops).  With a
control channel it still uses bit 16; in transparent mode 8.4-8.6 do not apply
and the bearer simply goes.  `v91_serial_pair_test.py --no-control-channel` checks
the peer logs "peer cleardown (CP drn 0)" and the spec decoder confirms our tap ends in a retrain start-up whose CP has drn = 0.  The CP-within-1.5-s rule (8.2.1.8) is our obligation, not something to
enforce on the peer, and is met by construction (the DIL we receive lasts about
0.19 s).  The earlier note that our robbed-cadence request sat in reserved CP
bits was already obsolete: it was deleted on 2026-10-16 and the spec decoder
checks the reserved bits are zero.

### Receive-buffer capacity and retry safety (6.3, 6.3.9)

`v91_rx_codewords()` previously kept consuming frames after filling the output
buffer. Whole undelivered octets accumulated in its 64-bit bit reservoir;
continued input could overflow it and trigger out-of-range shifts. The new
regression reproduced state consumption on the first case (drn 1, no control
channel, output capacity one byte short).

Non-transparent receive now computes the complete block's primary-octet count
before decoding, including residual bits and the six sign bits replaced by the
control channel every 64th frame. Insufficient capacity returns zero with
unchanged state and output, so the caller can retry the same codewords. This is
an API safety improvement, not a wire-format change; no samples are inserted,
removed or transcoded. Transparent-mode behavior is unchanged.

Validation: `vpcm_loopback_test --primitive-tests` and `--all-tests` passed.
The new capacity test covers all 28 rates, both G.711 laws, control channel
on/off and frame-counter wrap (224 configurations, two consecutive blocks per
configuration). Each block checks rejection with an output buffer one byte
short, unchanged state/output, then byte-exact decoding with exact capacity.
The second block exercises carried bit residues and a nonzero frame phase.
These are local regression checks, not foreign-peer or hardware evidence.

### Bearer-clock startup and recovery deadlines (8.3-8.5)

The live engine checked startup/retrain expiry against the end of the TX packet
it was about to generate rather than its beginning. That can expire the timer
up to one packet early (20 ms with a 160-codeword packet). It now checks the
elapsed bearer clock at the beginning of the packet, and treats the deadline
itself as expired rather than waiting for a strictly greater counter value.
Timer decisions are shared with `v91_training_timeout()` in `v91.c`:

- No INFO' at 12000 codewords (1.5 s) from the start of INFO: escape to V.34.
- INFO' received but no B1 at 80000 codewords (10 s), from the same origin:
  escape to V.34; receiving INFO' does not restart the B1 deadline.
- During retrain, use the separate 80000-codeword recovery interval from
  clamping circuit 104, and terminate on expiry instead of escaping to V.34.
  Receiving B1 alone does not disable recovery while local TX is unfinished.

The primitive suite has 22 deterministic cases covering the codeword before,
at and after each deadline, pre-INFO silence/Ez time, received INFO'/B1,
retrain precedence, large counters and independent repeated calls. No
wall-clock sleeps or forced-escape hook are involved in these decision tests.
`vpcm_loopback_test --all-tests` passed. The rebuilt engine also passed normal,
`--retrain` and `--escape` SIP serial pairs, each with `--attempts 1`; the normal
pair included transmit-tap spec decoding and control-channel cleardown. These
pairs validate integration and successful recovery, but the escape pair still
uses the existing forced hook: natural expiry with a stalled peer and
foreign-peer/hardware interoperability remain untested end to end.

## D-Modem SIP interop, 23 November 2026

D-Modem `84d3a3c` dialled our answerer over local SIP with PCMU. Three
startup differences surfaced in order:

- INFO sync was sent as `01001110`. Table 6/V.91 specifies `01110010`
  in time order. D-Modem accepted INFO and sent INFO' after the correction.
- D-Modem's DIL replaced the six negative µ-law zeros at the start of the
  Ucode 0 segment with positive zeros. Both codes have zero voltage
  (Table 1/V.90). The receiver now records this sign change, excludes
  Ucode 0 from the CP it sends and declines transparent mode (§8.7/V.91).
- D-Modem started B1 with zero scrambler and differential state. The
  receiver accepts that encoding only if both B1 frames decode entirely to
  ones (§7.1/V.91) and carries the resulting state into data reception.

The call negotiated 52000 bit/s from D-Modem to us and 62666 bit/s in the
other direction. V.42 LAPM established with V.42bis and both ends received
1900 bytes exactly.

## Rate step-down on a repeat receive failure, 1 December 2026

The open list used to carry "V.91 upstream mask and data-mode renegotiation"
(from the July bring-up notes). Neither is in the Recommendation. CP has no
rate mask: bits 35:101 are reserved and sent as 0 (Table 4), and the spec
decoder checks that. There is no renegotiation either. The only way to a new
rate is a retrain (8.4), which reruns the start-up from 8.2.1.2, and each
receiver picks its own drn in its CP (Table 4 bits 20:24).

Our retrains did that, but nothing made them pick a lower rate. A retrain
measures the DIL again, and the DIL cannot show errors in data, so
`v91_select_drn` landed on the same drn. A line that failed at that rate went
through the four-retrain limit at one rate and hung up.

Now, when our receiver fails in data (control-channel frame sync loss, or a
frame that will not decode; 8.5), `v91_live_rx_failure_retrain_locked()`
retrains as before and holds a verdict until the peer's start-up is seen. The
verdict is `v91_live_rx_failure_verdict_locked()`, called at Ez sync or at the
INFO onset.

A retrain the peer starts without the optional bit 17 warning (8.4.1) also ends
our data in a decode failure. In the first test runs that made the caller step
down on the answerer's retrains. So it must not count:
- A peer that retrained first is already sending its 75 ms of silence and Ez
  when our decode fails. Its start-up arrives within 600 + 2 x 48 + 160
  codewords of the failure (measured: 680).
- A peer answering our retrain cannot start until a round trip later.
- Inside that bound the loss is logged as the peer's retrain and ignored.

Otherwise, if the previous receive failure was at the same drn and data ran
less than `ME_V91_STEPDOWN_WINDOW_MS` (default 30000; 0 turns it off), our drn
ceiling for the call drops by one step (8000/6 bit/s). A single failure keeps
the rate: one slip is not a rate problem. A retrain we start on request, a
local cleardown and transparent mode are unaffected.

Test: `v91_serial_pair_test.py --rx-fail` (in `make v91-serial-pair-test`).
`V91_TEST_RX_FAIL_AFTER_MS=1500` and `V91_TEST_RX_FAIL_COUNT=2` on the
answerer fail its receiver 1.5 s into each data period, through the same
path. The answerer's receive rate goes drn 19, 19, then 18 (52000, 52000,
then 50666). The caller judges both of those retrains the peer's and keeps
transmitting at 19 itself, and payload flows both ways after the step. This is
our own endpoints on loopback: the trigger is simulated, and no foreign peer
has retrained against us.

**The loopback pair's losses were a test-setup fault, not V.91 (2026-12-01).**
Each SIP leg lost 0.3-0.8% of its RTP packets, in 3-5 packet bursts after
85-105 ms receive gaps, in both directions at once. V.91 rides through none of
that, so start-ups (INFO', CP decode) and retrains failed at random:
`--retrain --attempts 1` passed 2 of 8 at 30664b6d.

The sender was not at fault. `rtp-tx.csv` had continuous sequence numbers and
no send stall over 40 ms, and every `pjmedia_transport_send_rtp` returned
success. The kernel was not at fault either: "dropped due to full socket
buffers" stayed flat, and `lo0` carried 25 packets in a call of 1300.

The cause was the address. The caller binds the address it uses to reach
`--sip-server 127.0.0.1`, but the answerer had no SIP server and no
`--bind-addr`. pjsua therefore advertised the default route's interface:
WireGuard's `utun4` (10.69.220.8, route flags LOCAL, through the WireGuard
network extension). Our "local" RTP went through the tunnel driver.

Both ends now bind 127.0.0.1, as `sip_loop_test.py`, `sip_clearmode_test.py`
and `multi_line_test.py` already did. Six `--retrain` runs then passed 6/6,
with no mid-call loss and no receive gap over 40 ms. The only missing packets
are the last few after the answerer hangs up. On a real bearer the media
address is set by `--bind-addr` or the route to the SIP server, as before.

That exposed one real defect. `--transparent caller --transparent-cleardown
--robbed-phase 2` failed every time, at HEAD too. 8.7 says that with bit 41
set "the modems shall cleardown if either fails to grant the request", but
each modem only checked when its data transmitter started. The faster one
(the requester) hung up first, and the other saw a dropped call instead of a
cleardown. A modem that refuses the request knows at its own DIL analysis,
before its CP goes out. It now sends that CP with drn = 0 (8.6, the existing
CP-drn-0 path: twice, then 1 s for the peer's jitter buffer to drain). The
check at data start stays as the backstop for a peer that refuses. The row now
passes 3/3.

## Retrain, escape and transparent mode against D-Modem, 1 December 2026

`tools/soak/dmodem_v91_call.py` runs one live call with D-Modem's `dmodemd`
(eceac3b) as the caller and us as the answerer. It runs on CT 128 over SIP/RTP
with no registrar: dmodemd (`SIP_LOGIN=anonymous`, `ATX3`) dials our URI. Its
rows use D-Modem's own test switches (`DSP_V91_RETRAIN`, `DSP_V91_MUTE`) and
ours (`V91_TEST_*`, `ME_V91_TRANSPARENT`). The first run passed only the
baseline and plain transparent mode. Four defects were ours:

- **Ez inside INFO.** D-Modem's INFO leaves bits 27 and 33:41 clear, so 32 zero
  bits in a row (12:43) hold one sign: 32 identical negative Ucode 66
  codewords. That is a 24-symbol Ez match inside every one of its INFOs. Our
  receiver took Ez as start-up sync and began collecting INFO mid-frame. Every
  retrain then failed at INFO, and we hung up at once. Our own INFO sets bit
  27, which ends the run at 16, so our pair never saw it. Ez is now only
  traced. The start-up marker is the onset of INFO (fill, frame sync and CRC,
  Table 6), whether or not Ez came first. During a retrain, an INFO that does
  not decode is hunted for again until the 8.4 10 s timer runs out, instead of
  ending the call.
- **A retrain opened with 75 ms of silence and Ez.** 8.4.1 and 8.4.2 say a
  retrain continues "in accordance with 8.2.1.2", which is INFO. D-Modem took
  our silence for a dead line ("retrain: no signal") and started its own
  retrain. A retrain now sends INFO immediately, and D-Modem answers it as
  8.4.2 intends ("the remote retrains"). The step-down verdict (above) assumed
  that silence: its bound is now two data blocks plus one RTP chunk (256). A
  peer that retrained first has its INFO in or just after the block that
  failed. Live against D-Modem it measured 44. A peer answering our retrain
  needs a round trip (at least 320) plus INFO's 62 symbols.
- **20 ms of idle before a cleardown retrain's INFO.** The cleardown,
  warned-retrain and test-hook paths returned with the rest of their 20 ms
  packet still idle (Ucode 0). They now fill it with the retrain's start-up.
  `tools/v91_spec_decode.py` now requires a retrain to open with INFO within
  one data block (48 symbols) of the last data frame. It no longer accepts
  silence or Ez there.
- **Escape to V.34 deadlocked (V.34 11.2.2.2.1).** Both modems give up on V.91
  at about 1.5 s (8.3). D-Modem's single INFO0c arrived while we were still in
  V.91. It then held Tone B, waiting for our reversal, while we sent Tone A
  for 55 s waiting for INFO0c. Our answerer only acted on the second half of
  11.2.2.2.1 (a repeated INFO0c), because its Tone B detector runs only after
  INFO0c. The INFO0 stage now counts Tone B (20 zero bits outside a frame, on
  a real carrier), as the call side already did for Tone A (11.2.2.1.1). It
  then repeats INFO0a with bit 28 clear. D-Modem repeats INFO0c, and Phase 2
  proceeds.

Matrix after the fixes, two rounds, every row 2/2:

| Row | Result |
|---|---|
| baseline | 52000 (to us) / 62666 (to D-Modem), LAPM, 20/20 lines each way |
| D-Modem retrains 3 s into data | we answer (8.4.2), V.42 carries on, 20/20 each way |
| we retrain 1.5 s into data | D-Modem answers, 20/20 each way |
| D-Modem silent in V.91 | both escape (8.3), Phase 2 by 11.2.2.2.1, V.34 data mode |
| we abandon V.91 start-up | both escape, V.34 data mode |
| we request transparent mode | D-Modem never grants it (its 16-bit audio merges +0 and -0), so the call goes on at 52000/62666 |
| the same with bit 41 | no data mode. D-Modem hangs up when it reads our INFO, not by CP drn = 0 (8.6); either is accepted |

The escape rows were first graded only on reaching V.34 data mode, because
plain V.34 against D-Modem's pump lost data with no V.91 in the call. The
cause was our B1 calibration: D-Modem's B1 turns to data after 8 mapping
frames (`dmodem_interop.md`, 1 December). Since that fix, the escape rows and
the `v34` row carry 20/20 lines each way at 33600, and every row is graded on
its lines.

## Retrain after a muted bearer (§8.5)

A 100 ms one-way digital mute in DATA used to lose the whole call. The
muted receiver failed a data decode and immediately sent INFO; the other
end answered and advanced to INFO' and DIL while its transmit direction
was still muted. The first end then had no peer INFO', and the other ran
out of SCR waiting for the peer's DIL.

When a failed data block ends in at least three idle codewords, the receiver clamps
104 and waits for signal return before beginning the §8.4 INFO exchange.
The first non-idle codeword is fed to the retrain receiver, not discarded:
it could start the peer's own INFO. This is a bearer interruption, not a
reason to step down the data rate. The original §8.5 deadline remains in
force after signal return. Idle detection ignores sign and masks a known
robbed LSB only at its negotiated receive cadence. Transparent data has no
PCM framing to lose and is not subject to this wait.

Loopback tests deliver 32 KiB byte-exact each way after a 100 ms mute in
µ-law and in A-law with a simulated robbed LSB, and after a two-second
A-law mute. A sustained mute, or one ending just 100 ms before the
deadline, both produce NO CARRIER at 10.02 s from the start of the mute
(one 20 ms media block of granularity). Transparent mode transfers the same
32 KiB each way through a 1.8 s mute without retraining. The tests check
§8.5's recovery timer independently of [V.250 S10](carrier_loss.md#s10-on-framed-v91);
neither test covers live SIP or hardware.

### Independent sippymodem interoperability (2026-12-26)

- V.8 Table 5's PCM indicator must accompany V.91-only PCM offers (CM/JM modulation category `0x65`, not `0x45`). The response still obeys the received CM's PCM category constraint.
- V.91 §7.9 and V.90 Table 12 permit a peer J requesting far longer DIL than our 2048-byte temporary or 4096-byte TX script allowed; the peer requested 128 segments of 48 samples (6144 codewords). Build Em and DIL directly in a TX buffer sized from the descriptor limits.
- `ME_V91_SIPPY_COMPAT=1` requests a specified DIL (sippymodem does not accept our default-DIL-only exchange), resets the transmit data coder at B1, and excludes the 16-bit slip detection pattern from the control CRC. V.91 §7.1 defines B1 but does not explicitly define the coder initialization; V.91 §6.4 references V.34 §10.1.2.3.2 (exclude frame sync from CRC), but does not explicitly classify the slip pattern. Preserve the deployed conventions when compatibility is off.
- Offline codeword pipes, sippymodem `aa3d8c515bc44e5fb0dde58a9985a887e44d16fe`, 32 KiB each direction exact on both caller roles and both G.711 laws; 52 kbps toward this engine, 64 kbps toward sippymodem. No hardware/sip claim. Existing default V.91/V.90/V.34 regression calls passed.


### Measured 64k framed V.91 (2026-12-26)

The descriptor-only rate heuristic recommended DRN 19 (52 kbps) even with an exact digital bearer. The default DIL exercises 125 unsigned codes, not all 128. Explicitly requesting the remaining three probes all 256 wire codewords in each of the six symbol slots. An exact observed match at every slot/code pair (1536 observations), without even a single changed codeword, permits the normal CP capacity/ceiling calculation to reach DRN 28. Missing coverage, sign collapse, LSB changes, or non-LSB corruption do not authorize the higher rate. A descriptor alone never proves this. Robbed-bit detection, mask capacity, and the rate ceiling still apply.

`ME_V91_FULL_DIL=1` enables the complete probe without Sippymodem's other conventions; `ME_V91_SIPPY_COMPAT=1` also enables it. The default DIL startup remains unchanged (52 kbps framed). Full DIL still uses normal non-transparent V.91 coding and control channel, not transparent DS0 bypass.

Both caller roles and both G.711 laws against unmodified Sippymodem passed at 64,000/64,000, four calls each transferring 262,144 independent pseudorandom bytes per direction (2 MiB total) without retraining. Control channel was enabled in both directions; 64 kbps is the gross modulation rate. The bench uses offline codeword pipes, not SIP/hardware. Engine pair tests: default 52k, full-only and compatibility-enabled 64k (32 KiB each way, both laws), compatibility with alternating robbed bit at slot 2 safely selected 52k (16 KiB each way). Robbed-bit suite exercises incomplete probes, descriptor-only analysis, a single altered bit, robbed cadence, and hard corruption.

### Independent live SIP/RTP qualification (2026-12-26)

The 64k implementation at 02b5eaf0 and Sippymodem
aa3d8c515bc44e5fb0dde58a9985a887e44d16fe were run as separate SIP
processes through real localhost UDP, with 20 ms G.711 RTP, 120 ms
jitter buffers, required LAPM and no compression. All four combinations
of caller role and G.711 law passed; two combinations also redialled
without restarting either daemon. Six clean calls transferred 65,536
pseudorandom bytes each way, exactly; simultaneous payload goodput was
44.4–47.2 kbit/s per direction, versus 64 kbit/s gross modulation.
All calls cleared down after guarded escape and ATH.

A separate lab-only Sippymodem build discarded one accepted incoming
RTP datagram during a 256 KiB duplex transfer. The 160 concealed samples
caused control-channel sync loss; the engine completed one retrain in
1.90 s and returned to DRN 28 both ways. The full 262,144 bytes each
direction matched in 48.193 s. No changes to the deployed peer or ATA
were needed. Total across the seven calls: 1,310,720 exact bytes.
This tests direct digital SIP, not an analogue path or an actual WAN.

Reproduce clean calls with `tools/v91_sippy_sip_test.py --v90 ABSOLUTE_BINARY
--sippy ABSOLUTE_BINARY --caller v90 --law PCMU --size 65536 --calls 2
--out FRESH_DIRECTORY` and repeat both roles/laws. Use a separate
instrumented peer for `--drop`: discard one 160-octet RTP payload after
source/type validation when the file `drop-one-rtp` appears in the working
directory. Do not use that switch with an unmodified peer.
