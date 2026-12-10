# Taking the analogue side of a V.90 call

This software has always been the **digital** modem: it injects PCM codewords
downstream and consumes a constellation the peer chose. The analogue role is
the other half — the side with a D/A → loop → A/D hop, which is therefore the
side that measures the line and decides the constellation (§5.4.3).

Wanting it is not academic. Every receive test in this tree is fed by our own
transmitter, so a wrong-but-self-consistent assumption is invisible; and the
analogue side of the loopback harness is the grader for the entire digital-side
suite, so if a convention is wrong in shared `vpcm_*` code, both ends agree and
the peer still fails. Running our analogue side against a real digital modem
breaks that circularity.

## Status: live through Phase 4, B1/B1d and V.42 detection

`ME_V90_ROLE=analogue` completes Phases 2–4 against the Eicon DSP emulator,
starts genuine V.34 B1/data upstream, decodes PCM B1d/data downstream and has
reached V.42 detection.  The remaining live blocker is upstream quality: the
Eicon asserts a rate-change condition and currently falls back to full retrain
before LAPM establishment.

V.90 §9.6 is implemented in both analogue-role directions.  A digital-initiated
Rd/R̄d transaction is answered with S/S̄, CP/CP′, E/B1 while receiving optional
TRN2d, MP/MP′, Ed/B1d.  The analogue side can initiate the same transaction;
setting Table 14 bit 30 also runs the CPs/CPs′, Ed/silence, conditioning SCR,
clear CP and Rt/R̄t second pass required by §9.6.2.1.  Mapper, carrier and RRC
state are preserved at the data-to-S seam, while B1/B1d state is reset at the
specified boundary.  The 5000 ms plus round-trip Ed deadline is enforced with
a conservative SIP-path allowance.

```bash
ME_V90_ROLE=analogue VPCM_ME_VERBOSE=1 ./sip_v90_modem \
    --sip-server <registrar> --username <ext> --password <pw> \
    --pty-link /tmp/v90modem
```

Then `ATD<the digital modem's extension>` on the PTY. `ME_V90_ANALOGUE_HOLD=1`
keeps the call up after Phase 3 for capture; `ME_V90_ANALOGUE_DIL` picks the
descriptor to request (`measurement` by default, or `none`, `default-ja`,
`courier-style`, `smartlink-adi`, `smartlink-adi-qc`);
`ME_V90_ANALOGUE_UINFO` sets the preferred U_INFO (78 by default; values below
67 are rejected and INFO0d's power limit may clamp it further);
The analogue modem transmits SCR during DIL by default (§9.3.2.9).
`ME_V90_ANALOGUE_SCR=0` selects silence for comparison. For a controlled §9.6 interoperability run,
`ME_V90_ANALOGUE_RATE_RENEGOTIATE_MS=<ms>` initiates renegotiation that long
after B1d; `ME_V90_ANALOGUE_RATE_RENEGOTIATE_SILENCE=1` selects the CPs echo-
reconditioning path.  Both are off by default.

V.90 §9.5.2 retrain is also live for the analogue role.  Phase 3 and §9.6 Ed
expiry initiate 70 ± 5 ms silence followed by Tone A; a byte-exact downstream
1200 Hz detector responds after more than 50 ms of Tone B.  Both paths restart
the borrowed SpanDSP context directly at §9.2.2.1.3 (the INFO0 exchange is not
repeated), then re-enter the normal L1/L2, INFO1d/INFO1a and Phase 3 handoff.

### Analogue-side clause audit closure

The remaining clause-level omissions identified after the data path came live
are now closed:

- Table 10 bits 40:49 carry the measured 1050 Hz offset, or -512 when the
  required accuracy is unavailable.
- U_INFO is constrained to 67..127 and clamped against INFO0d's maximum digital
  transmit power; the receiver uses the effective value actually transmitted.
- Table 10 bits 34:36 select 3200, 3000 or 3429 only when INFO1d enables it.
- §9.3.2.8's zero-length DIL proceeds with a conservative eight-level,
  28-kbit/s CP and a Table-17-valid CPt instead of waiting for a measurement
  that cannot exist.
- §9.7 cleardown is recognized from MP drn=0, and local hangup runs §9.6 long
  enough to send a complete CP with drn=0 before releasing SIP.
- §9.4.2 and §9.6.2 deadlines use Phase 2's measured RTDEa rather than fixed
  SIP allowances.

### The four modules

- [`v90_analogue_tx.c`](../v90_analogue_tx.c) — the §9.3.2 signals: S, S̄, PP,
  TRN, Ja carrying the Table 12 DIL descriptor, SCR.
- [`v90_analogue_rx.c`](../v90_analogue_rx.c) — the §8.4 signals coming back:
  Sd, S̄d, TRN1d, Jd, J'd and DIL, as a codeword state machine. The downstream
  *is* the DS0 stream, so there is no V.34 receiver in the analogue role at all.
- [`v90_analogue_phase3.c`](../v90_analogue_phase3.c) — the join, which is
  where §9.3.2's conditional structure lives: Ja ends on the Sd-to-S̄d
  transition, S starts on Jd, S̄ on J'd, and §9.3.2.10's S/S̄ pair on having
  enough DIL. Four events, and nothing else crosses.
- `modem_engine.c` — V.8 offers the role, SpanDSP runs Phase 2, and
  `prepare_v90_analogue_phase3_locked()` takes the modulator over at the seam.

### Where the engine hands over

SpanDSP's transmit stage reaching `FIRST_S` is the end of its Phase 2: INFO1a
has gone out and V.34's own S/S̄/PP/TRN would be next. §9.3.2.1 starts from the
same point with V.90's sequence, so the modulator is taken over there and
SpanDSP's Phase 3 never runs. Its *receiver* stops being fed at the same
moment — what arrives from then on is PCM codewords, and a V.34 demodulator
fed those reports events about signals that are not present.

`g_v90` — the digital-side Phase 3 state — is never created on an analogue-role
call. Every digital Phase 3/4 site in the engine is already guarded on it, so
leaving it unbuilt is what keeps the digital transmitter out of a call that
announced itself analogue, rather than a flag each of those sites would have to
remember to check.

Two things the engine had to get right beyond that:

- **U_INFO has to agree with INFO1a.** The analogue modem chooses the Ucode the
  digital modem will train Sd and TRN1d on (§8.4.4, §8.4.5) and announces it in
  Table 11 bits 25:31 — and its own receiver has to expect W = 16 + U_INFO.
  SpanDSP had the field hard-coded to 78, so `v34_set_v90_u_info()` was added
  and both ends of the engine read the same value.
- **The Phase 2 notch moves.** §8.2.3.1 puts the analogue modem's INFO at
  2400 Hz and the digital modem's at 1200 Hz — the mirror of the digital role,
  so the notch that removes our own CC echo goes on 2400, not 1200.

### What a run prints

`VPCM_ME_VERBOSE=1` logs each §9.3.2 stage as it is reached on both sides, and
at the end the measurement and what it implies:

```text
[ME] V.90 analogue RX: TRN1d (Sd 64 reps, S̄d 8 reps, TRN1d 0T, Jd 0 frames)
[ME] V.90 analogue TX: silence (post-Ja)
[ME] V.90 analogue Phase 3 complete: … 13 Jd frames (4-point), DIL 4200 symbols
[ME] V.90 analogue DIL measured: 65 Ucodes, 65 usable, gain -3.01 dB, …
[ME] V.90 analogue constellation: Mi = … drn=…, 44000 bps
```

That last line is the reason for the whole exercise: on the analogue side the
constellation decision is ours, derived from a measurement rather than offered
blind (docs/v90_mi_negotiation.md).

## Live against a real digital modem: through Phase 2, into the V.90 page

Dialled the Eicon card under emulation (`../modem-dsp-emu`, `./run
native-tower`) on 2026-08-10, both ends G.711 µ-law. The card completes Phase 2
with this side as the analogue modem, reads our INFO1a, and switches its
firmware to the V.90 page:

```text
[adsp] TrnProgress 0x0042 -> 0x0044 -> 0x0046 -> 0x004f  INFO_RX complete=0x0001
[adsp] overlay request page 14 V.90 DPCM -> 0x026a served
[adsp] bootpage 7 INFO (V.34/V.90 phase 2) -> 14 V.90 DPCM
```

Getting there took three fixes, each one found by a call. **Two of them are
now obsolete** — see "Measured live against the card (run 55)" below: with the
§9.2.2.1.3–9.2.2.1.6 choreography corrected the card sends INFO1d unprompted,
so neither `ME_V90_ANALOGUE_INFO1D_TIMEOUT=info1a` nor a raised
`ME_V90_ANALOGUE_INFO1A_REPEATS` is needed, and the latter is now harmful.
They are kept here because the reasoning is what led to the real fix:

1. **§9.2.2.1.8 — Tone A before INFO1a.** SpanDSP took the V.34 call-modem
   branch at the end of L1/L2 and sent INFO1a straight away. V.90 swaps the
   roles: the analogue modem is the *calling* party, and after probing it
   transmits Tone A and conditions its receiver for INFO1d (§9.2.2.1.8), only
   answering with INFO1a once that arrives (§9.2.2.1.9). Table 11 shows why the
   order matters — INFO1a bit 25 selects the carrier and bits 26:29 the
   pre-emphasis for the digital-to-analogue direction, both answers to what
   INFO1d offered. The digital modem waits to detect Tone A before sending
   INFO1d (§9.2.1.1.7), so sending INFO1a first deadlocks both ends.
2. **This card never sends INFO1d at all.** Decoding its own transmit
   (`./vpcm_decode --v34` on the capture) finds INFO0d at 4830 ms and no INFO1d
   anywhere in 26 s. It sits in its INFO receive states — `INFO_RX event=1,
   complete=0`, over and over — waiting for INFO1a, whose bits 37:39 are what
   its firmware reads to choose the V.90 page (the decision chain is pinned in
   the sibling project's Session 194–195). §9.2.2.2.4 offers two responses to a
   missing INFO1d, retrain or INFOMARKSa, and neither reaches this peer:
   INFOMARKSa *replaces* the Tone A it is waiting for. `ME_V90_ANALOGUE_INFO1D_TIMEOUT=info1a`
   sends INFO1a instead. Opt-in, because it is not one of the two.
3. **One INFO1a is not enough.** §8.2.3.1 permits a group of INFO sequences,
   and the digital side of this same code already repeats INFO1d four times for
   exactly that reason. INFO1a went out once, and a peer that arrives at its
   receive state late never completes a frame. It now repeats, four times by
   default and `ME_V90_ANALOGUE_INFO1A_REPEATS` more.

The recipe that reaches page 14:

```bash
cd ../modem-dsp-emu && ./run native-tower --run <n>      # answers as 6001
ME_V90_ANALOGUE_INFO1A_REPEATS=40 \
ME_V90_ANALOGUE_INFO1D_WAIT_MS=12000 \
ME_V90_ANALOGUE_INFO1D_TIMEOUT=info1a \
SIP_FORCE_PCMU=1 ME_V90_ROLE=analogue VPCM_ME_VERBOSE=1 ./sip_v90_modem \
    --sip-server <registrar> --username 6000 --password 6000 \
    --local-port 5062 --rtp-port 4100 --pty-link /tmp/v90modem-analogue
printf 'ATD6001\r' > /tmp/v90modem-analogue
```

`SIP_FORCE_PCMU=1` is not optional: the first attempt negotiated A-law against
a µ-law endpoint, and a transcoded DS0 cannot carry Phase 3 at all.

### Where it stops, and why the evidence points back at us

The card enters page 14, runs its Phase 3 states `0x0060` → `0x0074` for about
four seconds, sends **no Sd at all** (`./vpcm_decode --v90` finds none, and that
scan tries every U_INFO), then falls back to `0x0024` and retrains.
`run54.adsp.csv` shows `tx_ptr` going `0x3764` → `0x0000` at the page boundary
and staying there, which matches the sibling project's Session 47 note about
page-local transmit state.

**Superseded — see run 55 below.** This section's conclusion was right: the
divergence was on this side, in the tone choreography. The card now advances to
`0x007a` and validates our Phase 3, though it still transmits no Sd.

**Do not read that as an emulator defect.** The same card under the same
emulation has reached full V.90 data mode against two different analogue
modems and produced a `CONNECT` from a CX93001 (Sessions 87, 190, 237). A peer
that behaves correctly gets Sd out of it. Three things say the remaining
divergence is on this side:

1. **The workarounds are the symptom.** A conformant analogue modem does not
   need `ME_V90_ANALOGUE_INFO1D_TIMEOUT=info1a`, and does not need INFO1a
   repeated forty times. The card sends INFO1d to real modems; that it does not
   send one to us means our Phase 2 is still not presenting what §9.2.1.1.7
   requires before it will — Tone A at the right moment, after the L1/L2 it is
   expecting.
2. **§9.3.1.1–9.3.1.3 make Sd conditional on Ja.** The digital modem conditions
   its receiver to detect Ja, waits up to 500 ms, and only then transmits Sd.
   A card sitting in page 14 with nothing to transmit is consistent with never
   having detected our Ja, and our Ja has no foreign grader: `v90_analogue_tx_test`
   demodulates it with our own inverse mapping, which cannot catch a convention
   that is wrong but self-consistent — the exact trap the Eicon fixture caught
   twice on the receive side.
3. **Our analogue side did not complete Phase 2 against our own digital side
   either** — analogue stalled at `FIRST_B_INFO_SEEN`, digital at
   `V90_PHASE2_B_INFO0_SEEN`, each waiting for a reversal from the other. That
   was a reproduction with no card in it, and it is **now fixed**; see the
   section below.

## The §9.2.2.1.3–9.2.2.1.6 tone choreography (fixed 2026-08-10)

The analogue role was running SpanDSP's V.34 **call modem** tone stages —
`FIRST_B`, `FIRST_B_INFO_SEEN`, `FIRST_NOT_B_WAIT`, `FIRST_B_SILENCE`, … —
because `initial_ab_not_ab_baud_init()` picked the stage family off
`calling_party` alone.

The tone *frequency* was right by accident: `v34_restart()` already gives the
V.90 analogue modem the 2400 Hz CC carrier, which is Tone A. What was wrong was
the **timetable**. The rule the code was missing:

> Which tone a modem transmits follows its **role**, not the call direction.
> V.34 gives Tone A to the answer modem (§11.2.1.2) and Tone B to the call
> modem (§11.2.1.1). V.90 keeps both tones and both timetables and hands them
> to the other end of the call: the analogue modem is the *calling* party and
> runs §9.2.2.1, which is §11.2.1.2 word for word with INFO0d/INFO1d in place
> of INFO0c/INFO1c; the digital modem answers and runs §9.2.1.1, which is
> §11.2.1.1.

So the Tone A transmitter is the side where `calling_party` and `v90_mode`
agree — the same predicate `v34rx.c` already used to pick the receive carrier.
The whole correct analogue choreography was therefore already in the tree, as
the V.34 answer-modem A family; it just was not reachable from the V.90
analogue role. Three changes in `v34tx.c`:

1. **`initial_ab_not_ab_baud_init()` routes on the role.** V.34 caller →
   `FIRST_B`; V.90 digital answerer → `V90_PHASE2_B`; everything else (V.34
   answerer, V.90 analogue) → `INITIAL_A`.
2. **End of the analogue's own L1/L2 goes to `second_a_baud_init()`**, not
   `pre_info1_a_init()`. §9.2.2.1.5's probe is only the *first* of the two
   rounds. Off the end of L2 the analogue modem owes 50 ms of Tone A, a
   reversal, 10 ms more and then silence (§9.2.2.1.6), so §9.2.1.1.6 can time
   its Tone B reversal against it; only after that reversal does it receive the
   digital modem's L1/L2 (§9.2.2.1.7) and finally hold Tone A for INFO1d
   (§9.2.2.1.8). Jumping straight to `PRE_INFO1_A` skipped the entire second
   round — the digital modem sat in `SECOND_B` waiting for a Tone A reversal
   that never came, and so never sent INFO1d.
3. **`FIRST_A` waits for the peer's tone, not just its INFO0.** §9.2.2.1.3 and
   §11.2.1.2.3 are identical here: *"After Tone B is detected **and** Tone A has
   been transmitted for at least 50 ms"*. The code reversed on `INFO0_OK`
   alone, which is only the same thing when the peer's tone is already up by the
   time its INFO0 decodes. **In V.90 it never is:** §9.2.1.1.1–9.2.1.1.2 have
   the digital modem start Tone B *after* it receives INFO0a, so our INFO0d
   decode precedes its Tone B by a whole INFO0a length. Reversing there put the
   reversal in front of the digital modem's tone detector before it had its 20
   bauds of steady Tone A to measure against — the reversal was swallowed and
   both sides waited on each other. `TONE_SEEN` before a good INFO0 remains the
   §9.2.2.2.1 error case; after one it is the §9.2.2.1.3 trigger.

   **This one is V.90-only, deliberately.** §11.2.1.2.3 says the same thing,
   but the V.34 answer modem cannot test it: `process_rx_info0()` parks its
   receiver in `V34_RX_STAGE_TONE_B`, whose detector never publishes
   `TONE_SEEN` — the assignment in `v34rx.c` is commented out — so requiring it
   there would deadlock plain V.34. The V.90 analogue modem lands in
   `V34_RX_STAGE_TONE_A` instead (`calling_party` is set), which does publish
   it. V.34 keeps the `INFO0_OK` shortcut, which is sound for it because the
   call modem's Tone B is already running by the time INFO0c decodes.

A fourth defect surfaced next to these, on the digital side: the
`FIRST_B_SILENCE` recovery branch for "analogue L1/L2 arrived after a missed
second reversal" set `stage = V90_WAIT_TONE_A_REV` without moving
`current_getbaud`. That stage's case lives in `get_initial_fdx_a_not_a_baud`,
so the digital modem fell off the end of the B switch every baud and held
Tone B for the rest of the call. Fixed alongside.

Both halves now mesh, in both laws:

```text
analogue  INITIAL_A -> FIRST_A -> FIRST_NOT_A -> FIRST_NOT_A_REV_SEEN -> SECOND_A
          -> L1/L2 -> POST_L2_A -> POST_L2_NOT_A -> A_SILENCE -> PRE_INFO1_A -> INFO1a
digital   V90_PHASE2_B -> V90_PHASE2_B_INFO0_SEEN -> FIRST_NOT_B_WAIT -> FIRST_NOT_B
          -> FIRST_B_SILENCE -> FIRST_B_POST_REV_SILENCE -> SECOND_B -> SECOND_B_WAIT
          -> SECOND_NOT_B -> L1/L2 -> INFO1d
```

INFO1d and INFO1a both decode CRC-clean and both sides enter Phase 3.

The regression test is the coupled harness in `vpcm_loopback_test.c`
(`test_spandsp_v90_info_startup_over_analog_g711`), which drives a V.90
analogue caller against a V.90 digital answerer through a G.711 channel. It is
the only in-tree check that the two halves of §9.2.1.1/§9.2.2.1 mesh, it costs
about 0.1 s, and it now runs as part of `make test` rather than staying behind
`--experimental-v90-info`. Its pass condition changed with the fix: the digital
side is no longer asked for `INFO1_OK` on INFO1a, because `v34rx.c`
deliberately clears that event as it runs `v90_enter_phase3_from_info1a()` so a
stale one cannot block Phase 3 J detection. Its evidence of having read INFO1a
is U_INFO, an INFO1a field (§8.2.3.2 Table 10). What the *analogue* side owes
is `caller_saw_info1`: §9.2.2.1.9 forbids it sending INFO1a until INFO1d has
arrived, so that is what separates a completed Phase 2 from one that timed out
and sent INFO1a anyway.

### Measured live against the card (run 55, 2026-08-10)

Four calls into `../modem-dsp-emu` `./run native-tower`, both ends G.711 µ-law
over the lab registrar. The results are larger than the loopback suggested.

**Phase 2 completes with no workarounds at all, in 2823 ms.** Before this fix
it needed all three of `ME_V90_ANALOGUE_INFO1D_TIMEOUT=info1a`,
`ME_V90_ANALOGUE_INFO1A_REPEATS=40` and `ME_V90_ANALOGUE_INFO1D_WAIT_MS=12000`,
and took 7203 ms. The run that produced the numbers below set none of them:

```bash
SIP_FORCE_PCMU=1 ME_V90_ROLE=analogue VPCM_ME_VERBOSE=1 ./sip_v90_modem \
    --sip-server <registrar> --username 6000 --password 6000 \
    --local-port 5062 --rtp-port 4100 --pty-link /tmp/v90modem-analogue
printf 'ATD6001\r' > /tmp/v90modem-analogue
```

**The card sends INFO1d.** This is the headline: "this card never sends INFO1d
at all" was recorded above as a property of the card, and it was ours.
§9.2.1.1.7 has the digital modem wait to detect Tone A after the L1/L2 it is
expecting before it sends INFO1d, and the analogue side was never transmitting
the §9.2.2.1.6 Tone A that section waits for. With the choreography right it
arrives unprompted — a 109-bit frame, CRC 0, and its contents are exactly what
a digital modem's line probe should yield:

```text
Rx - info CRC result 0x0 (target_bits=93)
Rx - info raw bytes: 00 20 68 80 00 01 40 07 00 80 e0 37
Rx INFO1c:
  Baud rate 2400 use high carrier ... max data rate = 24000bps
  Baud rate 3200 use low carrier  ... max data rate = 31200bps
Tx - INFO1d received after 275 bauds of Tone A, sending INFO1a (9.2.2.1.9)
```

(`Rx INFO1c` is the log label; §8.2.3.2 Table 9 makes INFO1d identical to
INFO1c, so the same decoder prints it.) The offline `--v34` scan of the card's
transmit misframes this one; our own receiver's CRC over a 109-bit frame is the
authority, and only the digital modem sends 109 bits.

**Workarounds 2 and 3 above are obsolete, and 3 is now actively harmful.**
`ME_V90_ANALOGUE_INFO1A_REPEATS=40` spends 4801 ms transmitting INFO1a repeats
the card no longer needs, which pushes our Phase 3 start from 7.4 s out to
11.8 s — past the card's page-14 dwell, so we began transmitting S at the exact
moment it gave up. Leave both unset.

**The card gets further into page 14.** It used to run `0x0060 → 0x0074` and
send nothing. It now runs

```text
0x0060 -> 0x0062 -> 0x0068 -> 0x0070 -> 0x0072 -> 0x0074 -> 0x0076 -> 0x007a
```

in 300 ms, with `DI_control=0x2000[rx0_valid]` at 0x0072 — it is receiving and
validating our Phase 3. It then holds 0x007a for ~3.8 s, raises
`flow_blocked`, and falls back to page 7 / `0x0024`.

**Still no Sd at this point — and that turned out to be ours too.** See the
next section: it was the upstream carrier. (The `0 payload / 3596 mark fill`
line cited here originally is *not* evidence about the line — it is the
B-channel data source, and says nothing about what the ADSP transmits.)

`ME_V90_ANALOGUE_HOLD=1` now also holds the call open on the §9.3.2
deadline path, not only after a complete Phase 3. That path is the one a
capture most needs held: the question it answers is what the digital modem does
*after* our Ja deadline, and hanging up there destroys it. Our deadline fired
at 9.8 s while the card was still advancing.

### The upstream carrier, and what it unlocked (run 57/58, 2026-08-11)

"No Sd" above was wrong twice over, and both were ours.

**The upstream carrier was hardcoded.** `prepare_v90_analogue_phase3_locked()`
set `cfg.high_carrier = true` with a comment claiming INFO1d directs the
upstream high. It does not. §8.2.3.2 Table 9 makes INFO1d identical to V.34's
INFO1c, and V.34 §10.1.2.3.4 has INFO1c's per-symbol-rate block carry the
carrier and pre-emphasis **for the answer modem's transmitter** — which here is
us, since §9.2.2.1.9 puts the analogue modem in the V.34 answer-modem role. The
card asks for the *low* carrier at 3200 baud, so our entire Phase 3 went out at
1920 Hz against the 1829 Hz its receiver was tuned to. 91 Hz is not something
carrier recovery pulls in. Its §9.3.1.1 Ja detector had nothing to find, so
§9.3.1.3 never fired and it transmitted **nothing** — measured as 4.5 s of pure
`0xFF`, RMS 0, for its whole page-14 residency (run 56).

The same bug ran through `s_not_s_baud_init()`, whose `calling_party` branch
excluded `v90_mode` and so fell to the "no INFO1 received" default: 3 dB down
and unemphasised, on a call where INFO1d had decoded cleanly and asked for 0 dB.
Both now read INFO1d.

With the carrier right the card transmits a textbook downstream:

```text
[ 9278.9 ms] V.90 Sd: W_UCODE=64 (U_INFO=48), 64 reps (384 symbols, 48.0 ms)
[ 9326.9 ms] V.90 S̄d: 8 reps (48 symbols, 6.0 ms)
[ 9332.9 ms] V.90 TRN1d: 30005 symbols (3750.6 ms) at U_INFO=48, descrambled to ones
[13083.5 ms] V.90 Jd+J'd: ~11019 Jd frame repetitions
```

and its states run on past `0x007a` for the first time — `0x007b → 0x007c →
0x0080 → 0x00b0` — reporting `SNRatio 31.5 dB` and `upstream quality 0x0067` on
what we send it. 30005T of TRN1d is the same 94% of the §9.3.1.5 budget the
`reference-data/artifacts/eicon-digital-downstream/` fixtures spend, against our own 2496T.

**Then we still could not see it, for a second reason: W.** §8.4.4 puts Sd at
W = Ucode(16 + U_INFO), and U_INFO is the analogue modem's choice, announced in
INFO1a bits 25:31. `v90_analogue_rx.c` built the six Sd codewords from the value
it had announced and accepted nothing else. **The card does not honour it:**
told U_INFO = 78 it transmits Sd at W = 64, and told 48 it transmits at W = 35.
Both in-tree fixtures — calls a Courier answered with CONNECT — also run at
W = 64. A receiver pinned to what it requested is blind to all of them, and
loopback can never show it, because our own transmitter reads the same variable.

So acquisition now takes W off the wire. The structure is what identifies Sd:
four W slots at one common non-zero level with signs + + − −, and two zero
slots. `vpcm_decode`'s offline scanner had already reached the same conclusion
from the other direction, by scanning every U_INFO. §8.4.5's TRN1d level is
derived from the acquired W as well (W − 16), since the two are locked 16 apart
whatever the peer chose — without that the S̄d→TRN1d boundary still missed.

Live result: `Sd 64 reps, S̄d 8 reps, TRN1d 24000T+`. Ja ends on the §9.3.2.4
Sd→S̄d transition as it should. What remains is the TRN1d→Jd seam — see "What
is left".

### The in-tree pair

Also worth running, and the fastest loop of the three:

```bash
SIP_FORCE_PCMU=1 VPCM_ME_VERBOSE=1 ./sip_v90_modem --sip-server <registrar> \
    --username 6001 --password 6001 --local-port 5064 --rtp-port 4200 \
    --pty-link /tmp/v90modem-digital        # then ATS0=1
SIP_FORCE_PCMU=1 ME_V90_ROLE=analogue VPCM_ME_VERBOSE=1 ./sip_v90_modem \
    --sip-server <registrar> --username 6000 --password 6000 \
    --local-port 5062 --rtp-port 4100 --pty-link /tmp/v90modem-analogue  # ATD6001
```

### The two halves meet in one process pair (2026-10-10)

`engine_pair_test --call-env ME_V90_ROLE=analogue` runs this role against our
own digital answerer, whole engines over a byte-exact DS0, offline. It now
connects at 56000 down / 31200 up with payload intact both ways, in u-law and
A-law, and is a `make test` row. Two things stood in the way:

1. **INFO0d was sent before this receiver existed.** §9.2.1.1.1 has the
   digital modem send INFO0d after its 75 ms, timed from detecting CJ (and
   SpanDSP takes CJ on two of its three octets), while V.8 8.1.2 holds the
   caller silent 75 ms after CJ ends. INFO0d (6.48-6.58 s) was over before the
   analogue receiver started (6.56 s), and neither side then ran §9.2.2.2.1's
   repeat-INFO0 recovery, so both sat in Phase 2 forever. The engine already
   replayed V.8-era audio from the post-JM gap into a new Phase 2 receiver for
   the digital role on an originated call (for the peer's INFO0a); the
   analogue role, which always originates, now gets the same pre-roll.
2. **The digital side's Ja fallback misfires on a conformant analogue
   modem.** The energy-gap heuristic read INFO1a's tail as Phase 3 energy and
   §9.3.2.1's 70 ms INFO1a-to-S silence as the TRN-to-Ja gap; 500 ms later
   (`ME_V90_JA_HEURISTIC_FALLBACK_MS`) it started Sd during our TRN, before Ja.
   §9.3.2.4 only lets Sd end Ja, so Ja ran to its 1500 ms deadline and
   retrained, every attempt. The test row sets the fallback to 0; the default
   stays 500, because it was set against live peers (SmartLink, Apple,
   RasFinder) whose Ja does not decode, and none of them is in this harness.
   **Fixed 2026-11-07.** The gate rejected S after that gap as "Tone A" but
   stayed in its gap state, so PP/TRN then counted as Ja. A rejected return now
   puts the gate back to "in signal". The anchor can only move later, never
   earlier. In the recorded corpus no call both took that rejection and used
   the fallback (the RasFinder and Apple r7 fallback calls never hit it; Apple
   r6's was a real retrain). Live it had cost every V.90 call from our client
   to our server (rig/v90ras, fell back to V.22bis 2400); fast.list now
   carries the pair at the default fallback.

`engine_pair_test --fdm-slot K --fdm-call-linear` carries the same call
through a channel-bank slot with this side on linear converters: Phase 3
completes and Phase 4 stops at TRN2d, the HSF line's frontier
(`docs/v34_fdm.md`).

### Phase 3 completes against the card (run 7, 2026-08-11)

The whole of §9.3.2 now runs in a live call, ending in a measurement:

```text
[ME] V.90 analogue RX: TRN1d   (Sd 64 reps, S̄d 8 reps)
[ME] V.90 analogue RX: Jd      (TRN1d 30006T)
[ME] V.90 analogue TX: S (awaiting J'd)
[ME] V.90 analogue TX: S-bar (post-J'd)
[ME] V.90 analogue RX: DIL     (20 Jd frames)
[ME] V.90 analogue TX: Phase 4
[ME] V.90 analogue Phase 3 complete: Sd 64 reps, S̄d 8 reps, TRN1d 30000T,
     20 Jd frames (4-point), DIL 4200 symbols
[ME] V.90 analogue DIL measured: 65 Ucodes, 39 usable, gain -11.77 dB,
     RBS slots 0x00, coverage 53%
[ME] V.90 analogue constellation: Mi = 39 39 37 39 39 39, drn=17, 49333 bps
```

and the card walks `0x00b0 → 0x00b1 → 0x00b2 → 0x00b3 → 0x00b4 → 0x00b6 →
0x00c0` in 940 ms rather than stalling 23 s at `0x00b1`. Three fixes, and the
first two are the same mistake in two places.

1. **TRN1d's level is not 16 Ucodes below Sd's.** §8.4.4 puts Sd at
   Ucode(16 + U<sub>INFO</sub>) and §8.4.5 puts TRN1d at Ucode(U<sub>INFO</sub>),
   so on a peer that honours U<sub>INFO</sub> the two indices are 16 apart, and
   `sd_set_w()` derived one from the other. What the card actually holds is the
   *level* ratio those indices imply, not the index gap:

   | stream | Sd Ucode | µ-law level | TRN1d Ucode | level | ratio |
   |---|---|---|---|---|---|
   | `call1-connect-32000.ulaw` | 64 | 495 | 48 | 231 | 2.14 |
   | live, U<sub>INFO</sub> = 48 | 35 | 123 | **22** | 57 | 2.16 |
   | §8.4.5 applied to the live W | 35 | 123 | 19 | 45 | 2.73 |

   Both are 6.6 dB. The arithmetic and the ratio agree exactly when Sd lands on
   a segment boundary (mantissa 0) — which is what Ucode 64 is, and what *both*
   in-tree fixtures use. So the rule read as correct on every offline test this
   tree has. The S̄d→TRN1d boundary is now matched structurally instead: S̄d
   carries only two magnitudes, W and zero, so any third one is the boundary,
   and the level is taken from the wire the same way W already was. It is
   confirmed rather than assumed — a level that does not descramble to §8.4.5's
   ones inside 256 symbols is abandoned.

2. **A failed Jd search left the TRN1d descrambler stranded.** On finding no
   frame in the window the receiver went back to reading TRN1d without
   re-seeding, so the register sat `SCRAMBLER_HISTORY` bits behind the stream,
   which guarantees another false break a couple of dozen symbols later, which
   fails the same way. One corrupted octet put it in that loop for the rest of
   the call. `trn1d_resume()` re-seeds out of the sign buffer and re-scans from
   just past the break, which is possible now that TRN1d is decoded through an
   explicit cursor rather than as a side effect of arrival.

3. **J'd needs a witness that a slipped octet cannot move.** The Jd walk is
   positional — 72 bits per frame from where the frame was located — so an
   inserted or lost octet moves every boundary after it. Inside Jd that costs
   one frame and re-locks on the next §8.4.2 sync run, which is why 27 of the
   card's 38 frames still decoded; landing on the last frame it eats J'd's
   twelve zeros instead, and DIL is never entered. Measured: the card sent a
   textbook DIL for 23 s while this receiver sat in Jd through all of it. §8.4.1
   gives the second witness for free — DIL sweeps the ladder the descriptor
   asked for and leaves the Jd codeword on its first symbol, so eight
   consecutive codewords off that level are J'd having ended, and the first of
   them is DIL's first symbol.

**Clock recovery must not slip a DS0 stream.** `sip_modem.c` inserted or
dropped one octet per frame on the DPLL's signal, in both the linear and the
G.711 paths. On a modulated carrier that is what clock recovery is *for* — the
timing loop absorbs it. On the digital modem's DS0 output it is data
corruption: the octets are the constellation, and one extra shifts every §5.4
data frame after it and desynchronises the §5.3 scrambler. It fired one to two
times a second on this lab path. `me_rx_g711_slip_permitted()` now returns false
for the whole of an analogue-role call (the predicate is `g_v90a != NULL`, so
V.8 and Phase 2 are untouched), and the drift is left to show up somewhere that
can absorb it.

### Capturing and replaying a call

`ME_G711_CAPTURE=<prefix>` records the received octets to `<prefix>.rx.ulaw`
byte for byte as the engine consumed them, and

```bash
./v90_analogue_rx_test --trace <file.ulaw> [u_info]
```

replays any downstream through the Phase 3 receiver with a stage trace. That
pair is what turned this from a live-call problem into an offline one: an
engine log cannot tell a receiver that has not reached Jd yet from one
oscillating in and out of it, and the trace can.

### Phase 4 exists, and the call reaches it (2026-08-11)

`v90_analogue_phase4.c` is the §9.4.2 receiver and the §8.5.2 CP builder;
`v90_analogue_tx.c` gained the §9.4.2 transmit stages, which are the same
modulation as Ja — §8.5.2 sends CP "according to §10.1.3.9/V.34", which is J's
— so they are fed from the same symbol pump rather than a second one beside it.
The handover happens inside `v90_analogue_phase3.c`, at the one moment both of
its conditions hold: the transmitter has finished §9.3.2.10 *and* a measurement
exists. Both matter and neither implies the other — a zero-length DIL reaches
the first without the second — and nothing after R̄i can be read without the
second, because §8.6.5 and §8.6.3 map TRN2d and MP with the CPt the measurement
produces.

Live, the engine now says:

```text
[ME] V.90 analogue Phase 4 started (§9.4.2.1): CPt drn=22 (30 bits/frame),
     CP drn=17 (37 bits/frame, 49333 bps), Sr=1, u-law
[ME] V.90 analogue Phase 4 RX: Ri (Ri 73T, …)
[ME] V.90 analogue TX: CPt
```

and the card advances past `0x00c0` to `0x00c2 → 0x00c4`, which is new.

**Two things Table 14 sets traps for, both handled in
`v90_analogue_phase4_build_cp()`.** CP's rate field is (drn + 20) bits per
six-symbol frame and CPt's is (drn + 8), so the *same line rate is a different
number in each*, and getting it wrong puts the digital modem's mapper on a
different frame length than our demapper. And §8.5.2 caps CP's average power at
3 dB above CPt's — satisfied by construction here, by naming the same
constellations in both and changing only the rate. CPt's field cannot always
reach CP's D (22 is its maximum, so 30 bits per frame); where it cannot, CPt
runs at the highest rate it can express, which is always encodable over the
same constellation and is more than TRN2d and MP need.

### Where Phase 4 stopped: the card never left Ri — because Sr said 1

The card's entire Phase 4 downstream was two codewords, ±Ucode 22, in the
`+ + + − − −` of §8.6.4 — 79 979 runs of exactly three signs over thirty
seconds. A textbook Ri that never became R̄i, so no TRN2d and no MP. §9.4.1.1
has the digital modem "send signal Ri … and condition its receiver to receive a
CPt sequence" and §9.4.1.2 sends R̄i only "after receiving a CPt sequence", so
the card was not accepting our CPt.

**It was ours, and the 11.77 dB pad was a red herring: the CPt was arithmetically
invalid at every attenuation.** `v90_analogue_phase4_build_cp()` set Sr = 1, on
the premise — written into the comment — that "Sr = 1 is the minimum §5.4.5
allows and the only value with no spectral shaping to agree on". §5.4.5 says the
opposite: *"The redundancy, Sr, … can be 0, 1, 2 or 3. When Sr = 0, spectral
shaping is disabled."* Sr = 1 is shaping **enabled**, with one of the six sign
bits spent on it, so S = 5 rather than 6. Everything downstream of that assumed
S = 6:

- **CPt broke Table 17.** §5.4.1 has D = K + S bits per data frame, and Table 14
  gives D (drn + 8 in a CPt). At drn = 22 that is D = 30, so K = 30 − 5 = 25.
  Table 17 caps Phase 4 at K = 24 — 40 kbit/s, reachable only at S = 6. §8.6.5
  maps TRN2d with the CPt's K, so a digital modem cannot build the mapper it is
  about to train with, and there is nothing for §9.4.1.2 to answer.
- **CP broke §5.4.3.** `vpcm_cp_drn_to_k()` was `drn + 14`, i.e. K = D − 6, and
  `v90_dil_measure_plan_rate()` picked the largest drn whose K fit
  Σlog₂(Mi) under that formula. Declaring Sr = 1 added a bit to the real K, so
  2^K > ∏Mi essentially always — the modulus encoder cannot exist.

Neither needs the card to demonstrate. Feeding the builder's own output into
this tree's *digital* half — `v90_set_phase4_cp()`, whose checks are Table 17 at
[`v90.c`](../v90.c) `v90_configure_phase4_mapper()` and §5.4.3 beside it —
rejects the CPt on every measurement tried, from 9 usable Ucodes to 65 and 0 dB
of pad to 11.77. Flip Sr to 0 and all of them are accepted. The live run's
reported `CPt drn=22 (30 bits/frame) / CP drn=17` is that case exactly.

**The fix is Sr-awareness rather than a different constant**, because all four
values are legal and the rate arithmetic differs in each:

- `vpcm_cp_drn_to_k_sr(drn, sr)` = D − (6 − Sr); the old
  `vpcm_cp_drn_to_k()` is now its Sr = 0 case.
- `v90_dil_measure_plan_rate_sr()` derives the rate under a chosen Sr, and the
  plan carries the Sr and K it was derived with, because drn alone does not name
  a rate.
- `v90_analogue_phase4_build_cp()` takes Sr and ld. CPt's rate is now derived
  from **K** — `min(K_CP, 24)`, then back to a drn through the CPt encoding —
  rather than clamped at the field maximum, which is the same answer only when
  Sr = 0.
- `v90_analogue_phase4_cp_k()` is the check itself, and the builder runs it on
  both frames before returning them: −1 for a K outside Table 17 (CPt) or a
  constellation that cannot hold 2^K (§5.4.3).
- The analogue Phase 4 receiver demaps through `v90_demap_mapped_frame()` when
  Sr = 0 (§5.4.5.1's differential sign chain) and `v90_demap_shaped_frame()`
  otherwise. `v90_generate_phase4_codewords()` and
  `v90_generate_trn2d_codewords()` gained the same branch, so the regression
  test can generate the downstream the shipped configuration implies.
- §8.5.2 wants ld "consistent with the capabilities of the digital modem
  indicated in Jd", whose bits 49:50 carry its maximum. That is now clamped in
  `v90_analogue_phase3.c` at the handover, which is the first point where Jd has
  been decoded.

**The default is Sr = 0** (`ME_V90_ANALOGUE_SR`, with `ME_V90_ANALOGUE_LD` for
ld). It is the only value that needs nothing agreed with the far end: no filter
parameters in Table 14 bits 69:101, no ld to keep consistent with Jd, and all
six sign bits carrying data.

### R̄i follows (live, run 79, 2026-08-11)

```text
[ME] V.90 analogue Phase 4 started (§9.4.2.1): CPt drn=22 (30 bits/frame, K=24),
     CP drn=17 (37 bits/frame, K=31, 49333 bps), Sr=0, ld=0, u-law
[ME] V.90 analogue Phase 4 RX: Ri
[ME] V.90 analogue Phase 4 RX: TRN2d (Ri 2556T, …)
[ME] V.90 analogue TX: CP
```

and on the wire, which is where it should be read rather than from the detector
under test — 30 s of the card's downstream is kept as
[`../reference-data/artifacts/eicon-phase4-downstream/`](../reference-data/artifacts/eicon-phase4-downstream/):

```text
  15.446 s .. 15.767 s   2568 symbols, Ucode 22, + + + − − −      Ri
  15.767 s               − − − + + +  ×4  (24T exactly)           R̄i, §9.4.1.2
  15.770 s ..            mapped symbols, magnitudes 88…127        TRN2d
```

Four repetitions of the reversed pattern and not one more, which is §8.6.4's R̄
and §9.4.1.2's "Ri for 24T", followed immediately by a stream that is no longer
two codewords. Before the Sr fix the same card held Ri for thirty seconds —
79 979 runs of exactly three signs, never reversing. **So the card was refusing
the CPt, and it was the K, exactly as the offline check said.**

Ri is Ucode 22, though this call announced U<sub>INFO</sub> = 48. §8.6.4 says Ri
uses the codeword whose Ucode is U<sub>INFO</sub>, so the card ignores that field
here too — the same disregard it shows when picking Sd's W. The Ri hunt learns
the level from the wire, so it acquired regardless.

**Where it stopped: TRN2d did not demap — and the cause was our CPt (fixed
2026-08-19).** Every six-symbol frame overflowed §5.4.3, and reading the capture
back through the modulus decoder over the data constellation this call chose
(`Mi = 39 39 37 39 39 39`, the log line above) gives modulus values reaching
**2^31.6**, median **2^31.3**: the card mapped TRN2d at **K ≈ 31, the data K,
not CPt's declared K = 24**. §8.6.5 has the digital modem take K from the
constellation CPt hands it, and `v90_analogue_phase4_build_cp()` was handing it
the *full* data masks (prod(Mi) ≈ 2^31) while only relabelling `drn` to say
K = 24 — an offer that reads as K = 31 no matter what the field claims. The card
mapped it faithfully; our K = 24 receiver could not follow. The builder now
reduces CPt to a genuine subset with `prod(Mi)` commensurate with K ≤ 24,
dropping the lowest-amplitude points first so §8.5.2's 3 dB relation stays on
the safe side (run 86 fell the card back to Phase 3 by dropping *high* points,
the opposite move). The card sat at TrnProgress `0x00c4` throughout this capture,
which predates the fix; live re-verification — the card should now map TRN2d at
K = 24 and let MP through — is the open item.

One further defect this run pair found, in reporting rather than protocol: run
77's measurement yielded no constellation at the 3σ noise margin, and the engine
logged *nothing* between "DIL measured" and the hold — the "Phase 4 cannot
start" message was one-shot on Phase 3 completion, which happens a receive batch
*before* the handover, so it could never fire. It now has its own latch, and the
no-constellation branch reports what the line would carry at 0σ (there: Mi = 12
12 18 12 12 12, drn = 8) so a margin problem is distinguishable from a
measurement problem.

That capture also cost a receiver fix worth recording. The stream carries 24
anomalies in those thirty seconds — runs of one and five signs where every
other run is three — and a three-symbol reversal test fires on them and reports
a §9.4.2.2 transition that never happened. §8.6.4's R̄ reverses *every* sign, so
a real reversal disagrees on every symbol, while a slipped octet shifts the
alignment and disagrees on some slots only. The test is now two whole periods
of consecutive disagreement, and a disagreement run that ends before that
re-acquires the alignment instead of carrying a wrong one.

`v90_analogue_rx_test` covers the receiver against a Phase 4 downstream
generated by `v90.c` — the digital side of this same tree, which is the pairing
a real call has — through Ri, the R̄i transition, TRN2d demapping to §8.6.5's
ones, and a Table 16 MP′ with its CRC, at all four values of Sr. The CPt/CP
builder is now checked the same way: every frame it produces goes into
`v90_set_phase4_cp()`, so an invalid one fails the suite rather than a live
call. That pairing is what the old test lacked — it asserted `Sr >= 1` next to
the code that set `Sr = 1`, and built its own drn = 12 CPt for the receive test,
so the configuration actually transmitted was never mapped by anything.

What none of it can check is the convention questions the Eicon fixtures answer
for Phase 3: there is no foreign Phase 4 downstream in this tree, so §8.6.4's
level and §8.6.5's frame alignment are still agreed between two halves of one
codebase.

## Historical Phase-4 snapshot (superseded by the status above)

1. **Decode the card's TRN2d.** R̄i now follows, so the constellation the CPt
   named is the next thing to settle: 13% of the symbols after the seam are
   outside it. Offline, against
   [`../reference-data/artifacts/eicon-phase4-downstream/`](../reference-data/artifacts/eicon-phase4-downstream/).
2. **A noise-margin floor.** `v90_dil_measure_plan_rate()` returns false rather
   than backing off when 3σ leaves nothing, and run 77 lost a call to it with a
   line that carried drn = 8 at 0σ. A modem should offer the lowest rate it can
   or retrain, not fall silent.
2. **B1 (§9.4.2.5)** — E is transmitted; B1 is one data frame of scrambled ones
   through the *data mode* mapper, which the analogue role does not have (the
   upstream data path is still SpanDSP's V.22bis placeholder). The transmitter
   holds silence there rather than send something that is not B1.
3. **Data mode** — receive the mapped downstream instead of transmitting it.
4. **Retrain (§9.5.2.1)** — §9.3.2.4's and §9.3.2.7's deadlines are detected
   and reported, but the response to them is a hang-up, not a retrain.
4. **U<sub>INFO</sub> = 78, the default, does not work against this card.** At
   78 it blocks at `0x007a` and falls back to page 7; at 48 it completes. The
   runs above all set `ME_V90_ANALOGUE_UINFO=48`. Why the announced value
   changes a decision the card makes about a signal it chooses its own level
   for is not established.

## An answering call, and when it still falls back to V.34

The role also works on an ANSWERING call (V.92 9.2.3: a digital modem may have dialled us). V.90's
Phase 2 roles come from analogue/digital, not call direction, and SpanDSP encodes the analogue role in
`calling_party`, so `start_v34_training` initialises the borrowed engine with `calling_party = true`
when `g_v90a_answering` is set; V.42 keeps the real call direction. Engine pairs connect both ways
(V.90/V.92 data mode, with and without Quick Connect and short Phase 2).


One case is still a refusal to advertise something this side cannot honour:

- **No usable DIL descriptor.** The analogue modem authors the DIL, and
  §9.3.2.9 measures exactly what it asked for. A preset that will not load
  leaves nothing to ask for.

Default is unchanged: without the environment variable the engine is the
digital modem exactly as before.

## What V.8 had to change (§Table 5)

| field | digital role | analogue role |
|---|---|---|
| `pstn_access` | `V8_PSTN_ACCESS_DCE_ON_DIGITAL` | *unchanged* |
| `pcm_modem_availability` | `V8_PSTN_PCM_MODEM_V90_V92_DIGITAL` | `V8_PSTN_PCM_MODEM_V90_V92_ANALOGUE` |
| V.92 QC/QCA octet | `0x45` / `0x47` | omitted |

Only the availability field moves. `pstn_access` answers a different question —
how this DCE reaches the network — and the answer does not change with the role
we choose to play: the media is G.711 over SIP, so `DCE_ON_DIGITAL` stays set
because it is true. The V.92 octet encodes the *digital* modem's capabilities
and has no analogue equivalent wired up, so an analogue-role offer omits it
rather than guessing.

A peer could in principle object that a digital access has no analogue loop on
which to learn impairment. That is an empirical question, and the lab case this
exists for — dialling the Eicon card with both ends on G.711 — is exactly where
to answer it.

## What is already built

The measurement half of the analogue role is done and tested, because it turned
out to be separable from the signalling:

- **Impairment measurement** — [`../v90_dil_measure.c`](../v90_dil_measure.c).
  Given the DIL descriptor we sent, measure what came back: per-Ucode,
  per-data-frame-interval level, spread, and the RBS slot mask.
- **Constellation and rate** — Ci per interval under a measured noise margin
  and §8.5.2's Table 15 power cap, then `drn` and bit rate.
  [`v90_constellation_selection.md`](v90_constellation_selection.md).
- **Descriptors to send** — [`../v90_dil_presets.c`](../v90_dil_presets.c),
  with `v90_dil_desc_validate()` to catch a descriptor that would measure
  nothing in an interval.

So the analogue side already knows what to ask for and what to do with the
answer. What it cannot do is conduct the conversation.

## The chokepoint is not the modulation

It is worth being precise about this, because "we have no V.34 transmitter" is
the wrong summary and would send someone down a very long road for no reason.

**SpanDSP's V.34 transmitter is real and already in the live path.**
`spandsp-master/src/v34tx.c` is 7 285 lines, `modem_engine.c` calls `v34_tx()`
during training and in `ME_DATA` for plain V.34 calls, and V.34 data transmit
works today. It also already builds the analogue side's Phase 2 INFO: not the
plain V.34 `prepare_info1a()`, but `prepare_v90_info1a()` and
`v90_info1a_sequence_tx()` (`v34tx.c:958`, `:1146`), which emit Table 10/V.90
with U<sub>INFO</sub> in bits 25:31 and the two symbol-rate fields. They are
selected by `v90_mode && calling_party` in `info1_baud_init()`. INFO0a needs
nothing: Table 8 is bit-for-bit the V.34 INFO0.

There is no DIL descriptor length in INFO1a — Table 11 has no such field. The
descriptor travels in Ja and Ja alone (§8.3.1), which is why the Ja transmitter
was the piece worth building first.

What was missing sat *on top of* the modulation, and is now built:

1. ~~V.90's additions to INFO1a~~ — present in the vendored tree.
2. ~~The Phase 3 analogue signals~~ — `v90_analogue_tx.c`, with the GPA
   scrambler (§8.3) and the §10.1.3.3/V.34 differential encoder Ja shares
   with J.
3. **A role switch in SpanDSP's V.90 mode.** Resolved by not needing one for
   Phase 3: `v34_tx_start_external_symbols()` points the modulator's per-baud
   symbol source at a callback and leaves the transmit state machine, and the
   receiver, alone. That mattered more than it sounds — SpanDSP's Phase 3 TX
   stages advance on *RX* state (`get_trn_baud()` reaches into `s->rx` to decide
   when TRN ends), and in the analogue role there is no V.34 receiver to
   advance them: the downstream is PCM.

## Testing it without a second modem

`eicon_adsp_sip.py`, in the separate `../modem-dsp-emu` project, runs the Eicon
card's own shipped V.90 firmware as a SIP endpoint, answer-only. `sip_modem.c` can originate (ATD via
`pjsua_call_make_call`), so an analogue-role build can dial the card directly —
no Asterisk in the path, no hardware. That gives a real digital peer whose
internal state is readable per-sample (`TrnProgress`, `Rstatus`, eye words) via
its `adsp.csv`, which is a far better failure signal than the Courier's silence.

Before that, `v90_analogue_tx_test --write-ulaw <file>` writes the modulated
Phase 3 with the peer's cues delivered on a timer, so `./vpcm_decode --p3` can
be pointed at it. That already confirms the carrier and PP independently (288
symbols, six blocks, correlation 0.96 at 3200 baud high). It does *not* confirm
Ja: that tool cannot segment Ja from TRN — both are scrambled 4-point streams —
which is the same limitation as Finding 5 in
[`eicon_downstream_comparison.md`](eicon_downstream_comparison.md), not a
statement about the transmitter. The Ja check that does hold is in
`v90_analogue_tx_test` itself, which demodulates its own symbols back to a
CRC-checked descriptor.

## Live runs, 2026-11-17 (x2live tree at 30c9049d, CT 117)

**Our analogue side to our digital side over Asterisk** (`tools/soak/x2_live_pair.sh`
with `SRV_ENV="ME_MODE=v90 ME_JB_MS=40"`, `CLI_ENV="ME_MODE=v90
ME_V90_ROLE=analogue ME_JB_MS=40"`, `AT+MS=V90` in both init strings, u-law):
- Default server: 0 of 2 reach V.90. The digital side's Ja fallback
  (`ME_V90_JA_HEURISTIC_FALLBACK_MS`, 500 ms after the first suppressed
  energy-gap attempt) released Sd at +9435 ms on a gap inside our analogue
  side's S/PP/TRN; the descriptor parsed at +10080 ms. Our analogue side
  received Sd before it had started Ja, then timed out in Ja (1.5 s) and
  retrained, every attempt, and both fell back to V.22bis 2400 at 66 s.
  Every engine_pair_test row runs the answerer with this fallback at 0,
  which is why the offline pairing never shows it.
- Server with `ME_V90_JA_HEURISTIC_FALLBACK_MS=0`: 2 of 2 CONNECT 56000 /
  31200 V.90 LAPM/V.42bis, 40 of 40 lines exact each way, no retrain.
- **Fixed 2026-11-17.** The clock started on §9.3.2.1's 70 ms silence after
  INFO1a, before the peer's S, PP and TRN. The fallback now cannot start
  before the first captured Phase 3 bits plus 2048T of TRN
  (`ME_V90_JA_TRN_ALLOW_T`; §9.3.2.3 bounds TRN only below, at 512T). It
  only ever releases later than before, so RasFinder (parse 2.1-2.8 s after
  the first bits) is unaffected. Moving the anchor into the future exposed an
  unsigned `now - start` that wrapped and released at once (Sd 260 ms after
  the gap); the test is now `now >= start + fallback`. Default server: 4 of
  4 CONNECT 56000/31200, 40 of 40 lines exact each way, no fallback fired.
  The fast-tier analogue rows no longer set the fallback to 0.

**Our analogue side to the Diva cards** (`tools/eicon_ppp_direct.py --ext
7930|7920 --mode v90 --role analogue`, one call each): V.8 selects V.90, Phase
3 completes (Sd, TRN1d, Jd, DIL), Phase 4 starts with our CPt (drn 22, CP drn
20); we receive Ri and TRN2d and send CP at +16077 ms, then receive nothing we
recognise for 7.3 s and retrain (9.5.2). Four attempts per call, all the same;
no CONNECT in 120 s. Open.

**Rerun 2026-11-17 on ed18b0f9** (CT 117 `/root/x2live`, artifacts
`diva-v90-79x0-2` and `-alaw-1`):
- μ-law (the tool's default): both cards stall in Phase 4 as before. That is
  the wrong law for these spans: controllers 7/8 are A-law, and the
  4 November 56000/31200 result used `--law alaw`.
- A-law: the 7920 reaches DATA at 56000/31200 two seconds after Phase 4
  starts, on every attempt, then the card sends Tone B about 4 s later
  (before LAPM is up) and retrains (§9.5.2.2). The 7930 still stalls in
  Phase 4.
- **What breaks them is a sample slip at 55.6 ppm.** The card's TRN2d/MP
  codewords sit on our CPt grid (16 levels per frame position, 99% of
  samples), but the frame position steps back one sample every 2.25 s
  (18000 samples): at 16.55, 18.80, 21.05 and 23.30 s on the 7930 and
  16.60, 18.85, 21.10 s on the 7920, μ-law; the 7930 shows the same in A-law.
  The RTP we receive is continuous (2998 packets, every seq/ts step 1/160,
  timestamps within 3 ppm of wall time over 59.94 s), and the Cisco leg is
  `Tele 0/1/0` g711alaw, `Transcoded: No`, playout 55 ms, 0 lost. So the
  sample goes missing between the Diva BRI and TopRouter's DSP, not in our
  path. The same slip times relative to call start on both calls fit a
  fixed-depth TDM-to-packet buffer running against a 55.6 ppm offset.
  On 10 November controllers 7/8 measured 0 slips (`docs/eicon_soak_ppp.md`),
  so TopRouter's clock source or the cards' TE/NT setting has changed since.
  The card's Tone B in data mode is the same slip on our upstream.
- Our receive side could re-find the frame phase after a slip (the digital
  role does), but that would not rescue the card's upstream receiver.
  Check `show network-clocks` on TopRouter before running these again.
- **Cause and fix (2026-11-17 12:41).** TopRouter's primary clock was
  `Backplane` (internal PLL): `network-clock-select 1 BRI0/1/0` had been
  removed, unsaved, for a test on 14-15 November
  (`docs/x2_implementation.md`) and never restored. Put back (needs a
  `shutdown`/`no shutdown` of BRI0/1/0 to take effect; still not saved), so
  `show network-clocks` reads BRI0/1/0 primary. Then both cards, A-law,
  first attempt: CONNECT 56000/31200 in V.90 at +17.1/+17.2 s, PPP with PAP
  up, 20 pings with 0% loss, no retrain.
- **Modulation matrix, same day (13:00-13:25), both cards, A-law, one call
  each, our modem dialling** (`tools/eicon_ppp_direct.py --law alaw --ms
  AT+MS=<m>`, 20 pings unless noted): every row CONNECT, PPP with PAP up,
  0% ping loss.

  | AT+MS | 7920 | 7930 |
  |---|---|---|
  | V92 | V.90 56000/31200 | V.90 56000/31200 |
  | V34 | 31200 | 31200 |
  | V32B | 14400 | 14400 |
  | V22B | 2400 | 2400 |
  | V22 | 1200 | 1200 |
  | V21 | 300, 5 pings, RTT 6.5 s | 300, 5 pings, RTT 6.6 s |

  `AT+MS=V92` was answered as V.90 because **the cards do not offer V.92**:
  their INFO0d carries V.92 Table 16 bits 26/27 = 0 (both cards, logged by
  the new `INFO0d V.92 bits` line), while our INFO0a sets bit 26. Our offer
  is on the wire: in engine_pair_test with the same AT+MS, our digital side
  reads our INFO0a as `capability(bit26)=1` and selects V.92.
- **Our digital role against the cards, same day.** Dialling the cards with
  `--role digital` gives V.34 31200 both ways, 4 of 4 with PPP and 0% ping
  loss: an answering Diva is itself a digital modem, so V.8 cannot pick
  V.90. With the cards dialling v90ras as V.90 analogue modems
  (`CTRL=7|8 /tmp/diva_batch.sh`, `AT+MS=V90A,0`, ed18b0f9 deployed, 60 s
  holds), 4 of 4 reached V.90 data at **40000/31200** with PPP up, 55-56 of
  56-57 pings intact, upstream SNR 36.7 dB, no retrain. 40000 is the card's
  own CP (drn=10; Table 14 (drn+20)*8000/6) after a DIL of N=197
  (LSP=LTP=66), with our INFO0d declaring -6 dBm0. That is the same 40000
  as every earlier Diva-to-v90ras call (10 of 10 on 2026-11-10), so it is
  not new. In the other direction, our analogue role picks 56000 on the
  same lines. Why the card stops at 40000 is not in its mlog (training
  progress codes only).
- **DIL check, same day.** Two route differences, measured separately with
  the card dialling a test server on x2live (controller 8, 2 calls per arm):
  - v90ras's `sip.env` carries `ME_V90_MAX_TX_DBM0_CODE=23` (INFO0d -12
    dBm0, the 9 October Eicon recipe), and its lines are mu-law, so Asterisk
    converts to the BRI's A-law. On that route the card's CPt has a single
    constellation (tx Ucodes 90..27, no bit 128) and CP drn=10, 40000.
  - A-law end to end (account 2906, Asterisk relays A-law, the Cisco BRI
    voice ports are 0 dB in and out): **V.90 fails Phase 4 on 4 of 4 calls,
    with code 11 (-6 dBm0) and with code 23**, and falls back to V.34
    31200. The card's CPt sets **bit 128** (Table 14: the constellation at
    its codec differs from ours) with the codec set exactly 16 Ucodes (one
    segment, 6 dB) below the transmit set: tx {121..49} -> codec {105..35}
    at -6 dBm0, tx {105..30} -> codec {89..19} at -12 dBm0. After our TRN2d
    and MP it keeps repeating CPt, never sends CP, and retrains.
  - Ours, checked: our Ucode-to-A-law table equals V.90 Table 1 (128 of
    128); our TRN2d uses exactly the card's transmit Ucodes (Ucode 108 only
    in frame position 5, presumably its second constellation). Nothing in
    Asterisk's endpoint or dialplan for 2906 applies gain.
  - Not settled: whether a real 6 dB pad exists on the A-law route or the
    card mis-infers one from our A-law DIL. The card's mlog `SAMPLE[]` high
    byte matches our DIL over 2000 samples (r=0.990, apparent +8.4 dB), but
    not over 8000 (r=0.45), so the dump is not a continuous byte-exact
    capture and cannot decide it. The test that would: a byte-exact capture
    at the card's side of the BRI, or a known-level tone sent A-law to the
    card and read back.
  - **Settled the same day: there is no pad; the card assumes one.** Inside
    the stretch where the card's `SAMPLE[]` high byte aligns with our DIL,
    every one of our A-law codes maps to a single card byte (6 of 6
    occurrences each), and those bytes are our levels re-encoded as mu-law
    at 0 dB (A 504 -> u 460, 528 -> 492, 8064 and 7808 -> 7932). So the card
    converts A-law to mu-law internally and receives our levels unchanged.
    Its CPt, though, says each transmit Ucode arrives at its codec about
    6.2 dB lower (A-law Ucode 105 -> mu-law Ucode 89, 102 -> 86, ... 30 ->
    19) and its TRN1d ratio field says the same, so it expects TRN2d/MP
    6 dB below what reaches it and cannot demap them (progress stops at
    `00c3`, it repeats CPt and retrains). Checked on our side as well: Ri is
    2028T of Ucode 78 and R-bar-i exactly 24T (§9.4.1.2), and the CP mask
    layout (all transmit sets, then all codec sets) matches Table 14
    (272+gamma:271+delta). Not yet known: why the card measures a 6 dB pad
    from our A-law DIL.
  - **Our DIL is exact.** With `V90_DIL_DESC_LOG=1` the card asked for
    N=197, H=10 and REF=Ucode 0 in all eight Uchords, LSP=LTP=66. Rebuilt
    independently from §8.4.1 (segments (H+1)*6 = 66T, TP 1 = training
    Ucode, SP 1 = positive) and Table 1's A-law codewords, the expected
    13002 codewords match our transmit tap with 0 mismatches. So the card
    gets exactly the DIL it asked for and still reports a 6 dB pad; the
    misreading is in its own A-law handling.
  - Transmitting its codec-side set instead (a temporary
    `V90_TX_CODEC_MASKS` switch, not committed) did not help: 0 of 2, the
    same stop at `00c3` and fall back to V.34. On this route the card
    therefore fails whichever of its two sets we send; the working route
    remains mu-law with the Asterisk conversion (v90ras, 40000/31200).
  - `ME_PCMU_ALAW_BEARER=1` on the mu-law route (account 2902, v90ras's
    code 23 and TRN2d 6000, controller 8, 2 calls per arm): without it
    2 of 2 CONNECT 40000 (single CPt set, tx {90..27}); with it 0 of 2,
    the same CPt as the A-law route (bit 128, tx {105..30} -> codec
    {89..19}), stop at `00c3`, V.34 31200. So the failure follows our
    engine running A-law, whatever the SIP codec: the card's pad reading
    comes from receiving A-law Ucode levels, and the mu-law engine plus
    Asterisk's conversion is the only working arrangement.
  - Code 11 (INFO0d -6 dBm0, our default) on the same mu-law route: 0 of
    4. The card's CPt has no pad (single set, tx {105..39}, against
    {90..27} at code 23), but Phase 4 still fails: with TRN2d 6000 it
    stops at `00c3`, without it at `00c1`, and every call falls back to
    V.34 28800. So code 23, the 9 October recipe, is what lets the card
    complete Phase 4, and it is also what caps it at 40000.
  - Power-code sweep on the same route (TRN2d 6000, 2 calls per code):
    13, 15 and 17 (-7, -8, -9 dBm0) all fall back to V.34 28800-31200;
    19 gives 1 of 2 into V.90 (downstream 42666), 21 (-11 dBm0) gives 2 of
    2 at 41333/31200. So the card completes Phase 4 only at -10 dBm0 or
    quieter, and 21 beats code 23's 40000.
  - Code 21 vs 23 alternated A/B (4 rounds, 2 calls per arm per round):
    every call that reached our server went to V.90 data, code 21 6/6 at
    41333/31200 and code 23 6/6 at 40000/31200. The other 4 calls never
    reached us (Diva NO DIALTONE/NO ANSWER, no INVITE in our log; the
    first calls after a server restart, before it re-registered). Code 21
    is the better setting for the Diva on the mu-law route.
  - **Ucode-numbering theory ruled out (18 November, offline).** Decoding
    Table 1 for both laws on one 16-bit scale (both full scales within
    0.03 dB): A-law Ucode n and mu-law Ucode n differ by under 0.2 dB above
    Ucode 90 (A105 13056 vs mu105 12924), so a law/numbering mix-up cannot
    produce a 16-Ucode offset there. The card's codec set is, at all five
    points checked, exactly "the mu-law Ucode of the same level, minus 16":
    A121 -> 105, A105 -> 89, A102 -> 86, A49 -> 35 (same-level mu 51),
    A30 -> 19 (same-level mu 35). So the card converts our levels correctly
    and then places them one whole segment (6 dB) lower. Halving the level
    does not fit at the low end (A30/2 -> mu 23, not 19), so it is a segment
    step in the Ucode domain, not a 13-bit vs 14-bit scale error.
  - Our spec handling, checked: INFO0d bit 39 (PCM coding, A-law = 1) comes
    from the call's law (`v34_set_v90_mode`, `v34tx.c:1178`); Ucode to A-law
    matches Table 1; DIL, Ri/R-bar-i and the CP layout were checked above.
    INFO0d bit 38 is 1 (power measured at the codec output).
  - **Live A/B, 18 November: the card's failure keys off INFO0d bit 39.**
    A-law end to end (2906, controller 8, code 23, TRN2d 6000, our engine
    A-law throughout; `V90_INFO0D_B38`/`B39` from 6fe200a5; arms alternated,
    `/root/info0d_ab.sh` on CT 117):

    | Arm | Calls | Result | Card's CPt/CP |
    |---|---|---|---|
    | as specified (bit 39 = 1) | 3 | 0/3 V.90; stop at `00c3`, V.34 31200 | tx {105..30} -> codec {89..19} |
    | bit 38 = 0 | 2 | 0/2 V.90; V.34 31200 | tx {85..30} -> codec {70..19} |
    | **bit 39 = 0** | 2 | **2/2 V.90 DATA, 36000, first attempt** | CP tx {106..32} -> codec {90..20} |

    The one-segment codec offset is still there with bit 39 = 0, so it is
    not what breaks Phase 4. What breaks it is the card's handling of a
    digital modem that declares A-law. Declaring mu-law while sending A-law
    codewords works because A-law and mu-law Ucode n are within 0.2 dB above
    Ucode 90 (1-3 dB lower down). That is non-compliant (Table 3 bit 39
    must give the coding in use), costs rate (36000 vs 41333 on the mu-law
    route) and is a peer-specific workaround at best. The compliant
    arrangement for Diva-class peers stays our engine in mu-law with the
    network converting.
  - **The card's declared codec law copies ours.** CP bit 35 (codec type)
    follows our INFO0d bit 39: with bit 39 = 0 our server logs
    `codec-output=mu-law SIP=A-law`; with bit 39 = 1 it logs no mismatch, so
    the card declared A-law (inferred from the missing line, bit 35 not
    decoded directly). Controller 8 runs A-law on the line: `CCardLAW[8]=0`
    (protocol default, protocol 2) in `/usr/lib/divas/divas_cfg.rc`, where
    controller 3's `CCardLAW[3]=2` is the forced-u-law setting. An earlier
    reading that the card's DSP runs mu-law internally rested only on the
    `SAMPLE[]` dump, which is not a continuous byte-exact capture; do not
    rely on it. Why the card fails when we declare A-law is open: the
    observed facts are that it fails with bit 39 = 1 and trains (36000)
    with bit 39 = 0 while receiving the same A-law codewords, and that the
    one-segment codec offset appears both ways.
  - **mu-law end to end on controller 8 could not be built (18 November).**
    Controller 8 is ISDN 7920 on TopRouter BRI0/1/0, voice-port 0/1/0 (also
    the network-clock source). With voice-port 0/1/0 set to mu-law (router
    showed `g711ulaw`, `Transcoded: No`) and controller 8 given controller
    3's force-u-law RAM init (offset 0x10 = 2, `CCardLAW[8]=2`, driver
    reloaded), the card still transmitted A-law: its idle octet was 0xD5 and
    its 1300 Hz calling tone fit 17.0 dB decoded as A-law against 11.2 dB
    as mu-law. The law mismatch stopped V.8 on 4 of 4 calls (card cycled
    TRAINPROGRESS 0020-002a; we heard no CM and fell to V.22bis or NO
    CARRIER). So the force-law RAM byte does not take on controller 8 (card
    12196), or works differently from controller 3 (card 1331). Both ends
    were restored (router unsaved change reverted, `divas_cfg.rc` from
    `divas_cfg.rc.bak-ctrl8-ulaw-20261118-100952`); a control call afterwards
    matched the baseline exactly (stop at `00c3`, V.34 31200, codec
    {89..19}).
  - **Controller 3, mu-law end to end (same day): the one-segment offset is
    A-law only.** Controller 3 is already forced mu-law (`CCardLAW[3]=2`);
    its router port, voice-port 0/0/1 (BRI0/0/1), was found A-law, so it was
    set to mu-law for the run (router: `g711ulaw`, `Transcoded: No`) and put
    back to A-law afterwards, unsaved. Four calls (`CTRL=3`, 2902, engine
    mu-law, code 23, TRN2d 6000): V.8 completed, and the card's CPt codec
    set **equals** its transmit set ({90,87,...,27} -> {90,87,...,27}),
    against the 16-Ucode step on every A-law call. V.90 still did not
    complete: no S 2000 ms after our J, repeated retrains, and the calls
    settled in V.34 at 9600-31200 (0 of 4 V.90). **Measured slip on call
    c3u2:** the card's mlog `SAMPLE[]` dump is 3595 blocks of 260 samples
    (index = byte offset 0-0500); its high byte is our transmitted PCM.
    Locating 1501 blocks in our TX tap, consecutive blocks are 260 samples
    apart 1461 times and 261 apart 12 times, every one at a multiple of
    3.71 s (22.7, 26.41, 33.79 ... 115.07 s): the card drops one of our
    samples every 3.71 s, 33.7 ppm, in one direction. That breaks V.90, so
    this run says nothing about whether the card's V.90 works in mu-law.
    Tool: `/root/slip2.py <mlog> <live-tx.g711>` on CT 117. As found,
    controller 3 runs a law mismatch (card mu-law, router port A-law).
  - **Controller 3 clock fixed, and the card's V.90 works in mu-law (same
    day).** Card 1331 (controllers 1-4) free-ran because (a) controller 3
    was NT since 24 October while router BRI0/0/1 is also the network side
    (LT-S), and (b) the card was in standard sync mode. Making controller 3
    TE again (the six lines that differ from
    `divas_cfg.rc.before-hwic-nt3-20261024`: `CCardNT[3]=0`, `CCardL2[3]=3`,
    `CCardP2P[3]=1` and their RAM/pcinit values) left the 33.7 ppm drift
    unchanged (3 slips 3.67-3.71 s apart). Setting card 1331 to
    synchronising mode on port 3 (`L1SyncOpMode` pcinit 0x71 = 1,
    `L1SyncPortNo` 0x72 = 2 in instance 1; `CCard_SYNC_MODE[1]=1`,
    `CCard_SYNC_PORT[1]=2`) removed it: 4 events in +1/-1 pairs, net zero,
    over 50 s. Backups `divas_cfg.rc.bak-ctrl3-te-20261118-105501` (before
    both changes). Router voice-port 0/0/1 set to mu-law for the run only:
    5 calls, mu-law end to end (`CTRL=3`, 2902): **3/5 V.90 DATA at 56000**
    on the first Phase 4 attempt, 1 reached V.90 then fell to V.34, 1 went
    to V.34 31200. The card's CP carried a single constellation (no codec
    offset). So the card's V.90 works in mu-law; its A-law path is what
    fails (and its A-law codec-set step is A-law only). voice-port 0/0/1 was
    put back to A-law afterwards, then (same day, on request) set to mu-law
    and saved (`write memory`), so controller 3 is now mu-law at both ends.
  - **Soak on controller 3 (same day): the lock is loose, not fixed.** Three
    10-minute PPP soaks into v90ras (`CTRL=3 DIAL=2950`, 600 s holds): 56000
    held 323 s, 31200 (V.34) 54 s, 56000 75 s; 30-40% of pings lost, none
    corrupt. Each call ended with our V.42 giving up (`T401 retries
    exhausted (N400 20)`): the card stopped acknowledging our downstream,
    while our upstream receiver read 0 bad frames at 37 dB to the end.
    `slip2.py` on the card's `SAMPLE[]` against our taps: soak 1 (tap
    line0-121031) 15 one-sample slips between 171 and 361 s, 11 drops and 4
    repeats, all on whole-second marks (x.74-x.77 s) 1-33 s apart; soak 3
    (line0-124654) one at 73.4 s, a second before the teardown; soak 2
    (line0-124618) three. So card 1331's synchronising mode corrects in
    single-sample steps instead of tracking: the 33.7 ppm drift is gone but
    every step breaks the V.90 downstream frame. The clock chain is the
    cause: TopRouter takes its clock from card 12196 (controller 8 is NT and
    is `network-clock-select 1 BRI0/1/0`), and card 1331 then locks to the
    router through controller 3. A clean rig would make the router the only
    master and every Diva port TE following it.
  - **Router-as-master was tried and made it worse (same day, reverted).**
    `no network-clock-select` (TopRouter backplane PLL free-running), card
    1331 still synced from controller 3: three 600 s soaks into v90ras gave
    no V.90 at all (V.34 16800/24000/28800, held 57/52/139 s, no IPCP),
    against 56000 3/3 under the old chain. Slips were not measured, so the
    cause is open; the chain hypothesis above is not supported. Controllers
    4/7/8 could not follow as TE: with the router's BRI0/1/0, 0/1/1, 0/2/1 at
    `layer1-emulate network` and the Diva at TE, layer 1 read ACTIVE both
    ends but no D-channel frame ever arrived (router "output never", Diva
    Layer2 Idle) although the Diva runtime config matched working
    controller 3 -- most likely the cabling (crossed for Diva-NT). Restored
    to the saved router config (`show archive config differences` empty;
    `layer1-emulate user` needs the port shut first, and
    `network-clock-select` needs the port reset) and the Diva backup
    `divas_cfg.rc.bak-reclock-20261118-125009`; checks after: 8 and 7
    41333 + IPCP, 4 28800 + IPCP, 3 V.90 54666.
  - **Our transmission is identical in the failing and working A-law arms.**
    Both take UINFO 78 from the card's INFO1a (base4 also logged a
    corrupted INFO1a with U_INFO=13, correctly rejected) and send TRN1d
    (§8.4.5) as 0x9B/0x1B with mixed signs, which is A-law Ucode 78 in the
    Recommendation's Table 1 (linear 3904; mu-law Ucode 78 is 0xB1, 3772).
    TRN2d uses the card's CPt transmit set; the pad repair that would send
    its codec set is off. The only difference between the arms is the
    truthful INFO0d bit 39. Likely mechanism, not proven: the card's
    TRN1d-ratio field and codec set both say our A-law levels arrive
    6.02 dB (one segment, 16 Ucodes) low, which is what a receiver gets if
    it reads A-law's native 13-bit linear values on mu-law's 14-bit scale
    without the factor of 2. Halving a level moves it down exactly one
    segment, so in the Ucode domain it shows as a 16-Ucode step rather than
    the nearest-level fit tested above.
  - **The route, not our transmitter: the card fails against itself through
    Asterisk (2026-11-23).** Every Asterisk route from the BRI runs an
    A-law -> mu-law -> A-law round trip. The Cisco's leg to Asterisk
    (endpoint 6501) is PCMU, and the line's leg is PCMA. tcpdump on the
    Asterisk host shows payload type 0 on the Cisco leg and 8 on ours, both
    for 2906 and for 2960 behind the `[v90ras-law]` handler (4160 packets
    each way). G.711 Table 3 note 2: A-mu-A changes A-law decoder values 26,
    28, 30, 32, 45, 47, 63 and 80 by one LSB. A hairpin capture shows exactly
    those 16 codes (8 per sign) leaving Asterisk on mu-law codes whose
    nearest A-law is the neighbour. The card itself, controller 7 as 7911,
    alternated:

    | Route | Calls | Result |
    |---|---|---|
    | 7920 direct (Cisco BRI to BRI, A-law throughout) | 3 | CONNECT 54666, progress `00b0 00c0 00c1 00c3 00ca` |
    | 17920 (`from-cisco` strips the 1 and dials 7920 back through Asterisk) | 3 | CONNECT 31200 (V.34), stops at `00c3` and retrains |

    So the card's own digital role fails exactly as we do with a truthful
    bit 39 once the A-mu-A hop is in the path. Everything we checked on
    our side was already identical to the card: DIL (9570 codes), TRN1d
    (Ucode 78), Table 1, Phase 2 L1/L2 levels (L1 6 dB over L2 for both, ours
    2 dB hotter), and the INFO0d fields bar bit 13 and the maximum baud
    difference. On our calls the card's CPt reports the pad as exactly
    2.0000 in Table 14 bits 52:67 (now in the `codec-Ucodes` log line), and
    it retrains 600 ms into our MP. Also re-tested with a truthful bit 39,
    with no change: TRN1d 30072T (2 calls), the card's INFO0d nominal and
    maximum power codes (2), and the 2960 route (2). Declaring mu-law
    (`V90_INFO0D_B39=0`) is what lets the card train V.90 across the hop;
    it is a workaround for the route, not for our A-law. What would remove
    it is a path with no A-mu-A, i.e. the 6501 leg in PCMA. Captures:
    `/tmp/d2d.pcap`, `/tmp/p2960.pcap` on the Asterisk host;
    `/var/tmp/b39/p1T`, `p3T`, `hop1` on CT 117.
  - **Fixed in Asterisk the same day: BRI callers answered in A-law.** New
    endpoint `6501-bri` (`allow=clearmode,alaw,ulaw`,
    `codec_prefs_incoming_offer=prefer:configured`) is identified by
    `match_header=From: /<sip:79[0-9][0-9]@192\.168\.88\.62>/`. A new
    `[global]` sets `endpoint_identifier_order=header,ip,username,anonymous`.
    `[v90ras-law]` also accepts `6501-bri`. FXS callers (78XX) still match
    `6501` by IP. The identifier order only takes effect on an Asterisk
    restart, so reloading res_pjsip is not enough. Do not try to unload
    `res_pjsip_endpoint_identifier_ip.so`: it will not load again without a
    restart. After the change (tcpdump: PT 8 on all four legs, CDR
    `PJSIP/6501-bri`):

    | Call | Result |
    |---|---|
    | Card to itself via Asterisk (17920) | CONNECT 54666 (was V.34 31200, 3/3) |
    | Us on 2906, truthful bit 39 (A-law) | 3/3 CONNECT 56000: CPt has one constellation, no bit 128, drn 22, 0 upstream shell errors |
    | Diva as 7811 (FXS stand-in) to 2950 | `PJSIP/6501`, μ-law, CONNECT 41333, as before |
    | Production 2950 as 7911, still declaring μ-law (`V90_INFO0D_B39=0`) | CONNECT 37333 |

    So the 6 dB pad the card modelled was the A-mu-A hop. With a transparent
    path a truthful A-law declaration gets 56000. Backups:
    `pjsip.conf.before-6501-bri-alaw-20261123`,
    `extensions.conf.before-6501-bri-alaw-20261123`.

V.21 first failed PPP at pppd's defaults: a 45-byte LCP
  frame takes 1.5 s at 300 bps, so the 3 s restart timer fires before the
  answer arrives and both sides keep retransmitting (42 frames received,
  all parsed, so the data path was clean). With `--pppd-opt "lcp-restart
  10"` (and pap/ipcp) PPP comes up; pings need `--ping-wait 20
  --ping-interval 10`, because an 84-byte ping round trip is 6.5 s at 300 bps.


`tools/eicon_call_batch.py` dials 7910 and 7900, which are now the MultiTech
ISI card's numbers: both answer V.34 only (no PCM in V.8) and reach V.34 31200
data, and nothing on them runs the echo menu any more, so its V.90 echo rows
report 0 echoes.

## Downstream decision under loop noise: nearest-point slicer (2026-11-19)

The browser lab's analogue-loop noise model (`loopLine` in
`web/modem-lab/dist/engine-pair.mjs`) expands each codeword, adds Gaussian
noise and requantises to µ-law, as the ATA or CO codec would. Under that
noise our analogue roles broke long before V.34. The table shows a 64 KB file
each way, one call per point, before and after the fixes below:

| Loop noise | V.34 | V.90 before → after | V.92 before → after |
|---|---|---|---|
| −86 dBm0 | pass, 33600 | pass, 31200/56000 → same | pass, 48000/56000 → same |
| −76 dBm0 | pass, 33600 | 31200/52000, downstream 2,680 of 65,536 bytes in 120 s → **pass** (18.0 s) | no connection → **pass**, Quick and full (11.7 s) |
| −66 dBm0 | pass, 33600 | 31200/48000, disconnect → connects, 16,187 bytes down | no connection → connects; full 15,042 down, Quick 9,942 up |
| −56 dBm0 | pass, 33600 | no connection → no connection | no connection → connects at 37333/38666, stalls |
| −46 dBm0 | pass, 28800 | no connection | no connection |

**V.90 Phase 4 data/training decision** (`v90_analogue_phase4.c`,
`slice_frame()`). The demap returned ≤0 for any Ucode outside the requested
constellation and dropped the whole six-symbol frame, so one quantisation
step of noise lost a frame. §5.4 defines only the transmitter's mapping. The
receiver now takes the nearest enabled point, sign included, in signed
linear level before `v90_demap_*_frame`, whenever `level_tolerance > 0` (the
engine default via `ME_V90A_SLOT_LEVELS`, the same switch that already makes
Ri's level test tolerant). Tolerance 0 keeps the exact test for the digital
bearer and for offline taps. The shared `v90_demap_*_frame()` in `v90.c` is
unchanged, because V.91 and the offline decoders use a demap failure as a
frame-phase signal. The Phase 4 log line now reports "sliced codewords".
`v90_analogue_rx_test`'s one-step-noise case (a sparse CPt, every mapped
codeword moved one Ucode) gives 2,766 sliced and B1d 48/48 with 0 bit
errors. The exact test on the same stream gives 461 demap failures and no
B1d.

**V.92 Phase 3 slot levels** (`v92_analogue_phase3.c`,
`v92a_config_t.tolerant_slots`). The engine's G.711 path called
`v92a_init()`, whose Sd/S̄d slot tests were exact, so at −76 dBm0 every call
ended "Sd-bar timeout (9.5.2.2.1)". It now uses the line front end's
tolerances (zero slots 0.2, W slots 0.35) without that front end's Sd
straddle, under the same `ME_V90A_SLOT_LEVELS` default. V.92 Phase 4 already
decided in the linear domain (`v90a_linear_put` with the slicer
constellation).

**CP noise margin raised to 4σ** (`v90_analogue_phase4_build_cp()`,
`ladder[] = {4.0, 3.0, …}`, which serves V.90 and V.92 alike). At 3σ to each
decision boundary, a noise-limited CP passed B1d and then lost LAPM frames.
With the 4σ top rung, a 64 KB file each way:

| Loop noise | V.90 | V.92 (full startup) |
|---|---|---|
| none, −86 dBm0 | unchanged: 31200/56000, pass | unchanged: 48000/56000, pass |
| −76 dBm0 | 31200/52000, pass | 48000/56000, pass |
| −66 dBm0 | 46666 (was 48000); 56,622 of 65,536 down (was 16,187) | file complete both ways in 80.3 s, but on a V.90 fallback (31200/46666) |
| −56 dBm0 | no connection | 31200/36000; 5,486 down (Quick: 58,025) |

A clean or quiet line plans the same CP as before, because the measured σ
there is below the G.711 quantisation step. Still open: at −66 dBm0 and noisier the remaining
loss is LAPM frames at rates that pass B1d. V.92's PCM upstream at −66 dBm0
(Quick Connect: 7,144 of 65,536 bytes up at 48000) was the digital side's
CPd margin, now 4σ too (v92_quick_connect.md, "Precoded upstream margin
raised to 4σ"). With it, V.92 Quick Connect passes at −66 dBm0
(48000/56000, 20.4 s).

## §9.6 renegotiation CP redesigned on codeword flips (2026-11-19)

V.90 §8.5.2 makes the downstream constellation the analogue modem's choice,
and §9.6.2 lets it choose again in each renegotiation. Until now the role
re-offered the Phase 3 CP unchanged. Now:

- **The measurement.** `v90_analogue_phase4_put()` counts codeword flips on
  every grid it maps through: TRN2d, MP, B1d and data. For each decided
  Ucode it counts the decisions that could show a flip (the neighbour is off
  the grid) and the flips seen. `v90_analogue_phase4_codec_sigma()` solves for
  the noise before the codec with the solver the V.92 CPu uses
  (`v90_dil_codec_flip_sigma()`, docs/v92_quick_connect.md). On a linear input
  the line slicer only hands this receiver grid points, so it reads 0 and
  nothing changes.
- **The redesign** (`redesign_rr_cp()` in `v90_analogue_phase3.c`). It runs on
  the digital modem's Rd→R̄d (§9.6.2.2.2) and before our own S (§9.6.2.1). It
  thins Phase 3's CP to Phase 3's margin (at least 3σ) using codec thresholds
  (`v90_analogue_phase4_thin_cp()`, shared with the V.92 CPu). The result is a
  subset of that CP, so §8.5.2's rules still hold. The transmitter
  re-encodes CP/CP′/CPs from it (`v90_analogue_tx_set_cp()`). The receiver
  demaps the renegotiation's B1d with it (`v90_analogue_phase4_set_rr_cp()`).
- **A trap in that hand-over.** R̄d is 24T, so it usually ends inside the
  block that reported the Rd→R̄d event. The renegotiation's TRN2d mapper was
  therefore already running when the new CP arrived. A CP held "until the
  data mapper stops" then waited for the next renegotiation. The digital
  modem mapped B1d at drn 11 and we demapped it at drn 22 (278 bit errors).
  The CP is now held only while the receiver is still in B1d or data.

**Measured** (engine pair, digital side forced by `ME_V90_RENEG_AFTER_MS=6000`):
- A clean line's 56000 CP was loaded into a −50 dB call (`V90A_CP_DUMP` /
  `V90A_CP_LOAD`). Startup B1d took 256 bit errors. The redesign read σ 8.14
  from 523 flips (the loop's rms is 7.91) and thinned drn 22 → 11. The digital
  side decoded the CP at drn 11, and the renegotiation's B1d had 0 bit errors.
- With Phase 3's own CP at −50 dB (u-law and A-law) the redesign has almost
  nothing to remove, and the renegotiation completes without a retrain.
- Clean: 0 flips, CP unchanged.

**Analogue-initiated §9.6 fixed (same day).** Started by us
(`ME_V90_ANALOGUE_RATE_RENEGOTIATE_MS`), it had never completed against our
digital side, even on a clean line. The digital modem answers our S/S̄/CP with
Rd (§9.6.1.2.2). The Rd→R̄d handler took that as a digital-initiated
renegotiation and called `v90_analogue_tx_rate_renegotiate()`, but our
transmitter was mid-CP, not in data. The call failed, Phase 4 was marked
failed, and the §9.4.2 deadline retrained the call 40 ms later.

§9.6.2.1.4 says the initiator keeps sending CP and goes on as §9.4.2.3. So
when we initiated, R̄d now changes nothing on the transmit side. The CP isn't
redesigned again either: the one already on the wire is the one B1d uses.

Engine pair, all completing with no retrain, a clean renegotiation B1d, and
the digital side's "downstream data mode resumed after B1d":
- u-law and A-law, clean and at −50 dB.
- The CPs/Rt echo-reconditioning cycle (`..._SILENCE=1`), clean and at
  −50 dB.
- The dense-CP load at −50 dB, where the redesign at initiation went
  drn 22 → 11.

Three fast.list rows cover it.

**Live on both Diva cards (d5788dae, 2026-11-19, CT 117).** One call to each
card, A-law, `tools/eicon_ppp_direct.py --law alaw --mode v90 --role analogue
--ext 7920|7930 --pings 20`. Both connected at 56000/31200 on the first
attempt, and the two calls gave the same results below. The DIL planner saw the levels on the
G.711 grid, used codec thresholds, and still kept drn 22 (§8.5.2). B1d was 48 of
48 frames with 0 bit errors, with no retrain and no Tone B. PPP/PAP came up,
and 20 of 20 pings returned on each card (RTT 405-433 ms on the 7920, 386-433 ms on the 7930). The line has no measurable codec
noise, so this only shows the codec-threshold planner costs no rate on a clean
line. Neither §9.6 path ran: the card never asked for a renegotiation, and we
did not set `ME_V90_ANALOGUE_RATE_RENEGOTIATE_MS`.

**Analogue-initiated §9.6 live on both Diva cards (2026-11-19).** All calls
were A-law at 56000/31200, with the renegotiation started 12 s into data mode
(`ME_V90_ANALOGUE_RATE_RENEGOTIATE_MS=12000`) and 40 pings over PPP. Each was
one call, and each completed without a retrain:

| card | variant | renegotiation | pings |
|---|---|---|---|
| 7920 | plain (S, S̄, CP) | Rd at +359 ms; B1d 48/48, 0 bit errors | 40/40 |
| 7930 | plain | the same | 40/40 |
| 7920 | CPs echo reconditioning (`..._SILENCE=1`) | Rd, CPs′, SCR, CP, Rt; B1d 48/48, 0 errors | 40/40 |
| 7930 | CPs echo reconditioning | the same | 40/40 |

The ping round trip reached 2.8 s during the renegotiation, against about
400 ms otherwise.

**Fall-forward (2c158288).** `ME_V90_ANALOGUE_STARTUP_DRN=<n>` is a diagnostic
that caps the startup CP. Phase 3's full CP is kept as the one §9.6
renegotiates from, so a clean line has a faster rate to move up to. On the
7920 with n=10, data started at 40000/31200. At +12 s we renegotiated with the
drn 22 CP (CP redesign `drn 22 -> 22`, 0 flips). The renegotiation's B1d
decoded 48 of 48 frames with 0 bit errors with the drn 22 CP. B1d's frame
layout depends on drn, so that decode shows the card had moved to 56000.
There was no retrain, and 40 of 40 pings returned. The 7930 gave the same
result in one call: 40000 at startup, then 56000 after the renegotiation,
with B1d 48/48 and 0 bit errors, and 40 of 40 pings. With CPs echo
reconditioning (`..._SILENCE=1`) the fall-forward also completed on both cards,
one call each: 40000 to 56000, the card's Rt and R̄t received, B1d 48/48 with
0 bit errors, no retrain, 40 of 40 pings. The engine pair agrees:
the digital side's data mapper goes from drn 10 to drn 22 (fast.list row).

## Open D-Modem as the digital answerer, 23 November 2026

Our analogue caller dialled stock D-Modem `84d3a3c` over local SIP/PCMU.
D-Modem decoded INFO1a as V.90, 3200 baud upstream and U_INFO 78. Our
analogue side began Phase 3 and sent S and PP. Its receive tap then held
a 1200 Hz tone for more than 100 ms. Our §9.5.2 Tone B detector initiated
a retrain 119 ms after our Phase 3 handoff, before we detected Sd.
D-Modem's transmit tap independently shows the 1200 Hz burst. Its own
receiver logged Tone A and opened a retrain 120 ms after accepting
INFO1a, while the repeated INFO1a burst was still on the captured line.
The subsequent Phase 2 probe stalled and the call ended with NO CARRIER.

With `ME_V90_ANALOGUE_INFO1A_REPEATS=1` as the only startup change, two
calls reached V.42 LAPM at 56000 downstream and 31200 upstream. The first
transferred 1900 exact bytes each way and the second transferred 16384
deterministic pseudorandom bytes each way. The default four-copy burst
was retained for existing peers.

## Lost INFO0d and the §9.2.2.2.2 re-reversal, 24 November 2026

D-Modem's interop notes report a PCTel HSP56 missing INFO0d about one call
in six until the digital side resent it. Our digital side already does
(§9.2.1.2.1), but nothing tested it. `V90_TEST_DROP_INFO0D=N` makes our
analogue receiver discard its first N CRC-clean INFO0d frames, and the
engine pair then measures this:

| INFO0d dropped | before | after |
|---|---|---|
| 0 | CONNECT at 15.60 s | same |
| 1-3 | CONNECT at 16.16 s (one acknowledged INFO0d resend) | same |
| 4, 5, 6, 8 | no CONNECT in 40 s | CONNECT at 18.22, 19.36, 20.50, 22.80 s |

From four drops on, the digital side's resend guard (4 acknowledged INFO0d
with no acknowledgement back, `get_info0_baud()`) goes to Tone B while the
analogue side is still repeating INFO0a. The analogue side then reverses
Tone A 80 ms after its last INFO0a frame. The digital side sets that
reversal aside as one of a Courier's INFO0a phase changes (the 120 ms check
in `FIRST_NOT_B_WAIT`). Our analogue side then held !A for good, because it
had no §9.2.2.2.2 handling: after 2000 ms with no Tone B reversal, the
analogue modem conditions its receiver for Tone B and proceeds per
§9.2.2.1.3, that is, reverses again. `FIRST_NOT_A` now does that, and the
repeated reversal is accepted. A real analogue modem that follows
§9.2.2.2.2 recovers the same way; the digital side's 120 ms check still
costs it those 2 s. `tests/fast.list` covers 1 and 4 drops.

## INFO0d missed outright on a noisy loop: §9.2.2.2.1's Tone B rule, 7 December 2026

On the Modem Lab Terminals line, a V.90 call whose analogue caller sat on a
loop at −41 or −36 dBm0 noise (`noiseDb` 25 or 20) reached data mode after
69 s, at `CONNECT 2400` both ways, while the same call at −46 dBm0 connected
31200/56000 in 17 s. `engine_pair_test --loop-noise-to-call 25` reproduces
it natively, so it was not the WASM build.

The analogue side never left `rx=INFO0`. The digital side had sent its one
INFO0d and moved to Tone B. Then the 60 s training timeout fired, and the
engine's V.90 timeout path goes to V.22bis (`V90 timeout -> fallback
V22BIS`), not to V.34.

Two things combined:

- `me_v90_prepare_info0a_preroll()` replays the V.8 history from the
  post-JM gap into the Phase 2 receiver, so that the peer's INFO0 is not cut.
  It counts a 40-sample block as quiet only below rms 100, an absolute floor
  of about −44 dBm0. Loop noise at −46 dBm0 passes (95 ms replayed). At −41
  dBm0 no block is quiet: "no post-JM gap … INFO0 pre-roll skipped". The
  receiver then starts after INFO0d's sync word. The bits it demodulated
  begin `0011111111110101…`, while the clean run's stream still holds the
  `01110010` sync before that.
- V.90 §9.2.2.2.1 says: "If … the analogue modem detects Tone B before
  correctly receiving INFO0d … the analogue modem shall repeatedly send
  INFO0a". The digital side then repeats INFO0d (§9.2.1.2.1). Our INFO0-stage
  detector for that tone (the zeros-outside-a-frame run that serves V.34
  §11.2.2.1.1) excluded `v90_mode`. So only a CRC-failed frame (`INFO0_BAD`)
  could start the repeat, and a frame with no sync never fails a CRC.

The fix enables that detector for the V.90 analogue modem too, which logs
`Tone B before INFO0d (V.90 9.2.2.2.1)`. FIRST_A's existing
`TONE_SEEN && !info0_received` branch sends INFO0a again, and the digital
side answers with an acknowledged INFO0d 220 ms later. Measured in the lab:

| loop noise | before | after |
|---|---|---|
| −46 dBm0 (`noiseDb` 30) | 31200/56000 at 16.8 s | same |
| −41 dBm0 (25) | `CONNECT 2400` at 69 s | 31200/56000 at 17.4 s, data both ways |
| −36 dBm0 (20) | `CONNECT 2400` at 69 s | 31200/56000 at 17.4 s, data both ways |
| −31 dBm0 (15) | not measured | 31200/56000 at 17.4 s, data both ways |

`web/modem-lab/test-terminals.mjs` call 5 covers the −41 dBm0 case.

Still open:

- The pre-roll quiet floor is absolute. A gap test relative to the JM level
  would replay INFO0d on noisy loops too, and save the ~220 ms the
  §9.2.2.2.1 recovery costs.

## The DIL started inside Jd on a noisy loop, 7 December 2026

With Phase 2 fixed, `engine_pair_test --call-env ME_V90_ROLE=analogue
--loop-noise-to-call 25` still failed. The caller stayed in TRN2d until the
§9.4.2 deadline, made three §9.5.2 retrains at 3200/31200, and ended up at
`CONNECT 2400` (V.22bis) after 69 s. Calls at 26–28 dB failed the same way.

**The lab is not a counter-example.** The lab connected 31200/56000 because
its PCM receiver never sees the noise. `browser_receive_line()` runs on the
linear samples after `me_rx_g711_impl()` has already fed the codewords,
byte-exact, to `me_v90_analogue_rx_codewords_locked()`. So in the lab the
noise reaches Phase 2 (V.34 DPSK) and not Phase 3/4. A real loop puts the
noise in front of the analogue modem's codec, which is what
`--loop-noise-to-call` does (noise added, then requantised to G.711).
µ-law requantisation was not the fault.

**The fault was ours, and it was in the measurement, not the selection
policy.** The analogue Phase 3 log said `DIL measured: 92 Ucodes … gain
18.63 dB, RBS slots 0x3F`, on a path with no pad and no robbed bits. A
per-Ucode dump showed Ucodes 2–6 (sent at levels 16–48) arriving at ~3700,
which is the level of the TRN1d Ucode (U_INFO 78). The DIL had been measured
from inside Jd:

1. `v90_analogue_rx.c` has a second witness for the J'd→DIL boundary (§9.3.2.8):
   eight consecutive symbols off the TRN1d codeword that Jd/J'd ride on
   (§8.4.2, §8.4.3). It tested `ucode != trn1d_ucode`. At −41 dBm0 the noise
   is σ≈140 against a µ-law step of 128 at Ucode 78, so most Jd symbols
   requantise to a neighbour. The run fired inside Jd. The noise then read
   as gain and as RBS in every slot, and the plan found nothing at 3σ. At
   0σ it had Mi≈14 (CPt drn 21, CP drn 9), which TRN2d cannot carry.
2. With (1) fixed, the measurement was right (0σ Mi≈36), but `dil_enough()`
   still stopped at 53% coverage as soon as a 0σ plan existed. §8.4.1 sweeps
   the ladder from the bottom, and noise thins the constellation from the
   bottom (docs/v90_constellation_selection.md), so half a pass measured the
   half the noise removes. The builder fell to drn 1 at 1σ. MP decoded, but
   B1d never did.
3. The gain was a mean of per-Ucode ratios. It read +2.1 dB on a 0 dB path,
   and it goes on the wire as CP's TRN1d gain (Table 14 bits 52:67).

Fixes:

- `off_trn1d_level()` measures the spread of |level| over TRN1d itself. A
  symbol counts toward the exit run only when it is more than 4σ from that
  mean. With no spread (an exact bearer) this is the codeword test it
  replaced. A first DIL segment inside the band is still caught by J'd's
  twelve zeros.
- `dil_enough()` keeps measuring, up to a full pass, while no plan exists at
  3σ (`DIL_ENOUGH_SIGMAS`). A clean line still stops at 53%.
- `v90_dil_measure_levels()` takes the gain as a ratio of level-weighted
  sums. The large Ucodes decide it, and a real pad still reads as the pad.

Measured (`engine_pair_test --expect V90 --call-env ME_V90_ROLE=analogue
--loop-noise-to-call N --seconds 90`, µ-law):

| N (loop noise) | before | after |
|---|---|---|
| 20 (−36 dBm0) | not measured | 31200/29333, 16.3 s |
| 25 (−41 dBm0) | `CONNECT 2400` at 69 s | 31200/28000, 16.2 s, gain 0.05 dB, drn 1 at 4σ |
| 26–28 | V.22bis after the 60 s timeout | 31200/28000–29333, 15.7–17.4 s |
| 35 (−51 dBm0) | 31200/29333 | same |
| 60 | 31200/50666 | same |

Every row connects on the first attempt, with no retrain, and the payload
arrives intact both ways. A-law passes at 20, 26, 28, 30, 35 and 45 dB.
`tests/fast.list` pins the 25 dB µ-law call.

### Should repeated Phase 4 failures step down, or go to V.34?

V.90 has no step-down rule in its retrain clauses. §9.4.2 requires a
§9.5.2.1 retrain when B1d has not arrived within 15 s plus five round trips.
§9.5.2.1 and §9.5.2.2 then return to Phase 2 (§9.2.2.1.4, §9.2.2.1.3). The
levers are the analogue modem's own:

- **Downstream:** CPt and CP are the analogue modem's choice (§9.4.2.1,
  §9.4.2.3). We rebuild them from a fresh DIL on every attempt. Once the DIL
  is measured honestly, that choice is the step-down, and here it got the
  first attempt through.
- **Upstream:** §9.4.2.4 takes the highest rate both modems enable at or
  below MP's maximum. The "3200/31200 every retrain" profile in the log is
  the upstream, and it was not what failed.
- **V.34:** every Phase 2, retrains included, ends with the analogue
  modem's INFO1a, whose bits 37:39 choose V.90 or V.34 (§9.2.2.1.9). The
  digital modem follows into V.34 as the call modem (§9.2.1.1.8), and "any
  subsequent retrains shall use Phase 2 of V.90". So after repeated PCM
  failures, the spec's own way out is V.34 chosen in INFO1a, not V.22bis
  from a timeout.

Our analogue role does this since the section below, "Choosing V.34 in
INFO1a".

Still open:

- **A-law at 25 dB (this seed) misses Ed.** The DIL and plan are sane (gain
  0.26 dB, drn 2 at 3σ) and MP′ decodes. The caller sends CP′, E and B1, but
  never sees the digital side's single Ed (§9.4.1.4). The Ed detector wants
  two whole all-zero CPt frames (`ED_FRAMES`), so one noisy bit loses it.
  The caller reaches data only after a second retrain (`CONNECT` at 56 s), and the
  answerer's payload, sent while the caller was retraining, does not arrive.
- Under noise the DIL reports `RBS slots 0x3F`. The mask only feeds the log,
  but it reads the noise as robbed bits.

## Choosing V.34 in INFO1a, 7 December 2026

The analogue role can now take V.90's own exit from PCM: its INFO1a chooses
V.34 (§9.2.2.1.9, Table 11), and it runs V.34 Phase 3/4 as the answer modem
(V.34 §11.3.1.2). The digital side follows as the call modem (§9.2.1.1.8);
that half already existed ("V.90 declined by peer INFO1a").

**Why the INFO1 exchange needs no new code.** V.90 Phase 2 already gives the
analogue modem the V.34 answer modem's position. It sends Tone A and INFO0a,
transmits CC at 2400 Hz, receives the digital modem's L1/L2, and receives
INFO1d, which is INFO1c (Table 9). Table 11 is bit-identical to V.34 Table 16.
So `prepare_v90_info1a_v34()` calls the plain answerer's `prepare_info1a()`:
the answer→call rate comes from INFO1d's rows, call→answer from our own L1/L2
measurement, and the pair is bounded by both INFO0s. `info1a_sequence_tx()`
then sends it with V.90's framing (leading arbitrary point, contiguous
repeats).

**The role flip.** SpanDSP keys both the V.34 role and the V.90 analogue role
on `calling_party`. Once the last INFO1a has gone out,
`v90_analogue_enter_v34_answer()` clears `calling_party` and `v90_mode` (tx,
rx and top level), sets the scramblers to GPA for transmit and GPC for receive
(V.34 §7, the mirror of the digital side's call-modem taps), and enters the
plain answerer's `s_not_s_baud_init()`. That routine takes our transmit power
and pre-emphasis from INFO1d, as V.34 §11.2.1.2.9 requires. In the engine,
`prepare_v90_analogue_phase3_locked()` sees `v34_v90_analogue_v34_selected()`
at the Phase 2/3 seam. It sets `g_mod = ME_MOD_V34`, builds no PCM receiver,
and switches off the 2400 Hz CC-echo notch, which would sit inside the V.34
receive band. From there the plain V.34 transmit, receive and data paths run.

**Retrains go back to V.90 Phase 2** (§9.2.2.1.9: "any subsequent retrains
shall use Phase 2 of V.90"). `restart_v34_phase2_ex_locked()` hands a call that
chose V.34 to `restart_v90_analogue_phase2_locked()`, and that sets `g_mod`
back to V.90. `v34_restart()` restores `calling_party` and the analogue taps.
This covers both a retrain we start and one the digital modem starts: both
sides go through V.90 Phase 2 and choose V.34 again. V.34 §11.6 rate
renegotiation works from either side.

**When it is chosen:**

- `ME_V90A_CHOOSE_V34=1`: on the first INFO1a. This is a test hook; AT+MS has
  no field for "V.90 negotiated, V.34 chosen at INFO1a".
- After `ME_V90A_V34_AFTER_FAILURES` §9.4.2 Phase 4 failures in one call,
  on the next §9.5.2 retrain. An explicit 0 disables this trigger. The
  default is two failures, or one failure when a full DIL yields no legal
  CP/CPt pair.
- At the training timeout of a call still in V.90: one more §9.5.2 retrain
  that chooses V.34, with a fresh training window. This replaces the
  `V90 timeout -> fallback V22BIS`, which has no place after a V.90 Phase 2.
  A call that chose V.34 and still times out keeps the old V.22bis fallback,
  as the digital side does.

If there is no INFO1d (V.92 short Phase 2) or no legal rate pair, INFO1a falls
back to Table 10 and says so in the V.34 log.

Measured (`engine_pair_test`, whole engines):

| case | result |
|---|---|
| forced, µ-law / A-law | V.34 31200/31200 at 14.4 s, payload intact both ways |
| forced, retrain from data, either side starts it | back through V.90 Phase 2, V.34 again 7 s later, payload intact |
| forced, §11.6 renegotiation, either side starts it | settles (26400 at 37 dB) |
| `--loop-noise-to-call 10`, default policy | two Phase 4 failures, then V.34 12000 at 64.7 s (deterministic) |
| `--loop-noise-to-call 11`, `ME_V90A_V34_AFTER_FAILURES=0` | timeout at 60 s chooses V.34; `CONNECT 12000` at 89 s, not V.22bis |

`tests/fast.list` pins the forced µ-law and A-law calls and the retrain from
V.34 data.

Still open, all found on the noisy runs:

- **Fixed, same day: our L1/L2 probe read INFO1d as noise on a retrain.** At
  11 dB the analogue's retrain probe measured noise 21876 against tone gains
  near 5200 (SNR −12 dB at every symbol rate), so `prepare_info1a()` found no
  pair and a requested V.34 went out as Table 10. The last two L2 blocks read
  95866 and 591251 in the 1200 Hz bin, against about 8000 in the other empty
  bins: the digital modem's INFO1d (1200 Hz DPSK) had arrived before the
  analysis stopped. `perform_l1_l2_analysis()` has a guard for exactly this
  (skip a block whose empty bins sit 12 dB above L1's, end L2 when the 1200 Hz
  bin rises), but it ran only for the plain V.34 answer modem. The V.90
  analogue modem holds the same place (silence or Tone A at 2400 Hz while it
  receives the probe, then INFO1d on 1200 Hz, §9.2.2.1.8), so the guard now
  covers it.

  Turned on as it was, the guard ended L2 after 0 blocks on this line ("1200
  Hz at 1.67 of the probe tones"). Its end test compared the 1200 Hz bin only
  with the probe tones, and at this noise an empty bin is already that large.
  The end test now also requires the bin to stand 12 dB (4x) above L1's
  empty-bin median, the same floor the skip test uses. INFO1d's onset read
  12-74x that median and noise blocks at most 3x. This applies to the plain
  V.34 answerer too, and a noisy line no longer ends its L2 on noise.

  After the fix, the same retrain skips block 19 ("12.7 dB above L1's"), ends
  L2 after 11 blocks and reads noise 9238. The next retrain's Table 11 INFO1a
  is built from a real measurement (3200/3200, projected 24000). One retrain
  at 11 dB still grades every rate unusable at −4.4 dB. That is the probe's
  own score (the weakest tone in the band against per-bin noise), not
  contamination, and it falls back to Table 10 as before.
- **Fixed 8 December: V.42 lost on the 10 dB call.** The digital side
  entered V.90 data alone at 16.7 s: it decoded our B1, but its B1d never
  decoded here (§9.4.2). Its V.42 detection ran with no ODP to hear and
  settled on the V.14 fallback, and both V.90 retrain paths then "resumed the
  existing data link". The caller's own detection later found no LAPM peer
  either, and V.14 at 13.4 dB / 12000 bps corrupted the data. §11.5 keeps an
  error-control link across a retrain, but only one the two modems agreed on,
  and V.42 §7.2.1 detection needs both ends in data. So
  `me_ec_redetect_after_retrain_locked()` now marks a retrain out of data
  mode, in either V.90 role, when detection is still running or ended in that
  fallback. Every return to data (V.90 digital, V.90 analogue, plain V.34)
  goes through `me_ec_redetect_on_resume_locked()`, which re-runs detection
  instead of resuming. Plain V.34 already did this for its own retrains. A
  LAPM or MNP link that connected is still kept. The same call now ends
  "V.42 LAPM connected" on both sides (µ-law at 70.7 s, A-law at 67.8 s), and
  the caller's payload arrives intact.

  **Fixed 10 December: early CONNECT and DTE traffic on the 10 dB call.**
  The two V.90 directions enter data independently. The analogue modem
  sends B1 and can transmit marks while waiting for B1d (V.90 §§9.4.1.6,
  9.4.2.5–6). The digital modem therefore had valid upstream carrier, but
  T400 started at the first upstream bit, expired against marks and handed
  the DTE buffered V.14. A run sending immediately on each CONNECT reproduced
  the 16.66 s answer-side CONNECT, 415 junk octets before the caller's text
  at the answer DTE, and none of the answer's 12 lines at the caller.

  The digital answerer now listens for ODP, LAPM or MNP as soon as the bits
  arrive. It defers the V.42 §7.2.1.3 timeout verdict through the caller's
  §9.4.2 Phase 4 deadline, then counts the configured T400 on received bits.
  A retrain during detection restarts the probe. LAPM established before a
  retrain stays up. A genuine non-error-correcting caller still gets buffered
  V.14 via +ES (V.250 §6.5.1). Appendix I.3 b) buffering keeps the caller's
  early text until CONNECT. The answerer also polls immediately after UA and
  waits for the peer's numbered LAPM traffic before giving the DTE CONNECT.
  On the noisy A-law run, the caller repeated SABME after losing UA and
  reset the answerer's outstanding frames (V.42 §8.3.2.1 note 3).

  Whole-engine loop, DTE payload sent on each side's own CONNECT:

  | Case | Caller / answerer CONNECT | DTE result |
  |---|---|---|
  | 10 dB µ-law, default LAPM | 60.92 / 60.96 s | V.34 LAPM after retrains. One-line probe exact both ways. In the 64-line run, 64 upstream and 22 complete lines of the exact downstream prefix by 100 s. |
  | 10 dB A-law, default LAPM | 71.56 / 71.60 s | V.34 LAPM after retrains. One-line probe exact both ways. In the 64-line run, 64 upstream and 3 complete lines of the exact downstream prefix by 100 s. |
  | 10 dB µ-law, `AT+EFRAM=16,16` on both ends | 52.68 / 52.74 s | 64 of 64 lines exact in each direction by 111.60 s. |
  | Clean µ-law with LAPM | 16.78 / 16.82 s | 64 of 64 lines exact each way. |
  | Clean µ-law, caller configured for V.14 | 15.22 / 29.88 s | 6528 octets exact each way, including the caller's text sent before the answerer reported CONNECT. |

  Neither 10 dB default run exposed V.14 or put junk ahead of the LAPM
  payload. The long downstream transfers still incurred LAPM retransmissions
  after CONNECT. Hardware interop was not measured for this change.

### V.34 rate direction after Table 11 fallback

The 10 dB fallback settled on 12000 bit/s downstream and 31200 upstream.
The analogue DCE is the V.34 **answer** modem (V.90 §9.2.2.1.9), even
though it originates the call and remains the V.42 caller. The engine used
the call direction to read the MP rates. At 12.3 dB it therefore compared the
downstream B1 measurement against 31200 and asked for an unnecessary §11.6
renegotiation. The rate checks, loss backoff and renegotiation now use the
same datapump direction as the MP encoder (V.34 §10.1.3.9). The same 12.3 dB
check reads 12000 and skips the rate change.

The V.34 receive callback also passed the RX rate to the LAPM clock. The
digital side counted out 31200 bits for a one-second timer while actually
sending at 12000 bit/s (2.6 s). The analogue side ran the reciprocal error.
After the fix the V.42 logs give 12000 for the digital transmitter and
31200 for the analogue transmitter. A rate change preserves the remaining
timer duration (V.42 §§9.2.1, 9.2.6), and the answerer's T400 receive budget
still runs on the received bits (§7.2.1.3).

With both fixes and 16-octet LAPM frames in both directions, the 64-line
burst was exact both ways by 81.84 s in µ-law and 111.36 s in A-law.
With the default 128-octet frames, both runs delivered all 64 upstream
lines, but only 7 downstream in µ-law and 11 in A-law by 150 s. The bytes
received were an exact prefix. In a separate build, changing only the
analogue modem's Table 11 V.34 receive MP ceiling to 9600 bit/s preserved
the 31200 bit/s upstream and both V.90 retrains. With default LAPM frames
that build delivered all 64 lines each way by 61.94 s in µ-law and
62.06 s in A-law. The default rate policy still selects 12000 bit/s on
this loop.

### Hybrid echo at both ends

The whole-engine pair now models hybrid echo. Each receive path gets
its own transmitter through independent delay history and the three-tap
hybrid from `v34_duplex_test`, summed with the wanted signal before G.711
encoding. The bulk delays were 144 samples (18 ms, within the HT802 bench's
measured range) and 2136 samples (267 ms, the VG224 rig's measured return).
The return losses below are nominal. The harness prints the actual power
ratio before encoding and counts clipping in each direction.

Each DTE sent a distinct 6528-octet binary payload on its own CONNECT. The
test required it to be the first payload at the other DTE. Both clean
controls passed at 56000 downstream / 31200 upstream in V.90. There was no
added noise in any arm. Rates in the table are downstream/upstream in bit/s.

| Echo arm | µ-law | A-law |
|---|---|---|
| 18 ms, 30 dB into the digital answerer only | V.90 56000/28800, exact | V.90 56000/31200, exact |
| 18 ms, 30 dB into the analogue caller only | No CONNECT in 95 s. V.22bis 2400 at 123.4 s on the extended run. | V.34 21600/21600, exact |
| 18 ms, 30 dB at both ends | V.34 24000/28800, exact | V.34 24000/28800, exact |
| 18 ms, 20 dB at both ends | V.34 16800/28800, exact | V.34 16800/28800, exact |
| 18 ms, 10 dB at both ends | V.34 7200/28800, exact | V.22bis 2400, exact |
| 267 ms, 30 dB at both ends | No CONNECT in 145 s | V.90 32000/28800, dropped before both transfers completed |
| 267 ms, 20 dB at both ends | V.34 16800/28800, exact by 103.5 s on the extended run | V.34 16800/28800, exact |
| 267 ms, 10 dB at both ends | V.34 7200/28800, exact | V.34 7200/28800, exact |

Both 18 ms / 30 dB rows repeated at the same rates and CONNECT times.
Measured return loss was 30.65–30.87 dB, with zero clipped samples. In the
answerer-only arm the digital canceller found the same 144-sample delay in
both laws and reduced the echo-only RMS from 123 to 2 in µ-law and 122 to 8
in A-law. The caller-only split puts the main V.90 failure on the analogue
receive path in this setup. In the bilateral 30 dB arms the analogue modem
repeatedly reached MP/Ed with zero validated B1d frames, waited out V.90
§9.4.2, and retrained per §9.5.2.1. Equal injected return loss therefore
degraded the two directions by different amounts.

Results varied with the individual training and data attempts. At 18 ms /
40 dB µ-law carried the full payload in V.90 at 30666/28800 while A-law
fell back to V.34. At 267 ms / 40 dB µ-law reached V.90 at 40000/28800 and
took 58.18 s to deliver the downstream payload after CONNECT, against
3.16 s upstream. At 18 ms / 50 dB both calls reached V.90 LAPM. The µ-law
downstream transfer remained incomplete at 145 s and the A-law call dropped.
These are modeled whole-engine measurements.

Repeat the original silent-DIL control with the command below.

```sh
./engine_pair_test --loop-echo-db 30 --loop-echo-delay 144 \
  --both-env ME_MODE=v90 --call-env ME_V90_ROLE=analogue \
  --call-env ME_V90_ANALOGUE_SCR=0 --both-at ATS2=255 \
  --expect V34 --both-log 'V.42 LAPM connected' --seconds 95 --hold-seconds 6 \
  --payload-random-bytes 6528 --payload-on-connect --payload-first
```

### Train the V.90 constellation while transmitting

With silence during DIL, the analogue receiver measured the downstream
while its own transmitter was quiet. The 18 ms hybrid returned the
analogue transmit signal during CPt/CP and data, after the constellation
had already been selected. The DIL then overestimated what the downstream
could carry. Sending SCR during DIL, as V.90 §9.3.2.9 permits, puts that echo
into the measurement used to build CPt and CP. The analogue receiver also
accepts the nearest-point decision region around each outer symbol of
Rd/R̄d or Rt/R̄t (V.90 §§8.6.4, 9.6.2). It still requires the repeated
six-symbol sign pattern and the polarity reversal.

On the bilateral 18 ms / 30 dB loop, the old silent-DIL control fell back
to V.34 at 24000/28800 in both laws at 85 s. With SCR, both calls established
V.90 on the first attempt at 28000/31200 and passed all 6528 octets each way.
The analogue DTE reported CONNECT at 16.70 s in µ-law and 15.62 s in A-law.
The downstream payload completed 6.02 s after CONNECT in µ-law and
40.92 s after CONNECT in A-law. A separate run forced a §9.6 change 3.5 s
into data in each law. Both returned through B1d and delivered the full
payload. The clean control still carried 56000/31200 in both laws.

At 18 ms / 40 and 50 dB the new runs also completed in V.90 in both laws.
At 20 dB, µ-law delivered both payloads over V.34 16800/28800 and A-law
reached V.90 29333/26400 with the downstream transfer incomplete at 95 s.
At 267 ms / 30 dB, µ-law delivered both payloads over V.90 28000/28800
and A-law connected at the same rates with the downstream transfer
incomplete at 95 s. These results use the modeled bearer.

### Keep measuring until the preferred CP margin fits

The V.90 §9.3.2.10 partial-DIL stop accepted a 3σ plan even though the
§8.5.2 CP/CPt builder preferred 4σ. Both now use the builder's preferred
margin for early termination. On the 18 ms / 30 dB A-law loop this
extended DIL from 61% to 68% of the sweep (74 to 83 measured Ucodes).
The wider sweep found enough separated points for 30,666 bit/s at 4σ.
B1d went from 15 bit errors to zero, and the answerer went from repeated
LAPM T401 expiry to none during the downstream transfer.

Each row below sent 6528 octets in both directions on CONNECT, with LAPM
and exact first-payload delivery required. Rates are the initial V.90
downstream/upstream rates. Payload times are simulated seconds from
the first CONNECT to receipt of the last downstream octet.

| Bilateral echo | Previous downstream payload | New downstream payload | New rate (bit/s) | New caller CONNECT |
|---|---:|---:|---:|---:|
| A-law, 18 ms / 30 dB | 40.92 s | 2.06 s | 30666/31200 | 15.70 s |
| A-law, 18 ms / 20 dB | Incomplete at 95 s | 2.40 s | 28000/26400 | 36.58 s, after one retrain |
| A-law, 267 ms / 30 dB | Incomplete at 95 s | 2.38 s | 30666/28800 | 16.80 s |
| µ-law, 18 ms / 30 dB | 6.02 s | 2.08 s | 28000/28800 | 15.70 s |

The clean controls in both laws carried 56000/31200 with 1.08 s downstream
payload delivery before and after the change. The 18 ms / 40 and 50 dB
A-law controls repeated their previous rates and payload times. All of
these measurements use the modeled bearer.

### Confirm J’d when echo shifts the Jd level

On the 18 ms / 20 dB A-law loop, the first attempt's level detector opened
DIL 96 symbols (12 ms) before the decoded §8.4.3 J’d boundary. It recorded
part of Jd as DIL, so the §8.5.2 planner found a constellation only when it
ignored noise. The analogue receiver then timed out waiting for B1d.

When an eight-symbol off-level run begins near the trained Jd magnitude,
the receiver now waits up to one §8.4.2 frame plus J’d. A CRC-valid Jd
frame clears the run. Decoded J’d starts DIL at the next symbol and releases S̄
per §9.3.2.8. If the sign decoder loses framing, the level fallback can
still use the held samples for §9.3.2.9. A distinct level change retains
the short fallback.

The corrected first attempt used 91% of the sweep and built a 4σ CP.
B1d decoded all 48 frames with zero bit errors. The A-law caller connected
in V.90 at 16.88 s, down from 36.58 s with one retrain. It carried
28000/28800 bit/s downstream/upstream, with all 6528 octets exact each way.
The downstream payload finished 2.24 s after the first CONNECT. The other
modeled echo controls repeated their rates and delivery times, including
the 18 ms / 40 dB A-law case that still needed a retrain. Clean controls
in both laws reached 56000/31200 bit/s.

### Finish the DIL sweep when a partial plan leaves rate headroom

The 18 ms / 40 dB A-law loop still retrained. On the first attempt the
answerer sent Ed and B1d while the analogue side stayed in MP/Ed. Its 4σ
plan came from 53% of the DIL sweep and offered 33333 bit/s. Extending it to 100%
gave the §8.5.2 planner enough widely spaced points for 50666 bit/s. The
new constellation also connected on the first attempt when loaded into
the original short-sweep run. With the short-sweep constellation loaded
into the full-sweep run, the call connected on the first attempt at
33333 bit/s but needed 8.76 s for the downstream payload. Both the training
timing and the constellation changed in the full-sweep run.

For §9.3.2.10, a partial sweep now ends early only if the measured points
can support the Table 2 rate ceiling at the preferred margin before
applying the digital transmit-power cap. The full-sweep and timeout exits
still apply. The 40 dB call connected on its first attempt at 15.78 s,
down from 35.96 s. All 48 B1d frames decoded without bit errors. Both
directions delivered all 6528 octets exactly, and the downstream transfer
completed 3.10 s after the first CONNECT. A separate 65536-octet transfer
in each direction was also byte-exact. Its downstream delivery time fell
from 31.66 s to 23.62 s after CONNECT.

With the new policy the 18 ms / 30 dB downstream rates increased from
30666 to 40000 bit/s in A-law and from 28000 to 36000 bit/s in µ-law. At
18 ms / 20 dB A-law still connected on its first attempt at 28000 bit/s,
this time at 15.78 s. The 267 ms / 30 dB A-law row went from 30666 to
40000 bit/s downstream and took 19.14 s to connect, up from 16.80 s.
Its downstream payload took 2.62 s after CONNECT, up from 2.38 s. Both
clean controls still stopped at 53% and carried 56000/31200 bit/s.
These measurements use the modeled bearer.

### Fall back when a full DIL yields no legal constellation

On the 18 ms / 10 dB A-law hybrid loop, the receiver completed DIL but
could not build a legal §8.5.2 CP/CPt pair even at the bottom of the margin
ladder. With the default policy, that result now selects V.34 in the next
§9.5.2.1 retrain's INFO1a (§9.2.2.1.9, Table 11). An explicit retry count
still controls the choice. Calls that find a CP/CPt pair can continue
trying V.90 under the regular retry policy.

V.34 connected at 34.38 s, down from 61.76 s, at 7200/28800 bit/s
downstream/upstream. Both modems completed the V.42 Annex A MNP procedure
before reporting CONNECT and delivered all 6528 octets byte-exact in each
direction. With an explicit retry count of two, the same loop repeated its
61.76 s V.34 LAPM result. The tested 18 ms / 10 dB µ-law loop builds a
0.5σ CP and still takes two V.90 Phase 4 failures before choosing V.34.

The same build stays in V.90 at 20 dB in µ-law. On the 18 ms loop it
connected on the first attempt at 15.76 s at 28000/28800 bit/s. On the
267 ms loop it connected on the first attempt at 17.58 s at 28000/31200
bit/s. Both calls used LAPM and delivered 6528 octets exactly each way.
The 267 ms / 20 dB A-law loop reached V.90 at 37.26 s after a retrain.
At 267 ms / 10 dB in A-law the receiver still found a 1σ plan on both
attempts. After the regular V.34 fallback, the answerer reported CONNECT
at 50.08 s in V.14 and the caller reported CONNECT at 82.70 s over LAPM.
The downstream payload did not arrive intact within 135 s, with either
the default policy or an explicit retry count of two. These are modeled
loopback measurements.

### Keep the answerer offline while V.34 recovers after V.90

The 267 ms / 10 dB A-law loop entered V.34 data mode at 49.34 s on the
answerer. V.42 detection expired at 50.08 s and the answerer reported
CONNECT in V.14. Its V.34 receiver declared sustained loss about two
seconds into data mode. On the next attempt it reached the same loss
verdict while waiting for the recovery dwell to expire. Increasing T400
to 6 s postponed the early CONNECT to 67.60 s on that attempt and still
lost the downstream payload.

After detection starts in V.90 and resumes on a Table 11 V.34 link, the
default answerer T400 receives the V.34 loss detector's observation
window in addition to its normal bit budget (V.42 §§7.2.1.3, 9.1.1).
ODP and valid LAPM or alternative-procedure frames are accepted during
that window. A V.34 loss verdict suppresses buffered V.14 for the
attempt, including while recovery is waiting for the §11.5/§11.6 dwell.
The existing recovery limit still bounds retries. An explicit T400
setting supplies its own budget.

The long loop reported CONNECT at 82.64 s on the caller and 82.70 s on
the answerer, both over LAPM, at 7200/19200 bit/s on their respective
receive paths. On the regression rerun the caller again connected at
82.64 s. The answerer reported CONNECT at 102.66 s after a further V.34
recovery, at 14400 bit/s. Each DTE received all 6528 octets byte-exact as
its first payload in both runs. Downstream took 26.46 s and 27.86 s from
the first CONNECT, respectively.
The 18 ms / 10 dB A-law control still established V.34/MNP at 34.38 s on
the caller and delivered the same payload exactly in each direction.
These are modeled loopback measurements.

### Retry a confirmed startup loss before the normal recovery dwell

On the 267 ms / 10 dB A-law loop, the V.34 answerer declared loss about
2 s into the 24000 bit/s attempt, but the default 20 s recovery dwell
kept it on that channel until 71.4 s. When receive loss has already
blocked the first CONNECT on a V.90 Table 11 fallback, the next bounded
§11.5/§11.6 recovery can now start immediately. The existing attempt cap
still applies. An explicit dwell setting still controls recovery timing,
as does the normal dwell after CONNECT.

The second recovery entered V.34 data at 74.14 s. LAPM reported CONNECT
at 74.94 s on the caller and 75.00 s on the answerer, at 7200 and
19200 bit/s in their respective receive directions. Each DTE received
all 6528 octets byte-exact as its first payload. The downstream transfer
finished at 102.16 s from call start, compared with 109.10 s and 110.50 s
in the previous two runs. Sending the second loss recovery straight to
retrain instead of trying §11.6 connected at 71.66 s, but did not finish
the full exchange until 117.34 s in the tested run.

An answerer-initiated direct retrain from V.34 now also uses V.90 Phase 2
after a Table 11 choice (§9.2.1.1.8). On the clean forced-V.34 control,
the digital side initiated the retrain, the analogue side responded in
V.90 Phase 2, and both resumed their existing data link at 31200 bit/s.
These are modeled loopback measurements.

### Retry sooner when initial TRN2d confirms a weak constellation

On the bilateral 267 ms / 10 dB A-law loop, a full DIL sweep built a
1σ constellation on both initial tries. Of the first 9,153 demapped
training bits, 3,306 (36.1%) were wrong on the first try and 3,108
(34.0%) on the second. The comparable 20 dB A-law run measured 372 of
9,860 wrong (3.8%) on its first try and none on its second.

V.90 §8.6.5 and §9.4.1.2 define the first 2040T of TRN2d as known
scrambled ones. During initial V.90 training on the level-tolerant path,
the caller can use §9.4.2 and §9.5.2.1 to retrain early when a full DIL
yielded at most 1σ of margin, at least half the training frames decoded,
and more than a third of their bits were wrong. The bit-error threshold
is a receiver policy. The existing Phase 4 deadline still applies when
too few frames decode. The normal retry count and Table 11 selection
still govern the choice of modulation.

The first two retrains on the 267 ms / 10 dB A-law loop moved from
24.48 and 42.16 s to 15.48 and 23.90 s. V.34 LAPM reported CONNECT at
60.52 s on the caller and 60.46 s on the answerer, at 7200 and
28800 bit/s respectively. With each DTE writing at its own CONNECT,
both directions delivered all 6528 octets byte-exact as their first
payload. The full exchange finished at 71.60 s, compared with 102.16 s
on the previous recovery path.

| Bilateral 10 dB A-law return | First CONNECT before → after | Both payloads complete before → after |
|---|---:|---:|
| 266 ms | 88.12 → 49.78 s | 101.62 → 57.70 s |
| 267 ms | 74.94 → 60.46 s | 102.16 → 71.60 s |
| 268 ms | 73.36 → 64.66 s | 83.62 → 74.92 s |
| 269 ms | 87.84 → 44.36 s | 95.82 → 52.28 s |

All four modeled returns delivered exact payloads over V.34 LAPM.
At 267 ms / 20 dB, A-law and µ-law still connected over V.90 LAPM
at 37.26 and 17.58 s respectively, with both payloads exact. At
267 ms / 10 dB, the µ-law errors stayed below the early-retrain
threshold and the call still connected over V.34 LAPM at 88.08 s.
A 267 ms / 9.9 dB A-law control exercised the V.42 receive-loss gate.
The answerer withheld V.14 during carrier loss, and both ends delivered
the 6528-octet first payloads exactly after connecting over MNP at
61.94 s on the caller and 61.98 s on the answerer.

### Align L1/L2 with Tone B on a Table 11 retrain

On the 267 ms / 10 dB µ-law loop, the analogue retrain at 45.48 s
counted a phase step from the previous transmission as its first Tone B
reversal. It consequently read the peer's first genuine reversal as the
second and armed L1/L2 at 49.16 s. The digital modem's probe began around
50.00 s, after the analogue measurement window had closed. INFO1d
decoded with a valid CRC, but the local probe gave no legal duplex
symbol-rate pair, so the caller sent Table 10 and repeated V.90 Phase 3/4.

A retrain requesting Table 11 now accepts each Tone B reversal only
after the corresponding local Tone A reversal (V.90 §9.5.2.1 and
§9.2.2.1.3–7). While the retrain omits INFO0, a bad INFO0 CRC no longer
interrupts Tone A. An actual INFO0 exchange still uses the recovery
procedure in §9.2.2.2.1.

| Bilateral 267 ms / 10 dB return | First CONNECT before → after | Both payloads complete before → after |
|---|---:|---:|
| µ-law | 88.08 → 67.34 s | 103.40 → 78.68 s |
| A-law | 60.46 → 44.22 s | 71.60 → 54.26 s |

Both runs selected V.34 on the requested retrain after two Phase 4
failures and established V.42 Annex A MNP. Each DTE sent at CONNECT
and received all 6528 octets byte-exact as its first payload. The
267 ms / 20 dB A-law and µ-law V.90 controls still connected at
37.26 and 17.58 s, respectively, with exact payloads. The 9.9 dB A-law
control still withheld V.14 after V.34 receive loss. These are modeled
loopback measurements.

### Reject badly corrupted B1d before opening the data path

At 269 ms / 10 dB with µ-law in both directions, the analogue receiver
previously counted 48 demapped B1d frames and declared the carrier up even
though 329 of the 1008 known bits were wrong (32.6%). The caller opened
buffered V.14 at 38.80 s after V.42 and MNP detection failed. Its first
6528-octet payload never reached the answerer intact.

V.90 §8.6.1 defines B1d as scrambled binary ones, and §9.4.2.6 opens
the receive path after B1d. At initial training the receiver now rejects
B1d when more than a quarter of those demapped bits disagree. It uses
the §9.4.2 / §9.5.2.1 retrain path and keeps the DTE offline. The
threshold is local receiver policy. Rate renegotiation and the V.92
control receiver retain their existing validation.

In the modeled 269 ms case, the next V.90 retrain selected Table 11.
V.34 LAPM reported CONNECT at 45.18 s on the caller and 45.22 s on the
answerer, after which both DTEs received 6528 octets byte-exact as their
first payload. The full exchange finished at 56.62 s.

### Nearby 10 dB bilateral echo delays

The sweep uses 263–271.5 ms in 0.5 ms steps in A-law and µ-law,
plus single-sample offsets around 267 and 269 ms. Each DTE starts
writing 6528 random octets at its own CONNECT, and the receiver must
deliver that exact string first. The test also flags any buffered V.14
fallback. An ordinary case allows 145 s of simulated call time and a
6 s hold before checking the final byte stream.

The baseline passed 53 of 60 cases. With the fixes, all 60 delivered
both first payloads byte-exact over V.34 LAPM or MNP. No case used
buffered V.14, and the largest gap between the two DTE CONNECT results
was 0.36 s. The slowest full exchange completed at 132.20 s.

The sweep exposed three distinct ways for the caller and answerer to
lose agreement about whether the bearer was ready.

- At 266.75 ms in A-law, the digital answerer reported V.14 CONNECT at
  42.86 s while the analogue receiver was already losing its channel.
  The same failure appeared at three other law/delay combinations.
  On Table 11, the answerer now includes the short V.34 §11.6.2.1
  recovery interval in its default V.42 §7.2.1.3 detection budget, in
  addition to the local receive-loss observation. It uses this budget
  even when detection first starts after Table 11. An explicit T400
  supplies its own budget under V.42 §9.1.1.
- At 267.5 ms in A-law, the caller reported MNP CONNECT at 86.68 s
  and the answerer at 99.26 s. Neither first payload arrived intact.
  For a Table 11 MNP originator with \(k > 1\), a CRC-valid data-phase
  LA or LT now confirms that its establishment LA reached the responder.
  Annex A §§A.7.1.2–3 establishes the link with LR/LA, and
  §§A.7.3.3.2 and A.7.5.4 provide an idle LA on T404. Retrains during
  an unfinished MNP establishment restart detection at the recovered
  bearer.
- At 268.5 ms in A-law, the caller entered the negotiated V.34 Phase 3
  at 64.96 s and timed out to V.22bis at 66.66 s while the answerer was
  still in V.34. The first Table 11 choice now arms a fresh V.34
  training window on both sides (V.90 §§9.2.1.1.8 and 9.2.2.1.9).

The digital answerer uses the V.90 Phase 2 retrain after confirmed
receive loss before CONNECT. After two receive-rate back-offs it can
omit the 3200-baud INFO1d row and retry at 3000 baud where permitted
(V.90 §8.2.3.2/Table 9, V.34 §10.1.2.3.4 and V.250 §6.4.1).
This also works after CONNECT, where V.34 §11.5 keeps the
error-control link and its queued payload. When the analogue modem
restarts LAPM after a retrain, an RR poll after UA confirms its peer
is still in data before reporting CONNECT (V.42 §§8.2.3.1 and
8.3.2.1). An optional V.34 §11.6 receive-rate increase waits for
CONNECT and the first received error-controlled data frame.

| 10 dB bilateral return | Baseline | First CONNECT after | Both first payloads complete after |
|---|---|---:|---:|
| A-law, 266.75 ms | Answerer V.14 at 42.86 s, payloads lost | 65.88 s | 73.84 s |
| A-law, 267.375 ms | LAPM CONNECT at 85.22 s, payloads incomplete | 86.62 s | 97.04 s |
| A-law, 267.5 ms | MNP caller at 86.68 s, answerer at 99.26 s, payloads lost | 93.96 s | 132.20 s |
| A-law, 268.5 ms | Caller timed out from V.34 to V.22bis | 83.02 s | 93.70 s |
| A-law, 269.375 ms | Answerer V.14 at 74.12 s, payloads lost | 68.18 s | 81.52 s |
| µ-law, 269.5 ms | Answerer V.14 at 57.28 s, payloads lost | 78.50 s | 88.94 s |
| A-law, 271.5 ms | Answerer V.14 at 56.72 s, payloads lost | 78.28 s | 88.74 s |

At 266.875 ms in A-law, LAPM retained both first payloads across the
3000-baud retrain after CONNECT. The exchange finished at 80.90 s. At
266.75 ms in µ-law the two DTEs reported CONNECT 40 ms apart and
finished both payloads at 101.72 s. An intermediate build had opened
an optional rate increase 11.16 s before the caller reported CONNECT
on that same loop.

The separate 9.9 dB / 267 ms A-law control still suppressed V.14 on
receive loss. The two LAPM CONNECT results were 40 ms apart. Its
exact transfer finished in 112.48 s, up from 70.84 s before these
changes. The 20 dB controls still reached V.90 at 37.26 s in A-law
and 17.58 s in µ-law, with exact payloads. All measurements are modeled
loopback results.
