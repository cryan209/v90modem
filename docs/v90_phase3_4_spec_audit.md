# V.90 Phase 3/4: what the Recommendation says each side sends and listens for, against what the code assumes

Started 2026-10-06 after the Intel V92 modem (ext 8411) showed that most of the
recent walls were not DSP faults but **a signal we were not listening for in the
form the peer sends it**. Text is V.90 (09/98) clause 9; `ITU Docs/` has the PDF.
The method for each row is the same: quote what the clause obliges the *other*
end to put on the wire, find the code that is supposed to notice it, and say
what that code actually requires. "Evidence" is a recording or a measurement,
never a reading of our own logs (see the trap in row 3).

## Rows

| # | Clause | What the peer transmits | What we assumed | Status |
|---|---|---|---|---|
| 1 | 9.3.2.7 / 9.3.1.5 | After Jd the analogue modem sends **S, held until it detects J'd** (the first one is ~0.3 s long against a 128T = 37 ms nominal S), then 9.3.2.8's S-bar for 16T | The S watch (`v34_rx_watch_v90_jd_s`) assumed a low/high carrier pair at 3000/3200 and required "this set high, the other low". **3429 baud has ONE carrier**, so the test was unsatisfiable. | Fixed 281d7910. Evidence: `serial-flex-a2` rx tap, lines 245/1959/3674 Hz at 0.72-0.81 |
| 2 | 9.3.1.6 / 9.3.2.10 | During DIL the analogue modem sends **S for 128T then S-bar for 16T** ("S-to-S-bar transition") to say it has enough; NOTE: the digital modem can miss it | The same watch was armed **only while Jd was on air**, and its `phase3_s_present` gate stayed true after Jd's S, so nothing listened for the second S at all. | Fixed dcdaa967 (DIL mode: stays armed, 200 ms holdoff) |
| 3 | 9.3.2.10 | The S above is the only thing that ends DIL | After the S was found, our own `p3_demod` structural check (`rejected_p3_structural`) rejected it, and the modem's **retrain Tone A (a constant dibit, which that check passes)** was accepted as the S/S-bar, so we sent Ri into a modem that had already retrained. Every log line said "S/S-bar received ... entering Phase 4". | Fixed dcdaa967: events the line watch found skip the structural check. **Trap: read what the accepted event IS on the rx tap before believing a stage log.** |
| 4 | 9.3.1.6 / 8.4.1 | DIL is "repeated until either the analogue modem causes it to be terminated or a timeout occurs"; the terminator is the *subsequent* S-to-S-bar transition (the 9.3.2.10 S, within 5000 ms of the 9.3.2.8 S-bar), and DIL ends on a segment boundary | We sent **one cycle** and then Ri, whatever arrived (`ME_V90_DIL_AUTOTERMINATE_CYCLES` defaulted to 1; `=0` was set per peer after the Intel V92, Diva and Win95 findings). Every peer's S comes later than that: see the table below. With `=0` there was no timeout at all, and the DIL-mode line watch needed two 20 ms blocks on a fixed grid, which a 40 ms S fills at 40% of block phases. | Fixed 2026-11-10: repeat until S is the default; 5500 ms timeout (`ME_V90_DIL_TIMEOUT_MS`); the watch slides its window in 2.5 ms steps; an S candidate in the first cycle (after 500 ms) ends DIL at the cycle boundary, as before. Still open: an S in the first cycle does not end DIL at the *segment* boundary, and the first transition is skipped by time, not counted. |
| 5 | Table 10 bits 34:36 | Upstream symbol rate 3000/3200/3429, and it "**shall be consistent with INFO1d**"; INFO0d bit 40 says whether the digital modem can run V.90 at 3429 | We advertise bit 40 = 0 and every INFO1d row for 3429 at zero -- and the modem picked 3429 anyway (INFO1a code 5) on 1 attempt in 3. `v90_selected_upstream_baud_locked()` quietly mapped 5 to 3200, so the SpanDSP receiver ran at 3429 for Phase 3 and our Phase 4 and data receivers at 3200. Measured: the modem's Phase 4 is repeated 1244-bit CPt at 3429 (white at 3200 and 3000), which no receiver of ours decodes. | Fixed f2ef2dea (2026-10-07): `get_strict_v90_info1a_locked()` treats an INFO1a with code 5 as invalid unless the 3429 upstream is offered (`ME_V90_UPSTREAM_3429`, b0ed59d6), so Phase 4 never runs on a baud nothing decodes; the fallback in `v90_selected_upstream_baud_locked()` is defensive only. Not yet re-run against this modem live: it left ext 8411 on 2026-11-14. |
| 6 | 9.3.1.3 | Sd may start up to 500 ms after Ja is *received* | Waited for a CRC-valid descriptor with no bound | Fixed earlier (`ME_V90_JA_HEURISTIC_FALLBACK_MS`), see CLAUDE.md |
| 7 | 9.4.1.1 / 9.4.2.1 | Digital modem sends Ri for >= 192T **and keeps sending it until CPt arrives**; the analogue modem sends CPt repeatedly and waits for Ri-to-Ri-bar | "Phase 4: Ri (192 symbols)" is only the minimum; the stage correctly holds Ri, but nothing times out on *why* no CPt arrived. A modem that sends CPt in a form we cannot decode (row 5) looks identical to one that sent nothing. | Open: log what the rx tap holds (baud/carrier hypothesis, GPA ones fraction **with the dibit histogram**) when Ri has run > 1 s with no CPt. |
| 8 | 9.5.1.2 | Tone A from the analogue modem preceded by 70 +/- 5 ms of silence | We detect it, but a Tone A can also be read as an S by the constellation detectors (constant dibit) | Row 3's guard covers DIL; check Jd, Ri and TRN2d the same way. |
| 9 | 9.4.1 | Nothing: the clause is the digital modem's own deadline, "retrain ... if it does not receive B1 within 15 s plus 5 round-trip delays after receiving INFO1a" | No deadline existed. A stalled Phase 4 waited for the 60 s training timeout, then fell back to V.22bis, which a V.90 analogue modem in Phase 4 cannot follow (the Win95 modems give up at about 55 s anyway) | Fixed 2026-11-09: retrain per 9.5.1.1 at 15 s + 5 round trips (`ME_V90_B1_DEADLINE_MS`). Phase 2 measures no round trip on V.90, so 1000 ms each is assumed (20 s total): the MT5634 fixture's B1 comes 16.5-17.0 s after INFO1a and at 200 ms per round trip it was retrained. Win95 modems: 11.1-11.3 s. |
| 10 | 9.6.1.2.1-.2 | S for 128T, S-bar for 16T, then SCR/CP | Rd went out on S alone; answering also armed 9.6.1.1.1's S wait, which survived the following retrain and fired on Phase 3's S | Fixed 1ed19a26. Circuit 104 is still not clamped between S and Rd (20-80 ms of S reaches V.42; LAPM's FCS rejects it). |
| 11 | 9.7 | -- | As the digital modem we drop the SIP leg on hang-up instead of sending MP with drn=0 through a 9.6 renegotiation (the analogue role and V.92 9.11 do send it) | Open, cosmetic: the peer reports NO CARRIER instead of a cleardown. |
| 12 | 9.3.2.7 | After Jd the analogue modem's S, at whatever level its line gives it | That an S below 0.15 of our own transmit RMS is our own line (`REJECTED as own-line noise`), whatever the detectors said. ESS's real S during our PCM Jd (7676 RMS) arrived at 955-1133, 0.125-0.148, on D-Modem's `NET_LOOP=0.45` line, with lines 0.99/0.01 and echo correlation 0.09-0.11. We stayed in Jd until ESS retrained, twice, and then ESS fell to plain V.34, which it can't run against anyone. That was the whole of D-Modem's failing ESS V.90 row | Fixed 2026-11-24: an S the line watch found, or whose 64 equalised symbols alternated as §10.1.3.7's S, skips the ratio; silence, echo and Tone A gates still apply. ESS V.90 0/1 -> 8/8 over NET_DELAY 0-0.875 ms (45333-50666); D-Modem matrix 9 -> 10 of 18, no row lost |

### Row 4: when each peer's 9.3.2.10 S arrives (2026-11-10)

`v90_engine_replay --sync` over 109 stored live taps of calls we answered or
dialled as the digital modem, DIL repeating. 88 reach DIL. In 80 the analogue
modem's S is found after the first cycle and CPt is accepted 220-600 ms later
(220 ms is our own Ri minimum plus one frame). In six the peer retrained
during DIL (Tone A; the live calls failed there too) and in two it held its
Jd S through all of DIL.

| Peer | Our DIL cycle | S after DIL start | Ri it studied as DIL under the one-cycle cap |
|---|---|---|---|
| CX93001 (N=119) | 1.88 s | 2.18-2.30 s (5 calls) | 0.3-0.4 s |
| Eicon Diva V90A (N=197) | 1.62 s | 3.34-3.36 s (3) | 1.7 s |
| MT5634 / MT9234 (N=192) | 3.72 s | 4.16-4.30 s (5) | 0.4-0.6 s |
| RasFinder (N=192) | 3.72 s | 4.16-4.44 s (22) | 0.4-0.7 s |
| slmodemd / d-modem (N=144) | 4.04 s | 4.34-4.44 s (45) | 0.3-0.4 s |

The peer's window is its own: it does not move with our cycle length (Diva:
3.34 s whether we sent one cycle or two). So under the cap each of these
modems averaged Ri, a constant U_INFO with a +++--- sign pattern, into the
levels of the first segments of the descriptor. The worst case on record is
the Win95 modem whose CPt had an empty constellation (rig/v90ras/README.md).
A replay cannot show what this did to a call, because the recorded peer has
already built its CPt from what the live call sent.

**Live A/B, 2026-11-10 evening, Eicon Diva V90A on controller 8 dialling
v90ras (809636b2), `ME_V90_DIL_AUTOTERMINATE_CYCLES` the only variable, arms
alternated, one call per arm per pair, 45 s hold:**

| Arm | V.90 data | Result on each of the 4 calls |
|---|---|---|
| one cycle (`=1`) | **0/4** | CPt accepted (drn 17, the same as the other arm), TRN2d sent, the Diva sends Tone A 7.9-8.0 s after its CPt and declines V.90 in the next INFO1a; V.34 at 28800 (CONNECT 28800, 31200, 31200, 28800), one call retraining again to 26400 |
| repeat until S (default) | **4/4** | S found on the line in the second cycle (DIL ends at segment 191-193 of 197), CPt drn 17, CP drn 10, DATA 40000 down / 31200 up 11.3-11.4 s after INFO1a, no retrain |

A 300 s call on the same binary and controller then held V.90 at 40000/31200
with PPP up throughout: 292 of 293 pings intact, none corrupt, no retrain or
renegotiation.

So for this peer the cap is the difference between V.90 and no V.90, not a
rate step: the CPt it sends is the same size either way, and it gives up in
Phase 4.

**MT9234ZBA-USB (Agere) dialling v90ras, same evening, same method, 30 s
hold, plus one check call on the default.** No difference between the arms:

| Arm | Calls | Modem's receive rate (ATI11) | Lost after data entry |
|---|---|---|---|
| one cycle (`=1`) | 4 | 46666, 48000, 48000, 46666 | 1 (V.34 4800) |
| repeat until S (default) | 5, one of which never reached DIL | 46666, 48000, 48000, 48000 | 2 (V.34 4800) |

CPt is drn 9 and CP drn 15-16 in both arms. DIL ran 3.72 s under the cap and
4.02 s to the modem's S. The three losses are one failure, and it is not
Phase 3: every call in both arms places upstream B1 blind ("B1 acquisition
failed", then "B1 acquired ... fit=0.0%"), the upstream reads white while the
symbol-offset search runs, and on the lost calls "upstream abrupt
discontinuity" asks for a 9.6 resync about 10 s into data, which the modem
answers with a retrain. Three of nine is too few to say the arm matters, and
the modem dropped off USB before more calls could be made.

**slmodemd (Proxmox rig, CT 100 dialling CT 117, port 5074), 19 calls,
`ME_V90_DIL_AUTOTERMINATE_CYCLES` the only variable, order reversed for the
second ten.** Counting calls that reached DIL:

| slmodemd's bulk delay | Arm | Calls | V.90 data | Peer CONNECT |
|---|---|---|---|---|
| 3016 samples | one cycle | 8 | 8 | 54667 x6, 50667, 52000 |
| 3016 | repeat until S | 5 | 5 | 54667 x5 |
| 3208 | one cycle | 0 | - | - |
| 3208 | repeat until S | 3 | 0 | none |

Two more calls (one per arm) were lost before DIL: slmodemd retrained in Jd
at +15.35 s and the call finished as V.34 21600. One repeat-arm call failed
earlier still.

So on the normal path the two arms are the same for slmodemd (the rate is
its own choice either way), and the repeat arm's three failures are all the
calls where slmodemd measured a round trip 20 ms longer (192 of its 9600 Hz
samples; our INFO1a arrives 100 ms later on those calls, 20 ms more per
Phase 2 exchange). None of those fell in the one-cycle arm, so this batch
cannot separate the two. What says it is the delay and not DIL:

- On those calls slmodemd's "Error Energy" steps from 18 to 116-193 at the
  moment it enters `V90RCV_P3_THIRD_S` and starts transmitting, 0.5 s into
  our **first** DIL cycle, and sits at 82-99 until its study ends. On every
  other call it reads 9-14 there. Both arms transmit the same thing at that
  point.
- Our transmit tap on a failing call is codeword-identical to a passing
  call's from Sd to the end of DIL, apart from two more Jd repetitions, and
  the RTP in both directions has no gap, sequence or timestamp anomaly.
- In the stored slmodemd logs, all recorded under the one-cycle cap, the
  3208 class reached a Phase 4 constellation update on 1 call of 6. The
  common classes do so on 192 of 194 (2632) and 43 of 45 (2680).

That is a separate defect: row 12 below. The CX93001 and RasFinder still
want the DIL A/B.

### Row 12: 9.3.1.3, Sd sent the instant Ja parsed (2026-11-11)

| Clause | What the peer does | What we assumed | Status |
|---|---|---|---|
| 9.3.1.3 / 9.3.1.1 | The analogue modem trains its echo cancellers on its own S, PP and TRN while the digital modem is silent, and has to stop adapting before Sd arrives. slmodemd stops **three bulk delays after it starts Ja** (1.000 s at a bulk delay of 3208 of its 9600 Hz samples, 0.981 at 3140, 0.940 at 3016) | "After receiving Ja, the digital modem may wait for up to 500 ms": we waited 0, and sent Sd as soon as a CRC-valid descriptor parsed, 635 ms after Ja started | Fixed 2026-11-11: Sd leaves no earlier than two round trips (RTDEd, 9.2.1.1.4) plus 60 ms after the start of Ja as received, capped by the clause's 500 ms and by 9.3.2.4's 1500 ms. `ME_V90_SD_RTD_HOLD=0` disables it. |

On the Proxmox rig the round trip is long (our 200 ms jitter buffer; RTDEd
317-339 ms), so Sd reached slmodemd 9 ms after its freeze on most calls and
31 ms **before** it on the calls with one more 20 ms frame in the path. Its
near canceller then adapts on Sd. Frozen tap RMS over the 19 calls of the DIL
A/B: 4.1 (2.0 once) on the 14 that reached V.90 data, 16.8 on the three
3208-class calls and 62.9 on two more that retrained in Jd, one in each DIL
arm. From then on its receive error steps up whenever it transmits. Which
side adds the extra frame was not found and no longer matters.

Controlled, the same evening (slmodemd dialling, DIL repeating):

| Our jitter buffer | Pre-Sd wait | slmodemd bulk delay | Tap RMS | V.90 data |
|---|---|---|---|---|
| 240 ms | none | 3400, 3400, 3592 | 32.3, 32.3, 36.8 | 0/3 |
| 240 ms | 150 ms fixed | 3400 x3 | 6.4 | 3/3, 53333 |
| 200 ms | none (hold off) | 3016 x9, 3208 x1 | 4.1; 16.8 | 9/9; 0/1 |
| 200 ms | hold: 51 ms | 3016 x4 | 4.1 | 4/4, 54667 |
| 240 ms | hold: 131 ms | 3400 x3 | 6.4 | 3/3, 53333 |

A first version timed Ja from the frame that parsed, which is the second
repetition (the first sits on the TRN-to-Ja seam and never parses), so it
read 377 ms for a Ja 635 ms old and held 317 ms. That also worked, 9/9
including one 3208-class and three 3400/3592 calls, but slmodemd chose 53333
instead of 54667 on every call. The capture is now walked back over earlier
repetitions that agree with the parsed frame (643 ms measured).

Where it applies: only on long paths. The MT5634 recording behind the
AudioCodes (RTDEd 243 ms, Ja 353 ms old at the parse) gets 193 ms; v90ras
with its 40 ms buffer (RTDEd about 150 ms) gets none unless the descriptor
parses within 360 ms of Ja starting. **Not yet run against the AudioCodes
path.** On v90ras the Diva (RTDEd 166 ms) connected 3/3 at 40000/31200
with it; one call held Sd 35 ms, two not at all.

The line watch: on the five CX93001 taps the S is on the line every time
(0.98 of a 20 ms window's energy on 229/1829/3429 Hz for 11-12 consecutive
2.5 ms steps), and the block-aligned watch reported 3 of 5. The sliding watch
reports 5 of 5, and across the 86 replays where the peer is not holding S
reports none between the end of the first cycle and the real one.

Replays of taps recorded under the one-cycle cap diverge from the recording
where DIL would have ended, so nothing after that point can be judged in them
(the pre-MP upstream measurement lands on a later part of the recorded
signal, for one). `tests/fast.list` pins the one test that checks Phase 4 on
such a tap to `ME_V90_DIL_AUTOTERMINATE_CYCLES=1`.

### Other findings of the 2026-11-10 pass

* 9.4.1.1 Ri: `v90_ri_startup_symbols()` is 1600T, and T downstream is 1/8000 s
  (5.2), so that is **200 ms**. The comment, e350541e's message and the rig
  notes all called it 500 ms (counted at the upstream's 3200 baud). The value
  is unchanged, since 200 ms is what the 3/3 Diva calls on 8d5f540c ran with.
* 9.3.1.5 and 9.4.1 name a round-trip delay. RTDEd is measured since fcdb8284
  (9.2.1.1.4) but deliberately not fed to either deadline: both run on fixed
  allowances (1500 ms and 5 x 1000 ms) that were set from peers which use more
  than the clause gives them (CX93001's S, the MT5634's B1 at 16.5-17.0 s).
* The analogue role (`v90_analogue_tx.c`, `v90_analogue_phase3.c`) was read
  against 9.3.2 and 9.4.2 clause by clause: 70 ms silence, S 128T / S-bar 16T,
  the 1500 ms and 4500 ms deadlines of 9.3.2.4 and 9.3.2.7, S held until J'd,
  the 5000 ms of 9.3.2.10, "complete the current sequence" in 9.4.2.2-.4 and
  the 15 s + 5 RTD of 9.4.2 are all there. No change. It stops DIL at half a
  cycle (`DIL_DEFAULT_COVERAGE`), which the digital side above now turns into
  Ri at the cycle boundary rather than at its timeout.

## What has NOT been audited

* 9.3.2.4: Ja termination on the Sd-to-Sd-bar transition, and 1500 ms.
* 9.3.2.5 / 9.3.2.6: the 2040T minimum of TRN1d against the equaliser training we
  actually start (we send 20004T by measurement, which the clause allows).
* Jd framing against Table 13 end to end on the **receive** side (we only
  generate it).
* 9.4.1.3-9.4.1.6: MP/MP'/Ed/B1d sequencing against what a foreign analogue
  modem sends -- only the SmartLink and RasFinder peers have ever answered.
* 9.6: rate renegotiation signals (S 128T / S-bar 16T / SCR / CP) -- the same
  S-detection assumptions as rows 1-2 apply, and the 9.6 watch
  (`v34_v90_watch_reneg_s`) has the same low/high structure.
* V.92 clause 9 equivalents (QC, short Phase 2, Table 18) and V.8bis.
* INFO0/INFO1 field-by-field: bits 14, 19 and 40 above were found by accident
  (row 5), so the rest of Tables 9-11 deserve the same read.

## Method notes

* **Demodulate the peer's signal outside the receiver before blaming it, and
  print the dibit histogram beside any ones fraction.** The first attempt at
  row 5 read "92.9% ones, so SCR" off the descrambler convention that
  maximises ones; `tools/v90_phase4_capture_check.py` with the same baud and
  carrier reads 5-10% ones (CPt data) and 1244-bit frames.
* A stage log that says a thing was "accepted" says what our code decided, not
  what arrived (row 3 read as success on four consecutive calls).
* When an expectation names a rate, a carrier or a length, ask whether the
  peer is *obliged* to follow it: row 5's modem violates "shall be consistent
  with INFO1d", so a receiver that follows it silently is as wrong as one that
  ignores it.
