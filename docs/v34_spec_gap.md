# V.34 duplex specification gap audit

## Scope

This audit covers full-duplex V.34 on the GSTN.  The normative reference is
ITU-T V.34 (10/96), `ITU Docs/T-REC-V.34-199610-S!!PDF-E-1.pdf`.
Half-duplex operation in clause 12 is out of scope until the duplex path is
hardware-qualified.

The V.90 digital and analogue roles already exercise much of the same V.34
implementation.  Work here should therefore make the existing V.34 machinery
consume negotiated parameters; it must not create a parallel datapump.

## Parameter authority

V.34 selects parameters independently in the answer-to-call and call-to-answer
directions.  The authoritative inputs, in order, are:

1. the local capability ceiling and the peer's INFO0 capabilities;
2. the receiver's L1/L2 measurements;
3. INFO1c's six probing-result rows and INFO1a's final symbol-rate selection;
4. the mutually valid MP/MP-prime fields used for data mode.

Environment settings may reduce the local capability offered for a diagnostic
run.  They must not replace a valid selection received in INFO1 or MP.

The following may be static because the Recommendation defines them: symbol
rate/carrier ratios, pulse-shaping and pre-emphasis tables, scrambler taps,
PP/J/J-prime patterns, CRCs, and normative T-counts.  Symbol rate, carrier,
pre-emphasis, power reduction, data rate, shaping, trellis choice, nonlinear
encoding and precoder coefficients are session state.

## Clause matrix

| V.34 clause | Required duplex behaviour | Existing implementation | Gap / acceptance evidence |
|---|---|---|---|
| 5.1-5.4 | Six symbol rates, legal carriers and selected pre-emphasis | TX/RX tables exist for 2400, 2743, 2800, 3000, 3200 and 3429 | Exercise every rate and carrier selected through INFO1.  At 3429 both carriers are 1959 Hz; this requires echo cancellation and is not an unsupported rate. |
| 6.1-6.2 | Synchronous datapump plus asynchronous V.14 adaptation | Common data stack is connected | Require byte-exact duplex V.14 at multiple line/DTE ratios. |
| 7-9 | Directional scrambler, framing, shell mapping, differential/nonlinear/trellis encoding and precoding | Received MP encoder fields configure TX while the locally sent MP configures RX; MP1 coefficients reach the TX precoder and MP0 preserves them. `v34_data_test` passes exact Q9.7 payload at every legal 2400-baud rate for 16/32/64-state trellis. B1 resets scrambler/trellis/V0 state per §10.1.3.1 and now calibrates phase, gain and conjugation from its known waveform before reset-state replay. §10.1.3 modulation-factor compensation measures a reset-state superframe and keeps DATA at PP/TRN power instead of clipping higher-rate constellations. | Extend the exact and waveform matrices to every baud and shaping/nonlinear/precoder combination. |
| 10.1.2.1-10.1.2.3 | Tone A/B and INFO0/INFO1 framing | Live V.90 work substantially hardened the shared Phase-2 state machine | Run plain-V.34 caller and answerer recovery cases, not only V.90 role inversions. |
| 10.1.2.3.4 | INFO1c reports measured per-rate carrier, pre-emphasis and projected rate | L1/L2 measurements and a per-rate evaluator exist | Plain V.34 previously emitted configured rates with pre-emphasis 6.  INFO1c must be built from the measurement for every enabled row and report -512 when frequency offset is unavailable. |
| 10.1.2.3.5 | INFO1a selects both directional rates and the call-to-answer carrier/pre-emphasis/rate | Parser and serializer exist | Selection must combine INFO1c, local L1/L2 results and both INFO0 asymmetry limits.  Configure TX and RX independently from the result. |
| 10.1.3.1-10.1.3.9 | B1, E, J/J-prime, optional MD, PP, S, TRN and MP | Shared generators and receivers exist; `v34_duplex_test` provides a waveform-only two-instance bearer. E is the normative single 20-bit sequence, E detection is gated by a complete MP-prime, Phase-4 CMA is limited to the first 512T of TRN and frozen for MP, and B1 is received as the complete known data frame before payload is unclamped. | At 2400/9600, PCMU and PCMA both complete startup, synchronize payload and recover over 16,000 bits per direction without error. The former PCMA stall was a false §10.1.3.7 S event on A-law digital silence; S publication now requires non-trivial equalized-symbol energy. Both laws run in `make test`. |
| 11.2 | Probing/ranging and recovery | Main flow exists, with stage/event tracing | Test both roles, INFO retries, reversal deadlines and measured RTD. |
| 11.3 | Equalizer and echo-canceller training | Phase-3 TX/RX exists | Replace the narrowband-notch policy with negotiated-carrier retuning and an echo-canceller path where carriers cannot be separated. |
| 11.4 | Final training and mutually valid MP selection | MP/MP-prime handshake and heuristic receiver exist. Directional maxima now come from INFO1, the local mask intersects both selected baud mappings, final rates intersect both MP masks/maxima, and bit 50 forces the lower symmetric rate unless enabled bilaterally. MP-prime changes only the acknowledge bit rather than rewriting the offer. | `v34_mp_test` covers asymmetric/symmetric maxima, sparse/disjoint masks and all 1..14 maxima. Matrix-test waveform transport for 4/16-point TRN/MP, MP Type 0/1, E and complete B1. |
| 11.5 | Local and peer-initiated retrain | Plain V.34 Tone A/B recovery is exercised from both roles with the existing error-control link resumed | See [retrain and resynchronisation](retrain_and_resync.md) for peer-specific results. |
| 11.6 | Rate renegotiation | Plain V.34 S/S-bar/TRN/MP/E exchange retains the symbol clock and receiver front end; covered in the duplex and engine suites | See [retrain and resynchronisation](retrain_and_resync.md) for live results and limits. |
| 11.7 | Cleardown | Local `ATH` in stable duplex data sends S, S-bar, then zero-rate MP; both ends release after MP-prime, with a local timeout if unanswered | Engine-pair payload, exchange, and DTE results verified with a µ-law caller and a delayed A-law answerer initiating. Foreign-peer release remains unqualified. |

## V.34 cleardown from the DTE

Before the engine was wired to §11.7, `ATH` after byte-exact duplex
payload went straight to bearer release; the peer reported `NO CARRIER`
without either modem completing the MP exchange. The initiator now
retains the trained receiver and transmits zero-rate MP directly after
S-bar (§11.7.1.1). The peer initially handles S as a §11.6 request, since
it cannot distinguish cleardown until it receives MP with both rates
zero. The two engines complete after sending and receiving MP-prime
(§11.7.1.4 and §11.7.2.3). The remote DTE reports `NO CARRIER`; the local
DTE gets `OK` from `ATH` without an unsolicited `NO CARRIER`.

The responder previously completed on a CRC-valid MP-prime requesting
2400 bit/s in both directions after an ordinary MP had requested zero.
The regression sends exactly that sequence. The responder now requires
both zero rates in the acknowledged frame itself (§11.7.2.3), and neither
end uses E as a substitute during cleardown. The zero-rate frames also
skip Table 20 rate-mask indexing, which starts at rate code 1.

If the peer stays in data mode without answering, the engine uses the
§11.6 exchange budget as a local guard, releasing instead of retraining.
A second hangup request is still immediate. These are loopback results;
responder timing and bearer release have not been qualified against a
foreign modem.

## Phase 2 recovery and validation fixes (2026-12-04)

- **Lost INFO1c.** In a waveform-only duplex V.34 control, INFO1a was
  received at 2.02 s. With the first INFO1c muted for its transmit
  interval, the answerer sent INFOMARKSa for 16.58 s and the caller was
  still waiting at 20 s after sending one INFO1c. The plain caller now
  detects INFOMARKSa while framing INFO1a and resends after the
  §11.2.2.1.6 deadline. The same muted-frame test now receives INFO1a
  after one resend.
- **INFO1a consistency.** The plain caller accepted 3200 toward the
  caller and 2400 toward the answerer with both INFO0 asymmetry maxima
  set to zero. The parser now enforces both Table 16 asymmetry limits
  before retuning. Tone-initiated retrains retain the advertised limit
  when they omit INFO0.
- **Directional 3429 permission.** The earlier consistency check
  rejected a legal INFO1a selecting 3200 answer-to-call and 3429
  call-to-answer when the answerer declared 3429 support but cleared
  its transmit permission. Table 14 note 1 applies bit 19 to the
  transmitter that sent INFO0. The original parser failed this
  regression before retuning. It now accepts the pair with both
  asymmetry limits set to one, and still rejects 3429 upstream when
  the answerer leaves its support bit clear. The reverse answerer
  case chooses 3429 answer-to-call and 3200 call-to-answer when the
  caller clears bit 19 and offers only the 3429 INFO1c receive row.
  The focused INFO1 tests and 199 filtered duplex, engine and shared
  K56flex regression cases passed.
- **Invalid INFO1c rows.** With only a 3200 row available, the answerer
  selected it with pre-emphasis 15 in one check and projected-rate
  code 15 in another. The selector now skips rows outside the Table 15
  ranges and selects the same row once both fields are valid.
- **Probe frequency offset.** A synthetic 1052 Hz pilot in the 1050 Hz
  probe bin measured −2.003 Hz across three accepted blocks. Rejecting
  the middle block changed the reported offset to −4.006 Hz. The
  estimator now uses the received-minus-transmitted sign
  (§10.1.2.3.4–5) and forms phase differences only between adjacent
  accepted blocks. The regression measures +2 Hz to within 0.05 Hz
  with an interference block between two valid pairs.

The filtered fast tier passed 146 V.34 and shared modem tests. The
isolated wired caller to 7930 also connected at 3200 baud and
31200 bit/s both ways after 19.37 s, with 10/10 exact LCP echoes,
zero PPP FCS errors and zero RTP packet loss. The capture is under
`/tmp/eicon-393c9d10.EE9IXb/phase2-recovery-live` on CT 117. The
cause of the Diva's 2400 selection on the wired 2743-only and
3000-only calls remains open.

## Ordered implementation and qualification

1. Make INFO1c and INFO1a measurement-driven and preserve the selected
   parameters independently for TX and RX.
2. Make Phase 3/4 and the media echo-control policy consume that negotiated
   state rather than the startup profile.
3. ~~Audit MP parameter authority and rate selection through B1/data mode.~~
   Directional encoder settings and bilateral rate/mask negotiation are now
   explicit and unit-tested.  Waveform qualification of the advertised
   options remains part of the harness matrix below.
4. **In progress:** `v34_duplex_test` connects independent caller/answerer
   instances through only a selectable PCMU/PCMA round trip and verifies PRBS
   payload in both directions after training and now runs in the green default
   suite for both laws. At 2400/9600 PCMU and PCMA both complete INFO1,
   S/S-bar, PP, TRN, J, MP/MP-prime, E and B1 from waveform evidence. The known B1 frame now
   calibrates arbitrary phase, gain and conjugation before reset-state replay;
   both receivers then synchronize and recover over 16,000 payload bits with
   zero errors. Enforcing the configured 9600-bit/s INFO1/MP ceiling removed
   accidental 21600-bit/s negotiation, while §10.1.3 modulation-factor
   compensation removed high-rate clipping. Phase-4 CMA is bounded to the
   first 512T and frozen during framed signalling as required by §11.4. The
   PCMA blocker was a false S event: A-law silence decodes to ±8, and the
   near-zero equalizer output looked like sustained rotation. Requiring real
   symbol energy before the §10.1.3.7 event makes both laws follow the same
   path. The harness previously exposed and fixed four
   sequencing defects: the caller no longer abandons the control channel
   before INFO1a; J detection is published to the caller transmitter; the
   answerer becomes silent and conditions on caller PP/TRN/J after S/S-bar;
   and 11.4.1.1 now sends caller J-prime followed by at least 512T of TRN,
   rather than sending MP immediately.
5. **In progress:** run `{2400,2743,2800,3000,3200,3429}` with legal
   carrier, rate and asymmetric-rate combinations; assert external sample
   accounting. `make v34-matrix-test` checks both laws at 9600 bit/s
   and at each Table 8 maximum. It checks both endpoints' actual
   symbol rates, checks the MP maxima, and returns a failing status
   after running all 24 rows. Agere and ESS firmware callers delivered
   exact payload at all six requested symbol rates over simulated u-law.
   The exact-rate clock-offset sweep passes at ±20 ppm in both laws
   (see `v34_data_mode_rates.md`, "Clock offset at the Table 8 maxima").
   A separate high-carrier INFO1c sweep passed all six Table 8 maxima
   in both laws, with at least one million exact bits per direction.

   When this matrix was first run, every rate except 2400 timed out at
   60 s with nothing trained.  At 9600 bit/s it now trains 11 of the 12
   rows and recovers payload without error on 10 of them; those ten are
   asserted by `make test`.  Then 3429 u-law did not train and 3000
   u-law took 136 payload errors.  Re-run 2026-11-18: all twelve rows
   train with 0 errors, and both u-law rows stay clean on 100k bits each
   way at delays 0/1/5/7/13/23/79, so later Phase 3/4 and data-mode fixes
   closed both (no single commit isolated).  The two rows joined
   `tests/fast.list`.

   Four defects, each of which had to fall before the next was visible.

   a. **The answerer's 11.3.1.2.6 J-wait bound was 1000 ms**, which no
      conformant call modem can finish Phase 3 inside (S, S-bar, PP, 2048T
      of TRN and J exceed it at every symbol rate).  The interop escape
      therefore fired on the normal path, and the answerer ran ahead into
      Phase 4 while the caller was still in TRN.  2400 passed only because
      the timing happened to land the other way round.  Now 4000 ms
      (`V34_J_WAIT_MAX_MS`).

   b. **The receiver ran 2800 baud 1.56% off the symbol rate.**  The T/2
      accumulator advance is samples-per-symbol in units of 1/192 of a
      sample, and 2800 is the one rate whose value (192*20/7 = 548.57) is
      not a whole number of coefficient sets; the table wrote 189 in place
      of 192 for that row alone to force an integer.  The remainder is now
      carried, so the long-run rate is exact.  The five exact rates are
      bit-identical to before.

   c. **Phase 4 CMA never stopped.**  11.4 begins from the tap solution
      11.3 already trained, but scaled for Phase 3, not Phase 4.  Blind
      CMA corrects the level and then keeps reshaping the solution; the
      existing 512T bound is keyed on `phase4_trn_after_j`, which only
      advances once J' has been seen, so it could not stop it.  CMA now
      stands down once the level estimate settles.

   d. **Nothing ever chose which of the two T/2 outputs per symbol was
      the eye centre.**  The band-edge detector recovers the symbol rate
      and pulls the sampling phase within a T/2 interval, but cannot
      resolve that ambiguity; it was settled by how many T/2 intervals had
      been generated since the receiver started, and a single +/-1
      correction from the timing loop can insert or delete one and flip it
      for the rest of the call.  Sweeping a deliberate offset across a
      whole symbol, on a bit-exact linear bearer, normalised distance to
      the nearest 4-point symbol through Phase 4:

          2400 baud   offset 0: 0.384   one T/2 away: 0.590
          3200 baud   offset 0: 0.595   one T/2 away: 0.293

      At 2400 zero offset is the eye; at 3200 zero offset is the *worst
      point of the entire sweep*.  The receiver had been sampling 3200
      baud Phase 4 at the eye crossing for the whole call, and which way a
      given call landed was a coin flip on sample counts.  That is why the
      failures looked like thin margin, and why every change tried before
      this reshuffled which rows passed rather than growing the set: each
      one moved the counts.

      All the training signals V.34 uses here -- S, S-bar, PP, TRN and MP
      -- are constant modulus, so the eye centre is where the equalized
      output is largest.  Both phases are now evaluated during primary
      training over 256 symbols and the larger is taken, with a 1.05
      margin, a minimum magnitude so the decision is never taken on the
      11.3.1.2.4 silence, and a flip cap so it cannot oscillate.
      Parameters were chosen over 24 rows (both laws at 4800 and 9600) so
      as not to fit the twelve that `make test` asserts.

   **Two metrics here are traps, and both were believed for a while.**
   4th-power coherence over the Phase 4 TRN symbol dump reads 0.39-0.47
   whether the call completes with zero errors or never trains.  The
   MP-stage decision error on the `[EQ]` line has its target angle
   integrated from the *received* dibit, so it measures constellation
   tightness, not decode correctness -- 3429 reads 0.048 and 2800 reads
   0.042 while neither trains.  Two things are trustworthy: ground truth
   against the transmitter's own symbols
   (`V34_P4TRN_TX_DUMP`/`V34_P4TRN_RX_DUMP` with
   `tools/v34_trn_ground_truth.py`), and sweeping the sampling instant and
   looking for the minimum, which is what finally found (d).

   Other diagnostics, all opt-in and all caching their getenv:
   `V34_P3TRN_SYM_DUMP` / `V34_P4TRN_SYM_DUMP` (equalized symbol, line
   power, equalizer tap energy and main tap, sampling phase),
   `V34_MP_TX_BITS` (the transmitted MP0 frame, to diff against a decode),
   `V34_TRACE` for the `[EQ]`/`[CMA]`/`[V34 RX]` traces,
   `V34_DUPLEX_LOG` for per-role flow logs, `V34_DUPLEX_TXRMS` for
   transmit level over time, and `V34_DUPLEX_LINEAR` to bypass G.711 and
   so attribute a defect to the bearer or exonerate it.

6. Retrain, rate renegotiation and cleardown have duplex or engine tests;
   extend foreign-peer coverage, especially for §11.7.
7. Require a foreign-modem LAPM frame with valid FCS before calling a profile
   hardware-qualified.

Passing an in-process harness is necessary but not hardware interoperability.
All protocol changes must cite the applicable V.34 section in code comments.
