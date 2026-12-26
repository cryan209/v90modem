# V.34 data mode above 12000 bit/s

Status 2026-08-22.  Before this, **nothing above 12000 bit/s decoded at all** --
not against a foreign modem, and not over a bit-exact loopback against our own
transmitter.  14400, 16800, 19200 and 21600 each trained, entered data mode and
then produced white output.  The rate ladder had only ever been exercised at
9600, which is why the matrix work of 2026-08-21 could sweep every symbol rate
and still miss this entirely.

21600 now recovers payload with **zero errors at 2800, 3000, 3200 and 3429
baud**, in both companding laws, and 14400 and 19200 are clean at 2400 baud.
`make test` asserts six 21600 rows beside the ten 9600 ones.

## How to see anything here at all

Every metric available inside the receiver is confounded on a dense
constellation, because they all rest on its own decisions and its own decisions
are what is wrong.  The instrument that broke this open is
`V34_DATA_TX_DUMP`: the transmitter's data-mode symbols, in the same Q9.7 units
and the same order as the receiver's `V34_DATA_FRAME_DUMP`, so the two files
subtract.  Correlate them per window and the window's complex ratio is the
channel's gain and phase; what is left is the honest residual.

Two cheap in-receiver reads came out of it and are worth keeping:

* `Rx - DATA: distance to grid` -- mean squared distance to 9.x's odd-integer
  lattice.  **0.667 is the value for symbols with no relation to the lattice at
  all** (uniform over a cell), so a reading at two thirds means white, not
  noisy.  Its absolute value otherwise means nothing without knowing the
  constellation.
* `Rx - DATA: shell index over k bits` -- 9.6.3.3's r0 bound, which owes nothing
  to the content, so it separates wrong grouping from wrong symbols.

Read together: grid small + shell 0% is a working data mode, grid small + shell
high is correct symbols grouped wrongly, grid large is a fault before the
mapper.

## Defect 1: a residual carrier of 0.7 Hz that data mode never removed

Against ground truth the phase advanced **0.1054 degrees per symbol**, 12748
degrees over one call.  It is there at every rate -- the receiver's own log
reads 1799.3 and 1800.4 Hz where the truth is 1800 -- but at 9600 the
decision-directed loop pulls it out and the measured drift is exactly zero,
while above 12000 the first decisions are already wrong and it never can.  The
loop holds a lock it cannot acquire, and the split falls where the uncoded Q
bits appear: 12000 (q=0) is clean, 14400 (q=1) is not.

10.1.3.1's B1 is a known 96-symbol sequence, so it can supply the *frequency*
and not just the phase.  Correlate its two halves separately; the angle between
them is the advance over half the sequence.  Averaging coherently inside each
half before taking an angle is what makes it work at this length -- the obvious
one-lag autocorrelation over all 96 symbols reads 0.91 degrees per symbol where
the truth is 0.105.  The derotator advances by the result every symbol, and the
data-mode loop integrates the remainder into it as a second-order term.

Both loops steer only on decisions close enough to the lattice to be worth
trusting.  Ungated, the frequency integrator accumulates the noise from wrong
decisions and drives the phase *away*: 0.139 degrees per symbol and a 17434
degree excursion, worse than having no loop at all.

## Defect 2: nothing adapted the equalizer in data mode

CMA stops in Phase 4, and the taps it leaves are wrong by about 5% on the
symbols either side of the main one.  Measured against ground truth, a linear
filter on the *true* symbols removes 79% of the residual power on a linear
bearer, so it is ISI and not noise.  That costs 9600 nothing and is fatal to a
dense constellation: the same taps put 21600's symbols -- RMS ~20 on a grid of
spacing 2 -- a whole decision region from where they belong.

Decision-directed LMS now runs in data mode, with the decision mapped back
through the derotator into the equalizer's own domain.  Without it, 2800, 3000,
3200 and 3429 at 21600 carry 40358, 1075, 589 and 427 errors instead of none.

### The loop must freeze when the receiver stops being healthy

This is the part the loopback could not show.  Live at 3000 baud/9600 against
the SmartLink rig, the LMS made things **worse**: a call sitting at 0.10 from
the lattice took one disturbance about twelve thousand symbols in, went to 0.66
for the rest of the call, and delivered 73 of 300 pattern lines -- where the
same call with `ME_V34_DATA_EQ=0` held 0.10 throughout and delivered all 300.
The loop is a ratchet: after a disturbance the decisions are wrong and it trains
the taps on them, so there is no way back.

A smaller step is the wrong lever and was tried: at 0.02 and 0.05 of the
training step the live behaviour is no better and the loopback regresses (2800
goes from 0 errors to 3062).  What was missing is a health test.  The receiver
takes the baseline distance that settles just after B1 -- the absolute value
means nothing on its own -- and adapts only while it stays near it.  Freezing on
the way down leaves the frozen-tap receiver as the worst case rather than
something worse than it.  Live that is parity: 34 windows at 0.11-0.15 and all
300 lines, with the collapse that remains at the very end of the call happening
with adaptation off too.

## What the rates cost, in SNR

`V34_DUPLEX_NOISE_DB` puts calibrated white noise on the harness bearer, and
`V34_DUPLEX_G711_SNR` reports what the codec itself costs on the actual
waveform (37.3 dB at this transmit level -- so G.711 is not the constraint at
any rate the ladder reaches).

21600 at 3200 baud, injected SNR against bit errors over ~16000 bits:

| injected SNR | errors |
|---|---|
| 40 dB | 0 |
| 34 dB | 27 |
| 30 dB | 59 / 103 |
| 27 dB | 1060 / 947 |

6.75 bits/symbol wants about 34 dB in theory once V.34's coding and shaping
gain are counted, so the receiver is within a few dB of where it should be.

**21600 at 2400 baud is deliberately not asserted.**  It is 9 bits/symbol, an
896-point constellation, the densest configuration V.34 allows, and the bearer's
own noise floor is marginal for it; it reaches about 2% bit errors and the
result is dominated by an acquisition coin flip rather than by steady-state
SNR.  Every other symbol rate reaches 21600 without an error, which is how a
real modem gets there.

## Live: the rig's channel is the binding constraint, and it is measured

Against the d-modem/slmodem rig our receiver measures **16.8 dB** on the wire
(mean symbol power 7.22, distance 0.1517, at 3000 baud/9600 where the call is
healthy and V.42 LAPM carries all 300 pattern lines).  21600 needs about 37 dB.
That gap is not something the receiver can close, and two independent things
agree with the number: the peer's own receiver measures its side and selects
**9600** for its receive direction, and raising the rig's deliberate -12 dB pad
(`HEADROOM=1.0`, now a parameter of `tools/soak/v34_lapm_call.sh`) changes the
measured distance not at all -- 0.11-0.14 either way.  So the rig carries
~9600, live 21600 is out of reach on it, and the receiver work above is
demonstrated on the loopback and on calibrated noise instead.

The open item this leaves is the one the peer already implements: **choose the
rate we ask for from a measured receive SNR** rather than from a configured
start profile.  The distance-to-grid figure above is exactly the measurement
that would drive it.

## Live: 9600 was never the ceiling -- 14400 runs on this rig (2026-08-22)

The section above concluded that the rig carries about 9600 and that live
21600 is out of reach.  The first half of that was wrong, and the reason is
worth recording because it was hiding in plain sight in the call that
measured it.

**Every live plain-V.34 call had `ME_V34_BPS=9600` set.**  The rate this modem
asks for in MP is `min(configured start profile, L1/L2 probe projection)`, and
the profile was the binding term, so 9600 is what we asked for and 9600 is
what the peer sent.  Its own log says so: in `reference-data/artifacts/v34-21600-20260822T-c65`
the peer measured **its** receive direction at `equerr 1593`, chose data rate 6
(14400) for what it would accept from us, and then transmitted 9600 -- our
number, not its own.  The 16.8 dB figure was a correct measurement of a
channel nobody had asked to work harder.

Asking for more, at 3000 baud, three calls kept under `reference-data/artifacts/v34-rate-*`
and driven by the new `tools/soak/v34_rate_call.sh`:

| asked | peer transmitted | distance to grid, our receive | outcome |
|---|---|---|---|
| 14400 | 14400 | 0.32-0.39 for 13 s, then 0.65 | decodes, 245 payload lines |
| 16800 | 16800 | 0.63-0.68 from the first window | white for the whole call |
| 21600 | 21600 | -- | `NO CARRIER`, 3944 symbols |

The line measures **18 dB** at every one of those rates -- it is the
constellation that changes, not the channel -- and 18 dB is enough for 4.8
bits/symbol and not for 5.6.  16800 failing from its *first* window rather
than degrading is what an SNR cliff looks like; it is not a defect, and
16800 is clean on the loopback at the same symbol rate.

So `>9600` on this rig is achievable, and 14400 is where it stops.

### Nothing before data mode can measure this line

Both of the places a rate decision could be taken were checked, and neither
can see the impairment:

* **The Phase-2 L1/L2 probe.**  Extracted from the recording at t=9.02 s of
  the c65 call, its unoccupied bins read 1.7e-24 -- the rig adds *no* noise,
  and the code's `if (noise < 1.0f) noise = 1.0f` floor is all that keeps the
  projection finite.  It reported 37.9 dB for a data mode that then ran at
  17.6.  The impairment is signal-proportional, and a 21-tone probe on a
  150 Hz grid puts its own distortion products back on that grid.
* **The Phase-4 TRN segment**, which is what the peer uses (`V34EQU equerr`
  feeding `V34DATARATE` thresholds one log line before `txmp bits`).
  `v34_phase4_trn_measured_rate_n()` implements the measurement; swept over
  `V34_DUPLEX_NOISE_DB` at 40, 34, 30, 27, 24 and 20 dB it reads 9.8, 8.7,
  8.4, 8.4, 11.4 and 9.8 dB while the same calls' data mode moves from 0.0018
  to 0.0285.  It is measuring this receiver's own Phase-4 convergence, not
  the line.  **Our Phase-4 TRN symbols sit at ~10 dB on a bearer where our
  own data mode reaches 31 dB** -- 20 dB worse, and the same story as Phase 3
  ("TRN mean distance to nearest 4-point 0.620").  Until that is closed, the
  measurement is logged and never applied; `ME_V34_TRN_RATE=1` applies it,
  which on a clean loopback caps 9600 down to 4800, which is the point.

The one instrument that does see it is the data mode itself, so
`Rx - DATA: distance to grid` now reports the receive SNR and the rate the
line will carry alongside the distance, and says plainly when the output is
white.  The rate mapping is `bits = (snr_db + 13)/6`, calibrated so that this
one 18 dB channel accepts 14400 and refuses 16800 -- one channel, not a
derivation.

**Open, and now the whole of it:** closing the loop.  The measurement exists
and the line's answer is known only *after* the rate has been committed, so
V.34 12.2's rate renegotiation (the peer's `renegDownthresh` /
`renegUpthresh`, which it computes on every call) is what turns it into a
rate this modem picks by itself.  Until then the rate is `ME_V34_BPS` and the
default -- the maximum for the symbol rate -- is wrong on any real line.

## Beyond 14400 on this rig: no, and the ceiling is the peer's transmitter

> **Superseded — this section's conclusion is wrong.**  Every bound in it was
> measured with the carrier taken as exact and on calls whose decisions were
> not clean, and both errors push the number down.  The wire is ~38 dB, not
> 19.5, and the ceiling was a filter inside our own engine.  The section is
> kept because its method is sound and its ruled-out causes stay ruled out;
> read the section after it for what is actually true.


14400 is where this rig stops, and the reason is now measured rather than
inferred.  Every number below is receiver-independent.

`tools/v34_channel_bound.py` answers the question that cannot be answered from
inside the receiver: given a recorded tap and the symbols the receiver
decided, it fits the **best possible** fractionally-spaced least-squares
equalizer -- non-causal, as long as you like, solved exactly rather than
adapted -- and reports the residual.  That is an upper bound on every linear
receiver, ours included.

On the 14400 call (`reference-data/artifacts/v34-rate-20260822T081433Z-b3000-14400`):

| measured on | best possible linear receiver |
|---|---|
| what we received, whole path | **19.5 dB** (41 taps 18.7, 81 taps 19.2) |
| our actual receiver, same call | 18.5 dB |
| **slmodem's own 9600 Hz output**, before any resampler, codec or network | **21.5 dB** |

So our receiver is within **1 dB** of the best any linear receiver could do on
that recording, and the whole rig path -- 6:5 polyphase resampler, mu-law,
Asterisk -- costs about 2 dB on top of a source that is already only 21.5 dB.
**The ceiling is the far modem's own transmitter.**  Its pre-interpolation tap
is written unconditionally to `/tmp/dm_from_dsp_9600.raw` in the d-modem
container, which is what makes that row possible; pull it with
`docker exec d-modem cat` and pass `--rate 9600 --raw16`.

The channel is static, not time-varying: the same fit over 1024, 512, 256 and
128-symbol windows gives 20.0, 20.2, 20.7 and 21.7 dB, which is one number
plus each window's overfitting bias.  So there is no time-varying component
for a smarter receiver to chase.

Four candidate causes were tested on the rig and all four are ruled out:

* **level** -- `HEADROOM=1.0` against the default 0.25 (a 12 dB change in the
  peer's transmit level): 18.4 dB against 18.5.
* **timing slips** -- `tools/measure_timing_slips.py` finds one slip in the
  whole call, where the V.90 soak rounds saw 28 in 290 s.
* **band clipping** -- the rig's ZOH loop model and its 4400 Hz lowpass are
  built but *not* in the path; `ACTIVE downstream path: windowed-sinc
  polyphase interpolator` is, at 257 taps.
* **the upstream resampler kernel** -- `DM_UP_TAPS=64` against the default 32
  (both at fc=3700): no improvement, 17.6 dB.  `DM_UP_TAPS` and `DM_UP_FC` are
  now plumbed through `tools/soak/v34_lapm_call.sh` for anyone re-testing.

### Why 16800 cannot fit inside 19.5 dB, arithmetically

The lattice spacing is always 2 in these units, so at a fixed SNR the absolute
distance to the grid scales with the constellation's power.  14400 at 3000
baud runs at mean symbol power 21.7 and distance 0.35.  16800 is 1.74 times
the power, so the same 18.5 dB puts it at 0.61 -- and 0.667 is white.  That is
exactly what the live calls show (0.63-0.68 from the first window).  Getting
16800 to a working 0.35 needs about +2.4 dB, i.e. ~21 dB received, which is
above what the wire delivers and at the far transmitter's own source limit.

### The one route that is not SNR-limited, and it is ours

16800 at **3429 baud** is 4.9 bits/symbol -- the same density as the 14400 that
works -- and would fit inside 19.5 dB with room to spare.  It does not train.
Live at 3429 the peer sets up its modulator and demodulator at 3429/1959,
reaches `XMITMP`, sits there and then `going into retrain in Handshake`: our
Phase 4 never completes the MP exchange, at 16800
(`reference-data/artifacts/v34-rate-20260822T083436Z-b3429-16800`) and at 9600
(`...-b3429-9600`) alike, so there is not even an SNR reading for that symbol
rate.  3429 is the same row that is weakest on the loopback -- 3429/19200 does
not train there either, and 3429 has been the one row outside `make test`'s
asserts since the symbol-rate matrix work.

**Fixing 3429 is the whole of the remaining route past 14400 on this rig**, and
unlike everything else in this section it is a defect at our end.  Note the
peer's `equerr` at 3429 is ~5000 against ~1600 at 3000, so 3429 may well
measure several dB worse once it does train; that is the first thing to
measure if it starts working.


## 21600 live: the ceiling was a notch filter of our own (2026-08-22)

**Live against the SmartLink rig, at 3000 baud, our receive direction now runs
at 21600 bit/s** -- 166760 symbols at 0.037 from the lattice, 34.9 dB -- where
the previous section concluded 14400 was the rig's hard ceiling.  16800 runs at
0.008-0.013 and 34.4-34.8 dB, at 3000 and at 3429 baud alike.  The peer will
not transmit above 21600 whatever we ask for (24000 and 26400 both come back as
`finally txbitrate 21600`), so that is now the far end's limit rather than ours.

### What was wrong, and how it hid

`v34_update_echo_policy()` puts a **30 Hz notch at our own transmit carrier**
into the receive path, to stop our transmitter's carrier leaking into our
receiver.  Whether it does so was decided by the *separation* of the two
carriers: at 3000 baud, TX high (2000 Hz) against RX low (1800 Hz) is 200 Hz
apart, which passed the `>= 150 Hz` test.  But the received signal is 3000 baud
at 12% excess bandwidth around 1800 Hz -- it occupies **120 to 3480 Hz**, and
2000 Hz is 200 Hz from the middle of it.  Carrier separation is the wrong test;
what matters is whether the notch lands inside the band being received, and at
every symbol rate this pairing reaches, it does.

A 30 Hz notch has an impulse response about 266 samples long -- 114 symbols at
3000 baud, against the 63 symbols the receiver's equalizer spans.  It cannot be
equalized out.  Measured, on otherwise identical back-to-back calls:

| 3000 baud / 9600 | distance to grid | receive SNR |
|---|---|---|
| `ME_V34_ECHO=notch` (the old behaviour) | 0.139 | **17.2 dB** |
| no echo filter (the new default) | 0.002 | **34.8 dB** |

**Two things kept this hidden for a long time.**  The notch is applied *after*
the RX G.711 tap, so every recording of a live call shows a clean signal and
every offline analysis of one exonerates the wire.  And `v34_duplex_test` does
not run the engine at all -- it drives `v34_rx()` directly -- so no loopback
row could ever show it.  The gap between 30 dB on the loopback and 17 dB live
was the whole symptom, and it was attributed to the line.

### The instrument that found it

`tools/v34_channel_bound.py` fits the best possible fractionally-spaced
least-squares equalizer to a recorded tap, given the symbols the receiver
decided, and reports the residual on **held-out** data.  That bounds every
linear receiver, so it separates "the wire cannot carry this" from "our
receiver is not getting it".  On three independent clean calls the wire reads
**38-39 dB held out** -- transparent, at G.711's own ceiling -- against a
receiver delivering 17.  A 20 dB gap on a transparent wire is not a channel
problem, and that is what turned the search inward.

Two traps in using it, both of which produced wrong answers first:

* **The carrier must be right to a fraction of a hertz.**  A fixed equalizer
  cannot undo a rotation that moves: 0.18 Hz -- the difference between 1959 and
  3429 baud's exact 1959.18 -- is 19 degrees across a 1024-symbol window, and
  that unremovable ramp caps the fit at about 20 dB however good the line is.
  It reported 20.7 dB for a line that is really 38.  The tool now sweeps the
  offset out and prints what it found.
* **The decided symbols are the truth only where the call is decoding.**  Run
  on a marginal call (14400 at 0.35 from the lattice) the fit is being asked to
  reproduce our own errors, and it reads 19.5 dB on the same wire that a clean
  9600 call reads 39 on.  Check `distance to grid` first and measure inside a
  healthy stretch.

Those two together are the whole of why the previous section concluded the
opposite, including its "the peer's own 9600 Hz transmit tap measures 21.5 dB":
that measurement used a 14400 call's decisions.  The rig's own transmitter is
fine.

### What else was tested and is still ruled out

Level (`HEADROOM` 0.25 against 1.0: 18.4 against 18.5 dB), the peer's clock
(one slip in a whole call), the rig's loop lowpass (built but not in the path),
and the rig's upstream resampler kernel (`DM_UP_TAPS` 32 against 64: no
change).  All were measured against a notched receiver, so they were measuring
the notch's floor -- but they were also all *negative* results, and none of
them becomes positive now.  `DM_UP_TAPS` and `DM_UP_FC` are plumbed through
`tools/soak/v34_lapm_call.sh` if anyone wants to re-run them honestly.

### Choosing the echo policy

The default is now: if the transmit carrier falls inside the receive band, use
**no echo filter**; otherwise the notch as before.  `ME_V34_ECHO` forces
`none`, `notch` or `canceller` for an A/B.  This rig has no measurable echo at
all -- if it had any, our transmit (which is uncorrelated with the peer's data)
would show up as noise in the RX tap and cap the least-squares bound, and the
bound is 38 dB.  On a real two-wire hybrid there would be echo, and the right
tool there is the adaptive canceller, not a notch inside the receive band; that
pairing is untested here, and the one call that forced `canceller` did not
reach data mode.

### The 3429 row, which needed a fix of its own

3429 baud never trained live and alternated pass/fail by rate parity on the
loopback -- 9600 fail, 12000 pass, 14400 fail, 16800 pass, 19200 fail, 21600
pass, identically in both companding laws.  That is not SNR; it is
deterministic.  The cause is the T/2 eye-phase chooser firing **inside**
10.1.3.6's supervised PP conditioning.  That stage is trained against a known
232-baud sequence with the AGC frozen, so moving the symbol instant part way
through invalidates every sample after the move: measured at 3429, a flip
inside the window takes the PP mean residual from 0.192 to 0.805, after which
TRN never locks (55% ones against 80%), the far end's J never decodes exactly
(d4=3 where a healthy call reads d4=0) and Phase 3 deadlocks with each side
waiting for the other.

The chooser now measures during PP but does not act until conditioning is done.
Scoped to the move rather than the measurement, deliberately: suppressing the
accumulation instead shifts every later window boundary and changed decisions
long after PP, which cost 3000/21600 u-law 37 bit errors.  And scoped to the
window rather than to a vote count: 2743 baud flips just *before* PP starts and
must keep doing so, so requiring two agreeing windows costs 2743/9600 in both
laws.  `ME_V34_EYE_PP_GUARD=0` restores the old behaviour;
`ME_V34_EYE_SELECT` now also accepts `0`, having previously only recognised the
literal `off`.

With that and the echo fix, 3429/16800 runs live at 0.008 from the lattice and
34.5 dB.

## 26400-33600: the transmitter was the ceiling, then the echo (2026-10-02)

On the bit-exact loopback, with no codec, no noise and no echo
(`V34_DUPLEX_LINEAR=1`), 3200/31200 carried thousands of bit errors and 3429
did not decode at 28800 or above.  The data mode measured **32.4 dB** on a
channel that adds nothing, against the ~37 dB 31200 needs.  The receiver's own
loops were ruled out one at a time, against the transmitter's symbols
(`V34_DATA_TX_DUMP` / `V34_DATA_FRAME_DUMP`):

* **not linear ISI** -- a +/-8 or +/-10 symbol least-squares fit of the true
  symbols to the receiver's output gains 0.2 dB, and lags 10-64 explain ~1% of
  the residual;
* **not phase jitter or AGC** -- the residual is isotropic (radial and
  tangential equal, 35.5 vs 35.2 dB) and its power does not grow with |symbol|;
* **not timing jitter** -- independent of the local slope, and
  `ME_V34_DATA_TIMING_DIAG_FREEZE=1` (Godard frozen in data mode) leaves it
  at 32.4 dB;
* **not data-mode DD-LMS** -- `ME_V34_DATA_EQ=0` leaves the floor where it
  is, although it does remove a separate late collapse at 31200 (the ratchet
  again; with it on, the receiver walks off after ~4 s);
* **not the receive filter's image** -- a widely-linear fit per period 7
  (the low carrier's 2fc/baud) gains nothing.

What explained it was a widely-linear fit **per period 5/10 symbols**: 32.1 ->
37.0 dB.  At 3200 baud both directions were on the 1920 Hz high carrier, where
2fc - baud = 640 Hz is a fifth of the symbol rate.  That is the signature of a
**conjugate image in band on the transmit side**: the modulator shapes at
baseband with one real interpolating filter and takes Re{x e^jwt}, so any
symbol-rate image the shaper fails to suppress comes back in band mirrored.
Graded on the transmitted waveform alone (`V34_DUPLEX_TX_WAV`, mixed down,
81-tap fractionally spaced least squares to the true symbols): **linear 39.4
dB, widely-linear 59.8 dB**.  The shaper (`make_modem_filter`, V.34 TX) was a
root raised cosine at 12% excess bandwidth truncated to **9 symbols with no
window**: -24 dB worst / -38 dB mean stopband beside the band edge.  It is now
**21 symbols with a Kaiser(4) window**: -63 / -76 dB, ~6 symbols more delay.
The window's linear ISI is the far end's equalizer's to remove.

Same loopback afterwards: data mode **32.4 -> 41.4 dB**, 3200/31200 error free.
Over the G.711 bearer, across all six symbol rates x {9600, 21600, 26400,
28800, 31200, 33600} x both laws x eight channel delays (352 runs,
`V34_DUPLEX_DELAY`), passes go **207 -> 251** from the shaper alone and
**-> 272** with the answer-modem S watch below; per row with everything,
3000/28800 0/16 -> 15/16, 3200/28800 1/16 -> 12/16, 2743/26400 6/16 -> 16/16.  31200/33600 stay mostly
out of reach over G.711; what is left there includes the receive filter
(27 taps, signal-weighted image -40 to -48 dB, a residual conjugate term a
periodic widely-linear fit still finds at 46 dB).

**Read the harness as pass rates over `V34_DUPLEX_DELAY`, not single runs.**
The harness is deterministic, and acquisition here (the T/2 eye chooser, PP
onset, carrier choice) depends on where symbol boundaries fall against the
8 kHz grid, so one run of a marginal row is one draw.  A change that moves the
pulse shape reshuffles which rows land on which side; 2800/21600 u-law "broke"
at zero delay and passes at 7 of 8 delays.  `make test` was already failing on
the unmodified tree, at two 11.6 renegotiation rows that fail at zero delay
(they pass 30/40 over delays before this work, 31/40 after).

### The line echo canceller, both roles

`v34_duplex_test` had no echo path, so nothing offline exercised the engine's
`v34_line_ec.c`.  `V34_DUPLEX_ECHO_DB=<return loss>` now returns each side's
own transmission through a three-tap hybrid after `V34_DUPLEX_ECHO_DELAY`
samples (default 2136, the VG224 path's 267 ms), before the codec, and runs
the canceller in front of each receiver as the engine does.  At 20 dB return
loss nothing above 9600 carried payload, canceller on or off.  Four defects:

1. **Only the call modem was ever cancelled.**  `v34_rx_hearing_own_echo()`
   required `calling_party`, but the answer modem has the mirror window: its
   own Phase 3 goes out first while the call modem waits in exact silence for
   its J (measured: call-modem transmit RMS 0 from INFO1a to the answer
   modem's J).  So when we ANSWER an analogue modem through the ATA there was
   no line echo cancellation at all.  New `v34_rx_line_ec_window()`: either
   role, from our S-bar to the end of our TRN (J excluded -- the far end's next
   signal may start while we send J), defined by protocol stage rather than by
   the echo being weak, so a poor hybrid is still trained on.
   `ME_V34_LINE_EC_ANSWER=0` restores call-modem only.
2. **The fit failed as singular at the right delay.**  The Toeplitz shortcut
   (one lag product per diagonal) is not guaranteed positive definite, and on
   S and PP, which are line spectra, it was not.  Now the exact covariance
   (positive semi-definite by construction) with diagonal loading, built by
   the O(N L + L^2) shift recursion so it is no stall in the media callback.
3. **The window opens on the far end's tail.**  The answer modem keeps
   sending J until it has heard our S, so the call modem's window began with
   10 ms of it at full level, and that held the fit to 2.5 dB where the rest
   supports 35.  The fit now starts one bulk delay (+30 ms) into the window,
   since that delay is the round trip in which the tail can arrive.
4. **The answer modem acquired its OWN PP through the echo.**  During its own
   Phase 3 its receiver sits in PHASE3_TRAINING; on a clean line that hears
   silence, over a hybrid it hears a perfect PP.  It locked onto it 0.3 s in,
   froze the AGC at the echo's level, and when the call modem's real PP came
   30 dB louder the conditioning clipped (|z| 25.6) and reset the equalizer on
   every symbol.  PP acquisition is withheld while a duplex answer modem is
   sending its own S-bar..TRN (`ME_V34_ANSWER_P3_ECHO_GUARD=0` disables).
   Only the acquisition: freezing the other loops as well cost 2400/21600 its
   S detection on a CLEAN line (15/16 delays -> 7/16).

A fifth defect is not about echo, but echo exposed it.  The answer modem missed
the call modem's 128T S when the T/2 eye chooser's 256-symbol window straddled
its onset. That is the same failure the call modem had live against the
RasFinder, fixed there by the three-bin spectral S watch.  The watch is now armed for the
answer modem too while its own J is on the air
(`ME_V34_P3_S_SPECTRAL_ANSWER=0` disables).  On the clean matrix this alone
takes 251 -> 272 of 352.

Results, 6 rate rows x 3 channel delays, u-law, echo at 267 ms:

| return loss | canceller off | canceller on | fit ERLE (median) |
|---|---|---|---|
| 6 dB  | 0/18 | 3/18  | 36.8 dB |
| 12 dB | 1/18 | 14/18 | 36.2 dB |
| 20 dB | 6/18 | 18/18 | 34.4 dB |
| 30 dB | 9/18 | 18/18 | 30.1 dB |

The same rows with no echo at all pass 15/18 (all three failures at one
channel delay, an acquisition miss independent of echo).  So from 12 dB of
return loss up, echo no longer costs anything measurable, including 28800.
**Open:** 6 dB.  Only the answer modem's window gets fitted there, so the
call modem's Phase 3/4 is lost to its own echo before any fit is in force.
**Not verified live.**  The answer-role canceller matters when an analogue
modem dials US through the VG224 (Apple USB modems, CX93001).  The RasFinder
work has us originating, where the call-modem canceller already existed.

## RasFinder data mode: clock drift, and the peer's periodic §11.6 (2026-10-03)

Plain V.34 calls to the RasFinder hunt group (ext **3999**; 3099 is not it --
whatever answers there sends T.30 CNG) reach V.42 LAPM with V.42bis at
21600/24000 bit/s, ~32 dB, and then lose the data mode ~21 s in, every time.
Recordings `reference-data/artifacts/rf-bbs-2`, `-4`, `-5` (local to the machine that made
them); `v90_engine_replay <rx> ulaw --fast --dial --split` with `ME_MODE=v34`
reproduces each call window for window.  Two separate causes.

**1. Symbol timing was not tracked in data mode (fixed).**  The far
transmitter's symbol clock measures **16.5 ppm** slow against the bearer, off
the recording itself (phase of the symbol-rate line in the squared envelope;
smooth, 1.8 degree residual, no whole-sample slips).  The Godard loop
(`pri_symbol_sync()`) made **one** correction in 24 s -- its integrator
wanders +/-60 against a trigger of 100, and freezing it
(`ME_V34_DATA_TIMING_DIAG_FREEZE=1`) changes nothing -- while the DD-LMS
equalizer followed the drift itself: its tap-energy centroid walked 63.1 ->
66.1 T/2 taps (the measured 3.4 samples) and the distance to grid crept 0.075
-> 0.095.  The existing centroid steer (`ME_V34_DATA_CENTROID_STEER`, was off)
is now on by default in a proportional form (one 1/192-sample step per 0.05 tap
of centroid error every 256 symbols, capped at 8 = 65 ppm at 3200 baud): the
centroid holds and the eye *improves* (replay 0.080 -> 0.064, live 0.040 ->
0.033).  Its reference is latched 2048 symbols after B1, not at B1 -- the
DD-LMS can re-settle 0.49 tap with no timing error at all (`v34_hdx_test` 3200
28800 u-law), and steering against that turned 0 bit errors into 29505.  A
positive N keeps the old fixed-size step; 0 disables.  `V34_DATA_TIMING_LOG=1`
prints timing, centroid, carrier rate and AGC per 4096-symbol report, plus the
line canceller's TX/RX counter difference.

**Ruled out on the way**, each by measurement: the echo path (constant 267.0 ms,
~-23 dB over the whole call), the line echo canceller's alignment (TX and RX
counters in lockstep), a 2^16 counter wrap (the duplex loopback carries 600000
bits each way at 3200/21600 past 21 windows with zero errors), and the carrier
loop and AGC (steady through the collapse).

**2. The RasFinder opens a §11.6 rate renegotiation ~20 s into every data mode
(fixed, 2026-10-03).**  At the collapse the line carries 40 ms with >= 0.98 of
its energy on 229/1829/3429 Hz -- 10.1.3.7's S at the low carrier.  Three
defects, each behind the last:

* **The responder was off** (`ME_V90_RENEG_RESPOND`, for want of a peer that
  starts one).  Now default ON for plain V.34 (and a V.90 call that fell back
  to it), still off for V.90 9.6, which this does not prove.  The spectral
  watch fires on the peer's S ("30 ms at 229/1829/3429 Hz") and nowhere in
  minutes of clean data mode.
* **The responder used the initiator's conditioning**: re-seed the front end
  and wait for the S-to-S-bar edge.  But a peer-opened renegotiation arrives
  on a HEALTHY receiver, and the watch needs 30 of S's 40 ms, so the edge has
  passed when it fires; the receiver timed out 2048 bauds later and the peer's
  MP failed CRC.  New `v34_answer_rate_renegotiation()`: keep the data-mode
  front end and condition straight for TRN.  On `rf-bbs-5` (valid offline: the
  recorded peer's MP does not depend on what we did after it) the MP then
  passes CRC.  `ME_V34_RENEG_ANSWER=s-reset|s-retain|trn-reset|trn-retain`
  (default trn-retain); the three new modes all decode it, s-reset does not.
* **The peer's B1 after a renegotiation matches no template**: 0.19-0.31
  against 0.990-1.000 for its startup B1, with identical negotiated
  parameters, so its transmitter is not in 10.1.3.1's reset state there (it
  already does not zero its trellis encoder at startup).  B1 is not needed to
  decode -- the scrambler self-synchronises and the quadrant is differentially
  coded -- only to calibrate, and calibrating to a sequence that is not on the
  wire gave a white data mode and "-0.21 degrees/symbol" of carrier.  Below
  `ME_V34_B1_FALLBACK` (default 0.5) the receiver now keeps the last good B1's
  frame offset and conjugation, takes gain from power and phase from a blind
  lattice fit over B1's own symbols, carries the interrupted data mode's
  residual carrier, and skips the supervised B1 equalizer step.  **This has no
  valid offline test**: a replay cannot judge anything after our first
  divergent transmission, which here is our MP'; its first offline run read
  "white" because the recorded peer, never having heard our MP', was still
  sending MP.
  The fallback must also keep the good B1's **8.2 switching-pattern phase**,
  and must not trust the failed search's trellis state (2026-11-11). The
  MultiTech ISI (7910/7900) runs its switching pattern one mapping frame ahead
  at startup (`swp_frames=1`, 3429/31200: r=12, p=15) and keeps doing so after
  an 11.6. The fallback took the failed search's phase 0. The eye stayed clean
  (distance to grid 0.08-0.10), but about 1 new frame in 10 failed the shell
  check (shell index over k bits, 0% before the renegotiation), XID went
  unanswered and PPP lost 80% of its pings. Now the fallback restores
  `b1_good_swp_frames`, opens the Viterbi across every state and starts V0
  acquisition (9.6.3). With a forced 11.6 (`ME_V34_RENEG_AFTER_MS=12000`) the
  shell check read 12 bad frames out of 18944 through two fallback B1s, and
  PPP passed 40/40 pings. The tool for spotting it is the
  shell-index report: it owes nothing to content and reads 0% when frames are
  grouped correctly.

**Live (tower, ext 3999, 300 s session cap):** `rf-bbs-6` (responder and
fallback by switch) and `rf-bbs-7` (defaults, no switches) both **held the
whole 300 s**, where every call before died at ~21 s.  11 renegotiations each:
10 and 9 completed in ~2 s with data resuming at 0.002-0.06 from the grid
(rf-bbs-7: 178 report windows, none above 0.3); the rest got no E and
recovered through 11.5.  LAPM stayed connected throughout.

**Still open (superseded 2026-10-17 and 2026-11-18, see "The first failed
renegotiation is a callback stall" below):** the first renegotiation of a
call is the one that fails (both calls).  Offline on `rf-bbs-7` (valid: before any divergence) the peer's MP
there arrives with scattered bit errors under all four conditioning modes, and
the TRN ones-lock fades 81% -> 53% where `rf-bbs-5`'s first holds 68%.  Not
understood.  Why the RasFinder renegotiates every ~22 s at all is also not
known (its choice; it continues after successful ones).

## Browser loopback: TRN / B1 estimates disagree (2026-10-16)

The WASM full-engine pair on a byte-exact µ-law bearer, starting at 3200 baud,
exposes two real restarts with the unrestricted V.34 offer. In the first
training the caller's Phase-4 TRN estimate is 32.3 dB and requests 24000 bit/s;
B1 then measures 31.7 dB, assesses 21600, and requests the existing §11.5
retrain. The answerer initially requests 21600. The next training reaches a
caller TRN timeout (63% lock versus the existing 65% threshold), followed by
another §11.5 restart. It eventually establishes 21600/21600 and passes the
bidirectional LAPM payload. No threshold was modified for these experiments.

Completed one-variable offer-ceiling comparisons, same ASCII `rate test`
payload, V.8, no V.8bis, same engine/bearer (times include the one-second
post-verification hold):

| ME_V34_BPS ceiling | Final TX/RX | Call duration | Payload |
| --- | --- | --- | --- |
| Unrestricted | 21600/21600 | 28.08 s | pass |
| 24000 | 21600/21600 | 21.86 s | pass |
| 21600 | 21600/21600 | 14.16 s | pass |
| 19200 | 19200/19200 | 15.68 s | pass |

At 21600 and 19200 there are no retrain requests in the captured protocol
logs. The browser showcase defaults to 21600 and exposes Automatic/24000/19200
as alternatives. Additional long UTF-8 payload checks at 21600 pass without
retrain requests with V.8bis both off and on. This contains the symptom for
the showcase; it does not resolve TRN/B1 estimator consistency or the failed
retrain acquisition. These are software-only results, not hardware evidence.

## Browser profile comparison (2026-10-16)

With the normal engine TRN/B1 rate checks (V.34 §11.4) and §11.5 retraining
enabled, the isolated browser pair at 3429 symbols/s transferred 12000 bytes
of deterministic varied ASCII and a 12005-byte acknowledgement at 24000/24000,
without retrains or invalid captured HDLC frames. Both V.8 and V.8bis+V.8
passed. The 3200-symbol/s automatic offer comparison settled at 21600/21600
after two retrains. The browser now uses ME_V34_BAUD=3429 with a 24000 offer
ceiling; native engine defaults are unchanged. This is synthetic-loop evidence.

Bypassing the rate guards at 3429 allowed a clean 33600/33600 transfer, while
3200/31200 produced 31 invalid captured HDLC frames. Neither bypass ships.
Reducing decision-directed Phase-4 TRN adaptation after 512T made the measured
quality worse and was reverted. Future work must improve acquisition or justify
rate-estimator calibration with error measurements rather than disabling guards.

## B1 conditioning versus rate judgement (2026-10-16)

The engine's `v34_b1_rate_check_locked()` reads `b1_corr` saved by
`v34rx_data.c` before `v34_rx_condition_b1_equalizer()` runs. Dense
3429-symbol/s standalone modes (31200/33600) subsequently use a supervised
21-tap B1 fit and data timing recovery. Thus the guard judges the acquisition
solution, not the solution used by DATA (V.34 §11.4.1.1.5/11.4.1.2.5 and
§12.5.2). The earlier Phase-4 TRN estimate independently limits the MP offer.
This ordering is a plausible source of conservative rates, not proof that a
higher rate will be reliable.

An experiment trained that B1 fit on the first half of the known frame and
reserved its tail, with a complete tap-aperture gap, for validation. At
3429/33600 mu-law, delay 0, held-out residual SNR improved 32.37 -> 35.10 dB
and 34.04 -> 37.43 dB; the following 100000-bit PRBS transfer was error-free.
But a before/after timing matrix rejected the change:

- Clean: 31200 and 33600, mu-law and A-law, one-way delays
  0/1/7/23/79/160/161/319 samples: baseline 31/32 passed, candidate 29/32.
- New failures: 33600 mu-law delay 1 (2620/0 bit errors) and delay 79
  (1187/0), both error-free with the original complete-frame fit.
- Existing failure: 31200 A-law delay 160, neither end trained.
- Noise checks: 33600, both laws, delays 0/23, injected 30/36 dB noise:
  neither version passed any of the eight rows. These deliberately forced
  high-rate failures do not indicate a safe automatic offer at those levels.

Each row requested 100000 PRBS bits per direction, with a 6000-block timeout.
The candidate and its change to the B1 quality metric were discarded. No
rate guards, training coefficients or calibration constants were changed.
Delay 1 and 79 are now fast-tier regressions against trusting an improved
B1-only metric. Even disjoint B1 validation is not a substitute for subsequent
varied DATA: the short known frame does not fully constrain generalisation
to the dense data constellation. Future work should compare the unchanged
complete-frame fit with the DATA transmit reference across timing phases and
noise levels before changing the training-rate policy.

**Update 2026-11-28.** The guard now reads B1 through the fitted taps, the
solution DATA uses, and rates that reading on the refit table
(`ME_V34_B1_FIT_SNR`, default on). The fit itself is unchanged: the
complete frame, the same taps. Only the measurement moved. Against the HSF
the old correlation read 22.4-33.7 dB on a line whose data mode read
36.3-37.0 dB, and stepped calls down to 21600. In loopback the fitted
reading stays within 0.7 dB of data mode and does not exceed the injected
noise. Details and the A/B are in [dmodem_interop.md](dmodem_interop.md),
"B1 read the taps it arrived on".

## Missing 3429-baud conditioning below 31200 (2026-10-16)

Found a receiver configuration defect rather than a broken 1664-point map:
`v34_rx_b1_batch_eq_enabled()` admitted only N >= 13 (31200/33600), and
`v34_rx_data_mm_timing_enabled()` used the same gate. At 26400/28800, the
receiver therefore skipped both the existing complete-frame supervised B1
fit (V.34 §11.4.1.1.5/11.4.1.2.5) and its matching decision-directed DATA
timing recovery (§12.5.2). The gate now starts at N >= 11 (26400). Lower
rates, other bauds, V.90 and HDX retain their previous selection rules. No
taps, gains, timing constants, bearer samples or rate-policy values changed.

Controlled comparisons used initial 3429/33600 at both ends, with identical
V.250 MP limits selecting each target rate. Each row graded 100000 actual
PRBS bits per direction, not the B1 correlation or decision-directed SNR.
The matrix was target rates 24000/26400/28800/31200/33600, both G.711 laws,
one-way delays 0/1/7/23 samples, and clean/40/36/30 dB injected noise.

| Target / noise | Before | Both conditioning stages |
|---|---:|---:|
| 26400 / 30 dB | 2/8 | 8/8 |
| 28800 / 40 dB | 4/8 | 6/8 |
| 28800 / 36 dB | 6/8 | 8/8 |
| 28800 / 30 dB | 0/8 | 2/8 |

Other rows did not change pass/fail in this matrix. Separate one-variable
arms showed the stages must stay paired: timing-only gave 3/8 at 26400/30
and 7/8 at 28800/36; fit-only failed even clean 26400 and 28800. The latter
leaves the old Godard DATA loop active after installing the fitted taps.
Both together preserve the known high-rate path's conditioning/timing handoff.

Longer qualification requested one million PRBS bits in each direction at
26400/30 and 28800/36, for both laws and all four delays: **16/16 passed**,
zero bit errors. Eight representative million-bit cases are pinned in the
fast list, including exact negotiated-rate assertions. 28800/30 remained
unreliable on the longer runs (0/8), so its two short passes are not evidence
that this is a safe rate at that noise level. Physical modem interop remains
unmeasured by these synthetic tests.

Reproduce a matrix with `python3 tools/v34_rate_sweep.py`; use `--binary`
to compare saved baseline/candidate executables, keeping all other arguments
identical. Each row uses an isolated scratch directory and emits a JSON
record with the binary SHA-256, exact rate assertions, selected TRN/DATA
measurements and final PRBS result. Forced-rate failures are measurements,
not assertions that the automatic modem should select that rate.

### Rate-model limitation is independent

The `(snr_db + 13)/6` mapping was fitted to one old ~18 dB hardware case
(documented above), not derived from V.34. A source comment incorrectly
called 6 dB per information bit per symbol a universal QAM slope; that comment
is corrected. At clean 3429/33600, TRN reports ~32 dB and predicts 24000,
while DATA reports ~37 dB and predicts 26400 even during zero-error 33600
PRBS transfer. This proves underprediction for this synthetic channel, but
does not justify replacing the model from a single clean run. The 160-row
noise/timing sweep also shows non-monotonic reliability when conditioning
differs by rate, and failures at 33600 with 36 dB injected noise.

The receiver fix does not recalibrate either the TRN or B1 rate guards. The
browser's default 24000 profile remains conservative; higher automatic
offers still need a model validated against actual DATA errors and hardware.

## Corrected 3429 training-rate calibration (2026-10-16)

The old `(SNR+13)/6` formula was applied independently in TRN and the engine's
B1 guard, pinning the clean browser pair to 24000 even though complete-frame
B1 conditioning supports clean 33600 DATA. Both now call
`v34_rx_training_rate()`. For the standalone full-duplex 3429 receiver it
uses the noise/timing PRBS calibration below; other bauds, V.90/HDX and
measurements below the calibrated range keep their previous policy.

| Training SNR at least | Receive offer, bit/s |
|---:|---:|
| 26.5 dB | 26400 |
| 29.0 dB | 28800 |
| 31.0 dB | 31200 |
| 31.5 dB | 33600 |

These are receiver-specific empirical thresholds, not ITU DSP constants or
a universal QAM formula. They are based on the forced-rate noise/timing
comparisons above. They apply to acquisition TRN/B1 SNR, not the subsequently
conditioned decision-directed DATA estimate. MP bounds, probe projection,
common mask and negotiated directional offers still cap the result
(V.34 §10.1.3.9/§11.4); B1 and loss/retrain checks remain active.

Validation enabled actual automatic TRN selection, without forced MP limits:
initial 3429/33600, both laws, delays 0/1/7/23/79/160/161/319 samples,
clean/40/36/30/24/20 dB injected noise, one million PRBS bits per direction
and a 6000-block timeout. Before/after pass counts were:

| Noise | Legacy | Calibrated |
|---|---:|---:|
| Clean | 16/16 | 16/16 |
| 40 dB | 16/16 | 16/16 |
| 36 dB | 15/16 | 14/16 |
| 30 dB | 14/16 | 15/16 |
| 24 dB | 16/16 | 16/16 |
| 20 dB | 3/16 | 3/16 |

Both versions pass 80/96; the improvement is the selected rate, not an
increased startup pass count. Legacy clean offers were 24000 (one direction
21600 in one row). The calibrated receiver selected 33600 both ways in
13/16 clean rows, with one direction at 26400/28800/31200 in the other three
when its training estimate was lower. All 16 clean payloads were error-free.
At 36 dB it selected 28800, at 30 dB 26400, at 24 dB 19200. The 20 dB
selection and existing failures are unchanged.

Three rows newly failed before either modem trained: mu-law delay 1 at
36 dB, and A-law delay 161 at 36 and 30 dB. Three formerly failing rows
newly passed: mu-law delay 1/30 dB, delay 7/36 dB, delay 161/30 dB. A FLOW
trace of mu-law delay 1/36 shows repeated MP CRC rejects followed by the
§11.4 E timeout, not DATA corruption. These startup edge cases remain open;
the calibration must not be described as eliminating them. The low-level
harness does not perform the full engine's automatic restart.

Fast-tier regressions now exercise automatic selection at 33600 on four
clean timing phases and exact lower directional rates at four noise levels,
with million-bit payloads and no forced rate limits. Use
`tools/v34_rate_sweep.py --auto --bits 1000000 --blocks 6000` for additional
automatic rows; `--delays` and `--noise` select the qualification matrix.
The public training-rate API also removes duplicated formulae from the
engine's B1 check. The legacy DATA estimate is labelled as such in logs,
rather than claiming it independently measures channel capacity.

## Keep standalone MP wire decoding during acquisition (2026-10-17)

Standalone duplex MP no longer rotates away from its default differential
modulation, peer scrambler and I1,I2 bit order when a preamble is missing or
a frame is rejected. V.34 §10.1.3.9 specifies the four-point modulation via
§10.1.3.3; §7 supplies the scrambler. MP bit order starts at I1,I2 rather
than inheriting the TRN acquisition hint. V.90 and HDX retain their previous
selection rules. Preamble scores, CRC/semantic checks, rate policy and the
§11.4 E deadline are unchanged.

The reproduced mu-law delay-1/36-dB failure entered MP search while the peer
was still sending TRN. The search rotated through other polynomials, bit
orders and absolute phase, acquired false preambles, and missed the peer's
MP' until the E deadline. Keeping the defaults received CRC-valid MP at
6.42 s and completed E at 6.62/6.64 s; both directions then transferred one
million PRBS bits at 28800 with zero errors.

Before/after automatic-selection qualification: 3429/33600 initial offer,
both G.711 laws, delays 0/1/7/23/79/160/161/319 samples, clean and
40/36/30/24/20 dB injected noise, one million bits per direction,
6000-block timeout. Baseline includes the preceding rate-calibration work.

| Noise | Before | Fixed MP decoding |
|---|---:|---:|
| Clean | 16/16 | 16/16 |
| 40 dB | 16/16 | 16/16 |
| 36 dB | 14/16 | 16/16 |
| 30 dB | 15/16 | 16/16 |
| 24 dB | 16/16 | 16/16 |
| 20 dB | 3/16 | 4/16 |
| Total | 80/96 | 84/96 |

All three startup failures at 30/36 dB now pass: mu-law delay 1 at 28800,
and A-law delay 161 at 28800/26400. These are fast-tier million-bit
regressions with exact negotiated-rate assertions. They reproduce the same
MP offers with V.250 directional limits (TX ceiling 33600, RX ceiling
28800/26400), independently of the automatic-rate calibration; the saved
baseline fails all three and the fixed receiver passes all three. Clean rates are retained,
including 33600 both ways in 13/16 rows. At 20 dB the changed acquisition
trajectory newly passes mu-law/A-law delay 1 but newly fails mu-law delay 7
with 34 bit errors; the other failures remain. This is not reliable 20-dB
operation and does not establish physical modem interoperability.

## The first failed renegotiation is a callback stall, not MP decoding (2026-10-17)

Re-replaying `reference-data/artifacts/rf-bbs-7` (`ME_MODE=v34 v90_engine_replay ... --fast
--dial --split`, current tree) does **not** reproduce the "scattered bit errors"
in the first §11.6 MP.  `V34_MP_RX_DUMP` for that window (9488 symbols, 6 deg
rms from the 4-point grid) decodes by `tools/v34_mp_offline.py` as 96 of 97
CRC-valid Table-21 frames (diff-neg, I1/I2, x^-5 taps) starting at symbol 26,
and the engine answers with its E 300 ms after entering the MP stage -- the
same latency as a live success (220 ms).  The earlier note was written before
the MP-decoding and conditioning fixes above and should not be relied on.

What does separate the live failures from the live successes in
`rf-bbs-7/server.log` is a **119-132 ms `slow media callback`** at the MP-stage
entry (`v34_rx=16 v34_tx=50`): it appears in both failed renegotiations (41.3 s
and 103.4 s) and in none of the nine that completed.  That is the same
mechanism as the V.90 B1 stall (1e3a4e0f, f654ad3e): the callback holds up
pjmedia's next RTP send, so a 130 ms hole reaches the peer's gateway while it
is waiting for our MP.  The recording predates the -O2 work, and only the T/3
B1 acquisition was moved to -O2; plain V.34 MP acquisition is still `-O0`/
`optnone`.

On the current tree at `ME_SLOW_CALLBACK_US=3000` the replayed first reneg shows
no stall near the MP entry on this Mac, but a 105.7 ms rx callback still
appears mid-MP-stage in a later retrain (replay, state=3, ~1 s period).  The
tower was not reachable on 2026-10-17, so no live call has confirmed either
way.  Next: one live RasFinder call on the current build and read
`slow media callback` against the first reneg; if a stall remains, find the
step with `ME_SLOW_CALLBACK_US` on the Mini rather than on a faster host.

**Fixed (same day): the MP-stage callback stall.**  The 105-132 ms was
`mp_try_boundary_bruteforce_recovery()` (5 base slips x 3^9 boundary states,
up to ~100000 trial frames when a frame fails its CRC), running in the media
callback with `crc_itu16_bits()` (crc.c, built `-O0`) called once per bit, and
building every trial before throwing away those over
`MP_BOUNDARY_BRUTEFORCE_MAX_CHANGES`.  Now: the MP CRC/slip/recovery functions
and `mp_preamble_score()` are in v34rx.c's `-O2` regions with an inline CRC bit
step (`mp_crc_bit`, identical to `crc_itu16_bits(b,1,crc)`), and the change
count is taken before a trial is built (same states, same order).  On the
rf-bbs-7 replay no callback exceeds 3 ms in MP stage (was 105.7 ms; 22.8 ms
after the -O2 move alone); `V34_MP_RX_DUMP` and the filtered log are
byte-identical before and after; `make test-fast` 576/576.  Not live-verified:
the next RasFinder call should show no `slow media callback` at the first
reneg's MP entry and a first reneg that completes.

**Live, 2026-11-18, against the Diva cards (the RasFinder was off).** Wired
Mac mini, b4162243, plain V.34 dialling the cards on A-law account 2905
(`ME_MODE=v34 ME_V34_RENEG_AFTER_MS=<n> RF_EXT=79x0 RF_USER=2905
tools/soak/rasfinder_call.sh`). Three calls, each with one forced §11.6 as the
first renegotiation of the call: 7930 at 15 s, 7920 at 15 s, 7930 at 8 s
into data mode. All three completed, 2.44-2.46 s from our S to DATA
(S, S-bar, TRN, MP, E), and stayed at 31200. Distance to grid was 0.105-0.125
both before and after. No `slow media callback`. The worst media
callback was 4.1 ms in any phase (it had been 105-132 ms). The card's PPP
LCP frames reached the PTY byte-identical across each renegotiation (10-12
frames, one distinct body). Not covered: here we opened the renegotiation
and the card answered it. The RasFinder case is the peer opening it, with us
on the `v34_answer_rate_renegotiation()` path. That still needs one
RasFinder call.

## B1 guard had no tolerance against the TRN estimate (2026-10-17)

The browser pair's "TRN 32.3 dB asks 24000, B1 31.7 dB assesses 21600, then a
§11.5 retrain" reproduces natively:
`ENGINE_PAIR_KEEP_LOGS=1 VPCM_ME_VERBOSE=1 ./engine_pair_test --expect V34
--both-env ME_MODE=v34 --both-env ME_V34_BAUD=3200` (the sweep harness never
runs the engine's B1 guard).  B1 read 31.7 dB, and on the retrain of the same
line 32.4 and 32.2 dB: the two estimators agree to a few tenths of a dB and the
spread straddles the 24000 threshold, so `v34_b1_rate_check_locked()` spent a
whole retrain (CONNECT at 26.9 s instead of 12.9 s, one of the retrain's own
Phase 2/3 attempts failing) to move one rate step on an unchanged line.  The
guard is for large deficits (the RasFinder's 23 dB at 31200), so it now judges
B1 at `SNR + ME_V34_B1_RATE_MARGIN_DB` (default 1.0; 0 = strict, the old
behaviour).  3200 baud pair: 26.9 s / 21600 -> 12.9 s / 24000 and 21600;
`make test-fast` 576/576.  This does not calibrate either estimator, and the
rate that results is still the one TRN chose; a data mode that really cannot
carry it is caught by the loss retrain.  No hardware evidence.

## Calibrating the 3429 offer below 26.5 dB (2026-10-17)

The training-rate table stopped at 26.5 dB and the old `(SNR+13)/6` formula
took over, which over-predicts for the conditioned 3429 receiver at the low
end: automatic selection at 20 dB injected noise offered 16800, and the
qualification matrix passed 3-4 of 16 rows.  Forced-rate PRBS (both laws,
delays 0/1/7/23, `tools/v34_rate_sweep.py`; TRN = lowest end's reading):

| Injected | TRN SNR | Error-free | Fails |
|---:|---:|---|---|
| 20 dB | 18.8-19.6 | 14400 (1M bits, 8/8) | 16800 (5/8), 19200 (0/4, 100k) |
| 21 dB | 19.6-20.6 | 16800 (7/8; one fail at 20.6) | 19200 (0/8) |
| 22 dB | 20.5-21.1 | 16800 (8/8) | 19200 (0/8) |
| 23 dB | 21.4-22.3 | 19200 (7/8; one fail at 21.9) | -- |
| 24 dB | 22.4-23.4 | 19200 | 21600 (3/4 fail, small counts) |
| 26 dB | 24.0-25.1 | 21600 (300k) | 24000 |
| 28-30 dB | 25.4-28 | 24000 | 26400 under 26.4 |

Everything from 22.4 dB up is already right under the formula and the
26.5 dB table (a 26400 offer needs the 26.5 dB entry; the 26400 failures at
28 dB were all forced rows below it).  Under 22 dB the formula is one step
high, so `v34_rx_training_rate()` caps N at 6 (14400) below 20.0 dB and at 7
(16800) below 22.0 dB for the duplex 3429 receiver only.  The first cut used
19.5 dB and left 3 of 8 rows failing at 20 dB: the two ends read up to 0.7 dB
apart, and a 16800 offer from the higher one fails.

Automatic selection, 1M bits each way, 8 rows (2 laws x delays 0/1/7/23):
20 dB 3/8 -> **8/8**, 22 dB **8/8** (16800), 24 dB **8/8** (19200); 21 dB 7/8
(the one failure is the 16800 edge above).  `make test-fast` 576/576.
Synthetic channel only; the rig's noise is not white.

## The "TRN ones-lock fade" at the first renegotiation is equalizer re-convergence (2026-10-17)

New `V34_TRN_RX_DUMP` (one line per Phase 4 TRN symbol, as `V34_MP_RX_DUMP`
does for MP) on the `rf-bbs-7` replay, angle rms from the 45-degree family per
400 symbols:

* startup TRN (4800 symbols): 19, 5.4, 1.5, 1.1, 0.9 ... **0.8 deg** from symbol
  ~1200;
* first renegotiation TRN (4817): 19, 25, 25, 12, then **~6 deg** and flat to
  the end -- the receiver answers in `trn-retain` mode, so the TRN starts on the
  dense data-mode equalizer, spends ~1600 symbols converging and settles at 6
  degrees where the same line gives 0.8 at startup.

Neither a 4-point descrambler sweep nor the MP tool finds ones in the TRN dump
at any domain/order/tap (all ~0.5), so the "81% -> 53%" lock figure was never a
measure this dump can reproduce; the angle trace is the usable one.  It is not
what failed the first renegotiation: the MP behind that TRN decodes (96 of 97
CRC-valid frames, see above) and the failed live reneg coincides with the
callback stall fixed in 164f9dfe.  What remains is a modest inefficiency (a 6
degree TRN plateau after a retained-equalizer start) with no known cost, since B1
refits afterwards and data resumes at 0.02 from the grid on the successful
renegotiations.  Left as is.

## 3000/9600 u-law timed out from 81d25940 to 1b9a6361 (bisected 2026-10-26)

`./v34_duplex_test 3000 9600 ulaw` read `trained=0/0 rx_bits=0/0 time=60.00s`
(stages `rx=16 tx=50`) on every commit from 81d25940 (2026-09-30) up to
1b9a6361 (2026-10-02, TX shaper / answer-side echo). Cause: 81d25940 started
decision-directed LMS on Phase 4 TRN at TRN symbol 256 (§11.4.1.1.2/§11.4.1.2.2,
"until the receiver is trained adequately") whatever the decisions were worth.
At 81d25940, `ME_V34_P4_TRN_DD=0`, 512 or 1024 all pass with zero errors; 256
times out. 1b9a6361 fixed it as a side effect, and a0f2450b's coherence gate
(`ME_V34_P4_TRN_COH`, above and in `project_history.md`) later added the guard
in principle. At 11c20378 the row passes at `V34_DUPLEX_DELAY` 0-7, with
the gate on or off (`ME_V34_P4_TRN_COH=0`), so it does not depend on the gate.
A report of this signature means an old checkout, not a current regression.

## The 3429 TRN ask under-read by the LMS taps' noise, not the line (2026-10-30)

Against the MultiTech 7910 our V.34 caller asked 26400 on every call
(TRN 27.1-28.4 dB) while the same receiver read 34.0-34.9 dB in DATA and a
forced ask carried 31200 cleanly ([hardware notes](slmodemd_vs_hardware_20261029.md)).
The TRN error at the equalizer output is white: regressed on the
neighbouring decisions it shows no ISI above 0.3% of a symbol, smoothing the
angle removes under 1 dB, and no symbol-spaced post-filter on the TRN
outputs gains anything (27.8 dB at every length to 17 taps).  What differs
is the equalizer.  TRN hands MP the 127-tap T/2 LMS solution; its main tap
is 0.79 and the other ~120 sit at 0.002-0.005 each, about -28 dB of tap noise
in all, which no step size removes.  DATA at 26400 and up never uses it:
`v34_rx_condition_b1_equalizer()` replaces it with a 21-tap least-squares fit
over B1.

`v34_rx_phase4_trn_refit()` solves that same 21-tap problem over the TRN
tail (raw T/2 samples are now kept through Phase 4 TRN at 3429 duplex,
each ring symbol records its raw anchor) against TRN's own 4-point decisions,
and measures the fitted outputs as the live measurement does.  On the 7910
recordings live reads 27.6-28.4, the refit 34.6-34.9, DATA 34.2-34.7.  On
our own loopback the refit runs 2.6-5.3 dB above live, more as noise falls
(clean 32.1 -> 37.3), so the earlier "fixed 33.7 dB floor" model was only an
approximation of this.

Where the receiver is the duplex non-V.90 3429 one, the MP ask is now the
larger of the live table and `v34_rx_refit_training_rate()` on the refit,
the latter only from 26400 up (below that DATA keeps the TRN taps).  The refit
table comes from forced rates, one million PRBS bits each way, u-law, delays
0/7/23, 26-42 dB injected noise; each threshold is the lowest refit reading
at which every run was clean:

| Refit SNR at least | Receive offer | Errors seen below it |
|---:|---:|---|
| 29.5 dB | 26400 | 35-766 bits at 28.7-28.9 |
| 31.5 dB | 28800 | 2.7k-7.5k at 29.5, 180 once at 30.8 |
| 34.5 dB | 31200 | 34-1181 at 32.6-34.1, 262 once at 34.9 |
| 36.3 dB | 33600 | 18-162 at 35.3-36.0, 130 once at 36.1 |

Automatic selection then picks 33600 at 42 dB, 31200 at 38, 28800 at 33 and
26400 at 30, in both laws and at delays 0 and 7, every one error free; the
clean rows at delays 7 and 23 now pick 33600 both ways (they were held to
31200 one way by the live reading).  The fast-tier rows follow these levels.

When the refit supports 26400 or more, `v34_rx_phase4_trn_install_refit()`
also puts its taps in place as the receiver leaves TRN for MP (same main tap
and delay), so B1 reads the equalizer DATA will use.  On the old taps B1 read
the 7910 at 29.1-30.6 dB and would have retrained a clean 31200 call to
28800; on the refit taps it reads 33.4-34.7.  B1 is one 120-symbol
correlation and still reads below the refit by +0.2 to -4.3 dB (one A-law
engine-pair side read 33.8 against a refit of 38.1 and then carried 33600
with the retrain suppressed), so `v34_rx_b1_training_rate()` allows 3.5 dB
for that scatter on the refit table; the check is for gross deficits.  On
the LMS taps it keeps the live table.

Other symbol rates, V.90 and HDX keep the live measurement: the same tap
noise is presumably there, but their DATA keeps the TRN taps.

Live, our V.34 caller in CT 117 (HEAD + this change, `slm_targets_ab.py
--caller ours --ms V34`, `/root/slmx/refit*`): to the 7910, 31200 on 3 of 4
calls and 28800 on one whose refit read 34.45 dB, just under the 31200 row
(before: 26400 on 20 of 20); refit 34.5-34.7, B1 33.6-34.5, DATA 34.3-34.8,
PPP up on all four with no bad FCS on three and one on the fourth.  The 7910
sits on the 31200 threshold, so expect the odd 28800.  To the RasFinder
(6311), 33600 on 2 of 2 with every login probe echoed: its live reading
(33.6-34.2) already asks 33600, and the larger-of rule keeps that although
its refit alone (35.4-35.5) would ask 31200.

## Calibrating the 3200 offer and B1 check (2026-11-06)

At 3200 baud (duplex, not V.90) the offer from Phase 4 TRN and the B1 rate
check both went through (SNR+13)/6, which asked 32.0 dB for 24000, 36.5 for
26400 and 41.0 for 28800. Against the Eicon 7920/7930 the first B1 read
30.7–31.0 dB on a third of calls, and the 1 dB margin then asked for 24000
needed 31.0, so it retrained to 21600 on a line DATA decoded at 33 dB.

Calibration: forced rates in `v34_duplex_test` at 3200, one million PRBS
bits each way, both laws, delays 0/7/23, injected noise 21–50 dB, 420
directions. The harness now prints each end's B1 SNR. A direction passes
only if it delivered the full million bits with no errors. A run with
`rx_bits=0` "has no errors" too, so a criterion of errors alone scores dead
links as clean. B1 and Phase 4 TRN read the same on average (B1 − TRN 0.0 dB,
range −3.2 to +3.9). Highest failing reading per rate, B1 / TRN:
19200 22.6 / 23.3, 21600 26.0 / 26.2, 24000 28.3 / 28.1, 26400 30.8 / 31.1,
28800 33.0 / 34.6, 31200 34.9 / 35.4. The table in `v34_rx_training_rate()`
puts each threshold 0.1 dB above the higher of the two:
23.4/26.3/28.4/31.2/34.7/35.5. Below 23.4 the formula stands, capped
below 19200. The loopback receiver tops out near 35 dB here, so 31200 is
marginal by construction.

Auto-rate loopback, 3200, noise 24–40 dB and none, both laws, delays
0/7/23 (54 runs per build): the new table picks one or two steps higher at
every noise level with no bit errors in any run (HEAD: 30 errors in one run).
At 24 dB it picks 16800 in three runs, which can't deliver a million bits
within the harness's block count. Fast tier 686/688; the two HSF rows fail
here only because a gitignored module is missing.

Live A/B against the Eicon 7920/7930, HEAD vs table alternated per round, v34
and v90d arms, 24 calls: the table connects 26400 on 12 of 12 with no
retrain, with B1 31.8–34.3 dB (mean 33.3). HEAD connects 24000 on 11 and
retrains once to 21600 (B1 30.7). Both arms have no bad FCS and no drops.
The probe is a 25 s LCP echo exchange, not a soak. `docs/eicon_soak_ppp.md`
has the matrix context.

## 3200 baud on the dense path (2026-11-07, default on)

Against the Eicon 7920 at 3200 baud (run 60, `docs/eicon_mlppp_20261107.md`)
B1 read 32.8 dB and we offered 26400, yet the DATA-mode reading then climbed
32.7 -> 35.5 dB within ~90 s and reached 36.8 dB by the end of a 22-minute
call. The line supports more; the deficit is the 127-tap TRN LMS solution
that 3200 baud keeps, whose outer-tap noise is the floor the 3429 refit
comment describes. B1 conditioning (11.4, 10.1.3.1), the Phase 4 TRN refit
and the DATA Mueller/Muller timing (12.5.2) were gated to 3429 only.

`ME_V34_DENSE_3200` (`v34_rx_dense_baud()`) opens the same path at 3200.
It was off by default until the live A/B below and is now on; `=0` turns it off. Loopback, A-law, no noise: B1 31.0-33.4 -> 37.0-37.8 dB, and
3200/31200 goes from 6014/721 bit errors to none (26400 and 28800 clean both
ways).

### Refit table at 3200 (2026-11-07)

`v34_rx_refit_training_rate()` now takes the baud rate and has its own 3200
table, capped at 31200 (Table 16): 31200 >= 36.6, 28800 >= 34.3,
26400 >= 31.8 dB. It only runs with `ME_V34_DENSE_3200=1`.

A first calibration on delays 0/7/23 (180 runs) put the boundaries at
36.0/34.0/31.0 dB. Auto-rate at eight delays then took 549 errors at 26400 on a
31.0 dB reading and 187 at 31200 on 36.3 dB, so the sweep was widened.

Calibration: `v34_duplex_test` 3200 baud at forced rates, one million PRBS bits
each way, both laws, delays 0/3/5/7/9/13/15/17/19/23, noise in 1 dB steps
around each boundary (460 runs, 920 receiver readings). Each receiver's
refit reading is scored against that receiver's own errors.

| rate | highest failing refit | lowest passing refit | pass rate by reading |
|---|---|---|---|
| 26400 | 31.7 dB (34 errors, once; the rest <= 31.1) | 30.5 dB | 31.0: 11/22, 31.5: 37/38, >= 32.0: 121/121 |
| 28800 | 34.2 dB | 32.2 dB | 33.5: 15/23, 34.0: 32/37, >= 34.5: 101/101 |
| 31200 | 36.5 dB | 34.8 dB | 36.0: 55/60, 36.5: 61/64, >= 37.0: 56/56 |

Each threshold sits just above the highest failing reading. The failures
just below the 31200 threshold are small (54-187 bit errors), and the
headroom is thin: the loopback with no noise reads about 37-37.8 dB.

Auto-rate A/B with the new table (`V34_DUPLEX_AUTO_RATE=1`, 3200, both laws,
delays 0/1/3/7/11/15/19/23, no noise and 24-40 dB, 144 runs per arm):

| noise | pass off / on | mean rate off -> on |
|---|---|---|
| none | 12/16 / 12/16 | 27200 -> 31200 |
| 40 dB | 13/16 / 13/16 | 26308 -> 29354 |
| 38 dB | 13/16 / 13/16 | 25477 -> 28800 |
| 36 dB | 13/16 / 13/16 | 25385 -> 28800 |
| 34 dB | 12/16 / 12/16 | 24800 -> 26400 |
| 32 dB | 13/16 / 13/16 | 24000 -> 26400 |
| 30, 28, 24 dB | identical | identical (gate is 26400 and up) |

The switch-on arm has no errors that the switch-off arm lacks. The failures
both arms share:

- **Auto-rate at 3200 does not train at delays 1 and 11**, with the switch on
  or off. The caller's receiver stops at stage 10. **Fixed 2026-11-07; it
  was not an auto-rate defect.** Over delays 0-23, forced 3200/21600 failed
  at the same delays as auto-rate: 1, 6, 11, 16 and 21. That is every delay
  that is 1 mod 5 samples, i.e. 2 symbols at 3200 baud. The forced 24000 run at
  delay 1 just happened to clear it. The cause is the caller's T/2 eye
  chooser in Phase 3. Its first 256-symbol window opens at stage entry. It
  spans the answerer's 70 ms silence, 128T of S and 16T of S-bar
  (§11.3.1.2.1), and closes about 20 ms after PP is detected (§10.1.3.6,
  §11.3.1.2.2). Plain V.34 drops a vote taken inside PP, so PP trained at
  the eye crossing: mean residual 0.569 against 0.178 at delay 0. The next
  window then moved the symbol instant onto the equalizer PP had just
  trained. TRN refine read 58% ones (91% at delay 0), and the caller never
  matched J (10,957 rejected candidates in 60 s). Fix in
  `process_primary_half_baud()`: in duplex plain V.34, before PP starts, the
  eye window is 64 symbols (as HDX already uses), so the window closes inside
  S and the instant is chosen before §11.3.1.1.2's PP training begins. No
  constants changed. Before/after over delays 0-23, both laws, 100 kbit
  each way:

  | row | before | after |
  |---|---|---|
  | 3200/31200 auto, dense off | 38/48 | 48/48 |
  | 3200/31200 auto, dense on | 38/48 | 48/48 |
  | 3200/21600 forced | 38/48 | 48/48 |
  | 3000/28800 auto | 46/48 (delay 15) | 48/48 |
  | 3429/33600, 2743/26400 auto | 48/48 each | 48/48 each |

  Auto-rate 3200 at delays 1 and 11, both laws, are now in `tests/fast.list`.

  **Follow-up, same day.** As first committed (f385dacd), the short window
  also applied to the answer modem's first PHASE3_TRAINING. That stage runs
  while the answer modem sends its own S, PP and TRN (§11.3.1.2.1-3) to a
  silent call modem, so it hears only echo and noise. At 28 dB that noise
  clears V34_EYE_MIN_MAG (mean |z| 0.13). Four 64-symbol windows flipped on
  it in 0.36 s and used up V34_EYE_MAX_FLIPS. Phase 4 TRN then had no flip
  left, read 3.2 dB and offered 7200 caller-to-answer (21600,7200 at 28 and
  30 dB, delays 0/7/15). The window now excludes
  `v34_rx_answerer_sending_own_phase3()`. Restricting it to the call modem
  instead is wrong: the answer modem receiving the caller's S and PP
  (§11.3.1.2.4-5) has the same straddle (3200/21600 A-law, delay 1: PP
  residual 0.558, 20506 errors).

  The 144-job auto-rate noise matrix (3200/31200, both laws, delays
  0/1/3/7/11/15/19/23, 1 Mbit, `ME_V34_DENSE_3200=1`):

  | noise | c5c3b4f1 | now |
  |---|---|---|
  | none to 32 dB | 12-13/16 each | 16/16 each |
  | 30 dB | 13/16 | 14/16 |
  | 28 dB | 15/16 | 16/16 |
  | 24 dB | 14/16 | 12/16 |

  No run picks 7200. Every failure that remains at 24 and 30 dB picked the
  same rate as before or one step higher, with 36-75 errors in 1 Mbit:
  - 24 dB: 16800 -> 19200 at delays 7, 11 and 19 (u-law), and A-law delay
    1, which now trains.
  - 30 dB: 21600 -> 24000 at A-law delay 15.

  The better-placed eye reads more TRN SNR and moves the offer into a rung
  whose threshold is thin. That is a 3200 refit-table calibration question
  at 19200/24000, not a wrong T/2 phase. Delay sweep 0-23, both laws, dense
  on and off: 3200/31200 auto, 3200/21600 forced, 3000/28800, 2743/26400 and
  3429/33600 are 48/48 each.
- 3200 ulaw, delay 3, 30 dB noise, 24000 caller-to-answer: 60 errors.

### Live A/B against the Eicon 7930 (2026-11-07)

`AT+MS=V34,0`, A-law, account 2905, caller to ext 7930, as run 60 (7920
itself refused every call that afternoon with Q.850 cause 34, no circuit
available). One binary, the run-60 CT117 tree plus this `v34rx.c`; arms
alternated, `ME_V34_DENSE_3200=0` vs `=1`, 14 calls.

| arm | a2c rate | B1 (dB) | refit (dB) | DATA SNR (dB) | 256 KiB down/up byte-exact |
|---|---|---|---|---|---|
| off | 26400 on 7/7 | 33.0-34.8 | - | 32.6-33.5 | 3/3 (23.1 / 27.3 kbit/s) |
| on | 31200 on 7/7 | 36.8-38.4 | 38.2-38.6 | 37.0-38.0 | 2/3 (27.3 / 27.3 kbit/s) |

c2a was 31200 on every call (projected N=13, the Diva's own choice).
In calls 1-4 the HTTP server was not running, so they grade the rate only,
but PPP reached IPCP on all eight.
The failed switch-on call lost 108 received RTP packets, about one a second
from 60 s on, with no gap in our transmit stream. DATA SNR held at
37.7 dB until the first retrain at 94 s. The other 13 calls lost no packets.
Received-RTP loss does not depend on our receiver, so that call is void
rather than a failure of the arm.

The switch is now on by default. After f385dacd (Phase 3 eye chosen on S),
the 144-run auto-rate matrix gives 16/16 in both arms at every noise level
from 32 dB up. With the switch on, the mean rate goes 27000 -> 31200 with no
noise, 25425 -> 28800 at 36 dB, and 24000 -> 26400 at 32 dB. Results at 30 dB
and below are identical in both arms. Auto-rate 3200 rows (31200 clean, 38 dB
-> 28800, 34 dB -> 26400, both laws) are in `tests/fast.list`.

Below 32 dB both arms are identical, so the switch is not involved. The 7200
picks that f385dacd caused there were fixed by 30b7b923 (above). What remains
at 24 and 30 dB is 36-75 error bursts at 19200/24000. Those rates are below the
26400 gate, so they come from the live TRN table (`v34_rx_training_rate()`),
not the dense path.

## B1 conditioning at every dense rate, not only 26400 and up (2026-11-07)

Win95 modems on the Cisco FXS ports (v90ras rig, 3200 baud) decoded 19200
and 21600 white from the first DATA symbol: 0.66 from the grid, 19.2 dB,
with B1 correlating at 0.997 and the right Table 10 parameters (19200: b=48,
K=28, q=1, M=14 expanded). Not the mapper, the echo canceller or precoding (we
send MP0, the peer's MP1 coefficients are zero). B1's own symbols on the data
scale sat 0.476 from the grid (about 22 dB) while the Phase 4 TRN refit read
31.4 dB on the same call. Below 26400, `v34_rx_b1_batch_eq_enabled()` handed
DATA the unrefitted 127-tap LMS taps, and the decision-directed loops ran away
from that 22 dB start. The 26400 floor was never measured; the 2026-10-16
change above only left lower rates untested.

Gate now: every duplex rate on the dense bauds (3429, and 3200 while
`ME_V34_DENSE_3200` is on). DATA grid distance on the recorded live calls,
before and after:

| call | rate | before | after |
|---|---|---|---|
| 22:04 | 19200 | 0.663, 19.2 dB | 0.062, 29.1 dB |
| 21:47 | 21600 | 0.641, 19.4 dB | 0.072, 28.4 dB |
| 19:4x (b0) | 21600 | 0.496, 22.2 dB | 0.064, 31.2 dB |
| m0 | 21600 | 0.097 then 0.470 | 0.040 then 0.164 |
| t2 | 7200 | 0.008 | 0.003 |

Loopback (`v34_duplex_test`, u-law, 3200 and 3429, 9600-24000, noise none/32/
28/26/24 dB, delays 0/3/7/23, 100000 payload bits per direction): clean runs
173/200 -> 188/200, no cell worse. Gains are at 21600/24 dB, 24000/28 dB
(3200), 21600/24-26 dB and 24000/26 dB (3429).

The Phase 4 rate ask still uses the live TRN reading below 26400, because the
refit table (`v34_rx_refit_training_rate()`) is only calibrated there. It
under-asks (19200 on a line DATA then reads 29 dB) but never over-asks.
Extending the table is open.

### The gate missed V.90 calls that fell back to V.34 (f938b387, 2026-11-08)

`v34_rx_b1_batch_eq_enabled()` and `v34_rx_phase4_trn_refit_enabled()`
tested `!v90_mode`. When the analogue modem answers our V.90 offer with a
Table 11 INFO1a (V.90 9.2.1.1.8), the receiver keeps `v90_mode` and sets
`v90_v34_fallback`, so the fallback ran DATA on the unrefitted LMS taps,
the failure above. Once v90ras offered V.90 again, every fallback against
the Win95 modems decoded white: 0.65-0.68 from the grid, 21-22 dB. That held
at 28800 and 31200 on entry, and at 21600 after our 11.6 (lines 0 and 2,
14:42-14:46). Plain V.34 calls on the same lines read 0.006. The gate now
also covers `v90_v34_fallback`, the test the other plain-V.34 sites already
use. The rate tables still test `v90_mode` alone. The engine replay of the
14:42 tap cannot check this: its Phase 3 fails where the live one succeeded.
Live at 15:02, the first fallback after the fix (line 1, 31200 then 11.6 to
28800) decoded at 0.088-0.12 from the grid, 35-36 dB, where before it was
0.65-0.68.

## Data-mode SNR thresholds and the 11.6 fall-forward (2026-11-09)

**Why.** Nothing ever renegotiated a V.34 call *up*. The first rate comes from
the Phase-4 TRN measurement, and the B1 check and loss paths only lower it. On
the rig/v90ras Win95 lines TRN read 32.0-32.3 dB on the refit (26400 at 3200
baud; 27 dB, 19200, on the live taps) while the data mode that followed read
36 dB at 0.011 from the grid. The TRN taps do not see what the
decision-directed data-mode equalizer does, so every call ran below what the
line carried.

**The reading.** `v34_get_data_snr_db()` is the data mode's own receive SNR
(mean squared target point over mean squared distance from the odd-integer
grid, the same quantity as the 4096-symbol "Rx - DATA: ... receive SNR" log
line), kept as a ~4096-symbol running average and reset at every DATA entry.
It is **independent of the rate being run**: at 3200 baud the median per
injected-noise level agrees within 0.1 dB from 14400 to 31200 wherever the
rate decodes, so a reading taken at a low rate predicts a higher one. It
saturates near 37 dB (this receiver's floor on a clean line).

**Calibration.** `v34_duplex_test` now prints that reading per side. Sweep:
every rate from 9600 to each baud's maximum at 2400/3000/3200/3429, injected
noise 20-46 dB in 1 dB steps, delays 0/7/23, both laws, 1M PRBS bits each way
(`V34_DUPLEX_PAYLOAD=1000000 V34_DUPLEX_BLOCKS=4500`): 5832 runs, 648
readings per cell. Each threshold is 0.1 dB above the highest reading with
any bit error (`v34_data_snr_need_db[]` in v34rx.c):

| baud | 14400 | 16800 | 19200 | 21600 | 24000 | 26400 | 28800 | 31200 | 33600 |
|---|---|---|---|---|---|---|---|---|---|
| 2400 | 22.7 | 27.0 | 29.5 | 33.7 | | | | | |
| 3000 | 19.7 | 21.8 | 23.8 | 26.4 | 30.0 | 32.9 | 34.7 | | |
| 3200 | 20.5 | 20.7 | 23.4 | 24.7 | 27.4 | 30.0 | 33.6 | 35.9 | |
| 3429 | 20.2 | 20.1 | 22.2 | 23.4 | 26.1 | 28.8 | 31.2 | 33.3 | 36.0 |

(3429 also has 12000 at 20.2.) 9600/12000 elsewhere never completed 1M bits
inside the run, so they are uncalibrated and never asked. Against the Phase-4
refit table above (3200: 26400 at 31.8, 28800 at 34.3, 31200 at 36.6), the
data-mode reading needs 1.8-0.7 dB less for the same rate *and* reads about
4 dB higher on the Win95 lines.

**Fall-forward** (`ME_V34_FALL_FORWARD=1`, default 0, on in rig/v90ras). Once
V.42 detection is over and 8 s into data, if the reading less 0.5 dB has
supported a higher rate for 3 s, open an 11.6 asking that rate for our
receive direction. `v34_set_mp_rx_data_rate()` puts it in the MP in place of
the INFO1 projection and the TRN reading (which would cap it again); the rate
policy and +MS still apply. The new rate is a probe: confirmed when its own
data mode reads at least its threshold less 0.5 dB; on a lower reading it
steps back by 11.6, and on a loss, a retrain or a different settled rate it
counts as failed. A failure makes one N below it the call's ceiling. At most
3 attempts, 20 s apart.

Engine pair, clean line, first MP held at 14400 by `ME_V34_TEST_FIRST_MP_BPS`
(fast.list): caller 14400 -> 26400 (32.4 dB) -> 31200 (37.6 dB), answerer
14400 -> 31200, both confirmed, LAPM kept, no retrain. On the Win95 lines
(36 dB) the table gives 28800 at 3200 baud; 31200 needs 36.4 with the margin.
**Not yet tried live.** The failure path (a probe that does not hold) has not
been exercised: a clean pair carries every rate.

## Rate control both ways, and answering the peer's 11.6 (2026-11-09)

The data mode is the only measurement of the receiver we keep using, so it now
drives V.34 rates in both directions, and the controller is on by default
(`ME_V34_FALL_FORWARD`, docs/env_knobs.md).

- **Answering the peer's 11.6 (11.6.1.2.2).** Our MP's receive rate came
  from the renegotiation's own TRN: at most 2000 ms, 4-point. On the v90ras
  Win95 modems (2026-11-07 21:13) it read 3.0 dB on a line whose data mode
  read 25.7-26.2 dB, so we asked 7200, the peer went quiet in MP and the call
  fell to an 11.5 retrain. We now ask the data-mode SNR's rate: never below
  the current rate while the data mode supports it, and above it only as a
  fall-forward probe. Engine pair from 14400: asks 24000 at 28.4 dB,
  confirmed at 37.5 dB.
- **Fall-back.** A data mode reading more than 1.0 dB below its rate's
  threshold for 2 s steps down by 11.6 while it still decodes, instead of
  riding into errors and a retrain. The 1.0 dB down and 0.5 dB up margins give
  1.5 dB of hysteresis. Engine pair with 80 RMS noise on the far transmitter:
  32.0 dB at 31200 (needs 35.9) settles at 26400 with no retrain. Above about
  150 RMS the data mode stops decoding first, and the existing loss back-off
  takes over (26400 asked, 19200 negotiated, fall-forward to 21600 confirmed).
- **Peers without 11.6.** The first of our 11.6s that runs into the 11.6.2
  timeout costs one retrain (the RasFinder, rf-tower-fb-11/-13), then we
  start no more 11.6s on that call.
- **11.6.2 timeout.** It now uses the round trip Phase 2 measured, two of them
  for the initiator and three for the responder, instead of a fixed 250 ms.

### B1 seeds the fall-forward; bundle members renegotiate (2026-11-09)

- **B1 seeds the fall-forward.** B1 reads the same line moments after
  training, and reads it like the data mode does (36.9 dB where the first MP
  asked 14400), so a B1 rate above the negotiated one goes to the
  fall-forward. It opens that rate by 11.6 as soon as V.42 detection is over,
  not after the data mode's own 8 s wait and 3 s hold. Engine pair from 14400:
  31200 asked 0.6 s into data and confirmed at 37.8 dB 7 s later.
  The B1 step-down now goes by 11.6 too (`ME_V34_B1_RENEG=1`), unless the peer
  has already shown it ignores 11.6.
- **Bundle members renegotiate before they hang up.** A member that stops
  decoding gets one 11.6 (about 2 s, link kept) before
  `ME_V34_LOSS_HANGUP_AFTER_MS` hangs it up. It is hung up if that 11.6
  produces no E, or if the loss comes back within 30 s. A peer 11.5 retrain
  still hangs up. Engine pair with another line busy and 150 RMS noise:
  31200 lost, one 11.6 to 19200, fall-forward to 21600 confirmed, call kept.
  Against a peer that ignores 11.6 the member is hung up at the 11.6.2
  timeout instead of retraining.

## TRN rate tables for 2400-3000 baud (2026-11-09)

`v34_rx_training_rate()` had calibrated tables only for 3200 and 3429 baud. At
2400, 2743, 2800 and 3000 baud it used the `(SNR+13)/6` formula, which is wrong
in both directions. Forced rates in `v34_duplex_test`, 1M PRBS bits each way,
both laws, delays 0/7/23, injected noise 8-44 dB (2400 runs; each direction is
scored on its own receiver's TRN reading). Some examples:

| baud/rate | formula offers from | highest failing TRN | new threshold |
|---|---|---|---|
| 2400/9600 | 11.0 dB | 17.8 | 17.9 |
| 2400/12000 | 17.0 | 19.9 | 20.0 |
| 2743/12000 | 13.2 | 18.8 | 18.9 |
| 2400/19200 | 35.0 | 29.8 | 29.9 |
| 2400/21600 | 41.0 | 33.5 | 33.6 |
| 3000/24000 | 35.0 | 30.2 | 30.3 |

Each threshold is 0.1 dB above the highest failing reading, made
non-decreasing in rate, with a further 0.5 dB asked at run time
(`V34_TRN_RATE_MARGIN_DB`). The margin is there because, out of sample, 8 of 112
automatic-rate calls read within 0.2 dB above a bare threshold and had errors.

Scored on 384 automatic-rate calls that were not in the calibration set
(delays 1/4/11/17, odd noise levels 15-37 dB, both laws):

| | old formula | new tables |
|---|---|---|
| calls with any bit error | 101 | 30 |
| calls above 1% BER | 36 | 5 |
| mean rate, all | 16344 | 16356 |
| mean rate, >= 29 dB injected | 18975 | 20775 |

The new `v34_get_mp_trn_snr_db()` returns the reading MP was chosen on, and
`v34_duplex_test` prints it.

Weaknesses this exposed, all still open:
- **TRN SNR predicts data-mode errors only loosely at low SNR.** The 30
  remaining bad calls are mostly 24-900 errors per 1M, but 2743/9600 at a
  17.6-17.9 dB reading ran at 6-8% BER on some delays and clean on others.
  The outcome swings with channel delay at the same reading.
- ~~**2400 bit/s is broken.**~~ Fixed the same day: those 1M-bit runs (417 s
  at 2400 bit/s) outlasted the data-mode timing collapse in the next section.
  2400 bit/s is now the floor at 2400 baud.
- **The receiver is weak at low SNR.** 2400/7200 (3 bits a symbol) runs at
  about 15% BER at a 13 dB reading.
- **The top rates come out white:** 2743/24000-26400, 2800/26400 and
  3000/28800 run at about 47% errors even at 44 dB, and 3000/9600 fails
  up to 18.4 dB where 12000 is clean from 16.8. None of these is offered.
  (3000/9600: fixed by the timing steer below, and now offered.)

**Recalibrated after the timing fix (2026-11-09):** with the collapse gone,
spot checks 2 dB under each low-rate threshold still failed, except at 9600.
The same method (1M bits, delays 0/7/23, both laws, 12-17 dB injected) moves:
- 2800/9600 from 18.6 to 15.8 dB (highest failing reading 15.7).
- 3000/9600 into the table at 14.4 dB (highest failing reading 14.3).

On 24 automatic-rate calls at delays 1/11 that were not in the calibration
set, there were no errors. 2800 now asks 9600 from a 16.6 dB reading (it
used to stay at 7200 until 19.1), and 3000 asks 9600 at 15.4. 2400/7200 is
clean at a 14.6 dB reading and runs at 0.1-0.3% at 13, where it used to run
at about 15%.

## Data-mode timing steer: the main tap, not the energy centroid (2026-11-09)

The DATA timing steer (`v34rx_data.c`, from the RasFinder section above) held
the equalizer's tap-energy centroid still. On a noisy line that is not a
timing measure. A T/2 fractionally spaced equalizer has a null space: the band
above the symbol rate's Nyquist edge carries no signal, so noise random-walks
the tap tails there without changing the output. The centroid follows that
walk and the steer chases it as timing error. At 3000/9600, 20 dB, 0 ppm the
centroid went 63.0 -> 66.0 taps in 128 s, `timing_corr` reached 4600 with no
clock offset at all, and the receiver went white once the main tap reached the
span edge. It collapses after minutes, not seconds, so only long runs show it.
The 1M-bit calibration runs at 2400 bit/s were 417 s, which is where "2400
bit/s is broken" came from.

Turning the steer off fixes 0 ppm but loses +/-20 ppm, and reversing its sign
does the opposite, so the steer is right and the measure is wrong. A 1e-5 DATA
tap leak bounded the walk but moved the centroid ~30 taps and broke the high
rates.

**Fix:**
- **What it steers on.** At low rates the steer holds the interpolated main tap
  (`v34_rx_tap_peak()`), which only moves when the sampling instant does.
  `v34_rx_steer_on_peak()` uses it below 6.5 bits a symbol at 2400-3000 baud
  (14400 and below at 2400, 19200 and below at 3000), and the centroid
  everywhere else. Neither measure is right everywhere:
  - The peak lost 2400 baud at 16800-21600 on clean lines (delay 13, both
    directions), where the centroid was clean.
  - At 3429 half duplex the peak walks the wrong way: `v34_hdx_test` 3429 9600
    A-law, peak 62.77 -> 61.60, centroid 63.38 -> 67.02, 917 errors.
  - The noise that drives the wander is also what limits the rate, so bits a
    symbol separates the two.
- **Integral path.** The steer is now proportional plus integral (0.25 per
  update). Proportional alone sits off the reference by the clock offset's
  worth of error, 0.1 tap (1/20 symbol) at 20 ppm and 3000 baud, which costs a
  26400 eye. Gains of 0.05 and 1.0 both lost more calls.
- **Peak outliers.** A peak reading more than one tap off the reference is
  ignored. The peak can hop to a spurious tap for one reading (20.9 and 7.8
  against 63.0 at 2400/7200, 18 dB, -20 ppm), and one such reading through
  the integral reversed the steer.

**Scored** with `v34_duplex_test` on 20 configurations: 2400-3429 baud,
2400-28800 bit/s, 16-50 dB, -20/0/+10/+20 ppm, delays 0-13, 150-450 s each.

| | runs clean both ways |
|---|---|
| centroid steer (HEAD) | 10/20 |
| new steer | 20/20 |

The old steer lost every 450 s 2400-baud run (2400-9600 bit/s at 16-22 dB) and
3000/14400 at 24 dB +20 ppm. 2400/2400 is now clean on 1M bits each way at
every reading down to 9.3 dB (8 dB injected, delays 0/7/23). It is the floor
of the 2400-baud rate table (`v34_rx_training_rate()`): automatic rate picks
it per direction below 4800's threshold (10 dB injected -> 2400/2400).

Regression rows:
- `tests/slow.list`: 2400/2400 at 18 dB, 2400/7200 at 18 dB -20 ppm, and
  3000/9600 at 22 dB -20 ppm. Each failed both directions on the old steer.
- `tests/fast.list`: the 10 dB automatic-rate row.

**Still open:**
- ~~2743/21600 at 42 dB loses delays 5 and 13 on either measure.~~ That was
  the Godard loop (next section).
- ~~`v90_engine_replay` of `rf-bbs-2` no longer reaches data mode.~~
  Restored 2026-11-18; the cause was not the 11.5/11.6 changes (next
  section).

## The Godard loop is out of DATA on the plain V.34 path (2026-11-09)

**Symptom.** 2743/21600 at 42 dB ran 63 s at 0.06 from the grid and then went
white in about 200 symbols, and stayed white. A 16-symbol trace showed the
cause:
- Carrier phase, AGC, scale and the taps all held steady.
- Only the timing correction moved: single steps from 47 to 68 in ~200
  symbols (0.11 sample), starting while the error was still normal.
- These were Godard band-edge steps (`pri_symbol_sync()`). The data-mode
  timing steer moves at most 8 per 256 symbols, and the M&M loop is off on
  this path.
- After the steps, the error passed twice its baseline. The DD-LMS then
  froze on its health gate, and the steer, measuring frozen taps, could not
  see the timing error. Nothing was left to bring it back.

**Fix.** In DATA on the plain V.34 T/2 path (`v34_rx_t2_data_path()`), Godard
no longer runs; the steer tracks the clock (`v34_data_godard_yields()`).
`ME_V34_DATA_GODARD=1` puts it back. The RasFinder work had already found that
it made one correction in 24 s live, and that freezing it changed nothing.

**Results**, `v34_duplex_test`, 150 s runs:

| runs | Godard on | Godard off |
|---|---|---|
| 8 cases: 2400-3000 baud, 9600-26400, -20..+20 ppm | 3/8 clean | 8/8 |
| the 20-case timing matrix above, plus 6 high-rate cases | - | 26/26 |

The rates that were "white even at 44 dB" in the TRN tables section are clean
at 50 dB on delays 0/7/13 over 60 s, 12/12: 2743/24000, 2743/26400,
2800/26400 and 3000/28800. Their ceiling was this runaway, not the channel.
They were then calibrated (1M bits, delays 0/7/23, both laws, 29-44 dB
injected):

| rate | highest failing reading | clean readings above it | result |
|---|---|---|---|
| 2743/24000 | 32.6 dB | 54 | in the table at 32.7 |
| 2800/26400 | 34.8 dB | 17 | in the table at 34.9 |
| 2743/26400 | | 5 | left out |
| 3000/28800 | | 3 | left out |

The two left out still carry 30-3700 errors per million at 44 dB, where the
TRN reading tops out near 35 dB. That is the G.711 ceiling. On 12
automatic-rate calls at delays 1/11 that were not in the calibration set,
there were no errors: 2743 asks 24000 from a 33.2 dB reading, and 2800 asks
26400 at 35.5.

Regression row in `tests/slow.list`: 2743/21600 at 42 dB, delay 5.

## rf-bbs-2 replay restored; the Phase 4 TRN coherence gate failed a retrain (2026-11-18)

The replay had three problems. Two were in how it was run, one is in the receiver.

- **Run it at the call's own profile.** The call ran 3200/31200 with no 3429
  row in INFO1c. The default is now 3429/33600, so a default replay sends a
  different INFO1c and is invalid from Phase 2. Use `ME_V34_BAUD=3200
  ME_V34_BPS=31200`.
- **Use `--sync --echo-ref`.** Without `--echo-ref` the line canceller
  cancels the replay's transmit, not the echo in the tap. The startup Phase 4
  TRN then reads 17.1 dB, against 33.3 dB with it. Under zsh a quoted
  `"--sync --echo-ref"` is passed as ONE argument and ignored, so check for
  the `echo reference` line in the log.
- **Our MP must match the recording.** Today's rate policy asks 28800 where
  the live call asked 24000, and the recorded peer sends 24000 whatever the
  replay asks. `--at "AT+MS=V34,1,2400,31200,2400,24000"` caps the receive
  direction at the live rate. +MS is a ceiling, not a floor.

**The receiver defect: the Phase 4 TRN coherence gate (a0f2450b,
`ME_V34_P4_TRN_COH`, 0.35).** Bisected over 721 commits, 5ee34af0 (good)
to a2224ae0 (bad), first bad is a0f2450b. The call's 11.5 retrain starts
Phase 4 TRN from a worse Phase 3 solution than startup (Phase 3 TRN distance
0.339 vs 0.280; output level 0.45-1.9 in the first symbols). Coherence peaks
at 0.58, so DD-LMS starts at symbol 256. It dips to 0.32 at symbol 384 while
DD is still converging. The gate then hands the taps back to blind CMA, and
TRN ends at 4.6 dB. With the gate off, the same TRN reads 33.4 dB. Data mode
then runs at 24000, 0.033-0.042 from the grid (live: 0.08).

Three fixes were tried. Each restored this replay or kept the gate's rows,
never both:

| change | rf-bbs-2 retrain TRN | gated fast rows |
|---|---|---|
| gate off (`ME_V34_P4_TRN_COH=0`) | 33.4 dB | 8 rows fail (mostly 3429 baud) |
| latch open once DD starts | 33.4 dB | 5 rows fail (e.g. 3000/9600 u-law, caller TRN 3.2 dB) |
| hysteresis: close at 0.5/0.7/0.85 of the gate | 3.9-4.1 dB | pass |
| differential coherence z^4[n]*conj(z^4[n-1]) | 5.2 dB | pass |

The z^4 phase does turn (17 -> 141 degrees over 600 symbols), but even the
rotation-invariant measure stays at 0.1-0.4 for most of that TRN. No
coherence threshold separates "poor but DD recovers it" here from "unlocked"
on the duplex rows -- but the coherence DD has reached does, below. The retrain also carries a stale
PP-residual accumulator (`phase3_pp_resid_*`, diagnostic only: 464 bauds
reported for a 232-baud PP).

**Fixed (same day): a coherence latch.** The two cases differ in how coherent
the decisions are once DD-LMS is running. On `v34_duplex_test 3000 9600
ulaw`, the row the plain latch broke, the caller opens the gate at 0.31-0.40.
DD-LMS on those decisions diverges (to 0.05), while CMA, with the gate shut,
reaches lock by TRN symbol 1300. rf-bbs-2's retrain is already at 0.58 when
DD starts. So the gate still decides at 0.35, symbol by symbol, but once
DD-LMS has run at coherence >= `ME_V34_P4_TRN_COH_LATCH` (0.5) it keeps the
taps to the end of the segment (`phase4_trn_dd_latched`, reset per segment
in `v34_rx_phase4_trn_hyp_reset()`). The usable range is narrow: 0.45 loses
the 33 dB automatic-rate 3429 u-law row, and 0.6 loses the replay. 0.5 is
its middle.
- rf-bbs-2 retrain TRN 4.6 -> 33.4 dB; data mode at 24000, 0.033-0.042 from
  the grid.
- `make test-fast` 747/747.
- 3000/28800 u-law at 20 dB echo, delays 0-29: 30/30, as before.
- 256-run matrix (2743-3429 baud, two rates each, both laws, delays 0-15):
  256/256 before and after.
- Synthetic channels only; no live call has met an 11.5 retrain on this
  build.

Regression row in `tests/fast.list` (1.7 s), now on default settings: the
replay must enter data at 24000 and hold the first 12 reports under 0.1 from
the grid. It fails without the latch.


## 3429 baud vs slmodemd, the Diva and the USR Courier (2026-11-18)

**Our 3429 receiver is not the limit against any of the three.**

- **slmodemd:** 3429/33600 both ways, 0 lines lost; our receive sits 0.13 from
  the grid. As call modem our MP carried slmodemd's INFO1a projection (21600)
  as the c2a maximum (`v34_tx_get_mp_rates_measured`), so our transmit stayed
  at 21600 although slmodemd's MP allows 33600. Live A/B with
  `ME_V34_MP_C2A_NO_PROJECTION=1`, arms alternated: 33600/33600 on 3/3 calls
  with 0 lines lost, against 33600/21600 on 3/3 without it. The projection is
  conservative for that peer. (Superseded 2026-11-30: dropping the projection
  for our transmit direction is now the default in both roles; see "Our
  transmit rate is the peer's MP" below.)
- **Diva 7930/7920:** we offer 3429 (N=14) in INFO1c, and our L2 probe is flat
  to 0.1 dB from 150 to 3750 Hz. The card picks 3200 in its INFO1a anyway.
- **USR Courier (V.Everything 4.03d, FXS 7800, rig on this Mac):** trains 3429
  at 26400-28800 c2a with our receive 0.02-0.08 from the grid (35.5 dB). What
  costs the calls is **§11.6**: our B1 rate check opens an 11.6 within 0.5 s
  of data, and the Courier answers with S, S-bar and MP and **no TRN**. After
  our 1000 ms of TRN it never acknowledged our MP: 2.3 s of its MP frames in
  the tap, bit 33 clear on every one (descrambled offline from the replay,
  which is faithful through the 11.6). It then retrains (11.5), usually ending
  at 2400 baud. With MP straight after S-bar (`V34_TEST_RENEG_NO_TRN=answer`)
  it acknowledged and the call held 3429 (0.017 from the grid). It needs MP
  immediately: cutting our TRN once its no-TRN MP had arrived (about 520 ms
  of TRN) still failed. It behaves the same as the responder: when it opens
  an 11.6 to step back up and we answer with 1000 ms of TRN, it retrains.
- **The conflict:** our own engine needs the TRN. With the initiator's TRN at
  0, the engine-pair bundle-loss row (`fast.list` "one §11.6 before hanging
  up") renegotiates, decodes for about 2 s at 0.12 from the grid, then both
  directions go white (0.55-0.66) and it hangs up; with 1000 ms it holds.
  So "no TRN when we initiate" fixed the Courier but broke our own recovery.
  **Why, and fixed (same day):** two defects of ours, not the missing TRN.
  (1) The Phase 4 TRN SNR ring was never emptied, so an 11.6 (or 11.5)
  without fresh TRN built MP's receive rate from the FIRST training's
  reading: the row re-asked 31200 from a 37.9 dB measured 10 s earlier, on a
  line then good for 21600. Now emptied whenever a Phase 4 receiver is
  conditioned. (2) The bundle-loss 11.6 called the receive-rate back-off
  AFTER starting the renegotiation, which had already cleared the
  negotiated rates it steps from, so the back-off never ran. Now before.
  With both, the row passes with and without `V34_TEST_RENEG_NO_TRN=caller`.
- **Shipped:** as initiator we send MP straight after S-bar
  (`ME_V34_RENEG_INIT_TRN_MS`, default 0); as responder we keep 1000 ms of
  TRN unless the initiator went from S-bar straight to MP, in which case our
  TRN ends at the receiver's no-TRN verdict (512T, about 110 ms of TRN).
  Courier, 5 calls: all at 3429, 3 clean (40/40 lines each way) with every
  11.6 completing both ways; before, the Courier fell back to an 11.5
  retrain on 4 of 5 (and 3 of 4) calls. Fast 747/747, slow 25/26 (the
  known x2 slow.list:67).
- **The step-downs are our fall-forward probe (2026-11-18, later).** About
  10 s into data the Courier opens an 11.6; our answer turns a 35-36 dB
  data-mode reading into a probe and asks 31200 for our receive direction.
  From the Courier, 31200 at 3429 decodes WHITE at once (0.66-0.68) every
  time it has been negotiated (nr-2, lt-notrack-1/2, rn calls), not
  marginally; the back-off 11.6 that follows ends in Courier retrains. The
  same probe passes in an engine pair at 3429 (31200 confirmed at 37.2 dB,
  with and without TRN), our 3429/31200 mapping matches the 1996 Table 10
  (K=29, M=13/15), and 33600 at 3429 decodes from slmodemd -- so why the
  Courier's 31200 is white is NOT known. With `ME_V34_FALL_FORWARD=0`: 3 of 3
  Courier calls clean (40/40 lines, 0 Blers, 0.04-0.08 from the grid). The
  Courier's own 9.9 dB SNR / 115 Blers call (nr-1) was the echo canceller's
  one-round-trip jump instead (below); its "Recv level" bimodality
  (-14.5/-17.7 dBm) is not ours: our TX tap reads -5.0 dBm0 in every call.
- **Still open on the Courier:** (a) one call had four Courier-opened 11.6s
  about 3 s apart, every one completing, its receive rate stepping down to
  9600: its receiver dislikes our transmit after them. (b) Our responder's
  "fall-forward probe" asked 31200 on a 35.3 dB reading, went white, and the
  Courier retrained.
- **Separate suspect:** the line echo canceller's tracker moved its bulk delay
  by about one round trip (+137 to +147 ms, 974 -> ~2100 samples) in most
  Courier calls, and in two of them our distance to grid rose right after it
  (0.117 -> 0.53 -> white; 0.067 -> 0.23). Calls with `ME_LEC_NO_TRACK=1`
  held 0.04, but the Courier's retrains, not ours, decided those calls, so
  this is not proven.

Rig: `tools/soak/courier_serial_call.py <name> --env MODE=v34 --env
'SRV_INIT=ATE0;AT+MS=V34;ATS0=1'` (pyserial venv). The Mac replay of a
Courier tap is faithful through Phase 4 and the 11.6 but not in data mode.

### Why the Courier's 31200 went white: the clock loop restarted at zero (2026-11-18)

Not SNR. On tk-5, after the Courier's 11.6, 31200 started 0.20 from the grid
(the 26400 eye of 0.045 scaled to the denser lattice) and went white (0.66)
within 400 symbols. It did so with no rotation (under 0.5 degrees per 32
symbols), with gain held to within 1%, and the same with data-mode DD-LMS
frozen. The replay reproduces it exactly.

The cause was the data-mode Mueller-Muller loop. Its frequency term had settled
at 0.0358 (1/192-sample steps per symbol, about 80 ppm: the Courier's clock
against ours), and every DATA entry reset it to 0. From zero it takes about
20 s to relearn, and 26400 rides out the walk while 31200 does not.

`v34rx_data.c` now carries the term, settled (4096 symbols) and learned while
decoding (EMA below half of `V34_DATA_LOST_ERR`), into each later data mode of
the call, scaled by the ratio of baud rates.

- **Replay:** 31200 holds at 0.12-0.14 and is confirmed.
- **Live, with `ME_LEC_NO_TRACK=1`:** 31200 confirmed on 2 of 3 calls (35.6 and
  35.2 dB; the Courier's ATI6 reads 21600/31200).
- **Third call:** lost 31200 after 1.6 s; its 11.6 came only 10 s into the data
  mode, before the loop had settled.

**Still open:** with tracking on, the line echo canceller's tracker makes a
false ~+140 ms jump on this rig (1054 -> about 2180 samples). It happens:

- during or just after an 11.6 on 2 of 3 calls;
- with a 2 s hold-off on each data entry, 2 s into the FIRST data mode on 3 of
  3 calls.

It is therefore not caused by the 11.6, and gating the tracker around the 11.6
does not remove it. The receiver then sits at about 28 dB, which is enough for
26400 but not for 31200. That jump, not the receiver, now caps this rig.

### The tracker was blind below a 150 ms bulk delay (2026-11-18, fixed)

`track_predict` ran the predicted echo 1200 samples (the search range) ahead of
the received index. Each prediction was made once, at the first chance, and
kept. With a bulk delay under that range, the transmitted samples it needed did
not exist yet, so every prediction read zeros.

- **What the tracker saw:** in the tf-4 replay, 0 of 2401 lags held a
  prediction in steady state. It correlated against a 302-sample leftover from
  arming, which produced a "29.8 sigma" peak at +1129.
- **What the taps show:** a 64-tap least-squares fit of our transmission
  against the received tap explains nothing above chance (-21 dB) at that lag,
  or at any other lag.
- **Why it hid:** the RasFinder's 238 ms delay was above the range, and
  `v34_line_ec_test`'s long-delay cases are too. Its short-delay case only
  passed through stale ring slots.

Fix (`v34_line_ec.c`):

- Predict only up to the transmitted horizon, and search only the lags that
  can be predicted.
- A move must be seen again in a window that shares no samples with the first.
  Without this, transient +52 ms peaks still moved the delay on 2 of 4 calls.
- A real move is now followed about 1 s later than before (1.74 s against
  0.74 s in the unit test).

Live against the Courier with tracking on, 31200 was confirmed on all 4 calls
that reached data (35.0-35.1 dB; ATI6 reads 21600/31200), with no echo moves.
The fifth call stalled in Phase 3 after our J, which is the separate, earlier
problem.

### The Courier's Phase 3 stall after our J: PP conditioning ran into TRN (2026-11-18, fixed)

On 3 of 9 calls the Courier never got past Phase 3 (tk-1..3, tr-1, tr-8): our
receiver found the Courier's S, but its Phase 3 TRN decoded 54-60% ones (white)
and J was never found.

The cause is the equalizer's supervised conditioning on PP. It runs 232 bauds
from the PP lock. PP lasts 288T (§10.1.3.6), so this assumes the lock comes
early in PP.

- **tr-8:** the lock came 139 bauds after we started looking. The 8-baud
  residual settled at 0.25, then rose to 1.1-1.5 from conditioning baud 192:
  PP had ended and the window was training on TRN. The window's mean residual
  was 0.69, against 0.20 on calls that connect.
- **Why trimming by the lock time is wrong:** the V.90 receiver's onset trim
  was the obvious fix, but our S detection lands anywhere in the far S, so the
  lock time cannot say where PP began. Trimming broke
  `v34_duplex_test 3000 9600` at delay 7 (slow.list:85): it locks just as late,
  yet its PP starts late and needs all 232 bauds.

Fix (`v34rx.c`, plain V.34 only): detect the end of PP instead. Two 8-baud
blocks in a row above max(0.5, 3x the best block), from baud 128 on, end the
conditioning on the taps from before the first of them.

- **Replays:** tr-8 and tr-1 stop at bauds 208/200 and confirm the Courier's
  J. tr-9 and the duplex row never trigger, so they are unchanged.
- **Live:** 10 of 10 Courier calls reached data, 7 at 31200 within a 30 s
  hold; before the fix, 3 of 9 calls stalled. The "PP ended" line is
  flow-level, so the live logs do not show which calls it fired on.
- **Tests:** fast tier 747/747; slow tier 25/26, only the known x2 row failing.


## Our transmit rate is the peer's MP, not its Phase 2 projection (2026-11-30)

Each V.34 direction runs at the lower of the two MPs' rates (10.1.3.9). For
the direction we transmit, the far end's MP is its receiver's own reading after
Phase 4 TRN. Its Phase 2 INFO1 projection (INFO1c to us as answerer, INFO1a to
us as caller) is an earlier tone-probe guess at the same thing. Our MP repeated
that guess, so the guess overrode the measurement. Offline, with six vendor
modems in both roles (D-Modem harness, 2 calls per arm, 2026-11-30):

| our transmit to | MP from projection | peer's MP decides |
|---|---|---|
| Agere, it calls us | 12000 | 24000-28800 |
| Broadcom, it calls us | 16800 | 31200 |
| ESS, HSF, Intel, they call us | 28800 | 33600 |
| ESS, HSF, we call | 28800 | 33600 |
| SmartLink, we call | 21600 | 33600 |

Every call in both arms was data-exact. We now offer our configured ceiling
(AT+MS still caps it) for our transmit direction and let the receiver's MP set
the rate; `ME_V34_MP_TX_PROJECTION=1` restores the projection. Our receive
direction is unchanged, still capped by our own Phase 4 TRN measurement. The
V.90 fallback path keeps its own rule. The D-Modem matrix (now 33 rows, with
the six "peer calls us in V.34" rows) is exact 33/33.

## All six symbol rates and the lower-rate TRN ceilings (2026-12-04)

The duplex harness now checks the negotiated symbol rates separately
from the MP bit rates. On the clean bearer, all 48 combinations of
the six V.34 symbol rates, both G.711 laws, and delays of 0, 1, 7 and
23 samples delivered at least one million error-free bits each way
at the Table 8 maxima. The production engine pair also exchanged
payload at all six symbol rates in both laws (12/12 calls).

The automatic selector still omitted 2743/26400 and 3000/28800.
The forced-rate calibration in both laws found failures through
35.3 and 35.0 dB TRN respectively, with 20 and 9 clean receive
directions above those readings. The new thresholds apply the
existing 0.5 dB margin and require 35.9 and 35.6 dB respectively
(V.34 §11.4). In 196 automatic-rate A/B calls using varied noise,
delays and a separate holdout seed, both versions carried at least
one million exact bits in each direction. The revised selector
reached 26400 bit/s in 27 directions at 2743 baud and 28800 bit/s
in six directions at 3000 baud. The old selector reached neither
maximum. Both directions reached 26400 in five 2743-baud calls.
At 3000 baud the two receivers still made independent decisions.

Independent D-Modem firmware callers exercised the production engine
over simulated u-law on a native Linux build. Agere and ESS both
negotiated the requested symbol rate in each direction at all six
rates and carried byte-exact payload. Of the 24 calls across four
callers, 23 delivered exact payload. SmartLink chose 2400 when the
answerer was configured for 2743. HSF chose 2743 at the 2800 setting
and 2800 at the 3000 setting. The remaining HSF call, configured at
2743, initially negotiated 26400/24000 bit/s. The answerer's 29.5 dB
B1 estimate triggered rate renegotiation, the HSF sent Tone B, and
the restart at 2400 ended with NO CARRIER from the HSF.

The live Diva 7930 tests established 2400 and 3200 baud. The Diva
left 2800 out of INFO0 and still selected 2400 on 2743-only and
3000-only offers. See `eicon_soak_ppp.md` for the physical rig.

### Clock offset at the Table 8 maxima

The offline clock-error bearer delivered one million exact bits
each way in all 24 zero-offset controls and in all 24 cases at
16800 bit/s with ±20 ppm. At the Table 8 maxima, 14 of 24 offset
cases passed. Failures were at 2400/21600 with −20 ppm and at
2743/26400 and 3000/28800 with either sign, in both laws. With MP
rates selected automatically under the same ceilings, 21 of 24
passed. The three failures were at −20 ppm: one direction each
at 2743/26400 A-law, 2800/26400 μ-law and 3000/28800 A-law. The
affected directions fell from 34–36 dB on B1 to about 30 dB in
data mode and decoded roughly 49% of bits incorrectly. At
3000/28800 μ-law with −20 ppm, both directions lost the lattice
within the first two 4096-symbol windows. Independently enabling
data-mode Godard or disabling carrier tracking left the failure.

V.34 §§11.4.1.1.5 and 11.4.1.2.5 put receiver conditioning on
B1 before payload demodulation. The lower bauds used the LMS taps
and tap steering alone even at their Table 8 maxima. Using the
existing complete-frame B1 fit and Mueller–Müller timing at those
maxima passed all 96 forced, automatic and zero-offset cases on
macOS and Linux. The 3000/28800 μ-law case tracked about 5.5 samples
of timing correction by the final logged window, held grid distance
near 0.09, and recovered 1,000,320 and 1,002,086 bits without error.
The 196 automatic-rate noise and delay cases also passed. The
lower-baud MP offers still use the earlier TRN
estimates. The 3429-specific refit rate table now rejects other
symbol rates, so a lower-baud B1 fit uses the existing calibration
for its own symbol rate. The V.34 regression selection passed 171
cases, including the new exact-rate clock-offset rows.

With the change, Agere and ESS again passed at the exact symbol
rate on all six settings, and 22 of 24 D-Modem calls passed. The
two failures were HSF at the 2400 and 2743 ceilings. In nine
reruns per arm, both receivers passed 5/9 at the 2400 ceiling.
The original and revised receivers passed 4/9 and 3/9 respectively
at the 2743 ceiling. Failed calls started below the Table 8 maxima
and followed a B1-triggered rate renegotiation. HSF calls at the
2743 ceiling sometimes negotiated 2400 after a startup restart.

## 2743/26400 qualified on the TRN refit, not the live taps (2026-12-07)

The automatic 2743-baud row at 48 dB injected (`V34_DUPLEX_DELAY=1`, A-law)
picked 26400 both ways on only 1-2 of `V34_DUPLEX_NOISE_SEED` 1-8, at 48, 50
and 52 dB alike, with or without FMA contraction. It was ours, and it was the
measurement, not the line:

- The live Phase 4 TRN reading (the 127-tap LMS taps, last 512 symbols) is
  **bimodal per receiver**: 35.2-35.4 dB or 36.1-36.8 dB, either side of the
  35.9 dB the live table asks for 26400 (35.4 + 0.5 margin). The mode holds
  over the whole TRN plateau, not just the window. The low mode has a less
  dominant main tap (|main|^2 over tap energy 0.91-0.93 against 0.94-0.96),
  and its extra noise is not linear ISI: regressing the TRN error on the
  surrounding 12 decisions and their conjugates removes under 0.1 dB.
- DATA at the 2743 Table 8 maximum runs on the B1 least-squares fit
  (`v34_rx_b1_batch_eq_enabled()`). Forced to 26400, seeds 1-4 read 38.1-38.4
  dB in DATA and 37.6-38.6 in B1 whichever TRN mode they were in, error free.
- `v34_rx_phase4_trn_refit()` (the 3429 refit) over the same TRN ring reads
  38.1-38.9 dB on all 16 directions of seeds 1-8.

So 26400 at 2743 now also qualifies on the refit (`v34_rx_low_baud_refit_rate()`,
used only for the MP offer, not the engine's B1 check). Calibration: forced
2743/26400, 1M PRBS bits each way, both laws, delays 0/7/23, 32-44 dB, 120
directions. Errors at refit readings up to 35.75 dB and once at 36.42 (82
bits, live 34.7); all 56 directions above 36.42 were clean. Threshold 36.5
plus the 0.5 dB live-table margin, so 37.0 dB.

| check | result |
|---|---|
| seeds 1-8 x 48/50/52 dB, delay 1, A-law | 24/24 pick 26400 both ways, 0 errors |
| holdout: seed 9, delays 1/11, both laws, 37-45 dB | 40/40 directions error free, 26400 in 27 |
| 44 dB, delay 0, both laws (was 24000) | 26400 both ways, 1M bits, 0 errors |

The 2400, 2800 and 3000 maxima (21600, 26400, 28800) also run on the B1 fit;
they were calibrated the same way the same day (below).

### 3000/28800 on the same refit (2026-12-07)

Same method: forced 3000/28800, 1M PRBS bits each way, both laws, delays
0/7/23, 34-46 dB injected (35.5 included), 144 directions. 31 directions had
errors (10-1231 bits), at refit readings up to 35.14 dB; all 99 above that were
clean. Threshold 35.2 + 0.5 margin = 35.7 dB. The refit reads 2-3 dB above the
live reading on the same TRN (48 dB: live 34.8-35.6, so the live table's 35.6
almost never qualified 28800).

| check | result |
|---|---|
| seeds 1-8 x 48 dB, delay 1, A-law | 8/8 pick 28800 both ways, 0 errors |
| holdout: seed 9, delays 1/11, both laws, 35-45 dB | 48/48 directions error free, 28800 in 34 |
| fast-tier clean row, delay 7, mu-law (was 28800/26400) | 28800 both ways, 1M bits, 0 errors |

Below the refit threshold the live table still decides, and at 35-37 dB it
reads 31.7-33.3 dB live, which is 24000: the step from 28800 goes straight
to 24000 with no 26400 between, because only the top rung has a refit row.

### 2400/21600 and 2800/26400 on the same refit (2026-12-07)

Forced top rate, 1M PRBS bits each way, both laws, delays 0/7/23, 30-46 dB
injected, 144 directions per baud. Threshold = 0.1 dB above the highest
refit reading with bit errors, plus 0.5 dB (V.34 Table 8, 11.4):

| baud/rate | errors at refit up to | clean above | threshold |
|---|---|---|---|
| 2400/21600 | 34.34 dB (65-11346 bits) | 101/101 | 34.9 dB |
| 2800/26400 | 35.06 dB (3-379 bits) | 89/89 | 35.6 dB |

One more 2400 direction (A-law, delay 0, 44 dB, forced 21600) never trained:
the caller's own Phase 4 TRN read 3.4 dB, so acquisition failed before any
rate was chosen. Fixed the same day, see the next section.

### Phase 4 TRN starting 45 degrees off the grid (2026-12-07)

That failure needs noise seed 1 and the high carrier: on this flat channel
the caller's L1/L2 probe picks 1800 Hz for 2400 baud by a ripple of 0.03
against 0.04, a legal Table 2 choice, and Phase 3 on 1800 Hz is fine (PP
residual 0.082, TRN 95% ones). Forcing each carrier over noise seeds 1-8 x
delays 0/1/3/5/7/11 x both laws at 44 dB: low carrier 96/96, high 95/96, the
one being this case. So not a broken carrier, a sporadic Phase 4 one.

The caller's Phase 4 TRN dump shows it. TRN's points are at 45 + 90k degrees
(10.1.3.8) and the slicer's boundaries are on the axes. Phase 4 conditioning
restarts the carrier phase from 0, so the constellation arrives at an arbitrary
rotation. The passing runs rotate onto the diagonals on their own (4th-power
angle 3.9 -> 38.7 degrees by symbol 256). The failing caller sat within 2
degrees of the axes, which is where every decision is a coin flip and the
decision-directed carrier loop has zero mean error. DD-LMS from symbol 256
then took the 4th-power coherence from 0.76 to 0.05 and the main tap from 0.85
to 0.66.

The receiver already keeps a 4th-power EMA of the TRN outputs (the DD trust
gate). Before the first DD update the equalizer taps are now rotated by its
angle onto the diagonals, once per TRN segment. The failing caller is turned
42.6 degrees and trains (TRN 34.6 dB, no errors); passing runs are turned
0.5-6.4 degrees. The same 2 x 96 sweep: 96/96 trained and error free on each
carrier.

| check | 2400/21600 | 2800/26400 |
|---|---|---|
| seeds 1-8 x 48 dB, delay 1, A-law | 8/8 both ways, 0 errors | 8/8 both ways, 0 errors |
| holdout: seed 9, delays 1/11, both laws, 30-44 dB (28 calls each) | 0 errors; 21600 from 36 dB, 16800-19200 below | 0 errors; 26400 from 38 dB (one direction at 36), 19200-24000 below |

At 2400 the live table asked 21600 from 34.1 dB live, which the 48 dB line
only reaches on some receivers (33.4-34.5); 2800 already reached 26400 at 48
dB live (35.4-36.6 against 35.4), so there the refit mainly moves the 38-44 dB
lines up. The fast-tier 2400/35 dB row, which asked 19200, now asks 21600 both
ways (1M bits clean) and moves to 33 dB for the 19200 rung.

## Short noise bursts and carrier tracking (2026-12-26)

Independent libv90modem 0.10.2 (62865eb, 25 December) reports that a
20 ms burst could disrupt its V.34 receive carrier loop until a subsequent
renegotiation. Its own implementation (`modem/v34up.c`, `hit_held`)
saves the settled frequency and recent phase estimate, then coasts on
that estimate for a bounded interval (100 symbols). See
[release 0.10.2](https://github.com/v9x-labs/libv90modem/releases/tag/v0.10.2)
and its `docs/limits.md`.

The receiver here is different: in the plain V.34 T/2 path, the
decision-directed derotator only integrates a sufficiently close lattice
decision (squared distance < 0.35), and its LMS has an additional
whole-receiver health gate. In the V.90 V.34-upstream T/3 path, erased
symbols already coast the carrier and the dense-data fourth-power
frequency estimator can be held. These mechanisms are not equivalent to
a saved-phase rollback, but they make a blind transplant unjustified.

The new `engine_pair_test --burst-to-call DB` or `--burst-to-answer DB`
injects exactly a 160-sample Gaussian burst relative to the expanded
frame's RMS, once every 500 ms (configurable with `--burst-period-ms`),
starting after payload begins. Unselected and non-burst frames preserve
the direct G.711 bearer; the tool reports injected samples and measured
pre-codec SNR and fails if no hit occurred. `--payload-exact` additionally
rejects extra or missing DTE bytes before or after the known payload.

Matched tests (each 65,536 independent pseudorandom bytes in each
direction; V.42 LAPM; 20 ms bursts, 14/20/26 dB SNR) used seven V.34
cases at 33,600 both ways, both G.711 laws and both receiver roles,
plus three V.90 upstream cases at 56,000/31,200 (PCMU). **All ten
stock-engine calls passed, 527 total bursts, no PHY stops or retrains.**
Repeating all ten with `ME_V42_SREJ=1` on both sides also passed, with
379 total bursts (the transfers finished sooner). Average goodput
toward the impaired receiver improved from 19.642 to 27.313 kbit/s
(+39.1%); aggregate retransmitted I-frame counts in the logged complete
two-second statistics windows fell from 2,718 to 579. Both arms had
zero reported T401 expiries. The larger count in the slower arm partly
reflects the longer exposure; no claim of equal burst counts. SREJ
remains opt-in. These are two-engine simulated G.711 tests, not real-line
results, and do not justify a default carrier-loop change. Two shorter
exact-payload regressions are in `tests/fast.list`.

### Independent peer and the periodic LAPM timer trap

Rebuilt the 0.10.2 independent library for macOS and used the existing
public-API G.711 interop wrapper. With actual 20 ms Gaussian bursts
26 dB below signal into our receiver, all four V.34 calls (both laws,
both roles) passed 65,536 bytes each direction, 56 hits per call.
Library reports 33,600 transmit / 31,200 receive. In reverse V.90,
noise into the independent library's V.34 upstream receiver also passed
both laws at 56,000/28,800. V.90 PCMU with noise into our answerer passed
at 42,666/31,200.

A different failure was reproducible in the independent V.90 PCMA
caller at 41,333/31,200: our answerer received the first 65,413 of
65,536 bytes exactly, then `NO CARRIER`. The other direction was exact.
The remaining 123 octets were queued in the final unacknowledged
I-frame. The peer's public EC status reported 245 retransmitted I-frames,
then one outstanding frame with no subsequent retransmissions. Its
T401 polls fell at 43.280, 44.280, ... 53.280 simulated seconds, precisely
on the 500 ms burst cadence (first payload 15.780 s). No PHY loss of
lock before the link failure: the receiver's residual carrier stayed
near zero, with normal lattice error and zero shell-index errors in
the final diagnostic windows. A clean control and a 520 ms hit cadence
both passed. A host-side test wrapper config changing **only the peer's**
T401 from 1000 to 1020, 1087, or 1100 ms allowed the missing I-frame to
be retransmitted once, and all three 64 KiB duplex calls finished
exactly with no retrain. This points to timer phase rather than a
carrier-loop runaway. The independent library does not negotiate SREJ.

The old wrapper called `v90m_ec_tick`; the newer paired
`v90m_ec_tick_modem` API instead requested a retrain on the same
unanswered polls. With the default timer and that API the failing
500 ms cadence passed: one retrain at 46.280–54.700 s restored
42,666/28,800 and the 123-byte tail arrived intact by 55.580 s,
64 KiB in each direction. This qualifies recovery of the current
API, not a bug in the deployed ATA. Changing a test timer avoids the
retrain, but is not a product change or a universal noise remedy.
No modifications to either receiver were justified by the traces,
and none were made.
