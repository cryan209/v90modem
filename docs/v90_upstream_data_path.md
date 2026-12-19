# The V.90 upstream data path, digital side

How a byte the analogue peer's DTE sends becomes a byte on our PTY, what
each stage assumes, and which of those assumptions have been measured
rather than believed.  Written against the d-modem/slmodemd rig on tower
(see the interop memory for how to run it), PCMU, 3200 baud low carrier,
52000 downstream / 31200 upstream.

## The chain

1. §9.4.2.4 the peer finishes CP′ and sends the 20-bit E sequence.
2. `v90_live_cp_bit()` counts 20 consecutive ones on the CP bit stream and
   calls `v34_begin_rx_data()`.
3. §9.4.2.5 the peer sends B1 -- one data frame of scrambled ones at the
   negotiated rate, using the data-mode modulation parameters -- and then
   begins data transmission.
4. `v34rx.c`'s T/3 branch (9.6 kHz for 3200 baud, three samples per symbol)
   correlates the wire against a locally generated B1 and least-squares
   fits a 7-tap filter to it.  That filter *is* the upstream equalizer;
   there is no adaptation after it.
5. Symbols go to `v34_put_mapping_frame()`, which shell/trellis decodes
   them, descrambles, and pushes bits at the data stack, which frames them
   as V.14 characters onto the PTY.

## What is measured, and how

Three probes live in the T/3 path, all gated on `v90_t3_acquired`:

- **Decision error per symbol** against the odd-integer grid, with the mean
  symbol power beside it.  Live it reads 0.67 against 715 and is flat for
  the whole call.  **Read this against the minimum distance, not against
  the total power.**  Compared to the power it looks like 30 dB and reads
  as "the waveform is fine"; but the constellation spacing is 2, so a
  mean-square error of 0.67 over two dimensions is 0.58 rms per dimension
  against a decision half-distance of 1.0 -- only about 1.7 sigma, i.e. a
  raw symbol error rate of several percent.  That is marginal, not clean,
  and it is the leading suspect for the remaining fault.  It is also
  consistent with the acquisition fit: 98.6% of the energy matched means
  1.4% residual, about 18 dB.
- **Descrambled ones-fraction under both clause-7 polynomials.**  An idle
  DTE sends marks, so the correct descrambler yields ones and the wrong
  one yields white.  Both reading 50% means the bits were already white
  going *into* the descrambler, which rules the scrambler out entirely.
- **The first 96 published bits**, which say whether the receiver is still
  inside B1 or past it.

`v34_data_test` covers the other half: exact-Q9.7 symbols in, bits out, at
every symbol rate and every legal N and trellis (390 cases).  If that
passes and the live path fails, the decoder is sound and the fault is in
the state around it.  That is exactly what happened.

## The traps this path has already fallen into

**B1 is not where the E anchor says it is.**  E is detected on the CP *bit
stream*, which lags the wire by far more than B1 is long (B1 is ~90 ms).
A search window anchored tightly on E therefore never contains B1, and
every template scores about 5% -- which reads as "wrong template" and
sends you hunting through scramblers and trellises that were never the
problem.  The T/3 branch now starts capturing when the upstream is *armed*,
keeps 3.4 s of ring, and searches 2.5 s back and 0.5 s forward of the
anchor.  Acquired: coarse 96.5%, fit 98.6%.

**Arming on an acknowledged CP′ is too strict.**  This peer's CP′ is not
always decoded, and without `v34_v90_prepare_upstream_data()` the whole
upstream runs on default parameters.  The data-mode CP carries everything
the receiver needs; its acknowledge bit is about the handshake.

**Frame phase is decoder state.**  The shell decoder's position within the
data frame matters, and a data frame is `8*p` symbols -- 128 at 3200 baud.
A post-B1 flush that is a whole number of *mapping* frames but not of
*data* frames leaves the receiver permanently out of phase, and the
symptom is white output with a perfect constellation.  The flush is one
whole data frame.

**Acquisition is one-shot.**  `v90_t3_acquisition_attempted` means a single
failure kills the upstream for the rest of the call.  Worth revisiting if
a peer's B1 is ever marginal.

## Spec versus wire

§6.5/V.90 gives the analogue modem GPA and §5.3 gives the digital modem
GPC.  Measured against this peer, Phase-4 TRN descrambles to 100% ones at
GPC's tap and about 54% at GPA's -- so the Phase-4 receive path keeps the
*measured* tap when it is that decisive, rather than the role rule.  B1,
by contrast, fits at GPA, which is what §6.5 asks for.  Acquisition
therefore builds both scramblers (and all three trellis sizes) and keeps
whichever fits the wire: the cost is one call's worth of nothing, and the
alternative is betting the entire upstream on an assumption that this peer
has already been caught breaking once.

## The frame-phase fix did not resolve the white upstream

Tested live after landing it: the publish point is now a whole data frame
past B1, and the first published bits are still white (`1FC01B46
EAB7C72D 56B1F004`), with both polynomials at 50%.  So data-frame phase
was a real defect but not the one that whitens the output.

**And the decision error is not a noise figure at all.**  0.67 across two
dimensions is exactly 2 x 1/3, which is what symbols distributed
uniformly over a lattice cell of spacing 2 give.  The data-era symbols
therefore bear *no relation to the constellation* -- they are not noisy
points on it.  Two follow-ups, both run live:

- **Decision-directed NLMS on the seven equalizer taps** moved the
  decision error not at all.  If the residual were linear distortion
  those taps could invert, it would have.  (Left off by default:
  adapting towards meaningless decisions cannot help.)
- **A 33-point gain sweep**, distance-to-grid at scales from 0.40 to
  2.00, is flat at 0.65-0.68 everywhere.  No scaling puts these symbols
  on the lattice, so V.34's per-rate modulation factor -- which applies
  to data but not to the B1 fit that set our scale, and was the obvious
  suspect -- is ruled out.

**The B1-era probe then landed, and it moved the fault.**  The same
distance-to-grid measure over the suppressed B1 symbols reads **0.641**
-- indistinguishable from the data era's 0.66.  But those very symbols
are the ones acquisition fits to the B1 template at 98.6%, and the
template is verifiably on the lattice (dump a mapping frame at
3200/31200: `23, 21, 3, -13, ...`, odd integers in the /128 domain).

So the symbols are on the lattice where acquisition measures them and
off it where `process_primary_symbol()` measures them, in *both* eras.
Nothing changes at the B1->data boundary at all.  **That rules out
precoding**, which an earlier revision of this note proposed on the
strength of the data-era number alone: a per-era transform cannot
explain a corruption that is already present during B1.

What sits between those two measurement points is the DATA symbol path:
`phase4_da_derot` and the decision-directed carrier tracker that drives
it, then the conjugate/rotation/scale transform.  Acquisition explicitly
zeroes all of them, so any of them moving is the corruption.  The DD
tracker is the only one that moves on its own, and it slices against the
same lattice, so if it mis-locks it will rotate the constellation off
the grid and hold it there.  It has a kill switch:
`ME_V34_DATA_CARRIER_TRACK=0`.  A run with it off is the next
measurement -- 24 attempts on the rig have not reached data mode since,
so it is queued rather than answered.

Ruled out along the way, all measured rather than argued: the scrambler
polynomial (both give 50%), the trellis size (all three swept at
acquisition), the data-frame phase (fixed, retested, still white), the
carrier (low, matching INFO1d), the decoder itself (390 exact-symbol
cases, every symbol rate, bit-perfect), a gain error (33-point sweep
flat), the equalizer taps (DD-NLMS moved nothing), and now precoding.

A note on the probes themselves: each of the three readings above was
first read wrongly, and each wrong reading cost a round of work.  0.67
against the mean power looked like 30 dB; against the lattice spacing it
is "no relation to the constellation".  And the data-era number alone
looked like a statement about the B1->data boundary; beside the B1-era
number it is a statement about our own symbol path.  Take a new probe's
first reading as a hypothesis, not a result.

## Status

Bidirectional data is live and measured (PCMU, 52000/31200):

- downstream 39025/39025 pattern lines, 0 missing, 100.0% clean, ~40 kbps
- upstream   342817 bytes to the PTY at ~25 kbps, B1 acquired at 98.6%

The upstream *payload* is **not** yet correct: the bytes flow, at a
steady 25 kbps in all three soak phases, but they are white rather than
the peer's data.  The frame-phase fix landed and was then tested live --
it did not change that, for the reasons above.  Downstream is unaffected
and stays at 97-100% clean.

The soak harness (`tools/soak/`) runs the whole thing unattended and
`soak_analyze.py` reports per-phase throughput and per-line integrity in
both directions.  Budget for the rig losing the known Phase-3/4 retrain
lottery: reaching data mode took 5 attempts in one batch and more than
24 in another, with no change in between.


## The rate was the first half of the answer (2026-08-20)

The upstream had been running at 31200 because that is what the line
probe supported *downstream*.  Capping what our MP offers, and preparing
the receiver for the same cap, walks the decision error straight down:

| upstream | decision error | note |
|---|---|---|
| 31200 | 0.67 | = 2 x 1/3: no relation to the lattice at all |
| 19200 | 0.53 | GPA first shows over GPC -- 58% ones against 50% |
|  9600 | 0.106 | B1's own era 0.081; symbols are on the grid |

`ME_V90_UPSTREAM_MAX_BPS` caps both the MP mask *and*
`v34_v90_prepare_upstream_data()`.  Capping only the mask is worse than
not capping: the peer transmits at the capped rate while the B1 template
is still built for the uncapped one, and acquisition never correlates.

Two things fell out of getting the symbols clean:

- **B1 is not one data frame.**  Measured on the wire (the symbols stop
  matching the template) it is **two** at this rate.  That matters because
  10.1.3.1/V.34 has B1 carry the superframe inversions of the *final* data
  frame -- `v34_begin_rx_data()` parks the receiver at j-1 for exactly that
  -- and 9.4.2.5/V.90 has the peer start a new superframe afterwards.  With
  B1 two frames long the peer stays parked for both while we advance, so
  the superframe phase is wrong from the first data frame onward.  The
  receiver now finds B1's end on the wire and holds the phase until then.
- **57% ones is a phase signature, not noise.**  With clean symbols the
  descrambled idle stream held 55-56% ones for a whole call.  That is what
  a superframe phase off by k gives: one data frame in j decodes correctly
  and the rest are noise -- 1/7 x 100% + 6/7 x 50% = 57%.  A correctly
  framed idle stream reads near 100%.  j is only 7 wide, so the phase is
  now searched against the marks rather than derived.

## Where it stands, and the next thing to fix (2026-08-20)

With the rate capped to 9600 the upstream decodes **the peer's actual line
state**: the descrambled idle stream reads 100% ones against the wrong
descrambler's 50%.  That is the whole chain -- filter, symbols, trellis,
shell, descrambler -- working.  It then goes to noise about fifteen
seconds in, while the peer's DTE is still idle (the soak's phase A runs
thirty-five seconds), so this is a receiver that acquires and then drifts
off, not one that fails on payload.

**The T/3 receiver has no timing recovery.**  `v90_t3_next_symbol += 3`,
for the life of the call: exactly three samples per symbol, forever, with
nothing to correct it.  Anything that moves the peer's symbol clock
relative to our 8 kHz bearer accumulates without limit -- a few ppm of
clock offset, or a single sample inserted or dropped anywhere in the RTP
path, which shifts the grid by a third of a symbol instantly.  It also
explains why some calls read 50% from their very first window while
others run correctly for seconds first: that is the size of the offset,
not luck about anything structural.  `clock_recovery.c` exists in this
tree for exactly this reason on the other side of the call.

The next piece of work is therefore a timing error detector on this
branch -- Gardner or Godard on the T/3 stream, adjusting the symbol
instant -- or, failing that, letting the supervised filter follow the
drift: its 21 taps span seven symbols and can absorb a fraction of a
symbol of delay if the adaptation is allowed to track it
(`ME_V90_UPSTREAM_DD_MU`, currently 0.02, with a gate wide enough to
fire).

Also ruled out, all measured: bit order (`ME_V90_UPSTREAM_BIT_ORDER=lsb`
breaks the idle decode too, so MSB-first is right); precoding, non-linear
coding, shaping, trellis and rate (the peer names every one in its own
log and they match what we prepare); and a payload bit permutation (no
periodicity at any frame lag, where a permutation of a 90-bit-periodic
pattern would keep some).

## Timing recovery (2026-08-20)

`v34_gardner.h` is the loop; `v34_gardner_test` is what it is held to.
Three things about fitting Gardner to this receiver were not obvious, and
each cost a wrong version first:

- **The signal is the equalizer output, not the fixed RRC.**  The
  supervised filter is fitted by least squares onto B1, so it *is* the
  matched filter here, and its delay sits wherever the fit left it inside
  21 taps.  A detector reading the RRC stream reported -0.40 on the clean
  loopback with the true error at zero, and inserted symbols on a channel
  with no drift.
- **The actuator has to be continuous.**  Whole samples move the instant;
  the leftover fraction is an interpolation weight.  Without the fraction
  the quantum is a third of a symbol, the steady-state error is up to a
  sixth of one, and the integrator never stops seeing it -- 984
  corrections over 6000 symbols of a perfectly timed signal.
- **Do not shift the taps when the instant slips.**  It looks like the
  right compensation and it cancels the correction: the loop stops seeing
  its own effect and winds the integrator to its clamp.  The position is
  `next_symbol + acc` and `acc` gives up a whole sample exactly when one
  is handed back, so a slip is already continuous.

The gains are slow on purpose (mu 0.005, beta 5e-6).  Gardner carries
data self-noise on a dense QAM -- about +/-0.2 symbol to symbol with the
true error at zero -- and the loop is not asked to acquire phase.  The
equalizer owns phase; the loop only has to catch a clock offset before it
becomes a symbol.

### A drift regression that is not in the suite yet

The obvious test -- resample the loopback wire by a few ppm and require
the payload to survive -- was written and then withdrawn, because at the
lengths where drift matters it measures the harness rather than the
receiver.  Two things get in the way: `test_v90_upstream_t3_case` zero-fills
whenever `v34_tx` produces less than a block, so a six-second run decodes
silence near the end (errors began at bit 118306 of 128304 with the loop
both enabled and disabled, i.e. identically), and at two seconds a
realistic offset is a fraction of a sample, which the equalizer absorbs
whether or not anything is tracking it -- 20 ppm passed with the loop
disabled.  A useful version needs a transmitter that sustains a long run,
and then the window has to be taken at the *end* of the capture: drift is
cumulative, so checking the first second is exactly the blind spot that
let a receiver with no timing recovery at all look healthy for years.

## The upstream carries payload (2026-08-20)

The frame phase is ambiguous in **two** dimensions and only one of them
was being searched.  B1 does not tell us the peer's superframe counter,
and its end pins the position *within* the data frame only if B1 ends
exactly where we think it does.  Sweeping the seven superframe phases
alone enumerated cleanly on a live call -- 0 through 6, one window each
-- and none of them decoded, with the symbols clean and B1 matched at
98.6%.  Sweeping the (superframe, data-frame) pair locks: p*j = 112
candidates at a 0.4 s window, under a minute, which fits while the peer's
DTE is idle or trickling.

Two details make the search safe.  The candidate is handed to the decoder
and applied at *its* data-frame boundary, where the phase is the only
thing that changes -- an earlier version reset the frame state from the
emitter, which also zeroed the mapping-frame position mid-frame, so each
step shifted alignment by part of a frame and the walk wandered (5, 2, 5,
2, 6) instead of enumerating.  And the candidate comes from a counter,
not from "current + 1": the decoder advances between the window that
measures and the boundary that applies, so stepping from the current
phase is a walk, not a sweep.

Live, 9600 upstream, peer trickling 200 B/s:

- downstream 38830 of 39025 pattern lines, 99.5% clean
- **upstream 1329 pattern lines in sequence, one missing** -- the peer's
  own data on our PTY

Across five consecutive calls the sweep locked six times (0, 1, 2, 35,
102 and 128 steps in, at 78% to 100% ones) and three of the five
delivered payload.  Finding a lock is no longer the hard part.

**Read the line counts, not the byte percentages.**  The "% clean" figure
counts every byte on the PTY including the garbage the receiver emits
while it is unlocked and sweeping, so a call that delivered 1329 of 1330
lines can read 35% clean.

### Open: holding a lock

A lock holds about twenty-seven seconds -- thirteen consecutive windows
at 100% ones -- and then decays, with the Gardner slip count going from 7
to 12 in a few seconds.  A lock is now released and re-swept when the
ones-fraction falls back, which stops one bad patch ending the call, but
the underlying question is why a settled receiver starts slipping several
times a second.  The ones-fraction is also only a valid lock metric while
the peer's line is mostly idle; at a full send rate it would need
replacing with something content-independent, and the V.14 framing score
that `tools/soak/upbits_align.py` computes offline is the obvious
candidate.


## Why it started slipping after twenty-seven seconds

Two runs settle it, and neither needed a guess:

| peer's DTE | result |
|---|---|
| silent | 98-100% ones for 40+ s, **zero slips**, freq at noise level (+/-3e-5, about 10 ppm) |
| sending | 100% ones until its first byte, then 89, 58, 50 -- slips 7 -> 12 in a few seconds |

So there is no clock drift on this path worth the name, and the trigger
is the peer's payload rather than elapsed time.  The decisive number is
the symbol error: **0.10 while decoding at 100% ones, and still 0.10 at
t=100 s with the bit stream white.**  The signal was never the problem.
What is lost is frame alignment, and the only thing that moves it is the
timing loop -- three slips in one direction shift the symbol clock a
whole symbol against the transmitter, which the frame-phase sweep cannot
undo because it searches mapping frames, not single symbols.

The slips were spurious.  Gardner's error means something only while the
symbols do; once they do not, the detector reports bias rather than noise
and the loop chases it.  Measured on one call: the integrator pinned at
its -0.002 clamp, 225 corrections requested in forty seconds, on symbols
sitting at 0.67 -- the "no relation to the lattice" figure.  Three
changes came out of that:

- A whole-sample step needs the position to stay beyond half a sample for
  200 symbols, about 60 ms, rather than the instant it first crosses.
- The loop *holds* when the symbols are not on the lattice.  It has to
  hold rather than have its correction ignored: dropping the returned
  correction while the loop had already wrapped its own accumulator moved
  the sampling position by a whole sample, which is the opposite of
  leaving it alone.
- The gate is symbol quality, **not** the frame-phase lock.  Gardner is
  non-data-aided, so gating on the lock froze it exactly when it was
  still useful -- six consecutive calls then never locked at all, sitting
  at a symbol error of 0.2 where the calls that lock read 0.10.

### What this surfaced

Calls fall into two populations.  Some acquire symbols at 0.10 and decode
once the frame phase is found; others sit at 0.2, or at 0.67 and never
reach the lattice at all, and no frame phase can rescue those.  That is
acquisition quality -- the B1 fit and the sampling instant it leaves --
not timing, and it is the next thing to chase.


## The upstream symbols leave the constellation about ten seconds in

The five-minute goal runs isolated the remaining blocker, and it is not
the timing loop.  On call after call the symbol error sits at 0.10 for
nine to thirteen seconds and then jumps to about 0.65 -- the figure for
symbols bearing no relation to the lattice -- and stays there for the
rest of the call, four minutes of it.  Ruled out by experiment:

- **The timing loop.**  With the symbols gone it holds still by
  construction: freq frozen, zero slips.  Watching it do so is what
  showed the collapse is upstream of it.
- **Our own transmitter.**  `SOAK_PTY_RATE=0` silences the downstream
  pump; the collapse still happened at about twelve seconds, so it is not
  echo of what we are sending.
- **The peer retraining or renegotiating.**  Its own log shows it settled
  in data mode throughout, Error Energy about 8 and timing offset -0.7
  ppm -- a healthy receiver, not one about to retrain.
- **Decision-directed adaptation walking the filter off.**  Worth fixing
  on its own account and now fixed (it stops when the constellation is
  not being hit, and the filter is snapshotted while it demonstrably
  works and restored when it stops), and it *did* extend the good stretch
  -- but restoring the filter does not recover the call.  On one call it
  fired 142 times, once a second, each time failing within the second.
  A filter that no longer fits is a statement about the signal, not the
  filter.

So something about the received upstream changes ten seconds in and does
not change back.  One suspect remains unexamined: the raw ring holds
131072 samples, which at 9.6 kHz is 13.6 s, uncomfortably close to the
collapse times -- though one call held for 27 s with the same ring, which
argues against it.  Doubling the ring is a one-line test and the rig
would not produce a single Phase 4 call in twenty-five attempts to run
it.


## The lock metric, and why it still cannot be validated

The frame-phase sweep locks on the ones fraction, which only means
something while the peer's line is mostly idle.  With its DTE sending
from the first second, no phase reads high and the sweep cannot tell a
good phase from a bad one -- a whole batch of calls never locked.

V.14 framing is the content-independent replacement: ten-bit characters
with a zero start and a one stop, so a correct decode has one bit phase
in ten where both hold.  Two things had to be measured rather than
assumed, and the second is not settled:

- **An absolute threshold cannot work.**  On a mostly-idle line the best
  phase reads 0-11% even when the decode is perfect at 100% ones, because
  idle marks contain no start bits at all.  The level is set by how busy
  the line is; the ratio between the best phase and the other nine is
  what says whether the framing is real.  The gate is now that ratio.
- **The ratio has not yet been seen on a good busy line.**  The readings
  taken at 1000 B/s -- best phase 19-25%, about twice the others -- came
  from a call whose symbol error was 0.66, i.e. from garbage, because it
  had collapsed six seconds in.  Two times is what noise gives.  The gate
  is set at three times, so it does not fire on that, but nothing yet
  shows what a correct busy line reads.

Getting that number needs a call that both locks and keeps its symbols
while the peer transmits, which is the same thing that is missing for
everything else here.


## The upstream carrier, and why ME_V34_DATA_CARRIER_TRACK=0 makes it worse

The symbols leaving the constellation is a CARRIER problem, and the
evidence is the difference the decision-directed carrier tracker makes:

    tracking off   symbols go from 0.09 to 0.66 within seconds and stay
                   there -- four minutes of a five-minute call, never
                   recovering, with restoring the equalizer 142 times
                   changing nothing
    tracking on    the same collapse happens, and then it comes BACK:
                   0.66 at t=4 s, 0.415 at t=34, 0.103 at t=42, and it
                   goes on acquiring and losing every few tens of seconds
                   for the rest of the call

Nothing else explains that pair.  A gain error cannot: a 33-point sweep
from 0.40x to 2.00x found no scale that puts the symbols back.  A stale
equalizer cannot: restoring a known-good one does not help.  A rotating
constellation can -- it is uniformly off the lattice, which is exactly
the 2/3 figure, and only a phase tracker can undo it.

So the receiver is pulling the carrier in and losing it again, on a cycle
of tens of seconds.  That is a loop that acquires but cannot hold, and it
is the last thing standing between this path and sustained upstream.

**`ME_V34_DATA_CARRIER_TRACK=0` should not be used on this path.**  It
was set during an earlier investigation to rule the tracker out as a
suspect, and it does rule it out -- but it also removes the only thing
that ever recovers the constellation.  The two calls that delivered real
payload (1698 lines, and 1329 of 1330 in sequence) both ran with it on.


## The frame-phase sweep cannot rescue a busy line (measured)

With the peer's DTE sending continuously and the symbols clean at
0.09-0.10, the sweep was allowed to run and every candidate was scored on
V.14 framing.  **777 candidates across a call, all reading 24-29%** --
chance is 25%.  Not one of the 112 (superframe, data-frame) combinations
shows async structure.

Put beside the other measurements, that is a sharp fork:

    peer idle      the decode is perfect -- 100% ones, sustained 95 s
    peer sending   the symbols stay clean, and the bits show no async
                   framing at any frame phase

So on a busy line the bits are wrong for a reason the frame phase does
not reach.  Two candidates remain, and they are distinguishable:

- The peer is not sending V.14 async on those calls, and our data stack
  is framing a synchronous stream.  Against this: calls have delivered
  1329 of 1330 pattern lines in sequence, so it does send V.14 at least
  sometimes.
- The decode is simply wrong for non-trivial data -- correct for the
  all-ones idle pattern, wrong otherwise -- which would point back at the
  shell/trellis path rather than at framing.

The way to tell them apart is a bit dump taken during a *good busy*
stretch (`ME_V90_UPSTREAM_BIT_DUMP`, now that carrier recovery gives
thirty seconds of clean symbols to dump) and an offline scan for HDLC
flags and for the pattern under sync framing, which
`tools/soak/upbits_align.py` already does.


## Payload bits are noise, not misaligned bits (measured)

A bit dump taken with the peer's DTE sending, analysed in 20000-bit
windows for the ones fraction and for autocorrelation at 90, 80 and 10
bits:

- the idle stretches read ones 0.90-1.00 with autocorrelation ~0.99 at
  *every* lag -- a nearly constant stream, which is what marks are
- every other window reads ones 0.50 and autocorrelation 0.50 at every
  lag -- noise, with no structure at any lag

The peer sends a nine-byte repeating pattern, so a correct-but-misframed
payload stream would stand out: ones near 0.45 and autocorrelation raised
at 90 bits while staying flat at 10.  **No window looks like that.**  Put
with the 777 frame-phase candidates all scoring at chance, alignment is
eliminated: the bits are not shifted, they are wrong.

So the fork closes on the second branch.  The decode is correct for the
all-ones idle pattern and produces noise for anything else, which is a
statement about the shell/trellis path rather than about framing, timing
or carrier.  It also explains why `v34_data_test` passes 390 cases and
sees nothing: our encoder and decoder share whatever convention this is,
so a loopback cancels it, and all-ones is a degenerate input that cannot
distinguish conventions either.

What that needs is validation against something external to this tree --
one mapping frame worked through 9.4/9.5's shell mapping and 9.6's
trellis by hand against the spec tables, or a known-good V.34 capture
decoded end to end.  Not another live call: the rig has already said
everything it can about this one.


## Correction, and the single blocker as it now stands

Two things in the previous section were overstated, and both matter:

- The "777 candidates all at chance" measurement was taken **while the
  sweep was running**, so it scored a moving target.  A correct phase
  would have held for one window and could not have read much above the
  20% the occupancy allows, which is inside the 24-29% band observed.  It
  is weak evidence, not proof that alignment is irrelevant.
- Running the peer's DTE from the first second (`SOAK_SOCK_ALWAYS`)
  removed the idle the lock metric needs, so those calls could never lock
  by construction.  That test was self-defeating.

Run properly -- normal schedule, five minutes, every fix in -- the
picture is simple and the blocker is one thing:

    downstream   111175 of 111274 lines, 99.9% clean, five minutes
    upstream     locks immediately at 100% ones, holds clean symbols for
                 about forty seconds, then the symbol error goes to 0.67
                 and stays; 337 equalizer restores recover nothing

**The collapse happens on idle traffic too**, forty seconds in, with the
peer's DTE silent at the time.  So it is not payload, not framing and not
alignment.  It is not timing (freq at noise, zero slips), not gain (a
33-point sweep finds no scale), and not the equalizer taps (restoring a
known-good set 337 times changes nothing).  Carrier recovery extends the
good stretch from six to thirteen seconds up to thirty or forty, but does
not prevent it.

Something in the received upstream changes about forty seconds into every
call and does not change back.  The strongest untested lead is the media
path rather than the modem: the pty spin fixed earlier in this session
was exactly that kind of fault, invisible in the modem's own logs and
lethal on the wire, and it was found by looking at RTP jitter rather than
at DSP.  Worth checking whether anything periodic happens on this call at
that scale -- jitter-buffer adaptation, RTCP, a tap flush -- before
reaching for another DSP hypothesis.


## Not a media discontinuity either

The received-audio tap from the five-minute call was measured in 200 ms
blocks across its whole length.  Through the entire data-mode stretch --
t=80 s to t=416 s, spanning the collapse -- the received level sits at
305 to 315 RMS with no step, no dropout and no change of any kind.  The
peer's signal keeps arriving exactly as before; our receiver simply stops
decoding it.

So the collapse is not a level change, not a dropout, and not a gross
media event.  Together with everything else ruled out -- timing, gain,
equalizer taps, carrier (which extends it but does not prevent it),
payload, framing and alignment -- there is no hypothesis left that can be
tested from a live call, because a live call has already answered every
question that can be put to it from the outside.

### What is actually missing: an offline replay

Every remaining question is of the form "what does the receiver do with
these samples, and what happens if I change X" -- and each one currently
costs a call that may or may not come, on a rig whose Phase 3 succeeds
sporadically.  The tap files already hold the exact audio of calls that
collapsed.  A harness that feeds a recorded live-rx.g711 into the T/3
upstream receiver, from the E handover onwards, would make this
reproducible on the desk: the collapse could be bisected, hypotheses
tried in seconds, and a fix validated before it ever sees the rig.

That is the enabling piece of work, and it is worth more than another
night of dialling.

## The forty-second collapse, off the wire (2026-08-21)

The previous section ended by saying the enabling piece of work was an
offline replay: a harness feeding a recorded `live-rx.g711` into the T/3
receiver from the E handover onwards, so the fault could be bisected on the
desk instead of over five-minute calls on a rig whose Phase 3 succeeds
sporadically.  That harness is `v90_upstream_replay.c`.  It replays a
500-second call in 108 seconds and is deterministic, which is what made
everything below measurable.

    ./v90_upstream_replay reference-data/artifacts/dmodem-soak-0821-goalproper/tap/live-rx.g711 ulaw 3200 9600

The E handover is not recorded in the tap, so the harness searches for it:
it prepares a receiver at candidate instants half a second apart, feeds the
14 s of history that the receiver's own B1 search reaches back over, calls
`v34_begin_rx_data()` at the candidate, and asks whether it acquired.  On
this tap it finds the handover at 88.0 s with a **100.0% B1 fit** — nothing
but B1 correlates, so the first candidate that acquires is the real one.
Two things had to be right for that to work, and both are worth knowing
before writing another harness against this receiver: the history has to be
fed *between* `v34_v90_prepare_upstream_data()` and `v34_begin_rx_data()`,
because the first starts the T/3 capture and the second marks the E anchor;
and the context needs a Phase 4 bit handler, because without one
`v34_force_v90_phase4_cp_rx()` silently declines, leaving `v34_rx()`
dispatching into the INFO demodulator where the ring is never filled.

### What the collapse is

The receiver decodes the peer at a mean square distance to the lattice of
**0.002** for 42.1 s and then loses it **inside three symbols**, and the
old receiver never got it back.

It is not the wire.  Across that instant the tap is unchanged: level flat at
~1240 RMS, band 201–3439 Hz before and 205–3449 Hz after, centre 1820 vs
1827 Hz, no duplicated or all-same RTP payload, and no coherent fourth-power
line afterwards (peak/median 4, i.e. noise), so not a rotating constellation
either.

It is not the adaptive loops.  `ME_V90_UPSTREAM_DD_MU=0`,
`ME_V90_UPSTREAM_CARRIER=0`, `ME_V90_UPSTREAM_TIMING=0` and
`ME_V34_DATA_CARRIER_TRACK=0`, in every combination, end their first clean
run at **exactly 42.1 s**.  With all three off the receiver is a fixed FIR
at a fixed sampling step over a free-running mixer — a deterministic
function of the samples — so the trigger is in the samples.

It is a **whole-sample slip**.  Deleting one 8 kHz sample at the collapse
instant doubles the clean stretch, 42.1 s to 81.7 s.  The slips recur every
33–40 s, which is a clock offset of about three parts per million between
the peer and the RTP bearer, absorbed as a whole-sample insertion — the
tower d-modem's resampler is the obvious suspect (it defaults to ZOH; see
the rig notes).

Gardner cannot help, and this is the design defect the slip exposed: **every
adaptive element in this receiver is gated on the symbols already being
good** — the timing loop, the DD-LMS and the carrier loop all on
`sym_err_ema < 0.35`.  A slip closes the eye in one symbol, so at the exact
moment correction is needed they all freeze.  That is why the collapse was
permanent, and why restoring a known-good equalizer hundreds of times
recovered nothing: a good filter at a sampling instant a whole sample out is
not a state this receiver can decode in.

### The fix, and what it is worth

`v90_t3_slip_resync()` searches when the eye closes: it re-runs the current
taps over the recent past at each candidate offset, in thirds of a sample
out to ±3 samples, and adopts the position that puts the symbols back on the
lattice.  A slip is a step, so the recent past is already on the far side of
it and scores it correctly.  Two details matter.  The scorer must read the
ring through the timing loop's fractional accumulator, because that is where
the slicer actually looks — scoring whole samples measures a position the
receiver never uses, and the true offset then scores no better than its
neighbours.  And the acceptance has to take a clear win rather than a
perfect one: the equalizer spends the symbols before the trigger adapting to
nothing, so the best reachable position after a slip scores around 0.42, and
a 0.25 absolute gate rejected exactly those.  Adoption opens a bounded
window (`V34_V90_T3_SLIP_RECOVER`) in which the DD-LMS may adapt at an error
that would otherwise gate it off, so the filter can pull back in.

Measured on the same recorded call: clean time **6.9% → 32.8%**, and the
first three slips now recover in **under a second** each (44.2–46.2 s,
82.5–83.3 s, and clean through to 115.0 s) where the first one used to end
the call's usefulness.

### What is still open

From about 115 s the outages get longer and the search stops helping, and
the reason is visible in its own log: the score profile goes **flat at ~0.65
across all nineteen offsets**.  No sampling phase reopens the eye, and
restoring the last-good equalizer first (which the restore path now does,
before searching) does not change it either — 293 restores, no improvement.
So the later outages are not slips, or not only slips, and the next question
is what the received signal is doing then.  The harness answers questions
like that in under two minutes each, which is the point of it.

Note the score profile is periodic in three samples, as it must be: three
samples is one symbol at 3200 baud, and a whole-symbol shift still lands on
the lattice.  A minimum at −1.67 and at +1.33 is one position, not two.

### A trap in long soak batches (2026-08-21)

A batch that has been dialling for a while stops reaching data mode, and it
looks precisely like the peer refusing to train: the far end reports NO
CARRIER on dial after dial.  It is not the peer.  `sip_v90_modem` runs out
of media transports --

    pjsua_media.c  Unable to create media transport: Too many objects of the
                   specified type (PJ_ETOOMANY) [status=70010]

-- after which every incoming INVITE fails to get a media channel.  Measured
here after roughly nine calls in one server process.  A batch went 0/9 and
was read as the peer's Phase 3/4 retrain lottery running cold; six of those
attempts were genuine retrains, but the later ones never had media at all.

So: **restart the server process between batches**, and treat any attempt
after the first PJ_ETOOMANY as carrying no information about the modem.
`tools/soak/soak_verdict.sh` now says so at the top of its report.

### Where the upstream stands after the live runs (2026-08-21)

Downstream is done: three consecutive five-minute calls delivered 99.4%,
100% (zero lines missing of 76288) and 99.6% of their pattern lines.  The
large downstream losses seen earlier the same day were a soak harness fault
of mine, not the modem -- the pumps were driving 5000 B/s into a link that
carries 5200 char/s, and 2000 B/s into a 9600 bps upstream that carries 960.
Match the rates to the link before reading anything into an integrity figure.

The upstream now gets further than it ever has and still does not carry
payload, and the reason is specific.  On a live call replayed offline:

  * acquisition is right -- B1 fits at 100%, and the out-of-sample check
    measures 0.002 against the template's own power;
  * the symbols are clean for 36% of the call;
  * but through those clean blocks the descrambled stream reads **49% ones,
    peaking at 53**, so the frame phase is wrong nearly all the time, and the
    two moments it does lock (100% and 90% ones) are brief.

The link between those facts is the slip.  This rig's stream really does gain
or lose a whole 8 kHz sample about every four seconds -- 81 of them replaying
the recording, against 70 counted live, so it is in the audio and not an
artefact of the receiver.  Correcting one keeps the symbol timing but can add
or drop a symbol across the event, which moves the shell decoder's position
within the data frame; and a full sweep of the 112 (superframe, data-frame)
candidates takes about forty-five seconds.  A phase fault arriving every four
seconds cannot be repaired by a search that takes forty-five.

So the next piece of work is not another dialling batch.  Either the slips
stop -- they are the peer's resampler tracking a few parts per million, and
the tower d-modem's own `DM_RESAMPLER` is the place to look -- or the frame
phase has to survive a symbol being inserted or dropped, which means carrying
the phase through a slip correction rather than rediscovering it afterwards.
The recording that shows all of this is
`reference-data/artifacts/dmodem-soak-0821-rounds/round1/tap/live-rx.g711`, and
`v90_upstream_replay` reproduces it in under two minutes.

## The slip carries a carrier step (2026-08-21, later)

The previous section left the upstream acquiring correctly, clean for 36% of
a call, and losing the frame phase to slips arriving faster than a 45 s sweep
could chase.  It also treated the slips as an inference from the receiver's
own behaviour -- one sample deleted at the collapse doubled the clean stretch
-- rather than as something measured.  Both of those are now settled, and the
second one changed the answer.

### Measuring the wire instead of the receiver

`tools/measure_timing_slips.py` reads the transmitter's symbol epoch straight
off a recorded tap.  A V.34 signal with excess bandwidth carries a spectral
line at the symbol rate in the squared envelope of its analytic signal, and
the phase of that line IS the epoch, measured against the 8 kHz bearer.  One
inserted or dropped sample moves it by exactly 360 x baud/8000 degrees -- 144
at 3200 baud -- and nothing else in a call looks like that.

    tools/measure_timing_slips.py reference-data/artifacts/dmodem-soak-0821-rounds/round1/tap/live-rx.g711 --from 61

On round1 the phase sits at -119 degrees, steps to -263 at t=129.6 s and back
at t=130.6: 28 steps in 290 s, net +7.2 ppm, arriving in bursts of three a
second apart early on and settling to a metronomic +1 every 12 s later.

The RTP is unbroken across every one of them -- 21365 packets, no loss, no
sequence or timestamp discontinuity, media clock within 4 ppm of wall clock.
So the slips are inside the peer's own audio generation, not the transport,
and `DM_RESAMPLER` on the tower remains the place to look if they are ever to
stop.  The receiver had been reporting 81 corrections against those 28 real
events, which is the first thing this measurement bought: most of what it was
correcting was itself.

### Four defects, each hiding the next

**The search span was wider than the thing it searched.**  The score a
candidate offset is judged by is the distance from the equalized symbols to
the lattice, and that is periodic in one symbol -- three samples at T/3 --
because a whole-symbol shift still lands every symbol on the constellation.
Searching +/-3 samples therefore offered every minimum twice, once at its own
position and once a symbol away, and the argmin picked between them on noise.
46 of 81 corrections on round1 were the far copy, 36 of them "+2.67", which is
-0.33 plus a symbol.  Each one moved the shell decoder within the data frame,
and the frame-phase sweep cannot undo that: it searches frame labels, not
single symbols.  The search now covers the half symbol either side and no
more, in sixths of a sample rather than thirds -- the quantum the peer slips
by is one 8 kHz sample, which is 1.2 T/3 samples at 3200 baud, and a
third-of-a-sample grid has no point within 0.13 of it.

**A slip is a passband delay, so it comes with a rotation.**  This is the one
that mattered, and it is pure bookkeeping about where the mixer sits.  The
T/3 ring holds complex baseband, mixed down by an angle indexed on the
ABSOLUTE sample count.  With the received analytic signal a(n) = b(n)e^(jwn),
a delay of D gives ring'(n) = b(n-D)e^(-jwD): reading D samples further on
recovers the right baseband sample **rotated by -wD**.  At 3200 baud low
carrier that is 82 degrees per 8 kHz sample.  The search corrected the delay
and left the rotation, which is exactly why it kept reporting a flat profile
with every candidate at 0.65 and nothing to choose between them -- the
correct sampling instant was in the list and still did not fit the lattice.
It also explains why recovery ever happened at all: 82 degrees is close
enough to 90, which V.34's differential mapping makes harmless, that the
fourth-power carrier estimator sometimes pulled a call back on its own.  That
is what the "lottery" was.  The scorer now derotates by the carrier loop's
standing phase -- which it never did, so it had been scoring a signal the
slicer does not see -- and by the phase the candidate offset implies, and an
adopted offset carries its rotation into the carrier loop.

**Everything adaptive was gated on a 256-symbol average.**  A slip shuts the
eye in one symbol, so the decision-directed LMS went on adapting hard onto
wrong decisions for the hundred symbols the average took to turn round --
walking off the very filter the slip search needs intact to find the new
instant.  A fast estimate (1/16 per symbol) now gates the LMS, the timing
loop and the carrier loop; the slow one still describes the call and drives
the frame-phase logic.  The search also runs after 48 symbols off the
constellation rather than 240.

**The frame-phase sweep could not return to its own best candidate.**  It
recorded absolute (super_frame, data_frame) pairs, and those are free-running
counters: writing a pair back at a later boundary shifts the labelling by
that pair minus whatever the counters naturally held THEN, which is not the
same alignment.  So a sweep that visited the right phase could never go back
to it.  The phase is now a relative shift in data frames, with an accumulated
position that names the candidate.  Two things had also been starving the
sweep outright: an equalizer restore reset its counter, and restores fire as
often as every 375 ms, so on round1 it never once passed step 1 of 112 in five
minutes; and the measurement window straddled the superframe boundary where a
candidate takes effect, so every candidate was scored partly on its
predecessor.

### What it is worth

Replaying round1 offline, symbols on the lattice go from 35.8% of the call to
**60.1%**, and the permanent-collapse mode is gone.  The old receiver decoded
perfectly for 68 s, hit the first burst of three slips, and was still white
145 s later with the wire provably quiet throughout; it now recovers within
20 s and runs 73 s clean.  Payload reaches the PTY in bursts for the first
time on this recording: searching the raw bit dump for the soak pattern finds
14 `U0` hits after the peer's DTE starts, five of the gaps between them exact
multiples of the 90-bit line -- real lines, not coincidence.

### What is still open, stated precisely

Frame-phase lock still does not hold.  With clean symbols the sweep locks at
100% ones and loses it about half a second later, and this is now the whole
of the remaining fault: 60% of the call has an open eye and only a few
percent of it is framed correctly.

Two leads, in order.  **The release rule cannot be right on a line carrying
data.**  It releases a lock at under 70% ones, and the soak pattern `U%07d\n`
through V.14 framing is mostly digits -- `'0'` is 0x30, which LSB-first
between a zero start bit and a one stop bit is three ones in ten.  A
correctly decoded pattern therefore reads 30-40% ones and is indistinguishable
from noise by that measure, so the receiver throws away good locks as soon as
the peer says anything.  The V.14 start/stop ratio is there for exactly this
and reads about 2x on those windows against a 3x lock gate -- close, and worth
measuring properly rather than tuning blind.

**But do not read too much into a window that reads well.**  Measured on the
one stretch of this recording that provably carries payload -- bits 2549148
to 2557684 of the dump, where five of the gaps between `U0` hits are exact
multiples of the 90-bit line -- the V.14 metric reads 32% at its best phase,
a ratio of 1.4x, and 51.9% ones.  That is about fourteen correct lines in the
ninety-five the window could hold.  So even the best region of the call is
only a sixth right, and the metric is reporting that honestly rather than
failing to see a good decode.  The fault is still in holding the alignment,
not in judging it.

A note on the arithmetic, since it is easy to get wrong and it decides
whether the sweep is fast enough.  `data_frame` counts MAPPING frames within
a data frame (p = 16) and `super_frame` counts data frames within the
superframe (j = 7), so the 112-candidate space is one superframe of 112
mapping frames -- 896 symbols, 280 ms at 3200 baud, which is V.34's superframe
to the millisecond.  A phase shift lands when `++data_frame >= p`, every 16
mapping frames, so every 40 ms.  The sweep step rate is therefore set by the
measurement window and not by the boundary, and moving the application to the
mapping-frame boundary would buy nothing.


## The lock metric could not see a correct decode (2026-08-21, later still)

The section above left the lock not holding, and named the release rule as
the first lead: the soak pattern is mostly digits, `'0'` is 0x30, and
LSB-first between a zero start bit and a one stop bit that is three ones in
ten, so a *perfect* decode of the pattern reads 30-40% ones against a rule
that releases below 70%.  That was the fault, and it was the whole of it.

**5217 pattern-line hits off the same recording, where the run before gave
14** -- and 5129 of the gaps between them are exact multiples of the 90-bit
line, so they are runs of the peer's real traffic rather than coincidences.
The receiver had been finding the phase, decoding correctly, and discarding
the lock the moment the peer's DTE said anything.

The evidence needed to judge a lock on a busy line was already being computed
and thrown away.  §9.6.3.3 builds the shell index r0 out of the ring indices
of the eight 2D symbols of a mapping frame, and the transmitter's own
construction bounds it to k bits.  An r0 that does not fit cannot have come
from a correctly grouped frame -- so it is a frame-phase check that owes
nothing to the content.  `bitstream_put()` truncates silently, so nothing had
ever looked.

Measured over round1, the separation is clean:

    correct-phase windows   0% in 194 of 202, never above 3%
    wrong-phase windows     3% or more in 92 of every 100

A standing lock is now judged on that where it is available, falling back on
the marks only where k is zero, and the sweep ranks candidates by it first,
weighted so that one percent of bad frames outweighs anything the marks can
show.

**Read line counts, not the ones fraction, from here on.**  The ones fraction
was the right instrument while the peer was idle and is actively misleading
once it is not: a correct decode of digits reads about the same as noise.
`ME_V90_UPSTREAM_BIT_DUMP` plus `tools/soak/upbits_align.py` -- or just
searching the dump for the pattern and checking the gaps are multiples of 90
-- is what says whether the upstream is working.

Still open: 60% of the call has an open eye, and the recovered lines are a
fraction of what the peer sent, so both the outage time after a slip and the
sweep's dwell are still worth attacking.  Neither is now a mystery.


## Live against the rig (2026-08-21): it works, and live acquisition does not

The offline work above was replay only, so it was run against the live
d-modem/slmodemd rig.  Four calls reached data mode.  Evidence in
`reference-data/artifacts/dmodem-soak-0821-shellfix/`.

**The fix does what it was meant to.**  One call
(`batcha/round1/try3`, 185 s) delivered **504 in-sequence upstream pattern
lines** with the peer's DTE transmitting from the first second.  That
configuration is the one the earlier notes record as hopeless -- "a whole
batch of calls with the peer transmitting from the first second never locked
at all" -- because the ones fraction cannot tell a correct decode of real
traffic from noise.  It locks now.

**Downstream is healthy**: 99.6% of pattern lines on one call (66489 of
66787, 298 missing), 98.6% on another.  One call read 50%; that is
call-to-call variance, not the pump rate -- the same `SOAK_PTY_RATE=5000`
gave 99.6% on the next call.

**But every live acquisition is poor, and it is 4 for 4.**  This is the thing
to fix next, and the measurement is unambiguous because
`batchb/round2` holds exactly one call, so there is no ambiguity about which
attempt the tap belongs to:

                          acquires at   fit     out-of-sample  call median  windows <0.05
    live                  sample   3047  98.3%         0.125        0.114          0.0%
    replay, same audio    sample 134663 100.0%         0.002        0.002         74.9%

Same samples, same code, fifty times better offline.  The other three live
calls acquired at 0.118, 0.119 and 0.125 -- never once the 0.002 the replay
reaches -- and each then ran its whole length at about 0.11, which is far
above the 0.05 the shell decode needs.  That is why the upstream delivers in
bursts on one call and nothing at all on the next: it is not the frame-phase
logic, which is now sound, but the equalizer the call is stuck with.

Live it fitted at ring sample 3047 -- 0.32 s of capture -- so B1 cannot have
been in the ring and the 98.3% in-sample fit was to something else.
`V34_V90_T3_VALIDATE_ERR` is 0.40, chosen to separate a real acquisition
(0.002) from a hopeless one (0.66), and it lets 0.125 through; the retry
machinery that exists for exactly this never fires.

**A tightened gate was tried and withdrawn.**  Requiring 0.05 while retries
remain, falling back to 0.40 on the last attempt, breaks the offline T/3
regression in `vpcm_loopback_test`: that case runs at 21600 bps, where the
constellation is far bigger and the honest out-of-sample distance is larger,
and its audio ends long before forty retries at 0.5 s each could run.  The
same rate-dependence already bit the power half of this check once -- see the
comment there about a constant ratio rejecting a perfect acquisition -- so an
absolute distance is the wrong shape for the gate.  It needs to be relative
to what that rate can achieve, or the retry needs to be driven by something
other than a fixed threshold.  Not guessed at here.

**A note on tuning `ME_V90_UPSTREAM_DD_MU`.**  A larger step clearly improves
the eye -- on the round1 tap the median symbol error goes from 0.073 at the
0.02 default to about 0.011 at anything from 0.05 up.  It is tempting to tune
it on recovered pattern lines, and that is a trap: across mu = 0.02, 0.05,
0.1, 0.2, 0.4 the line count reads 5217, 2, 12300, 4955, 2.  The swing is
whether the frame-phase sweep happened to lock on that run, not the step
size.  Tune on symbol error; read line counts only as an outcome.


## The acquisition gate, done properly (2026-08-21, later)

The section above ended with a tightened gate tried and withdrawn because an
absolute distance broke the 21600 offline regression.  The gate now judges an
acquisition by its SNR instead, and the live run that followed both validated
it and caught a regression in the first version of the retry around it.

**Judge it as an inverse SNR, not as a distance.**  Instrumenting the offline
T/3 regression settles the shape of the gate rather than arguing about it: at
21600 it acquires with an in-sample fit of 99.9-100% and an honest
out-of-sample distance of **0.053 to 0.074**, so the 0.05 threshold tried
first rejects a perfect acquisition.  Divided by the symbol power carrying it
the populations separate by a factor of thirty:

    21600 loopback, fit 99.9-100%   0.053-0.074 / 93-120 = 0.00058-0.00061
    9600 live audio replayed, good  0.002       / 7.1    = 0.00028
    9600 live, the poor one         0.125       / 7.2    = 0.0174

`V34_V90_T3_ACQ_GOOD_SNR` is 0.002, the geometric middle of the tightest gap
(at 21600 a closed eye reads 0.0056 against a good fit's 0.00061).

**The retry has to have a reachable fallback, and the first version did not.**
With 24 retries allowed, a live fifteen-second call rejected the same window
seventeen times, never reached the fallback, and delivered **no upstream at
all** -- strictly worse than the poor acquisition it was refusing.  Bounded to
six, the worst case is the old behaviour about three seconds later, and the
best window seen is adopted rather than the first.  Live confirmation: a later
call logged six rejects, then `settling for the best of 7 windows`, and
acquired.  The mechanism does what it says.

Retries are worth less on this peer than the count suggests, and it is worth
knowing why before raising it: B1 sits about 0.35 s past the E anchor, inside
the very first search window, so a later window contains no B1 at all.  A
retry buys another look at the SAME B1 with more wire either side of it.

### The live acquisition gap, with three explanations ruled out

Live never finds a good acquisition.  Across every call measured it lands at
0.088 to 0.229, and each call then runs its whole length at a symbol error
between 0.11 and 0.66 -- while the identical recorded audio replayed offline
acquires at 0.002 and holds a median of 0.002.  The gate makes this visible
and stops it making things worse; it does not fix it.

Ruled out, each by measurement:

  * **Ring length.**  `v90_upstream_replay` now takes the seconds of history
    to feed before a forced handover.  At 14, 2, 0.5 and 0.35 seconds it fits
    the same B1 at 100.0% for an out-of-sample 0.002 every time.  Live has
    about 0.3 s and that is not what is wrong.
  * **Different samples.**  The G.711 tap is written from the same buffer the
    modem then consumes -- `modem_engine.c`, immediately before the loop that
    feeds the V.34 receiver -- so live and replay see byte-identical audio.
  * **Different parameters.**  Both paths report the same negotiated frame
    parameters (`b=24 p=16 w=0 j=7 k=12 b1_symbols=128`), so the B1 template
    is identical.

  * **Anchor position.**  Sweeping the forced handover across a recorded call
    shows the fit is strictly BIMODAL: anchors from 52.8 s to 54.0 s all give
    `coarse=98.2% fit=100.0%` and 0.002, and anchors outside that 1.2 s
    plateau give `coarse=6-8% fit=17-19%`.  There is no intermediate regime,
    so live's `coarse=96.6% fit=98.3%` is not an anchor effect -- a bad anchor
    scores 6%, not 96.6%.
  * **Capture sub-sample phase.**  Live and the replay start their T/3 capture
    at different points in the 8 kHz stream, so the 8k->9.6k resampler sits on
    a different phase, and unlike a gain or a rotation that is not something
    the equalizer's complex taps can absorb.  Shifting the capture start
    through all six phases one 8 kHz sample at a time gives 100.0% and 0.002
    every time.
  * **Template state.**  `v34_build_expected_b1_tap_trellis()` builds a fresh
    transmitter per attempt, so the scrambler and trellis start clean, and its
    inputs are identical on both paths -- rate 9600, trellis 0, the same role,
    and no precoder in V.90 mode.

So live matches the right B1 at the right place with the right template and
still fits it at 98.3% where offline fits 100.0%.  Every difference cheap
enough to test from outside has been tested.  What separates the two is the
receiver STATE that a real call accumulates and a replay does not: live has
run the whole of V.8, Phase 2, Phase 3 and Phase 4 through the same
`v34_rx()`, while the replay's receiver is forced straight into Phase 4 CP RX
having seen a second of audio.  The next step is a direct comparison rather
than another hypothesis from outside -- and the reason it has not been done is
that the tool for it does not exist yet.  `v90_upstream_replay` drives the T/3
receiver alone, with `v34_force_v90_phase4_cp_rx()` putting it straight into
Phase 4 after a second of audio; it cannot accumulate the state a real call
does, which is precisely the difference under investigation.  And
`sip_v90_modem` has no file input.

So the enabling piece of work is a **full-engine offline replay**: feed a
recorded `live-rx.g711` into `me_rx_g711()` from the start of the call and let
the engine run V.8, Phase 2, Phase 3 and Phase 4 off it, exactly as the media
thread does.  The transmit side can be discarded, the same way the T/3 replay
discards it -- the peer's recorded audio already contains its responses, and
the engine's trajectory is deterministic given the same received samples.  If
that harness reproduces the live 98.3%, the fault is bisectable on the desk in
minutes; if it reproduces 100.0% instead, the difference is in the media path
rather than the modem, which is equally worth knowing.

This is the same conclusion, and the same shape of tool, that unblocked the
forty-second collapse earlier in this document.  It was worth more than
another night of dialling then, and the four live calls behind this section
say the same now.

## The Phase 2 CC notch was never retired (2026-08-23)

V.90's upstream is V.34-modulated, so it goes through the same receiver as a
plain V.34 call -- and through the same filter that cost that call 17 dB of
receive SNR (`docs/v34_data_mode_rates.md`).

`v8_result_handler()` puts a 30 Hz notch on **1200 Hz**, our own CC transmit
frequency.  Against the Phase 2 CC tones that is exactly right: both signals
are narrowband, they are 1200 Hz apart, and the notch removes our echo at no
cost to the 2400 Hz we are listening to.  From Phase 3 on it is the opposite.
The upstream is then a wideband V.34 signal -- 3200 baud on the low carrier
spans about 36 to 3620 Hz -- and 1200 Hz is deep inside it.  A 30 Hz notch is
an impulse response of some 266 samples, about 170 symbols at 3200 baud,
against the 63 symbols the equalizer spans, so the receiver cannot undo it.

**Nothing retired it.**  `start_v34_training()` disables the notch at 3200 baud
(91 Hz of carrier separation is too narrow to filter), `v8_result_handler()`
then re-enables it at 1200 Hz for Phase 2, and the only later clear is on the
fallback to plain V.34.  Every V.90 soak log in `artifacts/` shows exactly two
notch lines and no third.  The plain-V.34 fix does not reach this path either:
`v34_update_echo_policy()` returns immediately when `g_mod != ME_MOD_V34`.

`v90_retire_phase2_cc_notch()` now clears it when Phase 3 starts.
`ME_V34_ECHO=notch` keeps the old behaviour for an A/B.  The wideband NLMS
canceller is untouched -- it is gated on `g_mod == ME_MOD_V90` and is the right
tool against a broadband PCM echo, which a single notch never was.

### What it is worth, and what it is not

Two A/B pairs, `tools/soak/v90_notch_ab.sh`, upstream pumped for the whole call
(`SOAK_SOCK_ALWAYS=1`), measured as the bytes the upstream actually delivered to
our PTY:

| run | notch | upstream bytes | DATA-bit reports |
|---|---|---|---|
| A  | left in | 37394 (call dropped at 13 s) | 311 |
| A2 | left in | **0** | 0 |
| B  | retired | 341967 | 2906 |
| B2 | retired | 340407 | 2906 |

So the upstream path now runs for the whole call instead of stopping or never
starting.  **It does not fix the upstream decode.**  The symbols stay white in
every one of the four runs -- best `sym err` 0.648 and none at all with the
notch, 0.580 and 0.564 without, against 0.667 for symbols with no relation to
the lattice -- and not one intact `U%07d` pattern line arrives in any run.
Whatever is stopping this upstream from decoding, the notch was not it; that
work is the rest of this document.  The change is kept because the mechanism is
proven in the plain-V.34 path and a notch inside the received band that nothing
retires is a defect by inspection, not because it was measured to fix anything
here.

## The upstream's dominant impairment was our own echo canceller (2026-08-23)

The entry above was written against a receiver whose upstream was white, and it
closed by saying the notch was not what stopped it.  It was not, and the thing
that did is next to it: the NLMS echo canceller, unconditional on every V.90
call, was the largest noise source in the receive path.

Two defects, and the first one hid the second for months.

**(a) The Phase 2 notch retirement only ever fired on the first call of a
server process.**  `v90_retire_phase2_cc_notch()` guarded itself with a
`static bool retired`, which is process lifetime, not call lifetime.
`v8_result_handler()` re-arms the 1200 Hz notch for every call, so call 1
retired it and calls 2..N re-armed it and could never retire it again -- and on
this rig the call that reaches data mode is rarely the first.  Read the notch
lines in `reference-data/artifacts/v90-cap-20260822T130820Z-9600/server.log` in order: the
retirement appears once, against the first call, and the call that actually
reaches data mode (notch armed at line 7931, Phase 3 complete 8519, data mode
9698) has no retirement line at all.  That call ran its whole upstream at 0.139
from the lattice -- the same figure the plain-V.34 notch left behind, 17.2 dB.
`g_notch.active` is already the correct once-per-call guard, since the function
clears it and V.8 re-arms it, so the latch is redundant within a call and wrong
across calls.  It is gone.

**(b) The echo canceller was not cancelling an echo.  It was adding one.**
The canceller prints its own verdict every 8000 samples and nobody had read it:
across the soak runs in `artifacts/`, its effect on the receive RMS oscillates
around zero -- +0.2 to -0.4 dB, mean nil -- which is what a filter with nothing
to remove looks like.  The proof is in the batches where the received signal is
digital silence: `pre_rms=0 post_rms=106`, `pre_rms=0 post_rms=159`.  A filter
that turns silence into RMS 159 is not removing anything; it is injecting its
own transmit-driven misadjustment, and in V.90 the transmit reference is the
downstream PCM, measured 8.4 dB louder than the upstream we are trying to
receive.  Against a received upstream of RMS ~1240 that injection alone pins the
receive SNR at 18-22 dB.  A 31200 bit/s upstream at 3200 baud is 9.75
bits/symbol and wants far more, so the canceller was capping the exact quantity
it sat in front of.  There is no echo for it to find, either: peak normalised
cross-correlation between our transmit and our receive is 0.0068 over lags 0 to
1024, and a 512-tap least-squares fit of transmit into receive removes 0.307% of
the receive power -- 512/160000, exactly the bias of fitting that many taps to
that many samples.

It is the same shape of defect as the notch, and it hid for the same two
reasons: it is applied **after** the RX G.711 tap, so every recording of a live
call shows a clean signal and every offline analysis exonerates the wire; and no
loopback exercises it, because `v34_duplex_test` drives `v34_rx()` directly and
never runs the engine.

On V.90 the canceller is now opt-in (`ME_V34_ECHO=canceller`).  Measured back to
back on the same binary, four rounds each:

| | B1 out-of-sample distance | data-mode `sym err` min | intact `U%07d` lines |
|---|---|---|---|
| canceller on (`ME_V34_ECHO=canceller`) | 0.657, 0.675 | 0.548, 0.617 | 0, 0 |
| canceller off (default) | 0.226, 0.226, 0.226 | 0.165, 0.186, 0.165 | **399, 0, 730** |

0.667 is the distance for symbols bearing no relation to the lattice, so with
the canceller in, B1 itself was white out of sample and the eye never opened at
all.  The 399 and 730 lines are the peer's own traffic arriving intact on our
PTY -- the first upstream payload this path has delivered.  B1's in-sample fit
goes 98.6% -> 100.0% with it out, which is the same statement made where the
sequence is known.

`reference-data/artifacts/v90-ecoff-d-233840Z` is kept as the record of the 730-line call.

**What this did not fix.**  Payload is intermittent -- two of three data-mode
calls delivered it, and the median `sym err` is still 0.666, so the eye is open
in bursts rather than continuously.  Frame-phase lock still does not hold.

**Two things measured and ruled out along the way, so they are not re-run.**
The ordinary V.34 data path seeds its carrier loop's *frequency* from B1's two
halves, because a decision-directed loop cannot acquire a frequency once its
first decisions are wrong -- that is what made plain V.34 white above 12000
bit/s.  The T/3 upstream loop never had that seed, and this upstream is well
past that density, so it looked like the same defect.  It is not: the seed is
implemented (`ME_V90_UPSTREAM_B1_FREQ=0` disables) and the residual it measures
on a live call is **0.0229 deg/symbol, 0.20 Hz**, against the 0.1054 deg/symbol
that was fatal in V.34, and with the canceller out it reads -0.0001.  Residual
carrier is not this path's problem.  Precoding is not either: V.34 precoder
coefficients travel from the receiver to the transmitter, and this side only
ever builds MP type 0 (`v90_build_mp_type0()`), so a conformant peer transmits
unprecoded.

## The frame phase cannot hold because the symbols are marginal (2026-08-23)

"Frame-phase lock still does not hold" was the standing open item above.  It is
not a lock defect.  Measured on `reference-data/artifacts/goal-v90-073744Z` -- a live call that
reached data mode at 52000 down / 31200 up and delivered 730 intact `U%07d`
lines -- the receiver decodes cleanly for the first few seconds and then the
symbols leave the constellation permanently, and for the remaining 95% of the
call there is nothing for any phase metric to measure.  `v90_upstream_replay`
reproduces the whole of it off the recorded tap.

**The wire carries 36 dB and we are already getting 35.4 of it.**
`tools/v34_channel_bound.py`, pointed at the upstream tap with the equalized
symbols the receiver decided in the clean stretch, fits the best possible
fractionally-spaced least-squares equalizer and reports **37.4 dB in sample,
36.3 dB held out** at 81 T/2 taps.  The receiver's own figure over the same
window is **35.4 dB** (mean symbol power 726, mean squared distance to the
odd-integer lattice 0.208).  So it is within a dB of everything a linear
receiver can do, and there is nothing left to win at our end.

**31200 bit/s at 3200 baud is 9.75 bits/symbol, and that needs about what the
wire has and no more.**  The lattice spacing is 2 whatever the rate, so at
mean power 726 an uncoded symbol error rate of 1e-6 wants the noise at 4.75
sigma inside the half-spacing -- 39 dB -- and V.34's trellis coding returns
about 4 dB of that.  35 dB required against 36.3 available is nought to one dB
of margin, which is exactly the behaviour observed: it decodes while B1's
converged filter is fresh, any small disturbance tips it over, and because
every adaptive element in this receiver is gated on the symbols already being
good, it can never climb back.

**Four candidate causes for the collapse are measured and ruled out.**  Do not
re-run them.

- *The wire.*  Level flat at 147-150 RMS and out-of-band/in-band power flat at
  0.11-0.14 straight through the collapse instant.  The peer keeps sending the
  same signal.
- *A timing slip.*  `tools/measure_timing_slips.py` over the collapse: the
  first slip on this tap is at t=100.25 s, **six seconds after** the symbols
  are already gone, and there are none before it.
- *The sampling instant.*  The slip search fires 7238 times and the current
  position wins every profile it prints -- 0.41-0.46 against 0.60-0.71 at every
  offset in the half symbol either side.
- *Rotation, gain and residual carrier frequency.*  Swept offline over the
  dumped symbols (`ME_V90_UPSTREAM_SYM_DUMP`): the best of every gain 0.6-1.6,
  every angle, and every frequency +/-0.02 rad/symbol on a post-collapse window
  is **0.60**, against 0.667 for symbols unrelated to the lattice.  Nothing
  downstream of the front end can recover it.

**One real defect was found and fixed on the way.**  The equalizer
snapshot/restore pair was keyed on a fixed distance, `V34_V90_T3_FSE_KEEP_ERR`
= 0.20, while this receiver's settled operating point on this rig is 0.165-0.22
-- the threshold sat *inside* the healthy range.  So the recovery path fired on
a working receiver, installed taps from 3200 symbols ago, which raised the
error, which triggered the next restore: 287 restores, the first at 4.2 s with
the error at a healthy 0.213, and the error never below 0.3 again in the
remaining 107 seconds.  There was no middle zone either -- anything not good
enough to snapshot counted towards a restore.  The thresholds now come from the
receiver's own settled error (averaged over the first
`V34_V90_T3_ERR_BASE_SYMBOLS` after B1 hands over), with a do-nothing zone
between them.  On that recording the receiver holds to 7.3 s instead of 4.3 s
and the first restore is a genuine one on a real ramp.  It does not change the
outcome, because the outcome is set by the rate.

**Two instruments were lying and are fixed.**  The shell log printed
"shell bad 0%" both for a window in which every mapping frame was well formed
and for a window with no mapping frames at all -- opposite evidence, identical
text, and 1964 of 2829 windows on this call were the second kind while their
symbols were white.  It now reports the frame count.  And `v90_upstream_replay`
now takes `V90_REPLAY_VERBOSE`, without which the slip search, the gain sweep
and the offset profiles -- everything the receiver tried -- are invisible on a
replay.

**The rate was the lever, but it has to be pulled at Phase 2.**  36 dB supports
about 8 bits/symbol, so 24000 bit/s at 3200 baud should have margin where 31200
has none.  `ME_V90_UPSTREAM_MAX_BPS` capped the MP upstream-rate mask and the
receiver's B1 preparation, and that **does not work**: at a 24000 cap the
SmartLink rig replied to none of it -- **22 Phase-4 entries across ten
attempts, 14806 MP frames sent, zero MP' received**, while an uncapped control
on the same binary reached data mode on attempt 1 with 73 MP'.

The MP frame was not the problem in any way this end can see: bits 24:27 carry
`v90_upstream_mask_max_drn()` of the capped mask and bits 36:48 the mask
itself, the mask is an intersection with the peer's own offered set, and the
"offers no rate <= cap; echoing it uncapped" warning never fired.  What was
wrong is that **the rate is already fixed by the Phase 2 V.34 negotiation** --
the call trains "3200 baud, up to 31200 bps" -- and MP may select within what
that training established but not below it.  Capping the mask left one field
disagreeing with the INFO1 capability, with `v34_get_current_bit_rate()` and
with the pump itself, and the peer simply ignored it.

The cap therefore binds in `start_v34_training()`, on the `bps` handed to
`v34_init()`, where every later consumer inherits it by construction.  The V.90
call site already sets `g_mod` before calling in, so the flag is read before
the function overwrites it, in the same save/restore shape already used for
`g_v34_start_baud`.

**Measured on the rig at `ME_V90_UPSTREAM_MAX_BPS=24000`, two consecutive
calls, against 31200 on the same binary:**

| | 31200 | 24000 run 1 | 24000 run 2 |
|---|---|---|---|
| MP' frames | 0 in 22 Phase-4 entries | 73 | 73 |
| data mode | never | attempt 1 | attempt 1 |
| decision error per symbol | 0.17-0.21 | 0.044-0.063 | |
| clean symbol windows | 1.5% | 8.7% | 19.3% |
| longest unbroken eye | 4.3 s, 7.3 s | 29.6 s | 47.6 s |
| intact `U%07d` lines | 730, 399, 0 | 7945 | 12657 |

So the upstream now runs for half a minute or more at a stretch instead of a
few seconds, and delivers an order of magnitude more of the peer's own traffic.
The receiver's own readout agrees: it reports "this line will carry 24000 bit/s
against the 24000 asked for", where at 31200 it read 24000 against 31200.

**Still open.**  The eye still shuts eventually -- 19.3% of the best call is
clean, not all of it -- so this is a large improvement and not a cure, and the
frame-phase machinery above still has to survive the gaps.  And the rate is a
fixed environment variable, not something chosen from the measured SNR: closing
that loop is the same open item as `docs/v34_data_mode_rates.md`, and in the
end it needs V.34 12.2 renegotiation, because the only honest measurement of
this direction appears after the rate has been committed.

## What kills the 24000 upstream: the peer's first timing slip (2026-08-23)

With the rate right, the eye stays open for **48 seconds** and then shuts in a
single window -- 0.059 to 0.670, with `slips 0` reported -- and only flickers
back afterwards.  It is not a decay: read the CINR trace rather than the
average, or the constellation, and the shape is a cliff.

**The cliff is the peer's clock.**  `tools/measure_timing_slips.py` over
`reference-data/artifacts/goal-v90-p2cap-r2-103404Z` finds the first one-sample slip of the
whole call at tap t=121.25 s, against a B1 handover at 73.0 s -- data
**t=48.25 s** -- and the eye shuts at t=49.0 s.  There are seven slips in the
following eleven seconds, in the bursts this peer is known for.  Receiver-
independent, measured off the wire, and unambiguous.

**The slip search cannot recover it, and that is now bounded rather than
suspected.**  `v90_t3_slip_resync()` fires 4470 times over the rest of the call
and adopts nothing.  Two hypotheses for why were tested and both are wrong:

- *The equalizer had walked off, so every candidate was scored through a
  filter matched to nothing.*  Scoring the search through the known-good
  snapshot instead changes the profiles by 0.01 and the outcome not at all
  (240 of 1402 clean windows either way).  Not committed.
- *A slip is a passband delay and carries a phase, so the rotation term was
  wrong.*  `ME_V90_SLIP_ROT_SWEEP=1` sweeps 16 static rotations at the best
  offset: the best is 0.60 wherever you look, the values repeat with the
  lattice's own 90 degree period, and the angle
  `v90_t3_offset_rotation()` computes is already the minimum.  The term is
  right.

So no (offset, rotation) pair within half a symbol either side and a full turn
recovers the constellation, just as at 31200 no gain, rotation or residual
frequency did.  **Recovery from a slip needs a re-acquisition, not a nudge** --
something with the reach of the B1 acquisition, run again mid-call -- and that
is the open work.  A search over the state the receiver is already in has now
been shown twice not to be able to reach it.

Note for whoever picks this up: `slips 0` in the DATA-bits line is the Gardner
loop's own correction count, not a statement about the wire.  The loop is gated
on `sym_err_fast < V34_V90_T3_TIMING_TRACK_ERR`, so a slip closes the eye, the
gate shuts, and the loop stops adapting exactly when it is needed -- which is
why the count stays at zero through seven real slips.

## §9.6 rate renegotiation: implemented, and this peer does not answer it (2026-08-23)

The section above ends by concluding that recovery from one of this peer's
one-sample timing slips needs a re-acquisition with the reach of the B1 search,
not a nudge to the state the receiver is already in.  V.90 §9.6 is that
mechanism and it is now implemented: §9.6.1.1 has the digital modem send Rd for
384T on a data frame boundary, R̄d for 24T, optional TRN2d and then MP, and the
analogue modem answer with S, S̄, SCR, CP and -- after E -- **a fresh B1**,
which is exactly what our upstream receiver acquires against.  V.34 §11.6 says
the same procedure "can also be used to resynchronize the receiver without
going through a complete retrain".

What is in the tree: `v34_v90_upstream_carrier_lost()` (symbols at the white
level for a sustained second, against the receiver's own settled baseline),
`v90_request_rate_renegotiation()` and `v90_rate_renegotiation_start()`,
§9.6's data-frame-boundary rule taken at the boundary the engine already tracks
for the data mapper, §9.6.1.1's "condition its receiver to detect S, S̄ and CP"
by re-entering the Phase 4 receiver, and §9.6.1's timeout falling back to the
§9.5.1.1 retrain.  Rd's 384T is a separate constant from startup Ri's "at least
192T" (§9.4.1.1) because the two clauses differ.

**It is default off (`ME_V90_RENEG=1` enables), because this rig's analogue
modem does not answer it.**  Two live calls sent Rd for 384T on a data frame
boundary and received no CP at all; the peer's own log declares
`SILENCERETRAIN` and it retrains.  On this peer the procedure costs a retrain
and buys nothing, so the honest default is to leave the link alone.

**One real defect of ours fell out of the first of those calls.**  §9.6.1's
timeout runs from the Rd→R̄d transition, and that transition needs the peer's
CPt -- so a peer that never answers never starts the clock, and the transmitter
held Rd for the rest of the call, which is what provoked the retrain.  §9.6.1
also says the digital modem "may initiate a retrain at any time during a rate
renegotiation according to 9.5.1.1", so the wait for an answer is bounded as
well as the wait for E: three seconds, against a conformant answer of S (128T),
S̄ (16T) and an SCR of at most 2000 ms.

**Call-to-call variance is large and worth knowing before drawing conclusions
from one call.**  Upstream lines delivered at 24000 across the session: 7945,
12657, 7618, 0 and **29194**.  The last is the feature off and is the best
result this path has produced -- **100% of windows clean and a 115.2 s unbroken
eye, the whole call** -- because that call met no timing slip at all.  The 0 is
a call whose eye never settled (baseline 0.338 against the usual 0.045).  So
the Phase 2 rate cap remains the fix; §9.6 is insurance for a peer that
implements the other half of the clause.

## The rate/time/eye matrix (2026-08-24)

`tools/soak/v90_rate_matrix.sh` sweeps the upstream rate and
`tools/eye_summary.py` reports the eye at each one, two live calls per rate.
The table is `docs/v90_upstream_rate_matrix.tsv`.  Every figure is the
receiver's own distance from the V.34 lattice, where 0.667 is the value for
symbols bearing no relation to it -- a ceiling, not an error bar.

| rate | settled | CINR dB | clean% | hold s | lines |
|---|---|---|---|---|---|
| 19200 | 0.014 / 0.012 | 19.7 / 27.8 | 14 / 74 | 18.9 / 60.5 | 0 / 20433 |
| 21600 | - / 0.019 | - / 21.7 | - / 2 | - / 8.8 | 0 / 0 |
| 24000 | 0.045 / 0.039 | 35.3 / 24.6 | **100** / 7 | **115.4** / 21.4 | **29197** / 5621 |
| 26400 | 0.084 / 0.090 | 26.2 / 26.0 | 4 / 2 | 10.6 / 8.4 | 1206 / 2357 |
| 28800 | 0.301 / 0.292 | 27.9 / 28.8 | 0 / 0 | 0.5 / 0.7 | 36 / 19 |
| 31200 | 0.168 / 0.168 | 30.4 / 30.3 | 2 / 1 | 7.3 / 4.0 | 1295 / 649 |

**Three columns, three different stories, and only the first is about the
rate.**

*Eye quality follows the constellation-power law.*  The lattice spacing is 2 at
every rate, so `settled` is directly comparable across rows, and it should
scale as 2^(bits/symbol) at a fixed channel SNR.  Scaling from 19200's 0.013:
predicted 0.022 / 0.037 / 0.062 / 0.104 / 0.175 for 21600 through 31200,
measured 0.019 / 0.042 / 0.087 / 0.297 / 0.168.  Four of the five land on it.
So the channel SNR really is constant across the sweep and each 2400 bit/s
step spends margin exactly as theory says.

*Hold time does not follow the rate at all.*  19200 gave 18.9 s and then
60.5 s; 24000 gave 115.4 s and then 21.4 s.  The spread within one rate is
larger than the difference between rates, because hold time is set by when the
peer's clock slips, not by the constellation.  **A single call at a given rate
therefore says almost nothing**, which is why this harness does repeats.

*Payload follows hold time, not rate.*  The best row in the matrix is 24000 at
29197 lines -- a rate whose eye is three times looser than 19200's -- because
that call met no slip.  Across the plain-V.34 rate calls the same session the
proportionality is almost exact: 45.1 s -> 929 lines, 39.6 -> 751, 20.5 -> 390,
13.7 -> 284, 4.1 -> 91, 2.7 -> 58.

**Open, and reproducible: 28800 is anomalously bad.**  It reads 0.301 and 0.292
on its two calls against a predicted 0.104, three times worse than the law that
fits every other row -- and worse than 31200 above it, which matches its own
prediction (0.168 against 0.175) almost exactly.  Both repeats agree at both
rates, so this is not call variance.  Something about the 28800 configuration
at 3200 baud is wrong in a way 31200 is not; the downstream mapper is identical
across all six rates (D=23, K=18), so it is in the upstream V.34 constellation
or its frame parameters.  Worth noting 28800 at 3200 baud is exactly 9
bits/symbol, the only integer in the sweep.

**Practical consequence: 24000 is the rate to run here**, which is what the
Phase 2 cap already sets -- not because its eye is best (19200's is three times
tighter) but because it is the highest rate whose eye still has margin, and the
payload is set by uptime rather than by the rate.

## The 28800 anomaly is one collapse, and the receiver has no way back (2026-08-24)

The matrix row above reads 0.301 and 0.292 at 28800 against a power law that
fits every other rate, and reads it on both repeats.  It is not the
constellation, and it is not the line.  **`v90_upstream_replay` reproduces the
whole matrix off the recordings** -- 24000 100% of the call clean with a
115.4 s hold, 28800 17%, 31200 7%, the same numbers the live calls gave -- so
the question can be asked deterministically, on the desk, in fifty seconds a
run.

Replayed, `reference-data/artifacts/goal-matrix-115515Z/rate28800-r1` runs **19.7 s at 0.10 to
0.12 from the lattice with 0% bad shell frames -- exactly the figure its own
B1 out-of-sample check predicted** (0.107 at acquisition) -- meets a
disturbance at 19.5 s, and spends the remaining **95 s at 0.67**, the value for
symbols bearing no relation to the lattice.  The mean of those two stretches is
the 0.30 in the table.  Every rate acquires equally well and the ratio proves
it: distance over symbol power at the B1 check is 2.8e-4, 2.5e-4, 2.4e-4 and
3.1e-4 for 24000, 26400, 28800 and 31200.  One channel, one SNR, four
constellations.

**Why 28800 and not 31200: it is the highest rate whose eye is good enough to
lock and tight enough for a transient to look like a fault.**  The lock is
released on the shell-index check -- 9.6.3.3's r0 must fit in k bits -- which
owes nothing to what the peer is SENDING and was rightly chosen over the ones
fraction for that reason, but it owes everything to the symbols being right: a
ring index the noise moved puts r0 out of range exactly as a wrong grouping
does.  At 19.7 s the transient produced 4% bad frames, over the 3% threshold,
and the lock went.  31200 never locks in the first place, so it has nothing to
release; 24000 has the margin never to cross it.

**Then nothing can recover, and that is the deeper defect.**  Every adaptive
element in this receiver is gated on the symbols being near the constellation
-- the DD-LMS (`V34_V90_T3_TIMING_TRACK_ERR`), the timing loop, the
decision-directed carrier loop, and the slip search
(`V34_V90_T3_SLIP_ACCEPT_ERR`, 0.45, against 0.67) -- and each gate is right on
its own terms.  Together they are a trap: once the eye shuts there is no
decision to adapt on, so nothing adapts, so the eye stays shut.  The one escape
in the tree, restoring the last good equalizer, put back the filter that had
just stopped working, 255 times in that call, and never reopened anything.
Offline the collapsed symbols are not recoverable by any rotation or gain
either -- swept +/-45 degrees and +/-15%, 0.65 stays 0.62 -- so it is the
filter, not the carrier.

Two fixes are in, and one thing that looked like a third is not:

* **The frame-phase machinery now requires a healthy eye before it believes
  what it reads** (`v90_t3_phase_evidence_ok()`, `V34_V90_T3_PHASE_TRUST_MULT`,
  `ME_V90_PHASE_EYE_GATE=0` restores the old behaviour).  Neither the release
  rule nor the sweep score can separate a wrong grouping from symbols the eye
  no longer resolves, and the sweep compounds it: on rate28800-r1 it ran **1880
  sweeps**, stepping the phase every 0.1 s on symbols already at 0.67, each
  step resetting the Viterbi state.  A phase that is genuinely wrong leaves the
  symbols CLEAN -- 0.10 with 50% ones is the case that machinery exists for --
  so gating it on eye health costs it nothing it could ever have fixed.  24000
  still replays at 100% clean with its 115.4 s hold.

* **A diverged receiver can no longer report a perfect one**
  (`V34_V90_T3_DIVERGED_POWER`).  The lattice distance is not scale-invariant
  at the top end: the decision is `2*floorf(y/2) + 1`, and a float32 above 2^24
  has no fractional part left, so every symbol lands exactly on the grid.  A
  run whose taps had run away to a mean symbol power of **1.5e20** reported
  "decision error 0.0078, receive SNR 222.9 dB" for 75 seconds and looked, to
  every summary built on that number, like the best call ever recorded.  It is
  now named in the log and the equalizer is reset from the snapshot when it
  happens.

* **Blind (constant-modulus) recovery is built and is DEFAULT OFF**
  (`ME_V90_UPSTREAM_CMA=1` enables).  CMA is the one loop that needs no
  decisions, so in principle it is what reopens an eye that is shut, and it
  demonstrably can: episodes reached 0.11 and 0.12 from 0.68.  But those
  episodes were running against a dispersion constant that had fed back on its
  own output and reached 2.6e10, and with r2 correctly frozen from the settled
  symbols the loop no longer recovers these calls at all -- the clean fraction
  is unchanged on both 28800 recordings.  The 17% -> 82% that briefly appeared
  was the float32 artefact above, not a result.  What is kept is bounded and
  safe (r2 measured over 32000 settled symbols then fixed, the gradient
  normalised so the step is a fixed fraction of the taps whatever the
  constellation -- written with the bare `|y|^2 - r2` it diverges to NaN at
  28800 while looking stable at 9600 -- episodes capped at 1600 symbols,
  starting from the last good snapshot and putting it back on giving up).

**Open, and it is now the whole of the upstream's uptime problem: recovering a
receiver whose eye has shut.**  CMA from a snapshot is not enough on this
peer; what the collapse most looks like is a timing event that the slip search
cannot see because the slip search is itself gated off at 0.45.  Re-acquisition
-- which needs a B1 that has long gone -- or an ungated slip search run on the
band-edge timing recovery rather than on decisions, are the two candidates.

## The fourth-power carrier estimator was steering the frequency with noise (2026-08-24)

The section above left "recovering a receiver whose eye has shut" open and
named two candidates.  Neither was it.  **The slip search is not the answer**:
run verbose over the 28800 collapse it fires 6630 times and its profile is
**flat at 0.62-0.73 across every offset in the half symbol either side, while
the position it is already on scores 0.275** -- so the collapse is not a
re-alignable delay, and relaxing V34_V90_T3_SLIP_ACCEPT_ERR would only buy
noise.  **Nor is it the line**: 100 ms RMS over the collapse reads 303-318
throughout, dead steady.  **And it is NOT the DD-LMS ratchet**, which is the
fix the plain V.34 data mode needed for exactly this shape of failure and is
therefore the first thing to reach for.  Gating the T/3 DD-LMS on the
receiver's own settled error (0.096 on that call) rather than the absolute
0.35 makes it *much* worse: multiples of 3.0, 2.0 and 1.5 all collapse the
call after 2.0 s where the absolute gate holds it for 19.7 s.  **The
adaptation between two and four times the settled error is not the receiver
walking off -- it is what keeps it on.**  `V34_V90_T3_DD_GATE_MULT` is left in
at 0, with the measurement, so the next person does not spend the round.

What it actually is: **`v34_carrier_update()` switches from the
decision-directed loop to a fourth-power estimator when the symbols stop
meaning anything, and that estimator INTEGRATES ITS RESULT INTO THE
FREQUENCY.**  A fourth-power line is a real thing on the 4-point training
constellations this loop was written for; on the 768-point shaped
constellation V.34 uses at 28800 it is almost nothing, so the term adds noise
to the frequency -- and it runs exactly when the eye is shut, which is the
moment the receiver can least afford its frequency steered by a guess.  In the
log it is unmissable once you know: at the collapse the decision-directed
count freezes at 62538 and the frequency starts wandering, +0.00057, +0.00109,
+0.00048 rad/symbol.

`nda_freq_hold` holds the frequency while unlocked, and is set for the V.90
upstream loop only (`ME_V90_UPSTREAM_NDA=1` restores the old behaviour; the
plain V.34 path is untouched).  With the frequency held, the constant-modulus
recovery from the section above stops being worthless and becomes the other
half of the fix -- it was reopening the eye into a frequency the estimator had
meanwhile walked away -- so it is now **default on** at a step of 0.05
(`ME_V90_UPSTREAM_CMA=0` disables).

Measured over the rate-matrix recordings, one binary, both knob directions,
clean time and longest unbroken hold:

| row | before | after |
|---|---|---|
| 19200-r1 | 18% / 18.7 s | **69% / 36.5 s** |
| 24000-r1 | 100% / 115.4 s | 100% / 115.4 s |
| 26400-r1 | 9% / 10.6 s | 9% / 10.6 s |
| 28800-r1 | 17% / 19.7 s | **55% / 37.1 s** |
| 28800-r2 | 35% / 22.7 s | 35% / 22.7 s |
| 31200-r1 | 7% / 7.3 s | 7% / 7.3 s |

Nothing regresses, 24000 keeps its whole-call hold, and the two rows that move
are the ones that were collapsing.  Attribution: on 19200 the whole of the gain is the
frequency hold (18% -> 48%, with the blind loop contributing nothing either
way); on 28800-r1 the hold alone is 17% -> 23% and the blind loop takes it to
55%, which it cannot do without the hold.

A 48% -> 69% reading for the blind loop on 19200 appeared once and does not
reproduce: it came from a build whose dispersion constant was measured off the
wire as 75.9 where the constellation's own value is 76.0, and that 0.1%
difference is enough to change where a nonlinear loop ends up.  Treat the
blind loop's contribution as established only on 28800 and as chaotic
elsewhere.

**Read the clean TIME, never the window count.**  A white stretch emits short
windows and a clean one long windows, so a window-weighted percentage inverts
the answer -- it read 78% on a call that was 21% clean.

**Open.** 26400, 28800-r2 and 31200 still collapse and stay collapsed; the
blind loop fires on all of them and does not reopen the eye, and on 28800-r1
it diverges 22 times (caught by V34_V90_T3_DIVERGED_POWER, which restores the
snapshot, and that row is still the largest gain in the table).  Two of the
three collapse well before any lock could be blamed, so there is at least one
more mechanism here.

## Live verification, and the fact it turned up: no replay reproduces a live call (2026-08-24)

The rate/eye numbers above are all replays.  Run live against the d-modem rig
(reference-data/artifacts/live-verify-231747Z), same binary, both knob directions:

| row | fix on | fix off |
|---|---|---|
| 28800 | 1% clean, 0.7 s hold, fails at 0.9 s (x2 calls) | 0% clean, 0.7 s hold, fails at 0.9 s |
| 19200 | 1% clean, 1.7 s hold, fails at 1.1 s | never reached data mode |

**The fix is neither confirmed nor refuted live, because live never gets the
clean stretch it protects.**  It is also not harmful: the control arm, with
all three knobs disabled, fails at the same instant.

The reason is worth more than the result.  **The live receiver collapses
within a second of B1 and every offline path fed the identical recorded
samples runs for nineteen seconds.**  On
`reference-data/artifacts/goal-matrix-115515Z/rate28800-r1`, whose own live call failed at
0.7 s: `v90_upstream_replay` of its recording holds 19.7 s and reaches 55% of
the call clean, and `v90_engine_replay` -- which exists precisely to close
this gap, running V.8, Phase 2, Phase 3 and Phase 4 through the whole engine
off the same file -- holds 19.7 s as well, in `--fast` and in real time
alike.  Acquisition is identical to three decimal places (B1 fit 100%,
out-of-sample 0.103 against live's 0.107, symbol power 437.0 against 438.1),
so the two paths start in the same place.

Then they part, and the instrument that says how is the timing loop's own
frequency, printed in every DATA-bits line:

```
              slips  freq        sym err
live          0      +0.000002   0.106
              0      -0.000015   0.123
              0      -0.000051   0.151
              0      -0.000064   0.233   <- eye closing
              0      -0.000064   0.300
engine replay 0      +0.000023   0.118
of the same   0      +0.000006   0.115
recording     0      +0.000009   0.107
              0      +0.000009   0.107
              0      -0.000013   0.109
```

Live walks to -6.4e-5 samples per symbol -- **-64 ppm** -- inside half a second
and the eye shuts with it; the replay stays inside +/-2e-5 and stays open.  A
timing loop cannot invent a frequency offset out of samples that do not have
one, so **the live receiver is not consuming the samples the tap recorded**.
The tap is written in `me_rx_g711()` before anything else touches the buffer,
so a recording cannot carry a discrepancy introduced after that point, and a
frame the live path fails to hand to `v34_rx()` looks to the timing loop
exactly like a wire running slow.  Ruled out already: RTP (7076 packets, zero
sequence gaps, zero timestamp jumps, on both the matrix call and today's), the
notch and the canceller (both off, and both are downstream of the tap in the
engine replay too), the T/3 ring's history length (14 s, 2 s and 0.4 s all give
55%), and the feed block size (already 160, matching a 20 ms RTP frame).

**So every rate/eye figure in this document, and every improvement measured
against them, describes a receiver that is not experiencing the live path's
dominant impairment.**  That is the first thing to fix here, and it is
measurable without the rig once the discrepancy is instrumented: count the
samples `v34_rx()` actually receives against the samples the tap wrote.

### The live A/B, completed, and what the sample counter actually says

More live calls at 19200, which is the row where a replay and its own live
call agree on when the eye shuts (19.1 s against 19.0 s), so it is the one
worth running.  Counting only the calls that reached data mode -- the rig's
handshake fails intermittently in Phase 3/4, which none of this touches, and
those rows carry no information either way:

| arm | data-mode calls | hold | payload lines |
|---|---|---|---|
| fix on | 2 | 1.7 s, **40.7 s** | 1, **8586** |
| fix off | 1 | 39.2 s | 3429 |

At 28800 all five calls (three on, two off) collapse 0.9 s after B1 and
deliver 19-27 lines, so that rate says nothing about the change.

**Read that as "no harm, and the best live call of the session was with the
fix on", not as confirmation** -- two calls against one is not a measurement,
and the spread within one arm (1.7 s and 40.7 s) is larger than the
difference between the arms.  The defaults stay on because the mechanism
argument stands on its own and nothing regressed anywhere; they are one env
var to turn off (`ME_V90_UPSTREAM_NDA=1 ME_V90_UPSTREAM_CMA=0`).

**The sample counter is in and it does NOT show the defect it was built to
look for.**  It reports a steady 10% of arriving samples never reaching
`v34_rx()` -- and reports it on the healthiest live call in the session, the
one that held 40.7 s and delivered 8586 lines, as well as on the ones that
collapsed.  A shortfall that large would not let any call decode at all, so
it is almost certainly counting samples that are routed somewhere else by
design rather than samples that are lost.  `g_rx_audio_samples` now sits
between the two counters to say which, and offline `v90_engine_replay`
reports no shortfall at all through the same entry point, which is the
control.  **The live/replay divergence is still real and still unexplained;
this instrument has only ruled itself out as the answer so far.**

### The live A/B, finished: it does confirm, and the log says which piece

The last two calls changed the answer.  Every 19200 call that reached data
mode, with the release and sweep counts beside the payload:

| call | hold | payload lines | frame-phase releases | sweep steps |
|---|---|---|---|---|
| on r2  | 1.7 s  | 1 | 0 | 11 |
| on r5  | 40.7 s | 8586 | 0 | 0 |
| on r6  | **69.7 s** | **15100** | 0 | 1 |
| off r3 | 39.2 s | 3429 | 1 | 448 |
| off r5 | 65.7 s | **0** | 4 | 36 |

**23687 payload lines across three calls with the fix on, against 3429 across
two with it off** -- and payload is the honest measure on this path, not the
clean fraction.  `off r5` is the row that makes the mechanism visible rather
than statistical: it held an open eye for 65.7 seconds, 87% of its windows
clean, and delivered **nothing**, because it released the frame-phase lock
four times and spent 36 sweep steps hunting for a phase it already had.  That
is exactly the failure the phase-evidence gate exists to prevent, and no call
with the gate in released a lock at all.

So the live rig confirms the **phase-evidence gate** specifically: the counts
it acts on -- releases and sweeps -- separate the arms cleanly, 0 in every
"on" call against 1 and 4, and 0-11 sweep steps against 448 and 36.  The
frequency hold and the blind recovery were in the same arm and are not
isolated by this experiment; they keep the replay evidence and the mechanism
argument behind them, nothing more.

Three calls against two is still small, and the within-arm spread is large
(1.7 s and 69.7 s in the same arm).  What is not small is a 65.7-second open
eye delivering zero bytes with the gate out.

## The 28800 collapse: the equalizer the replay never inherits (2026-08-24)

Five 28800 calls die 0.9 s after B1 in both arms of that A/B, and every
offline replay of their own recordings holds.  That gap was read as evidence
that the live path was not feeding the receiver the samples the tap recorded.
It is not.

`v90_upstream_replay` on `live-verify-231747Z/on-28800-r1/live-rx.g711`
reproduces the live call's B1 exactly -- same acquisition, `B1-era distance
0.1055` against the live `0.1035`, same `B1 ended after 2 data frames` -- and
then does **not** collapse: symbol error stays at 0.10-0.12 and the timing
integrator inside +/-2e-5 for the whole file, where live walks to -6.4e-5
within half a second and reaches 0.66 symbol error by t=1.0 s.

Two things follow from measurements rather than argument:

* **Ring length is not the difference.**  Forcing the handover at the same
  instant with 14 s and with 0.4 s of history -- the live receiver had 0.35 s,
  prepare at bearer sample ~154,000 and E at ~156,800 -- produces trajectories
  identical to the printed digit: same `0.1055`, same `freq +0.000015`, same
  symbol error in every window.  The harness comment naming ring length as
  "the obvious suspect" can be retired.
* **The two receivers differ from the first data window, not from a later
  disturbance.**  Live and replay agree on the decision-directed carrier
  update counts (384, then 920) but not on the values in those same windows
  (`freq +0.000002` / `sym err 0.106` live against `+0.000015` / `0.115`).
  From t=0.4 s the counts part too -- live 1407 against 1448, then live's DD
  updates all but stop (1514, 1514, 1526) as the fourth-power loop takes over,
  while the replay keeps adapting on every symbol.

The receiver is deterministic in its input: no wall clock, no threads, no
block-size dependence (the T/3 resampler is exact-rational and carries its
state in a sample counter).  The echo canceller never ran in these calls and
the Phase-2 notch was retired before Phase 3, so `v34_rx()` sees the tap
byte for byte.  Same samples and same parameters with different trajectories
leaves receiver state at the handover, and there is exactly one piece of it
that a live call carries and a replay cannot:

```
    /* CP hypothesis acquisition may move the decision-aided phase tracker,
       but not the Phase-3 equalizer ... */
    cvec_copyf(s->rx.eq_coeff, s->rx.eq_coeff_save, ...);
```

`v34_v90_prepare_upstream_data()` restores the equalizer saved at entry to
Phase-4 CPt acquisition -- *after* the same function has retuned the carrier,
the shaper and the Godard coefficients to the selected upstream rate.  A
fractionally spaced equalizer's taps are a channel solution on the grid they
were adapted on.  Live, those taps come out of the real Phase 3/4; in the
replay `eq_coeff_save` is still the cold-start value, and the cold start is
the one that survives 28800.  It also fits the rate split: the same taps carry
19200's `b=48` and not 28800's `b=72`, which is why every 28800 call dies and
19200 calls run for a minute.

**Refuted by the live A/B, same day.**  `ME_V90_UPSTREAM_EQ_RESTORE=0` on a
live 28800 call reaches data mode on the first attempt and collapses on
exactly the old schedule: symbol error 0.087 at t=0.0, 0.215 at 0.4 s, 0.449
at 0.9 s, 0.602 at 1.0 s, with the timing integrator at -6.7e-5 by 0.4 s and
pinned at -6.9e-5 thereafter, and 22 intact U-lines out of 315,541 bytes over
a 105 s soak against the restored arm's 27 of 315,625.  A cold equalizer at
the handover changes nothing, so the state a live call inherits there is not
what kills 28800.  Capture: `reference-data/artifacts/eqoff-28800-r1/`.

That call also removes the other standing suspect.  Only 149 samples separate
its RTP arrivals from what reached the engine (7073 packets, 1,131,680 sample
times, 1,131,531 fed), against 2235 on `on-28800-r1`, and the two calls
collapse identically -- so packets lost below the tap are not it either.  And
the paradox reproduces on this fresh capture: `v90_upstream_replay` over its
own `live-rx.g711` holds 0.09-0.11 symbol error with freq inside +/-3e-5 for
the whole file.

What survives is the shape of the thing.  Every live 28800 call settles its
timing integrator at -6.4e-5 to -7.6e-5 -- about -70 ppm of the sample clock,
half a sample per second -- and settles there within half a second, while
every replay of the same samples settles at zero.  The next probe is the
resampler's phase relative to the wire rather than its coefficients: the
exact-rational 6/5 interpolator's output instants are fixed by the absolute
input index it started counting at, live starts that count at the prepare
call and a replay starts it wherever its search put the handover, and there
are five distinct phases.  Sweep the forced handover by one sample at a time
and see whether any offset reproduces -7e-5.

The knob and the seam log stay in either way.  Each seam logs the pair it is
reconciling --

```
Rx - V.90 upstream data prepare: equalizer saved at baud 4 carrier high,
    preparing baud 4 carrier low
```

-- so a mismatched baud or carrier assignment across that seam is visible in
the capture instead of having to be inferred.  `me_init()` also prints every
`ME_`/`V34_`/`VPCM_`/`SIP_`/`SPANDSP_` variable it was started with, because
the arms of the last A/B cannot be reconstructed from the logs it left.

### The phase sweep: the collapse reproduces offline, and it is periodic in 5

Shifting the forced handover one sample at a time moves the absolute input
index the exact-rational 6/5 interpolator starts counting at, and therefore
which input samples land on which of its five phases.  Over
`eqoff-28800-r1`'s own recording, at the instant its own search picks
(25.5 s), with 0.4 s of history:

| offset | B1-era | t=0.0 | 0.4 | 0.9 | 1.0 | freq settles at |
|---|---|---|---|---|---|---|
| k=0 | 0.1107 | 0.108 | 0.111 | 0.112 | 0.093 | ~0 |
| k=1 | 0.1113 | 0.125 | 0.114 | 0.132 | 0.112 | ~0 |
| **k=2** | **0.0940** | 0.087 | **0.215** | **0.449** | **0.602** | **-6.9e-5** |
| k=3 | 0.1112 | 0.111 | 0.111 | 0.111 | 0.091 | ~0 |
| **k=4** | **0.0936** | 0.088 | **0.183** | **0.424** | **0.674** | **-7.8e-5** |
| k=5 | 0.1107 | 0.108 | 0.111 | 0.112 | 0.093 | ~0 |

k=2 is the live call, digit for digit: 0.087, 0.125, 0.215, 0.321, 0.404,
0.449, 0.602 with the integrator pinned at -6.9e-5 is exactly what
`reference-data/artifacts/eqoff-28800-r1/server.log` recorded off the wire.  **The live
28800 collapse now reproduces offline from a recording**, which is what three
commits of live A/B were missing.

The period is 5, replicated: k=6, k=7 and k=9 match k=1, k=2 and k=4 to every
printed digit including the B1-era distance.  Two of the five phases collapse
and three hold, and the two that collapse are the two that fit B1 *closer* to
the lattice (0.0936/0.0940 against 0.1107-0.1113) before winding the timing
loop to -70 ppm.

**The 19200 control shows no phase sensitivity at all.**  The same sweep over
`on-19200-r6` gives B1-era 0.0118-0.0119 and symbol error 0.012-0.017 on all
five phases, with freq inside +/-3.5e-5 everywhere.  So this is not "the
interpolator is broken": 19200 sits ten times closer to the lattice than
28800 does, and a phase-dependent perturbation that is fatal at 0.11 is
invisible at 0.014.  28800 has no margin, and the phase is what tips it.

What is *not* established is that this is the whole live cause.  Live died
5/5 at 28800 while the sweep says 2 phases in 5 fail, so either the live
starting phase is not uniformly distributed -- the count begins at the
prepare call, whose instant is set by CP' acceptance and may well correlate
with the protocol's frame grid -- or the phase is one contributor on top of a
marginal eye.  The probe for that is cheap and needs no rig: log the prepare
sample mod 5 and compare it across the five 28800 calls already captured.

## The timing loop was the wrong instrument for a constellation carrying data

The previous section left "recovering a receiver whose eye has shut" as the
whole of the upstream uptime problem, with the collapse reproduced offline
and traced as far as the interpolator's phase.  It goes one step further
than that: **the thing that shuts the eye is our own timing loop**, and on
the reproducible failing phase it is provable in one line.

`v90_upstream_replay reference-data/artifacts/eqoff-28800-r1/live-rx.g711 ulaw 3200 28800
25.50025 0.4` -- the k=2 handover phase, which reproduces the live 28800
collapse digit for digit -- runs 0.087, 0.125, 0.215, 0.321, 0.404, 0.449,
0.602 with the timing integrator pinned at -6.9e-5.  With
`ME_V90_UPSTREAM_TIMING=0` the same samples through the same binary hold
**0.095 for the whole file**.  DD-LMS off, the carrier loop off and the blind
loop off all still collapse; only the timing loop's removal holds it.

The integrator value is a symptom, not the mechanism.  -7e-5 samples/symbol
moves the sampling position by 0.05 samples over the 0.4 s in which the error
goes 0.087 -> 0.215, which is far too little to close an eye; and it is
*pinned* rather than drifting because the loop's own track gate freezes it
once the error passes 0.35.  What actually happens is that the loop is
steering on noise.

### Gardner's error is data self-noise on anything but a training sequence

Gardner's detector is non-data-aided -- that is its virtue during acquisition
-- and its difference term is `(y[k] - y[k-1])`, so what it reports is
dominated by how far apart two RANDOM constellation points happened to fall.
That grows with the constellation while the true timing error does not.  The
V.34 training sequences this loop was built and tested against are four
points.  The V.90 upstream is carrying hundreds by 28800 bit/s.

`v34_gardner_test` now measures it, at a small offset because that is the
regime a loop in lock lives in.  Self-noise per unit of S-curve slope:

| detector | four points | 16 levels per axis |
|---|---|---|
| Gardner | 0.27 | **0.77** |
| decision-directed Gardner | -- | 0.48 |
| Mueller and Muller | -- | **0.00** |

Mueller and Muller (IEEE Trans. Comm. 1976) reads the residual intersymbol
interference the offset leaves on the neighbouring symbols rather than the
shape of the transition:

    e[k] = Re{ conj(a[k-1])*y[k] - conj(a[k])*y[k-1] }

Its expectation is `sigma^2*(h(T-tau) - h(T+tau))`, which is zero at tau = 0
with no data-dependent term at all -- hence a self-noise of nil, whatever the
constellation.  V.34 puts every point on odd integers, so the decisions it
needs are the same slice the DD-LMS already makes.

It is not simply the better detector: its error is built from the decisions
alone, so an instant far enough out droops the amplitude past the slicer's
boundaries, the decisions go wrong and its S-curve flattens exactly where a
loop would need to pull in.  Measured, on 16 levels per axis, the slope falls
from +0.2175 at +/-0.05 of a symbol to **+0.0004** at +/-0.15.  That costs
nothing here, because the fractionally spaced equalizer is fitted to B1 by
least squares and owns acquisition; the loop is only ever asked to track.

### Measured over the recorded rate matrix

`tools/v90_upstream_bench.sh` replays a directory of captures in parallel and
scores each on clean TIME -- never window counts, for the reason recorded
above.  One binary, the detector as the only variable, nine calls that reach
data mode, as total clean seconds:

| detector | total clean | 19200-r1 | 24000-r2 | 26400-r1 | 28800-r1 | 31200-r2 |
|---|---|---|---|---|---|---|
| Gardner (was the default) | 318.6 s | 47% | 34% | 9% | 54% | 2% |
| loop held still | 376.1 s | 16% | 36% | 67% | 55% | 21% |
| decision-directed Gardner | 390.2 s | 49% | 34% | 67% | 54% | 2% |
| Gardner, gains 5x slower | 420.6 s | 57% | 35% | 67% | 55% | 20% |
| **Mueller and Muller** | **492.0 s** | **85%** | **65%** | **86%** | 39% | 20% |

Two things worth reading off that table.  Holding the loop still is *better*
than running it at four of the rates -- which is what says the loop was
subtracting rather than adding -- and it is much worse at 19200, where the
eye has margin to spare and tracking is all that matters.  Every quieter
detector recovers both ends at once.  The longest unbroken hold on 19200-r1
goes 36.0 s -> **59.7 s**, and on 26400-r1 10.4 s -> **65.3 s**.

Mueller and Muller is now the default; `ME_V90_UPSTREAM_TIMING_DET=gardner`
restores the old detector, `dd` and `auto` select the other two.  The single
regression is 28800-r1, 54% -> 39%.

**A hybrid does not fix that and is measured: `auto` -- Mueller and Muller
while the error says the decisions are trustworthy, Gardner otherwise --
totals 379.5 s.** It recovers 28800-r1 to 54% and gives back 19200 (85% ->
53%), 24000-r2 (65% -> 19%) and 31200-r2 (20% -> 6%).  Switching detectors
inside a call disturbs the loop more than Gardner's noise costs, so the knob
is left in with the measurement beside it rather than adopted.

None of this touches plain V.34: `v34_gardner_update()` has exactly one
caller, the V.90 upstream T/3 receiver.

## What is left at 19200 is the wire, and it is measured

The section above changes the receiver.  This one says what is now in front
of it, live, at the rate the receiver is best at.

A live 19200 call on 2026-08-25 (`reference-data/artifacts/det-live3-104534Z/mm-r1`) acquires
B1 at an out-of-sample lattice distance of **0.011** and holds **0.013** --
an enormous margin, ten times better than 28800's 0.11 -- for 0.8 s.  Then:

    t=0.8  slips=0  e=0.013
    t=0.9  slips=0  e=0.048
    t=1.0  slips=1  e=0.099
    t=1.1  slips=1  e=0.085     ... and the call never returns to 0.013

**Two things follow, and the first contradicts the previous entry.**

**The replay of that call's own tap reproduces it**: clean 0.013 through
0.8 s, a whole-sample correction at 1.1 s, and 0.112 immediately after.  The
"no replay reproduces a live call" result stands only for the 28800 captures
it was measured on; here the disturbance is in the recorded samples, so it is
on the wire and not something the live path does to them.

**And the wire is slipping about once a second.**
`tools/measure_timing_slips.py` reads the transmitter's symbol epoch out of
the phase of the symbol-rate line in the squared analytic envelope -- it owes
nothing to our receiver -- and over the 6.5 s around that handover:

    t=162.05  +0.92 sample     t=166.25  -0.91 sample
    t=163.10  -0.90 sample     t=167.30  +0.91 sample
    t=164.10  +0.67 sample

Data mode starts at 163.0 s, so the collapse at t=1.1 s **is** the slip at
164.10 s.  For comparison the 2026-08-21 soak measured 28 slips in 290 s, one
per ten seconds; this is an order of magnitude worse, and it is the binding
constraint on a receiver whose eye is otherwise 0.013.

### Two corrections that look right and are not

**The timing loop's whole-sample correction must NOT be derotated.**  A slip
is a passband delay and the T/3 ring is mixed on the absolute sample count,
so the slip *search* derotates its own moves by
`v90_t3_offset_rotation()` -- 68.6 degrees a sample at 3200 baud on the low
carrier -- and it is tempting to conclude the loop's own corrections need the
same.  They do not, and the code comment beside the actuator already says
why: the loop takes the whole sample out of `acc` when it hands one back, so
the sampling position is continuous and there is no jump to undo.  Adding the
compensation injects a 68.6 degree kick that is not there: the same call goes
from 27% clean to 14%, and the error after the slip from 0.112 to 0.615.

**Arming the slip search relative to the settled error does not recover it
either.**  The search is armed on an absolute 0.35, which is blind on a call
that settles at 0.018 and steps to 0.112 -- a fault eight times its operating
point that never crosses the threshold.  Arming it at a multiple of the
settled error instead (`ME_V90_UPSTREAM_SLIP_MULT`, `V34_V90_T3_SLIP_MULT`)
gives **25% of the call clean at a multiple of 6 against 27% with the
absolute arm alone**, and 3 is no better: the search finds no offset that
scores better than the one it is on.  So whatever a bearer slip does to this
receiver is not a whole-sample move of the symbol instant that a T/3 search
can undo.  Default 0 -- the behaviour that predates it -- with the knob and
the measurement kept.

**Open, and it is now the whole of the live problem at 19200: survive a
bearer slip.** The eye is not the constraint any more; recovery is.  Whether
the slips are the peer's audio generation or the rig's resampler is not
settled here -- the RTP for this call has two losses, both 155 s before data
mode, and nothing during it.

### Note

`tools/measure_timing_slips.py` needs numpy, which the system python here
does not have and PEP 668 will not let pip install into.  A throwaway venv is
the way: `python3 -m venv /tmp/np-venv && /tmp/np-venv/bin/pip install numpy`.

## The bearer was never lossy — we were splicing the samples ourselves (2026-08-25)

Every entry above chases the upstream eye shutting mid-call, and the last one
left the live/replay divergence unexplained: a live call dies about a second
after B1 while both replays of its own recording hold nineteen seconds, with
the live timing loop walking to −64 ppm that the same samples do not contain.

**The bearer is not the problem, and that is measured, not assumed.** Over
every RTP trace in `artifacts/` — 1,436,859 packets, segmented by SSRC so
call boundaries are not counted as gaps — real loss is **35 packets, 13 gap
events, 0.0024%**. On `goal-matrix-115515Z/rate28800-r1` specifically there is
no loss at all: 7074 packets, and the RX tap holds 1,131,682 bytes against the
1,131,840 those packets carry, the 158-byte difference being the partial frame
at the end. Every sample the wire delivered reached `me_rx_g711()`.

**What killed the calls is `clock_recovery.c`, applied to the received
stream.** `modem_passthrough_get_frame()` asked `me_cr_get_adjustment()` on
every pulled frame and, when it answered ±1, duplicated the frame's last
codeword or dropped it. Across the twelve-call rate matrix:

| call | cr adjustments | outcome |
|---|---|---|
| rate24000-r1 | **0** | **115.4 s, 100% clean** |
| the other eleven | 8 – 81 | all collapse |

The only call in the matrix with no slips is the only one that ran clean.

### The cost of one slip, measured

`tools/inject_sample_slips.py` reproduces the edit byte-exactly on a recording
that has none — the RX tap is written *inside* `me_rx_g711()`, i.e. after the
splice, so a recording already contains whatever slips its own call injected
and can never show what they cost. Replaying `rate24000-r1`:

| injected | clean windows |
|---|---|
| nothing | **100%** (578/578), `sym err` 0.037, 0% bad shell frames |
| one duplicated codeword at 35 s | 2% |
| … at 50 s | 7% |
| … at 90 s | 49% |
| … at 70 s | 100% |
| … at 110 s | 99% |
| duplicate at 40 s, **opposite** slip at 60 s | 54% — it *recovers* at the second |

So a slip is not reliably fatal: three of five instants collapse to 0.68 for
the rest of the call, two are absorbed. One sample is 0.4 T at 3200 baud,
inside the half-symbol the receiver's slip search covers — but that search is
gated on the eye still being open, so it helps only when it fires first.
Surviving the eight slips a quiet call injects is that coin flip won eight
times, which is exactly why the zero-slip call is the only clean one.

That the *opposite* slip recovers a collapsed call is what proves the mechanism
is the **net sample offset** rather than the momentary disturbance.

### It was never closing a loop that needed closing

`cr_update()`'s error is RTP timestamp progression against **our host's wall
clock** — the two oscillators' mismatch. It never measures jitter-buffer
occupancy, and editing the payload of a frame the buffer has already handed
over cannot influence occupancy either. Meanwhile the V.34-family receivers
downstream carry a fractional interpolating timing loop whose entire job is
that same mismatch, continuously and without splicing; `v34_gardner_test`
asserts it tracks 50 ppm, against the 7.2 ppm the peer actually drifts
(`tools/measure_timing_slips.py`). The correction duplicated the receiver's
job in the one way the receiver cannot absorb.

The splice is now off by default (`ME_RX_CLOCK_SLIP=1` restores it for A/B
work) and gated identically on all three receive paths — the linear one never
consulted the existing gate at all. `cr_update()` is still fed, because drift
is worth measuring; only the splice is gone.

### Loss concealment, and why 160 samples is not one number

A lost packet used to *delete* 160 samples: `get_frame()` returned nothing and
the code fed nothing. Whether that matters depends on the symbol rate, because
160 samples is a whole number of symbols only at some of them — 64 at 3200
baud, 60 at 3000, 48 at 2400, but **68.58 at 3429 and 54.86 at 2743**, where a
lost packet is a fractional-symbol step of exactly the lethal kind. Replayed at
3200 baud, losing one packet the way we did costs 1% of the call and concealing
it costs nothing (99% vs 100%). The receive path now feeds a frame of fill
(0xFF u-law, 0xD5 A-law) when nothing arrives, so the stream keeps its length,
and reports `concealed_frames` beside the RTP trace's sequence gaps.

**Caveat on scope.** The recordings already contain the slips their own live
calls injected, so no replay can show the fix's live benefit — that needs a
live A/B on the rig, and it is the open confirmation. What is established here
is the cost of the operation removed, and that the operation had no loop to
close. Note also that the −64 ppm live/replay divergence is consistent with
this (a spliced stream is not the recorded stream) but is **not** thereby
proven to be its only cause.

### Validated by undoing the splices on the real calls (2026-08-25)

The injection experiment above measures what a slip costs a clean call. The
converse is the one that answers "does this lengthen connects", and the
recordings can answer it: because the tap is written inside `me_rx_g711()`,
*after* the splice, every recorded call carries its own splices, and the
server log records each one's sign and brackets it in time between two
DATA-bits lines. `tools/desplice_call.py` undoes them — a −1 (a dropped
codeword) by inserting one, a +1 (a duplicated one) by deleting one. Position
inside the bracket does not matter, because a splice is a net sample offset:
the compensating edit restores alignment for everything after it wherever it
lands, corrupting only the ~1600 samples in between. That corruption is damage
the real fix does **not** cause, so these figures understate it.

`tools/desplice_matrix.sh` replays every call twice. Scored on clean **time**
and longest unbroken hold, never window counts — a white stretch emits short
windows and a clean one long windows, so a window-weighted percentage flatters
a call that spent its seconds white:

| call | splices | as-taped clean / hold | de-spliced clean / hold |
|---|---|---|---|
| rate19200-r1 | 3 | 100.7s / 59.8s | 114.8s / **114.8s** |
| rate19200-r2 | 11 | 114.8s / 114.8s | 114.5s / 89.7s |
| rate21600-r2 | 24 | 35.5s / 19.0s | **132.0s** / 61.7s |
| **rate24000-r1** | **0** | 115.4s / 115.4s | **115.4s / 115.4s** |
| rate24000-r2 | 6 | 81.5s / 44.9s | 93.8s / 43.0s |
| rate26400-r1 | 11 | 98.0s / 65.5s | 109.6s / 66.2s |
| rate26400-r2 | 16 | 8.4s / 8.4s | **96.6s** / 69.9s |
| rate28800-r1 | 5 | 45.3s / 25.5s | 108.7s / 44.4s |
| rate28800-r2 | 10 | 22.7s / 22.7s | 57.9s / 34.7s |
| rate31200-r1 | 13 | 8.3s / 8.3s | **100.7s** / 52.7s |
| rate31200-r2 | 9 | 24.1s / 21.6s | 102.9s / 54.6s |
| **total** | | **654.7s / 505.9s** | **1146.9s / 747.1s** |

**+75% clean time and +48% longest hold.** Ten of the eleven improve;
`rate19200-r2` is the one regression (hold 114.8s -> 89.7s), and it is the call
with the widest brackets, so its compensating edits are the least well placed.

**`rate24000-r1` is the control and it is exact.** It is the only call with no
splices, and de-splicing it returns **+0.0s clean, +0.0s hold** — byte for
byte the same result. A method that changed a call with nothing to undo would
be measuring its own edits; this one does not.

Two ordering facts sit beside it. Counting only in-data splices, the collapse
follows the first one within **0.4–0.9 s** in five of the eleven calls
(18.1->19.0, 14.6->15.3, 8.5->9.2, 10.2->10.8, 8.2->8.6) — the timescale of the
adaptive loops walking off after a disturbance. In the other six the collapse
comes first, so splices are **not** the sole cause of every collapse.

**What this is not.** It is a measurement of the receiver on a reconstructed
stream, not of a live call. The live A/B remains open, and note that the
replay of `rate19200-r1` holds 60 s where its own live call died at 19 s: the
recording contains the splices and the replay survives them longer than live
did, so the live/replay divergence of 2026-08-24 is **still unexplained** and
is not resolved by this. What is established is that removing these edits
lengthens the connection substantially on every real call that has them.

### The live A/B: confirmed, and it does not touch the handshake (2026-08-25)

Twelve live calls against the rig at 19200, six per arm, **arms alternated
rather than run in blocks** so a drifting rig cannot masquerade as an effect,
one binary, `ME_RX_CLOCK_SLIP` the only variable. Each run greps its own
server log to confirm the knob took effect in that call.
`reference-data/artifacts/slip-ab-211840Z/`, harness `tools/soak/v90_slip_ab.sh`.

| arm | calls | reached data mode | clean | longest hold | U-lines | splices |
|---|---|---|---|---|---|---|
| fixed (default) | 6 | 2 | 228.4s | 228.4s | **46716** | **0** |
| slip (`ME_RX_CLOCK_SLIP=1`) | 6 | 2 | 180.8s | 147.5s | 6727 | 22 |

**Data-mode reachability is identical — 2 of 6 either way — so the change does
not touch the handshake.** That matters, because the first two calls of the
session came out 0/2 fixed against 2/2 slip and looked like a regression. It
was chance: across 228 recorded runs in `artifacts/` the base rate of a run
reaching data mode is 0.57, which puts that split at p≈0.06, and a Fisher
exact test on 0/2 vs 2/2 is p≈0.17. **Do not read a live arm before it has
finished** — a run's directory exists from the moment it starts, and scoring it
early reports a call that has not happened yet as a failure; that misread
happened twice here before `slip_ab_summary.py` learned to wait for
`v90_notch_ab.sh`'s last line.

Conditioned on the calls that reached data mode, two per arm:

- **Both fixed calls held the entire call unbroken** — 114.8s and 113.6s with
  `clean == hold`, i.e. not one window left the lattice — and delivered
  **23353 and 23363 intact `U%07d` lines**.
- The slip calls: one broke at 35.0s after 19 splices (6727 lines), the other
  had only 3 splices, held 112.5s, and delivered **zero**.

**6.9x the payload, and every fixed call ran the whole call clean.** Read the
line counts, not the byte percentages, and note the two arms' clean seconds
(228.4 vs 180.8) understate it badly: the slip arm's second call contributes
112.5 clean seconds that carried no payload at all.

**Honest limits.** Two data-mode calls per arm is small, and the arms are not
separated on longest hold (114.8s vs 112.5s) — what separates them is that the
fixed arm did it on *both* calls and delivered payload on both. That
`slip-r2` held a clean eye for 112.5s and delivered nothing is the
frame-phase-lock problem of the entries above, which is independent of this
change and still open; it is also why payload is not purely a function of hold.
The 3-splice call surviving while the 19-splice call broke at 35s is exactly
the dose-response the offline injection predicted.

### The same A/B at 28800 (2026-08-25)

19200 gave only two data-mode calls per arm. 28800 gives twelve for twelve, so
this is the properly paired comparison — and it is the rate the offline work
found collapsing hardest, which makes it the sharper test.
`reference-data/artifacts/slip-ab-28800-001150Z/`.

| run | clean | longest hold | splices | U-lines |
|---|---|---|---|---|
| fixed-r1 | 40.7s | 31.5s | 0 | 9588 |
| fixed-r2 | 22.1s | 22.0s | 0 | 5800 |
| fixed-r3 | 22.3s | 20.9s | 0 | 0 |
| fixed-r4 | 31.6s | 31.5s | 0 | 7650 |
| fixed-r5 | 31.6s | 31.5s | 0 | 7650 |
| fixed-r6 | 31.6s | 31.5s | 0 | 7650 |
| **fixed** | **179.9s** | **168.9s** | **0** | **38338** |
| slip-r1 | 17.4s | 9.3s | 28 | 0 |
| slip-r2 | 9.3s | 7.5s | 38 | 2247 |
| slip-r3 | 14.2s | 8.5s | 8 | 3478 |
| slip-r4 | 34.3s | 19.1s | 5 | 5196 |
| slip-r5 | 3.3s | 3.3s | 7 | 0 |
| slip-r6 | 23.4s | 23.4s | 7 | 6059 |
| **slip** | **101.9s** | **71.1s** | **93** | **16980** |

**1.77x the clean time, 2.4x the longest hold, 2.26x the payload, six of six
reaching data mode in both arms.** As at 19200, reachability is untouched.

**Three of the fixed rows are identical to the decimal (31.6/31.5/7650) and
that is not a harness fault** — it was checked, because live calls do not
repeat like that. The server logs differ in size, so the calls are distinct;
what is identical is *where a slow drift crosses the 0.30 cutoff*. At 28800 the
eye sits at 0.23-0.25 for the first half-minute and then creeps, so the metric
is measuring a threshold crossing rather than an event, and the deterministic
drift rate puts the crossing in the same place. **So check the threshold
sensitivity before believing any of these numbers at this rate** — swept from
0.20 to 0.40 the fixed/slip ratio is 1.86, 1.82, 1.77, 1.79, 1.73, i.e. flat.
The conclusion does not depend on the cutoff. The payload counts do not depend
on it at all.

**What this does NOT say: 28800 is not fixed.** Both arms are white for most of
the call — median `sym err` 0.663 (fixed) and 0.665 (slip), with only 11% and
6% of windows under 0.30. The splice was one impairment on top of the collapse
described in the entries above, not the collapse itself. Removing it roughly
doubles what the rate delivers; it does not make 28800 hold.

Note the window-count trap again: fixed produced *fewer* windows (12938 vs
14272) while being clean for longer, because a clean stretch emits long windows
and a white one short ones. Read seconds and line counts.

### The same A/B at 31200 — the direction agrees, the attribution does not (2026-08-25)

`reference-data/artifacts/slip-ab-31200-010059Z/`, same harness, six calls per arm.

| run | clean | longest hold | splices | U-lines |
|---|---|---|---|---|
| fixed-r1 | — | — | — | no data mode |
| fixed-r2 | 113.9s | 113.9s | 0 | 22892 |
| fixed-r3 | 103.5s | 92.6s | 0 | 19141 |
| fixed-r4 | — | — | — | no data mode |
| fixed-r5 | 115.6s | 115.6s | 0 | **0** |
| fixed-r6 | 100.1s | 45.1s | 0 | **0** |
| **fixed** | **433.1s** | **367.2s** | **0** | **42033** (4 of 6 in data mode) |
| slip-r1 | — | — | — | no data mode |
| slip-r2 | 11.7s | 11.7s | 6 | 2373 |
| slip-r3 | — | — | — | no data mode |
| slip-r4 | 1.0s | 1.0s | **0** | 170 |
| slip-r5 | — | — | — | no data mode |
| slip-r6 | 19.7s | 19.7s | 6 | 4100 |
| **slip** | **32.4s** | **32.4s** | **12** | **6643** (3 of 6 in data mode) |

On its face that is 13.4x the clean time and 6.3x the payload, flat across
thresholds 0.20–0.40 (13.5/13.4/13.4/13.3/13.3). **Do not report it that way.**

**The slip arm barely spliced at this rate — 12 corrections across six calls,
against 93 at 28800 — so the two arms were running nearly the same
configuration, and a 13x gap between configurations that hardly differ is
mostly variance.** The tell is `slip-r4`: it made **zero** splices, which makes
it a fixed-arm call in all but the environment variable, and it managed 1.0s.
Pooling both arms by what each call actually *did* rather than which arm it was
in: 0 splices gives 113.9, 103.5, 115.6, 100.1 and **1.0** (mean 86.8s, n=5),
more than 0 splices gives 11.7 and 19.7 (mean 15.7s, n=2). The direction
survives that pooling, but with n=2 in one group and an outlier in the other it
is not an effect size worth quoting.

**What 31200 does establish** is the thing the offline matrix said was
impossible: `fixed-r2` ran **113.9s — the entire call — unbroken**, and
delivered 22892 lines, at the rate the recorded matrix scored 2–20% clean and
"never locks".

**And it shows the frame-phase problem is the binding constraint here, not the
splice**: `fixed-r5` held a clean eye for the whole 115.6s and delivered
**zero** payload, as did `fixed-r6` over 100.1s. Two of the four fixed
data-mode calls produced an open eye and no data. That is the lock problem of
the entries above, untouched by this change and now the dominant limit at this
rate.

**Summary across all three rates.** Direction is consistent everywhere;
attribution is strongest where the arms actually differed:

| rate | data mode f/s | clean f/s | U-lines f/s | splices in slip arm | attribution |
|---|---|---|---|---|---|
| 19200 | 2/6, 2/6 | 228.4 / 180.8 | 46716 / 6727 | 22 | fair, but only 2 data-mode calls per arm |
| 28800 | 6/6, 6/6 | 179.9 / 101.9 | 38338 / 16980 | 93 | **strongest — paired, and the arms really differed** |
| 31200 | 4/6, 3/6 | 433.1 / 32.4 | 42033 / 6643 | 12 | weak — arms barely differed, large variance |

## The frame-phase lock: one real fix, one idea that failed (2026-08-25)

The 31200 A/B left "an open eye and no data" as the binding limit: two of four
data-mode calls held a clean constellation for 100-115 s and delivered nothing.

### What the failing call actually shows

`fixed-r5` of `reference-data/artifacts/slip-ab-31200-010059Z`: 115.6 s clean, `sym err` 0.16,
**0 payload**. Its sweep made **73 steps of 112 and never completed** — zero
"phase sweep done" lines in the whole call. So the enumeration never finished,
the best candidate was never restored, and the receiver sat on whatever phase
it had.

**The sweep's permission was gated on the wrong yardstick.**
`v90_t3_phase_evidence_ok()` judges the eye *relative* to what this call's own
settled at, but the sweep branch re-tested it against the absolute
`V34_V90_T3_SWEEP_ERR` of 0.15. 31200 decodes happily at 0.16-0.23 —
comfortably inside the 0.30 at which the constellation is still open, and
entirely outside 0.15. Measured on that call: **2% of its 2976 windows were
under 0.15**, and the peer was never idle so `idle_seen` never became true.
The sweep was permitted in one window in fifty. Fixed by dropping the second,
absolute test and keeping the relative one plus the episode cap
(`ME_V90_SWEEP_EYE_ABS=1` restores it).

**Live A/B at 31200, six calls per arm, arms alternated:**

| arm | calls | data mode | clean | longest hold | U-lines |
|---|---|---|---|---|---|
| relative gate (fix) | 6 | **5** | **552.3s** | **463.2s** | **81642** |
| absolute gate (old) | 6 | 4 | 283.4s | 230.7s | 48810 |

**1.95x the clean time, 2.0x the longest hold, 1.67x the payload.** It does
**not** eliminate the failure: `relgate-r5` still held 111.8 s of clean eye and
delivered zero.

### The confirmation stage — built, measured, and turned off

The first diagnosis was that the sweep judges each of its 112 candidates over
one 1200-bit window (~15 mapping frames), which is enough for the marks on an
idle line and not for the 9.6.3.3 shell bound on a busy one: at the measured
4% per-frame overflow rate of a wrong phase, 0.96^15 = 0.54, so a wrong
candidate reads clean about half the time. On `fixed-r5`, **9 of the 73
candidates visited scored zero bad frames** and the score could not choose
between them. That arithmetic is still right.

The fix built for it — shortlist the survivors of the coarse pass, re-measure
each over 9600 bits (~130 frames, 0.96^130 = 0.005), lock on shell evidence
alone — **is off by default, because the one live call in which it ever ran
says it does not work.** `relgate-r5` is the only call of the twelve whose
sweep reached its completion branch (784 steps, 7 completions); it locked five
times on shell evidence and delivered **zero** payload, while the other eleven
locked on marks and carried ~20000 lines each. Either the shell bound over 130
frames is still not enough to choose among the coarse survivors, or this
implementation takes the first clean candidate where it should take the best.
`ME_V90_PHASE_CONFIRM=1` enables it; the code and the reasoning are left in
place because the diagnosis is still the right starting point.

### Two facts worth keeping

**Idle marks are phase-AMBIGUOUS.** Displaced five data frames from the phase
B1 pins, offsets 5, 6 and 7 all read **100% ones** while the peer was idle, and
only when its DTE began sending did the wrong ones fall to 51% and 35%: a wrong
grouping still decodes a continuous mark to a continuous mark. So a lock taken
on marks during idle can be a wrong phase that merely looks right, and the
search must be run against traffic. Both stages now exclude idle windows.

**The failure has no offline reproduction, and that is now established rather
than suspected.** Every tap in the tree arrives on the correct phase with the
peer idle, so phase 0 locks on 100% marks after 0 steps and the sweep is never
asked a hard question. Five recordings replay byte-identical with every knob
here on or off (22058/30721/28727/14575/2510 lines). `ME_V90_PHASE_NO_MARKS=1`
denies the content-dependent locks and `ME_V90_PHASE_FORCE_OFFSET=n` displaces
the decoder n data frames, which together reproduce the *conditions* — but
even then both arms recover, so the live failure has an ingredient these
recordings do not carry. Note the offset must be applied where **B1 ends**, not
at acquisition: applied earlier it is absorbed by B1's own pinning and only the
bookkeeping counter moves, which made the first version of that test report
"offset 5" while decoding perfectly.

### The same gate A/B at 28800 — a null result that corrects the 31200 one (2026-08-25)

`reference-data/artifacts/gate-ab-28800-*`, six calls per arm, alternated, confirmation stage
now off so the gate is the only variable.

| arm | calls | data mode | clean | longest hold | U-lines |
|---|---|---|---|---|---|
| relative gate | 6 | 6 | 197.0s | 185.4s | 39313 |
| absolute gate | 6 | 6 | 203.7s | 182.5s | 45839 |

**No difference, and the reason is mechanical: all twelve calls made ZERO sweep
steps.** Every one started with the peer idle, read 100% ones and locked on
marks at step 0, so the sweep never ran and the gate that governs it could not
matter. The two arms were the same binary in effect. This is a null result with
a mechanism, not evidence against the gate fix.

**It does, however, correct what the 31200 A/B was reported to show.** Splitting
those twelve calls by whether the peer was transmitting when data mode began:

| | calls | delivered payload |
|---|---|---|
| idle at data-mode start | 19 | **18** |
| **busy at data-mode start** | **2** | **0** |

(21 data-mode calls, both gate A/Bs pooled.)

**Both zero-payload calls in the 31200 A/B are the two busy-start calls, one in
each arm** — `absgate-r2` (49% ones, 15 sweep steps, 0 lines) and `relgate-r5`
(48% ones, 784 sweep steps, 0 lines). Every idle-start call in both arms
delivered 12000-22000 lines. So the aggregate 1.95x/1.67x reported for the gate
fix came **entirely from idle-start calls, where the sweep gate is irrelevant by
construction** — it is call-to-call variance in how long each held, not the
fix. That claim was confounded and is withdrawn.

What the gate fix does demonstrably do is let the sweep run when it is needed:
784 steps against 15 on the two busy-start calls. **It does not rescue them.**

**The real determinant of this failure is now measured, and it is not the rate
and not the sweep gate: it is whether the peer is transmitting when data mode
begins.** Idle, and the marks lock the phase at step 0 and the call works.
Busy, and the marks are unavailable — and, per the ambiguity noted above, would
be useless anyway — so the phase must be *searched*, and the search does not
work, in either arm, at either rate. That is the whole of the remaining problem,
and it is why 28800 showed nothing: the rig happened to give it twelve idle
starts.

The one idle-start call that delivered nothing (`relgate-r2` at 28800) is a
separate story worth noting: its shell evidence was computed over **16-17 frames
per window** where a working call gets 60-67, so it was judging phases on a
quarter of the evidence.

### Sweeping is not what breaks the busy-start call (2026-08-25)

The 28800 gate A/B established the determinant — **whether the peer is
transmitting when data mode begins**; idle-start 18 of 19 calls delivered,
busy-start 0 of 2 — and left an obvious hypothesis. B1 pins the phase
correctly on almost every call, and the failing busy-start call had **arrived
on a good phase**: `relgate-r5`'s first windows read 1 bad of 45 frames, then
0/19, 1/15, 0/16, 1/15, 1/16. On 15-frame windows one bad frame is 7%, so
noise alone crosses the 3% release threshold. It started a sweep, ran 784
steps, and never found its way back. The hypothesis: **the sweep destroys a
phase that was already right, and it is started on noise.**

So sweeping was made to require positive evidence — 120 mapping frames of
accumulated badness on the phase actually in use, idle windows excluded.

**It does not pay, and the test that says so is the cleanest in this
sequence.** With the marks lock denied in **both** arms — which forces every
call into the busy-start condition the search actually has to handle, instead
of waiting for the one call in ten the rig supplies — six calls a side at
28800:

| arm | sweep steps | clean | longest hold | U-lines |
|---|---|---|---|---|
| evidence required | **0 in all six** | 171.5s | 163.1s | 38362 |
| sweep freely (old) | **224 in all six** | 203.1s | 182.0s | **49201** |

The gate does exactly what it was built to do — it suppresses the sweep
entirely — and **sweeping 224 steps costs nothing at 28800, while suppressing
it costs about a fifth of the payload.** Default off
(`ME_V90_SWEEP_NEEDS_EVIDENCE=1` enables it), kept with the measurement
because the reasoning still describes something real about the 31200 failure.

The 31200 repeat, the rate where the failure was actually observed, produced
**no data-mode calls at all**: that session the rig sat in the documented
"no S after 42304 Jd" Phase 3 blocker and the peer's V.90 declines, both
handshake-level and identical in the two arms. Four calls, zero data mode, run
abandoned rather than burn hours on a rig that was not completing handshakes.
So this is decided on 28800 alone, and the 31200 case is untested.

**Where this leaves the frame-phase problem.** Three ideas, none of which is a
fix:

1. **The sweep-permission gate** (absolute vs relative eye) — a real defect
   fixed, since a sweep that cannot finish cannot help, but its aggregate live
   result was confounded and withdrawn.
2. **The confirmation stage** — sound arithmetic, negative live evidence, off.
3. **Requiring evidence before sweeping** — sound reasoning, measured cost, off.

What is solid is the diagnosis: **the failure is confined to calls where the
peer is already transmitting when data mode begins**, and in those the marks
are unavailable and ambiguous, so the phase must be searched — and no search
tried here does better than the arrival phase B1 supplies. The next thing to
test is therefore not a better search but **trusting B1 outright on a
busy start and never sweeping unless the decode is provably broken** — which
is what idea 3 approximated, but at 120 frames of evidence rather than
"provably broken", and with a threshold (3% on noisy 15-frame windows) that
the working calls themselves cross.

## The live/replay divergence is closed, and the collapse narrows to the signal (2026-08-28)

Two results, and the first one changes how this file's remaining work should be
done.

### `v90_upstream_replay` now reproduces a live call window for window

The entry above records the divergence as the thing blocking everything else:
*"a live call dies at 0.9 s where both replays of its own recording hold 19.7 s"*,
and warns that *"every rate/eye figure in this document, and every improvement
measured against one, describes a receiver that is not experiencing the live
path's dominant impairment."*

That is no longer true. Replaying a live 600 s call
(`reference-data/artifacts/renegviab-ab-010014Z/gated-r3`) reproduces its own live run's
clean/broken structure essentially window for window:

| | run lengths (clean, broken, clean, …) |
|---|---|
| live | 3467, 6, 309, 8, 20, 15, 15, 59, 21, 56 |
| replay | 3467, 6, 309, 8, 20, 14, 15, 60, 20, 57 |

The most likely cause is the splice removal — with `ME_RX_CLOCK_SLIP` default
off, the live path no longer edits the sample stream after the tap is written,
so a recording is finally a faithful record of what the live receiver consumed.
**Consequence: the upstream can now be worked on entirely offline**, and the
bisection below took an afternoon rather than a rig session per hypothesis.

### That call is 89% clean, which also dates the figures above

`gated-r3` runs **3467 consecutive clean windows — about 530 s — before its
first break**, and is 89% clean over the call. The rate-matrix era figures in
the sections above (17%, 55%, "45% incomplete") predate the splice fix, the
Mueller-and-Müller timing detector, the echo-canceller and notch removals, and
should not be quoted as the current state.

### What the collapse is not

Bisected against the reproduction, scored on clean-window percentage and on the
first unbroken run:

| arm | first unbroken run |
|---|---|
| default | 3467 |
| `ME_V90_UPSTREAM_TIMING=0` (timing loop frozen) | 3467 |
| `ME_V90_UPSTREAM_CMA=0` (blind recovery off) | 3467 |
| `ME_V90_UPSTREAM_NDA=1` (fourth-power carrier restored) | 3467 |
| `ME_V90_UPSTREAM_DD_GATE=1.5 / 2.0 / 3.0` | 3467 / 3467 / 3467 |
| `ME_V90_UPSTREAM_DD_GATE=0.2` (LMS effectively frozen) | **2818 — worse** |
| `ME_V90_UPSTREAM_TIMING_DET=gardner` | 26, 0% clean |

**Every adaptive element can be frozen and the onset does not move by a single
window.** That is what says the onset is not a loop instability: a ratchet moves
when you stop the ratchet. (Freezing the LMS outright is *worse*, reproducing
the earlier finding in the new environment.)

Also ruled out at the onset:

* **Not a timing slip.** The slip search does fire there, repeatedly, and its
  profile is flat at **0.59–0.75 across every offset in ±1.5 samples** while the
  position it is already on scores **0.276**. No offset recovers it. (The four
  slips this call *does* adopt are all later, windows 4335–4803.)
* **Not the level.** 20 ms RMS is 304–314 straight through, with no step.
* **Not the bearer.** 32904 RTP packets, **0 sequence gaps and 0 timestamp
  jumps** over the whole call.
* **Not our own recovery machinery.** The first equalizer restore is at window
  3784 and the first blind recovery at 4351 — both *after* the onset, so they
  are consequences.
* **Not a step.** Successive slip searches over the onset read base
  **0.276 → 0.371 → 0.473 → 0.527**: it degrades over about a second. A window
  mean makes that look instantaneous (0.141 → 0.482 between two windows), which
  is how it has been read before.

### Where that leaves it

The onset is in the received signal, it is progressive over ~1 s, it is not a
timing slip, not a level change, not the bearer, and not caused by any adaptive
element in this receiver. The remaining candidate is a genuine change in the
channel or the peer's transmitter that a fractionally-spaced decision-directed
equalizer of this length cannot follow — **but that is where the evidence
points, not something measured**, and a coarse spectral comparison across the
onset was attempted and is too noisy on a data signal to support any claim.

The next instrument this needs is one that does not rest on our own decisions:
the plain-V.34 path has `tools/v34_channel_bound.py`, which fits the best
possible least-squares equalizer to a recorded tap given the receiver's decided
symbols and so bounds every linear receiver. Run across the onset it would say
directly whether the channel stopped being equalizable or whether our receiver
merely stopped equalizing it. **Note the two documented traps before trusting
it: the carrier must be right to a fraction of a hertz, and the decided symbols
are truth only where the call is actually decoding — so it must be anchored on
the clean side of the onset.**

### `tools/v34_channel_bound.py` across the onset: attempted, and BLOCKED (2026-08-28)

The section above named this as the instrument to run next, because it is the
one measurement that does not rest on the receiver's own decisions. It was
run, and it does **not** currently apply to the V.90 upstream. **No bound was
obtained, and no number from this attempt should be quoted.**

What it needs is a recorded tap plus *the symbols the receiver decided*, and on
this path both of those are harder than on the plain-V.34 path it was written
for.

* **Its reference input is `V34_DATA_FRAME_DUMP`,** the plain-V.34 data-frame
  dump. That file does get written on a V.90 upstream replay, and its
  distance-to-grid tracks the receiver's own `sym err` (0.149, and the onset in
  the right place) — but the symbols in it are not the data-mode constellation
  in the form the tool assumes: `|re|` takes only the values 18 and 19, over 24
  distinct points. (A small point set is not itself wrong here — the peer's DTE
  is largely idle, so few constellation points are used — but the corner-only
  distribution is.)
* **The T/3 receiver's own `ME_V90_UPSTREAM_SYM_DUMP` needs calibrating.** It
  writes the FSE output before the decision path's `data_symbol_scale`, so it
  has to be scaled onto V.34's odd-integer lattice first. A blind scale sweep
  is degenerate — it shrinks the constellation until everything lands in one
  cell (it "found" 0.370, giving four points). Calibrating instead from the
  receiver's own reported mean symbol power (706.10) gives a scale of 0.989,
  which is self-consistent, but see the next point.
* **THE BLOCKER: the two dumps disagree about where the onset is.** The frames
  dump puts it at symbol 1849600 of 2022104, **91% through the call**; the
  receiver's own DATA-bits window series puts it at window 3467 of 5160,
  **67% through**. Both cannot be right, so the symbol-index → tap-sample
  mapping is not established, and without it the tool's alignment search is
  being pointed at the wrong part of the recording.

Every fit attempted returned a null — 0.3 dB at 41/81/161 taps, unchanged by
the conjugate of the reference or by carriers of 1828.571, −1828.571, 1920 and
1646 Hz. **That is not evidence that no alignment exists**: a full-call delay
scan was also tried and also found nothing, but it stepped 200 samples at a
time while a 21-tap T/2 fit tolerates only about ±12, so it would step over the
true alignment. It is evidence that the alignment was never found.

**What the next session should do first**, before any of this: resolve which
index is right by instrumenting the dumps against a common clock — write the
receiver's sample counter into both dumps, or emit one dump only. Until the
mapping is pinned, this tool cannot say anything about the V.90 upstream, and
the "is it the wire or us" question stays open on this path.

### Mapping pinned; the bound still will not fit, and the reason has moved (2026-08-28)

`ME_V90_UPSTREAM_SYM_DUMP` now records, per symbol, the receiver's
**input-sample counter** (its position in the recorded 8 kHz tap), the **T/3
symbol position** (which pins the sub-sample phase — the input sample is 5/6 of
it) and the **carrier-loop phase** used to derotate that symbol.

**That alone was worth doing, and it settles the contradiction above.** On
`gated-r3`, symbol 1 sits at input sample **140562**, not the 180000 the
handover instant implies — a **16000-symbol error**, orders of magnitude
outside what any equalizer fit tolerates, which is why every fit was a null.
Spacing measures **2.4999 samples/symbol** across two million symbols, so the
dump is contiguous. With the mapping recorded, the onset is at tap sample
**4380562 = 547.6 s**, which is exactly the DATA-bits series' 67% reading plus
the 17.6 s before data mode. **The DATA-bits index was right and the frames-dump
index was wrong**; the "91% through" figure should be discarded.

**The bound still does not fit, and the previously-suspected causes are now
ruled out.** With alignment pinned to ±30 samples at half-sample resolution:

| window | 41 T/2 taps |
|---|---|
| clean, symbol 1000000 (t=330 s) | 0.3 dB |
| clean, symbol 1690000 (t=545.7 s, just before the onset) | 0.3 dB |
| after the onset, symbol 1700000 (t=548.8 s) | 0.3 dB |

* **Not the loop phase.** It is recorded now and it is tiny (0.0023 rad);
  undoing the derotation changes the fit by nothing at either 256 or 1024
  symbols.
* **Not the window length.** The residual gets *worse* with more data — 5.9 dB
  at 64 symbols, 2.1 at 128, 0.8 at 256, 0.2 at 1024 — which is the signature
  of 41 complex taps overfitting 64 symbols and no real fit at any length, not
  of a slowly time-varying channel.
* **Not the reference scale or rotation.** Calibrated from the receiver's own
  reported mean symbol power (706.10) the scale is 0.989, and a rotation sweep
  puts the symbols 0.155 from the odd-integer lattice against the receiver's
  own 0.1465. (A *blind* scale sweep is degenerate — it shrinks the
  constellation until everything lands in one cell, "finding" 0.370 and four
  points. Calibrate from the power.)

So the open question has moved and is sharper: **a 41-tap T/2 least-squares
filter cannot reproduce this receiver's own equalized output from the recorded
tap, and it should be able to — the receiver computes exactly such a filter
over the T/3 baseband.** Something in the path between the 8 kHz tap and the
T/3 symbol stream is not being modelled: the resampler to 9600 Hz, the mixing
timebase (`v90_t3_output_count/9600` rather than the tap's own index), or the
timing loop's per-symbol interpolation, which makes the symbol spacing not
exactly `rate/baud` in tap time. **That is the thing to settle next**, and it
can be settled without a rig: take the receiver's own FSE taps and its own
interpolation positions and reproduce one symbol by hand from the tap. Until
the model reproduces the receiver, the bound cannot be trusted to say anything
about the wire.

### Reproducing one symbol by hand: stage A exact, stage B 26% off (2026-08-28)

`V90_T3_SYMBOL_PROBE=<data symbol index>` dumps everything that went into one
symbol: `next_symbol`, the timing loop's fraction, the conjugate flag, the
internal rate and carrier, the input/output sample counters, all 21 FSE taps,
and the raw ring values at both the integer and the interpolated positions.

**Stage A — the output is the dot product, exactly.** On `gated-r3` symbol
1000000, `y = Σ fse[tap]·rawfrac[tap]` reproduces the receiver's own symbol to
**4.5e-06**. The final stage is understood and the probe is trustworthy.

**Stage B — the front end does not reproduce.** Rebuilding the raw stream from
the tap the way the receiver does — 63-tap Blackman Hilbert delayed 31 samples,
exact 6/5 windowed-sinc resample to 9600 Hz, mix at −2π·fc·j/9600 — matches the
receiver's own `raw` values to a coherence of only **0.74 (26% residual)**,
best at an input-sample shift of **2.40** with a constant gain of 0.90 and a
rotation of −150°. The gain and rotation are harmless (any equalizer fit
absorbs them). The 26% is not, and the 2.40-sample offset says the model's
notion of where an output sample sits in tap time is wrong by more than two
samples.

**So the front end is where every offline model of this path has been wrong**,
and it is the likeliest reason `tools/v34_channel_bound.py` returns a null
here: it models a **T/2** filter on the **8 kHz** tap, while this receiver runs
a **T/3** filter on a **Hilbert-analytic 9600 Hz** stream — and even a
reconstruction built to match that chain step for step is 26% off.

**Nothing about the wire can be concluded until stage B reproduces.** The
remaining discrepancy is small enough to be one specific thing — the publication
delay in the resampler's `while (8000*next_output <= internal_rate*(n - half))`
condition, the exact input index the analytic signal is stamped with, or the
Hilbert kernel's sign convention — and the probe now makes each of those a
one-run experiment rather than a guess. Fix stage B first, then the bound
becomes a straight T/3 least-squares fit on the reconstructed 9600 Hz stream,
which is the same computation the tool already does with a different stride.

## The trellis was never correcting anything (2026-10-11)

Our own analogue caller against our own digital side over local SIP, V.14
framing, 31200 upstream: `tools/multi_line_test.py --mode v90
--payload-offset 6` corrupted the upstream every time and offsets 0 and 3
never did. It looked content-sensitive. It was not.

**Every hard symbol error went straight to the DTE.** The caller's
`V34_DATA_TX_DUMP` and the receiver's `V34_DATA_FRAME_DUMP` line up frame for
frame on this path (offset 0). Over one call 23 frames carry a symbol on the
wrong side of a decision boundary (error 1.1-1.2 against a half-spacing of
1; the call reads 0.14 from the constellation, 37 dB), and **all 23** show
up in `ME_V90_UPSTREAM_BIT_DUMP` as a 78-bit burst four mapping frames later
(the Viterbi delay), plus 23 bits of descrambler spread. Between them the
bits are exact. Offset 6 simply puts one of those bursts inside the 0.13 s
payload; a V.14 receiver then misframes the back-to-back characters that
follow, which is the "every fourth byte, bit-shifted" signature. Which offset
fails is fixed by where the payload lands relative to that call's errors, so
dumps that shift the timing (the receiver frame dump's `fflush`) make it
"pass".

**Why:** V.34 9.6.3.2 / Table 11 -- with h=0, C0=0 and U0 = Y0 XOR V0, so
the 16-state code's parity ties each 4D subset pair to the encoder state.
Without that constraint every pair is legal from every state and the Viterbi
decoder is a hard slicer. `v34_begin_rx_data()` deliberately left it off in
V.90 mode, because the T/3 path re-pins B1 and frame phase itself and does
not inherit the V0 inversion epoch the constraint needs. That was correct
caution: the epoch the B1 parking leaves is **60 4D pairs** from the one the
code proves, on every call measured.

**Fix:** prove the epoch from the received code instead of inheriting it.
Figure 10's parity check gives a syndrome per 4D pair that is content
independent; `v34_rx_track_v0_v90()` scores every candidate epoch on it over
the last superframe, re-judged every half superframe:

- a wrong epoch fails the parity at 12 or more of a superframe's pairs for
  every p and j (44 or more unless it is off by whole half data frames);
  noise at the right epoch measured 0-7 per superframe (each hard error
  spoils three or four syndromes). An epoch is taken only when it beats every
  other by 8;
- a held epoch failing more than 22 with no clear successor (a slip has
  re-paired the 2D symbols) drops the constraint until one is clear again;
- the frame-phase search relabelling frames re-arms the search, since
  `input_4d` then follows the labelling rather than the code.

The plain-V.34 acquirer (unique zero syndrome over a whole superframe) was
tried first and is too strict at this error rate: it locked 1.35 s into
data, and data sent before that was still uncorrected. Tracking locks after
one superframe (0.28 s at 3200 baud). It is left in place for plain V.34,
whose `v34_data_test` pins its "a damaged first window must not be accepted"
behaviour.

Result: both recorded failing calls replay with **0 bit errors** after the
lock (664 before), `--payload-offset 0..7` all pass live, and the new
`engine_pair_test --both-env ME_DATA_FRAMING=v14 --payload-printable "line 6 "
--payload-reps 100` rows (10 KB of back-to-back V.14 upstream, u-law and
A-law) fail before the change and pass after. The default engine pair never
saw this: it runs V.42, whose FCS and retransmission hide every one of these
bursts. **Grade a PCM upstream with V.14 framing, not LAPM, or the trellis
can be absent without any test noticing.**

Not yet seen live against a peer: the slip/relabel paths re-arm and drop to
the old unconstrained decoder, so the worst case on the rig is the previous
behaviour, but no rig call has yet shown a "V0 phase lost" or "moved" line.

## 22 October 2026: an initial ceiling is not a negotiated rate

The six `cac07c32` RasFinder calls did **not** establish that startup used an
unmeasured 31200 fallback. On r1/6311 the pre-MP measurement was 35.6 dB;
the existing link-budget model chose 31200, the CP/MP enabled sets allowed
it, and the peer used it. That estimate did not guarantee successful B1 or
DATA decoding. The description of that particular rate as a fallback default
was incorrect. The failures are recorded in `v90_rasfinder_phase4.md`.

The review nevertheless found three negotiation defects:

1. A missing/unavailable measurement left the initial capability ceiling in
   place. Startup now restarts without an MP offer if measurement is missing,
   non-finite, yields no supported rate, or has no overlap with the configured
   receive bounds. The transmit MP boundary also checks that measurement has
   completed, so an RX stall cannot silently approve the initial ceiling.
   The measurement interval counts samples delivered to V.34, not only raw
   G.711 octets; the latter never advanced on the linear receive interface.
2. A data CP can arrive during TRN2d, before the measurement finishes, and
   prepare B1 at the provisional ceiling. A lower measured MP rate now
   updates that prepared receiver while retaining its captured sample history.
   RX preparation uses the exact common CP/MP rate, rejects an empty or
   out-of-bounds selection, and never substitutes the initial V.34 rate.
   A late rate change after B1 has started restarts the attempt instead.
3. The analogue role's CP/CPt advertised its whole upstream ladder even when
   `AT+MS` restricted TX. It rejected the resulting out-of-bounds connection
   only afterwards. CP and CPt now filter both the TX minimum and maximum
   before advertising them; the digital role and analogue transmitter choose
   the same highest remaining common rate.

V.90 8.6.3/Table 16 defines MP's maximum and enabled-rate mask; 9.4.2.4
selects the highest rate enabled by both modems and no higher than MP's
maximum. Section 9.4.2.5 puts B1 at that rate. V.250 6.4.1 supplies the DTE
bounds. The Phase-2 initialization rate remains a capability ceiling, not a
fallback DATA rate. No replacement fixed 21600/24000 default is introduced,
and the empirical SNR-to-rate curve is unchanged. Thus a measured channel
can still negotiate 31200; an optimistic estimate or broken B1 acquisition
remains a separate problem requiring evidence.

Five engine-pair regressions cover a peer advertising only 24000 (checking
MP mask `0x0100`, the digital RX selection, and actual payload in both PCM
laws), unavailable measurement (no MP/CONNECT in either law), and disjoint
peer/DTE rate sets (no MP/CONNECT). The T/2 diagnostic deliberately has no
pre-MP measurement and now fails that negotiation instead of retaining the
maximum. The explicit `ME_V90_UPSTREAM_NO_SNR_CAP` experiment still bypasses
the numeric SNR ceiling, with a diagnostic log, but no longer bypasses the
requirement for a measurement or a common rate set.

Validation: a clean application rebuild after the config-header change,
then the complete fast/slow runner: **620 passed, 0 failed**, 204 seconds,
`test-logs/v90-rate-final/`. The five new rows include real payload checks,
not only rate logs. Linux/RasFinder verification of the same three-file
source patch selects 24000 with an explicit receive ceiling and 21600 from
an uncapped 29.0 dB estimate; higher estimates still select 31200. None of
those six calls establishes LAPM, so this does not qualify sustained hardware
data reception. Details and retained provenance are in
`v90_rasfinder_phase4.md`, "Negotiated-rate contract checks".

## Continuity follow-up: carrier turns and the remaining RasFinder case

The 28 October correction in `e72c35e0` is already on main: the DD-NLMS
error and CMA output must be returned from the carrier-derotated coordinates
to the FSE input coordinates before updating taps (V.90 8.5.2/9.4.2.5).
[MT9234 gradient results](mt9234_v90_gradient.md) records the independent
finite-difference check, retained replay and two bounded physical calls,
including 1920 exact upstream bytes. The project backlog initially omitted
that result. It does not close every RasFinder discontinuity.

### Long-hold regression, not just a low lattice error

`v90_upstream_hold_test` exercises the actual transmitter and T/3 receiver
at 3200 baud, low carrier, 21600 and 26400 bps, both G.711 laws. After two
seconds it changes the test transmitter's carrier frequency continuously
by 0 or +/-0.1 Hz, without resetting its phase. The remaining 18 seconds
span 1.8 turns, testing adaptation well away from the phase-zero special
case. It does not change the received sample count or the production DSP.

The test fixes one PRBS alignment near startup, then checks the entire
remaining stream with no re-alignment and no LAPM retransmission. It requires
at least 19 seconds of bits, acquisition, no resync request and no carrier
loss. All 12 cases pass locally: **5,742,000 checked bits, zero errors**.
Each 21600 case checks 430650 bits; each 26400 case checks 526350 bits.
The matrix takes about 7 seconds of wall time and is in `tests/slow.list`.

A separately compiled negative-control receiver removes only the inverse
rotation from the DD-NLMS error; CMA and every other working-tree change
are retained. All four zero-offset controls still pass, but all eight
nonzero-offset cases fail with resync requests. The exploratory 26400 PCMU
+0.1 Hz run has 31452 bad bits even though its final lattice error is
0.131: low final symbol error is not proof of uninterrupted data.
The negative-control object and executable live only under
`artifacts/v90-upstream-continuity/`; production objects were not replaced.

An exploratory 31200 extension is **not green**: over twenty seconds the
same harness reports 410–1150 bit errors across the two laws and 0/+0.1 Hz
runs, despite no resync request. This has not been attributed to a particular
receiver defect or a channel limit. It is not a reason to replace negotiated
rates with a new fixed cap, and those rows have not been disguised as passes.

### The retained RasFinder failure is still reproducible

Rebuilding the current replay tools, then replaying
`rf-current-20261023/r1-v90-6311/live-rx.g711` with
`--dial --sync --split --echo-ref` still requests discontinuity recovery at
**TRACE +27700 ms**, matching the original call. Four-point training is clean;
the reset-state B1 templates still fit only 17.6–21.9%, and the four-point
fallback commits at fit=0. This older recording predates later RasFinder B1
work; it must not be taken as proof that the peer sent an invalid B1 or that
all current hardware calls have the same acquisition failure.

The recorded echo tracker later reports +40 samples, but after our recovery
opener. This run does not establish that delaying protocol recovery or changing
the echo tracker fixes continuity. No result after the first divergent TX is
used to grade hardware behaviour. The precise `opt-*`/`opt2-*` recordings from
the older walk-off investigation are not available in this local tree.

The existing MT9234 captured-gradient regression also passes. Live wired
validation was attempted but **blocked**: SSH to `cryan-tower` timed out;
`vmhost` did not resolve from this host. No live calls were placed and no
hardware-continuity claim is added. Logs, the exploratory harness and the
negative-control build are under `artifacts/v90-upstream-continuity/`. The focused runner passes **11/11**
rows (including the 12-case hold matrix, the captured MT9234 regression,
Gardner/gradient tests, B1 replays and `vpcm_loopback_test --all-tests`),
with logs in `test-logs/v90-upstream-continuity-final/`. This is not a full
suite run or Linux qualification.
Next: regain wired rig access, obtain paired taps of a current-build failure,
check our own TX/timing and echo before the discontinuity, and require sustained
numbered payload in both directions across repeated completed calls.

## Local slip recovery: conjugated input needs the opposite phase correction

A further source-level defect is now isolated in `v90_t3_offset_rotation()`.
The T/3 ring is mixed using the absolute input sample counter. A passband
sample delay D therefore introduces `exp(-j*omega*D)` in the complex
baseband. Reading at offset D requires multiplying by `exp(+j*omega*D)`.
That was the only orientation the local slip scorer and actuator handled.

The acquisition path can instead select `v90_t3_fse_conjugate`. In those
coordinates, `conj(b*exp(-j*omega*D)) = conj(b)*exp(+j*omega*D)`: the required
rotation has the opposite sign. The scorer conjugated its samples but still
used the unconjugated phase correction; a viable timing candidate could score
like a closed eye, or be accepted while leaving a rotated constellation.
The same helper drives the committed carrier phase, so both halves were wrong.

The helper now reverses its sign when the FSE conjugates the input. This is a
coordinate correction under V.90 8.5.2/9.4.2.5, not a new recovery exchange.
It changes no thresholds, negotiated rates or sample accounting. The existing
bounded local search and V.90 9.6 protocol fallback remain in place.

`v90_upstream_slip_test` includes the production receiver to exercise the real
static scorer and actuator, as the generator tests include `v34tx.c`. Its
controlled ring contains known lattice points at a one-sample displacement,
with the passband-delay phase and an independent carrier phase. It checks
3000/3200 baud, low/high carriers, both input orientations, +/-1 sample and
three initial carrier phases: **48 cases**. It requires both the candidate
score and the score after the committed correction to return to zero, not
merely a true “recovered” result. This is a unit test of coordinates and state,
not a pulse-shaped waveform or hardware qualification.

Before the fix, all 24 unconjugated controls pass and all 24 conjugated cases
fail; conjugated candidate distances are around 0.6–0.7 in this matrix.
After the fix, all 48 cases pass. A separate exploratory eight-point probe
also demonstrates false success before the fix: a conjugated candidate is
accepted at distance 0.380 rather than returning to the grid.

Validation on the current working tree: **644/644 fast rows pass**
(`test-logs/v90-slip-fast/`, 122 seconds), including captured B1/gradient
regressions. The twelve long-hold cases also pass separately
(`test-logs/v90-slip-hold/`), checking the same 5,742,000 bits without errors.
The negative-control executable and probe logs are under
`artifacts/v90-echo-continuity/`.

This repairs a demonstrated local recovery defect; it does **not** explain
the retained RasFinder +27.7 s failure, whose acquired FSE is unconjugated.
A short-window raw TX/RX echo-lag scan of that case did not yield a coherent
peak; no tracker threshold was relaxed on that evidence. Wired hardware
validation remains blocked as described above.

## Fractional sample carries must preserve the scored position (2026-10-29)

A second independent defect is in `v90_t3_raw_get_frac()`. The local timing
scorer adds its candidate offset to Gardner's residual. Their sum need not
remain within one sample. The float reader adjusted a negative fraction only
once and treated any fraction >= 1 as an exact read at `index+1`: for example,
`(index, 1.25)` silently became `(index+1, 0)` rather than `(index+1, 0.25)`.
The optional Q16 linear reader instead extrapolated beyond its two samples.
Neither evaluated the position that the timing actuator would commit.

Both readers now carry the complete integer part into the index before
interpolating the residual in [0,1). The fixed-point implementation uses
quotient/remainder and corrects negative remainders, without depending on a
signed right shift. The sinc lookahead guard also carries positive whole
samples: a fraction of 1.25 requires the sample at `index+5`, not just
`index+4`. The existing conservative guard for the ordinary range is retained.
This is a coordinate correction within V.90 9.4.2.5 upstream reception, not a
change to recovery thresholds, rate negotiation, RTP sample accounting or the
interpolation coefficients.

The extended `v90_upstream_slip_test` checks ten equivalent fractional
positions from -2.25 through +2.25, their lookahead, and two equivalent-position
candidate-score comparisons (both FSE orientations), plus the same ten
positions through the Q16 reader. Before correction, four positions fail in
each reader; the float candidate comparison scores the same physical instant
as 0.704821 versus 0.657034. After correction all **70 checks** pass, including
the previous 48 integer-slip cases. These are deterministic ring tests, not
pulse-shaped channel qualification. Both macOS and the isolated Linux build
pass this regression.

Validation: **645/645 fast rows pass** (`test-logs/v90-fractional-fast/`,
111 seconds); the twelve long-hold cases pass separately
(`test-logs/v90-fractional-hold/`), checking 5,742,000 bits without errors.
Controlled engine replay, restoring just the two old float helpers for the
negative arm, does **not** move either retained RasFinder failure: 6311 still
requests recovery at +27700 ms and loses carrier at distance 0.591 with
baseline ready; 6312 still loses carrier at 0.644 without a ready baseline.
The repair does not close either recorded failure. Build/test/negative-control
logs are under `artifacts/v90-fractional-recovery/`.

### Wired access recovered; current-call continuity is still an open test

The earlier access failures were real, but the fully qualified
`vmhost.net.cryan.nz` works from this host. CT117 now has an isolated detached
worktree at `/root/v90cont-fraction-20261029`, based on `33affbc5`, with separate
baseline/fixed executables. The only candidate source changes are the
fractional-carry patch and regression above. The bounded driver owns its server
process and uses account 2903, SIP 5078/RTP 14500, PCMU and raw paired taps;
no existing service was stopped or rebuilt. It submits no username or password
to the RasFinder: numbered 16-byte strings are echoed at its login prompt,
then erased without a CR.

The first completed 6311 comparison is mixed: the baseline returned three exact
markers, then missed the next three and requested resync at TRACE +40549 ms.
A fixed-build attempt failed earlier in V.8 and cannot grade upstream recovery.
The next fixed-build call returned **11/11 exact markers (176 bytes)** during a
60-second post-CONNECT hold without a resync or carrier-loss report. That is
one call, not a measured improvement in pass rate or a sustained duplex
qualification. Both data-bearing arms negotiated 31200 upstream and 50666
downstream. Unexpected bytes in the erasure responses occur in both arms;
exact marker matches must not be described as a byte-perfect whole transcript.
The subsequent compression-disabled baseline/fixed pair both failed before
DTE CONNECT: the baseline lost upstream carrier before its baseline was ready;
the fixed call retrained before DATA. Those calls cannot resolve the erasure
response anomaly or establish a change in continuity pass rate. They are not
being silently excluded from the outcome.

All six completed attempts, paired taps, transcripts, executable hashes,
minimal source patch and bounded driver are retained locally at
`reference-data/artifacts/rf-fractional-20261029/` (originals in
`/root/v90cont-runs/` on CT117), indexed in `reference-data/index.tsv` and covered
by a SHA256 manifest. They are evidence, not new regression dependencies.
Next: obtain repeated data-bearing alternated arms and account for every
received byte, rather than promoting a single 60-second marker success to
hardware qualification.

## Wire audit and acquisition CPU budget (2026-10-29 follow-up)

Nine more bounded wired calls are retained, including failed attempts. The
additional uncapped V.90 baseline/fractional-fixed pair did not reach DTE
CONNECT. A diagnostic 21600 upstream cap also failed and is not a proposed
rate policy. An uncapped V.34 control failed too. V.34 at a diagnostic 9600
ceiling reached the login prompt with and without compression, enabling the
byte audit below; that lower-rate result does not qualify V.90.

### The erasure bytes are already present on the incoming wire

On the compressed V.34 control, independent HDLC destuffing/FCS verification
finds **40 valid TX frames, zero bad FCS**, and 11 in-sequence information
frames. An independent V.42bis decoder recovers exactly the DTE's six markers
and five runs of sixteen backspaces: 176 outgoing bytes. RX independently
decodes the same unexpected erasure bytes as the live PTY. Crucially, the first
bad-looking erasure is already a literal transparent information payload, not
something fabricated by our decompressor.

With `AT+DS=0`, the peer agrees P0=0 and the same V.34 control reproduces the
same erasure sequence: `08 6e ab a9 be 05 dd 16 be 2a d8 c5 2c a9 a9 e2`.
Its TX has 34 valid frames, zero bad FCS, and exact uncompressed DTE payloads;
RX has ten accepted information frames. Compression is therefore not necessary
for this observation. No new codec workaround is justified. The remote
terminal's editing semantics and the reason for these bytes remain unknown;
do not classify backspace echoes as a known plaintext BER reference. See
[the compression interoperability note](rasfinder_v42bis_interop.md).

These whole RX dumps also contain bad-FCS/malformed candidates, including
later loss; neither whole call is being called error-free. One last marker in
the compressed control was stopped by the hold deadline with only 1.5 of its
four allowed seconds elapsed: it is **incomplete**, not a measured timeout.
The scratch driver now reserves the full response budget and marks an
unfinished probe incomplete. The compression-disabled call has a genuine
later four-second marker timeout. A receive-only-compression attempt failed
before V.8 completed and cannot grade compression.

### Two different continuity failures, not one echo explanation

Fitting a 96-tap echo model only on TRN1d, then validating it on held-out
training, gives 23.9 dB echo reduction on `trace-baseline-6311-1`. With the
same model and LPC whitening in DATA, the two-second windows independently
find a **+560 sample / 70 ms** delay step: +0 at 23 s, +560 at 25 s and all
later windows through 35 s. The shifted peak is 8.8–15.0 times the correlation
spread and 2.4–4.6 times the next separated peak. This is not just the engine
tracker printing an unverified move.

Check our own TX first: its RTP timestamps remain 160 samples apart, but six
successive sends near RTP time 25.08–25.18 s are **33–42 ms apart**, not 20 ms;
the last is about 101 ms behind the nominal clock. This precedes/overlaps the
echo-delay change. It is a concrete scheduling lead, not proof of an external
peer defect or permission to insert/delete bearer samples.

In contrast, the earlier `baseline-6311-2` has a separately validated 23.8 dB
model and **no echo-delay step** across 24–44 s, including its +40549 ms
resync. Its replay symbol dump shows a real rapid collapse from about 0.19 to
0.66, not merely a false alarm inferred from the preceding slow log average.
No whole-sample timing correction occurs at that collapse. Neither a tracker
threshold relaxation nor a rate cap explains both captures. The offline model
uses this rig's measured +80-sample tap/canceller offset; that offset is not a
new production timing constant.

### Remove repeated template-energy arithmetic without changing the scan

Offline-only timing instrumentation finds synchronous B1 acquisition passes
that exceed a ten-millisecond receive-block budget. One coarse scan repeatedly
sums the **same B1 template energy at every trial position**. It is now summed
once per pass and supplied to the two-orientation correlator. V.34 10.1.3.1
symbols, product/accumulation order, normalization, candidates, fits and
acceptance thresholds are unchanged. No buffering, rate or recovery policy is
added.

`v90_upstream_slip_test` adds **64 exact scalar-reference score comparisons**:
both orientations, 32/128-symbol templates, ordinary/zero input and zero target,
and clipped ring boundaries. All pass on macOS and Linux, including Linux
with the vendor's `-ffast-math -ffp-contract=off` options. The previous 70
recovery/coordinate checks still pass. Replaying the earlier baseline capture
with and without this hoist produces identical **63,813-line symbol dumps**;
its failure remains unchanged. This is computation equivalence, not a new
hardware recovery result or grading of peer behaviour after divergent TX.

An in-process Linux A/B/B/A microbenchmark of the old/new correlation loops
has a median candidate/control CPU-time ratio of **0.813** over 190 measured
rounds after ten warmups (about 19% less time). Full-replay timing comparisons
were too variable to support an end-to-end speedup number: CT117 can run on
both P and E cores of an i5-1240P, and even pinning still left large timing
variation. The microbenchmark must not be promoted to a hardware pass-rate
claim. A fresh live control/candidate pair with identical P-core affinity
also failed before DTE CONNECT (candidate disconnected during V.8), so it
does not establish a continuity improvement.

Validation: **645/645 fast rows pass** in 105 seconds
(`test-logs/v90-acquisition-power-fast/`); the twelve long-hold cases again
check **5,742,000 bits with zero errors** (`test-logs/v90-acquisition-power-hold/`).
Raw paired taps, bit/frame traces, all nine call summaries, model/profiling
scripts and benchmark logs are retained locally under
`reference-data/artifacts/rf-continuity-audit-20261029/`, with a checksum
manifest and index entry. The next targets are the acquisition deadline
misses and the independent no-echo-step constellation collapse; hardware
continuity remains open.

## Fixed analytic-window work and explicit RTP-gap evidence (2026-10-29)

The T/3 analytic front end also recomputed the same 63-tap Hilbert window
inside **every input-sample convolution**. It now computes those coefficients
once per receive block. The formula, float narrowing, convolution order and
existing internal T/3 resampler are unchanged (V.90 8.5.2). There is no new
persistent state, table, buffering, gain or sample-rate adjustment.

`v90_upstream_slip_test` adds fifty frontend cases: 3000/3200 baud; impulses,
full-range pseudorandom PCM, DC, alternating extremes and silence; blocks of
1/7/80/160/511 samples. **117,010 analytic complex samples exactly match** an
independent copy of the old scalar formula. Raw and matched output rings are
identical across block partitions, and all input/output counters agree with
the existing rational sample accounting. Native empty-block calls are also
checked. The fifty cases pass on Linux with `-O2` and `-O3`, including
`-ffast-math -ffp-contract=off`. A retained replay again produces the identical
63,813-line symbol dump, including its unchanged failure.

An in-process A/B/B/A benchmark measures the whole **unacquired frontend**
(Hilbert, existing resampler, mixer and RRC; acquisition disabled), not just
coefficient generation. After ten warmups, ninety rounds have median
candidate/control CPU ratios **0.909 on macOS** and **0.700 on Linux** with
the vendor floating-point flags; both compare complete raw/matched rings
exactly. Those are about 9%/30% less frontend CPU, not end-to-end latency or
physical pass-rate improvements. Final fast tier: **646/646 pass**, 119 seconds
(`test-logs/v90-frontend-fast-final/`); the twelve hold cases still check
5,742,000 bits error-free (`test-logs/v90-frontend-hold/`). The holds do not
qualify the 28800/31200 rates negotiated below, and the previously observed
31200 software errors remain open.

### Six completed calls, with failures kept

Two unpaced pairs ran A/B then B/A with identical 0,7 P-core affinity. Control
1 reached DATA at 28800 and echoed **10/10 markers (160 bytes)** over its
60-second post-CONNECT hold. Candidate 1 and control 2 failed in V.8, before
this code. Candidate 2 reached 28800, echoed **8/10 (128 bytes)**, then had
two real four-second timeouts and resynced at **TRACE +68558 ms**. Replays,
builds and a benchmark overlapped parts of these attempts: they are not an
uncontaminated hardware performance comparison.

A separate quiet pair had no concurrent owned build/replay/benchmark and
30-second intercall rig pacing, **not a production recovery delay**. Both
negotiated 31200 and DTE CONNECT. Control 3 resynced at +26429 ms; its retained
PTY contains the banner/login prompt but no marker probes were completed or
submitted before the hold deadline. Candidate 3 echoed **9/10 (144 bytes)**,
then resynced at +73169 ms and timed out its last marker. Neither quiet call
has receive-RTP sequence gaps. These mixed outcomes establish no hardware
continuity improvement.

### One failure is aligned to actual missing RTP and existing fill

Candidate 2 has **23 packets absent from its receive observer trace**, in
sixteen gaps. The first gap is two consecutive packets: missing RTP times
68.30/68.32 s, next packet at 68.34 s. The raw received-codeword tap contains
exactly **320 bytes of 0xFF at samples 548000–548319 (68.500–68.540 s)**,
precisely the existing 200 ms jitter-buffer displacement. All sixteen gap
starts match their silence-run starts at that displacement, with no later
arrivals recorded. Resync follows the first fill at +68558 ms. Its held-out
echo model validates at 23.8 dB and retains zero delay shift through this
failure. The successful control has neither sequence gaps nor a delay step.
This identifies a transport-erasure-associated failure, not a universal DSP
explanation and not the location or cause of packet loss.

`sip_modem.c:modem_passthrough_get_frame()` already supplies law-correct silence
when the jitter buffer supplies no codewords, preserving bearer length. Do
**not** remove that fill, delete samples, enlarge a buffer or retune recovery
thresholds on this evidence. A future erasure-aware receiver must distinguish
known synthesized input from ordinary channel observations without changing
time accounting. `v34_rx_fillin()` is not a drop-in solution: it only advances
the legacy carrier, not the T/3/filter/frame state.

The quiet calls still need a separate explanation. Validated echo models
find +/-40-sample changes in windows straddling or following their resyncs;
the half-second windows do not establish that those changes preceded the
original failure. Do not reverse that causality. Likewise, a bounded static
gain/rotation search on the earlier no-step collapse leaves held-out distance
near white (0.63–0.70 versus about 0.17 before it); it does not justify a
carrier retune.

`tools/rtp_gap_audit.py <run-directory>` makes the gap/fill audit reproducible.
It matches sequence **and timestamp**, accounts for later arrivals and wrap,
and labels silence only as a candidate until correlated with transport.
Eight synthetic metadata tests are in the fast tier; the tool does not locate
network loss or replace a packet capture. Check RTP/tap/TRACE epochs before
using its relative times on a different capture.

All six calls, paired taps, frame/bit traces, summaries, drivers, patch,
benchmarks and analysis are retained locally in
`reference-data/artifacts/rf-frontend-budget-20261029/`, with checksums and an
index entry. The driver now terminates its owned server to hang up: it never
sends an unchecked escape followed by `ATH\r`, which could otherwise submit
a remote login line if escape failed. No CR or credentials were submitted to
the remote application. Printable marker matches are still not whole-stream
BER, backspace semantics, authenticated login or duplex qualification.

## Upstream rate control by 9.6 (2026-11-09)

The upstream rate used to be fixed once, by the 300 ms 4-point measurement
before MP, and only lowered after the receiver had lost the constellation.

- **Data-mode SNR on T/3.** The T/3 receiver now keeps the data-mode SNR
  that the V.34 T/2 data mode keeps: power over squared distance to the
  odd-integer lattice. Readings are bounded to |y| < 128, because a diverged
  receiver lands exactly on the float grid. Engine pair: 37.3 dB clean at
  31200, and under noise it holds decoding at 28800 on 33.1 dB, 24000 on
  30.0 dB and 21600 on 26.9 dB, consistent with the V.34 thresholds.
- **The controller.** `v90_upstream_adapt_locked()`
  (`ME_V90_UPSTREAM_ADAPT`, default 1) uses those readings to step the upstream
  down and up by 9.6, with MP bits 24:27 carrying the new maximum
  (9.4.2.4). Step-ups stop for the call once a 9.6 of ours times out.
- **Two caps that pinned every renegotiation to the rate being left.**
  `enter_v90_phase4_rx_locked()` capped the MP at the V.34 receiver's current
  rate, and the CP acceptance used the same rate as the "receiver ceiling",
  so any step-up was refused and hung up. A pending step-up's target now
  sets both.
- **Engine pair: by 9.6, not retrain.** Our analogue role answers the
  digital modem's Rd with S/S-bar (9.6.1.2), and the step-up completes in
  the renegotiation: 19200 to 31200, confirmed at 37.2 dB, with no retrain
  and no "no answer" timeout (fast row, `ME_V90_UPSTREAM_TEST_FIRST_BPS=19200`).
  Real peers answer 9.6 too: it completed live on 3/3 calls on 2026-08-28.
- **Thresholds against real upstreams.** 59 live taps (RasFinder, Eicon,
  MultiTech, Apple, slmodemd, Win95) replayed with the controller on. Every
  replay that reached upstream data read 35.7-36.5 dB at 19200-31200, and
  none triggered a fall-back. The tightest is RasFinder at 31200: 35.7-35.8 dB
  against a 35.9 dB need, still 0.9 dB above the 34.9 dB fall-back trigger,
  so it neither falls back nor probes up. While the carrier is lost the
  controller does nothing; the discontinuity path owns that case.

## The V0 epoch is known from B1, so the trellis is on from the first data pair (2026-11-12)

Symptom: every `multi_line_test --mode v90` line's DTE got four junk
characters (`09 bd d9 ff`) ahead of its V.14 payload. The fault was bisected
to 0dfb67f6 (TX frames sent at the next tick's start), and `ME_TX_DEFER=0`
cleared it. That commit is not the fault: it only adds 20 ms each way.
`engine_pair_test --delay-frames N` reproduces it with no SIP at all. Delay 0
is clean; 1, 2 or 4 extra frames, in either direction, give the same junk.

Where it came from: the caller's V.34 TX bit stream (`V34_PRIMARY_TX_BIT_DUMP`)
and the answerer's data-stack RX stream (`DS_RX_BIT_DUMP`) align at offset 0.
They differ in only 15 bits, all inside a 37-bit window at data bit 6449, about
207 ms into DATA. That is one or two hard symbol errors, followed by the
descrambler's 18/23-tap echoes. The channel is a byte-exact FIFO, so this was
µ-law quantisation noise at 37 dB. The 16-state code would have corrected it,
but it was not yet constrained.

The V0 epoch tracker (Figure 10 parity, V.34 9.6.3.2) is armed at B1's end
with the U0 constraint off. On every call it found the epoch 60 4D pairs from
where the counter stood, after one superframe of evidence (448 pairs, about
280 ms). Until then the Viterbi decoder was a hard slicer. Whether a noise
error fell into that window depended on how the equalizer had trained, and a
longer round trip changes that.

The 60 is not something that has to be measured:

- While B1 runs, the receiver re-parks at superframe frame j−1 at the end of
  every B1-matching frame (V.34 10.1.3.1: B1 carries the final frame's
  inversions).
- B1's end is only seen at the end of the first DATA frame, which V.90 9.4.2.5
  makes frame 0 of a new superframe. That frame was decoded as j−1 and the
  counter wrapped to 0.
- The check fires before its own symbol is decoded, with the rest of the
  mapping frame still buffered (`mapping_frame_count`/2 = 7 symbols).

So the next 4D pair the decoder takes is pair (b1_symbols − 1 − pending)/2 =
(128 − 1 − 7)/2 = 60 of frame 0, however many B1 frames the peer sent. The
re-park was the bug: it labelled every later pair 60 out of step with the far
end's superframe.

### First version: a seed at B1's end (4f489d6a), and why it was not enough

The first fix seeded `input_4d` at B1's end and switched the U0 constraint on
at data frame 1. Two real-peer replays shaped it:

- On the MT5634 at 9600 (`rf-mt5634-v90-b1`), B1 never matched the template
  (fit 0%, 4-point placement, "ended after 1 data frames"). That placement
  was a mapping frame late and parity put the epoch 4 pairs on, not 60, so
  that case stays with the tracker.
- On the Diva, switching the constraint on mid-frame put a 40-bit burst into
  its idle marks.

The `--payload-first` sweep then found the A-law V.14 pair still delivering 7
junk octets. The error was at upstream bit 780, inside data frame 0. Frame 0 is
decoded before B1's end can even be detected, so no seed at that point can
reach it. Moving the switch-on point anywhere left the burst where it was.

### The fix: the constraint runs from B1's first pair

The x2 path already kept the constraint on through its reset-state B1. V.90
now does the same whenever a template fit placed B1, because the encoder's
state (10.1.3.1, or `best_initial_state`) and the epoch are then both known:

- At acquisition the constraint goes on (16-state, h=0).
- The per-frame B1 re-park allows for the pending mapping frame. The next pair
  is pair (b1_symbols - 1 - pending)/2 of frame j-1, so `input_4d` is set to
  444, not 384.
- At B1's end the constraint and the labels are kept. The log line is "V0
  epoch kept from B1: next 4D pair 60".

Blind (4-point) placements keep the old path: constraint off until the tracker
proves an epoch. The tracker still runs in every case. `ME_V90_V0_SEED=0`
restores the old path.

Results:

- **Our pair:** u-law and A-law are bit-exact at round-trip delays 0, 2 and 4
  frames, and the tracker never moves the epoch.
- **The Diva, graded against the ODP it sends:** clean throughout.
  - The seed-off run's errors are gone: two bursts in the idle marks (72 and 9
    zeros) and three garbled stretches of ODP.
  - So is a 27-bit burst at bit 312 that the frame-1 version still had.
  - With the seed off, its parity acquisition lands on "advance 60",
    confirming the epoch on foreign hardware.
- **The MT5634** is unchanged.
- **Multi-line:** both V.90 slow rows pass.

`engine_pair_test` used to grade only that the payload appeared somewhere in
the stream, which is why junk ahead of it went unnoticed. Every V.14 row now
uses `--payload-first`, apart from these:

- The V.14-only answerer that rightly receives the caller's V.42 ODP first.
- Rows where the check does not apply: synchronous V.110 delivers its idle
  `0xFF` fill as octets, and fax HDLC wraps the payload in frames.

## μ-law Diva path: upstream frame loss (2026-11-20, fixed in production the same day)

Diva 4BRI calls into a μ-law server (2902, Asterisk transcodes to the
`toprouter-bri` A-law trunk, as v90ras does: 733/733 recent v90ras call
traces are `law=ULAW`) lose upstream frames. Ctrl 7 and ctrl 8 both show it,
with or without §9.6. A-law end to end (2906, `SIP_FORCE_PCMA=1
V90_INFO0D_B39=0`) does not:

| Path | Calls | Upstream shell errors per call (§9.6.3.3 index over k bits) | Our REJs per call | Pings |
|---|---|---|---|---|
| μ-law (ctrl 7, 8) | 7 | 61-133 | 9-24 | 22-55 of 56-58 |
| A-law (ctrl 7) | 2 | 0, 1 | 0, 0 | 56/56, 57/57 |

`badfcs` stays 0 on both paths. The two paths do not differ in upstream
decision error (0.152-0.159), receive SNR (36.6-36.8 dB), frame parameters
(b=78 j=7 k=26, trellis 16), RTP (no loss, every seq/ts step 1/160, no gap
over 40 ms) or peak level (no full-scale codes). So the errors are
impulsive, not a raised noise floor.

Not the conversion noise: `v90_upstream_replay` of an A-law tap
(`diva-alaw7b-1`, handover 21.2 s) and of the same tap converted A→μ in
software gives 1192 against 1226 bad shells and SNR 36.9 against 36.7 dB.
The replay's absolute count does not match live (live counted 1), so only
the difference means anything. The card's `SAMPLE[]` low byte (its
transmit) differs from our received bytes by one code systematically on
both laws, so it cannot locate the impulses. Next: find the bad shells' times
in a μ-law tap, and look at our received samples there for a discontinuity
(Asterisk's translator) against the same call's neighbouring symbols. In
production, if Asterisk's transcoding is the cause, A-law callers could be
answered in A-law.

**Cause: double companding on the outer points (same day).** Our μ-law
receive stream is a pure image of the A→μ table: no code outside it after
media starts, so there is no PLC, gain or mixing. The live tap replays to
exactly the live count (110 shell errors, `v90_upstream_replay`, handover
21.0 s), so the impairment is in the samples. The errors are isolated, about
1.4 a second spread evenly, not bursts. Here is the equalized-symbol error
to the odd-integer lattice by radius (`ME_V90_UPSTREAM_SYM_DUMP`, 232k
symbols per call):

| Radius | μ-law rms / p99.9 | A-law rms / p99.9 |
|---|---|---|
| 0-8 | 0.271 / 0.835 | 0.266 / 0.938 |
| 16-24 | 0.350 / 1.052 | 0.347 / 0.994 |
| 32-40 | 0.469 / 1.289 | 0.447 / 1.093 |
| 40+ | 0.630 / 1.347 | 0.478 / 1.131 |

Both grow with radius: that is G.711's proportional quantization noise. The
transcoded path requantizes on a grid of about the same step offset from
the card's own, so the large samples carry two roundings. That fattens the
tail on the outer points only, which is where decisions cross a boundary,
while the mean SNR barely moves (36.6 against 36.8 dB). So our rate choice,
from the 4-point SNR before MP and the data-mode SNR in fall-forward
("needs 35.9 dB" for 31200), cannot see it.

Upstream capped at 28800 (`ME_V90_UPSTREAM_MAX_BPS=28800`), μ-law, ctrl 7,
three calls: shell errors 21/22/18 against 110/133/122 at 31200, our REJs
5/8/4 against 19/24/19, pings 57/57, 50/56, 57/57. That is a fifth of the
errors, not none. In these calls the card also started its downstream at
drn 14 and fell back to 11 with its own §9.6 about 24 s in.

**Why production always transcodes ISDN callers.** The v90ras accounts
(2951-2960) use Asterisk's `endpoint-modem` template,
`allow=!all,clearmode,ulaw`, which has been μ-law only on purpose since
2026-08-13. The `toprouter-bri` trunk allows only A-law. A-law end to end
exists only on 2906-2908 (`endpoint-modem-alaw`). The Diva card also needs
INFO0d bit 39 = 0 (we declare μ-law while sending A-law) to train V.90 on
A-law, as the 18 November A/B in `v90_analogue_role.md` found. So
answering ISDN callers in A-law needs both an Asterisk change and that
card workaround on the A-law path.

**Where the requantization happens, and the production fix (same day).**
The ISDN calls do not arrive on `toprouter-bri`: the CDRs show every Diva
call to 2950 as `PJSIP/6501` (the Cisco), caller 7911. The Cisco's INVITE
offers `RTP/AVP 0 8` (PCMU first), and the FXS ports (callers 7800-7803)
use the same endpoint and the same offer. So giving the v90ras lines both
laws in the caller's order changed nothing: 3 calls still answered μ-law,
115-150 shell errors each. What works is a pre-dial handler on the v90ras
Dials (`[v90ras-law]` in `extensions.conf`). For a caller on endpoint 6501
whose number is 79XX (the TopRouter's BRI numbering), it sets
`PJSIP_MEDIA_OFFER(audio)=alaw`. Asterisk then offers the line PCMA only.
(Correction, 2026-11-23: it still answers the Cisco in PCMU. tcpdump on the
Asterisk host shows payload type 0 on the 6501 leg behind this handler, so
the B channel reaches us through an A-law -> mu-law -> A-law round trip. That
round trip is transparent to bits 1-7 (G.711 Table 3 note 2), which is why
the upstream shows no shell errors. It is not byte-exact, though. See
`docs/v90_analogue_role.md`, "The route, not our transmitter".)
v90ras declares μ-law in INFO0d bit 39 (`V90_INFO0D_B39=0`, see above) on
those calls.

Production v90ras (2950), Diva V90A, 60 s PPP holds:

| Path | Calls | Connect (down/up) | Upstream shell errors per call | Pings |
|---|---|---|---|---|
| μ-law, before (ctrl 7) | 2 | 41333/31200 | 134, 136 | 57/57, 56/57 |
| μ-law, dual-law template only (ctrl 7) | 3 | 41333/31200 | 120, 150, 115 | 54/55, 55/56, 54/55 |
| A-law (ctrl 7 x3, ctrl 8 x2) | 5 | 38666/31200 | 0 on all 5 | 57/58, 57/57, 57/57, 57/58, 57/57 |

The cost is downstream: the card picks drn 9 (38666) on A-law where it
picks drn 11 (41333) on μ-law. It does so on every call. The 18 November
A/B saw the same (36000 at code 23).

**Callers the handler skips still get μ-law (2026-11-23).** No FXS modem
was attached, so the Diva stood in for one: with `AT+iO7811` its calls
reach Asterisk as `PJSIP/6501`, caller 7811 (CDR), exactly as an FXS caller
does. Ctrl 7, V90A, 60 s PPP holds, alternated with the card's usual 7911:

| Caller | Calls | Codec answered | Connect | Upstream shell errors | Pings lost |
|---|---|---|---|---|---|
| 7911 (BRI rule) | 2 | PCMA, Phase 3 A-law | 38666 | 0 of 32104, 0 of 32104 | 0/57, 0/57 |
| 7811 (6501, not 79XX) | 2 | PCMU, Phase 3 μ-law | 41333 | 136 of 31981, 141 of 31981 | 1/58, 1/58 |

slmodemd (CT 100, 6003, `SIP_FORCE_PCMU=1`, `AT+MS=90`) dialling 2950:
PCMU, CONNECT 52000, 0 shell errors of 29539. So the rule changes only
79XX callers on 6501. An FXS caller still gets μ-law, which on the Diva
path brings back the double-companding errors, as on 20 November.

**Why the card picks drn 9 on A-law (same day).** It is the card's own
level model, not the line. Data-mode CP, interval 0 (μ-law call
line0-269134 replayed with `V90_CP_ACCEPT_DUMP`; A-law from the live log;
the same on all 5 A-law calls):

| Call | Points | Linear levels sent | rms sent | Spacing (min) |
|---|---|---|---|---|
| μ-law | 20 | μ-law {95..17} | -11.2 dBm0 | 288 |
| A-law, as sent | 16 | A-law tx {110..34} | -4.6 dBm0 | 832 |
| A-law, card's codec masks | 16 | μ-law {94..22} | -10.8 dBm0 | 424 |

(16-bit linear, all points equally likely, before shaping.) On A-law the
card's CP sets the codec-constellations-differ flag. Each codec Ucode is the
μ-law Ucode at the level of our A-law tx Ucode, minus 16: one segment,
6.2 dB at the top. That is the offset of the 18 November A/B. So the card
models a 6 dB pad between us and its codec. It applies our power limit
(code 21, -11 dBm0) to the constellation in that model (-10.8) and asks us
to send it 6 dB hotter (-4.6 dBm0 actual). There is no pad. The card's
`SAMPLE[]` receive byte equals our transmit tap in 64110 of 64129 10-byte
runs through data mode (call ar7-5). The card's first quarter of the call
does not align, so DIL was not checked this way. Even inside its own model
the card spaces points 424 apart against 288 on μ-law. The extra spacing
goes to the inner levels (A-law codec 22, 40, 51, 59 against μ-law 17, 34,
43, 50, 55, 60, ...). That is where A-law and μ-law Ucode n differ most:
0.07 dB at Ucode 110, 2.2 dB at 34, 4.0 dB at 22. So a law/level misfit in
the card's DIL analysis is the likely reason it rates the inner levels
worse. Result: 16 points in place of 20, K 24 in place of 26 bits per
frame, drn 9 in place of 11. Our only knob in reach is the INFO0d power code,
which the card applies inside its model.

**Power code does not lift it (same day).** Alternated A/B, Diva ctrl 7
into a one-off A-law server on 2906 with v90ras's environment
(`/root/dsrv_pwr.sh` on CT 117), two rounds, 45 s PPP holds:

| `ME_V90_MAX_TX_DBM0_CODE` | Result | drn (K) | CP interval 0 tx Ucodes |
|---|---|---|---|
| 17 | 2/2 V.90, 38666 | 9 (24) | {114..36}, 16 points |
| 19 | 2/2 V.90, 38666 | 9 (24) | {112..32}, 17 points |
| 21 (production) | 2/2 V.90, 38666 (plus the smoke call) | 9 (24) | {110..34}, 16 points |
| 23 | 2/2 V.90, 36000 | 7 (22) | {106..32}, 14 points |
| 25 | 0/2 V.90: repeated training, 0/41 and 14/40 pings | - | - |

Every arm reaching data had 0 upstream shell errors. Louder codes move the
card's whole constellation up by a Ucode or two but leave K at 24. So drn 9
is the card's ceiling on this path, and code 21 stays.


## Undoing the double companding in the receiver (2026-11-23, 284585ab)

The A-law to μ-law conversion (G.711 Table 1a decode, Table 2a encode) is
almost one-to-one. 240 of the 256 μ-law codes are reachable. The 16 that are
not are the odd codes nearest zero (0x71-0x7f and 0xf1-0xff, odd). Eight
code pairs per sign below 8448 share a μ-law code, and above 8448 every code
is distinct. So a receiver that knows its μ-law leg carries an A-law source
can take, for each code, the A-law value it came from (the midpoint for the
shared ones). That removes the second rounding exactly where the outer
points need it. `me_rx_g711_impl()` now does this for the linear copy that
feeds the V.34/V.90 receivers. The codewords, the RX tap and the codeword
decoders are untouched.

It latches per call after 16000 codes in a row inside the image, with 48
distinct codes and 256 near zero (μ-law magnitude 0x70-0x7f), and drops at
the first code outside. The near-zero condition is needed. Native μ-law
calls have 2.5-8.4% of their codes outside (slmodemd 8.4%, the FXS Courier
2.5%), yet slmodemd's V.8 held a run of 7429 in-image codes with 123
distinct: a loud tone never passes near zero. The 7811 taps latch 2.0 s
into media, on 160 distinct codes. `ME_RX_ALAW_IMAGE=0` turns it off.

Engine replay (v90ras environment, `--sync --echo-ref`) reproduces both
live 7811 calls exactly with it off and clears them with it on: 136 -> 0 and
141 -> 0 bad shells over 31981 frames. slmodemd's call (native μ-law) never
latches and is unchanged, 0 of 29539. Fast-tier fixture
`diva-v90d-ulaw-alaw-image` (first 45 s): 37 -> 0.

Live A/B, Diva ctrl 7 as 7911 into a one-off μ-law server on 2902
(`/root/dsrv_mu.sh` on CT 117, v90ras environment, 284585ab), arms
alternated, 60 s PPP holds:

| `ME_RX_ALAW_IMAGE` | Calls | Connect | Upstream shell errors | Pings lost |
|---|---|---|---|---|
| 1 | 3 | 41333/31200 | 0 of 32166, 0 of 32104, 0 of 32043 | 1/58, 0/58, 0/57 |
| 0 | 2 | 41333/31200 | 124 of 32351, 137 of 32043 | 1/57, 2/56 |

(One more arm-0 call got NO ANSWER: the server registered but no INVITE
reached it. It is not counted.) Deployed to v90ras the same day. On
production a Diva call as 7811 (μ-law, rule skipped) then gave 0 of 31981.

So on this path μ-law plus the inverse is as clean upstream as A-law end to
end, and it keeps the card's drn 11 (41333) instead of A-law's drn 9
(38666). The `[v90ras-law]` A-law rule for 79XX callers is still in place.

## The optional 3429-baud upstream (2026-11-29)

`ME_V90_UPSTREAM_3429=1`, off by default, enables V.90 6.2's 3429-symbol/s
upstream: INFO0d bit 40, INFO1d's 3429 row, and INFO1a code 5. The T/3 branch
then runs at 72000/7 Hz, a fraction because 3 x 3429 is not an integer
(V.34 Table 1: 2400 x 10/7). That rate is kept as `v90_t3_internal_rate` /
`v90_t3_internal_den`; the denominator is 1 at 3000 and 3200. The engine's
upstream helpers (`v90_upstream_baud_hz()`, `v90_upstream_baud_max_bps()`)
map code 5 to 3429 baud and 33600 bit/s.

In the loopback it carries 33600 V.14-exact in both laws. Against D-Modem's
Agere and Broadcom it now runs 33600 exact (4-point SNR 36.9-37.2 dB), two
steps above their 28800 at 3200. The first version read about 5 dB lower and
got 24000, because the 21-tap T/3 FSE (seven symbols) cannot equalise a band
that runs to within 155 Hz of 4 kHz. The FSE length is per call now: 41 taps
at 3429, 21 at 3000/3200 (`V90_T3_FSE_TAPS` overrides it for A/Bs). 41 taps
also read 4.4 dB better on a 3200 tap offline. The 2026-12-12 qualification
at 3000/3200 (next section but one) won live, but the default stays 21 there
because 41 taps break the echo-loop regression rows.
`docs/dmodem_interop.md` ("Optional 3429-baud upstream") has the numbers and
the two traps the 3429/33600 start profile set.


## RasFinder +27.7 s case re-examined offline (2026-12-05)

Replaying `rf-current-20261023/r1-v90-6311` (`--dial --sync --split --echo-ref`)
on current main still requests discontinuity recovery at TRACE +28800 ms (the
+27.7 s of the older note was the previous build's timing). Two separate things
are in that log, and they are not one defect:

- **The B1 template miss is the known MT5634SMI behaviour, not a new failure.**
  Every template scores 4-8 % coarse (random alignment, a real B1 is 83-100 %),
  because the peer does not reset its scrambler before B1 (V.34 10.1.3.1;
  `tests/fast.list` row for `rf-mt5634-v90-b1`). The carried-scrambler blind
  path then acquires from the 4-point CP'/E (decision error 0.00025, 36.0 dB)
  and decodes 98-100 % ones from the first data bits. "fit=0.0 %" there is the
  blind commit, not a failed lock.
- **The collapse is a marginal-SNR event at 31200.** 4-point training reads
  36.0 dB; in DATA the receiver reads 35.1 dB (decision error 0.2235 against
  0.163 once settled) while `v34_data_snr_need_db[3200][31200]` is 35.9 dB.
  `me_v90_upstream_rate_for_snr()` uses a different, lower figure for the same
  rate (31200 at 35.0 dB), so 36.0 dB selects 31200 with 0.1 dB over the
  data-mode need and ~0.9 dB under it once the 4-point-to-DATA loss is paid.
  The second RasFinder V.90 capture (`r1-v90-6313`) also reads 36.0 dB at 4-point.
  Current main answers the loss with a §9.6 step to 28800 (replay shows the Rd
  request), but the replay cannot grade anything after our first divergent TX.

Not done: changing the 31200 selection threshold. Two captures are too few,
the live RasFinder runs of 2026-10-29 carried 31200 (9/10, 10/10 markers) as
well as failing it, and 28800 is a 2400 bit/s cost. A fresh wired capture set
with 4-point and DATA SNR per call is needed first. Tower SSH was unreachable
on 2026-12-05, so none was taken.


## 41-tap T/3 FSE at every rate: the default since 2026-12-12

**Default.** `v90_t3_fse_taps_for()` now gives 41 taps at every symbol rate
(it was 21 at 3000/3200, 41 at 3429). `V90_T3_FSE_TAPS=<odd 7..41>` still
overrides it. The live A/B below wins on every peer. The 21-tap span (seven
symbols) cost 3200 baud about 4 dB on the peers whose upstream reads lowest:
two rate steps, 28800 where 31200 is available. No live peer was seen at 3000
baud; every live and matrix call here ran 3200.

Three things blocked the change at first, and none was what it looked like.

**1. The echo-loop rows: not a B1 overfit, a wrong rate and no step-down.**
The V.90 analogue role's echo-loop calls that fall back to V.34
(`--loop-echo-db 10`, `--loop-echo-delay 2136`/`2155`) failed at 41 taps. The
first reading was that the B1 least-squares fit overfits (82 real unknowns,
V.90 9.4.1, V.34 10.1.3.1): its out-of-sample lattice distance read 0.536
against 0.353 at 21. That compared different rates. Capping both arms at
28800, 41 taps read 0.351 against 0.353, with the same data SNR. The real
defect: under the echo the 4-point SNR overstates the data SNR (35.3 dB
against 33 dB at 41 taps), so 41 taps lifted the MP offer (9.4.2.4, bits
24:27) over the 31200 threshold. B1 never validated there, and every 9.5.1.1
retrain offered 31200 again until the call was lost. Now a B1 abandoned after
E lowers the next MP offer by one step (2400 bit/s, never below `LIM_MIN_RX`
or 4800); the 9.6 fall-forward can still climb back. A new `slow.list` row
asserts the step-down at 41 taps. Two of the old rows still deliver their
payload exactly at 41 but by a different working recovery chain, so they are
pinned to 21 taps to keep covering the path they were written for.

**2. Loss on silence: now a power cue, independent of the tap count.** With
41 taps an A-law upstream mute was declared lost 4.06 s after the squelch,
against 1.04 s at 21. During the mute the CMA loop and the equalizer restores
lift the output, so its error hovered at 0.55-0.65 around
`V34_V90_T3_LOST_ERR` (0.55) and never ran the 3200 symbols the declaration
needs. A symbol now also counts toward the lost run when the in-band input
power, measured after the RRC and ahead of the equalizer, is 20 dB below its
settled value (`V34_V90_T3_LOST_POWER_RATIO`, baseline taken when the error
baseline settles; 9.5.1.1). A mute reads -62 dB. Both laws at both tap counts
now declare loss at the same instant, and the A-law x2 reversal-retry row
passes again with its original 2 s mute.

**3. The courier-emu x2 host probe: the Courier's choice, not our receiver.**
The `slow.list` row that mutes our x2 downstream for 1 s, 6 s into data,
expects the emulated Courier to retrain (Tone A, 9.5.2.1). A tap sweep split
cleanly: 21 taps 3/3, 25-37 taps 1/1 each, 39 taps 0/1, 41 taps 0/3. Our mute
is the same octet in every arm, and our received upstream is identical up to
it (error 0.026, 37.3 dB). What moves is our transmit: from 0.83 s into data
the 37- and 39-tap downstreams differ (5% of octets agree, no lag aligns
them), because the longer filter's decode latency moves our V.42 frames. The
Courier then picks another recovery from its LAPM state: a 9.6 S
renegotiation for a 1 s mute, and at 2 s its own DISC (V.42 8.5.4). A longer
mute does not restore Tone A at 41 taps (1.5 s and 2 s: 0/1 each; 21 taps
1/1 each). The row is pinned to 21 taps.

**Still open:** 3429 always used 41 taps; the echo rows have not been run
there.

**Offline, v90ras taps on CT 117** (`v90_upstream_replay`, built on the CT at
eebdc452). The journal's `VPCM_G711_TAP_DIR` line maps each tap to its law,
carrier, symbol rate and rate. 511 calls since 2026-11-20 reached upstream
data mode, all at 3200: 24000 to 31200, both carriers, u-law and A-law. Only
seven taps finished before the replays were stopped for the live A/B. The
figure is the median receive SNR of the first six non-white DATA blocks, at
21 and then 41 taps:
- **3200/24000 high carrier:**
  - 32.8 -> 35.5, 32.3 -> 37.6, 28.3 -> 29.8 and 30.6 -> 33.4 dB.
  - One tap read 94 -> 99 dB, a digital loop.
- **3200/26400:** one tap gave three non-white blocks at 21 taps (32.4 dB) and
  none at 41. The tap ends about 10 s into data.
- **D-Modem Broadcom row tap** (`/root/tap32` on CT 128): 32.6 -> 37.0 dB, and
  the per-block decision error went from 0.233 to 0.078.

**D-Modem matrix** (`tools/dmodem_matrix.sh`, `CHECK=1`, CT 128,
`/root/v90m3429/half_v90modem`): 27/27 rows pass with exact data both ways in
both arms. The V.34-upstream rows:

| row | 21 taps: up rate, 4-point / data SNR | 41 taps |
|---|---|---|
| agere_v90 | 28800, 34.0 / 33.3 dB | **31200**, 38.0 / 36.9 dB |
| agere_v92 | 28800, 34.2 / 32.6 dB | **31200**, 38.5 / 37.3 dB |
| broadcom_v90 | 28800, 34.0 / 32.5 dB | **31200**, 37.9 / 37.2 dB |
| ess_v90 | 31200, 35.8 / 35.4 dB | 31200, 36.7 / 36.4 dB |
| intel_v90 / intel_v92 | 31200, 37.2-37.4 / 37.2 dB | 31200, 38.0-38.2 / 37.8-37.9 dB |
| pctel, sl, sm56 (v90) | 31200, 37.5-37.9 / 36.7-37.4 dB | 31200, 37.8-38.2 / 37.0-38.0 dB |

**Live A/B on v90ras** (CT 117 on eebdc452; D-Modem peers dialling 2950 from
CT 128 with `half_sip_call2.py --at 'ATX3;AT+MS=V90' --echoes 20`). The 41
arm was a runtime drop-in setting `V90_T3_FSE_TAPS=41`, removed at the end.
Only `v90ras` was restarted, and only while idle. Arms ran 21/41, 41/21,
21/41, 3 calls a peer in each arm. Downstream rates were the same in both
arms.

| peer | 21 taps: up rate, 4-point SNR | 41 taps |
|---|---|---|
| Agere (`half_agdbg`) | 28800, then a 9.6 step to 26400 in data, 3/3; 33.9-34.1 dB | **31200** 3/3, no step; 37.9-38.0 dB |
| Broadcom | 28800 3/3; 34.1 dB | **31200** 3/3; 37.7-38.2 dB |
| Intel | 31200 3/3; 37.2 dB | 31200 3/3; 38.0 dB |
| ESS | 31200, stepped to 28800 by 9.6 on 2/3; 35.3 dB | 31200 3/3, no step; 36.7-36.9 dB |
| PPP check (20 LCP echoes, 20 pings) | 11/12 (ESS pings 11/20 on the call that stepped down) | 12/12 |

The Agere's known first-attempt Phase 3/4 retrain (CONNECT at 31.9 s) came on
2 of 3 calls with 21 taps and 1 of 3 with 41. That retrain is upstream of the
FSE: it is the Sd arrival phase against its Ja (`docs/dmodem_interop.md`).



## A 3000-baud upstream lost its pre-MP measurement (2026-12-20)

An analogue modem may select the optional 3000-symbol/s upstream (V.90 6.2,
INFO1a Table 10 bits 34:36 = 3) whenever INFO1d's 3000 row is non-zero, and
ours always is. The digital side starts every call on the 3200/31200 profile,
and `v34_v90_upstream_capture_early()` built its B1 template model from that
bit rate at the selected symbol rate. 31200 has no V.34 Table 2 mapping at
3000 (the maximum is 28800), so the template could not be built, the pre-MP
4-point measurement was lost, and the engine logged "upstream measurement
unavailable; no MP rate offered" and restarted Phase 2, on every attempt.
b0ed59d6 already capped `rx.bit_rate` at the selected symbol rate's maximum
there, but only with `ME_V90_UPSTREAM_3429=1`, the case that made it visible
(33600 has no mapping at 3000 or 3200). The cap is now unconditional.

Reproduced against our own analogue role with the test hook
`ME_V90_ANALOGUE_FORCE_3000=1`, which makes it pick 3000 whenever INFO1d
allows it. With the 3429 knob off it restarted Phase 2 four times in 60 s
and never reached MP. With the cap it reaches data at 3000/28800 upstream
(`V.90 upstream RX data prepared (3000 baud, 28800 bps`), with V.14 exact
both ways in both laws: two `tests/fast.list` rows.

No peer in the D-Modem matrix selects 3000: all 26 V.90/V.92 upstream
selections in it were 3200/31200, where the cap does nothing. The matrix on
CT 128 (`CHECK=1`) was 36/36 with exact data both before and after. The
downstream CONNECT rate moved in three rows, in both directions (ESS V.90
50666 to 49333, ESS V.92 μ-law 50666 to 52000, SM56 46666 to 50666). That is
run-to-run variation, as are the payload byte counts.
