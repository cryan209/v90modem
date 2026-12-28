# x2 upstream: one-sample G.711 discontinuities

At a 3200-baud upstream, the T/3 receive stream is 9600 samples/s.
One missing or duplicated sample in the external 8000 Hz PCM stream
therefore moves the receive instant by exactly 1.2 T/3 samples. The old
slip search considered offsets spaced at 1/6 sample (nearest candidate
7/6 = 1.1667). It also applied the carrier rotation associated with
that candidate, so a small timing error caused a phase error as well.
At 31.2 kbit/s the narrow lattice did not reliably reopen.

The candidate now explicitly scores both +/- (internal rate / 8000)
offsets as well as the original grid. The existing bounded span,
lattice-distance threshold and relative improvement threshold remain
unchanged. No symbol-decoder, retrain-budget or LAPM acceptance gate
has been relaxed.

## Interoperability evidence (2026-12-28)

Peer: libv90modem v0.10.5 (with local x2 negotiation/PCM fixes),
calling the engine over a length-prefixed 8 kHz G.711 path, 20 ms blocks.
V.42 LAPM / V.42bis enabled. Payloads are distinct SHAKE-256 bytes in
both directions, verified as entire streams (not just substrings).
Ten-second post-transfer hold; impairments started ten seconds after
both endpoints entered data. The injected deletion/insertion acts at
the input of the answerer, not at the downstream PCM receiver.

| x2 56,000/31,200 | Baseline | Exact-offset candidate |
|---|---|---|
| +50 ppm equivalent, single deletion every 2.5 s | failed, 39,696 / 65,536 upstream bytes | 9 slips, 65,536 bytes each way, 0 retrains |
| -50 ppm equivalent, single insertion every 2.5 s | failed, 39,569 / 65,536 upstream bytes | 9 slips, 65,536 bytes each way, 0 retrains |
| +100 ppm equivalent, mu-law | not run | 70 slips, 262,144 bytes each way, 0 retrains |
| -100 ppm equivalent, mu-law | not run | 71 slips, 262,144 bytes each way, 0 retrains |
| +100 ppm equivalent, A-law | not run | 70 slips, 262,144 bytes each way, 0 retrains |
| -100 ppm equivalent, A-law | not run | 71 slips, 262,144 bytes each way, 0 retrains |

All 282 inserted/deleted samples in the four extended runs produced
qualified upstream timing corrections. Every payload byte arrived,
although LAPM retransmitted frames affected by the discontinuities.
The four additional rate-matched V.90 calls (31.2 kbit/s upstream,
both laws and both +/-100 ppm equivalent directions) also delivered
65,536 bytes each way. Clean V.34 and V.90 controls passed. The
Gardner, x2 client/session/symmetric and V.90 renegotiation test
executables passed. The x2 B1 test was rerun against the fresh 24k
upstream capture (17/160 sample blocks, 100% fit, silence rejected);
the separate historical Courier recording was unavailable.

## Fractional clock drift is a separate control

A 32-tap Blackman-windowed sinc resampler was used to advance/retard
the input sample clock by 50 ppm continuously, then re-compand it
to G.711. At 24 and 26.4 kbit/s both directions of drift passed;
at 31.2 kbit/s the original receiver lost timing before the frequency
integrator could acquire the offset. A wider fine search alone also
failed at that rate. The exact-PCM-slip change addresses abrupt
insertions/deletions only; continuous fractional drift at 31.2 kbit/s
remains unqualified. No physical ATA/hardware assertions are made
from these software tests.

### Continuous drift: shorter qualified x2 clock seed

The timing estimator originally required six overlapping 200-ms
windows. A fresh x2 B1 sometimes has only 0.5–0.6 s of usable history,
so the integrator starts at zero even on a continuously skewed clock.
For x2 only, accept four or five windows if every window has at least
1% coherent symbol-rate energy and the fitted phase trend's RMS
residual is at most 0.08 rad. The existing longer estimate and maximum
clock-offset threshold are unchanged. After the x2 rate change the
previous measurement is retained if its new B1 window is too short.

With continuously resampled G.711 at +/-50 ppm, applied from the
beginning of the call, the old receiver lost upstream lock and
retried without a measured clock seed. The shortened qualified
estimate gives approximately +/-50 ppm (within about 5 ppm in the
tested calls), allowing the receiver to enter and retain DATA at
56,000/31,200. Four 256 KiB duplex transfers passed across both laws
and both signs with zero retrains, an additional 2 MiB exact.
When the 50 ppm mismatch starts suddenly mid-call, all four
256 KiB duplex transfers also pass at the same rate after one
retrain (2 MiB exact); it now seeds the replacement receiver from
actual training rather than zero. Two clean and two +100-ppm-
equivalent hard-slip controls still pass. Continuous +/-100 ppm
applied during DATA still fails during retraining; that is not a
qualified rate. All these measurements are software G.711 tests.

### 100 ppm fractional clock mismatch: validate the received clock

At 100 ppm the template still fitted B1 at 99.9–100%, but the
out-of-sample check read the next 256 symbols at the nominal sample
positions: measured lattice error 0.53–0.62. The independent
symbol-clock estimate measures the drift before B1, yet previously
wasn't applied until *after* that validation. Use it to interpolate
each held-out symbol at its actual fractional position, relative to
the center of the B1 template. Preserve the residual-carrier correction,
the required sample lookahead and every validation threshold. At
commit, initialize both timing and carrier phase at the beginning of
B1 relative to the same center reference. Non-x2 validation is
unchanged.

The same +100 ppm case now scores 0.261 after retraining (84% of
components within 0.5 of the grid); -100 ppm scores 0.401 in one
capture rather than 0.53. The corrected receiver can acquire and
retain the data stream. The final qualification uses actual 32-tap
sinc-resampled wire data, not simulated discontinuities:

- Four 256 KiB each-way calls with +/-100 ppm from call start, both
  laws, all exact at 56,000/31,200; three calls no retrains, one
  positive-ppm mu-law call recovered after one late retrain.
- Four 256 KiB each-way calls with +/-100 ppm introduced during
  DATA, all exact with one retrain per call.
- All four +/-100 ppm hard-sample-slip controls at that rate remain
  exact, as do the four +/-50 ppm controls and two clean controls.
- Both roles/laws in x2, K56flex, V.90 and V.92, sixteen 64 KiB
  duplex controls, retained their requested modes. The six regression
  executables including the fresh B1 capture passed.

This qualifies recovery at 100 ppm continuous mismatch, not a claim
that an abrupt change of clock speed is seamless. The remaining
late mu-law loss occurs after approximately 65 seconds of DATA even
while the timing integrator tracks the correct offset.

### Longer x2 fractional-delay kernel

Four 1 MiB uploads and downloads with the prior receiver, continuous
+/-100 ppm from call start (both laws), already held 56,000/31,200
for about 314 seconds each with no retrains. The smaller 256 KiB
positive-ppm mu-law transfer reproducibly triggered one late retrain;
the longer transfer did not. Changing decision-directed NLMS gain
or threshold alone did not consistently resolve this, so those
experimental changes were rejected.

The eight-tap Blackman fractional-delay interpolator has ~0.978
amplitude at half-sample phase at 0.25 of its sample rate, versus
0.99945 with twelve taps. Dense 31.2k x2 QAM benefits from the flatter
fractional-delay response. Only x2's interpolation changes; the
kernel cache includes the width, and acquisition, timing-search and
emit lookahead all reserve the longer kernel. No acceptance gate or
retrain criterion changes.

Qualified through the actual G.711 sample pipeline against the same
independent library peer:

- Four 1 MiB transfers each way, +/-100 ppm both laws, 313.0–313.6 s,
  exact throughout and zero retrains (8 MiB total).
- Four 256 KiB transfers each way followed by 180 seconds idle,
  +/-100 ppm both laws, 267.7–267.9 s, zero retrains (2 MiB).
  The previously failing positive-ppm mu-law case also passed a
  separate shorter repeat. The corresponding prior receiver had one
  late retrain in this case.
- Four mid-call +/-100 ppm onset and four repeated +/-100 ppm
  hard-slip cases, all 256 KiB duplex exact. The former recovered
  after one retrain, the latter with none.
- Six 20 ms recurring 18 dB upstream burst controls at 24, 28.8 and
  31.2 kbit/s (both laws) all exact, zero retrains.
- Combining continuous +100 ppm with recurring 24 dB upstream
  bursts still exhausts retrains at 31.2k on both the prior and
  candidate receiver. No lock or throughput claim for that case.
- Fresh B1, Gardner, x2 client/session/symmetric and V.90 renegotiation
  regression executables passed.

A direct replay of the original failing capture still shows a
late high lattice error even with twelve taps. The closed-loop
results therefore establish an improvement on the test matrix,
not complete immunity to every waveform history.
