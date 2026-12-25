# V.42 / LAPM and DTE data path reliability

Audit of 2026-10-20: can the error-controlled data path lose, corrupt or
stall data that the line delivered correctly?  Throughput is in
`docs/v42_throughput.md`; this note is about integrity.

## Method

`v42_stress_test` (fast tier): two data stacks (`data_stack.c`, the real
DTE-facing layer, not bare SpanDSP) across an impaired bit channel, both
directions saturated with a regenerable stream (numbered text lines with
random binary runs), every octet graded on arrival.  Impairments: independent
bit errors, random-bit bursts, periodic outages filled with noise, zeros or
marks, long round trips, and a DTE that drains a bounded receive queue slower
than the link delivers.  Plain LAPM, V.42bis and V.44 each.  A row fails on
any corrupted or lost octet, a teardown, or a delivery gap longer than the
row allows.  `v42_stress_test <row> <seed>` runs one row verbosely, and
`V42_FRAME_LOG=2` now logs I frames (N(S), N(R), P, V(S)/V(R)/V(A), retry
count) with a line-clock timestamp on every logged frame.

## What held

LAPM recovery itself is sound: 18 rows x 10 seeds, no corruption, no
teardowns, under 1e-4 BER, 64-bit bursts twice a second, 400 ms noise
outages every 5 s and 4 s outages.  The only long gaps (6-10 s at 2400 bit/s
with a burst hitting one frame in five) are a retransmission lost a second
time inside one REJ exception, which V.42 8.5.1 leaves to T401 (2.5 s at
2400): correct, so that row allows 12 s.

## Defects found and fixed

1. **Short PTY writes dropped the rest** (`modem_engine.c`, six drain sites).
   Each read up to 256 octets from the receive ring and called
   `di_write_data()` ignoring the count; a PTY holds about 1 KB (macOS), so
   whenever the downstream outran the DTE for a moment the unwritten part was
   gone.  Under V.42 those octets had already been acknowledged, so nothing
   could recover them.  This is very likely the x2 "940-byte downstream
   incomplete" that pacing the test made go away.  Now one
   `me_drain_rx_to_dte()` peeks, writes, and consumes only what the PTY took.
   `engine_pair_test --dte-stall-seconds 6` (fast tier, V.34) stops the
   answering DTE reading for 6 s under a 12.5 KB payload: HEAD delivered
   1039 octets of it, now all of it.

2. **No receiver-busy flow control.**  V.42 8.4.7 is how a receiver that
   cannot take more stops the peer; nothing ever entered the condition, and
   SpanDSP's `v42_set_local_busy_status()` only set a flag -- no RNR on
   entry, no RR/REJ on clearance.  A DTE slower than the link (V.42bis text
   expands ~4x) overran the 16 KB ring and the excess was discarded with
   "DTE RX ring overrun".  Now `ds_set_rx_room()` lets the data stack watch
   the ring and enter busy with half of it (64 KB) free, clear at three
   quarters; one V.42bis frame decodes to at most ~28 KB, and a frame already
   accepted cannot be refused.  The SpanDSP call sends RNR at once, and on
   clearance RR -- or REJ with N(R) = V(R) when an in-sequence frame was
   discarded while busy, so the peer resends at once instead of on T401.
   Negative control (`V42_STRESS_NO_FLOW=1`): 400-560 thousand octets lost
   per slow-DTE row; with it, none, and the DTE runs at its full drain rate.

3. **Rings lived for the process, not the call.**  Both engine rings were
   only initialised at start-up: octets one call left queued (DTE data not
   yet sent, received data not yet read) went out on, or up from, the next
   call.  Now, at SIP disconnect, a DTE that is still reading gets up to
   0.5 s (stopping after 100 ms without progress) to take what was received,
   then both rings and the PTY-side ring are cleared and the losses logged.

4. **Training-time junk reached the DTE once drains stopped dropping.**
   `data_stack_prepare()` runs V.14 framing over the line during training;
   what it assembled from noise used to be silently dropped by the lossy
   drain.  Fixing (1) delivered it after CONNECT (`?~?~` HDLC flags ahead of
   the payload on the V.92 ODP-bypass tests).  The receive ring is now
   cleared where data starts (`data_stack_start_online()`) and in
   `data_stack_prepare()`.

5. **LAPM accepted invalid frames** (V.42 8.1.3).  No length check -- a
   one-octet frame was parsed from stale buffer octets -- and no address
   check, so a noise burst that happened to pass the 16-bit FCS was acted on
   whatever its address.  Now I/S frames need three octets (S exactly three),
   U two, and the address must be DLCI 0 with EA set (0x01/0x03).  The
   address check alone turns ~127/128 of such frames back into nothing.

6. **FRMR was ignored** (V.42 8.5.6 says terminate).  The peer that sent it
   discards everything until a reset, so the link sat deaf both ways until
   N400 polls ran out, ~20 s.  Now it terminates at once, with a reason.

7. **DM F=0 in the disconnected state reported the link CONNECTED** without
   establishing it (Table 9 says establish).  The DTE went online over an
   entity that discarded every I frame.  Now it sends SABME.

8. **The REJ exception survived re-establishment** (`reset_lapm()` did not
   clear it), so the first sequence error on a new link went unreported until
   T401.

9. **T401/T403 kept the old rate after a retrain.**  V.42 timers run on the
   transmit bit clock; the resume paths (V.34 11.5, V.90 9.5) kept the link
   but not the rate, so a retrain to a faster rate shortened T401 in real
   time.  `ds_set_line_bit_rate()` now re-expresses them.

The "DTE RX ring overrun" log is now one line per doubling (it was one per
octet from the media thread) and the per-call total is logged at teardown.

## Legacy XID peers and rejected negotiations

V.42 9.2.3 and 9.2.4 default to 128 octets per information field and 15
outstanding frames per direction. The V.250 +EFRAM and +EWIND settings
supply offers. Only a completed XID changes the active values.

In `v42_link_test`, a simulated peer withholds acknowledgements. With a
local TX offer of 32 octets and k=2, a peer ignoring all XIDs but answering
SABME saw two 32-octet frames before the fix and 15 128-octet frames after
it. No compression agreement was reported. This measures the available
window, not a hardware stall. The existing silent-peer fallback cannot
distinguish an ignored XID from a lost response (V.42 Annex III.3).

A second peer agreed to 64 octets and k=5, then sent a command proposing
32 and 2 followed by a truncated parameter. The rejected command used to
reduce transmission to two 32-octet frames. Staging the entire proposal
until validation preserves all five 64-octet frames. A malformed response
followed by a valid retry succeeds. Persistent malformed replies exhaust
N400 without SABME (8.10.2–8.10.3).

Initial T401 still uses the offered sizes (9.2.1). Using the default
instead moved caller CONNECT from 58.12 to 59.78 s on the 10 dB µ-law
V.34 +EFRAM=16,16 test. With the original timing, both the previous and
fixed builds reproduced the same incomplete 64-line transfer at 130 s
(4368 caller DTE bytes, 6545 answerer). The previous build completed
two of three trials. The repeated-loss case below explains a delay on this channel.

V.42 Table 11a and §§9.2.3–9.2.4 require a usable agreement. A zero
window previously became 1 and an N401 of 1025 bits became 128 octets.
Both are rejected, as are replies specifying k=16 or N401=129 octets
beyond this implementation’s limits. A subsequent valid V.44 reply
produces exactly one negotiation event in each test. A command can
still propose larger sizes for negotiation down to the defaults.

## Repeated loss of the frame requested by REJ

On the noisy V.34 link the caller wanted N(S)=5. It received 8 through
13, then 13 again at 13.42 s with V(R) still 5. The second 13 showed a
retransmission had already passed the missing frame. The receiver kept
suppressing REJ and the next pass appeared at 14.44 s.

V.42 §8.5.1 allows a new REJ condition when received frames show that a
retransmission failed to fill the gap. The receiver compares successive
N(S) offsets from V(R) modulo 128. An equal or smaller offset within the
window triggers a fresh REJ. Increasing offsets preserve suppression.
The link test loses 126 on three passes across sequence zero, checks
each REJ and verifies all 129 payload bytes in order.

A poll still requires a final response while REJ is outstanding (V.42
§8.5.1 and §8.4.6 Note 2). With 126 missing, the receiver sent REJ for
127 and previously gave no response to the poll on frame 0. It now sends
one RR with F=1 and N(R)=126. The next unpolled frame 1 gets no reply.
A poll that triggers a fresh REJ gets the final bit on that REJ alone.

With 10 dB noise toward the caller, µ-law and +EFRAM=16,16, alternating
the original and modified receivers gave 6/10 and 10/10 complete
bidirectional 64-line transfers within 130 simulated seconds. The modified
runs ended at 79.20–86.30 s. These are whole-engine loopbacks. The
deadline, payload, modulation rates and T401 settings were unchanged.

## Not done

* **MNP 5** is not implemented.  MNP 2-4 (V.42 Annex A) now runs when
  detection finds no LAPM peer, before the +ES fallback: `docs/mnp.md`.
* **32-bit FCS** (XID HDLC optional functions) is not offered.  It is the
  remaining defence against noise frames that pass the 16-bit FCS with a
  valid address (1 in 2^16 x 1/128 of noise "frames").
* **Orderly DISC on ATH** (`data_transfer_plan.md`): the bearer just goes;
  the peer learns from carrier loss.
* **Single-SREJ** is now available as an experimental opt-in (see below).
  Multi-SREJ and default enablement remain unqualified.
* Live qualification: everything above is offline; the slmodemd and RasFinder
  rigs are where (1)-(2) should show as fewer lost lines.

## Independent SpanDSP 0.0.6 comparison (25 December 2026)

The [app_softmodem_v42 findings](https://github.com/Sleazeappeal/app_softmodem_v42/blob/main/CHANGES.md)
are from a different SpanDSP revision and physical modems behind ATAs. Compare
behaviour rather than applying its patch to our vendored tree. Audited
v90modem commit `ed65ecb4` (`makefile` selects `spandsp-master`).

| Their finding | Our active code |
| --- | --- |
| Compression XID ignored, incorrect limits/direction, absent offer | `receive_xid` stages the agreement, intersects P0 and limits P1/P2; `data_stack.c` maps P0 by role before initializing the codec. |
| Rockwell rejects four HDLC-function octets | Default adaptive negotiation starts with three, with explicit 3/4 overrides and wire-format tests. |
| Explicit P0=0 to refuse V.42bis | Present for ordinary V.42bis XID; V.44-selected response remains a distinct case (test against legacy peers before changing). |
| Malformed XID/short frames, FF user-data group, rejected state, F bit, logging | Bounds checks, V.44 parsing, transactional XID, reset and P/F handling are already implemented. |
| V.42bis dictionary overrun, invalid STEPUP and lifetime leak | Dynamically allocated dictionary supports 512–65535 entries; bounded string expansion and STEPUP, invalid-code failure and free/restart covered. Do not import their fixed 4096-entry limit. |
| V.22bis S1 missed by quadrant slicer | Differential phase and both T/2 eyes already implemented. |
| V.42 detection timing | V.22bis starts data stack on TRAINING_SUCCEEDED, not early CARRIER_UP; timers use the trained bit rate. V.90/V.92 separately defer detection until RX is ready. Don't blanket-increase T400. |
| Duplicate I-frame triggers REJ | Still a behavioural difference: our receiver treats any N(S) != V(R) as a sequence exception. Their receiver suppresses REJ for recent duplicates. See below. |
| Send queued data, DISC/UA, then release bearer | LAPM primitives exist, but engine ATH does not yet orchestrate an orderly LAPM drain and DISC before PHY cleardown. |

V.42 (03/2002) §8.5.1 defines all N(S) != V(R) as sequence exceptions;
the standard's REJ procedure must not be weakened for genuine forward gaps.
Their report that repeat frames caused extra retransmissions with HaM is
worth reproducing. Our negotiated receive window is capped at 15 (modulo
128), so a recent-behind frame and an in-window forward gap can be distinguished,
but cumulative N(R) and poll/final processing also need verification. Inject
duplicate bursts, wrap 127→0, lost RR, and a genuinely missing frame; compare
REJ counts and byte-verified goodput on an isolated peer. No suppression
change is justified by the external report alone.

A second candidate is graceful release: verify final queued bytes, DISC/UA
and PHY cleardown ordering; bound the wait and preserve the force-hangup
path. V.42 §§7.7 and 8.7 are the relevant orderly-release procedures (8.4.9 is abnormal termination), separate from V.34 §11.7
and V.92 §9.11 cleardown.

Fresh targeted test baseline on the audited source: `v42_link_test`
61 PASS checks; `v42_stress_test` 111 PASS cases, zero failures;
`v42bis_test` lifecycle/dictionary/malformed-stream suite passed;
`v22bis_s1_test` 38 listed delay/role cases passed. These are local
software tests, not independent hardware qualification. No DSP or LAPM
behaviour was changed in this audit.

### Duplicate I-frame experiment (25 December 2026)

The complete-HDLC-frame proxy in `v42_link_test.c` now connects two LAPM
instances at 33,600 bit/s, N401=16, with exactly 256 unique I-frames per
direction. Both control and disturbed tests use the same store-and-forward
proxy; no physical PCM samples are modified. The proxy deliberately inserts
one valid duplicate of N(S)=127 (or three spanning 126,127,0), loses that frame instead, or drops a
cumulative RR N(R)=0 (one-way payload for the RR test). All delivered bytes
are compared, not just counted.

| k | Fault | Strict: caller I sent / answerer REJ | RR compatibility: I sent / REJ | Strict / compat simulated seconds |
| ---: | --- | --- | --- | --- |
| 1 | none | 256 / 0 | 256 / 0 | 4.399 / 4.399 |
| 1 | duplicate I | 384 / 128 | 256 / 0 | 4.481 / 4.522 |
| 1 | duplicate burst | 385 / 129 | 256 / 0 | 4.502 / 4.473 |
| 1 | lost I | 257 / 0 | 257 / 0 | 5.508 / 5.508 |
| 1 | lost RR | 256 / 0 | 256 / 0 | 5.392 / 5.392 |
| 15 | none | 256 / 0 | 256 / 0 | 1.553 / 1.553 |
| 15 | duplicate I | 384 / 13 | 256 / 0 | 2.233 / 1.559 |
| 15 | duplicate burst | 386 / 15 | 256 / 0 | 2.306 / 1.571 |
| 15 | lost I | 271 / 1 | 271 / 1 | 1.652 / 1.652 |
| 15 | lost RR | 256 / 0 | 256 / 0 | 1.553 / 1.553 |

A single duplicate created a cascade of 128 extra transmissions, not
corruption. For k=15 the transfer completed about 30% sooner with the
experiment; k=1 did not benefit in elapsed time. The experiment is strictly
opt-in (`ME_V42_DUPLICATE_RR=1`, or
`v42_set_duplicate_rr_compat()` on one LAPM instance before restart).
Normal V.42 §8.5.1 behaviour remains the default. When enabled, RR with
unchanged V(R) is sent only for a sequence known to be in the recent
contiguously accepted receive window. It does not deliver the data again,
change V(R), bypass the §8.5.2 N(R) check, override local busy or clear an
active REJ. P/F is echoed. History is cleared at SABME/reset. This is
not standards-conforming REJ handling and is not a general noisy-line
optimization; it is for a confirmed duplicate-generating peer. In
particular, a duplicated frame with a stale/invalid N(R) still initiates
DISC. The guard test checks that case, fresh-link history, P/F, RNR, and
an active REJ; the existing repeated-REJ test passes with either setting.

Current local test results: 83 link checks; 111 stress cases each with
the switch disabled and enabled; both data-stack and V.42bis suites
and throughput tests pass in both modes. The simulated full V.90 engine
pair with the switch enabled negotiated 56,000/31,200 bit/s on both G.711
laws and transferred 32,768 exact bytes in each direction (51,807/28,998
payload bit/s). This is an HDLC fault-injection result plus clean PHY
regression, not proof that a currently attached physical modem emits
duplicates or that a production call will see this speed gain.

Independent vendor-DSP qualification: D-Modem's real-time-paced software
peer rig (isolated build based on 9eb687f2 with the duplicate-RR change)
ran Smart Link V.90 mu-law, Smart Link V.92 A-law, PCTel V.90, and ESS
V.90 mu-law with both settings, plus two further alternating ESS pairs.
All 12 calls passed 7,340 down / 7,780 up exact with LAPM. ESS connected
at 49,333 bit/s in all six calls. Counts from received I-frame N(S) and
receiver V(R) at the wire-log event:

| ESS arm | rx I frames | recent-behind (1..15) | forward gap (1..15) | REJ sent |
| --- | ---: | ---: | ---: | ---: |
| strict 1 | 95 | 15 | 0 | 4 |
| compat 1 | 77 | 0 | 0 | 0 |
| compat 2 | 81 | 0 | 1 | 1 |
| strict 2 | 79 | 8 | 0 | 2 |
| strict 3 | 81 | 15 | 3 | 4 |
| compat 3 | 79 | 3 | 0 | 0 |

In compat 3 the independent ESS modem retransmitted N(S)=9,10,11 while
V(R)=12 and N(R)=4 was valid. The response to each was RR N(R)=12
with no REJ; the peer and local end still transferred their exact
payloads. Compat 2 retained REJ on a distinct forward gap. The
strict/compat difference in duplicate counts is not a controlled
throughput result (realtime peer timing and errors varied between
calls), but confirms that the interoperability path is actually
exercised by a vendor peer, not just synthetic frame injection.
No hardware, live SIP server, ATA or system configuration was modified.

### Orderly LAPM release on ATH (25 December 2026)

V.42 §§7.7, 8.7.1–8.7.3 and 8.8 distinguish orderly link release,
which discards requests still outstanding at L-RELEASE, from abnormal
termination (§8.4.9). Drain **before** requesting DISC. Local ATH is
initially opt-in via `ME_LAPM_ORDERLY_RELEASE=1` on established LAPM
calls only; normal PHY-only V.34/V.90/V.92 cleardown remains the default.
A physical disconnect is allowed after receiving UA/DM(F=1) under
§7.7, so the opted-in release does not attempt a new PHY exchange
after successful LAPM release.

- Stop admitting new DTE payload on ATH, but keep pumping accepted
  octets previously in the PTY-reader ring, including when the caller
  has entered command mode using +++. The engine's own ring,
  compressor output/flush state, and **all** outstanding/rewound LAPM
  I-frames must be drained before DISC. V(S)=V(A) alone is insufficient
  after a go-back-N rewind; check acknowledged versus queued pointers.
- DISC(P=1) ignores I/S frames and UA(F=0), accepts UA/DM(F=1),
  retransmits N400 times on T401, and distinguishes retry exhaustion
  from confirmation. No queued I-frame requests survive L-RELEASE.
- A received DISC must transmit the complete UA including its HDLC
  closing flag before notifying the control function. The engine then
  allows 250 ms of PHY/media tail before bearer release. This responder
  correction is not opt-in.
- A second ATH, physical loss/recovery request, or other hard link
  failure supersedes an orderly release. A drain that cannot finish
  in 15 seconds explicitly times out without pretending all bytes
  were acknowledged. An independent 10-second bearer guard bounds
  the DISC wait even if the bit-clocked T401/N400 sequence cannot
  run to completion (e.g. no media). A peer is allowed to drop its
  physical carrier under §7.7; absence of a decoded UA is **not**
  counted as confirmation. Do not initiate retraining in response
  to a V.90 upstream carrier loss when already releasing the call.

Deterministic HDLC tests cover UA/DM, invalid F=0, ignored data/control
frames, exact N400 retry expiry, and peer/simultaneous DISC closing
flag delivery. Data-stack tests drain 2,048 exact octets with plain
LAPM, V.42bis and V.44, with a periodic bit-error injection hook and an observed
period where the source was empty but the final ACK had not arrived.

Full modem tests use separate command and data PTYs (and a classic
single-PTY +++/ATH caller) and actual modulator/demodulator paths over
G.711. The sender submits 16,384 deterministic random octets, and
receives ATH before the queue can drain. At ATH the classic V.34
caller still has 4,096 DTE-ring and 11,904 engine-ring bytes; digital
V.90 answerer 4,096 and 11,776 respectively. Exact receiver data,
DISC followed by UA, caller OK and receiver NO CARRIER are all
checked. Measured results (simulated media clock, through receiver
NO CARRIER):

| Initiator/mode/law | Compression | Received bytes | Time after ATH |
| --- | --- | ---: | ---: |
| V.34 caller, classic PTY, mu-law | V.42bis | 16,384/16,384 | 4.52 s |
| V.90 analogue caller, A-law | V.44 | 16,384/16,384 | 4.84 s |
| V.90 analogue caller, mu-law | none | 16,384/16,384 | 4.94 s |
| V.90 digital answerer, mu-law | V.42bis | 16,384/16,384 | 2.82 s |
| V.90 digital answerer, A-law | V.44 | 16,384/16,384 | 2.82 s |
| V.34 caller, empty queue | V.42bis | 0/0 | 0.34 s |

A second ATH interrupts the drain (no DISC confirmation); deliberately
queueing 16 KiB at V.22bis 2400 bit/s gives a clean exact 4,208-byte
prefix before the 15-second drain guard expires; no claim of exact
full transfer in this forced-loss case. Existing default V.34 PHY
MP/MP' cleardown still passes. The new cases are included in fast.list
and are reproducible with `tools/test_lapm_orderly_release.py`.

Independent vendor-DSP rig: with the release change on an isolated
software build, our V.34 originator sent DISC to the ESS peer,
received UA(F=1), reported confirmation and redialled without restarting
the modem process; the second call transferred 7,340/7,780 exact.
Smart Link V.34 also redialled and transferred exact data, but dropped
carrier without a decoded UA; its test driver issued ATH on both sides.
A Smart Link V.90 two-call attempt stopped at the peer's ATH (its
command did not respond). Not a repeatability pass in that direction.

Using an isolated D-Modem test driver that sends ATH **only** to our
digital V.90 modem after verified payload, ESS at 49,333 and Smart Link
at 56,000 both transferred 7,340/7,780 exact, accepted ATH, and our modem transmitted DISC, after which the analogue carrier stopped
decoding before a UA could be confirmed. The initial runs exposed
an unnecessary upstream renegotiation after DISC during that loss,
addressed by the release-specific carrier-loss guard. A fresh ESS V.90
run of the final code again transferred both exact payloads and
logged carrier-loss release 81 ms after DISC was queued, without a
renegotiation or false confirmation. No claim of
confirmed DISC/UA with those V.90 vendor peers; the full V.90 engine
path confirmed UA with our separate simulated caller as above.
Final regression: 88 link, 175 data-stack and 111 stress checks passed.
No live ATA, Asterisk server, or physical modem configuration changed.

### Crossed REJ and cumulative ACK, and supervisory timer fixes (25 December 2026)

The earlier duplicate-frame audit uncovered a separate failure, independent
of the opt-in duplicate-RR compatibility policy. The complete-frame
HDLC proxy duplicated one valid I-frame while both real LAPM endpoints
transferred 4,096 random bytes per direction. With default strict REJ
handling, sweeping N401=32/64/128, k=3/7/11/15 and initial duplicate
N(S)=1/8/15 resulted in **17 of 36 calls failing** (invalid N(R) and
connection termination). Examples: N(R)=8, V(A)=V(S)=7 with k=3;
N(R)=35, V(A)=V(S)=34 with k=11. These were cumulative acknowledgements
for original transmissions, crossing a REJ followed by a rewind. They
were not acknowledgements of frames the transmitter had never sent.

V.42 8.4.4 and 8.4.8 rewind V(S) for retransmission; 8.4.3.2 defines
cumulative acknowledgement of previously transmitted I-frames. The
strict 8.5.2 range check had compared N(R) with the **rewound** V(S),
discarding the distinction between the next retransmit cursor and the
highest frame previously passed to HDLC. The fix keeps a separate
high-water sequence across REJ and timer recovery. A cumulative ACK
may advance the cursor only within that previously sent window; if it
overtakes V(S), both the frame-ring cursor and V(S) advance together.
The high-water is reset on LAPM re-establishment. Unsent/prefetched
I-frames, backwards N(R), or an N(R) genuinely beyond the sent window
remain invalid. This is narrowly scoped crossed-frame recovery, not a
general relaxation of 8.5.2. The same high-water is used for window
accounting, outstanding timer restarts, retransmit counts and hold
resume. Wire logging now includes `high=` alongside V(S), V(A).

Two other defaults fixed by wire-directed tests:

* Invalid N(R) in an RR/RNR/REJ previously started DISC in ack_info()
  but the supervisory handler kept running. Invalid REJ, for example,
  replaced the DISC T401 with the idle T403, so release never retried;
  command RR/RNR/REJ with P=1 could send an unrelated supervisory
  response after DISC. Abort processing the frame on invalid N(R);
  six command/response variants now send exactly two DISC frames
  with N400=1, no unrelated responses, then report timeout.
* V.42 8.4.3.2 Note 2: a busy peer can still transmit an I-frame
  containing a valid cumulative acknowledgement. If that ACK covered
  the final outstanding I-frame, our T401 was replaced by the 10-second
  idle timer even though the far receiver was still busy. Preserve
  T401 during this peer-busy condition; the test now sees a prompt poll
  inside two seconds at 9,600 bit/s, then the peer's RR(F=1) allows
  the second I-frame. Ordinary RNR timer handling is unchanged.

Results using the same deterministic fault proxy, strict (default) REJ
enabled and no change to audio/DSP:

* All 36 original sweep cases now pass; 12 near-wrap duplicate cases
  (N401=16, k=3/7/11/15, N(S)=125/126/127) and 18 simultaneous
  bidirectional duplicate/lost-frame cases also pass.
* A scripted peer emits REJ N(R)=1 and then RR N(R)=8 for eight
  previously serialized frames; the sender continues at N(S)=8
  for the next new frame. N(R)=9 before that next frame is serialized
  still initiates DISC, without pulling the ninth source frame.
* 163 link checks, 111 stress cases and 175 data-stack checks; stress
  and data-stack suites passed with duplicate-RR compatibility both
  disabled and enabled. Throughput and V.42bis suites passed in both
  modes. Full V.90 engine pairs on both G.711 laws exchanged 32 KiB
  exact each way at 56,000/31,200; previous orderly ATH tests still
  drained 16 KiB exactly on V.90 answerer and classic V.34 caller.

Independent D-Modem vendor-DSP software rig, isolated patched build:
ten V.90/V.92 calls (Smart Link twice, ESS twice, HSF, PCTel, Agere,
Broadcom, Intel, SM56) each delivered 7,340 bytes down and 7,780 up
exact. Two further V.90 bulk calls with ESS and PCTel each transferred
65,536 bytes in both directions exactly. Several calls observed REJ,
but none of the vendor logs contained an ACK overtaking the rewind
cursor; the crossing is demonstrated by the two-ended fault injection,
not claimed as a vendor hardware reproduction. No production service
or physical modem settings changed.

### Mid-connection XID and compression history (25 December 2026)

V.42 7.6 and 8.10 permit link-parameter negotiation after connection
establishment. V.42bis 5.1 explicitly fixes the compression parameters
for the duration of that error-corrected connection; 5.6 resets the
dictionary on L-ESTABLISH or destructive L-SIGNAL, not ordinary XID.
V.44 7.3/7.4.1 similarly keeps the negotiated capability in effect;
the separate EPM/C-PARM procedure of 7.4.2 would require no data
in transit and both sides to have negotiated that mode. We negotiate
XID mode (C0.N=0), not EPM.

**Reproduction:** two independently running data stacks, with 1,024
known bytes transferred and acknowledged in both directions to warm
the dictionaries, receive a valid peer XID either before the next
burst or while the next burst is outstanding. The other codec has not
reset. Vary recipient (caller/answerer), compression (V.42bis/V.44),
and content (link-only or identical compression parameters). With
the original implementation, 14 of 16 cases failed: even an identical
XID called ds_compression_release(), lost partially flushed encoder
output, recreated dictionaries, and sometimes led to C-ERROR or a
truncated/incorrect byte stream. A link-only XID also silently changed
the active compression parameters back to plain LAPM.

Fix:

* Parse and validate the whole XID; once LAPM is established, update
  only link-layer parameters. Preserve the original P0/P1/P2 and/or
  V.44 parameters, partial compressed output and codecs. Re-state the
  active compression agreement rather than agreeing to a mid-call
  codec/parameter change. V.42bis P0 is relative to the original
  negotiation initiator: when an XID is initiated by the opposite
  entity later, swap the direction bits in the response, not the
  running codec's direction.
* Distinguish a V.42 live link-parameter update from initial XID
  negotiation in the status callback. The data stack does not
  re-emit the initial DS_LINK_XID_NEGOTIATED event, which would
  reinitialize codecs or reapply connection-establishment policy.
  Actual SABME/link re-establishment still resets dictionaries as
  required. An established plain LAPM connection cannot acquire a
  compressor via a late XID. XID cannot restart compression during
  DISC/UA release.
* V.42 9.2.3/9.2.4 permit a responder to select a value between the
  initiator's proposal and the default. When shrinking transmit
  N401/k on a live link, protect every retained (including
  prefetched/rewound) I-frame and its window slot; once those are
  acknowledged, a later negotiation can select smaller limits.
  Retain the existing receive allowance against old-size I-frames
  still outstanding at the peer, whose queue is not visible locally.
  If acting as initiator, do not silently accept an unsafe smaller
  response. This is deliberately conservative, not full support for
  arbitrary active renegotiation or V.44 EPM.

All 34 new data-stack cases pass: the original 16 plus unilateral
compression directions, attempts to change an established compression
agreement, malformed XID, and plain LAPM attempts to enable compression.
The drained cases inject a complete CRC-valid HDLC frame into the idle
bit direction, capture the actual response, and check both original
dictionary streams' final 2,048-byte payloads; pending cases inject at
the decoded-frame seam while the two real data streams run normally,
capture the serialized response, and check exact payloads. Initial
compression-negotiated event count remains one per endpoint.

Two additional wire tests with a separate scripted HDLC peer negotiate
N401=16/k=2 after direct SABME. When five 128-octet frames are still
outstanding, the response retains TX N401=128 and k=5; their cumulative
ACK is accepted. A subsequent drained negotiation selects TX N401=16
and k=2 and the wire observes exactly two small frames before another
ACK allows the third. RX keeps N401=128/k=15 and accepts a full old-size
incoming I-frame. This does not depend on private-state inspection.

Regression: 165 link checks, 209 data-stack checks and 111 stress
cases passed; both stress and data-stack suites also passed with
duplicate-RR compatibility enabled. Throughput and V.42bis suites
passed. Two full V.90 engine pairs (mu-law and A-law) exchanged
32 KiB exact each way at 56,000/31,200 on the isolated build.
Ten D-Modem vendor-DSP V.90/V.92 regression calls each delivered
7,340 bytes down / 7,780 up exactly (Smart Link and ESS both modes,
HSF, PCTel, Agere, Broadcom, Intel, SM56). None of those ten peers
issued a live XID; the live-XID reproduction/validation is via the
independent HDLC/data-stack test peers, not a physical hardware
qualification. No live Asterisk service or ATA settings changed.


## Single-selective reject (25 December 2026)

The legacy LAPM core discarded every out-of-sequence I-frame and left both
SREJ handlers as TODO. Set `ME_V42_SREJ=1` on a modem to offer the single-frame
procedure (V.42 8.2.4.8.1, 8.4.5.1, 8.5.1, clause 10 and Table 11a bit 3).
The peer must also agree during XID; otherwise ordinary REJ remains in use.
No multi-SREJ, extended FCS, or TEST capability is advertised.

* SREJ P/F=0 requests one previously sent N(S), not a cumulative ACK.
  The sender selectively reuses the retained, already compressed I-frame,
  with a current N(R), without rewinding V(S) or consuming the DTE again.
  A selective response clears peer RNR without acknowledging earlier I-frames;
  an outstanding enquiry still blocks I-frame retransmission until its final reply.
* The receiver retains at most one negotiated window of correctly received
  out-of-sequence frames, requests each missing sequence once and releases
  only contiguous payload to the compressor/decoder. In the absence of a
  subsequent I-frame, T401 recovers a final lost I-frame or a lost SREJ.
* RNR clearance conservatively discards held-but-unacknowledged frames and
  uses REJ from V(R) (8.4.7). SABME/restart clears selective requests and
  resequencing state. Live XID can retain the current recovery procedure;
  this experimental implementation rejects attempts to switch it mid-call.
* Invalid standalone SREJ (unnegotiated, P/F=1, or unsent sequence) follows
  the frame-rejection termination path (8.4.5.1/8.5.5).

In the complete-HDLC proxy (both directions 4,096 bytes at 33,600 bit/s,
N401=16, k=15), deleting I-frame N(S)=127 produced 271 forward I-frame
transmissions with normal REJ, versus 257 with agreed single-SREJ. That is
15 vs 1 retransmission, and 1.652 vs 1.622 simulated seconds, including
the identical proxy delay. Both payloads were exact. Three successive
losses across 127 -> 0 resulted in exactly three retransmissions at k=7,
11 and 15. Simultaneous losses in each direction yielded one retransmission
in each direction; lost SREJ, k=1, and RNR recovery also delivered both
payloads exactly. Offers from just one endpoint did not enable SREJ.

195 link checks passed, including the new fault and invalid-control cases.
209 data-stack checks and 111 three-seed impairment/backpressure checks
passed with the opt-in enabled (plain LAPM, V.42bis and V.44). Whole-engine
V.90 on both G.711 laws negotiated s-SREJ explicitly at 56,000/31,200 and
transferred 32 KiB of random binary each way. Ten independent D-Modem vendor
DSP tests with our option enabled passed 7,340/7,780 bytes exactly
(SmartLink, ESS, HSF, PCTel, Agere, Broadcom, Intel, SM56; V.90 and V.92
where applicable). The instrumented second matrix showed agreed s-SREJ
on ESS V.90/V.92, Agere V.90, Broadcom V.90 and Intel V.90; HSF, PCTel,
SmartLink and SM56 transferred normally without agreeing the option.
These are independent DSP implementations in simulation, not physical
modems. The clean calls do not by themselves qualify selective recovery.

Default stays unchanged until independent peers that actually agree SREJ
are verified under impairment. The two-ended engine calls verify clean
modulated data flow; the HDLC proxy and stress runs verify recovery.

### Independent ESS recovery over a modulated line

A separate two-arm run used the independent ESS DSP, V.90 on G.711
mu-law, 0.45 analogue loop, and a 20 ms white-noise burst at simulated
line time 8 s (RMS 2000, A-to-B direction). Both arms negotiated 49,333
downstream and completed 65,536 exact bytes in each direction.

| Mode | REJ tx/rx (our endpoint) | SREJ tx/rx | Payload A/B |
|---|---:|---:|---:|
| Normal REJ | 56/3 | 0/0 | 65,536/65,536 exact |
| Single-SREJ | 0/0 | 10/1 | 65,536/65,536 exact |

The enabled run logged ESS's single-SREJ for N(S)=54 with V(A)=52 and
V(S)=64, and our SREJ for N(S)=123 during timer recovery. Forward progress
resumed and both queues drained; the ESS also returned previously received
frames during recovery and our decoder did not deliver duplicates.
The two calls trained/recovered with different timing, so neither a
wall-clock speedup nor a strictly matched count of corrupted frames is
claimed. This does demonstrate actual SREJ exchange and recovery across
independent modulated DSP implementations, rather than just simulated HDLC
frames. Physical hardware qualification and more impaired repetitions
remain outstanding.

Reproduce on the isolated D-Modem test system (set `BASE` to the checkout
with the rebuilt `half_v90modem` and `D` to a fresh log directory):

```sh
cd /root/D-Modem/build/dsp/test
ME_V42_SREJ=1 NET=8000:8000:ulaw NET_LOOP=0.45 \
NET_NOISE=8:2000:0:8.02 NET_NOISE_DIR=ab BULK=65536 \
V90MODEM_VERBOSE=1 MODEM_REALTIME=1 PROTO_B='ATX3;ATS2=255' \
LOG_DIR="$D" NETSIM="$PWD/netsim" V42_FRAME_LOG=2 V42_STATS=1 \
timeout 180 ./interop_call ./half_ess "$BASE/half_v90modem" \
'ATX3;AT+MS=V90;ATS2=255'
```

### Extended independent-DSP soak (25 December)

Five paired runs, each with 262,144 bytes in each direction (mixed
compressible and incompressible binary data), gave the following results.
The noise cases used a 25 ms burst of RMS 2500 from line time 12 s.
The Intel case used a 40 ms interruption at the same line time, in both
directions. All ten runs completed both payloads exactly.

| Peer / bearer / fault | REJ disabled-selective tx/rx | SREJ enabled tx/rx |
|---|---:|---:|
| ESS PCMU, A→B noise | 16/2 | 3/1 |
| ESS PCMA, B→A noise | 14/5 | 8/16 |
| Agere PCMU, A→B noise | 0/0 | 0/5 |
| Broadcom PCMU, B→A noise | 0/0 | 0/0 |
| Intel PCMU, duplex interruption | 43/0 | 36/0 |

Every enabled run agreed single-SREJ, and none emitted or received a normal
REJ. Broadcom's run demonstrates agreement and payload integrity but not
selective recovery. The nominal impairment schedules are identical within
each pair; actual training times, line rates, and frame boundaries can
differ. These counts are not a matched BER or throughput comparison.
Total verified application data across the ten runs: 5 MiB.

`tools/dmodem_srej_soak.sh NEW_OUTPUT_DIRECTORY [row_regex]` automates the
paired tests against the independent D-Modem builds. It checks the exact
number of bytes received in both directions, confirms XID agreement when
enabled, and distinguishes negotiated-but-unused SREJ from actual recovery.
Set `HALF_V90MODEM` to an isolated build; `BULK_BYTES` defaults to 262144.
For example, select Intel by passing `'^intel-'`. No production server
configuration is changed.

`V42_STATS=1` now also reports `srej rx=… tx=… retx=…` for each complete
reporting period. The last value counts **only** I-frames actually serialized
in direct response to SREJ, excluding go-back-N and T401 recovery. Received
request counts and actual retransmissions need not match: an intervening
cumulative ACK or enquiry can supersede a pending request.
`tools/v42_stats_summary.py` totals these counters across all reported
periods, including periods with no I-frame traffic, and accepts old logs
without selective counters.

The published harness was then exercised with the instrumented build on
both Intel PCMU and ESS PCMA (four more 256 KiB bidirectional transfers,
all exact). Intel requested 41 SREJs on the wire (40 in complete reporting
periods), with no REJ; ESS exchanged 14 transmitted and 20 received SREJs,
with 9 actual selective I-frame retransmissions in the complete periods.
The other received requests were not counted as selective retransmissions
when superseded by normal ACK/timer recovery. The instrumented build
passed the 195 link, 209 stack and 111 impairment checks, plus both
statistics parser regressions. Aggregate payload across the initial
matrix and these repetitions was 7 MiB, all exact.

This remains opt-in pending physical hardware and still longer repeated
impairment qualification.

### Physical RasFinder qualification (25 December, 17:47–17:51 NZDT)

The actual MultiTech RasFinder 200 (Lucent MT5634SMI), connected via its
existing MP-114/Asterisk lab route, **does agree single-SREJ**. Two calls
from an isolated wired Linux build carrying the above changes, with
`ME_V42_SREJ=1 V42_FRAME_LOG=2 V42_STATS=1`, negotiated V.42bis
(P0=3, P1=1024, P2=32) and single-SREJ:

| Port | Offer | CONNECT / physical rate | Result |
|---|---|---|---|
| 6313 | V.90 | 50,666 down / 31,200 up | Exact readable login banner and CR echo; held until 85 s harness hangup |
| 6311 | V.34 | 33,600 both ways | Exact readable login banner and CR echo; held until 75 s harness hangup |

No earlier carrier loss or retrain was observed. These were clean
negotiation/prompt checks, not bulk payload tests.

**Selective recovery on the real DSP:** after at least 90 s idle, a third
V.90 call to 6313 was placed using a separate scratch build. Sole
instrumentation in `lapm_receive()`: once, after the normal address,
length and CRC checks, discard the first valid data-state I-frame with
N(S)=0 without processing it. No PCM samples were changed, no firmware
or gateway settings modified. Immediately after observing the drop a
test observer sent a single empty CR at the DTE; no username or password
was submitted. The actual modem echoed it in the next I-frame. The
wire trace (seconds on the LAPM transmit bit clock) was:

| Time | Direction | Event |
|---:|---|---|
| 5.162 | RasFinder → us | I N(S)=0, 51 octets incl. header; discarded by probe |
| 5.182 | us → RasFinder | I N(S)=0, N(R)=0 (empty CR) |
| 5.522 | RasFinder → us | I N(S)=1, N(R)=1, echo; retained out of order |
| 5.523 | us → RasFinder | SREJ N(R)=0, F=0 |
| 5.861 | RasFinder → us | retransmitted I N(S)=0, 51 octets |

The physical RasFinder responded to the SREJ in 338 ms on that clock.
V(R) remained zero until the missing frame arrived, after which both
information fields were delivered in sequence. The complete binary
login banner from its first printable character through the CR echo
(including its embedded NUL) matched the earlier unmodified V.90 call
byte-for-byte. No duplicate banner or echo was delivered, and the call
held until the harness ended. This proves actual selective retransmission
by the legacy physical peer after a controlled lost HDLC frame, not merely
capability advertisement or a simulated vendor DSP. The deliberate fault was
a receive-frame discard, not analogue noise, and the short unauthenticated
test does not qualify physical bulk transfer or selective retransmission
in the opposite direction. The drop hook was not included in the repo or
production binary.

### Physical RasFinder reverse-direction SREJ (25 December, 18:06 NZDT)

A separate test-only build omitted the first outgoing I-frame (N(S)=0)
after the normal sender window, sequence-number and T401 accounting,
emitting HDLC flags instead of handing that frame to the HDLC transmitter.
The retained information field was unchanged. Once the login prompt
arrived, a DTE observer wrote one empty CR, waited for the drop marker,
then wrote another CR 120 ms later. No credentials were submitted.
This exercises the physical peer's own receiver and the implementation's
selective sender (V.42 8.4.5.1), rather than only the receiver tested above.

On port 6311 the V.34 call reported CONNECT 33600 (B1 renegotiation to
31200), and negotiated single-SREJ and V.42bis. Recorded LAPM bit-clock
times:

| Time | Direction | Event |
|---:|---|---|
| 2.751 | us → RasFinder | I N(S)=0, retained but omitted by probe |
| 2.889 | us → RasFinder | I N(S)=1 |
| 3.209 | RasFinder → us | SREJ N(R)=0, F=0 |
| 3.211 | us → RasFinder | I N(S)=0 only, direct selective retransmit |
| 3.549 | RasFinder → us | I N(S)=1, N(R)=2, acknowledges both outbound frames |

The selective reply was serialized 2 ms after the received request;
the sender's outstanding window returned to zero. The statistics
show one received SREJ, one selective retransmission, no REJ and no
T401 recovery in that interval. The call held for the full 65-second
harness duration. The raw DTE banner/response matched the earlier clean
V.34 capture (which used a single CR, not a matched two-CR control).
This confirms the physical receiver requested the missing frame and
accepted its retransmission; it is not a bulk DTE-transfer qualification.
The deliberate omission is confined to the one-call scratch build, not
a production fault-injection feature.

Repeating that same outbound omission on 6313 at V.90 50,666/31,200
also produced actual SREJ and a single selective retransmission:

| Time | Direction | Event |
|---:|---|---|
| 4.523 | us → RasFinder | I N(S)=0, omitted |
| 4.663 | us → RasFinder | I N(S)=1 |
| 4.961 | RasFinder → us | SREJ N(R)=0, F=0 |
| 4.962 | us → RasFinder | I N(S)=0 only, direct selective retransmit |
| 5.282 | RasFinder → us | I N(S)=1, N(R)=2, acknowledges both |

The request-to-replay interval was 1 ms on the local bit clock. The
reported statistics included one received SREJ and one actual selective
retransmit, with no REJ, bad FCS or T401 recovery in that period.
Both reverse-direction probes held for their full harness duration.
The V.90 probe returned the same binary login banner and post-prompt
bytes as the earlier one-CR V.90 capture. The physical peer's N(R)=2
in each test proves that both outbound I-frames were accepted at LAPM.
A login prompt is not a transparent byte echo service; these observations
do not prove that two individual CR bytes are echoed separately at the
application layer.

The subsequent no-injected-loss V.34 two-CR control was itself a useful
physical recovery test: after receiving N(S)=0, the receiver saw N(S)=2
at 3.600 s with N(S)=1 absent. It sent SREJ N(R)=1 at 3.604 s; the
RasFinder retransmitted N(S)=1 at 3.941 s (337 ms), and V(R) then
advanced to 3. The complete control capture contained two NUL bytes
after the login prompt, whereas both outgoing-drop probes contained
one. Thus the login application's response was not byte-identical
between the two-CR control and the probes. Both probes nevertheless
received the cumulative acknowledgement for two outbound I-frames.
There was no injected fault in this control; the cause of the naturally
missing inbound frame is not established. A transparent data test with
a dedicated authenticated account is required for stronger application
payload qualification.

### SABME establishment and lost-UA recovery (25 December, 18:28 NZDT)

Three legacy originator edge cases were reproduced with CRC-valid frames
on an independent HDLC peer, before the fix:

* V.42 8.3.2.1/.2: UA(F=0) incorrectly completed a locally originated
  SABME(P=1). It now leaves T401 active; a valid UA(F=1) completes the
  procedure after an observed SABME retry.
* Section 8.3.2.1 permits an I or S frame to stand in for a lost UA.
  Both cases previously entered data with the old SABME T401 still
  armed, causing an unsolicited recovery poll after roughly 1.4 s at
  9600 bit/s. They now stop T401 and start the ten-second T403 idle
  timer, matching ordinary UA completion. The I-frame test preserves
  its first payload byte and the tests also observe the later T403 poll
  to rule out merely disabling the timer.
* Section 8.3.2.2 requires failure after N400 unanswered SABME
  retransmissions. For N400=2 the old path emitted three retries;
  the fixed path emits exactly two and reports disconnection.

Four new wire tests failed against their respective pre-fix code and now
pass. Final build: 199 link checks, 209 data-stack checks in each of
normal and single-SREJ modes, and 111 stress checks (728 total). Two
complete simulated V.90 calls, PCMU and PCMA, negotiated 56,000/31,200
and transferred 32,768 random bytes exactly per direction with SREJ
enabled. Independent isolated Linux build containing the UA validation
and timer-transition fixes also completed two simultaneous real
RasFinder calls: port 6311 V.34 33,600 and port 6313 V.90 50,666/31,200.
Both returned the known login banner without credentials, received
UA(F=1) on the first SABME (337/300 ms local bit-clock intervals),
and held until 55/65-second harness hangup, respectively. No early
retrain, bad FCS or T401 expiry was logged. N400 exhaustion is qualified
by the explicit independent-HDLC test, not by these successful physical
calls. No production binary was replaced.

### Connected SABME and undefined controls (25 December, 20:20 NZDT)

V.42 8.4.9.1/.2 prohibits silently resetting an established error-corrected
connection on SABME. The exception is a called entity whose original UA
may have been lost. Previously the unnumbered-command receiver reset LAPM,
discarded outstanding frames, and notified the DTE of a fresh connection
even after valid I/S traffic. This could also reset compression dictionaries
mid-stream. A durable per-link confirmation bit now records an accepted
I/S frame (not the modulo-128 sequence number or optional DTE-ready poll).
An unexpected connected SABME emits the disconnection indication immediately
without a new UA or DISC. Initial answerer retries still get UA; the
new wire tests verify ordinary and polled confirmation, an originator
receiving SABME, and termination after a complete 128-frame sequence wrap.

V.42 8.9.2 also requires DM on a crossed DISC/SABME, rather than cancelling
release with a new connection. Compression recovery tests now negotiate
a fresh physical session after C-ERROR; an inbound SABME cannot bypass
the outstanding DISC. The duplicate-RR test likewise completes the old
release and restarts before testing fresh sequence history.

Table 8 and 8.5.5 distinguish malformed but FCS-valid control fields
from invalid HDLC frames. Undefined S high bits formerly aliased to
RR/RNR/REJ/SREJ; unknown U encodings were ignored. They now terminate an
established connection, while being discarded outside it. Wrong-length
S and SABME/DISC/UA/DM frames are also rejected without changing state
before establishment. Bad FCS, short headers and invalid DLCI retain
their original discard rules. This change does not revise all other
frame-rejection procedures or implement extended FCS.

The independent wire tests reproduced 14 failing cases before the fix.
After the fix, 220 link, 213 data-stack (each with and without s-SREJ),
and 111 stress checks passed (757 total). Full engine pairs on both G.711
laws negotiated V.90 at 56,000/31,200 and exchanged 65,536 random bytes
exactly in each direction with single-SREJ enabled (52.22/29.10 kbit/s
application payload in simulation). No production binary replaced.


The isolated Linux snapshot of the connected-SABME/control fixes completed
10 independent vendor calls with 262,144 byte-exact random payload bytes
per direction per call (5 MiB aggregate), matched ordinary REJ and
single-SREJ runs: ESS on both laws, Agere, Broadcom and Intel, including
the same timed noise/drop impairments as the preceding soak. Physical
calls to 6311 and 6313 returned the expected login banner at V.34 33,600
and V.90 50,666 bit/s respectively; both ran for approximately 93.6 s
of SIP media and ended by harness hangup. No hardware configuration changed.

### Experimental extended FCS (25 December, 20:28 NZDT)

V.42 8.10.2 and Table 11a bit 17 specify the optional 32-bit frame check.
It is now available with `ME_V42_FCS32=1` (default remains disabled).
Initial XID always uses 16-bit FCS. The called DCE temporarily checks both
FCS widths on a single destuffed frame after mutual agreement, selects
the actual width from SABME, and responds UA using that width. The originator
uses 32-bit SABME when the peer agrees; a refusal retains 16-bit mode.
The transmit checksum width/seed is changed only at a frame boundary.
Subsequent I/S/U frames, including DISC/UA and live XID, retain the selected
width. Fresh physical restart returns to 16-bit XID; no changes to audio
sample accounting or modem DSP constants.

Five independent-HDLC cases verify both caller selections, called DCE
selection of either width, refusal by default, repeated 16-bit XID before
SABME, lost-UA retry in the selected width, wrong-width frames discarded
after selection, payload and acknowledgement, DISC/UA and same-object
restart. The live XID compression tests now serialize the negotiated width
and explicitly keep the agreed bit 17. A compressed retry fixture uses
a finite three-second periodic impairment: the former infinite periodic
1703-bit fault aligned with T401 at the new frame width and destroyed
every retry. The new fixture still destroys the first I-frame and retries
then requires exact recovery when the line clears.

225 link checks and 213 data-stack checks in each of four configurations
(default, SREJ alone, FCS32 alone, and both) pass. Two actual full software
engine pairs with extended FCS + SREJ on A-law and mu-law negotiated
V.90 56,000/31,200, transferred 65,536 random bytes in each direction
exactly, and delivered 51.40/28.68 kbit/s of application payload in
simulation. Ordinary 16-bit and 32-bit-only stress suites pass their
111 cases. The combined 32-bit + SREJ suite has one remaining timing
failure: `slow-2400-bursts` seed 2 had a 15.13 s application stall versus
its 12 s limit, but zero wrong bytes, overruns, disconnects or codec
errors (5.2/5.1 kbit/s DTE average). Repeated gaps in selective recovery
under heavy recurring bursts are an outstanding performance issue.
The original bound remains unchanged; this mode is experimental.

With the FCS32 option enabled locally, 10 more independent vendor calls
(5 MiB aggregate, same 256 KiB each way and timed impairments) passed.
ESS, Agere, Broadcom and Intel did not agree to extended FCS, so these
are interoperability/fallback tests, not external 32-bit qualification.
The real RasFinder similarly declined bit 17; both 50-second harness
calls connected as V.34 33,600 and V.90 49,333 downstream and returned
their login banner. The actual extended-width qualification is currently
the independent HDLC wire peer and full software engine pair, not a
hardware claim. No gateway or production changes.

### Localizing the 2400-bit/s combined-mode stall (25 December, 20:58 NZDT)

Reproduced seed 2 at identical source data, 20-ms one-way delay and
random 32-bit noise bursts (mean 2 s between bursts). No threshold change.

| FCS | Recovery | Longest application gap |
|---|---|---:|
| 16 | REJ | 4.74 s |
| 16 | single-SREJ | 7.42 s |
| 32 | REJ | 3.71 s |
| 32 | single-SREJ | 15.13 s |

The original failing case is not a frozen transmit scheduler or a
fixed-period T401 phase lock. The caller's last delivery was at 68.52 s.
Answerer I-frame N(S)=19 (128 information octets) first began at 68.498 s.
Later frames were received, but V(R) remained 19. The caller sent its
SREJ at 69.478 s; the answerer received it at 69.528 s and started the
requested selective retransmit at 69.588 s. The following measured
answerer-to-caller random bursts each overlap the corresponding on-wire
serialization interval (roughly 0.46 s for this frame at 2400 bit/s):

| I(19) transmit start | Noise burst start |
|---:|---:|
| 68.498 s | 68.776 s |
| 69.588 s | 69.994 s |
| 71.438 s | 71.691 s |
| 74.341 s | 74.755 s |
| 77.545 s | 77.736 s |
| 80.378 s | 80.671 s |

The next replay began at 83.171 s and a valid I(19) arrived at
83.655 s, releasing the accumulated receive gap. The trace shows
successful SREJ request and service, then T401 poll/final recovery
and repeated loss of the same missing frame. The failure is the
combination of repeated actual impairment and the delay until the
next recovery opportunity; it is not unresponsive control handling.

A scratch diagnostic shifted the first random burst in each direction
by the same offset, retaining the seed, subsequent RNG-derived
intervals, burst width, data source and original 12 s bound. The
combined option's longest stalls for 0/50/100/200/400/800/1600 ms
offsets were 15.13/5.60/15.25/7.28/6.33/9.47/6.86 s. Two of seven
failed the latency bound; neither failure showed wrong data or link
loss. At +100 ms the final gap-filling frame was N(S)=54 at 107.513 s
rather than N(S)=19. This makes the risk broader than one anomalous
seed phase, while confirming burst timing is materially involved.

The next improvement candidate is the optional V.42 8.5.1 renewed
reject condition when valid subsequent I-frames give evidence the
requested retransmission was attempted and still not received. Avoid
blind periodic SREJ repetition, which the same clause disallows.
Validate duplicate/stale SREJ, sequence wrap, missing request,
simultaneous losses and far/local busy behavior against independent
HDLC traces before enabling any new handling. Keep the existing
threshold and default unchanged.
