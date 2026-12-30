# Native CourierEmu against the current v90modem engine

This tool compiles the existing CourierEmu C++ `pcm_call.cpp` fixture against
its native `libcourieremulib.a`, replacing only 86Box's embedded modem bridge
with a raw G.711 pipe to this checkout's `v90_engine_peer`. The peer's actual
PTY carries binary data. Original supervisor and DSP firmware do the
training and modulation; no firmware patches or replayed handshake are used.
The existing fixture compares the entire received payload from each DTE.
The adapter also requires clean child exit. Both ends run on a common
simulated clock, with the fixture's 40 ms pipeline and line-level calibration;
this is not a real telephone line or a live SIP test.

Build the engine and CourierEmu's library first. Supply local firmware files
and a new output directory; neither this tool nor Git contains the ROMs:

```sh
make v90_engine_peer
# In ../courier-emu, build courieremulib/build as described in its README.
tools/courier_peer/run.sh /path/to/403.rom /path/to/dsp.bin v90 out 16384 /tmp/courier-v90
ME_V8_SMARTLINK_COMPAT=1 tools/courier_peer/run.sh /path/to/403.rom /path/to/dsp.bin v90 out 16384 /tmp/courier-v90-compat
ME_V92_PCM_UPSTREAM=1 tools/courier_peer/run.sh /path/to/3453c.flash /path/to/c52.bin v92 in 16384 /tmp/courier-v92
COURIER_PEER_LAW=alaw ME_V92_PCM_UPSTREAM=1 tools/courier_peer/run.sh /path/to/3453c.flash /path/to/c52.bin v92 out 262144 /tmp/courier-v92-alaw 0 180
```

`out` means the Courier calls our digital engine; `in` means our engine
calls the Courier. Optional final arguments are the pre-call delay in ms
and simulated training/data deadline in seconds. The adapter defaults to µ-law. Set `COURIER_PEER_LAW=alaw` to exercise
the A-law DS0 (particularly relevant for NZ/European networks). The simulated
analogue waveform is quantized once at the chosen network A/D; the receiving
D/A decodes that same law. No A-law/µ-law transcoding is involved. The original
Courier firmware is unchanged and determines the codec law from the exchange.
The Courier's CONNECT report and engine.log identify the modulation;
V.90/V.92 runs also require both endpoints to report the requested standard
and write the engine's negotiated rates to `negotiated.log`. A byte-perfect
fallback is still recorded, but exits nonzero. The engine log gives both link
rates (the fixture's Far callback
gets only the DTE CONNECT rate through this adapter). x2 into an analogue
403 is a negative role control, not a backend-supported digital originating
x2 call.

Set COURIER_EMU_ROOT or ENGINE_PEER to use another exact checkout or binary.
The tool preserves the caller's V.8 compatibility choice; absent that choice
the general engine's normal JM timing applies.

The runner defaults `ME_DUMP_DIR` to its fresh output directory to keep
simultaneous calls' diagnostic captures separate.

### 2026-12-30 qualification

At engine `42e7c53c`, eight simulated calls (both roles, both G.711 laws,
403 V.90 and 3453C V.92) each transferred 256 KiB in **each** direction,
byte exact. V.90 DS0 rates were 53,333/31,200 µ-law and 54,666/31,200
A-law (downstream/upstream); V.92 52,000/38,666 except A-law with the
Courier answering (48,000/38,666). All negotiated the requested modulation
with LAPM/V.42bis.

With the Jd hold made opt-in, eight additional 3453C V.92 calls compared
`ME_V92_JP_STATES=none` and `smartlink`, both roles and laws, 32 KiB each
direction. All were byte exact at the same respective negotiated rates.
The SmartLink profile did not add Jd repetitions in these particular calls;
the independent `v92_startup_test --jp-policy` tests the actual boundary
where the legacy hold would occur. These results are simulated, not
qualification of a physical modem or ATA.

### First-attempt V.92 startup (Su-bar receiver correction)

Swept the initial Sd wait on the unmodified engine, then fixed reception of
the original firmware's short, half-symbol-shifted Su-bar rather than
selecting an arbitrary wait. See [V.92 startup notes](../../docs/v92_full_startup.md).

16 fresh 3453C calls (both roles, both laws, 0/1/3/5 ms pre-call offsets)
with the normal initial Sd timing: all negotiated V.92/LAPM/V.42bis on
their first attempt and transferred 64 KiB each way, byte exact (2 MiB
total). The Courier-originated calls went from 24.5 s with one Phase 2
restart to 16.6–16.7 s without a restart. Courier-answering calls trained
in 18.4–18.5 s. Across all cases downstream was 48,000–52,000 and
upstream 36,000–38,666. For the directly matched outgoing zero-offset
case, downstream decreased from 52,000 after retraining to 50,666
(µ-law) and 48,000 (A-law) on the initial attempt. Upstream remained
38,666. Its CPu rate request is lower on that attempt; rate optimization
remains separate from fixing the missed transition.

12 independent libv90modem 0.10.5 originator cases (both laws, 0/0.2/0.65T
fractional analogue-path delays, exact/rounded Jp) also negotiated V.92,
transferred 16 KiB each way byte exact and held idle for 4 s. No physical
modem settings or production media path were changed.

### First-attempt downstream rate versus receiver adaptation

On the corrected Su-bar receiver, the outgoing 3453C's first-attempt
CPu selects 50,666 in µ-law (DRN 18, 48 constellation points), 48,000 in
A-law (DRN 16, 36 points), with 38,666 upstream. The lower downstream
request is not a limit imposed by the digital modem.

Controlled independent sweeps at the default fixture loss and zero
pre-call offset:
- TRN1d: 8,004 / 12,000 / 16,008 / 18,000 / 24,000 / 28,002 / 30,000T,
  both laws, 14/14 first-attempt V.92, 32 KiB exact each direction.
  Downstream and upstream rates did not change.
- TRN2d: 2,040 / 6,000 / 8,004 / 10,002 / 12,000 / 15,996T, both laws,
  12/12 byte-exact first-attempt V.92. Long TRN2d actually reduced µ-law
  downstream to 46,666 at 10,002T and above.
- Jp correction: rounded, off, 0.25/0.5/0.75/0.99T, both laws. No
  increase in first-attempt downstream; some reduced upstream rate or
  caused a retrain. Keep the measured correction.
- A scratch fixture varied only the simulated analogue downstream gain
  by factors 0.707/0.841/1/1.122/1.189/1.414; all 12 calls were exact.
  A-law varied 48–50.666 kbit/s and µ-law 48–50.666 kbit/s. Artificial
  gain is not a protocol fix and has not been added to the engine.

Two 256 KiB duplex calls, one per law, forced a single in-data retrain
after 3 s. Both increased to 52,000/38,666 and kept the existing payload
byte-perfect. Their complete TX taps demonstrate that the same training
was sent before and after retrain: using a disjoint alignment prefix and
held-out interior, 15,264 TRN1d samples, 19,744/19,904 DIL samples and
2,238 TRN2d samples **per law** matched byte for byte (74,652 held-out
G.711 codewords total). This rules out a different transmitted sequence
over these spans; it does not establish precisely which original
receiver state causes the different CPu selection.

To reproduce on a fresh output directory (the hook is diagnostic only):
```sh
out=/tmp/courier-rate-retrain-new
COURIER_PEER_LAW=alaw ME_V92_PCM_UPSTREAM=1 ME_V90_RETRAIN_AFTER_MS=3000 \
    VPCM_G711_TAP_DIR="$out/taps" tools/courier_peer/run.sh \
    /path/to/3453c.flash /path/to/c52.bin v92 out 262144 "$out" 0 180
python3 tools/courier_peer/compare_training.py "$out"
```

The comparator refuses incomplete taps. It fits each phase's sample
alignment on a short prefix and counts exact codewords on a separate
held-out interior; it neither resamples nor modifies either stream.
The trace log is block-quantized, so omit the boundaries and restrict
TRN2d to its logged length. Run its standalone tests with
`python3 -m unittest discover -s tools/courier_peer -p 'test_compare_training.py'`.

Two further 256 KiB duplex calls forced one rate renegotiation after
3 s. The initial renegotiation retained the same rates; the A-law Courier
subsequently initiated its own renegotiation to 52,000/38,666. Both
transfers remained byte exact, with no full retrain. Do not artificially
force a rate upgrade or retrain a healthy connection.

The unforced, zero-offset long calls also passed: 1 MiB in each
direction on each law (4 MiB total), in 233.1/236.3 s after CONNECT.
The µ-law call held 50,666/38,666; the A-law call initiated a single
in-data renegotiation at about 46 s from the engine's call start,
increasing to 52,000/38,666 without retraining. The runner preserves
these in-data changes in `rate-history.log`, separately from the
initial CONNECT report and the last full B1 train in `negotiated.log`.

### Interrupted analogue line

The optional offline `COURIER_PEER_BURST=direction:after_ms:duration_ms:noise_peak`
inserts an analogue impairment on the fixture's 8 kHz path: `up` immediately
before the network ADC, `down` immediately after the DAC, or `both`.
The offset is from the engine's DTE CONNECT (not the later Courier DTE
CONNECT). A zero peak means silence; a nonzero peak adds deterministic
uniform noise in linear G.711 sample units, saturating at int16 limits.
No digital codewords are transcoded, no samples are added or deleted,
and the live SIP media path is unchanged. The fixture reports actual
modified/applied sample counts, and rejects an incomplete injection.

For example, interrupt just the downstream analogue signal for 20 ms:

```sh
COURIER_PEER_LAW=ulaw ME_V92_PCM_UPSTREAM=1 \
    COURIER_PEER_BURST=down:3000:20:0 tools/courier_peer/run.sh \
    /path/to/3453c.flash /path/to/c52.bin v92 out 65536 /tmp/courier-burst 0 140
tools/courier_peer/test_line_burst.sh
```

The unmodified engine (`3c6e43e2`) passed all 6 upstream mutes
(20/100/400 ms, both laws), with the ordinary upstream resync/retrain
mechanisms, and all four 400 ms noise bursts (peak 1,000, both laws and
directions). All six downstream mutes failed, including the shortest:
both modems remained in V.92, but the original Courier's LAPM stopped
advancing N(R). With 20 ms of downstream silence, the µ-law link
stalled at V(A)=91 (A-law 86); the peer continued sending RR(P=1)
commands, not final responses to our polls. Eventually T401/N400
terminated the connection with the upstream slicer reporting zero
rejected PCM frames. Two additional 20 ms unmodified control calls
with single-SREJ offered, in both call roles, also failed.

On diagnostic repeats, a normal digital-initiated 9.8 renegotiation
5.5 s into data mode restored both directions in both laws, without
reopening LAPM or a full retrain. A forced Phase 2 retrain was also
successful, but costs more time. The failure is not grounds for
loosening V.42's P/F checkpoint rules.

The recovery trigger fixes all six formerly failing downstream cases:
20/100/400 ms in both laws, each 64 KiB in each direction, exact. The
digital modem observes three unanswered LAPM polls with unchanged V(A),
then performs a single V.92 9.8 renegotiation, completing it 2.36–2.38 s
later at the same downstream and upstream rate. No full retrain. All
16 impaired cases (including the original upstream and noise controls)
pass; the 3 upstream cases that retrained before still recover that way.

Eight more 128 KiB duplex calls cover both call roles and laws, four
clean and four 20 ms downstream mutes. All pass, with no spurious
LAPM-triggered renegotiation on the clean lines and exactly one
LAPM-triggered physical recovery in each muted call. Three of the
longer muted calls then legitimately rate-shift to 52,000/38,666.
Combined new native transfers: 4 MiB byte-exact. The independent
libv90modem 0.10.5 12-case fractional-delay/Jp matrix also passes,
and the 84 focused V.92/LAPM regression rows pass, including a
new V.42 timer-recovery observation test (busy and ACK progress controls).

#### Repeated interruptions

The burst value now accepts a chronological comma-separated schedule
(up to 32 non-overlapping events). Each event is independently counted
and checked, on the same analogue-only path as before:

```sh
COURIER_PEER_LAW=ulaw ME_V92_PCM_UPSTREAM=1 \
    COURIER_PEER_BURST=down:3000:20:0,down:20000:20:0,down:37000:20:0 \
    tools/courier_peer/run.sh /path/to/3453c.flash /path/to/c52.bin \
    v92 out 262144 /tmp/courier-repeat 0 180
```

At `a842b032`, the two-outage calls recovered, but a third 20 ms downstream
mute at 37 s exhausted the digital modem's lifetime renegotiation limit
on µ-law. The original firmware then stopped acknowledging at V(A)=117
and T401/N400 terminated the call. The A-law call happened to recover
via its own renegotiation. The mixed upstream/downstream/noise controls
also passed.

The LAPM recovery budget is now separate from the existing noise-driven
per-call cap. Each episode allows at most `ME_V92_RN_MAX` attempts (2
by default) without real progress; after 16 cumulative I-frame
acknowledgements, a later independent outage can be recovered again.
A new B1 or a peer's rate renegotiation alone does not renew the budget.
V.42's sequence and timer-recovery behaviour, and the `ME_V92_RN=0`
disable, are unchanged. The unit test covers modulo-128 ACK wrap,
no-progress exhaustion, peer ACK progress during outstanding polls
and a disabled recovery policy.

All six two/three/mixed-outage calls at 256 KiB per direction now pass
(3 MiB). The formerly failing µ-law case completes without full
retrain and ends at 52,000/38,666. Four further calls (both roles/laws)
each apply six individual downstream 20 ms mutes at 3/20/37/54/71/88 s
following engine CONNECT, exchanging 512 KiB in each direction (4 MiB).
All pass without full retrain and end at 52,000–54,666/38,666, including
23 successful digital-initiated LAPM recoveries and independently
initiated peer rate renegotiations. Transfer time 151–156 s after
Courier CONNECT. Combined 10 calls, 7 MiB exact, 40 impairment events;
84 focused V.92/LAPM regression rows pass. Simulated analogue path,
not physical hardware qualification.
