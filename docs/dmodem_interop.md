# D-Modem's interop peers

D-Modem (github.com/D-Modem/D-Modem; d-modem.github.io/D-Modem/interop-details/)
tests its own modem offline against other vendors' modem code: SmartLink, Agere,
SM56, PCTel, HSF, Broadcom, ESS and Intel 537EP soft modems, each run on
emulated hardware (ICH/AC'97, SmartDAA, BCM4212, ES2838, 537EP, and a small
Windows kernel for the WDM drivers), plus a whole emulated USRobotics Courier.
`half_v90modem` puts our engine among those peers, so these are the first
offline calls of ours against HSF, ESS, Agere, SM56, PCTel, Broadcom and Intel
code. Like every offline test, they say nothing about the same chips on real
hardware, but they are the vendors' own DSP code.

## How it fits

Each D-Modem peer is a program (`half_<name>`, `dsp/test/modem_half.hpp`) that
reads its line's audio from fd 3, writes its own to fd 4 (16-bit samples) and
prints `created <name>: <pty>`. Its DTE is on that pty. `interop_call` runs two
of them with `netsim` (D-Modem's G.711 network) in between and acts as both
DTEs: it dials, answers, then passes data both ways and checks it.

`half_v90modem` (`half_v90modem.c`, `make half_v90modem`) is the engine as such
a program. It is the digital modem, an 8000 Hz end, and `netsim` passes it the
decoded codewords unchanged. Converting codeword to linear and back is exact in
both directions: D-Modem's `g711.h` and SpanDSP use the same ±32124 μ-law and
±32256 A-law scales. So the engine sees the same octets an RTP payload would
carry. The exception is μ-law's −0 (0x7f), which reaches `netsim` as +0 (0xff);
both are 0 V at the far D/A. The call starts when the DTE sends ATD or ATA
(`me_on_sip_connected()`, as a SIP connect does) and ends when the engine hangs
up. Samples are lockstep, n written for every n read, and the peer owns the
clock. The law comes from `NET`'s third field (`V90MODEM_LAW` overrides it), and
`V90MODEM_VERBOSE=1` turns on the engine's `[ME]` log.

## Running it

The peers wrap i386 vendor objects, so the interop programs build only for
32-bit x86 (`-m32`), on Linux with `g++-multilib`, not on the arm64 Mac. On
CT 128 (`v90modem-buildtest`, vmhost) the build is:

```bash
git clone --depth 1 https://github.com/D-Modem/D-Modem.git && cd D-Modem
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j4 --target interop_call netsim half_smartlink half_hsf half_ess half_agere half_sm56 half_pctel half_broadcom half_intel half_courier
```

The configure step lists which vendor objects it found (all of them, as of
D-Modem eceac3b). Then `make half_v90modem` in our tree, and a call is:

```bash
cd D-Modem/build/dsp/test
NET=9600:8000:ulaw SMARTLINK_V92FULL=1 STREAM=10 PROTO_B="ATX3;AT+MS=V92;AT+PIG=0;AT+PQC=0" LOG_DIR=/tmp/c1 NETSIM=$PWD/netsim ./interop_call ./half_smartlink /path/to/half_v90modem "ATX3;AT+MS=92"
```

The peer is modemA, the caller. We are modemB, the answerer, with our own AT
commands in `PROTO_B`. `tools/dmodem_matrix.sh <outdir> [row regex]` runs the
rows below three at a time. Each row uses the line settings of D-Modem's own row
for that peer (`dsp/test/interop_test.cpp`): `NET=9600:8000` for SmartLink and
Intel, and `NET_LOOP=0.45 NET=8000:8000` for the rest.

Our side needs these settings to do V.92 PCM upstream:
- `AT+MS=V92`. Our parser rejects `AT+MS=92`.
- `AT+PIG=0`.
- `AT+PQC=0`. Without Quick Connect, SmartLink reports `V92 capabilities:
  local=0, remote=1, selected=90` and trains V.90.
- `SMARTLINK_V92FULL=1` on the SmartLink side, which sets the full-V.92 bit in
  the library's runtime.

The failing rows and a SmartLink control gave the same verdicts unpaced (the
default) and with `MODEM_REALTIME=1`; the passing rows were run paced.

## V.90 NO CARRIER regression check (2026-12-03)

Rebuilt the original report's `284fec4a` and current `17a0aa5b` on CT 128
against D-Modem `eceac3b`, with each row's standard line settings and
`STREAM=10`. The original three failures reproduced, with different
stopping points. The current build transferred exact data in both
directions in all three rows and in the SmartLink control.

| Row | Original build | Current line mode, down/up (bit/s) | Current exact bytes received by caller/answerer |
|---|---|---|---|
| HSF | NO CARRIER. Valid PCM INFO1a on a retry, but the TX tap never reached Sd in this call. | V.34 26400/24000 after two V.90 attempts | 5872/6224 |
| Agere | No CONNECT by the harness's 91.0 s deadline. Two attempts reached Jd. | V.90 53333/28800 on the first attempt | 5872/6224 |
| Broadcom | NO CARRIER. The decoded INFO1a selected 3000-baud V.34 on the retries, and the TX tap never reached Sd. | V.90 49333/28800 on the first attempt | 6973/7391 |
| SmartLink control | V.90 56000/31200, exact both ways | V.90 56000/31200 | 6973/7391 |
| HSF, −12 dBm0 offer | — | V.90 52000/28800 on the first attempt | 6606/7002 |

The original Phase 3 label hid a Phase 2 fault. Our transmitter repeated
INFO1d before a CRC-valid INFO1a on the failing calls. The HSF and Agere
transmit taps show only 1507 and 1508 silent samples (188 ms) between the
first INFO1d burst and its repeat. V.90 §9.2.1.2.6 allows 700 ms plus a
round trip for INFO1a and calls for detecting INFOMARKSa or Tone A. The
deadline fix is `6b368e4e`. The current calls each accepted a PCM INFO1a
after one INFO1d on the initial attempt. `cb6b73e6` also corrected our
fixed 300 ms L2 probe under §9.2.1.1.7.
[L2 transmit measurements](#phase-2-l2-ends-at-tone-a-not-at-300-ms-2026-11-25)

Our TX tap for Agere matched the passing call byte for byte for the first
37212 samples aligned at Sd, including 384T of Sd, 48T of S̄d, all 20004T
of TRN1d, and 16776T of Jd (§9.3.1.3–.5). With Phase 2 fixed, the later
Agere and Broadcom failures were in Phase 4. Our CP framer had mistaken
the end of SCR for a sync and swallowed the real CP/CP′. With the framer
fix (`5589721f`), the current captures show CRC-valid CP and CP′ for both
peers (V.90 Table 14, §9.4.2.2–.4).

The current HSF trace accepts the HSF's own Ja descriptor (`N=147`,
`LSP=126`, `LTP=126`, V.90 Table 12 and §9.3.2.9, fixed by `221960e2`),
completes DIL and accepts CPt on both attempts at the default −6 dBm0
offer. The HSF asks for Ucodes 97, 88, 77, 52, then retrains before CP.
At −12 dBm0 (INFO0d Table 7, bits 33–37) it asks for 88, 81, 68, 45 and
sends CRC-valid CP and CP′. The engine TX taps for these offers agree for
54258 samples from their first Sd into DIL. The default HSF row exercises
the V.34 fallback (`be7665c2`, V.90 §9.2.1.1.8 and V.34 §11.4.1.2.2),
and the separate `hsf_v90_ulaw_minus12` row exercises V.90 data.
[Phase 4 comparison with half_open8](#phase-4-the-hsf-fails-on-the-training-constellation-our-info0d-lets-it-ask-for-2026-11-25)

Run the offline regression with the built vendor harness on CT 128:

```bash
CHECK=1 CAPTURE=1 tools/dmodem_matrix.sh /tmp/v90-interop-check \
  '^(hsf|agere|broadcom|sl)_v90_ulaw(_minus12)?\|'
```

`CHECK=1` exits nonzero on a failed call or missing or inexact traffic in
either direction. It also requires V.90 data mode in the Agere, Broadcom,
and −12 dBm0 HSF rows. `CAPTURE=1` writes the engine's `live-tx.g711` and
`live-rx.g711` into each row's output directory. The five rows passed all
25 offline calls on the current build across the default line and
`NET_DELAY=1,2,3,4` ms. The original build failed the check on the default
line, with only the SmartLink control passing.

## D-Modem's own V.34 pump: its B1 turns to data part way (2026-12-01)

This is `dmodemd`'s own V.34 (no vendor emulation) calling our answerer, using
the `v34` row of `tools/soak/dmodem_v91_call.py` (D-Modem `AT+MS=V34`).
Before the fix, every call went down the symbol rates by B1 retrains:

- At 3429 our B1 correlated at 0.52–0.62.
- At 3200, 3000 and 2800 it read about −11 dB.
- At 2743 one B1 correlated 1.000.

With the retrains disabled (`ME_V34_RETRAIN_ON_LOSS=0`), 3429/33600 showed the
problem was ours alone:

- D-Modem decoded our data with no errors: 20/20 lines.
- We read D-Modem's data at 0.67 from the grid (white) after a 36.9 dB
  Phase 4 TRN.

The call is deterministic: the same seed and the same 0.622 on every run, live
and in `v90_engine_replay --sync`. Two checks found the cause:

1. **Our template is right.** We built B1 from the same carried scrambler
   state (D-Modem doesn't reset its scrambler before B1 either; see the ESS
   section) with D-Modem's own `V34DataTx`. All 120 symbols are identical to
   our template.
2. **D-Modem's transmitted B1 is not all ones.** The received B1 follows that
   template to within 1.2 lattice units for exactly 64 symbols (8 of the 15
   mapping frames). After that it is still on the odd grid and inside the
   constellation, but at other points.

So D-Modem's B1 is data from mapping frame 9 on. `V34DataTx` takes its bits
from the core (`CoreBits::get`), which fills ones only where the core has
none. Once its V.42 has an ODP queued, B1 carries it.

V.34 10.1.3.1 makes B1 "one data frame of scrambled ones". Correlated over the
whole frame, half a frame of the wrong sequence:

- gave the 0.52–0.62 score;
- made our calibration fit the gain, phase, residual carrier and the B1 taps
  to the wrong sequence;
- turned every data mode white.

2743/24000 worked only because that one B1 went out before D-Modem's core had
anything to send.

**Fix.** `v34_rx_b1_search()` also scores every candidate on B1's first four
mapping frames. When no template reaches 0.9 over the whole frame but one
reaches 0.95 over that prefix, it takes that one and measures how many whole
mapping frames still follow it. The calibration (`v34rx_data.c`) and
`v34_rx_condition_b1_equalizer()` then fit over those frames only. Their phase
is still referred to B1's last symbol, and B1 keeps its nominal length for the
deframer's superframe and 8.2 switching-pattern phase.

| Run | Our B1 | Data / result |
|---|---|---|
| Replay, before the fix | 0.622 | 0.67 from the grid |
| Replay, after the fix | "64 of 120 symbols follow the template (correlation 1.000)" | 0.15–0.23 from the grid at 33600, B1 36.5 dB |
| Live `v34` row, 2/2 | — | 33600 both ways, LAPM, 20/20 lines each way, no retrain |
| Live `peer-escape` and `our-escape` (the V.91 escape rows) | — | 20/20 each way at 33600; before the fix, 0/20 one way |

The same calls showed one more defect of ours. The 11.6 fall-back read the
data-SNR table's "not calibrated" value, 99 dB, as a threshold. That table has
no rows for 2743 and 2800 baud, so every data mode at those rates
renegotiated down one step after 2 s: 36.1 dB at 24000, 0.08 from the grid.
The fall-back now skips 99, as the V.90 check always did. The B1 fall-forward
no longer opens at a symbol rate the table doesn't cover, since nothing there
could confirm it.

When B1 fails to correlate, V.42 detection may already have timed out on
the undecodable bits. A full V.34 §11.5 retrain now reruns V.42 §7.2.1
detection if it was still probing or had fallen back to buffered V.14.
It retains any CONNECT already sent to the DTE.
In the engine-pair regression, the answerer reported CONNECT 31200
in buffered V.14 and retrained from 3200 to 3000 baud. On the retry,
B1 measured 35.5 dB at the answerer and 35.7 dB at the caller. Both sides
established LAPM at 26400 bit/s and exchanged their exact payloads.
The answerer reported one CONNECT, before the retrain.

## The HSF's §9.6 stall on v90ras was CT 128's stale bridge (2026-12-01)

One live HSF V.90 call (13891113 round, `m1389_hsf_1`) lost 3 of 10 LCP
echoes. That was an 18 s outage. 15 s into data, our upstream fall-forward
opened §9.6: Rd, the HSF's S, TRN2d until its CP (15114T), then MP and MP′.
The HSF sent CP with the acknowledge bit clear for 0.9 s, never CP′, then
Tone A. Both sides retrained from Phase 2 and came back at V.90 31200 up.
Every step of ours matched a passing call's renegotiation (`m1389_hsf_2`,
CP′ 0.6 s after CP).

**The cause was the HSF's input, not our renegotiation.**
`/root/half_sip_call.py` on CT 128 was the copy from before 1d6844e1, with no
`--prefill`. At line time 24.92 s, 11 s before the renegotiation, a frame
arrived late. The bridge played 160 samples of u-law silence and kept the
late frame. Matching what the HSF heard (`line-rx.g711`) against our transmit
tap (`live-tx.g711`) block by block, the offset steps from 160 to 320 samples
there and stays. 160 samples is 26⅔ data frames: the HSF's frame phase moved
4 symbols. The passing calls have no step, and our RTP sends had no gap over
25 ms.

Three checks pinned it:
- **Replaying the HSF.** `tools/soak/harness_replay.py` feeds a call's
  `line-rx.g711` into a fresh `half_hsf`. With `--shift 135` it reproduced
  the failing call: CONNECT, then the retrain at second 39 (0.97 correlation
  with the live output). Afterwards `AT#UD` gave tag 32=0 and 33=2 (the HSF
  requested no retrain and granted two), where the passing calls give 33=1
  (the renegotiation alone). So the HSF took something it heard from us as a
  retrain request.
- **A slip offline.** `/root/netdiag/netsim_slip` (D-Modem's netsim plus
  `NET_SLIP=<at s>:<samples>`, which inserts that many zero samples toward the
  caller once; built by `/root/netdiag/mkslip.sh`) ran the HSF row with
  v90ras's environment and a renegotiation forced 8 s into data:
  - with `NET_SLIP=25:160`, the HSF retrained in 4 of 4 runs, at our next
    renegotiation (Ri) or by itself in data;
  - without the slip, 4 of 4 renegotiations completed (`/root/hsfrn.sh`).
- **The prefilled bridge.** The repo's bridge, now copied to CT 128, gave
  10 of 10 live HSF V.90 calls passing (13:38-13:50: PPP 10/10 echoes and
  10/10 pings each, no mid-call underruns). Three of them (`--hold 45`) ran
  the fall-forward renegotiation 28800 -> 31200. All three completed, with no
  retrain. The fall-forward is marginal on this line (36.3-36.5 dB against
  35.9 plus margin), so the shorter calls didn't open one.

A slip in the downstream is fatal to V.90 framing whoever the peer is (see
the Agere note above, which found the same bridge defect first). The HSF keeps
decoding data across one, but it cannot renegotiate afterwards. Nothing in our
renegotiation changes.

**All of v90ras's renegotiations since 2026-11-24, split.** 52 of 387
V.90 renegotiations ended in a peer retrain. To place them:
- each call's `SIP media connected` was matched to the CT 128 bridge run
  answered within 4 s, using bridge.log's creation time;
- a "slip" means bridge.log has a mid-call underrun between 5 s into the
  call and the Rd.

| Peer | Ok | Failed | Where the failures were |
|---|---|---|---|
| Agere | 79 | 27 | 4 after a slip. The other 23 were 29-30 Nov A/B arms before the shaping clamp (33e2069e) or with it off. After the clamp and prefill (from 30 Nov 02:30): 44 of 45, and the one miss was a clamp-off arm. |
| Broadcom | 27 | 18 | All 29-30 Nov, nearly all in "off"/"base"/"old" arms (before the 250 ms Sd wait, f07cb576, and the clamp). Peer-opened, in TRN2d. Since: 6 of 6. |
| ESS | 21 | 0 | |
| HSF | 7 | 1 | The slip above. |
| Intel | 2 | 1 | `abpeers/18-intel-on`, an A/B arm. |
| No CT 128 bridge | 199 | 5 | Two ESS calls at 12:21-12:25 on 30 Nov, rate-hunting through §9.6 (drn 15 -> 18) before 7f093948 cut the renegotiation's TRN2d. |

Since the 30 Nov 14:46 deploy (705e04e7, which has the clamp, the Sd wait
and 7f093948): 38 of 39 renegotiations completed (Agere 8, Broadcom 5, ESS 7,
HSF 5, other peers 13). The one failure is this slip. No renegotiation
failure of ours is open on the current build.

## Optional 3429-baud upstream, opt-in (2026-11-29)

`ME_V90_UPSTREAM_3429=1` turns on V.90 6.2's optional 3429-symbol/s upstream.
It is off by default and nothing changes without it. With it, as the digital
modem:
- INFO0d bit 40 is set (Table 7) and INFO1d offers its 3429 row (Table 9 =
  V.34 Table 15, bits 70:78).
- The V.34 profile a V.90 call starts on is 3429/33600 instead of 3200/31200,
  so the row and MP can reach 33600 (V.34 Table 2). The 3000 and 3200 rows stay
  capped at their own maxima.
- An INFO1a with Table 10 bits 34:36 = 5 is accepted. Without the knob it is
  still rejected, which is what the Intel/Conexant V.92 needs
  (`serial-x0-2052`).
- The T/3 upstream receiver runs at 72000/7 Hz (3 x 2400 x 10/7, V.34 Table 1).
  An integer 10286 Hz would be a 125 ppm clock error, which V.90 cannot
  survive, so the rate is now a fraction (`v90_t3_internal_den`). At 3000 and
  3200 the denominator is 1 and the arithmetic is unchanged.

As the analogue modem it picks 3429 when INFO0d bit 40 and INFO1d's row both
allow it, and opens CP bit 12 (33600).

Two traps came up. Both stay hidden as long as the peer picks 3429:
- The 3429/33600 start profile has no V.34 Table 2 mapping at 3000 or 3200. An
  analogue modem that kept 3200 then lost the pre-MP 4-point measurement, because
  the B1 template model could not be built. The result was four retrains in the
  loopback. The receive rate is now capped at the selected symbol rate's
  maximum before the T/3 capture starts.
  The same thing would break a 3000-baud upstream with the knob OFF (31200 has
  no 3000 mapping). That fix is not in this change.
- A retrain restart (9.5.1.1) stays on 3200/31200. It cannot offer the 3429
  row anyway, because no INFO0 is re-sent and INFO1d reads "3429=0". The first
  version restarted on 3429/33600, and an HSF that then declined V.90 at 3200
  left its V.34 fallback with an unmappable ceiling.

**Loopback** (`engine_pair_test`, three rows in `tests/fast.list`): 3429/33600
up, 56000 down, V.14 exact both ways in both laws. B1 is acquired at 100%. Our
4-point SNR reads 37.4 dB. When only the digital side offers 3429, the analogue
modem keeps 3200 and runs 31200.

**D-Modem rows** (CT 128, knob on, our side only):

| row | upstream chosen | upstream rate | our 4-point SNR | data |
|---|---|---|---|---|
| agere_v90_ulaw | 3429 | 33600 | 37.2 dB | exact |
| agere_v92_ulaw (runs V.90) | 3429 | 33600 | 37.0 dB | exact |
| broadcom_v90_ulaw | 3429 | 33600 | 36.9 dB | exact |
| broadcom_v92_ulaw | PCM (V.92) | -- | -- | exact |
| hsf_v90_ulaw | 3429, then retrain to 3200 and V.34 fallback | -- | -- | exact |
| hsf_v92_* | V.92, then V.90 3200 and V.34 fallback | -- | -- | 6 of 8 exact |

With the knob off the same Agere and Broadcom rows run a 3200 upstream at 28800
(4-point SNR 33.9-34.3 dB), so 3429 is now a rate gain of two steps on them.
D-Modem's own `half_open8` gets Agere 24000 and Broadcom 33600 at 3429.

**The first version ran these rows at 24000, and the cap was ours: the T/3
FSE was too short for the 3429 band.** Its 4-point SNR read 28.8-28.9 dB at
3429 against 33.9-34.3 dB at 3200, while our L2 probe read the line the same
at both (35.4 against 35.5 dB). Our rate selection was not the cap: INFO1d's
3429 row, `v90_upstream_baud_max_bps()` (33600) and the SNR-to-rate rule
(`me_v90_upstream_rate_for_snr()`, bits scale with baud/2400) all allow 33600
at the SNR the line has. Replaying the Broadcom row's tap
(`v90_upstream_replay`, one variable per build) gave these data-mode receive
SNRs at 3429:
- base (63-tap Hilbert, 33-tap resampler, 21-tap FSE): 27.5 dB
- 65-tap resampler: 27.5 dB
- 127-tap Hilbert: 28.1 dB
- 41-tap FSE: 35.7 dB

The 3429 band (1959 Hz carrier) reaches about 74-3845 Hz, within 155 Hz of
the bearer's 4 kHz Nyquist, and seven symbols of taps cannot equalise those
edges. The FSE length is now per call (`v90_t3_fse_taps`, at most
`V34_V90_T3_FSE_TAPS_MAX` = 41). 3429 takes 41, and 3000/3200 keep 21. The
3200 row's tap replays byte-identically at 21 taps (32.6 dB).

The same 41 taps read 37.0 dB on the 3200 row's tap, against 32.6 dB at 21.
That would be a rate gain at 3200 too, but it has never run live, so it stays
behind `V90_T3_FSE_TAPS=41` until an A/B.

**Live A/B on v90ras (2026-11-29, db70cf9c, `rig/v90ras/README.md`): the
knob loses, so the default stays off.** D-Modem's Agere and Broadcom dialled
2950 over SIP from CT 128, with the arms alternated:
- **Agere, knob off:** V.90 on the first attempt 3 of 3 (3200/28800 up).
- **Agere, knob on:** 3429 was picked 3 of 3, and each time the peer
  retrained about 760 ms into our Jd. The calls ended in V.34 31200 twice and
  in V.90 3200/28800 once, after a retrain.
- **Broadcom:** flaky in both arms. Knob off: V.34 31200, V.90 28800 after two
  retrains, and one NO CARRIER. Knob on: V.34 31200 twice, and V.90
  **3429/33600 up** (46666 down) on the first attempt.

**Is the Agere loss ours? Checked field by field; the evidence says no.**
- **Our Phase 3 transmit is byte-identical.** We compared our live TX taps
  aligned at Sd: the failing knob-on call (`line0-422083`) and a passing
  knob-off call (`line0-421652`) agree on 100% of bytes from Sd through
  Sd/S-bar-d, TRN1d (20004 symbols) and Jd. They agree up to Sd+3.3 s,
  where the Agere's Tone A begins. Two knob-off calls agree the same way.
  The Ja-to-Sd hold (0 ms) and every stage time are the same in both arms.
  So Jd's fields, the Sd/TRN1d lengths and the RTD hold do not depend on the
  upstream baud.
- **Phase 2 differences are conformant.** The Agere's own status log
  (`half_agdbg` on the live calls) shows what it took from us. It accepted
  INFO0d bit 40 and INFO1d's 3429 row and chose 3429 at 1959 Hz, with
  pre-emphasis 0 and Tx power -3 dB. Those are the same fields as at 3200
  (1920 Hz, 0, -3 dB). Its L2 analysis projects 33600 at 3429 (in-band SNR
  36.1-36.3 dB). It measured the same RTD (83-93 ms) in both arms.
- **The Agere fails on its own downstream training.** After "S/S~ to
  acknowledge Ja detected" (our Sd/S-bar-d), it reports a PCM
  Signal/Noise Ratio on our TRN1d and retrains with exception 40009326 when
  that is low. On a bit-exact SIP bearer the figure is bimodal from call to
  call, in both arms, while our bytes stay identical:

  | arm | first-attempt PCM SNR (Agere's log) | outcome |
  |---|---|---|
  | off (3200) | 17.4, 0.9, 34.4 dB | retrain, retrain, V.90 |
  | on (3429) | 12.1, 1.2 dB | retrain, retrain (3200 retry: 34.4 dB, V.90) |

  Counting the A/B above: the Agere reached V.90 on the first attempt 4 of 6
  times at 3200 and 0 of 5 at 3429. The failure mode itself is not specific
  to 3429.
- **Offline it needs the loop-free line.** With `NET_LOOP=0.45` (a codec
  sampling the analogue loop) the Agere passes 3429/33600 every time,
  including with v90ras's environment and with `MODEM_REALTIME=1` (2 of 2).
  Without the loop it retrains at Jd 3 of 3 in BOTH arms. D-Modem's own
  note on `agere_v92_qc` says its V.90 training fails at some delays on such
  a line.

So the measured case is the Agere's PCM receiver on a sample-exact digital
bearer. It reads our identical TRN1d at 1-17 dB on some calls and 34 dB on
others, and in this small sample it was unlucky more often when its own
upstream ran at 3429. We have not shown why its alignment luck would depend
on its own symbol rate, and nothing we transmit differs. A real analogue line
(a codec in the path) is what the Agere is built for, and offline it passes
there at 3429.

**A per-call fallback does not rescue it (bc8435d8, live A/B 2026-11-29).**
With the knob on, a 3429 attempt that retrains before data now withdraws
3429 for the rest of the call (INFO1d 3429 row 0, INFO0d bit 40 cleared).
The withdrawal fired on every failed attempt, and the retry was offered 3200
only. But the Agere's 3200 retry failed its own PCM training again on 2 of
3 calls, and it then chose V.34. Over 4 rounds:

| peer | knob off | knob on |
|---|---|---|
| Agere | V.90 4/4 (26400-28800 up), 22.4-23.9 s | 3429/33600 1, V.90 3200/28800 1, V.34 31200 2; 22.6-34.0 s |
| Broadcom | V.90 28800 2 (50.6 s), V.34 31200 2 (31-32 s) | 3429/33600 2 (23 s), V.34 31200 2 (41.2 s) |

Over both A/Bs the Agere reached V.90 on 7 of 7 calls with the knob off and
3 of 7 with it on. `rig/v90ras/README.md` has the per-call table.

**Default:** stays off. The live per-peer rates are in the A/B above, and
offline the Agere and Broadcom rows run 3429/33600. Switching the default
would still cost the Agere's SIP-bearer first attempts 0 of 5 against 4 of 6,
and it would need the Intel/Conexant check (`serial-x0-2052`).

**Knob off:** the full 27-row matrix gave 25 of 27 in one sweep. The two misses
were `hsf_v92_ulaw` and `we_broadcom_v34_ulaw`, and the sweep ran alongside
other CT 128 load. Re-run three times each on this change and on unpatched
main, both passed 3 of 3 on both. The HSF V.92 rows are flaky either way, and
the failure takes the same path every time: CPd deadline, two Phase 2
restarts, then a V.34 fallback that never connects. Over 8 calls (both laws, 4 each),
the knob off gave 7 of 8 and the knob on 6 of 8.

## Live first attempts need a 9.3.1.3 wait before Sd (f07cb576, 2026-11-29)

**The Broadcom's "retrain during our MP" (tx_phase 15) at 3200 was our Sd
timing.** §9.3.1.3: "After receiving Ja, the digital modem may wait for up to
500 ms and shall then transmit signal Sd". We sent Sd at once. Since f07cb576
the V.90 initial attempt waits 250 ms (`ME_V90_SD_DELAY_MS` overrides; 0 is the
old behaviour). The wait is cut so Sd still meets 9.3.2.4's 1500 ms and the
950 ms Sd-arrival deadline when the Ja age and round trip are known. V.92 is
unchanged: offline the Agere's V.92 row connected 49333 against 53333 with it.

What was checked first, failing against passing knob-off Broadcom first
attempts on v90ras (loop-free SIP via `half_sip_call2.py`):
- **Our transmit.** `tools/v90_trn2d_spec_decode.py` on our TX tap: TRN2d
  descrambles to all ones and every MP is CRC-valid (342-349 frames), drn 12
  (28800 up), ack 0, in failing and passing calls alike. Ri/R-bar-i end in one
  Ri plus 4 barred repetitions in all of them.
- **Our DIL.** It is byte-identical between failing and passing calls (0
  differing bytes over about 25000 samples each).
- **The bearer.** What the Broadcom received is byte-identical to our TX tap
  (0 differing bytes over 52-60 s). RTP send and receive gaps never exceed
  24.4 ms.
- **Its CPt.** We decoded it CRC-clean every time. The failing calls are
  those where the Broadcom designed an unusual constellation from that
  identical DIL: Ucode 70 in place of 71, or a 9- or 32-point set.
- **Our offer.** INFO1d is the same on every retrain.

What differed was the Sd wait. Over 11 knob-off calls, every Broadcom attempt
that held in data at CP drn 15 was a retry from our retrain cycle's 250 ms
slot. Every attempt with Sd at once either retrained in MP and declined V.90,
or dropped CP from drn 15 to 10 and retrained about 1 s into data. The peer
log for the Agere (`half_agdbg`) shows its PCM SNR on our TRN1d moving with the
wait as well: 1-2 dB at 0 ms on every recent call, 17-35 dB at 250 ms.

Live, alternated arms on v90ras, 4 rounds each:

| A/B | Broadcom first attempt V.90 | Broadcom final | Agere final V.90 |
|---|---|---|---|
| `ME_V90_SD_DELAY_MS=250` vs default (6e08609d) | 3/4 vs 0/4 | 46666 at 23 s x3 + V.34 1 / 40000 at 50.6 s x3 + NO CARRIER 1 | 8/8 vs 2/8 (two A/Bs) |
| f07cb576 vs 6e08609d binaries | 4/4 vs 0/4 | 46666 at 23 s x4 / V.34 31200 x3 + 40000 at 50.6 s x1 | 3/4 (1 NO CARRIER) vs 2/4 |

- **Agere caveat.** Its first attempt still fails often in both arms: at
  250 ms it retrained during our Jd on 3 of 4 calls of the binary A/B, and the
  retrain cycle's 0 ms retry then held twice. With Sd at once, 2 of 4 failed in
  Jd, and 2 of 4 reached data, retrained about 1 s into data, and ended in
  V.34. The "PPP FAIL" calls in both arms are that data-mode retrain. So for
  the Agere the gain is partly that the first attempt and the retry now use
  different waits. Neither wait is reliably good for it on this bearer.
- **Offline**, D-Modem matrix V.90/V.92 rows: 17/17 exact at base and 17/17
  with the 250 ms wait. On f07cb576 the Agere and Broadcom V.90 and V.92 rows
  and the SmartLink, ESS, Intel, SM56 and PCtel V.90 rows pass exact.
  test-fast 797/797.
- **The retrain cycle must keep 0 ms first.** b93305f6 reordered it to 250,
  0, 500 and lost every Agere call; reverted. Live on v90ras, 22:37-22:53, binaries
  swapped by rename, 4 rounds alternated, `AT+MS=V90`:

  | peer | b93305f6 (retry at 250 first) | f07cb576 (retry at 0 first) |
  |---|---|---|
  | Broadcom | V.90 46666 at 22.7-23.0 s 3 (one PPP pings 7/10), V.34 31200 at 31.9 s 1 | V.90 46666 at 22.8-23.1 s 4 (one PPP pings 0/10) |
  | Agere (`half_agdbg`) | NO CARRIER 4/4 | V.90 50666 4/4 (22.9-32.1 s; one PPP pings 7/10) |

  The Agere's own log for a b93305f6 call: its first 250 ms attempt fails its
  PCM SNR on our TRN1d (18 dB, exception 40009326), the 250 ms retry fails the
  same way (19 dB), the third attempt declines V.90, and its V.34 Phase 3 fails
  (exception b3221) -> NO CARRIER. So the Agere needs a *different* Sd timing
  on its retry, and the 0 ms slot is the one that holds for it. The Broadcom
  now holds its first attempt, so it rarely reaches the cycle at all. Whatever
  makes the Agere's 250 ms attempt fail and its 0 ms attempt hold is open
  (the cycle order is not the lever).
- **Open.** The Agere's data-mode retrain shortly after CONNECT is
  uninvestigated.

### Why the Agere's first attempt fails: Sd's phase against its Ja (2026-11-30)

It is not the 250 ms. The Agere's verdict on our TRN1d (`Connection Status
Info 12: SNR`, exception 40009326 when it fails) is a deterministic function of
where our Sd arrives relative to the start of its own Ja, modulo 48 samples
(6 ms; 48 = lcm of its 16-sample transmit grid and the 6-symbol data frame).
Our transmit after Sd is byte-identical apart from the shift, and §8.4.4/8.4.5
hold (64 x {+W,+0,+W,-W,-0,-W}, 8 inverted, TRN1d a multiple of 6), so the
grid is the peer's.

- **Live, 82 attempts across today's A/Bs** (`half_agdbg` to 2950, positions
  in the Agere's own `line-rx`/`line-tx`): Sd always arrives at the same phase
  of its 16-sample grid, and it ends Ja (§9.3.2.4) 736, 752, 768, 784 or
  800 samples later. That latency follows Sd's phase mod 240 of its Ja start,
  and the verdict follows the latency: 752/800 -> 34-35 dB, 736/768 -> 18-19,
  784 -> 1 (with a few exceptions on later attempts).
- **Offline it is exact** (`interop_call ./half_agdbg`, no loop): 12 runs with
  the same 250 ms gave 35/34 x5, 18/19 x4 and 1 x3, so the delay does not set
  it. Against the phase measured on our taps (Sd minus the start of its Ja),
  all 19 runs agree: 2 -> 1 dB (7/7), 10 -> 0, 18 -> 15-19 (5/5), 26 -> 27,
  34 -> 34-35 (5/5), 42 -> 40.
- **Steering confirms the cause.** `ME_V90_SD_JA_PHASE` (experiment, default
  off) adds 0-47 samples to the wait to aim at a phase. On 24 steered runs the
  SNR in dB roughly equals the real phase from 17 to 48 samples, then drops to
  0-1 dB from about 5 to 16. SNR >= 25 dB passes the TRN1d check and phases
  22-40 connect V.90 at 46666-52000; 41-48 pass TRN1d at 41-48 dB but end in
  V.34 31200; below 20 fails TRN1d. About 40% of phases work.
- **So 250 ms and the 0 ms retry only move the phase.** On the live rig our
  Ja detection lands on a repeatable grid, so a given wait gives the same
  phase call after call: 250 ms lands near 18 (18-19 dB, fail) for the
  usual Ja-detection position, and the f07cb576 retry at 0 ms lands near 34
  (35 dB, pass). b93305f6's second 250 ms attempt landed on the same bad
  phase again.
- **Open.** A fix would aim Sd at phase ~30 of the analogue's Ja. The
  knob's estimate (Ja age from the descriptor's bit count, plus the round
  trip) scatters by up to about 15 samples: aiming at 2 landed at 28-32 every
  time, but aiming at 18, 34 or 42 scattered over 0-45. It needs a
  sample-accurate Ja-start estimate (its energy onset after the silence that
  follows TRN) and a live A/B. Whether a real Agere chip has the same grid,
  rather than only this emulation, is unknown.

**Exact steer, e1c6110b (2026-11-30).** The receive path records the Ja
onset (the first sample >= 1024 after >= 400 quiet ones while we wait for Ja).
The transmitter then holds Sd, at most 96 samples past the 9.3.1.3 wait, until
Sd + RTDEd - onset is the target mod 48. Offline the onset and Sd indices are
exact (a constant offset from the taps on 24 runs). The only scatter left is
RTDEd (9.2.1.1.4, 181-219 samples on a fixed path), because it includes the
peer's own reversal reaction. Offline, tap phases 20-42 connected V.90 first
time on 30/33 runs. Aimed at 42, 6/6 landed at 24-34 and connected at
46666-52000. With the knob on, the matrix's V.90/V.92 rows pass exact 17/17
(the steer engaged on 10; V.92 is excluded).

Live A/B on v90ras (e1c6110b, `ME_V90_SD_JA_PHASE=42` by drop-in against none,
4 rounds alternated, 2026-11-30 00:18-00:42, late ticks 0 on every call):

| peer | steer on | steer off |
|---|---|---|
| Agere, first-attempt SNR | 38-39 dB 8/8 | 35 dB 4, 17-19 dB 4 |
| Agere, result | V.90 first attempt 7/8 at 22.7-23.0 s (52000 x6, 50666 x1); 1 retrained, 52000 at 41.8 s; PPP pings 9-10/10 | first attempt 3/8 (50666, 22.9 s), retry 4/8 (50666, 32.1 s), NO CARRIER 1 |
| Broadcom | V.90 first attempt 4/4 (46666 x2, 45333 x2) | V.90 first attempt 4/4 (46666; one call PPP pings 0/10) |

The steer moves the Agere from about 40% to 7/8 first-attempt V.90, and its
SNR now lands near the top of the window, which also raises the rate (52000
against 50666). The default is still off. It is tuned to this peer's grid
(an emulated Agere), it costs every V.90 call up to 12 ms of extra wait, and it
depends on a quiet gap before Ja (peers with none are left alone).

**Choosing the target (2026-11-30).** A live sweep (targets 30, 36 and 42,
4 Agere calls each, interleaved, 00:45-00:57) gave V.90 on the first attempt on
all 12 calls at 22.6-23.8 s. The SNR tracks the target: 30 -> 28-29 dB
(46666-48000), 36 -> 35 dB (50666), 42 -> 38-39 dB (50666-52000, one 37333).
The PPP misses were 1-2 of 10 echoes or pings (the open data-mode retrain), not
training. Live, the window centre is 36: SNR 25-40 passes and about 41 and up
falls back to V.34. Offline (15 targets x 5 runs) only 39 and 42 went 5/5,
with SNR about target - 14. So RTDEd's bias differs by about 12 samples
between netsim and the SIP rig, most of the window's width. A fixed target
suits one path. To be robust, RTDEd needs its bias removed (it includes the
peer's own block-quantised reversal reaction, 9.2.1.1.4).

**The target is path-independent; RTDEd was not (2026-11-30).** What sets
the Agere's TRN1d verdict is the network round trip, not RTDEd. I measured the
true round trip by matching our taps against the Agere's own line streams
(`half_sip_call2 --out`, exact codeword matches in random data). At Sd time
on the SIP rig it was 480 samples (160 down, 320 up), and RTDEd read 702-703
(862-869 on calls with one more packet). That is a constant 222-223 samples of
bias: the Agere's own reversal reaction plus our detection latency (9.2.1.1.4).
In netsim the round trip is 0, yet RTDEd read 151-229 across 96 runs. At a
fixed RTDEd-based target of 42 the Agere's first SNR still ran from 1 to 48 dB,
and it was a clean function of the raw phase (Sd tx minus Ja onset, no round
trip):

| raw phase (mod 48) | 38 | 41 | 44 | 46 | 0 | 2 | 4 | 6 | 14 | 17 | 20-21 |
|---|---|---|---|---|---|---|---|---|---|---|---|
| Agere first SNR, dB | 18-19 | 23-24 | 25-26 | 27 | 28 | 30 | 33 | 34 | 40 | 43 | 1 (6 runs), 48 (1) |

The live sweep falls on the same curve once its 480 (= 10 x 48) is used in
place of RTDEd: target 30 is raw 46 (28-29 dB live), 36 is raw 4 (35), and 42
is raw 10 (38-39). So the 6-sample live/netsim gap in "Choosing the target"
was RTDEd's bias, not the Agere.

`ME_V90_SD_JA_RTD=<samples>` replaces RTDEd in the steer. Offline A/B, 30 runs
each, alternated, clamp on in both arms:

| steer | Agere first SNR | CONNECT |
|---|---|---|
| RTDEd, target 42 | 1-43 dB (median 30), one 255 | 41333-54666 |
| `ME_V90_SD_JA_RTD=0`, target 7 (raw 8) | 36 dB in 30 of 30 | 52000 in 30 of 30 |

A constant only fits one path, so this is not a default. Live, RTDEd's bias is
steady, and RTDEd target 38 is the same raw phase 8.

**Live check, RTDEd target 38 (02:05-02:11, 67af0d02, drop-in with the clamp
on, 8 Agere calls).** Seven first attempts read 36-37 dB, as the offline
network-round-trip arm did, and connected at 52000 in 23.0-23.4 s. The eighth
read 1 dB, retrained and connected at 50666 in 32.4 s. In its taps the SIP
path's downstream delay is 160 samples at 60000 and 320 from about 100000 on.
So the jitter buffer probably stepped by one packet between Phase 2, where
RTDEd was measured (702, round trip 480), and TRN1d. (The early part of these
calls is byte-identical, so the tap-to-call pairing is probable, not certain.)
160 is 16 mod 48: raw 8 becomes 24, inside the failure band. The good window
(raw 38 through 17) is too narrow to ride out a one-packet step. Calls 1 and 2
lost 2 of 10 LCP echoes, with pings 10/10 and no Agere retrain.

**Those three misses were the test harness.** `tools/soak/half_sip_call.py`
played received RTP with no prefill. A frame that arrived a few ms late found
the queue empty, and 160 samples of silence went into the Agere's line: a
splice in its received stream, with the delay a frame longer for the rest of
the call. Calls 1 and 2 each logged a mid-call underrun in data, 2-4 s after
CONNECT. Call 6 logged one at 17.7 s, in Phase 2/3: that is the 160 -> 320
step. Across the earlier sweeps, every mid-call underrun after CONNECT came
with an echo loss. The harness now holds `--prefill` frames (default 2)
before playout. Re-run, same settings, 12 calls (02:14-02:23): V.90 first
attempt at 36-37 dB and 52000 on 12 of 12, PPP 10/10 echoes and 10/10 pings on
12 of 12, and no mid-call underruns.

### The Agere's data-mode retrain: our downstream's 4 kHz line (2026-11-30)

About one Agere call in seven retrains a few seconds into V.90 data. This
covers sweep calls 1 and 8 live, 4.0-4.7 s in, and 7 of 48 offline runs,
0.7-6.9 s in. It costs the PPP link about 10 s, and the 1-2 lost echoes or
pings per call above are that gap. The Agere logs `Retraining! (Remote
request)` and `Retrains granted: 1`. The library has separate strings for a
local retrain, so it took this one as ours. On the line it answers per
§9.5.2.2: 75 ms of silence, then Tone A, which is its reply to a Tone B it
thinks it heard for more than 50 ms. Our transmit tap is continuous and
ordinary through the onset: no silence, no DC step, no R pattern (§8.6.4), and
no 1200 Hz peak above 4% of the energy in any 50 ms.

**It is a function of our downstream alone.** Netsim at `NET=8000:8000` gives
the emulated Agere our codes exactly, and the library's time is its samples.
Replaying one run's `live-tx.g711` into `half_agdbg` alone, with 5504 samples of
lead-in and `AGERE_SYNC=4800`, reproduces it. The Agere reaches data at the same
point and retrains 10.986 s later, as in the original. Splicing in other data
from the same call bisects the trigger to about 500 samples (262250-262750),
ending about 200 ms before the retrain. Replacing any part of it postpones the
retrain by 0.348 s, to the next such stretch, rather than removing it.

**What our downstream has that the Eicon's does not.** In data mode the
autocorrelation of our transmitted samples alternates ±0.12 at every lag out
to 84, with no decay. So 12% of the power is a coherent 4000 Hz line. The Eicon
card's data-mode downstream (`reference-data/artifacts/eicon-digital-downstream`)
has the shaper's short-lag dip and nothing beyond about lag 6: ±0.03 at lags
13, 14, 20, 21, 40 and 41. The line is on the live path too (call 453845:
+0.12/−0.11 at 14/13).

**Cause: the Agere's b2 past unity, taken literally.** Its CP asks for Sr 1,
ld 1, a1 = +1, a2 = −1, b1 = 63/64 and b2 = 0xbf = −65/64. The new
`data mapper` log line prints the four values. §5.4.5.6 bounds all four at
|·| ≤ 1. Since 7ae2f08c we accept the frame (correctly: the CP is otherwise
clean) and use b2 as sent. An independent Python §5.4.5 shaper, given our
tap's magnitudes, random data and these coefficients, makes the same
±0.12-to-lag-41 line (ld 0 or 1). With b2 = −1 or −63/64 it makes none (|·| ≤
0.03). Our C shaper matches the spec; the coefficient produces the line.

**Clamp, `ME_V90_SHAPING_CLAMP=1`.** This holds b1 and b2 to ±1 inside the
sign-selection metric only. The metric picks among sign-inversion rules that
the analogue modem decodes through the Figure 2 trellis without knowing the
metric, so nothing in the peer's data path changes. Offline A/B, 96 runs
alternated, Agere V.90, `ME_V90_SD_JA_PHASE=42`, STREAM=10:

| arm | runs | Agere "Remote request" retrains in data | data exact | V.90 CONNECT |
|---|---|---|---|---|
| literal b2 (default) | 48 | 7 | 47 | 42 |
| clamped | 48 | 0 | 47 | 46 |

With the clamp the line is gone: ≤0.07 at lags 13, 14, 40 and 41, against
0.13-0.14. The one data failure in each arm is the same corruption flake
(r39 clamped at 46666, r56 literal after a fall to V.34).

**Live A/B (2026-11-30, 01:27-01:55, 67af0d02 on v90ras).** Agere through
SIP, `ME_V90_SD_JA_PHASE=36` in both arms, the clamp set by a `/run` drop-in, 8
rounds alternated, 2 calls per arm per round, PPP with 10 echoes and 10 pings:

| arm | calls | Agere retrain in data | PPP all 10/10 | CONNECT |
|---|---|---|---|---|
| literal b2 | 16 | 1 (call 4, 14.1 s in, pings 8/10) | 15 | 50666 x16 |
| clamped | 16 | 0 | 16 | 50666 x15, 52000 x1 |

Live and offline together: 8 of 64 calls with literal b2 against 0 of 64
clamped, and the clamp costs no rate. **It is the default since 2026-11-30**
(after the peer sweeps below); `ME_V90_SHAPING_CLAMP=0` restores literal b2.

**Scope of the clamp.** It changes the metric only when the CP sends |b1| or
|b2| above 1 (`v90_evaluate_shaper_rule`, `v90.c`), which 5.4.5.6 does not
permit. A CP inside that range is shaped exactly as before. Every data-mapper
line logged since 67af0d02 is the Agere's (a1=64 a2=-64 b1=63 b2=-65 /64: 84
on v90ras, 219 on CT 128). **The Broadcom sends the same b2 = -65/64, and the clamp fixes its first-attempt
retrains too.** In a peer sweep (2026-11-30, 02:26-03:11, v90ras, 2 calls per
arm), the CPs logged were: Broadcom a1=64 a2=-64 b1=63 b2=-65; ESS a1=64; HSF
a1=63; PCtel a1=64 (each with a2=b1=b2=0); Intel a1=63 b1=-26/64. Only the
Agere and the Broadcom are out of range, so for the others the clamp changes
nothing. In that sweep HSF, PCtel and Intel matched in both arms. ESS
connected at 52000 with the clamp and steer, against 50666 with neither (one
LCP echo lost). SmartLink is not in the sweep. `half_smartlink` is a 9600 Hz
codec modem with its own pty, driven only by `interop_call`'s netsim
(`NET=9600:8000`), and `half_sip_call.py` never got a dial out of it.

Broadcom alone, 3 arms, 4 rounds with the order rotated, 2 calls per arm per
round (03:12-03:35):

| arm | V.90 | V.34 fallback | peer retrains | time to CONNECT |
|---|---|---|---|---|
| defaults | 4/8 (46666) | 4/8 (31200) | 10 in 8 calls | 23-39 s; one call pings 6/10 |
| `ME_V90_SHAPING_CLAMP=1` | 8/8, first attempt (46666 x6, 52000 x2) | 0 | 0 | 23.0-23.3 s |
| clamp + `ME_V90_SD_JA_PHASE=38` | 0/8 | 8/8 (31200) | 2 per call | 35 s |

With the clamp, the Broadcom's habit of retraining on the first attempt goes
away. Until now, f07cb576's Sd wait was the only thing that rescued its second
attempt. The Sd steer at target 38 is the Agere's timing: it puts every
Broadcom attempt at the same failing phase, which removes the retry diversity,
so V.90 is declined after 2 retrains. **The steer must not be a global default
at 38**. The clamp has no such cost on any peer measured.

**Agere, clamp alone without the Sd steer (2026-11-30, 03:38-03:54).** This is
what the default would be. 4 rounds, arms alternated, 2 calls per arm per
round, PPP 10 echoes and 10 pings:

| arm | V.90 | other | first-attempt retrain (tx_phase 6) | second attempt retrained again (tx_phase 15) |
|---|---|---|---|---|
| defaults | 1/8 (50666, 35 dB) | V.34 31200 x1; NO CARRIER x6 | 7/8 | 5 of 7, then V.34 fallback |
| `ME_V90_SHAPING_CLAMP=1` | 8/8 (50666 x5 at 35 dB, 53333 x3) | - | 3/8 | 0 of 3 |

All 8 clamped calls passed PPP 10/10. Without the steer, the Agere's
first-attempt TRN1d verdict still depends on the Sd phase. What the clamp
removes is the second attempt's later retrain at tx_phase 15, which reaches
V.90's decline and the V.34 fallback. The 7/8 against 3/8 first-attempt
difference is not significant at this sample size.

**Our V.34 fallback against the Agere ended NO CARRIER (FIXED, 42901c91)** on 6 of 7
fallbacks here (the Agere hangs up), so the "Agere V.90 first-attempt" figures
above understate the old default's cost: without the clamp, a miss usually
lost the call. It was OURS (42901c91). After a decline (9.2.1.1.8) we are the
plain V.34 call modem, silent until the answerer's J (11.3.1.1.1-.3), and we
must pick the T/2 symbol instant on its S before training on its PP. The
64-symbol pre-PP eye window that does that was gated on `!rx.v90_mode`, which
a fallback keeps set, so the fallback used 256-symbol windows. With the
Agere's PP at baud 464-486, whether a window closed on S first depended on
where the boundary fell. Replays of two live fallbacks: the good one flipped
twice on S (PP mean residual 0.118, DATA). The failed one flipped not at all
(it came from a second attempt that had reached the V90_CP stage, eye_flips
already 2), trained PP at the eye crossing (0.304), and never decoded the J.
With the fix the failed one flips on S, PP residual 0.168, and receives the J;
the good one is unchanged. Deployed, but not yet verified live on a
fallback.

All 25 taps of that window replayed (`--sync --echo-ref`, v90ras env,
`ME_V90_SHAPING_CLAMP=0`) on 33e2069e and on 42901c91 contain exactly 7
fallbacks, as live. 33e2069e reproduces the live result: the far-end J is
received on 1 of 7 (PP residual 0.118); the other 6 sit at 0.304 with no J. On
42901c91 the J is received on 7 of 7 (0.118 on the good one, 0.168 on the
six). Each replay stops being evidence at our first changed transmission,
so this shows we now answer the Agere's Phase 3. It does not show the call
reaches data. Giving the fallback a fresh flip budget as well (eye_flips = 0
at entry) leaves the six at 0.170, so the budget is not what holds them above
0.118. Offline (`interop_call ./half_agdbg`, netsim loop 0.45) the Agere did
not fall back once in 40 calls, even with `ME_V90_SD_JA_PHASE=10`, so that
harness cannot test this path. Both builds connected V.90 on all 40 with
identical data. With `NET_FLOOR=150` it does fall back: two retrains at
tx_phase 6, a Table 11 INFO1a, and then on 42901c91 a flip on S in a 64-symbol
window, PP residual 0.091, the J, Phase 4, LAPM, CONNECT 21600 and exact
data both ways. 33e2069e did the same on 3 of 3 with identical data. Those
retrains come before the V90_CP stage, though, so this is the case that
already worked. The failing route (an attempt that reached V90_CP) can be
reached offline with a 1 s burst, `NET_NOISE=28:3000:0:29`, but there it
does not fail on either build. In 14 serial pairs, 33e2069e fell back after a
tx_phase 15 retrain 3 times (one as 6 then 15, the live pattern) and
42901c91 4 times, and every one connected V.34 31200 with exact data. So the
netsim path cannot reproduce the bug: whether a 256-symbol window closes on S
before PP is timing luck, and offline it lands well. The replays of the live
taps are the only evidence that separates the two builds.

**Live on 42901c91 (2026-11-30, 08:32-08:37, user-approved `/run` drop-in
`ME_V90_SD_JA_PHASE=10`, clamp on, drop-in removed afterwards).** 6 Agere
calls through SIP: 3 recovered to V.90 53333 after one tx_phase 6 retrain,
and 3 fell back to V.34 after two tx_phase 6 retrains. All 3 fallbacks
connected 31200 with V.42bis and PPP 10/10 echoes and pings. That is the
route of fb1, the one fallback that also worked on the old build. The six that
ended NO CARRIER had retrained at tx_phase 6 and then 15, and a bad Sd phase
does not produce that.

**The failing route, live on 42901c91 (08:41-08:49, `/run` drop-in
`ME_V90_SHAPING_CLAMP=0`, removed afterwards).** 8 Agere calls. All 8 retrained
at tx_phase 6 and then at tx_phase 15 inside V90_CP, fell back to V.34, and
connected 31200 with V.42bis and PPP 10/10 echoes and pings. The same
conditions on 33e2069e's predecessors gave NO CARRIER on 6 of 7 such fallbacks.
The fallback NO CARRIER is fixed.

**Live peer matrix on 42901c91 defaults (2026-11-30, 09:01-10:05, no
drop-in).** 5 calls per row except where noted, PPP 10 echoes and 10 pings.
The offline `tools/dmodem_matrix.sh` run on the same build was 28/28 with
exact data.

| row | PPP pass | result |
|---|---|---|
| Agere `AT+MS=V90` | 5/5 | 50666 x2 first attempt, 53333 x2 after one tx_phase 6 retrain, V.34 31200 x1 after two |
| Agere `AT+MS=V92;AT+PQC=0` | 5/5 | **V.34 31200 on all 5**, each after two tx_phase 6 retrains |
| Broadcom V.90 / V.92 | 5/5, 5/5 | 46666-52000 / 52000, first attempt |
| ESS V.90 / V.92 | 3/5, 4/5 | 50666-52000; each failure is one lost echo or ping (known) |
| HSF V.90 / V.92, PCtel V.90 | 5/5 each | 115200 DTE |
| Intel V.90 / V.92 | 5/5 each | 52000 |
| SM56 V.90 | 5/5 | 52000; 4 of 5 after one retrain at tx_phase 22 |
| Courier V.32bis | 4/5 | 14400/ARQ; one call lost PPP (pings 1/10, call ended), not investigated |
| Courier V.22bis | 3/3 | 2400/ARQ (the first 2 rows were a script quoting error) |

**Why the Agere's V.92 row fell back: we missed its 9.2.2.1.6 reversal in
the retrain (FIXED, 3950503d).** The first attempt fails the Agere's TRN1d
verdict (its SNR 16.6 dB), as before. In a passing call the second attempt
recovers; in a failing one our SECOND_B ran to 9.2.1.2.4's deadline
(605 bauds, 1006.6 ms) instead of reversing 40 ms after the Agere's Tone A
reversal. The Agere's burst is the same on every call: 50 ms of Tone A, the
reversal, then 10 ms more (9.2.2.1.6 to the millisecond). We caught it on the
passing taps and missed it on the failing ones. Our L1/L2 then went out
~0.76 s late, the Agere's INFO1a followed late, and the Sd/Ja phase moved
into the range where its TRN1d verdict fails again, which leads to the
9.2.1.1.8 decline. The miss was OURS. The digital branch of the
retrain-response silence (§9.5.1.2) never set `rx.info0_received`, which the
analogue branch does ("§9.5 omits INFO0"). So `tone_a_carrier_present()`
kept its pre-INFO0a 2400 Hz bin gate, which exists to reject V.8 JM, for the
whole retrain. That gate is measured over 40 ms blocks, and the block
straddling the Agere's L2 -> Tone A edge reads 0.01-0.30 of the block. It
blanked the first 17-38 ms of the 50 ms tone. The detector needs more than
20 zero bits before a reversal counts. On the failing tap it had counted 20;
on a passing tap only 7 (live, the block phase happened to fall the other
way). After the fix, replays of all 13 live Agere taps complete every
retrain SECOND_B on the reversal at 133-145 bauds, as first attempts do.
make test-fast 797/797. Deployed to v90ras at 10:36 (md5 `602579cf`,
previous kept as `sip_v90_modem.pre-3950503d`).
**Live on 3950503d (10:37-10:48, defaults, no drop-in).** Agere V.92 row:
**V.90 on 6 of 8** (50666 x3, 53333 x3, each after one tx_phase 6 retrain), against 0 of 5
on 42901c91. The V.90 row: 3 of 4 V.90 (50666 x2 first attempt, 53333 x1).
All 12 calls passed PPP 10/10. The 3 calls that still fell back (2 on the V.92
row, 1 on V.90) connected V.34 31200. On their TX taps, L1 follows the
Agere's reversal within ~280 ms of the start of Tone B in every retrain, and
replays show SECOND_B completing on the reversal at 145 bauds in all three.
So those calls are the Agere's TRN1d verdict failing on both attempts (the
Sd/Ja phase dependence described above, `ME_V90_SD_JA_PHASE`),
not this miss.

**Live peer matrix on 3950503d defaults (2026-11-30, 10:54-11:33, 3 calls per
row, no drop-in).** PPP passed on 40 of 42 calls, and no call fell back to V.34.
- Agere V.90 and V.92 rows: 3/3 each, all V.90 at 50666-53333; 3 of the 6 needed one tx_phase 6 retrain.
- Broadcom, HSF, PCtel, Intel: 27/27, first attempt.
- SM56: 3/3 at 52000, each after one tx_phase 22 retrain.
- ESS: 2/6 clean. The other four connected at 50666-52000 and each lost one echo or ping (known, not investigated).
- Courier V.22bis: 3/3.
- Courier V.32bis: 2/3. The third connected 14400/ARQ but PPP died (echoes 4/10, pings 0/10). It is the same loss as on 42901c91 and is not investigated.

**Adaptive Sd phase on retries loses live (8abe0c6a, now opt-in).** After a
TRN1d-verdict retrain, `ME_V90_SD_ADAPT=1` steers the next attempt's Sd to the
Ja phase farthest from the one that failed. Live A/B on the Agere
`AT+MS=V92;AT+PQC=0` row, 11:35-11:52, 8 calls per arm, arms alternated, PPP
10/10 on all 16:
- steered: V.90 on 6 of 8 (52000 x4, 46666 x2), V.34 31200 x2;
- natural retry: V.90 on 7 of 8 (53333 x3, 50666 x4), V.34 31200 x1.

The steer is deterministic: first-attempt phases 19, 7 and 3 went to 43, 31 and
27, and 27 failed both times. The natural retry lands on phases that give the
Agere a higher rate. So the measured phase (with its per-call RTDEd offset)
does not place the Agere's good window well enough to steer by. The default is
0 again; =2 logs the phases without steering.

**First-attempt Sd steer `ME_V90_SD_JA_PHASE=36` cannot be a default (live A/B,
2026-11-30 11:58-12:40, 2fc7b0ae, arms alternated per call).** A fixed target
phase helps the Agere and breaks two other peers:

| row | steer 36 | unset |
|---|---|---|
| Agere V.92 (`+PQC=0`) | 6/6 V.90 first attempt, 49333-52000, 23 s | 6/6 V.90 after one tx_phase 6 retrain, 50666-53333, 32 s |
| Agere V.90 | 4/4 first attempt, 50666-52000 | 4/4, 50666-53333; 2 after one retrain |
| Broadcom V.90 | **2/2 fell back to V.34 31200** (two tx_phase 6 retrains) | 2/2 V.90 first attempt, 46666-52000 |
| Intel V.90 | **retrains at tx_phase 15 (CP)**: 1 call lost PPP, 1 took 71 s | 2/2 first attempt, 52000 |
| SM56 V.90 | 2/2 at 54666, no retrain | 54666 x1, 52000 x1 after the tx_phase 22 retrain |
| ESS, PCtel V.90 | no change | no change |

The PPP failures: one call on the Intel steer arm, and one lost echo on the ESS
steer arm (the known ESS loss). The Agere's TRN1d window and the
Broadcom/Intel preferences are different Sd/Ja phases, so no single fixed
phase works for every peer. The Agere only costs one retrain and ~9 s at the
same or a higher rate. The knob stays an experiment, off.

**The Agere's Sd/Ja window is the peer's, not ours (control run, 2026-12-02).**
D-Modem's own digital modem (`half_open8`) sends Sd, S̄d and TRN1d
byte-identical to ours (above). Against it, the Agere shows the same window.
- **Setup.** On CT 128 (`/root/ago8d.sh`), `half_agdbg` called `half_open8` with
  `NET=8000:8000:ulaw`, no loop, and `NET_DELAY` = n/8 ms for n = 0..23.
  That is one sample per step each way, so the round trip ran 0-46 samples in
  steps of 2.
- **No delay.** 16 runs at zero delay are identical: first TRN1d SNR 29 dB,
  V.90 46666 on the first attempt. Against open8 the Agere's Ja start does not
  wander. Against us it does, which is why our offline runs scatter.
- **The sweep.** The first SNR rises by about 1 dB per sample of round trip,
  29 dB at 0 to 43 dB at 16. It falls to 1 dB at 18-20 and 26-38 (15-20 dB at
  36-38). It sits at 24-27 dB from 40 to 46, and 48 dB at 22-24. This is the
  sawtooth measured against our steer, period 48.

| digital modem, same 24 round trips | first-attempt V.90 | final V.90 | final V.34 |
|---|---|---|---|
| `half_open8` (D-Modem) | 15 | 15 (41333-53333) | 9 (33600) |
| `half_v90modem` (0107f41a, defaults) | 18 | 21 (46666-54666) | 3 (31200) |

So any digital modem whose Sd reaches the Agere at an arbitrary phase of its
Ja loses about 40% of first attempts. That includes D-Modem's reference
implementation. The grid is the Agere library's own: `half_agere.cpp` only
walks the AC'97 buffer descriptors that the library programs. Only Sd's timing
can avoid the window, and the live A/B above shows that timing is
peer-specific. There is no peer-safe fix in our signal to find. The natural
retry (the 0 ms slot, f07cb576) already recovers it better than open8 does.
This is closed as a property of the peer.

One run of ours (round trip 0) passed TRN1d at 35 dB, but the Agere retrained
during our Phase 4 (tx_phase 15). Its retry then retrained in Jd, and the call
ended in V.34 31200 at 44.7 s. That is not the Sd/Ja window. It looks like the
Intel's tx_phase 15 retrain on the steer arm, seen once here.

**The tx_phase 15 retrain: we swapped the CP-stage equalizer under CP' (FIXED, 2026-12-02).**
In Phase 4 the analogue modem sends CP, then CP' and E, then B1
(§9.4.2.3-.5). We answer CP' with Ed and B1d (§9.4.1.4). The Agere's
`40009424` exception is its timeout 4.9 s after our MP', with no Ed or B1d
received: we had caught neither its CP' nor its E. The cause was
`v34_v90_prepare_upstream_data()`. It runs when the data-mode CP is accepted
and restored the saved Phase-3 equalizer then (96901b68, written for the T/2
E-to-B1 handoff). That cut the CP-stage demodulator at the CP's last bit,
while CP' and E were still to come on the same taps. The restore now waits
for `begin_rx_data()`, the E-to-B1 boundary (`v90_eq_restore_pending`).

- **Live v90ras journal, before the fix.** Of the first Phase 4s after an
  accepted data-mode CP, 371 caught CP' on the streaming decoder, 95 caught
  only E, 56 were rescued by the batch CP worker, and 4 retrained at our
  tx_phase 15.
- **Knob A/B, Agere, 48 calls per arm.** Today's code: CP' 26, E-only 16,
  tx_phase 15 retrain 2. Keeping the equalizer: CP' 42, nothing else.
  Keeping carrier/shaper/timing state but not the equalizer: CP' 32, E 5,
  retrain 3. So the equalizer swap is the defect.
- **Final A/B, Agere, 96 calls per arm, round trips 0-46 samples (`/root/agfx3.sh`).**

| arm | CP' (streaming) | E only | batch | tx_phase 15 retrain | V.90 | data both ways |
|---|---|---|---|---|---|---|
| baseline (`v91live`) | 61 | 21 | 1 | 1 | 82 | 94 |
| deferred restore (`agfix3`) | 84 | 0 | 0 | 0 | 84 | 96 |

The 12 calls in each arm without CP' are the Sd/Ja window's V.34 fallbacks
(above). The baseline's two failures are one Sd/Ja run (47.6 s to CONNECT)
and one harness start. The upstream rate is unchanged (28800).

More CP' and E decodes exposed one more case. On
`cx93001-connect-without-b1-20261023` we now decode CP' and E, and the E
route places a 4-point B1 at 0% fit. That B1 is white: "carrier lost: 0.661"
3200 symbols later, then CONNECT deferred and no retrain for the rest of the
call. Validating the E route's placement out of sample does not separate it.
The CX93001 reads 0.597, but the MT9234 gradient and B1-offset replays read
0.702 and decode cleanly once committed (a carried-scrambler B1 gives no
carrier rate to remove). So the fix is in the engine instead. §9.4.1's B1
deadline now stays armed until CONNECT, and an acquisition whose upstream is
declared lost before then is not B1 (§9.4.1.6). That capture retrains at
20000 ms again.

**ESS lost echoes/pings: our 2 s renegotiation TRN2d against the ESS's rate hunting (FIXED, 7f093948).**
The ESS (es56hpi.sys) opens a §9.6 rate renegotiation every 4-8 s of data as
it hunts its downstream rate (drn 19 -> 18 -> 19 -> 20 -> 19 live; down to 15
offline on an ideal line). It does the same against D-Modem's own digital
modem (`half_open8`: Ru, "renegotiated 52000/41333", then back), so the
hunting is the ESS's. What was ours was the price. We always sent the full
16000T renegotiation TRN2d, tuned for SmartLink's ~2.76 s study, so each
renegotiation held the link out of data for ~3 s from S to E. D-Modem's took
~0.6 s. Two of those back to back stalled one PPP reply past the harness's 8 s
window: V42_FRAME_LOG=2 (which now logs sent I-frames, a5e33804) showed our
I-frame and T401 polls sitting in the renegotiation. Live, the lost echo or
ping fell exactly on the calls that renegotiated: 4 of 4 failures, 0 of 2
passes. The ESS's CP arrives ~0.4 s into TRN2d. §9.6.1.1.1 and §9.6.1.2.2
make renegotiation TRN2d optional ("no more than 2000 ms"), and §9.6.1.2.3
answers CP with MP'. So TRN2d now ends at the next data frame boundary after
an accepted CP, with a floor of 2040T. A peer with a long study sends no CP
until it is done and still gets the full length.
`ME_V90_RENEG_TRN2D_ON_CP=0` restores the fixed length.

Results:
- Offline D-Modem matrix: 27/27 exact.
- Live (13:17-13:32, deployed 13:15): ESS PPP **11 of 12** (V.90 7/8, V.92 4/4), against about 2 of 6 before.
- All 34 renegotiations ended TRN2d early: 33 at 3270-3912T, one at 14154T. Each took ~1 s from S to E. No retrains.
- Agere, Broadcom and HSF V.90: 6/6.

One ESS call still lost a ping across three back-to-back renegotiations.

**ESS rate changes, measured over 75 s calls (2026-12-25).** All against the
emulated `half_ess` caller on G.711 u-law, V.90, live build 7bdf58c2. The ESS
follows a fixed routine: 4.9 s after each renegotiation it steps the downstream
up one rate, and after 52000 or 53333 it drops to 46666 and climbs again.

- With the harness's normal codec noise (`ESS_NOISE=5`), two calls made the same
  13 renegotiations at the same times: 52000, 50666, 52000, 46666, 48000, 49333,
  50666, 52000, 46666 ... No underruns or dropped packets in the caller's bridge.
- More noise does not make it worse: 7 changes at noise 0, 7 at 10, 1 at 15 (one
  call each). Some normal-noise calls also settle (one had about 3 changes).
- A Jd ceiling (Table 13 rate mask, `ME_V90_MAX_DOWNSTREAM_RATE=49333`) stopped
  it: 0 renegotiations in 79, 91 and 92 s of data. At 50666: one call with 0,
  one with 2, and one that lost the carrier 7 s into data (not explained).
- Bulk transfer to the caller, ~75 s of incompressible data as base64: 551 and
  552 KB with the 49333 ceiling; 256, 241 and 242 KB without, 475 KB on the call
  that settled.

Each change costs far more than its 1.4 s from S to E, for two reasons of ours:

1. The I-frames in flight and the acknowledgements coming back are lost, the
   window (k=15) fills, and with no new frame there is no N(S) gap to draw a
   REJ. LAPM sat until T401 (1.08 s). `ds_line_restored()` now sends the 8.4.8
   enquiry as soon as a renegotiation or retrain completes
   (`v42_line_restored()`, `ME_V42_RESTORE_POLL=0` reverts), and the V.90 and
   V.92 renegotiation paths now call it. `v42_link_test`: data back after 27 ms
   instead of 578. Live, one Broadcom pair saved about 1 s; Intel recovers by REJ
   anyway (0 retransmissions instead of 10-11, same throughput).
2. That alone gave the ESS nothing (250 and 248 KB), because its answer waited for
   our upstream receiver. After a renegotiation the ESS carries its scrambler on
   into B1, so 10.1.3.1's reset templates cannot fit, yet each early 125 ms window
   worked through all six, 60 ms apart; the carried-scrambler search ran only in
   the window 500 ms past E, and B1 was taken 1490 ms after E. Once a call's last
   B1 was a carried one (`v90_t3_peer_carries_b1`), the early windows now try that
   search first, and commit only a 95 % fit that passes the usual out-of-sample
   check: 409 ms. The first renegotiation, which teaches it, still takes the old time.
   `ME_V90_T3_NO_EARLY_CARRIED=1` reverts.

Both fixes, live bulk transfer as above, same build otherwise, accounts swapped: 377
and 345 KB, against 249 and 260 KB with fix 1 alone; T401 expiries 0 and 0 against
13 and 13; no bad FCS, retrain or late packet. Two calls of 60 lines each way were
exact. Output is identical on 674 other recordings on the Mac and 37 on CT 117, none
known to reach the new path; `reference-data/ess-v90-reneg` covers it. The rest of
the gap to 551 KB is the ESS's own renegotiations, ~1.4 s each.

The ESS's Ja descriptor is N=197 LSP=72 LTP=72, read before Jd is sent, so a
ceiling for this modem alone is possible. Not done: 49333 is what suits this
emulated line, and another line may want another rate.

**ESS upstream: the V0 tracker dropped the trellis constraint on noise (2026-11-30).**
ESS V.90 upstream runs 28800 at a measured 33 dB (decision error 0.21). At the
correct V0 epoch, 7-36 of every 448 4D pairs fail the §9.6.3 parity check
(each hard symbol error spoils three or four syndromes). The tracker's "phase
lost" rule (more than 22 misses) is meant for a slip, which fails about half,
so it switched the U0 constraint off. That made the Viterbi a hard slicer
until the same epoch won again ("advance 0", 0.1-0.3 s later). Live,
13:15-13:35, that happened 317 times. The held epoch now loses the constraint
only when another epoch beats it, or when more than a quarter of the pairs
fail (`ME_V90_V0_KEEP_BEST=0` restores the old rule). Replaying a live ESS
call (line0-506419), V0 losses go 4 -> 0 and HDLC frames 156 good / 1 bad ->
158 / 0. The Diva A-law-image control's broken arm reads 8 bad shells
instead of 37 for the same reason.
Deployed 14:32: live matrix 14/14 PASS, with "V0 phase lost" at 0 against 317 before.

**SM56 retrain at tx_phase 22 (open, 2026-11-30).** Offline (`half_sm56`
against `half_v90modem`, `NET_LOOP=0.45 NET=8000:8000:ulaw`) the SM56 retrains
about 82 ms into data on about half our calls, and live on 4 of 5. Every retry
holds at 52000. The predictor is exact over 24 offline calls. When its CPt asks
drn 8 (TRN2d D=16, K=11), there is no retrain. When it asks drn 6 or 7, it
retrains when data starts at drn 18. Against D-Modem's own digital modem
(`half_open8`) the SM56 sends the identical CPt drn 8 at symbol 15080 on 10 of
10 calls, so the SM56 is deterministic for a given input. Our runs vary because
our timing varies from call to call. Our transmitted codewords from Sd through
DIL are byte-identical between drn 8 and drn 6 calls. Only their offset against
the SM56's stream differs, and a Jd that is 72 codewords longer on some calls
(that does not predict drn either). The SM56 decides before DIL ends: its CPt
follows D-Modem's DIL end within 4 ms. So the variable is the alignment of our
Phase 3 against the SM56's own stream, not our content. Ruled out as causes:
- `ME_V90_SD_JA_PHASE` 0-40;
- a TRN1d of 8000;
- an Sd delay of 0;
- ending DIL at the segment after the analogue's S (§9.3.1.6);
- TRN1d dither;
- TRN1d scrambler and initial state (same as D-Modem's).

D-Modem's `S after 99 Jd` counts whole Jd repetitions, not symbols. Its
`interop_test.cpp` notes the same kind of alignment-dependent rate choice for
the Agere through `NET_LOOP` ("at some alignments it takes 33333 for 53333").
Cost live: the call connects in 37 s instead of about 23 s, at the same rate.
Not fixed.

**Agere and Broadcom calling us in plain V.34 never connected: our JM (fixed, 2026-11-30).**
The matrix had no row for a vendor modem calling us in V.34. Added six, and two
failed every time. The Agere's CM under `AT+MS=V34` offers V.34 and no PCM
category (`c1451390`). Our JM answered `c1451310478d`: a digital-PCM
availability octet (`47`) and a PSTN-access octet (`8d`). The Agere's status log
then reads "V8 finished, modulation v.90", and it waited for V.90 Phase 2 while
we ran V.34, so we sat in INFO0 until the call dropped. V.8 7.4: "The PCM Modem
availability category shall be present only if it is present in the received
CM". The answerer now sends it only then (`v8_access_test` covers both cases).
Agere and Broadcom V.34 calls connect, data-exact.

**Intel: no V.42, and a one-step renegotiation, because of our ODP detector (fixed, 2026-11-30).**
Against us the Intel 537EP renegotiated once 5-6 s into data, from drn 20 to
drn 19 (53333 -> 52000), and took 41 s to CONNECT. Against D-Modem's
`half_open8` it held 53333. Power was ruled out first (`ME_V90_MAX_TX_DBM0_CODE`
11, 17 and 23 all renegotiated). The real difference was error control.
Against us the Intel never got LAPM: we logged "no error-control peer" and its
ODPs and MNP LRs reached our DTE as text. open8 found V.42 at once.
The upstream bit dump shows why. The Intel sends DC1-even and DC1-odd back to
back, with no idle ones between them, then 590-622 ones, every ~20 ms. Our
SpanDSP detector demanded 8 to 16 ones after each character, which is how
V.42 7.2.1.2 says to *send* the ODP. V.42 7.2.1.3's answerer test is only
"correct receipt of at least four DC1s of alternating parity", and 7.2.1.2's
originator test for ADP is likewise "the characters from at least two adjacent
ADPs". The detector now ignores the spacing in both directions
(`v42_link_test` has the Intel's pattern as a case).
Result: `intel_v90` and `intel_v92` connect LAPM + V.42bis at 53333 in 22 s,
with no renegotiation. The offline matrix is 27/27, with "no error-control
peer" on 0 rows.

**3429 re-run on f07cb576 (2026-11-29, 20:34-20:51).** `ME_V90_UPSTREAM_3429=1`
against `=0` through a runtime drop-in, 4 rounds alternated, `AT+MS=V90`.
Per call: first attempt, then retrains, then the final result.

| peer | arm | first attempt | after it | final, CONNECT |
|---|---|---|---|---|
| Broadcom | 3429=1 | 3429, retrain in our MP | V.90 declined | V.34 31200, 31.2 s |
| Broadcom | 3429=1 | 3429, retrain in our MP | V.90 declined | V.34 31200, 42.4 s |
| Broadcom | 3429=1 | 3429, retrain in our MP | 3200, retrain in our MP, declined | V.34 31200, 46.0 s |
| Broadcom | 3429=1 | 3429, retrain in our Jd | 3200 holds | V.90 46666 (28800 up), 32.8 s |
| Broadcom | 3429=0 | 3200 holds (x4) | - | V.90 46666 (28800 up), 23.0-23.3 s |
| Agere | 3429=1 | 3429 holds | - | V.90 50666 (33600 up), 22.6 s |
| Agere | 3429=1 | 3429, retrain in our Jd | 3200 holds | V.90 50666, 32.4 s |
| Agere | 3429=1 | 3429, retrain in our MP | 3200 data at 36000, retrains in data, ends V.34 | CONNECT 36000, 41.6 s, PPP pings 7/10 |
| Agere | 3429=1 | 3429, retrain in our Jd | 3200 holds; later data retrain and renegotiation to 52000/26400 | V.90 50666, 32.1 s |
| Agere | 3429=0 | 3200, retrain in our Jd (x4) | 3200 with Sd at once holds (x4); one call retrains later in data | V.90 50666, 32.1-32.4 s (one call PPP pings 8/10) |

**3429 does not win on either peer.** Broadcom: V.90 1/4 with it against
4/4 without. Its 3429 attempts retrain in our MP, the same failure 3200 had
before f07cb576. Agere: V.90 at CONNECT 4/4 in both arms. 3429 reached 33600
up once on the first attempt, but one call fell to V.34 in data. The code
default stays off.

## Phase 2: the V.34 answer modem's L2 ends at Tone B (2026-11-30)

Live, the Broadcom sometimes came up at V.34 without error control. Two
patterns held, live and offline:
- Every failing call had a Phase 3 retrain.
- Every failing call had the Broadcom's MP asking a2c=26400 or lower.

On those calls the Broadcom resent its XID eight times and renegotiated
(§11.6): it could not decode our data.

The cause was in Phase 2. With flow logging, the Broadcom's INFO1c to us
projected 9600 bit/s at 3200 baud (7200-12000 at every baud) on a clean
digital path. It asked for 3 dB of power reduction and pre-emphasis 3, and
retrained in our Phase 3 TRN on 32/32 offline calls. Against D-Modem's own
answer modem (`half_open8`), on the same harness and path, it projects 28800
(33600 at 3429) and never retrains (6/6).

A line recording (`WAV=`) showed the difference. Our probe itself is clean:
- tones flat to ±0.2 dB;
- 56.6 dB tone to off-tone, against open8's 49.7;
- spec phases.

But we sent only 400 ms of L2 (`l2_cycles()` = 20). We then held Tone A
until Tone B (`post_l2_wait_tone_b_init()`), and the Broadcom raised Tone B
after about 530 ms of L2. So the tail of its L2 measurement was Tone A.
§11.2.1.2.6 sends Tone A "when Tone B is detected and the answer modem has
received the local echo of L2 for a period of time not to exceed 550 ms plus
a round trip delay": until then the signal is L2. open8 sends 540 ms of it.

Ruled out on the way, each by offline A/B:
- **Phase 2 level.** The engine sets -10 dBm0 against the -14 nominal of
  §10.1.2. At -14 the projection stays 9600 and outcomes get worse.
- **Pre-emphasis.** Our filters match Table 3. Forcing index 0 still
  retrains 7/8.
- **Reversal timing.** 43 ms after the Tone B reversal, against open8's 78.

Fix (`v34tx.c`, `v34_answer_l2_hold()`): for the plain V.34 answer modem, 400
ms of L2 is now the minimum, and L2 continues until Tone B or 550 ms plus a
round trip. The detector's flag is cleared at L1 (§11.2.1.2.5), so only a
fresh Tone B ends it. V.90, K56flex and half-duplex are unchanged.
`ME_V34_L2_UNTIL_TONE_B=0` restores the old behaviour.

Results on CT 128:
- **Broadcom, digital path:** projects 31200 at 3200 with pre-emphasis 7.
  Phase 3 retrains fall from 32/32 to 1/12, and 12/12 connect at a2c=31200
  with LAPM.
- **Matrix rows (`NET_LOOP=0.45`), A/B ×3:** Agere V.34 a2c 33600 ×3 against
  19200-26400. Broadcom never retrains, settling at a2c 26400. Without the
  hold it retrains every call (about 8 s) and reaches 31200 on the second
  training.
- **Full matrix:** 33/33. The HSF V.92 row failed once and passed 3/3 on
  re-run; it does not take this path.

## Intel V.92: our Ru2 phase pick, and CPd repeats after its SUVu' (2026-11-30)

`intel_v92_ulaw` connects V.90 at 52000/31200, 3 of 3, in 36.6 s. It used to
reach V.90 at 26.5 s, but only because of a bug of ours that ended its first
attempt early. With that bug fixed, the Intel fell back to plain V.34 31200
(28.6 s) in 3 of 3, until the Phase 4 fix below.

**Our Phase 3 receiver took the Intel's Ru2 two symbols late.** Ru is
{+,+,+,−,−,−} (8.5.5). A hypothesis one or two symbols off it is right on 4 of
every 6 symbols, so the soft run, which forgives up to 4 misses in a row, never
breaks it. Once every soft run is clamped to the time since MD, those
hypotheses tie with the true phase. The first winner by soft run was 2 symbols
late. The Ru2-to-uR edge was then seen 37 samples late, after the 24T uR had
ended, and Phase 3 re-hunted (`ur_mismatch`) until the Intel retrained. Now
the soft run only gates Ru2. Among the hypotheses that pass it, the exact run
decides, since a wrong phase can't hold one longer than 4 symbols.
`v92_p3_rx_line_test` passes. Against the Intel, TRN1u aligns at score 1.000
with 100% equalised agreement, and Ja decodes once it is complete.

**The Intel acknowledges our CPd and never sends a CPu.** It sends SUVu, takes
our CPd, then sends SUVu' (ack bit 33 set). No CP-family frame ever reaches
our frame sync (`V92_CP_RX_DEBUG`, plus a temporary log of the early rejects).
It does the same against D-Modem's `half_open8` (SUVu' at symbol 53533, then
Tone A about 8.7 s later). D-Modem then says "no PCM upstream offer from now
on", and the Intel's retrain picks V.90 (53333/31200, 44.5 s). That is the
"no CPu" in the tables above. 9.6.2.1.2 says the analogue modem sends a CPu on
our first SUVd, so this is the Intel's gap. Two things in our handling of it
were ours:

- **We repeated CPd after it was acknowledged.** 9.6.1.1.3 repeats CPd only
  while no CPu/SUVu carries the acknowledgement. Our repeat flag held until
  the exchange was acknowledged both ways, which can't happen without a CPu.
  So we sent CPd after CPd, four of them back to back at the end. The Intel
  retrained within about 130 ms and asked for plain V.34 (INFO1a U_INFO 13,
  codes 4/4), even with INFO1d bit 70 withdrawn. Now an SUVu' with no CPu
  clears the repeat and we go back to SUVd (9.6.1.1.2). The Intel then waits
  and retrains into V.90 (52000, 44.5 s, 3 of 3).
- **We waited for the Intel's own timeout.** A peer that has acknowledged our
  CPd with no CPu won't finish Phase 4. One second plus 5 round trips after
  the SUVu' (several 9.6.2.1.3 CPu repeat intervals), we retrain ourselves
  (9.6.1.2) with the PCM upstream offer withdrawn for the call, as D-Modem
  does. The same withdrawal applies if the peer's Tone A comes first. This
  brought it to 36.6 s. ESS's missed-CPd retrain (no SUVu', no ack) is not
  this case, and it keeps its PCM-upstream retry.

Full matrix with both changes: every row passes, and every V.92 row reaches
the same rates as before.

## ESS calling us at V.34: retrains around 31200 (2026-11-30, open)

The ESS (`half_ess`) calls us in plain V.34 with the v90ras environment
(`ME_V34_BAUD=3200`, `/root/bcoff.sh` with `PEER=ess` on CT 128). Every call
reaches LAPM, but about half need one or two retrains first.
- **At 3200:** the retrain falls after DATA. We decode the ESS (B1
  correlation 1.000), but it never receives our XID response. It repeats
  XID three times, then sends the 11.5 retrain tone. It often settles with
  a2c stepped down to 28800.
- **Against open8, same harness:** 4/4 at 33600 in 13.9 s with no retrain.
  The ESS picks **3429** against open8 (its codec moves to 10285.7 Hz),
  even when capped to 31200 with `AT+MS=V34,1,300,31200`. The follow-up
  below gets a 3200-baud reference by withholding 3429 in INFO0a.

Measured and ruled out:
- **Non-linear encoder (§9.7).** The ESS (and the Broadcom) set MP bit 21.
  With our warp switched off, 4/8 calls fail outright, against 8/8 LAPM with
  it on, so our encoder is right.
- **Our transmitted waveform.** A widely-linear least-squares fit of the
  recorded line to our own `V34_DATA_TX_DUMP` symbols reads 38-39 dB at
  3429. That is the G.711 μ-law limit.
- **Levels.** Our data RMS matches our Phase 4 TRN RMS: 3150 vs 3200 on the
  line (10.1.3). `ESS_DEBUG=1` shows the ESS receiving us at 8-10k, the
  same as open8.
- **Phase 3 TRN length.** We send 2048T, then J. At 4096T: 12 restarts in
  8 calls, against 9 at 2048T.
- **Phase 4 TRN length.** 4675T before MP, the same in passing and
  failing calls.

**At 3429** (`ME_V34_BAUD=3429`, the engine default without the v90ras pin),
12/12 calls reach 33600 both ways with LAPM and never retrain in data. About
half retrain inside Phase 4 instead, with 34 s to CONNECT. Our receiver
accepts the ESS's MP, then sees 216 more of its MP frames, none with the
acknowledge bit. So the ESS never decoded our MP, and then sent the 11.5
tone. The Broadcom at 3429 lands at c2a 26400, against 31200 at 3200. So
lifting the v90ras 3200 pin is not a clean win yet.

`ESS_DEBUG=2` prints no receiver status from the driver.

### ESS at 3200 baud: the XID response reaches the line (2026-12-03)

On CT 128, `half_ess` called the answerer built from `131f6ec8` over
`NET=8000:8000:ulaw` with the v90ras 3200-baud pin, `STREAM=10`, and
`NET_DELAY=0` through `11` ms. In each of two 12-call sweeps, 10 calls
retried training and all 12 eventually transferred exact data in both
directions. In the first sweep the ESS sent two to four XID commands on
the failed first attempts before its V.34 §11.5 retrain. On clean calls it
sent SABME within 105 ms of the first XID.

- **XID framing (V.42 §8.10.2).** In three retraining captures, the primary
  bit tap contains 12 copies of one 43-octet response, each with a valid
  16-bit FCS. It uses the same address, control, length, three option
  octets, and V.42bis parameters as the first response in the clean calls.
  Forcing four XID option octets still needed retrains in 3 of 6 calls.
  Disabling compression still needed them in 9 of 12. Negotiating V.44
  still needed retrains in 9 of 12, and all 12 failed the payload check
  after CONNECT. The V.44 payload failure is separate and uninvestigated.
- **Our transmit waveform (V.34 §§9.3–9.7, 10.1.3.1).** The independent
  `tools/v34_encoder_oracle.py` matched all 2080 raw symbols through the
  first XID in each of the three retraining captures. A waveform fit on the
  G.711 TX tap, trained on preceding idle symbols and scored around the
  first XID, read 36.1–37.2 dB across passing and retraining calls. In four
  further failing first attempts, 4698–4778 samples from B1 through XID
  matched the netsim downstream exactly after μ-law expansion and time
  alignment. This reaches the input to the ESS harness's codec model.
- **Same symbol rate against open8.** With `DSP_V34_INFO0=fb,a` on the
  `half_open8` answerer, the ESS connected in 14.1–14.4 s on four matched
  delays (0, 1, 3, 8). All four were 31200 both ways and exact. Against us
  on those same captured calls it took 23.9–24.5 s after one retrain each.
  open8 used the 1829 Hz upstream and requested a 64-state upstream
  trellis. Forcing our receiver to use the same carrier did not clear
  the retrains (4/6). Starting Phase 4 S at 0, 100 or 450 ms after J
  (V.34 §11.3.1.2.6) still retrained in 4/6, 3/6 and 4/6 calls,
  respectively. A scratch build that carried the TX scrambler from E
  through B1 retrained on 8/12 vs 10/12 with the §10.1.3.1 reset in its
  control arm.

**Caller-side workaround.** Setting the ESS to
`AT+MS=V34,1,300,28800` gave 11/12 first-attempt connections and 12/12
exact transfers in the paired sweep. The line used V.34 at 3200 baud,
28800 answer-to-call and 31200 call-to-answer. A caller cap of 31200
still retrained in 11/12 trials. Setting the 28800 cap on the answerer
produced NO CARRIER in all six trials.

```bash
CHECK=1 CAPTURE=1 tools/dmodem_matrix.sh /tmp/ess-v34-check \
  '^ess_v34_3200_28800_ulaw\|'
```

The regression checks the asymmetric rates and exact data. A second
sweep through that row gave 11/12 first-attempt connections and 12/12
exact transfers. The follow-up below fixes the 31200 downstream retrain.
These captures establish that we transmitted the XID response and that it
crossed netsim intact at the input to the ESS codec model. The captures
and control logs are under `/tmp/ess-v34-xid.TbJ1t9` on CT 128.

### ESS at 3200 baud: reference B1 and codec input (2026-12-03)

We compared the uncapped ESS at 31200 bit/s with a 3200-baud
`half_open8` answerer on the same 8000:8000 μ-law link. Four original
reference captures showed 5120T of TRN in each phase, a 64-state request
for the upstream, and type 1 MP with all six precoder coefficients zero.
Our answerer sent type 0 MP. In a 12-delay paired sweep, the ESS
retrained on 12/12 with type 0 and 10/12 with type 1. Only one call in
the type 1 arm connected at 31200 both ways on the first attempt. In a
separate six-delay sweep, extending Phase 3 TRN to 5120T retrained on
5/6, requesting 64-state upstream on 4/6, and holding Phase 4 TRN to at
least 5120T on 4/6. The control retrained on 3/6. The MP and training
controls were scratch builds (V.34 §§10.1.3.8–10.1.3.9 and 11.4).

`half_open8` carried its TX scrambler from E into B1. With the V.34
§10.1.3.1 reset added on an isolated build, it connected on the same
10/12 delays, all at 31200 in both directions with exact data. The two
failures in each arm timed out at MP. With the reset, its first 128 B1
symbols matched the phase of ours at all four measured delays.

An input tap immediately before the ESS harness's `es_sample()` recorded
the 9600 Hz codec input after the resampler. A waveform fit trained on idle
symbols and scored on the first XID measured 36.0–37.3 dB for our four
calls (three retrained), and 35.3–36.4 dB for the four reference calls
(all connected on the first attempt). The first responses had valid FCS
in both builds (V.42 §8.10.2). Ours was 43 octets offering V.42bis, sent
537–547 ms after the start of B1. The reference sent 59 octets offering
V.44, 270–320 ms after B1. Reducing our V.42 transmit hold from 500 ms to
250 or 0 ms yielded 8/12 and 10/12 retrains respectively, versus 7/12
with 500 ms in the same sweep.

With `AT+DS44=3,0,0,2048,2048,255,255,6144,6144` the answerer sent
the reference's 59-octet XID byte for byte, including its FCS. Each arm
still retrained on 9/12 delays. Both arms eventually delivered exact
payload in all 12 calls. In another control, with buffered V.14 at both
ends and payload delayed 2.5 s after CONNECT, the ESS received bad
downstream data on 4/4 of our calls at 31200. It received exact data on
all four calls from `half_open8` at 31200 and on all four from us with the
28800 downstream cap. This reproduces the downstream problem outside LAPM.
Changing just the 3200-baud transmit pulse shaper from 12% to 10% roll-off
or removing its Kaiser window each yielded 4/6 retrains, against 4/6 with
the standard shaper.

**Fix.** The data transmitter used one superframe of scrambled marks to
estimate the constellation power. At 3200 baud and 31200 bit/s with
expanded shaping, that measured a mean squared radius of 695.71. The
reference's nonlinear projection yielded 673.08 in the same units.
The data gain was 0.15689, versus 0.15945 for the reference when expressed
at our nominal training RMS. Setting just that gain in a six-delay pilot
gave 6/6 first-attempt connections at 31200 both ways, versus 1/6.
Setting both values also gave 6/6 first-attempt connections and 6/6 exact
buffered V.14 transfers. The independent symbol oracle matched 8000 raw
symbols per reference capture after removing the radial projection
in all four captures (V.34 §§9.3–9.7 and 10.1.3.1).

Native V.34 duplex with unprecoded nonlinear encoding now estimates mean
power across the negotiated shell-rank distribution and all Q points,
weighted by the high/low mapping-frame ratio (V.34 §§8.2, 9.4, 9.7 and 10.1.3).
It calculates 673.08 and a gain of 0.159443 at 3200/31200. In a
paired `NET_DELAY=0–11` ms sweep, it connected at 31200 both ways in
14.6–14.9 s on 12/12 first attempts and transferred exact data.
The control needed a retrain on 8/12 and reached 31200 both ways on 3/12
first attempts. The raw V.14 follow-up transferred exact data at 31200
both ways on 4/4 fixed calls and 1/4 controls.

The final build transferred exact data without a full retrain on 12/12
in a second sweep. Ten had both CONNECT rates at 31200. At delay 7 ms
the B1 check requested 28800 by §11.6 before CONNECT. At delay 9 ms our
Phase 4 receiver requested 28800 upstream in its first MP. The standard
28800-down control and the four HSF, Agere and Broadcom V.90 rows also
passed the matrix data checks on the final build.

The D-Modem regression checks 31200 downstream, exact payload in both
directions, and the absence of a Phase 2 restart. It gives the upstream
B1 measurement a 3 dB margin and defaults to a 3 ms line delay. All five
repeats at that delay passed. In a separate default-command A/B, the
fixed build passed and the original fell to 28800. Sweeping the strict
check across 0–11 ms gave 10/12 passes with the fix and 3/12 with the
control. The native B1 unit test also checks the calculated energy and
scale independently of the harness:

```bash
CHECK=1 CAPTURE=1 tools/dmodem_matrix.sh /tmp/ess-v34-check \
  '^ess_v34_3200_31200_ulaw\|'
```

The captures are in `/tmp/ess-3200-phases.DsJYei`,
`/tmp/ess-3200-mptype.AnrenF`, `/tmp/ess-open8-b1.fuSrj0` and
`/tmp/ess-3200-hold.tb9VGf` on CT 128. The waveform and payload controls
are in `/tmp/ess-3200-v14-control.rU2eNj`, `/tmp/ess-3200-pulse.pXw6Rt`,
`/tmp/ess-3200-xid-content.hWw4JQ`, `/tmp/ess-3200-nonlinear.0QpEY6`,
`/tmp/ess-3200-normalise.OBkdPl`, `/tmp/ess-3200-native-check.OrUoqt`
and `/tmp/ess-3200-regression-final.M2hyQk`.

### V.34 answerer tries another symbol rate on a startup retrain (2026-12-03)

`ME_V34_PREFERRED_BAUD=3200` starts the answerer at a 3200-baud ceiling
for its first INFO1a. If the primary channel retrains before CONNECT,
the answerer tries the highest untried profile allowed by the peer's
INFO0 and the local ceiling. With both modems permitting 3429, the order
starts 3200, 3429, 3000. INFO1a selects the actual rate in each direction
from the new probe and INFO1c (V.34 §§5.2, 11.2.1.2.9 and 11.5). With a
hard `ME_V34_BAUD=3200` ceiling, the retry goes to 3000 or below. The
per-call B1 ceiling and the DTE's minimum rates constrain retries.

On CT 128 we alternated the old pinned build and the adaptive build
across `NET_DELAY=0–11` ms, with the same 8000:8000 μ-law line and
v90ras V.34 settings:

| Peer | Pinned to 3200 | Started at 3200 and adapted |
|---|---|---|
| ESS | 12/12 exact. Six calls took two retrains, and CONNECT took 14.7–34.9 s. | 12/12 exact. Three stayed at 3200 and reached 31200 both ways. Eight finished at 3429 and 33600 both ways after one retrain. One tried 3429 and then 3000, finishing at 28800 down and 26400 up. CONNECT took 14.8–34.0 s. |
| Broadcom, delays 0–5 | 6/6 at 3200 and 31200 both ways, all first attempt. | 6/6 at the same baud and rates, all first attempt. |

With the new build and the hard 3200 ceiling, two of three ESS calls
needed a retrain. Both chose 3000 and all three transferred exact data.
The TX taps confirm the S spectra at 1920, 1959 and 2000 Hz in the ESS
call that used all three symbol rates. The hard-ceiling call showed S at
1920 and 2000 Hz on its two attempts.
The engine-pair regressions trigger a §11.5 retrain before CONNECT and
check the upward and hard-ceiling cases through payload transfer. The
checked-in v90ras service now starts at 3200 with the preference setting.
The measurements above are offline. The adaptive service has yet to run
on the live rig.

## Full matrix run, live rows included (2026-11-27, d91b4de3)

`LIVE=1 SIP_V90MODEM=<checkout>/sip_v90_modem tools/dmodem_matrix.sh` on CT
128 (wired), with half_v90modem and sip_v90_modem built from d91b4de3 and
D-Modem eceac3b. STREAM=10, one call per row. "Data" is the bytes each side
received intact. This is one call per row, so a pass is not a rate. The
cumulative per-peer history is in the next section.

**Result: 23 of 25 rows passed.** Both failures are HSF V.92, already known
(below). The four live rows passed on their first run through the matrix
script.

| Row | Caller's CONNECT | Data A / B | Notes |
|---|---|---|---|
| `sl_v92_ulaw` | 56000 | 6239/6239, 6613/6613 | B1u locked by decoding, CPd precoder |
| `sl_v92_alaw` | 56000 | 5872/5872, 6224/6224 | B1u locked by decoding, CPd precoder |
| `sl_v90_ulaw` | 56000 | 6973/6973, 7391/7391 | |
| `hsf_v92_ulaw` | none | none | **Fail** at 53 s: Phase 4, we wait for a valid CPt from the HSF. This is its own -6 dBm0 failure, and -12 dBm0 connects (see HSF below) |
| `hsf_v92_alaw` | none | none | **Fail**, the same way, at 53 s |
| `hsf_v90_ulaw` | 115200 (DTE) | 6239/6239, 6613/6613 | V.34 fallback after the HSF declines V.90 |
| `ess_v92_ulaw` | 50666 | 6973/6973, 7391/7391 | B1u locked by decoding |
| `ess_v92_alaw` | 49333 | 6606/6606, 7002/7002 | B1u locked by decoding |
| `ess_v90_ulaw` | 49333 | 6973/6973, 7391/7391 | |
| `agere_v92_ulaw` | 53333 V42bis | 6606/6606, 7002/7002 | V.90 Phase 4, no PCM upstream |
| `agere_v90_ulaw` | 53333 V42bis | 6239/6239, 6613/6613 | |
| `sm56_v90_ulaw` | 50666/LAPM/V42BIS | 6606/6606, 7002/7002 | |
| `pctel_v90_ulaw` | 115200 (DTE) | 6606/6606, 7002/7002 | |
| `broadcom_v92_ulaw` | 50666/LAPM/V42BIS | 6973/6973, 7391/7391 | B1u locked by decoding, CPd precoder |
| `broadcom_v90_ulaw` | 49333/LAPM/V42BIS | 6973/6973, 7391/7391 | |
| `intel_v92_ulaw` | 49333 | 6973/6973, 7391/7391 | no CPu, so V.90 |
| `intel_v90_ulaw` | 49333 | 6973/6973, 7391/7391 | |
| `courier_v32b_ulaw` | 14400/ARQ | 7340/7340, 7780/7780 | |
| `courier_v22b_ulaw` | 2400/ARQ | 7340/7340, 7780/7780 | |
| `we_courier_v32b_ulaw` | 14400 (ours) | 7340/7340, 7780/7780 | |
| `we_courier_v22b_ulaw` | 2400 (ours) | 7340/7340, 7780/7780 | |
| `live_courier_v32b` | 14400/ARQ after 11.3 s | PPP: 48 frames good, 0 bad | v90ras on d7adb775 + f8758e39. LCP and IPCP open, 20/20 echoes, 20/20 pings |
| `live_courier_v22b` | 2400/ARQ after 8.7 s | PPP: 54 frames good, 0 bad | the same |
| `livewe_courier_v32b` | 14400 (ours) | 40/40 lines each way | no retrain, no reception loss |
| `livewe_courier_v22b` | 2400 (ours) | 40/40 lines each way | the one NO CARRIER is the hang-up after the last line |

**Update, the same day:** the two HSF V.92 rows pass since the CPd deadline
(section below, "V.92 against the HSF: retrain when no CPd can be
designed"): V.34 26400, data exact, 8 of 8 over `NET_DELAY` 1-4. The offline
matrix rerun with it is 19 of 21: `hsf_v92_ulaw` missed in that run on the
older two-retrain path (fixed before the 8 of 8), and `we_courier_v22b_ulaw`
connected at 1200 with garbage once, then passed 3 of 3 at 2400 on reruns.

The DTE rates (115200) are what those peers' harnesses print, not line rates.
The previous full matrix was 15 of 18: these two HSF V.92 failures plus a
Courier row. Since then the matrix has gained the two "we call the Courier"
netsim rows and the four live rows.

## Results (2026-11-24, a6737e79 + half_v90modem, D-Modem eceac3b; ESS V.90 updated after the Jd S gate fix)

STREAM=10, one call per row:

| Peer | Row | Result |
|---|---|---|
| SmartLink | V.92 PCM up, μ-law | Pass. 56000 down / 34666 up. Precoded CPd (p1 over 8 taps up to 0.57, the 9600 Hz codec filter's ISI); B1u locked by decoding, residual 0.020 LU |
| SmartLink | V.92 PCM up, A-law | Pass. 56000 / 34666, precoded, B1u locked |
| SmartLink | V.90 | Pass. 56000 / 31200 |
| PCTel | V.90 | Pass. 52000 / 31200 |
| SM56 | V.90 | Pass. 46666-50666 / 31200, LAPM + V.42bis. 10 of 11 over NET_DELAY 1-11 ms, with or without the L2 hold (below); the one failing delay differs per build and retrains after B1d, so a single matrix run can show it |
| Intel 537EP | V.92 offer | Pass. It acknowledges our CPd without sending a CPu, so it ends on V.90 at 52000 / 31200, as against D-Modem. Since 2026-11-30 we retrain 1 s after its SUVu' with PCM upstream withdrawn ("Intel V.92" above) |
| Intel 537EP | V.90 | Pass. 52000 / 31200 |
| ESS | V.92 PCM up, μ-law | Pass, 8 of 8, 37333 up, B1u locked first time since the Phase 3 retime (`docs/v92_pcm_upstream_findings.md`, "ESS μ-law's first B1u miss"). Before: 29333-30666 on the retrain's unprecoded CPd, then 37333 with the first B1u missing in 2 of 3. In about 6 of 40 calls ESS misses our first CPd and sends Tone A (0 of 48 against `half_open8`). The retrain usually recovers it; one call took two retrains and then a plain V.34 CONNECT at a negative SNR (`docs/v92_pcm_upstream_findings.md`, "The 90 s ESS μ-law call") |
| ESS | V.92 PCM up, A-law | Pass, 8 of 8 (and 3 of 3 before the retime), B1u locked at 37333 first time, 48000-52000 down. Before: about 30000 up and 3 of 6 calls. Our Jp had always asked for no Su extension, so the network A/D sampled ESS's pulse half a symbol off its peak (`docs/v92_pcm_upstream_findings.md`, "The receiver gap was the A/D's sampling phase"). ESS renegotiates 1-3 times a call, as it does against D-Modem's own modem. In about 1 call in 8, ESS's own transmit clock slews about −180 ppm through its first TRN1u. That also happens against `half_open8` at some line delays. Our receiver tracks it, and those calls lock B1u as usual. Until our data-mode frequency correction, a renegotiation's TRN2u came out at up to 153 DS0 and could cost a call its upstream. Now it is 57-61, the same as startup (`docs/v92_pcm_upstream_findings.md`, "A renegotiation's TRN2u was our held frequency walking") |
| ESS | V.90 | Pass, 8 of 8 over line delays, 45333-50666 down. Before: fail, because we rejected ESS's real S during our Jd as our own line (0.125-0.148 of our transmit RMS), so ESS retrained twice and fell to plain V.34, where we CONNECTed on a link nobody decodes (`docs/v90_phase3_4_spec_audit.md` row 12). ESS's plain V.34 fails against `half_open8` too |
| HSF | V.90 | Pass since the fallback MP fix (below): the HSF declines V.90 after two retrains (its own −6 dBm0 failure), and our V.34 fallback connects 26400 down / 24000 up at the first attempt, 4 of 4 over `NET_DELAY`, data exact (0 of 4 before) |
| HSF | V.90, V.92 (both laws) | Pass since the CPd deadline (below, 2026-11-27): 8 of 8 over `NET_DELAY` 1-4, both laws, V.34 26400 after one retrain of ours, data exact. Not PCM: at our −6 dBm0 ceiling the HSF's TRN2u carries no upstream level set, so we retrain without the PCM upstream offer and the HSF falls back to V.34 (0 of 8 before: SUVd for ~50 s until it hung up). V.92 fails at Phase 4 on the HSF's own −6 dBm0 failure. At −12 dBm0 it connects 52000/36000 PCM up, 4 of 4, since the Phase 3 fixes (below: Ru2's phase after MD, Su's level); 0 of 4 before. The rest of this cell is the history of both rows. V.90 now gets its own DIL (N=147) since the Ja template header check (below), reaches Phase 4, sends CPt and SCR, and retrains without sending CP. That is the training constellation our −6 dBm0 INFO0d lets it choose; at −12 dBm0 it connects in 3 of 4 calls (below). D-Modem's own modem fails identically at −6 dBm0 but falls back to plain V.34, which ours failed against the HSF at 3200 baud (0/4 vs 4/4) until the fallback MP fix (below, 2026-11-26). Our plain V.34 against it is now 1/8 by default and 7/8 with `V34_DUPLEX_SPEC_S=1 V34_P4_KEEP_BAUD_PHASE=1`, which wait on a fix to our own call-modem Phase 4 receiver (below). Its Phase 2 used to fail (no CRC-valid INFO1a) in about half the runs, because our Tone B reversal could miss the wire; fixed (below). Its V.92 rows decline PCM in INFO1a (U_INFO 2, 2400 baud). Against `half_open8` it picks a 3429-baud upstream, which we do not offer |
| Agere | V.90, V.92 | Pass, 5 of 5 per row since the CP framer fix (below), first attempt with no retrains: V.90 53333 down / 28800 up, V.92 (V.90 Phase 4, no PCM upstream) 53333-54666. Before: plain V.34 at 31200 after about 6 retrains, first because we rejected its CPt, then because we missed its single CP and CP' |
| Broadcom | V.92 PCM up | Pass since the L2 hold (below): 50666 down, PCM upstream, B1u locked, first attempt. Before: declined PCM in its first INFO1a |
| Broadcom | V.90 | Pass, 5 of 5 since the CP framer fix (below): 49333, first attempt. Before: plain V.34 at 31200 after 7 retrains. Its INFO1a chooses V.90 with a 3200-baud upstream, as Agere's does. Against `half_open8` it picks a 3429-baud upstream, which we do not offer (V.90 6.2 makes 3429 optional; INFO0d bit 40 = 0) |
| Courier | V.8 default | Not a valid target, dropped from `dmodem_matrix.sh`: D-Modem's own `half_open8` fails it the same way (V.90 Phase 3, the Courier's Tone A, a V.34 retrain that never finishes, NO CARRIER at 63 s), and D-Modem's source lists the emulated Courier's V.34 as not yet working even between two Couriers. See "The emulated Courier" below |
| Courier | V.32bis, Courier calls | Pass, 32 of 32 since the S fit at both T/2 phases (below), 14400, data exact. 0 before the CA reversal fix, then about 1 in 12 to 1 in 4 lost the S |
| Courier | V.22bis, Courier calls | Pass, 2400/ARQ, data exact |
| Courier | V.32bis, we call | Pass, 32 of 32 at 14400, data exact (`we_courier_v32b_ulaw`); 0 before the R3 and loss-retrain fixes below |
| Courier | V.22bis, we call | Pass, 24 of 24 at 2400, data exact (`we_courier_v22b_ulaw`); every call fell to 1200 before the S1 fix below, then 4 of 40 before the other-eye S1 search |
| Courier, live | V.32bis / V.22bis, Courier calls v90ras | Pass, 5 of 5 each: 14400/ARQ and 2400/ARQ through Asterisk into v90ras's pppd; every call LCP + IPCP open and 20 of 20 LCP echoes and pings intact, no retrain. See "The emulated Courier on a live SIP call" below |
| Courier, live | V.32bis / V.22bis, we call | Pass, 5 of 5 each: CONNECT 14400 and CONNECT 2400, 40 of 40 lines exact both ways. 1 call in 16 had a V.32bis loss retrain in data, which completed. The cause was our data-mode carrier loop, which kept its acquisition gains; fixed (see below) |

D-Modem's own modem passes the same rows. For example, Agere V.90 against their
`half_open8` passes on CT 128, and SmartLink V.92 against it connects at
56000/38666 with a 64-tap prefilter where we get 34666. So these failures are
ours to explain. Every failing row is a `NET_LOOP=0.45 NET=8000:8000` line,
except the Courier, which has the same line. PCTel and SM56 pass on that line,
so the line alone does not explain it. The sections below cover Phase 2
(INFO1d re-send, L2 length) and ESS V.92 (`docs/v92_pcm_upstream_findings.md`,
"The ESS modem itself"). There, D-Modem's own modem also fails with a
precoder and no prefilter. Unprecoded, it gets 29333. Ours now falls back to
an unprecoded CPd with decision feedback in data mode once a precoded B1u
fails, and answers the analogue modem's §9.8 Ru. That passes ESS μ-law, and
on the same build the SmartLink V.92 (precoded, both laws), SmartLink V.90,
PCTel, SM56 and Intel rows still pass.

## Phase 2: our INFO1d re-send talked over INFO1a (2026-11-25)

The HSF, Agere and Broadcom rows never got past Phase 2 on their first
attempt. After INFO1d we re-sent it as soon as the line had been silent for
120 bauds (200 ms). §9.2.1.2.6 gives the analogue modem 700 ms plus a round
trip from the end of INFO1d, and re-sends only on INFOMARKSa. These peers stop
Tone A once they have INFO1d and start INFO1a about 210 ms later (D-Modem's
own modem against Agere: INFO1d ends at 5965 ms, INFO1a decoded by 6174 ms).
So our second INFO1d went out on top of their INFO1a, we never decoded one,
and the peer retrained; the retrain's INFO1a then chose V.34. Waiting for the
deadline before a silence-triggered re-send (`v34tx.c`,
`get_v90_wait_info1a_baud()`) gives a V.90 INFO1a from HSF and Agere first
time. All three still fail later, as the rows above say. The rows that passed
still pass (SmartLink V.92 and V.90, ESS V.92 both laws, ESS V.90 7 of 8 over
line delays, PCTel, SM56, Intel), and `make test-fast` passes.

Two things are now visible that were hidden behind it:
- With D-Modem's own modem, HSF, Agere and Broadcom all choose a 3429-baud
  upstream. We offer 3000 and 3200 only, as V.90 6.2 allows, so a 3429 upstream
  receiver is the likely way to Broadcom.
  (2026-11-28: no longer a failure. All three pass against us on a 3200
  upstream: Broadcom 5 of 5, Agere and Broadcom V.90 12 of 12, HSF on its
  V.34 fallback. A 3429 upstream would be a rate feature, 33600 up, and not
  an interop fix. It needs INFO0d bit 40 (`v34tx.c`, now a literal 0), INFO1d's
  3429 row, and the digital upstream path, which is fixed at 3000/3200 in at
  least 13 places: `v90_selected_upstream_baud_locked()`, the B1/CP-live/T/3
  rate code in `modem_engine.c`, `v90_p3_ja_grade()` and
  `v90_upstream_replay`. Only `p3_demod.c` has 3429 tables. Setting bit 40 also
  changes what every live V.90 caller may pick. The Intel/Conexant V.92 picks
  3429 even unoffered (`serial-x0-2052`), so it needs a live A/B, not only this
  matrix.)
  (2026-11-29, the maintainer's decision: the 3429 upstream is to be built
  opt-in in a session of its own, and V.92 keeps the −6 dBm0 INFO0d
  ceiling. The HSF stays on its V.34 26400 fallback rather than every other
  peer losing downstream rate.)
  (2026-11-29: built, opt-in: `ME_V90_UPSTREAM_3429`. Agere and Broadcom
  take it and pass exact, but at 24000 against 28800 on 3200. See "Optional
  3429-baud upstream" below.)
- Agere retrains during our Jd, and HSF during our DIL. Agere's is explained
  in the next section; HSF's is not yet.

## Phase 2: L2 ends at Tone A, not at 300 ms (2026-11-25)

Agere retrained during our Jd although our Sd, S̄d, TRN1d and Jd were
sample-identical to `half_open8`'s (signs, magnitudes 7676/3772 and frame
bits; only TRN1d's length differed). The cause was in Phase 2. As the V.90
digital modem we sent L2 for a fixed 15 periods (300 ms, `l2_cycles()`) and
then went silent to wait for Tone A. §9.2.1.1.7 sends INFO1d "after the
digital modem detects Tone A and has received the local echo of L2 for a
period of time not to exceed 550 ms plus a round-trip delay", and §9.2.2.1.8
lets the analogue modem receive L2 for up to 500 ms. So L2 runs until Tone A.
D-Modem's modem does that (580 ms of L2 against Agere).

Agere's own status log showed what it made of our 300 ms (open8 in brackets):
- Rx signal level −69.5 dBm (−9.6), measured about 430 ms after it saw L2
  start, i.e. silence.
- In-band SNR 1.75 dB (36.6), and a "frequency offset" of 18.75-37.5 Hz (0.000).
- `PCM phase 2 detected RBS`, which open8 never gets.
- Then in Phase 3 its PCM timing loop ran to +81.6 ppm on our TRN1d (−0.06
  against open8), it raised exception 40009326, and it retrained. Against
  open8 it logs `Jd detected: ffff 403f` instead.

Fix (`v34tx.c`, `v90_extended_l2_arm()` and `v90_extended_l2_step()`): 300 ms
is now the minimum. If Tone A has not come by then, L2 continues, with the
receiver listening for Tone A under it (L1/L2 omit 2400 Hz so that it can be
heard). INFO1d follows the first Tone A event or 40 ms block with a 2400 Hz
share of at least 0.15. At 550 ms plus a round trip of L2 we fall back to the
silent wait, whose §9.2.1.2.5 deadline still counts from the start of L2.
`ME_V90_L2_UNTIL_TONE_A=0` restores the fixed L2. Two smaller changes go with
it. A Tone A reversal left in the event slot from §9.2.2.1.6 is cleared when
our L1 starts, because it was sending INFO1d at the end of L2 as if Tone A had
come. And the silent wait no longer treats 50 ms of silence as a Tone A whose
edge it missed.

Result on CT 128: Agere's held-L2 attempts measure a clean line (RBS detector
SNR 80 dB, no RBS), Agere gets through PCM Phase 3 and Phase 4 is now the
blocker (row above). Broadcom V.92 connects first time with a PCM upstream.
The rows that passed still pass, and `make test-fast` passes after one
fixture change: the analogue-role renegotiation test's drn sits on a knife
edge (codec-flip sigma 8.06 vs 7.93) and lands on 15 instead of 11 when
INFO1d moves by 40 ms, so it now accepts either.

Still open:
- Agere's first Phase 2 attempt still reads our L2 as silence, even held to
  540 ms; the attempts after a retrain do not. Our Tone B reversal comes
  41.5-42.1 ms after Agere's Tone A reversal in every attempt (§9.2.1.1.6 asks
  40 ± 1), good and bad alike, so that is not the difference.
- Phase 4 against Agere: we never decoded its CPt. Solved since; see
  "Phase 4: Agere's CPt has a shaping zero past unity" below.
- After a retrain our INFO1d probe can read the peer's L2 as unusable
  (SNR −8.9 dB) and offer no rates at all; the next INFO1a is then invalid.
  Not reproduced on 2026-11-28 (at 5933dc6f). Three forced retrains against
  Agere V.90 (`ME_V90_RETRAIN_AFTER_MS=3000`) re-offered 3000 = 12 and
  3200 = 13 and reconnected at 53333, 3 of 3. Only 2743 and 2800 dropped
  from 11 to 0 after the retrain.
- Agere's first-attempt L2: not reproduced on 2026-11-28 either. Agere V.90
  and V.92 trained at the first attempt in 10 of 10 calls (no retrain, one
  INFO1a), Broadcom in 4 of 4.

### Phase 4: Agere's CPt has a shaping zero past unity (2026-11-25)

Agere logged `CPt sent`, then `R detected`, and retrained 5 s later; our
strict CP receiver logged nothing. Its CPt is clean. An independent
4-point demodulator on our receive tap (1920 Hz, 3200 baud, blind equalizer)
reads it at 33 dB SNR, and the frame is CRC-valid (remainder 0). Its fields:
CPt, drn 18, rate mask 0x1fff, Sr 1, ld 1, TRN1d gain 0x2000, one
constellation, and spectral shaping a1 = 0x40 (+1), a2 = 0xc0 (−1),
b1 = 0x3f (63/64), b2 = 0xbf (−65/64). These match Agere's own log line
`CPt sent 2048 7ffe 2000 c040 bf3f`.

Our receiver demodulated it correctly and then rejected every copy in
`vpcm_cp_validate()`. §5.4.5.6 says each coefficient has |·| ≤ 1, and b2 is
one LSB past that. Agere puts each zero of the shaping filter one LSB beyond
its pole. The digital modem uses these four values only in the sign-selection
metric F(z) = (1 − b1z⁻¹)(1 − b2z⁻¹) / ((1 − a1z⁻¹)(1 − a2z⁻¹)). There b1 and
b2 are feed-forward zeros, so any Q1.6 value keeps w[n] finite; only a1 and
a2 (feedback) diverge past unity. The validator now bounds only a1 and a2.
With the strict check relaxed, the unchanged live receiver
(`v90_cp_live_probe` on the tap cut 1.5 s after the Phase 4 hint) recovers the
same frame. `vpcm_loopback_test` carries Agere's 290 received bits as a
fixture.

Agere also ends each frame after one fill bit (290 bits, not Table 14's 292),
as the CX93001 does. Fill already gates nothing (c2377f6d). The batch
receiver's repeat-voting still assumes a 292-bit period. It found these
frames anyway through its single-frame path.

Result on CT 128: the CPt is accepted in every attempt.
- Agere V.90: 53333 down / 28800 up in 5 of 6 runs (`Rx Data Mode Active`,
  LAPM, first attempt, 33 s to CONNECT).
- Agere V.92: 53333 in 2 of 4 runs.
- Broadcom V.90: 49333 in 1 of 4 runs.
- Broadcom V.92: unchanged, 50666 with a PCM upstream.

The other runs failed one step later, and that was ours too (next section).

### Phase 4: a false sync at the end of SCR cost us the CP (2026-11-25)

Agere sends SCR while it trains on our TRN2d (§9.4.2.2), then ONE CP. It has
already heard our MP, so it follows with ONE CP' (§9.4.2.3-.4), then E and
B1. Its log on a failing attempt shows `CP sent`, `MP detected`, `CP' sent`,
`Tx Data Mode Active`, and an exception 1 s later. It never logged
`MP' detected`, because we never sent MP'. On the raw tap, the independent
demodulator reads CP (drn 20) and CP' at 31-35 dB with valid CRCs, and no
timing step at the SCR-to-CP boundary.

SCR descrambles to ones, and Agere ends it with a few zeros before the CP's
sync. A run of ones followed by a zero is a CP sync to `v90_cp_rx`, so the
framer started a false frame 41 bits before the real one.
- It took the false frame's length from noise in bits 103:128. When that
  came out long (up to 1788 bits), the framer swallowed the CP and the CP'
  whole.
- When a noise DFI was out of range, the framer dropped the false frame at
  bit 129, in time for the CP' to get through. That is why some runs passed.
- Either way it REJECTED the false frame, and every rejection calls
  `v34_reject_v90_phase4_hypothesis()`. That unlocks the CP tap's bit mapping
  and restarts its preamble search, just before the real CP. The tap's bits
  (`V90_CP_BIT_DUMP`) then came out garbled for about 300 bits from that
  point, while the independent demodulator on the same samples read them
  clean.

Fix (`v90_cp_rx.c`):
- Table 14 puts a zero start bit at every multiple of 17, from bit 17 to the
  CRC's start bit (272+δ). A one there ends the frame at once: a real sync's
  ones land on one within 17 bits.
- The framer then hunts again through the bits it had collected, so the real
  sync among them is found.
- An abandoned frame counts as superseded (`superseded_syncs`), not
  rejected, when that hunt completes a sync. Only a frame that is not
  followed by a sync is still a rejection that unlocks the hypothesis. A
  wrong bit order can produce sync-like ones, and its recovery is unchanged.

`vpcm_loopback_test` replays 1010 bits of Agere's SCR end, CP and CP' as our
tap recorded them. The old framer accepts nothing from them; the new one
accepts the CP'.

Result on CT 128:
- Agere V.90, Agere V.92 and Broadcom V.90: 12 of 12 calls connect PCM on
  the first attempt with no retrains (53333 / 53333-54666 / 49333), and data
  is correct both ways.
- The full matrix is at 14 of 18 rows. Only the three HSF rows and Courier
  fail, as before.

An earlier note here read Agere's Phase 3 TRN as "white" (0.638 from the
grid) and its Ja as decoded "only through the hypothesis-8 recovery".
Hypothesis 8 is the ordinary differential map (`v34_rx_map_phase4_raw_bits`),
and Agere's upstream at 3200 baud is a 33 dB signal that we demodulate
correctly. That reading was wrong.

### Phase 3: we answered the HSF's Ja with the CX93001's descriptor (2026-11-25)

The HSF V.90 row got its Jd answered with S, then retrained in our second
DIL cycle. We had sent the DIL for N=119, LSP=124, LTP=126: the CX93001's
descriptor, which `v90_ja_template_scan()` substitutes when a 384-bit stretch
of Ja agrees with the CX's frame at 70% or more. The HSF's Ja matched at
271-273/384, before a whole frame of it had arrived. Its own descriptor is
N=147, LSP=126, LTP=126 (CRC-valid, the same in every call). With
`ME_V90_JA_TEMPLATE=0` we decode it, send that DIL, and the HSF ends it with
S/S-bar as §9.3.2.10 says.

The template's "8 sigma from chance" assumed random bits. Table 12 frames
are not. Aligned at frame bit 18, the HSF's Ja agrees with the CX's at
71% over bits 18:401, 77-78% over 146:529 (the SP/TP patterns and early
training Ucodes are near-common), and only 52-58% past bit 1000. What tells
the two apart is the header. The HSF's bits 18:50 arrive clean: all 11
fixed-zero bits (26:34, 42, 50) read zero, and N/LSP-1/LTP-1 differ from
the CX's in 5 of 22 field bits.

Fix: `v90_ja_header_names_other_descriptor()` (`v90_ja_match.h`). A template
match whose header is well formed and differs from the template's in 3 or more
field bits is another peer's Ja, and we wait for its CRC-valid descriptor. A
noisy header (any fixed-zero bit set) gives no verdict, so the CX's poorly
equalized Ja is still recognised. The CX fixture
(`reference-data/artifacts/cx93001-ja-crc-fails-20261023`) still matches,
384/384. On CT 128 the HSF now logs "header names another descriptor", parses
N=147 and gets the right DIL in every call.

### Phase 4: the HSF fails on the training constellation our INFO0d lets it ask for (2026-11-25)

With the right DIL, the HSF sends 5 CPt frames, sees our Ri-to-R̄i (§9.4.2.2),
sends SCR for about 2.8 s and retrains. It never sends CP. Against
`half_open8` it sends CP 3.5 s after CPt and connects. That holds with a
3200-baud upstream too (`DSP_V34_INFO0=7b,a` withholds 3429, giving
52000/31200), so its 3200 path is not the cause.

Everything we send is the same as what `half_open8` sends. Comparing the two
calls' downstreams from `NET_WAV`:
- Sd, S̄d and the start of TRN1d are byte-identical. `half_open8`'s TRN1d is
  about 8000T, ours 20004T, and 8004T changes nothing.
- Jd is identical (same rate mask, ld 1, CRC), as are J'd and the position of
  the last Jd frame before DIL.
- Both DILs equal our §8.4.1 generator for HSF's descriptor through a full
  cycle.
- Ri and R̄i are identical. Our TRN2d equals `half_open8`'s for all 2166 of
  its symbols, which also confirms our §5.4.5 shaper for a1 = 63/64.
- MP is CRC-valid in both. Ours offers 28800, 16-state, minimum shaping.
  Offering 31200 (`ME_V90_UPSTREAM_NO_SNR_CAP=1`) changes nothing.
- TRN2d length (2166T, 16000T), Ri length (4000T-16000T) and holding Jd 50 ms
  past S also change nothing.

What differs is the CPt the HSF sends: Ucodes 97, 88, 77, 52 to us, and
88, 81, 68, 45 to `half_open8`, in every call. The cause is INFO0d bits 33:37
(Table 7): we declare a −6 dBm0 maximum at the codec output, while
`half_open8` declares −12 dBm0 at the terminals. With
`ME_V90_MAX_TX_DBM0_CODE=23` (−12 dBm0) the HSF asks for 88, 81, 68, 45 and
connects V.90 in 3 of 4 calls, with data correct both ways (the fourth failed
in Phase 2). So the HSF chooses a training constellation it then cannot train
on when it is offered −6 dBm0. We have not established whether that is the
HSF, or the codec model of D-Modem's harness.

The default stays at −6 dBm0 for now. On the full matrix at −12 dBm0, every
other row still passes, but most connect lower:
- SmartLink V.90: 54667 (was 56000).
- Agere: 52000 (was 53333).
- Intel: 50666 (was 52000).
- SM56: 45333.
- ESS and Broadcom: unchanged.

The −6 dBm0 value was chosen for the RasFinder (v34tx.c, bits 33:37). With
`ME_V90_CP_POWER_ENFORCE` off (the default), a quieter declaration would not
reject anyone's CPt.

### The −6 dBm0 failure is the HSF's; its V.34 fallback fails on us (2026-11-26)

The open question above is settled, and the default stays at −6 dBm0.
Each arm below is 4 calls at `NET_DELAY` 1-4, μ-law, on 1496fe03.

The cause is not clipping or level in the harness. A diagnostic copy of
`netsim` (`/root/netdiag/netsim_diag` on CT 128) scales the loop path toward
the HSF (`NET_LOOP_GAIN_DB`) and counts samples past 16 bits:
- The loop output peaks at 20696 with 0 samples over 16 bits in every call.
- With 6 dB of extra loss, our −6 dBm0 arm still fails 0/4. In that arm the
  HSF's CPt is unchanged (97, 88, 77, 52) and its levels arrive below those
  of the −12 dBm0 set. The −12 dBm0 arm connects V.90 at 0 dB (3/4) and at
  −6 dB (4/4).

D-Modem's own modem fails the same way when it declares what we declare. A
diagnostic `half_open8` (`/root/netdiag/half_open8_pwr`) takes INFO0d bits
33:37 and bit 38 from `DIAG_V90_MAX_POWER` / `DIAG_V90_B38`:
- **Code 11 (−6 dBm0), at the codec output or at the terminals:** the HSF
  asks it for CPt 97, 88, 77, 52 too. It never sends CP, retrains twice
  (Tone A), then connects plain V.34 at 33600. That holds in 8 of 8 calls
  and is never V.90.
- **Code 23 (−12 dBm0, its default):** V.90 on the first attempt, 4 of 4.

So the HSF chooses, from a −6 dBm0 ceiling, a training constellation it
cannot train on, whoever the digital modem is. Changing the default would
cost every other row 1.3-2.7k to suit one peer.

What IS ours is the fallback. open8 survives the HSF's two retrains because
its plain V.34 works against the HSF; ours does not. HSF caller with
`AT+MS=V34`:
- **Us:** 0/4. Phase 3 completes and our Phase 4 TRN reads 30-34 dB, then
  the HSF sends Tone A, retrains and gives up (NO CARRIER).
- **open8:** 4/4 at 33600 (3429 baud).
- **open8 with `DSP_V34_INFO0=7b,a` (no 3429):** 4/4 at 31200. So 3429 is
  not the cause, since our calls run at 3200 baud.

The HSF rows now fail on our plain V.34 at 3200 baud, not on the power
declaration. That is the next thing to chase on this peer.

### Plain V.34 against the HSF: three defects of ours, one fixed (2026-11-26)

These are calls with the HSF as caller (`AT+MS=V34`), us answering, μ-law,
`NET_LOOP=0.45`, at `NET_DELAY` 1-4 ms. The HSF's own `AT#UD` after a failed
call gives key 60 = 0x3D, which is V.58 clearCause 61, trainingFailed. Key
0x33 = 5 is the count of retrains.

**Update (2026-11-26, later): fixes 2 and 3 are now the defaults.** The
loopback failures that kept them opt-in (below) no longer reproduce at
`V34_DUPLEX_DELAY=23`. With both on, the fast tier passes 783/783 and the
slow tier passes too; the two slow failures seen under load passed alone, or
failed the same without the knobs. The same HSF A/B on 3dc003df, 8 calls an
arm alternated over `NET_DELAY` 1-4:
- new defaults: 7/8, 28800-31200 after our B1 step-down;
- `V34_DUPLEX_SPEC_S=0 V34_P4_KEEP_BAUD_PHASE=0`: 2/8.

The full matrix on the new defaults is unchanged: 15 of 18 that run, plus
`ess_v90_ulaw`, which lost data (7002/7391) in that run. Rerun alone, it
fails 1 of 3 on the new defaults and 1 of 3 on 3dc003df (the old ones), with
received octets short or extra both ways. That is an intermittent
data-integrity defect on the ESS V.90 row, independent of this change. It is
fixed: "ESS V.90 carries its scrambler and trellis state into B1" below.

The failing new-arm call is the Phase 2 INFO1c loss below. Our caller's
Phase 4 receiver was not the problem it looked like. It finds no S/S̄ at
most delays with either S (old S: at 1 of 5 delays), and §11.4.1.1.1 is
the reason: the call modem detects S then S̄ *before* its J′, so its
Phase 4 receiver normally starts in TRN and takes the "no junction seen"
path. Our caller sends J′ on S alone (a tone-energy detector), not on S
then S̄; that is still a deviation from the clause.

Results over 8 calls an arm, alternated (before the update):
- **Defaults (fix 1 only):** 1/8. That was 0/4 on 1496fe03.
- **`V34_DUPLEX_SPEC_S=1 V34_P4_KEEP_BAUD_PHASE=1` (fixes 2 and 3 as
  well):** 7/8, data exact both ways. The HSF's MP asked 33600 of us on all 7
  calls that reached MP, and the eighth died in Phase 2 (below).

Fixes 2 and 3 are opt-in because our own call-modem receiver depends on the
defects they remove (below).

**1. We ignored the HSF's MD (V.34 §11.3.1.2.4). Fixed, default.** Its
INFO1c asks for 20 × 35 ms of MD. After the caller's first S-to-S̄ the
answerer must transmit silence, wait out the MD, then detect the second
S-to-S̄ and train on the PP that follows. We kept sending J through the MD
and armed only a guard field that nothing read. When we did see the second S,
we went straight to Phase 4, ahead of the caller's PP, TRN and J. So we sent
4-point Phase 4 TRN and MP to a modem whose J asked for 16-point, and we read
its Phase 3 TRN as Phase 4 TRN (52% ones). Now
`v34_answer_phase3_md_wait_init()` sends silence for the MD, re-arms both S
detectors, and waits up to 1.5 s for the second reversal before training on
PP/TRN and waiting for J.

**2. We jumped our symbol clock at Phase 4. `V34_P4_KEEP_BAUD_PHASE=1`.**
`phase4_wait_init()` zeroes `tx.baud_phase` and the shaper, which is meant
for a V.90 path that hands TX back from another modulator. In plain V.34 the
V.34 modulator has been running since Phase 3, and its clock is the one the
HSF's timing recovery locked to on our PP and TRN. The reset moves our
symbols by whatever fraction of a symbol has elapsed. That fraction depends
on the line delay, so the HSF's verdict did too: 4800 at 2-3 ms, often good
at 1 ms. With spec S on, over 8 calls, the HSF's MP asked of us:
- clock reset: 33600 or 28800 on 3, 4800 on 4, and 1 call died in Phase 2;
  4 connected.
- clock kept: 33600 on 8; 7 connected.

**3. Our duplex Phase 4 S and S̄ are not V.34's (§10.1.3.7, §11.4.1.2.1).
`V34_DUPLEX_SPEC_S=1`.** This is the generator defect that the half-duplex
path fixed on 2026-10-09 for the Diva card (`get_hdx_s_not_s_baud()`):
- S alternates 0° and 90°, not 45° and 135° (point 0 of Figure 5 and its
  90° rotation).
- S runs 127T.
- S̄ ends by rotating back to an S point, so TRN begins 17T after the
  reversal, not 16T.

D-Modem's modem sends exactly the specified sequence (`v34_trn4` is our
`training_constellation_4`). With the clock kept, the HSF asked:
- spec S: 33600 on 8 of 8;
- old points with only the counts corrected: 4800 on 5 of 8. So it is the
  orientation the HSF needs; it takes TRN's phase from S.
- old S: 31200 or 4800 (4/8 connected).

The same spec sequence in Phase 3 (S, S̄ before PP) did not help (6/8). It
also broke our own answerer's Phase 3 receive (TRN at 2.9 dB), so it is not
in.

**Why 2 and 3 are opt-in.** Both break rows of our own pair in `test-fast`:
- The kept clock: `v34_duplex_test 3429` at `V34_DUPLEX_DELAY=23` never
  decodes MP. The FDM engine pair (fast.list 802), whose TRN SNR sits on the
  32 dB edge for 33600, reads 31200.
- Spec S: `v34_duplex_test 3200` at delay 23 reads the answerer's TRN at
  2.9 dB.

Both delay-23 failures are our caller joining Phase 4 late. It takes the
"no junction seen; taking TRN as begun" path and then cannot acquire TRN.
So our call-modem Phase 4 receiver acquires only against our own
answerer's reset clock and 0/90° S. A real answerer gives it neither.
Fixing that receiver is the next step, and then 2 and 3 become the defaults.

The receiver's S-to-S̄ countdown (`phase4_s_bar_left = 16`) is also ours.
The repeated +90° step lands on the first S̄ symbol, so 15 remain under
§11.4.1.2.1. The 16 matches only our own stray S symbol. Changed alone, it
passed our loopback but cost the FDM pair its 33600, so it is not in.

What it was not, measured on the way:
- **Our 16-point TRN/MP mapping and scrambler.** They match D-Modem's.
- **Our level.** At −18 and −22 dBm0, 2/4 and 1/4 connected, against 0/4 at
  −14.
- **The Phase 4 S delay.**
- **The MP differential encoder seed.** §10.1.3.9 (1996) seeds it from the
  last TRN symbol, and ours starts from 0. That only rotates the first
  symbol, which differential decoding absorbs. It is still a spec deviation.

Still open on this peer:
- **Our B1 §11.6 renegotiation.** Fixed 2026-11-28 (section "Our §11.6
  opened before the HSF was listening", below). It was the timing, not the
  rate policy. B1's under-reading, which stepped calls down to 21600, is
  fixed too (section "B1 read the taps it arrived on", below): no step-down
  retrains in 24 calls. Still open: an 11.6 whose MP we do not lock (1 in
  about 10).
- **Phase 2.** Fixed 2026-11-28 (section "INFO1c came inside our L1/L2
  window", below). Offline, about 1 call in 8 never decoded the HSF's INFO1c.
  Live, every call missed it. The cause upstream of both that miss and the
  Phase 3 retrain that followed was our 27 ms INFO0a preamble (fixed, "Our
  27 ms preamble was Tone A before INFO0a"). Live HSF plain V.34 is 5 of 5.
- **The HSF matrix rows.** `hsf_v90_ulaw` passes since the fallback MP fix
  (matrix 15 of 18, 2026-11-26; see "The fallback's MP receiver rotated
  away" below). The two HSF V.92 rows never reach the fallback. (This bullet
  used to say the fallback should run the plain answerer. It should not: it
  is the V.34 call modem.)

### The V.90-declined fallback is the V.34 call modem; J′ was 16T (2026-11-26)

**Correction.** The bullet above once read the fallback's missing Phase 4
S/S̄ and MD wait as a defect. They are correct. V.90 §9.2.1.1.8: when INFO1a
selects V.34, the digital modem continues with V.34 Phase 3 "assuming the
role of a call modem", and the analogue modem becomes the answer modem
(§9.2.2.1.9). The call modem's Phase 4 is §11.4.1.1.1: after S-to-S̄ it stops
J, sends one J′ and then TRN. It sends no Phase 4 S, and §11.3.1.2.4's MD
belongs to the answerer. D-Modem's own digital fallback takes the same role.

**Fixed: our J′ lasted 16T.** J′ is one 16-bit pattern (0x899F, Table 19) at
two bits a symbol (§10.1.3.4 via §10.1.3.3), so 8T. `get_trn_baud()` counted
16T: J′ and then 8T more before TRN, so every call-modem Phase 4 TRN of ours
(plain caller and the fallback) started 8T late. Real callers already send
8T, and our answerer connects with them live. In loopback, the 3429/33600 pass
rates over `V34_DUPLEX_DELAY` 0-47 are unchanged at 140/144 (10 dB/2400,
36 dB/28800 and 38 dB/31200 rows); the 38 dB fast row moved from delay 0 to
delay 1, because delay 0 is now one of its four failing delays. The FDM
engine pair connects 33600 both ways (the answer side was 31200).
`V34_J_DASHED_BAUDS=16` replays taps recorded before the fix
(`rf-mt5634-v34-3429-swp`).
The D-Modem matrix with the fix is 13 of 18: the three HSF rows, Courier and
`ess_v90_ulaw`. ESS V.90 never reaches J′ (no `J_DASHED` in any of 7 runs).
It passed 0/3 with the fix and 2/3 with `V34_J_DASHED_BAUDS=16`. Every failure,
the old-J′ one included, ends identically: our own upstream-error §9.6
renegotiation, then 1.4 s with no line signal. That is run-to-run variance in a
path this change does not touch.

**Our answerer cannot decode the caller's J or J′.** In Phase 4 its J′
detector scores 1024 descrambler hypotheses against a periodic J′. During
the caller's J (§11.4.1.2.1 arms it at least 128T before J′), no hypothesis
matches J above 24-27 of 32 bits at 36 dB SNR, which is the noise level; TRN
itself starts at 55-71% ones and converges later. Its "J′" is therefore an
event timed by noise: it fires within 3 bits of J′, which J itself (4 bits
from J′) also meets. Tighter gates scored worse (strict dJ′ ≤ 2: 139/144;
plus the preceding 16 bits reading as J: 136/144). So did locking on J
first, which never locked and fell back to a 1024-bit floor (133/144):
detecting late starts TRN scoring late. The default detector is unchanged. Why its
Phase 4 symbols do not decode J: the answerer resets its receiver under the
running J, and the decode differenced twice. The opt-in fix,
`V34_P4_ANSWER_J_FRAMING=1`, is in [v34_phase4_j_dashed.md](v34_phase4_j_dashed.md).

### The fallback's MP receiver rotated away from the HSF's MP (2026-11-26)

**Fixed.** The HSF's V.90-declined fallback now connects: `hsf_v90_ulaw`
connects 4 of 4 over `NET_DELAY` 1/2.5/4/6.3 ms, against 0 of 4 on the
same delays without the fix, data exact both ways. Each call ran at 26400
down / 24000 up on the first fallback attempt, with B1 at 28.9-30.7 dB.

It was our MP receiver, not the HSF and not our transmitter. The method
was to compare the fallback with plain V.34 against the HSF, with us as the
caller (`DIAL=1 ./interop_call half_v90modem ./half_hsf`,
`ME_V34_SPAN_FLOW_LOG=1`, which is safe offline). With `ME_V34_BAUD=3200`
the plain call's INFO1a matches the fallback's field for field (3200 baud,
high carrier both ways, N=10, no power reduction) and it connects 26400,
2 of 2. Up to MP the two calls match: same Phase 3/4 stage timeline, Phase 4
TRN locked at 100% ones on GPA (tap 4), MP bit-identical.

They differ in the MP search. The HSF sends TRN for close to the full
2000 ms that §11.4.1.2.2 allows, so its MP comes 1460-1836 bauds after
our receiver starts looking. At 1200 bauds with no lock,
`mp_phase4_rotate_retry_mode()` moves to the next descrambler setting.
`mp_phase4_apply_retry_mode()` holds a plain duplex call on the defaults
(differential, GPA, b0,b1). That is the guard
`s->duplex && !s->v90_mode`, and the fallback keeps `v90_mode`. So the
fallback went to b1,b0 at about 1200 bauds and to GPC (tap 17) by 2400,
and it was off the defaults when the HSF's MP went past. Then retry mode 4
(absolute domain) locked TRN's ones as an MP preamble. A boundary
brute-force made a CRC-valid "MP1" from it with 5 start-bit errors,
reserved bit 19 set and a rate missing from its own mask. We sent MP′ and E
to a modem still in TRN, and failed 11.4's E timeout. The plain calls
locked the HSF's MP at 16-18/18 in the default setting each time.

The guard now also covers `v90_v34_fallback`, so the fallback, which is
the V.34 11.4 exchange (V.90 §9.2.1.1.8), keeps the V.34 defaults. V.90's
own CP search keeps the rotation. The earlier reading here ("the HSF cannot
read our MP", 13/18 in the differential domain) was the HSF still in TRN.

Still a defect, separately: the MP1 acceptance above should not have taken
a frame with 5 start-bit errors and a reserved bit set. It is reachable
only when the search has left the defaults.

The HSF V.92 rows never reach the fallback. Their Phase 3 failures were
ours, and are fixed in the next section.

### V.92 Phase 3 against the HSF: Ru2's phase and Su's level (2026-11-26)

**Fixed in Phase 3. The rows still fail at Phase 4, on the HSF's own −6 dBm0
failure.** With `ME_V90_MAX_TX_DBM0_CODE=23` (−12 dBm0) both HSF V.92 rows
now connect, 4 of 4: μ-law and A-law at `NET_DELAY` 1 and 2.5 ms,
52000 down / 36000 up with PCM upstream, data exact both ways. Without the
fix (be7665c2) the same arm fails 0 of 4, and no call gets past Ru2. At the
default −6 dBm0 they now reach Phase 4 and fail there. The full matrix on the
fix is 16 of 18: the two HSF V.92 rows fail, and `courier_v34` fails as before.

There were two receiver defects of ours, one after the other:
- **Ru2 never locked (`v92_p3_rx.c`).** §9.5.1.1.1 has the analogue modem
  send Ru, Ū, MD, then Ru again. The HSF's MD is 700 ms (MD=20, 5600
  samples), and its second Ru comes in one sample later than the first. It
  is on period-6 pattern phase 5, where Ru1 was on phase 4. MD is
  manufacturer-defined, and nothing in the clause keeps Ru's phase across
  it. Our MD wait scored only Ru1's hypothesis, so it timed out every call.
  It now takes Ru2 on whichever of the 12 phase/polarity hypotheses has run
  longest since MD ended, and derives uR from that one. Each call then
  passes the TRN1u gate (100%, 28.9-30.1 dB), and Ja is accepted (N=147).
- **S̄u was never seen (`v92_su.c`).** The Su detector required a six-slot
  bin energy of 900²×9 = 7.29M. The HSF's Su reads 7.20-7.24M and its 24.5T
  S̄u reads 6.56-7.68M. So the §9.5.2.1.7 reversal was missed, Jp was never
  sent, and the HSF retrained after 3.6 s of Su. The floor is now 6 dB lower
  (450²×9). The periodicity and polarity tests are what reject other
  signals, not the level. After this fix, the following all complete:
  - Jp (0.5T)
  - DIL
  - the second TRN1u
  - CPt and Ri
  - TRN2d
  - SUVu, accepted

At −6 dBm0 the HSF then has the CPt it always asks for there: ucodes 97,
88, 77, 52 (TRN2d at 5708 RMS against 4000 for `half_open8`'s
−12 dBm0 set). Its upstream stops being decodable during TRN2u/SUVu:
- The TRN2u noise is 49 DS0 for the first 3500 symbols. Then it comes in
  bursts of about 4000 symbols at 400-500 DS0, which is no better than
  chance, with clean stretches back at about 50 between them.
- The bursts are there with our equaliser's taps held and without its
  Phase 4 least-squares re-solve, so they are not our adaptation.
- The raw tap alternates between two spectra (lag-2/lag-4 autocorrelation
  −0.15/−0.18 against +0.05/0.00), and our timing loop reads the HSF's clock
  walking by up to −200 ppm. Against `half_open8` the HSF's upstream keeps
  one spectrum all through TRN2u and data (`NET_WAV` capture).

The noise figure therefore reads 600-860 DS0 when SUVu arrives.
`v90_build_v92_cpd_frame()` designs no constellation from that. We send
SUVd until the HSF gives up and sends a tone, which is the same failure as
its V.90 Phase 4 at −6 dBm0 (above). The default stays at −6 dBm0, as
decided there.

Our transmitter was checked first. The TRN2d/SUVd tap is steady (8
codewords, 5600-5900 RMS). Its points are exactly those of the HSF's CPt
(one constellation, no codec set, trn1d_gain 0.9988). This direction of
`netsim` adds no echo.

### B1 read the taps it arrived on, not the taps DATA runs on (2026-11-28)

**Fixed (`v34_rx_condition_b1_equalizer()`, `v34rx.c`).** Against the HSF
at 3429 baud our B1 rate check stepped calls down from 31200 to 21600, and
the HSF retrained on the 11.6 (2 of 2 earlier, 4 of 24 in the A/B below).
The line carried those rates. B1 was measuring the wrong equalizer.

B1's SNR was the normalized correlation of B1 with its template, through
the taps MP and E left. On the dense bauds DATA does not start on those taps.
B1 conditioning (§11.4.1.1.5/§11.4.1.2.5) replaces them with a 21-tap
least-squares fit over B1 itself. On one HSF line, with `NET_DELAY` 1-4:

| Reading | Range |
|---|---|
| B1 correlation (old) | 22.4-33.7 dB |
| Phase 4 TRN refit | 33.1-36.4 dB |
| B1 through the fitted taps (new) | 35.7-38.0 dB |
| Data mode at 31200 | 36.3-37.0 dB |

The low tail of the correlation set the rate.

B1's SNR is now the residual of that fit: B1 through the fitted taps against
the same targets. It is scaled by L/(L - T) (120 symbols less the fit's edges,
21 complex taps) for the noise the taps were not fitted to. It is rated on
the refit table with no slack, since it is the same estimator. In loopback
(`v34_duplex_test`, 3429 and 3200 baud, injected noise 28-40 dB, delays 0/23)
it reads 0-1.9 dB above the old correlation, never above the injected
noise, and within 0.7 dB of data mode where data mode reported.
`ME_V34_B1_FIT_SNR=0` restores the correlation.

The fit reads about 37 dB on this line, which is this receiver's own
saturation. There one B1 asked a fall-forward to 33600. Every 33600 on this
line was lost within about a second: 5 B1 fall-forwards, plus 2 calls that
trained there and were renegotiated down. So a fall-forward driven by B1 now
stops at 31200 at 3429 baud. The data-mode fall-forward can still go higher.
3200 baud keeps its top rate (31200): `engine_pair_test`'s clean line reads
38.2 dB on B1 and confirms 31200 at 37.5 dB.

**A/B (D-Modem rig, plain V.34, HSF calling, `NET_DELAY` 1-4, 24 calls per
arm, arms alternated):**

| | Fitted B1 | Old correlation |
|---|---|---|
| Connected, data exact | 22 | 21 |
| Step-down retrains | 0 | 4 (two to 21600) |
| B1 fall-forwards to 31200 confirmed | 7 of 8 | none asked |

The fitted arm mostly ends at 31200. The correlation arm mostly ends at
28800 or 26400 after its step-downs.

The other failures:
- **Phase 2 INFO1c miss** (fixed below, "INFO1c came inside our L1/L2 window"): 1 fitted call and 2 correlation calls.
- **An 11.6 whose MP we never locked:** 1 call in each arm. In the fitted
  arm the HSF answered our S and sent 4800 bauds of TRN. Our Phase 4
  receiver locked its MP only at baud 1999, read a reserved bit wrong, got
  no E, and the §11.5 retrain that followed never completed. That is our
  11.6 MP receiver, open.

### Our §11.6 opened before the HSF was listening (2026-11-28)

**Fixed (`v34_own_reneg_held_locked()`, `modem_engine.c`).** The HSF
retrained on every §11.6 we opened in data mode: the B1 step-down, and the
B1 fall-forward after the retrain that followed. That was 6 of 8 plain-V.34
calls with the HSF calling (`/root/netdiag/v34_final.sh` on CT 128,
`NET_DELAY` 1-4, two calls per delay). It also cost the 57 s `hsf_v92_alaw`
call above.

It was not our signal:
- **D-Modem's own modem.** It opens a §11.6 5 s into data
  (`DSP_V34_RENEG=5000:8`). The HSF answers it with its own S about 100 ms
  later, 2 of 2, renegotiated 33600/19200, data exact.
- **Our S on the wire** (`WAV=` recordings). 128T, about 37 ms at 3429 baud,
  the same spectrum as open8's and the same level relative to data. The HSF
  never answers it with an S.
- **Our probe at 5 s** (`ME_V34_RENEG_AFTER_MS=5000`, B1 actions off). 4 of
  4 renegotiate with no retrain.

It was the timing. The B1 rate check and the B1 fall-forward both run the
instant our receiver enters data mode. On these calls that is also the
instant our transmitter finishes B1: flow log, `Tx - B1 complete` and our
`transmitting S` at the same `tx_t` (7.734 s, 7.747 s). So our S followed
B1 with no data in between. 150-200 ms later we read "far end abandoned
(60 ms silence)", and then its retrain. V.34 §11.6 allows a renegotiation
"at any time during data mode". The HSF only arms its S detector after a
few hundred ms of our data. Probes at 100 and 200 ms were retrained on 5 of
6 calls. Probes at 300, 500, 1000, 2000 ms and 5 s were answered on 18 of
18 calls.

Our §11.6s now wait until our transmitter has sent 500 ms of data after B1
(`v34_get_tx_data_ms()`, `ME_V34_RENEG_MIN_DATA_MS`, 0 restores the old
timing). The hold is counted on the transmit side, which is what the far
end hears, so line delay does not change it. Only the B1 rate check and the
fall-forward are held. Renegotiations for a receiver that has stopped
decoding are not.

**Result (24 calls):** 23 connect with data exact both ways. The other one
is the known Phase 2 INFO1c miss (below). We opened 19 §11.6s of our own:
- All 15 to 26400 or 28800 completed with no retrain. That covers 13 B1
  step-downs, plus the 2 fall-forwards up from 21600.
- Both step-downs to 21600 at 3429 baud got a retrain from the HSF. Unlike
  before, the HSF answered our S and sent TRN, and it retrained during the
  MP exchange. The retrain settled at 21600, and the fall-forward then took
  both calls to 28800 (one confirmed at 36.8 dB). The underlying issue was
  B1 under-reading this line. Fixed: see "B1 read the taps it arrived on,
  not the taps DATA runs on" above.

The offline matrix with the hold is 21 of 21, and `test-fast` passes.

Live on v90ras (deployed a03e6087), the HSF called in plain V.34 over SIP.
Data started at 26400 at +21.0 s. Our fall-forward to 31200 went out at
+32.0 s and was confirmed at 37.2 dB, with no retrain, and PPP passed
20/20. A second call missed INFO1c in Phase 2 and stalled in INFOMARKSa.

Method note: with `ME_V34_RETRAIN_ON_LOSS=0` the probe's MP is not capped
by B1, so the HSF sends 33600 on a line that carries less and our data goes
white. That is the setup, not a receiver fault. Grade the timing by
"restart Phase2" against "reneg probe" instead.

### INFO1c came inside our L1/L2 window (2026-11-28)

**Fixed (bb4be57b, `v34rx.c`; answerer, plain V.34 only).** Every live
plain-V.34 call from the HSF to v90ras stalled in Phase 2: 8 of 8 across
a03e6087 and c2191054. Offline it was about 1 call in 8.

What happened on the live taps:
- Our `POST_L2_WAIT_TONE_B` timed out with no Tone B, and the HSF missed our
  reversal. (Falling through here is our known deviation from §11.2.2.2.3.)
- The HSF ran its own §11.2.2.1.4 recovery and probed late. L1 came at
  +9.90 s, then an L2 of about 3 blocks, then INFO1c from +10.14 to +10.32 s.
  §11.2.1.1.7 lets the call modem end L2 as soon as it has Tone A and its own
  echo, so a short L2 is legal.
- Our receiver framed L1/L2 as a fixed 21 × 20 ms window, which swallowed
  INFO1c. The §11.2.2.2.4 deadline (2000 ms + 2 RTD) then sent INFOMARKSa at
  +10.40 s. INFOMARKSa replaces the Tone A the HSF was waiting for, so both
  ends deadlocked.

The fix:
- In the answerer, the INFO search runs during L1/L2 and accepts INFO1c
  there. A frame there could only be INFO1c.
- The probe measurement stops at the end of L2. That is when 1200 Hz, which
  is empty in the probe (§11.2.1.2.6) but carries INFO1c and Tone B, rises
  above half the mean probe-tone magnitude.
- Any block whose empty bins (900/1200/1800 Hz) sit more than 12 dB above
  L1's median is skipped.
- These gates are answerer only. In the caller our own Tone B echo tripped
  them, which moved INFO1c's 3429 max N from 12 to 14 on the Apple coupler
  test.

Probe SNR measured on the live taps, replayed:

| Tap | Before | After |
|---|---|---|
| Failing taps, with INFO1c framed | -6.7 dB (0 bps) | 46.4 dB (31200) |
| Same, with the end gate only | 19 dB | |
| Call 384470 (L1→L2 step block included at an 18 dB gate) | 29.6 dB | 44.7 dB |
| Passing call 384644 | 42.0 dB | 42.0 dB, nothing skipped |

INFO1a goes out after 1158 of the 1200 bauds the deadline allows. That
leaves 70 ms, and it is deterministic. Offline (CT 128): HSF plain V.34 24
of 24 (12 at the default baud, 12 at `ME_V34_BAUD=3200`), and the full
matrix 21 of 21. The late probe never happens on the rig, so the new path
did not fire there.

**Live after deploy (5 calls).** Phase 2 completed on all 5 (before: 0 of
8). Each call took INFO1c at +10.34 s, sent INFO1a, and ran Phase 3.

**Next failure: the HSF retrained during our Phase 3 J.** Fixed the same
day; it was ours (next section). The note here once called it "the older
peer Phase 3 equaliser gap". It was not.

### Our 27 ms preamble was Tone A before INFO0a (2026-11-28)

**Fixed: one point before INFO0a from every answer modem**
(`transmission_preamble_init()`, V.34 §10.1.2.3.1: "Each INFO sequence is
preceded by a point at an arbitrary carrier phase").

Live plain V.34 from the HSF had two Phase 2 problems: the INFO1c miss in
the previous section, and the HSF retraining during our Phase 3 J. Both
came from one event, visible on the receive tap of every failing call:
- SpanDSP sent 16 bauds (27 ms) of unmodulated carrier before INFO0a. From
  the answer modem that carrier is Tone A arriving ahead of INFO0a.
- That is the §11.2.2.1.1 trigger ("detects Tone A before receiving
  INFO0a"), so the HSF repeated INFO0c. The tap at 1200 Hz, decoded as DPSK,
  shows two INFO0c frames straight after 65 ms of Tone B, the second with
  bit 28 set (it had our INFO0a by then). Then the HSF went silent.
- Our Tone B detector counts a reversal on the first "1" after 20 steady
  bits. The repeat's fill ones ("1111") satisfied it. On 404130 the
  "reversal" came 7 ms after our own first reversal. The real answer cannot
  come sooner than 40 ms plus the round trip (§11.2.1.1.3), and the round
  trip here is about 58 ms. On 404111 it came before we had reversed at
  all, and we skipped FIRST_A.
- So our second reversal and L1/L2 went out before the HSF had answered our
  first reversal. The HSF framed our probe wrongly.
- Its INFO1c then gave 4800 bps at 2400 baud and 0 bps at every other
  symbol rate, so INFO1a picked 2400 baud (21600 projected). Phase 3 at
  2400 is where it retrained. When the HSF's recovery probe came late, that
  was also the INFO1c-inside-L1/L2 case.

Offline (netsim) the HSF hears INFO0a promptly enough not to take the
recovery, which is why only the live calls showed it. The V.90 digital
answerer already sent one point. That was found on 2026-11-16 against the
Courier, which took V.90's §9.2.2.2.1 recovery on 5 of 12 calls with
16 bauds and 0 of 12 with one. The plain V.34 answerer had been left at 16
"until measured".

**Live A/B on v90ras (HSF plain V.34 to 2950, 5 calls per arm):**

| | Preamble | Result |
|---|---|---|
| bb4be57b | 16 bauds | 0 of 5. Each repeated INFO0c, went to 2400 baud, and retrained in Phase 3 |
| bb4be57b + `ME_V34_INFO0_PREAMBLE_BAUDS=1` | 1 baud | 5 of 5 connected, PPP 20/20 echoes, 20/20 pings, 0 bad frames |

In the 1-baud arm every call showed:
- one "reversal 1 in tone B", 120 ms after our reversal;
- no FIRST_A skip, no INFO1c inside L1/L2, and no restart;
- INFO1a at 3200 baud, 31200 both ways.

The default now gives every duplex answer modem one point. Before, only
V.90's digital role had it. Half-duplex (fax, §12.2) keeps 16 bauds: with
one, `fax_class2_test --engine-class21` (slow.list:40/41) stopped
negotiating V.34 against our own receiver.

**Offline (CT 128):**
- HSF plain V.34: 24 of 24.
- Full matrix: 20 of 21.
  - The miss was `hsf_v92_ulaw`. An alternated A/B against the committed
    binary over the two HSF V.92 rows gave 10 of 12 against 9 of 12. Both
    rows fail about one call in five either way, so that flake predates
    this change.
  - Do not A/B this with `ME_V34_INFO0_PREAMBLE_BAUDS=16` as the old arm.
    That knob overrides every role, so it puts the V.90 digital role back
    to 16 too.

Still open from this:
- **The caller role still sends 16 bauds.** That is Tone B before INFO0c,
  which can trigger the answerer's §11.2.2.2.1 the same way. Unmeasured.
- ~~The Tone B reversal detector still takes INFO fill ones as a
  reversal; no §11.2.2.2.1 outside K56flex.~~ Fixed, see the next section.
- **Correction: this change broke our own call modem.** Every
  `engine_pair_test` V.34 and K56flex row fell back (38 suite lines): our
  caller heard none of INFO0a. The suite runs before committing did not
  show it. Cause and fix in the next section. Real callers were not
  affected (live 5/5, matrix 20/21).

### Repeated INFO0c, the Tone B reversal, and our early CJ (2026-11-28)

**1. Tone B reversal confirmed by the bits after it** (v34rx.c, plain duplex
answer modem only; V.90 and K56flex keep the old detector). A "1" after 20
steady bits is held as a candidate. Two ones in the next three bits (signal
present) is an INFO frame's fill "1111" (§10.1.2.3.1), not §11.2.1.1.3's
reversal, and is dropped. Three steady bits, or the signal dropping (the
call modem goes silent 10 ms after its reversal), confirm it.
`tone_ab_hop_time` keeps the time of the phase step, and the transmitter
starts §11.2.1.2.5's 40 ms count that many bauds in
(`tone_b_reversal_age()`), so our second reversal is still 40 ms after
the peer's.

**2. §11.2.2.2.1 for the plain V.34 answer modem.** The receiver keeps
framing INFO0c in TONE_B while the first INFO0c's INFO0_OK sits in the
event slot. Before, the search was off then, so a repeat was never decoded.
A repeated INFO0c with bit 28 clear makes us repeat INFO0a with bit 28 set;
one with bit 28 set, or Tone B after it, sends us back to Tone A and
§11.2.1.2.3 (`k56_repeated_info0c_reranging()`, now also for plain V.34,
and a new INFO0_RETRY exit).

Replaying `line0-404130` and `line0-404111` (receive taps, `--from 0`,
`ME_V34_INFO0_PREAMBLE_BAUDS=16` to match what we sent live):
- **Before:** "reversal 1 in tone B" 20 ms after our own reversal, then
  the Phase 3 retrain, as live.
- **After:** "phase step opened an INFO frame", then the repeat decoded
  (bit 28 clear), INFO0a repeated, the second repeat decoded with bit 28
  set, and Tone A again. After our repeated INFO0a the replay diverges from
  what was sent, so it cannot judge the rest.

**3. Our answerer started INFO0a 33 ms early; our caller was deaf for it.**
Found because 07de727e failed 38 suite lines (above). SpanDSP's V.8
answerer accepts CJ on two of its three zero octets, stops JM there, and
the engine's 75 ms silence (§11.2.1.2.1) runs from that point. So INFO0a
began 42 ms after CJ had really ended. Our call modem only starts V.34,
and its receiver, after its own V.8 §8.2.2 silence. That breaks §11.2.1.1.1,
which conditions the receiver *during* that silence. The 27 ms preamble
had covered the gap.

Fix (v8.c): still accept two octets, but hold JM until the third octet's
33 ms have passed, or the third zero octet or a carrier drop ends CJ. This
moves INFO0a on every call we answer 33 ms later, to where V.8 puts it.
~~Our caller's deafness during its silence is still there; it now has the
same margin a conformant answerer gives it. Not fixed here.~~ Fixed the
same day, below ("Our caller listens during its V.8 silence").

**Results:**
- `make test`: everything passes except slow.list:67, which fails on HEAD
  too. Before the V.8 fix the same 38 lines failed on HEAD and on the
  detector change alone.
- D-Modem matrix (CT 128): 21 of 21, the first clean sweep. A run before
  the V.8 fix was 18 of 21; an alternated A/B of the three failing rows was
  9 of 9 with the change against 8 of 9 on 07de727e, so those were flakes.
- HSF plain V.34 (`v34_info1c.sh`): 23 of 24. The miss reached DATA, then
  failed a §11.6 renegotiation (no E) and timed out in the §11.5 retrain.
  Its Phase 2 was clean.
- Loopback `V34_DUPLEX_DELAY` 0-47 (`v34_duplex_test`, which bypasses
  V.8 and the engine, so it tests changes 1 and 2 only): 3429/28800 at
  36 dB and 3429/31200 at 38 dB are 48/48 each, the same as HEAD.

### Our caller listens during its V.8 silence (2026-11-28)

V.34 §11.2.1.1.1 has the call modem condition its receiver for Tone A and
INFO0a during V.8's post-CJ silence. Our V.34 receiver only exists after
it: V.8 §8.2.2 reports success 75 ms after CJ ends. A conformant answerer
starts INFO0a 75 ms after it *detects* CJ (§8.2.3), so the margin was the
round trip alone, and at a short round trip INFO0a's first bits arrived
as our receiver started.

The V.90 originate path already replayed the quiet stretch after JM into
the new Phase 2 receiver (`me_v90_prepare_info0a_preroll()`, from
0cdc64b1). `start_v34_training()` now does that for every call we
originate: plain V.34 and K56flex as well as V.90. In plain V.34 every
Phase 2 timestamp the caller compares is on the receive clock, so the
replay's offset against the transmit clock cancels. The only mixed-clock
comparison, `v90_tone_a_reversal_recovery_due()`, is V.90-only and
already ran with the replay.

**Results:**
- Our caller against our own answerer, with the 3cc6b3c5 JM hold taken
  out again so INFO0a comes 33 ms early: 34 of 240 `engine_pair_test`
  lines fail without the replay, 0 of 240 with it.
- D-Modem matrix (CT 128): 20 of 21. The miss is `hsf_v92_ulaw`, where the
  HSF calls us and the replay never runs. An alternated A/B of that row
  gave 2 of 3 on each arm: a flake.
- Live, from CT 117 to v90ras (2950) through Asterisk, `ME_MODE=v34`: 2 of
  2 CONNECT 31200 with v90ras's LCP arriving. The replay was skipped on
  both ("no post-JM gap"), as it should be. The quiet stretch we hear is
  75 ms less the round trip, so when it is under the 20 ms the search
  needs, INFO0a also arrives that much after our receiver starts.
- The RasFinder no longer answers on 6311 (receive silent) or 6312 (V.8
  times out), so there is no third-party V.34 answerer for this live.

### Our call modem: one-point preamble and §11.2.2.1.1 recovery (2026-11-28)

**Preamble.** The call modem sent 16 bauds (27 ms) of carrier before
INFO0c, which is Tone B before INFO0c: the answer modem's §11.2.2.2.1
trigger, the mirror of what 07de727e removed from our answerer. Every
duplex role now sends the single point of §10.1.2.3.1. Half-duplex (fax)
keeps 16, for the reason given at 07de727e.

**§11.2.2.1.1 was missing.** Our call modem had no way to notice a missed
INFO0a. Its receiver had no Tone A detector during the INFO0 search, so
after a lost INFO0a it sent Tone B for the rest of the call while the
answer modem waited in Tone A for its reversal. Measured with the JM hold
and the preroll both removed: 34 of 240 `engine_pair_test` lines failed
that way. Now, for the plain duplex call modem:
- The receiver counts Tone A (20 zero bits on a real carrier, outside a
  frame) before INFO0a, and the transmitter repeats INFO0c.
- INFO0c carries bit 28 = 1 once INFO0a is in (the clause's NOTE). It
  leaves the repeat for Tone B on INFO0a with bit 28 set, or on Tone A
  with INFO0a in.
- Waiting for the reversal, a repeated INFO0a gets INFO0c again only while
  the answer modem has *never* shown bit 28 = 1. A Broadcom answerer that
  had acknowledged us still sent one more INFO0a with bit 28 clear, and
  answering it with INFO0c lost 3 of 6 calls: our INFO1c then reported 0
  bps at every symbol rate. With the guard, 6 of 6.
- The first Tone A reversal is confirmed by the next three bits, like the
  answer modem's Tone B reversal: two ones mean a repeated INFO0a's fill.
  The 40 ms to our reversal still runs from the reversal itself.

**Our K56flex answerer only half-answered a repeated INFO0c.** With bit 28
clear it went straight back to Tone A instead of repeating INFO0a, so a
call modem that had missed INFO0a never got one. It now repeats INFO0a,
as the plain answerer has done since a4a5fe2c. The MT5634MU repeat that
branch was written for had bit 28 set and still takes the Tone A path.

`V34_TEST_DROP_INFO0A=N` makes the plain call modem discard its first N
good INFO0a frames. It corrupts two bits, because the single-bit CRC
repair otherwise put a dropped frame back by flipping a bit the CRC does
not cover.

**Results:**
- JM hold and preroll removed, recovery only: 240 of 240 `engine_pair_test`
  lines (34 failed without it).
- `V34_TEST_DROP_INFO0A=1` against our answerer: plain V.34 33600 and
  K56flex 52000 both connect through the recovery (now in fast.list).
- D-Modem, our call modem against vendor answerers (trial rows
  `we_*_v34_ulaw`), with the first INFO0a dropped: HSF 3/3, Agere 3/3,
  Broadcom 6/6, each through the INFO0 retry. The Intel and SmartLink rows
  never offered V.34 with the AT strings tried, and ESS reaches 19200 but
  corrupts data with or without this change, so those rows are not kept.
- D-Modem matrix on the final build: the 21 original rows 21/21, and the
  three new `we_*_v34_ulaw` rows (now in `dmodem_matrix.sh`) 3/3.
- Live, CT 117 to v90ras (2950) through Asterisk, `ME_MODE=v34`: 3 of 3
  CONNECT 31200 with LCP, the third with `V34_TEST_DROP_INFO0A=1`, which
  went through the INFO0 retry.

### ESS as V.34 answer modem: B1 from the scrambler carried on from E (2026-11-28)

`we_ess_v34_ulaw` (our plain V.34 call modem, the ESS answering) reached
data mode and corrupted it: CONNECT 19200 on our side and 14400 on the
ESS's, 85359 octets received for 7340 sent. Our receiver never decoded the
ESS. B1 correlated 0.19-0.28 at every offset, trellis state and
switching-pattern phase, at every symbol rate we retrained to
(3429, 3200, 3000, 2800). The data mode then read white (distance to grid
0.66) at 24-36 dB receive SNR, and the §11.6 renegotiations that followed
did the same. The ESS received our data.

V.34 §10.1.3.1 resets the scrambler (and trellis encoder, differential
encoder and precoder) before B1. The ESS does not: its scrambler runs on
from E, the same thing its V.90 analogue modem does into the upstream B1
(21da3dfa). The descrambler is self-synchronising, so at the end of E our
register is the last 23 scrambled bits received, which is the far end's
scrambler register. `v34_rx_b1_search()` now builds its templates from that
register once, when no reset-state template reaches 0.9 (plain V.34 only;
V.90 keeps `v90_t3_carried_b1()`). From the carried state the ESS's B1
correlates **1.000** at offset 0, often from trellis state 4 (it does not
reset the trellis encoder either), against at most 0.259 from the reset.

**Results:**
- `we_ess_v34_ulaw`, alternated against 815fd52a: 2 of 2 CONNECT 33600
  with data exact both ways, against 0 of 2 (CONNECT 19200, corrupt).
  Every B1 in those calls, the startup's and each renegotiation's, fitted
  at 1.000.
- D-Modem matrix with `we_ess_v34_ulaw` added to it: 25 of 25. The carried
  state was tried only in the ESS row (3 B1s, each 1.000); every other
  row's B1 fitted from the reset state, so their path is unchanged.
- `make test`: 814 of 816. slow.list:67 fails on HEAD too. slow.list:24
  (K56flex against the native HSF) lost upstream octets on one pair: 32000
  here, 42000 in an earlier run today, with training complete and downstream
  exact. That test acquires B1 on the T/3 path, so this search never runs
  in it (no "B1 found" line), and the pairs passed 6 of 6 on rerun. Open:
  an intermittent upstream data miss there, not yet investigated.

### Our CI ran into the answerer's ANSam (2026-11-28)

`we_intel_v34_ulaw` and `we_sl_v34_ulaw` are our plain V.34 call modem
against Intel's and SmartLink's answer modems, at 9600 Hz with no loop, as
D-Modem's own rows run them (`NET=8000:9600`, `INTEL_RATE=9600`; the peers'
AT strings are D-Modem's, `AT+MS=V34` and `AT+MS=34`). Neither connected.
SmartLink logged "Time Out Waiting For CM", and we never decoded a JM
("modulations=none"). Intel answered, but our receiver never decoded its
INFO0a.

Both were our CI. V.8 8.1.1 has the calling modem send CI until it detects
the answer tone. Our ANSam detector needs 550 ms of steady 2100 Hz (or three
450 ms reversal cycles) before it says so, and our CI bursts went on through
that time: the V.25 4.3 hold ended at 3.0 s, and four bursts went out on top
of the answerer's ANSam. With `ME_V8_NO_CI=1` SmartLink connected at 33600,
data exact. It is the same failure the 4.3 hold already avoids for slmodemd,
whose ANSam started under our second burst.

Fix (`v8.c`, `V8_CI_OFF`): no new CI burst starts while the detector's notch
test says 2100 Hz dominates the line (`tone_on`), for at most 2 s, which
returns a tone that never resolves to CI.

**Results:**
- `we_intel_v34_ulaw` and `we_sl_v34_ulaw`: CONNECT 33600, data exact both
  ways (0 of 2 before).
- D-Modem matrix: 25 of 27, with both new rows passing. The misses were
  `hsf_v92_alaw` and `ess_v90_ulaw`, where we are the answer modem, so this
  change cannot reach them. Both are fixed in the next two sections.

### V.92: our CPd went unacknowledged forever (2026-11-28)

`hsf_v92_alaw` hung for 50 s. One of the two HSF V.92 rows also failed in
each of two earlier matrix runs that day. The CPd deadline (below,
2026-11-27) covers a TRN2u that no CPd can be designed from. In this call
the CPd was designed and sent. The HSF sent 22 SUVu with ack = 0, then
nothing we framed, at a steady RMS of 3469. We sent SUVd until it hung up.
§9.6.1.1.3 repeats the CPd only on a received unacknowledged SUVu/CPu, and
none came.

Fix (`modem_engine.c`, `v92_cpd_deadline_expired_locked()`;
`v90_v92_awaiting_cpd_ack()` in `v90.c`): the deadline (5 s plus 5 round
trips) also bounds a CPd that is out and unacknowledged. It counts from
when either wait begins, so repeated CPds and unacknowledged SUVu do not
reset it. It ends in the same §9.5.1.1 retrain without the PCM upstream
offer. HSF V.92: 6 of 6 over three runs (V.34 26400). The new path fired in
one of them and recovered.

### V.90: our Rd waited for a pull that started on a data frame (2026-11-28)

`ess_v90_ulaw` connected and then lost data: 4096 of 6606 octets
downstream. The call then retrained down to 16800, where it read white. ESS opened a §9.6
renegotiation (S of 40 ms, 128T, at 229/1829/3429 Hz) and we logged "Rate
renegotiation requested; starting at the next data frame boundary". No Rd
followed for 4.5 s, until ESS retrained. In a passing run of the same row
the Rd went out at once.

§9.6 starts Rd only on a data frame boundary. The engine checked for one
only at the start of a transmit pull, and only V.92 first ran the mapper on
to the next boundary. A V.90 pull rarely ends on a 6-symbol frame. With
pull sizes whose phase never brought a boundary round, Rd never went out.
Now V.90 runs the mapper to the boundary too, then starts Rd
(`generate_v90_raw_codewords_locked()`). ESS V.90 and V.92 μ-law: 12 of 12
over six runs, and every request sent its Rd (7 requests, 7 Rd).

**D-Modem matrix with all three fixes: 27 of 27**, data exact on every row.
That is the first full sweep that includes the Intel and SmartLink V.34 rows.

**K56flex against the native HSF (slow.list:24), the miss noted above:**
`test_k56flex_rates.py --peer native-hsf` passed 45 of 45 over three runs at
`-j3`. It has shown only under the full suite's load. Still open.

Solved the same day, and it was the test. Under 8 busy-loop processes it failed
1 pair in 30 (58000 ceiling row). The upstream there was 8206 bytes against
8192 sent: the 8192 payload octets, exact, then `\r\nNO CARRIER\r\n`. The carrier
had held the whole 40 s. `k56flex_hsf_pair.py` drained the PTY one last time
only after it had closed the audio socket, which is its own hangup. Under load
the engine's NO CARRIER for that hangup got in ahead of the drain. The last
drain now runs before the socket closes. Under the same load: 45 of 45 over
three runs.

### Our answer modem never re-reversed Tone A (11.2.2.2.2) (2026-11-28)

HSF calling us in plain V.34 (`/root/netdiag/v34_final.sh` on CT 128,
`NET_LOOP=0.45`, delays 1-4): 18 of 20 calls connected, then 39 of 40. Every
failure ended the same way. Our §11.6 got no E: either the data went white
at 33600 and we stepped down, or B1 fell forward to 31200. The §11.5 retrain
that followed then stalled with our transmitter in FIRST_NOT_A. We had sent
the Tone A phase reversal of 11.2.1.2.3, the HSF's Tone B never reversed in
answer, and we waited 89 s until the call was dropped. That was 3 of 3 such
retrains.

§11.2.2.2.2: "If, in 11.2.1.2.4, the answer modem does not detect the Tone B
phase reversal within 2000 ms, the answer modem shall condition its receiver
to detect Tone B and then proceed according to 11.2.1.2.3." So it sends the
reversal again. We already did this for the V.90 analogue modem (V.90
9.2.2.2.2), but not for the plain V.34 answer modem. Now both do (`v34tx.c`,
FIRST_NOT_A). The log line is WARNING level, "reversing Tone A again
(V.34 11.2.2.2.2)".

**Results:**
- The same 40 calls: 40 of 40. Two of them retrained, one after our §11.6
  got no E. In that one FIRST_NOT_A lasted about 2.5 s (the 2000 ms plus a
  round trip), then the HSF reversed and the call reached data. Before, all
  three such retrains stalled.
- Raising the 3429-baud 33600 threshold by the 0.5 dB margin (31.5 to
  32.0 dB) was tried and reverted. The two white-at-33600 calls read
  31.7 dB, but our own clean loopback (`engine_pair_test --fdm-slot 5`,
  fast.list:806) reads 31.4-31.8 dB too and is clean at 33600, so the
  threshold cannot tell them apart. The B1-style refit reads 34.5-35.4 dB
  (31200) in both.
- D-Modem matrix: 26 of 27. The miss was `hsf_v92_ulaw`, the known HSF
  V.92 fallback flake: it retrained twice on the V.90 path, which this
  change does not touch, and the new rule never fired. `make test`: 815 of
  816; slow.list:67 fails on HEAD too.
- Still open: why our §11.6 after a fall-forward or step-down gets no E
  from the HSF (about 1 call in 20). With `ME_V34_SPAN_FLOW_LOG=1` it did
  not reproduce in 28 calls; the logging changes the timing. Found the next
  day, below.

### Our §11.6 receiver took the HSF's TRN for "no TRN" (2026-11-28)

The ~1 in 20 §11.6 with no E from the HSF. Reproduced with
`ME_V34_RENEG_AFTER_MS=600` (an 11.6 600 ms into data, every call) from
`/root/netdiag/v34_rn20.sh` on CT 128, 20 calls at `NET_DELAY` 1 and 2.

The cause was our receiver. 11.6.1.1.1 and 11.6.1.2.2 make TRN optional, so
`v34rx_phase4_trn.c` decides at 512 bauds into PHASE4_TRN whether the peer sent
any. If it decides "no", it starts the MP search on the symbols it has. The
test was the TRN ones-lock score below 80% on symbols cleaner than 20 dB. That
score is cumulative from the first scored symbol, so a receiver that took a
few hundred symbols to converge carries them in it. On 3 of the 20 calls the
HSF's real TRN read 78-79% overall while the recent window read 100% (the new
WARNING line, below). We left TRN for the MP search there on an equalizer half
trained. As initiator we send no TRN of our own (`ME_V34_RENEG_INIT_TRN_MS`
defaults to 0), so the HSF's TRN is the only training we get. One of the 3
then never decoded the HSF's MP: no E, then a §11.5 retrain.

The fix: the "no TRN" verdict also needs the recent window
(`phase4_trn_recent_score`) below 80%. A peer that really sends no TRN still
gets it: MP reads 50-64% in both scores (duplex responder after an initiator
with no TRN: 66% cumulative, 50% recent).

- Before, the same 20 calls: 3 false "no TRN" verdicts, 1 no E, 1 §11.5
  retrain. After: 0, 0, 0, and 20 of 20 connected.
- The verdict is now a WARNING line, "11.6 with no TRN (ones-lock N%, recent
  N%, on N dB symbols at baud N)", so a live log shows it.
- `v34_duplex_test` takes `V34_DUPLEX_RENEG_BY=answer`, for an 11.6 opened by
  the answer modem (v90ras's case). Three such rows are in fast.list. The
  false verdict does not reproduce in loopback: our receiver converges on our
  own TRN inside the first window.
- `make test-fast` 790 of 790. The 11.6 rows, the cleardown rows, the
  no-TRN test hook rows and the V.34 fall-forward pair rows: 33 of 33.

### V.92 against the HSF: retrain when no CPd can be designed (2026-11-27)

**Both HSF V.92 rows pass, by falling back to V.34.** `hsf_v92_ulaw` and
`hsf_v92_alaw` connect 26400 down / 24000 up with data exact both ways, 8 of 8
over `NET_DELAY` 1-4 ms (about 34 s to CONNECT, one call 57 s: below). Before,
0 of 8: every call failed at 53 s.

At our −6 dBm0 ceiling the HSF's TRN2u is chance (above: sigma 600-860 DS0),
so `v90_build_v92_cpd_frame()` designs nothing. §9.6.1.1.2 has us answer each
SUVu with one CPd, and nothing in the clause ends the wait when there is none
to send. So we sent SUVd for about 50 s, receiving the HSF's steady SUVu
(3469 RMS), until it hung up without a retrain of its own. The peer sends
nothing new to design on, so the wait could never end well. §9.5.1.1 lets
either modem retrain at any time.

The fix (`v92_cpd_deadline_expired_locked()`, `modem_engine.c`) starts a
§9.5.1.1 retrain when no CPd has been designable for 5 s after SUVu, plus 5
round trips (`ME_V92_CPD_DEADLINE_MS`, 0 disables). It shares the B1u
deadline's per-call cap of two. That retrain also withdraws the PCM upstream
offer (INFO1d bit 70) at once, without waiting for a second failed PCM
attempt. On the first version, which kept the offer, one call of the matrix
spent its second attempt on the same dead TRN2u and missed its CONNECT
window. On each of the 8 calls the deadline fired exactly once. The HSF then
declines PCM in its next INFO1a, or, in one call (A-law, 2 ms), tries V.90,
fails it on its own −6 dBm0 constellation, Tone A-retrains and then declines.
That call took 57 s, because the HSF also retrained on our §11.6 B1
renegotiation in V.34 (28800 to 26400), a known plain-V.34 item (above).

A retrain cannot lower the power ceiling. §9.5.1.1-.2 omit INFO0, so INFO0d's
bits 33:37 stay what the call declared. A retrain can only give the peer
another try, or its fallback.

None of the other 19 offline rows fired the deadline.

### ESS V.90 carries its scrambler and trellis state into B1 (2026-11-26)

**Fixed in our upstream B1 search (spandsp `v34rx.c`, `v90_t3_carried_b1()`).**
`ess_v90_ulaw` lost octets in about 1 call of 3, short or extra, on every
build. The ESS's B1 matched none of our templates: coarse 5-9% and fit
17-23%, which is chance. Every other peer fits 100%. So every ESS B1 was
placed blind from the 4-point CP′/E (`v90_t3_blind_acquire()`), with the
"+9 symbols" gap measured on the MT5634. The ESS renegotiates (§9.6) 1-4
times a call, and each time B1 was placed blind again. Those placements
sometimes decoded white (49% ones) until LAPM's N400 ran out, and the call
lost its tail.

V.34 §10.1.3.1 resets the scrambler, trellis encoder, differential encoder
and precoder before B1. The ESS resets none of the first two:

- **Scrambler.** It runs on from CP′/E. The 4-point CP′/E is differentially
  coded (§10.1.3.3: I_n = Z_n − Z_{n−1} mod 4, rotated clockwise). So the
  quadrant step between two of our decisions is the pair of scrambled bits,
  whatever the carrier phase. The last twelve symbols give the 23-bit
  register (clause 7). A template seeded with it fits the ESS's B1 100.0%
  (coarse 93-99.8%), starting the symbol after the last 4-point symbol.
- **Trellis encoder.** At start-up it is in state 0. After a renegotiation
  it carries state 4 on from the data mode before. The right scrambler
  state with trellis state 0 scores 47-58% coarse; with state 4 it scores
  93.7-99.8%, and the fit is 100.0%.

The search now reads that state, as if the 4-point signal ended anywhere
from three symbols before to eight after where it was found, in either
sense of rotation. It keeps the best coarse score (a wrong state scores
5-9%), tries the 16 trellis states when that score is under 90%, and fits
the winner. The spec's own reset state is one of the candidates. If the
fit is 0.95 or better, B1 commits through the normal template path,
including the out-of-sample check. Otherwise the blind placement goes on as
before. `ME_V90_T3_NO_CARRIED_B1=1` turns it off.

A second defect showed once B1 was exact. After a renegotiation the search
is anchored on CP′ and looks for the end of the 4-point signal in whatever
has arrived. The ESS is still repeating CP (ack=0) there until our MP
reaches it. The 4-point placement found no end, marked itself tried, and
every later window ran only the templates, which cannot fit this peer. The
§9.6 renegotiation then timed out ("no E within 56000 symbols") and the
call retrained, with CP′/E and B1 sitting in the ring. A 4-point signal
that runs off the end of what has arrived now counts as not yet ended
(`V90_T3_BLIND_OPEN_END`), and the next window looks again. That retry
needs the reset candidate. Once the 4-point placement succeeds, the
CP′-anchored search skips the templates. Without the reset candidate, our
own analogue role's fall-forward (`engine_pair_test` with
`ME_V90_UPSTREAM_TEST_FIRST_BPS=19200`) got a blind B1 after its
renegotiation, and its V.42 failed 3 of 3. Before the retry, a template had
found that B1 in a later window.

Results: `ess_v90_ulaw`, arms alternated against 52ccd4d0, 8 calls each.
- New build: 8 of 8. 17 of 19 B1s fitted exactly (fit=100.0%), and no §9.6
  timeout or retrain.
- 52ccd4d0: 7 of 8. All 20 B1s were blind (fit=0.0%), with 4 §9.6
  timeouts or retrains.

Over the four A/Bs the old build passed 15 of 20. The build with the
trellis search has passed 14 of 14 (including 6 runs of an earlier gate).

Our switch to MNP in one earlier failing call came from this too. A blind
B1 on the wrong frame phase decoded junk for ten sweep steps, and an "LR"
arrived after V.42 detection had already succeeded. The ESS then really did
complete MNP, and later received its own data back.

That "echo" never crossed the line. It is the ESS in command state, echoing
its DTE's characters (E1) after its own MNP link has failed. Four failing
`ess_v90_ulaw` runs on CT 128 (`fb/carry1`, `fb/abess_spec_8`,
`fb/ess_p3fix_1`, `dmi/frmat`) all show the same thing when the ESS's received
stream (`gotA`) is matched against both directions' data:
- `gotA` first holds our data in order: 3858, 3858, 2618 and 6239 octets.
- After that it holds the ESS's own transmit stream (`wantB`), unchanged and
  complete to the last octet. It starts mid-stream, at octet 1903, 1903, 1964
  and 4476.
- A single `\r\nOK\r\n` sits inside that copy, 810-1005 octets in. At the
  DTE's pace of 389 octets per 0.5 s, that is 1.0-1.3 s after the copy
  starts.
- `gotA` never shows NO CARRIER, so the ESS kept its carrier.

`interop_call` sends no `+++` with `CALLS=1`, and the data contains no `AT`.
We never send LN (mnp.c answers one with LNA and nothing more), and no LD
went out before our own N400 ran out about 12 s later. In every one of the
four, B1 after the §9.6 renegotiation was blind (fit 0.0%, the frame-phase
sweep ran through all 112 steps), so the upstream decoded white. We received
1042-3515 octets, all from before the renegotiation, and acknowledged
nothing after it. The ESS gave up its MNP link, went offline, and its
command-mode echo was graded as received data. So this is the same defect
as the blind B1, now fixed above, not a separate data-path problem. MNP
itself still connects in passing calls on the carried-state build
(`fb/abess_carried_*`).

### The emulated Courier (2026-11-27)

`courier_v34_ulaw` (both sides `ATX3`, so V.8 picks V.90) fails identically with
D-Modem's `half_open8` in our place: Phase 3 completes (open8 logs S after
163 Jd), the Courier sends Tone A, the V.34 retrain never finishes, and
`interop_call` gives up at 62.7 s. D-Modem's `interop_test.cpp` lists V.34 as
not yet working between two emulated Couriers and has no V.90 row for it. Its
Courier rows against `half_open8` are HST, V.32bis, V.22bis and V.FC; we can
run V.32bis and V.22bis. The Courier's S registers pick the modulation:
`ATS34=128S56=224S58=33` for V.32bis, `ATS27=4S56=224S58=33&N3` for V.22bis.
When we call, `interop_call` needs `DIAL=1`, because we answer a bare `ATD`
with ERROR.

**V.32bis: our CA carried no phase reversal.** With the Courier calling, every
call hung at 6.2's tone dialogue: the Courier sent AA (a clean 1800.0 Hz) for
60 s, and we sent AC/CA. Our trace showed AA detected and CA begun at symbol
163. `half_open8`, which sends a plain answer tone, gets AA first and passes.

`v32bis_tx_enter_phase()` set a phase's first symbol to the current index even
when the receive path entered it. The symbol it prepared went out on the next
symbol, and the next refill counted from two, so tone phases entered there
repeated their first state: AC went A, A, C, … and CA went C, C, A, …. After an
odd AC count the line carried A, C, C, C, A, C. That is one stray symbol, not
the reversal 6.1 has the call modem wait for. After an even count the
reversal came one symbol after the counter's start. The phase now starts on
the symbol it is first emitted as, and the AC to CA switch also waits for an
even count of AC symbols sent (6.2). On CT 128 with the Courier calling, 9 of
12 calls connect at 14400 with data exact, over `NET_DELAY` 1-11. The tone
dialogue completes in all 12. The other three never frame the Courier's R2
after its TRN, and then ignore its 7.1 retrain AA until the timeout.

**V.32bis: S found late, at the eye crossing.** The three calls that missed R2
all detected the Courier's S at rx symbol 226, against 77-78 in every passing
call. The Courier sends 6.1's NT probe S and its conditioning S back to back,
one S of about 350T (145 ms on the line, starting as our R1 begins). Our S
acquisition fits 64 symbols to alternating A and B through one complex gain.
In a failing call that fit's residual sat at 0.47-0.50 for 100 symbols while
the S was on the line at steady power. Then the power rose from 20 to 32 and
the residual fell to 0.13 by symbol 224. That is the signature of sampling at
the eye crossing: A and B average to a constant that fits one gain half way,
and the Godard timing loop took about 150 symbols to walk to the eye centre.
6.2 then holds the receiver for MT (124-130T) after detecting S. By the end
of the hold the S was over (residual near 1.0 from symbol 400), so we never
trained and never framed R2.

The S search now also fits the FSE output at the other T/2 phase, which the
V.17 receiver takes between bauds while V.32bis asks for it. If that window
fits and beats the current phase, the receiver processes the next T/2 output
as its baud, moving the sampling point half a symbol, and acquires there.
Arms alternated over `NET_DELAY` 1-8 against fdd95bdb:
- Old build: 31 of 32. The one failure detected S at 226.
- New build: 32 of 32. It moved its phase in 7 calls, and no S came late.
- The final build, with the restart below: 24 of 24.

**V.32bis: a stalled start-up now answers the far end's restart.** After its
R2 went unanswered, the Courier sent AA for 50 s (V.32bis 7.1's retrain tone),
and we sat in our S search. The clause 7 retrain watch ran only once start-up
was complete. The answer modem now also runs it during start-up, once its
tone phase is over, with two guards:
- The tone must measure 0.9 of a pure tone, not 0.7. The Courier's S carries
  0.46 of its power at 1800 Hz, which measures 0.68.
- It must come within 6 dB of the AA heard in the tone phase. In
  `v32bis_duplex_test`'s clause 7 retrains, the call modem's CC dies away as a
  pure 1800 Hz at rms 95, against about 3000 normally, and the unguarded watch
  restarted on that every time.

The call modem does not run this watch through its tone phase. That phase
ends at its second reversal, and the answer modem's AC rightly runs on until
it sees AA stop, past 128T on a long round trip. The RasFinder replay's call
modem took that AC for a restart. Since the next section, the call modem runs
the watch once a rate signal has arrived. `V32BIS_TEST_DROP_FIRST_R=1` (a test hook) ignores the
first R2 to force the stall. With it, two of two calls retrain on the
Courier's AA and connect at 14400 with data exact in 17 s.

### The emulated Courier answering our call (2026-11-27)

`dmodem_matrix.sh` now runs both directions: `courier_v32b_ulaw` and
`courier_v22b_ulaw` have the Courier call, and the `we_` rows have us call
(`DIAL=1`). Four defects were ours.

**V.22bis: we cut our own S1 short.** 6.3.1.1.1 b) has the call modem send S1
for 100 +-3 ms; the Courier then sends its S1 and goes to 2400. We ended the
unscrambled-ones stage on the first symbol that departed from the pattern.
Our own S1 starts while the Courier's ones are still arriving, so one wrong
phase decision ended the stage, and that switched our transmitter to timed
scrambled ones early: our S1 went out 75 ms long. The Courier refused it and
the call came up at 1200, then lost carrier. The stage now ends on 3
departures in the last 8 symbols, and an S1 already being sent completes
before the timed scrambled ones. With that, 16 of 16 calls trained at 2400.

**V.22bis: the Courier's S1 on our eye crossing.** A further run of 40 calls
lost 4 to 1200. In each, our decision samples of the Courier's S1 were 7-20
degrees apart for its whole 60 symbols, not the 80-90 of a passing call, so
the phase-change detector saw a run of 0-degree steps. The Courier's S1
follows its unscrambled ones, a pure tone with no timing in it, so the
sampling phase at S1's start is chance. The answer modem already searched the
other T/2 eye for S1 (the CX93001's case); the call modem now does too,
except while its own eye is in an S1 run. Replaying the receive side of one
call offline reproduces the fault (1200 before, 2400 after, the other eye's
run 61 long); it is the regression fixture
`reference-data/courier-v22bis-caller-s1-eye`. After the fix: 24 of 24 at
2400.

**V.32bis: a multi-rate R3 left us without E.** 6.2 has R3 name the data rate
to use. The Courier's R3 is its R1 again (0x9ff0), every rate both offer. We
took the rate only from a one-rate R3, so we never sent E. The Courier waited,
then retrained with AC. The call modem now picks the fastest rate both sides
offer, as D-Modem's call modem does against Agere's R3.

**V.32bis: the call modem answers a 7.2 retrain during start-up.** With E
missing, the Courier's AC held us 80 s in our S search, which took the AC for
S. The call modem now runs the 7.1 retrain watch during start-up, but only
after a rate signal has arrived, when no AC is left to come except a retrain's.
That avoids the RasFinder replay's long-round-trip AC above. Two guards keep it
off S and off silence:
- The 1800 Hz carrier must be absent, under 0.35 of the 600/3000 Hz lines.
  S alternates A and B a quarter turn apart, so half its power is at 1800 Hz,
  while AC alternates opposite states and has none. In loopback, a clean S
  passed the purity test, and the call modem restarted on the answer modem's
  second S.
- The signal must be above rms 50. The purity test is a ratio, so in
  `v32bis_duplex_test`'s 31 dB hybrid row the rms 3.5 residual, heard while
  the answer modem was silent after R1, read as AC.

**V.32bis: data that goes white now retrains (7.1/7.2).** Once connected, 14
of 108 calls with us calling went white 4-5 s into data and stayed white,
until LAPM gave up (T401 x N400) with the Courier still transmitting. A
retrain at 7 s (`ME_V32BIS_RETRAIN_AFTER_MS`) recovered all 16 tried. 7.1 and
7.2 let either modem retrain on "unsatisfactory signal reception". The data
receiver tracks its decision error against the nearest point, about 0.58 rms
when the decisions are white and 0.16-0.36 on a healthy 14400 call. Above
0.45 rms (power 0.2) for 2 s (4800T, D-Modem's call-modem hold), it retrains,
at most 3 times a call. Results:
- We call: 32 of 32, with 5 calls rescued by a retrain.
- Courier calls (V.32bis and V.22bis), and we call on V.22bis: 8 of 8 each,
  with no false retrains.
- Control: D-Modem's own caller against the Courier passed 6 of 6.

### The emulated Courier on a live SIP call (2026-11-27)

`tools/soak/half_sip_call.py` puts a D-Modem harness (`half_courier` here) on
a real SIP/RTP call from CT 128, with no netsim:
- It feeds the harness's fd 3/4 from a PCMU stream on a local 20 ms clock.
  The only conversion is the standard u-law tables: no gain, no resampling.
- It drives the harness's DTE as `interop_call` does: ATZ, the S-register
  string, then `ATD` once the call is answered (`ATA` with `--answer`).
- Calling, it INVITEs as 2903 (the u-law test account). Answering, it
  registers as 2902 and takes one call.

**The Courier calls v90ras (2950).** Each v90ras line answers into pppd, and
CT 128 has no pppd, so the bridge checks the data at the PPP layer itself:
- every frame's FCS;
- LCP, with the server's multilink options refused, so the link runs plain;
- IPCP, taking 10.254.200.2;
- 20 LCP echoes, then 20 ICMP pings to 10.254.200.1, each with a random
  100-byte payload.

The calls alternated, 5 per modulation: all 10 passed. V.32bis connected at
14400/ARQ in 11.3 s; v90ras logged its start-up complete at 14400 (MT=249).
V.22bis connected at 2400/ARQ in 8.7 s. None retrained, and there were no
bad frames.

One earlier V.32bis call did retrain, during the pings, and then completed:
the Courier sent AA after 120 ms of silence on its line. That silence was the
bridge's own fault. v90ras's RTP log shows its sending evenly paced (largest
gap 20.2 ms), while what it received from the bridge had one 54 ms gap. A
late tick catching up skipped reading the RTP socket and fed the Courier
silence. Fixed: every tick now polls the socket once.

**We call the Courier.** `half_sip_call.py --answer` registers the Courier
as 2902. `tools/soak/wecall_live.sh` runs our modem on CT 117 as 2903 (PCMU,
SIP port 5100) and dials it. After CONNECT each side sends 40 numbered lines,
and each counts the other's exact lines. Launch the bridge with the ssh
command itself in the background: `pct exec` waits for every process it
started, `nohup ... &` included, so a backgrounded bridge inside it held the
caller back until the bridge had unregistered, and Asterisk refused every call
(603, cause 16).

The calls alternated, 5 per modulation, on 669bf72c: all 10 passed. V.32bis
gave CONNECT 14400 (Courier 14400/ARQ after 12.6 s), V.22bis CONNECT 2400
(Courier 2400/ARQ after 11.3 s), 40 of 40 lines both ways, no retrain.

Over all 16 we-call calls, one V.32bis call lost reception about 23.7 s in.
Our modem sent AA (V.32bis 7.1), retrained and finished with every line. The
bearer was clean: our largest received RTP gap was 22.7 ms.

That call's tap reproduces offline, every time: `v90_engine_replay
live-rx.g711 ulaw --fast --dial --sync --at "ATX3;AT+MS=V32B"` loses
reception at 21.8 s (decision error 0.328 for 4818 symbols).

**The cause was our data-mode carrier loop, not the symbol timing.** It took
two wrong turns to find, and both are recorded so they aren't repeated:
- Holding the timing (`V32BIS_TIMING_HOLD=1`) decoded that tap, so the
  Godard timing loop looked guilty. Two ways of quietening the detector each
  held the tap but lost tracking under a clock offset, in netsim A/Bs on CT
  128 (NET_PPM 0/+-100/+-200, arms alternated, 40 calls each):
  - fine trigger 300: 71 loss retrains against 8;
  - a 16-baud average: 45 against 11.
- A decision-directed (Mueller-Muller) timing loop then held the tap and
  cut netsim losses from 21 to 6 in 40. It went live as 0f1be7f3 and was
  rolled back within the hour: 2 of 5 live we-call calls went bad. dd4 lost
  reception twice and got 11 of 40 lines; dd2 got 39 of 40 lines.

The replays of those taps settled it. Pass or fail moved with every
perturbation: the timing loop, holding the timing, holding the carrier, and
turning the echo canceller off each flipped some tap. That is a marginal eye
being knocked over by something else. On dd4 the timing barely moved (within
+-7 steps of 1/640 T over 16800 bauds). Meanwhile the carrier frequency
estimate swung 1800.18 -> 1799.12 Hz in 1200 bauds, and the decision error
rose 0.03 -> 0.18 with it. This path is digital end to end, so the real offset
is fixed and the swing is our loop ringing.

V.32bis trains through its own symbol sink, so V.17's trainer, which narrows
the loop to its tracking gains once trained, never ran. Data kept the
acquisition gains `v17_rx_restart()` sets (i 5000, p 40000). Data now uses
V.17's tracking gains (i 100, p 500000). Results:
- **All three live taps (e1, dd2, dd4) decode** at data-eye rms
  0.155-0.160, against 0.20-0.36 or lost. The result is flat over i 100-1000
  and p 200k-500k.
- **Netsim, alternated, 15 calls per arm and row:** we call, 0 loss
  retrains against 10 (6 calls); the Courier calls, 0 against 0. A
  decision-directed timing loop on top of the fix also gave 0, so it was not
  kept.
- **Frequency offset**, taps shifted offline: at +1 and -3 Hz the new gains
  decode and the old ones lose reception.
  - At +-2, +-4 and +-7 Hz our call modem never completes start-up, under
    either gain set: it stops after "incoming S". V.32bis 2.1 asks for
    +-7 Hz, so this is a separate, pre-existing gap in our S/TRN training.

`reference-data/courier-v32bis-data-carrier-ring` holds e1 and dd4 as
fast-tier fixtures: no reception loss and data-eye rms below 0.22. Under the
old gains e1 loses reception and dd4 runs at 0.296. `V32BIS_DATA_CARRIER=0:0`
restores the old gains.

### Phase 2: our Tone B reversal could miss the wire (2026-11-25)

The HSF rows often failed in Phase 2: no CRC-valid INFO1a, then a retrain.
Six sequential HSF V.90 calls on 221960e2 got INFO1a on the first Phase 2 in
1 of 6, and in 2 of 6 never. In a failing call the HSF is silent through all
of our L1/L2 and our INFO1d. It raises Tone A about 0.35 s after INFO1d has
ended, then holds it while we wait for INFO1a.

That is what §9.2.2.1.7 predicts when the analogue modem has not seen our Tone
B phase reversal. It conditions its receiver for L1/L2 only after detecting
that reversal. The recording shows the reversal was never sent:
- Failing call: the HSF's Tone A reversal is at 7.1311 s. Our Tone B runs
  unreversed until 7.1725 s and goes straight into L1.
- Passing call: our reversal is at 7.1500 s, 42 ms after the HSF's. About
  22 ms of reversed Tone B follows before L1, against the 10 ms §9.2.1.1.6
  asks for.

Both calls log the same transmitter timing (SECOND_B_WAIT 38.3 ms,
SECOND_NOT_B 8.3 ms). The cause is `tx_cc_modulation()`. It keeps
generating the control channel to the end of the `v34_tx()` block (20 ms
here), even after a baud handler has switched the modulator to PCM L1/L2. So
L1 starts at the block boundary:
- If the reversal baud falls early in a block, 10–30 ms of reversed tone goes
  out.
- If it falls within the nine-symbol shaper's delay (about 6.7 ms) of the
  block's end, none does.

The K56flex Tone A reversal (V.34 §11.2.1.2.5) already had the fix: keep the
CC output for (9−1)/2 bauds, then switch to L1 at that exact sample. The V.90
digital modem's SECOND_NOT_B now takes the same path, into PCM L1/L2. On the
wire that was 8.2 ms of reversed Tone B, then L1; the follow-up below makes it
10 ms.

After the fix, on CT 128:
- Sequential HSF V.90 calls get INFO1a on the first Phase 2 in 9 of 9.
- On the full matrix, all three HSF rows do, with three calls in parallel.
- The HSF rows still fail at Phase 4 on the −6 dBm0 constellation (above).
- The matrix stays at 14 of 18, data exact on every connecting row. Rates
  are within run-to-run spread: Intel 49333, SM56 50666, Agere 53333.

Follow-up, same day: the plain V.34 call modem's Tone B reversal
(§11.2.1.1.6) ran through the same SECOND_NOT_B stage and handed over at the
block boundary too. It now takes the same tail. The tail also gained one baud:
- SECOND_NOT_B counts the reversal baud as its first and hands over as its
  sixth starts, so only five reversed bauds came before the shaper's delay.
- Measured to the sample on an engine-pair V.34 tap, the reversed tone was
  8.2 ms with the original tail and is 9.8 ms with the extra baud. The old
  block-end handover gave 13.3 ms on that alignment.
- The reversal instant is unchanged (7.2665 s in both builds).

Verification:
- HSF V.90: 6 of 6 first-Phase-2 INFO1a. Matrix: 14 of 18 again, data exact.
- V.34 duplex symbol-rate matrix (2400-3429, both laws): 12 of 12, error-free.
- The `test-fast` row at 10 dB injected noise (`V34_DUPLEX_NOISE_DB=10`) turned
  out to be a coin flip. There the caller decodes INFO1a only at some delays,
  and any few-ms change in Phase 2 timing moves which ones. Over delays 0-11 it
  passes 4/12 at 58655519, 9/12 with the 8.2 ms tail, and 3/12 with 10 ms. It
  now runs at delay 5, which passes on all three. Why INFO1a was lost at
  10 dB is the next section.
- No usable offline third-party peer for our V.34 *call* role:
  - Against `half_open8` our B1 never correlates at any symbol rate (receive
    SNR about −10 dB) on either build, so both calls fall into retrain loops.
    The old build's CONNECT 19200 carries garbage.
  - `half_smartlink` called with `PROTO_B=ATX3` never completes V.8.

### The INFO receiver missed reversals in noise (2026-11-25)

The 10 dB failures were ours: our caller lost INFO1a to a missed reversal.
The bits it received in INFO1a's window show it:
- At delay 5 it gets fill and sync `1111 01110010` and decodes INFO1a.
- At delay 0 it gets `1111 01110000`. One '1' (a 180° phase change, V.34
  §10.1.2.3.1) never registered, the flywheel supplied a '0', and the sync
  never matched.

`info_rx()` declares a '1' when the phase jumps more than 90° between two
samples. The RRC-shaped turn takes several samples, and in noise its 180° can
split into steps that never exceed 90° in any two. The control channel's
in-band SNR there is far above what DPSK needs, so the loss is the detector's.

The jump is now measured across three samples. The other options failed:

| Variant | 10 dB sweep, delays 0-11 | Other tests |
|---|---|---|
| Two samples (as before) | 3/12–9/12, varying with Phase 2 timing | all pass |
| One-baud phase check at the flywheel's zero decision | 10/12 | broke the `engine_pair` §11.5 retrain: false INFO0 sync codes in the peer's tones |
| Four samples | 10/12 | broke `v56_loopback_test` at 40 dB with a −1 dB echo: echo wobble corrupted a clean INFO0 |
| Three samples (now) | 10/12, INFO1a decoded at all 12 | all pass |

The three-sample results in full:
- 10 dB sweep: delays 2 and 8 still fail, later, at MP.
- `v56_loopback_test` echo case over delays 40–140 at 40 and 25 dB SNR:
  12/12, the same as the old receiver.
- `test-fast` 775/775. V.34 duplex matrix 12/12.
- HSF V.90 first-Phase-2 INFO1a 6/6.
- D-Modem matrix 14 of 18, data exact on every connecting row.

The four-sample build's ESS V.90 data failure did not recur on three samples.
That one run cannot say whether it was the receiver.

### One bit error picked the wrong Phase 4 TRN (2026-11-25)

The remaining 10 dB failures at delays 2 and 8 were also ours. In both, one
receiver read Phase 4 TRN at 4.5–4.8 dB with 66–68% ones, while the other
direction read 11.6–11.9 dB, and MP never decoded.

What it was not:
- **The Phase 4 sampling instant.** Offsets of 0 to 0.75 T/2 changed nothing,
  and neither did suppressing the T/2 flip or keeping the Phase 3 front end.
- **The noise in that direction.** Without any noise on that path, the
  answerer still read 4.8 dB.

The far end's transmitter was the cause. Demodulated offline from the
transmit side, before the channel, our caller's Phase 3 TRN and J read 24 dB,
and its Phase 4 TRN read 7.6 dB with 4th-power coherence 0.36. That
coherence is what a 16-point constellation gives.

J says which TRN constellation the other end will use (V.34 §10.1.3.8), and
both ends use it in Phase 4 (§11.4). Table 18's J(4) = 0x8990 and
J(16) = 0x89B0 differ in one bit, and J repeats every 16 bits. Our J
confirmation needs eight near-exact hits at most four bits apart. Those
eight windows all lie in one J period, so one error on that bit made all
eight read a clean J(16) (dmin 0):
- At delay 2, our caller read J(16).
- At delay 8, our answerer read J(16).

Each then sent 16-point TRN to a receiver expecting 4-point.

The fix (`phase3_j_vote()`) takes the TRN size from the majority of every
near-exact window from one hypothesis and phase:
- **Before the 6000-bit gate.** J has usually been arriving for half a
  second by then. At delay 2 the vote was J(4) 1035 against J(16) 5.
- **After confirmation.** J keeps arriving until the far end hears our S,
  and nothing reads the TRN size before Phase 4.

When J is confirmed is unchanged. An earlier version delayed confirmation
until the vote spanned 96 bits. That moved our S 12 ms later against the
MT5634 3429-baud replay, and the replay diverged (B1 at +17 instead of +8).

Results:
- **10 dB row** (`V34_DUPLEX_NOISE_SEED` 1–8 × delays 0–11): 5/96 failures,
  against 8/96 before. The three wrong-J runs now pass. The other five are
  the same runs before and after. Three of them miss E after MP (§11.4),
  and two never accept any MP; see the next section.
- **J confirmation:** at the same bit count as before at every delay
  checked.
- **`test-fast`:** 777/777, including new rows at delays 2 and 8.

### One noise hit lost E (2026-11-25)

Three of the five remaining 10 dB failures were E (V.34 §11.4.1.1.3 and
§11.4.1.2.3). E is 20 ones, sent once, straight after the last MP'. The
receiver needed all 20 bits to be ones. At 10 dB, one or two symbol errors in
E lost it, and by then the far end had gone on to B1 and data. Its MP' frames
had stopped, so nothing else could end Phase 4. E as received:
- `11111111100111111111` (seed 3, delay 0, our caller).
- `11111111111111111101` (seed 5, delay 0, our answerer).
- `11111111111111110011` (seed 7, delay 10, our answerer).

On the MP frame grid, after a decoded MP', only two things can start: E or
the next repeated MP'. Table 20 fixes MP's first 20 bits: 17 ones, start 0,
type, and reserved 0. They differ from E in two of the ten 4-point symbols.
The receiver now takes E on the grid when the 20 bits are nearer E than that
prefix:
- Counted in symbols, not bits: a noise hit is one symbol and often flips
  both its bits. Counted in bits, an MP0' prefix with its (18,19) symbol hit
  (`0xFFFFB`) was 1 bit from E and 2 from MP, and was taken for E (seed 4,
  delay 5, B1 then −10.7 dB). In symbols it is 1 and 1, and a tie stays with
  the frame parser.
- At most 2 symbol errors, and 2 need a 2-symbol margin.
- Only after the peer's MP' has been decoded. Before it, the peer may still
  be repeating plain MP. One such frame, 3 symbols from its prefix and 2
  from E, was taken for E (seed 2, delay 10).

The B1 search after E looks only forward, so the decision cannot wait for
the bits that follow. Off the grid, and without a decoded MP', E still needs
all 20 ones.

Results:
- **10 dB row** (`V34_DUPLEX_NOISE_SEED` 1–8 × delays 0–11): 2/96 failures,
  against 5/96 before. The three on-grid E's are the only inexact matches
  in the 96 runs.
- **Still failing:** seed 2 delay 10 and seed 7 delay 3. In both, our caller
  never accepts any MP, so it never sends MP'. See the next section.
- **`test-fast`:** 781/781, including rows for seeds 3/0, 5/0, 7/10 and the
  false-E case 4/5.

### Phase 4 had no eye flip left (2026-11-25)

In the last two 10 dB failures, both ends read J(4) correctly (votes 1049–10
and 798–30), and the answerer sent 4-point Phase 4 TRN. Our caller read that
TRN at 51–55% ones and 3.2 dB for all 4800 bauds, so MP never decoded. A
passing neighbour (seed 7, delay 4) read 97–100% ones 0.2 s into TRN.

The front-end reset that conditions Phase 4 puts the symbol instant back to
`baud_half = 0`, whatever Phase 3 chose. The T/2 eye chooser has to find the
eye again, but its per-call cap (`V34_EYE_MAX_FLIPS`, 4) carried over from
Phase 3:
- Seed 7 delay 3: the caller's fourth flip fell on the far end's Phase 4 S,
  leaving none for TRN.
- Seed 2 delay 10: the caller flipped at S and again early in TRN, on eye
  sums carried over from before the reset.

The V.90 CP stage already gets two flips of its own and a fresh window for
the same reason (`v34_force_v90_phase4_cp_rx()`). The plain V.34 front-end
reset now does the same: it reserves two flips and clears the eye sums.

Results:
- **10 dB row** (`V34_DUPLEX_NOISE_SEED` 1–8 × delays 0–11): 0/96 failures,
  against 2/96 before. Both runs read TRN at 11.6–11.7 dB.
- **`test-fast`:** 783/783 with rows for both seeds.

### Agere's own status log

`half_agere`'s `AGERE_DEBUG=1` prints only codec writes, but the library
formats every status event through its exported `StatusParser()`. On CT 128,
`/root/agdbg` builds `half_agdbg`, a copy of the peer that prints them:
`objcopy --weaken-symbol=CodecStatusHandler --add-symbol
AgOrigCSH=.text:0xaf760,function,global` on `agrsm_core.o`, plus a
`CodecStatusHandler()` that calls `StatusParser()`, prints the text as
`AGST <seconds> ...` and calls the original. It is a local diagnostic build,
not a change to D-Modem. Run it as `./half_agdbg` in place of `./half_agere`.
Its log gives Agere's view of every phase: L1/L2 level, SNR, frequency and
timing offsets, the RBS verdict, RTD, `S detected`, `Jd detected`, CPt sent,
R detected and exception codes.

### 3429-baud upstream on by default (2026-11-29)

`ME_V90_UPSTREAM_3429` is now on unless set to 0. This was the maintainer's
call, made after the live A/B above: on v90ras the Agere reached V.90 on its
first attempt 2 of 4 times with it on, against 4 of 4 off, on Phase 3
transmit of ours that was byte-identical in both arms. A failed 3429 attempt
withdraws the offer for the rest of the call (bc8435d8).

- D-Modem matrix with the default: 27 of 27, data exact. Agere V.90, Agere
  V.92 (which runs V.90), Broadcom V.90 and PCTel V.90 took 3429 at 33600 up.
  ESS, Intel, SmartLink and SM56 stayed at 3200 / 31200.
- fast.list: 19 rows that test other things on the 3200 path now pin
  `ME_V90_UPSTREAM_3429=0`, so that path stays covered for peers without
  3429. One row checks the default: our analogue role and digital role meet
  at 3429 / 33600. `make test-fast` 797 of 797.

**Back off by default, the same day.** After the default-on deploy the
live Agere and Broadcom V.90 calls into v90ras both ended in V.34 31200
(HSF V.34 was unaffected). The maintainer asked for the default to go back
off until that is fixed. `ME_V90_UPSTREAM_3429=1` still enables it, and the
fast.list row for 3429 sets it explicitly. Open: why a failed 3429
attempt ends in V.34 rather than V.90 at 3200.

**Why a failed 3429 attempt ends in V.34 (traced 2026-11-29).** It does get
V.90 at 3200 first. The V.34 drop is the peer declining V.90 in its next
INFO1a after the 3200 attempt also fails. Nothing on our side leaves V.90:
no retrain cap fires, and our INFO0d/INFO1d keep offering V.90 throughout.

The two 04891375 deploy calls, from the engine log on CT 117:

| peer | 1st attempt | after its retrain | final |
|---|---|---|---|
| Broadcom | 3429 (a2c baud 5), retrain in Jd (tx_phase 6) | withdrawal fired, INFO1d 3429 row 0, peer chose 3200; Phase 4 reached, then retrain during our MP (tx_phase 15) | peer INFO1a declines V.90 -> V.34 31200, 41.2 s |
| Agere | 3429, retrain in Jd | withdrawal fired, 3200 attempt, retrain in Jd again | peer INFO1a declines V.90 (`rejecting INFO1a ... downstream_code=4`) -> V.34 31200, 34.3 s |

Re-run live on 04891375, 3 rounds with the arms alternated (on = the deployed
default, off = a drop-in `ME_V90_UPSTREAM_3429=0`), one variable. The Agere
side ran `half_agdbg`, so its own status log gives the PCM SNR it read on our
TRN1d per attempt:

| peer | arm | attempts (Agere: symbol rate, SNR on our TRN1d) | final, CONNECT time |
|---|---|---|---|
| Agere | on | 3429 1.2 dB, retrain; 3200 34.4 dB | V.90 50666, 32.4 s |
| Agere | on | 3429 12.1 dB, retrain; 3200 17.1 dB, retrain; 3200 5.6 dB | V.34 31200, 34.3 s |
| Agere | on | 3429 1.2 dB, retrain; 3200 34.4 dB | V.90 50666, 32.4 s |
| Agere | off | 3200 34.4 dB | V.90 50666, 22.4 s (x3) |
| Broadcom | on | 3429 | V.90 46666 (3429/33600 up), 23.0 s; PPP echoes 5/10 |
| Broadcom | on | 3429 retrain; 3200 | V.34 31200, 41.2 s (x2) |
| Broadcom | off | 3200, data-mode retrains | V.90 40000 (28800 up), 50.6 s (x2) |
| Broadcom | off | 3200 | NO CARRIER |

- The Agere's 3429 first attempt failed 3 of 3 on its own PCM SNR check
  (1.2-12.1 dB, Agere exception `40009326`). Its 3200 retry then read 34.4 dB
  and connected (2 of 3), costing 10 s against the knob off, or read 17.1 and
  5.6 dB and it gave up V.90 (1 of 3). Knob off: 3200 at 34.4 dB first time,
  3 of 3. Our TRN1d is byte-identical in both arms (see "Is the Agere loss
  ours?" above). The `half_agdbg` status logs are nearly identical between
  calls of one arm, so treat the per-attempt dB values as one sample each.
- Broadcom's baseline at 3200, without 3429: a retrain during our MP
  (tx_phase 15, the peer repeating CPt) on 2 of 4 knob-off first attempts
  in the earlier A/Bs. When the knob-on 3429 attempt fails and the 3200
  retry hits that same MP retrain, the peer declines V.90. With the knob off
  the same MP retrain happens, but the peer retrains inside V.90 and reaches
  28800 up after 50.6 s. So 3429 adds one failed attempt ahead of an existing
  Broadcom 3200 weakness, and the peer's attempt budget for V.90 runs out.

Conclusion: the withdrawal path does what bc8435d8 intended. The V.34
endings are the peers' own V.90 decline after a second failed PCM attempt.
The live-call cost of the knob is the Agere's 3429 PCM SNR failure on a
sample-exact SIP bearer and Broadcom's 3200 MP retrain, which are not
fixable by the fallback alone.

## V.44 string extensions against emulated peers

On CT 128, D-Modem eceac3b called half_v90modem e86c24e3 over µ-law.
The answerer used `PROTO_B="ATX3;AT+DS44=3;AT+DR=1"`. For the bulk
check, set STREAM=0 and BULK_FILE to the first 32768 bytes of that
revision's modem_engine.c. Each passing call negotiated V.44 P0=3 and
delivered exactly 32768 bytes in **each** direction. The other check
used STREAM=10 with the harness's numbered lines.

| Caller | Data mode | Stream | Bulk |
|---|---|---|---|
| D-Modem open | V.34 | pass | pass |
| SmartLink | V.34 | pass | pass |
| HSF | V.34 | pass | pass |
| Agere | V.34 | pass | pass |
| Broadcom | V.34 | pass | pass |
| Intel | V.34 | pass | pass |
| SM56 | V.34 | no CONNECT | pass |
| SM56 | V.90 | pass | pass |
| PCTel | V.90 | pass | pass |
| ESS | V.34 | link error | link error |

Use the matrix line settings for the corresponding modulation. Open used
NET=9600:8000:ulaw with `ATX3;AT+MS=34;AT+DSZ=0`, SmartLink used the
same settings without +DSZ, and ESS used the 3200/31200 row (3 ms).
SM56 V.34 used NET_LOOP=0.45 and AT+MS=V34. Its V.34 stream control
with V.42bis also failed before CONNECT. PCTel is D-Modem's vendor
emulation, separate from the Windows XP driver under 86Box.

A diagnostic build counted actual transmitted extensions (V.44 §6.3.2,
excluding transparent-mode trials). The passing bulk calls emitted 1782
each on Open, SmartLink, HSF, Agere, Intel and Broadcom, 1792 on PCTel
and 1788 on SM56 V.90. SM56 V.34 failed to connect on that repeat.

ESS passed both checks with `AT+DS44=1` (our encoder active), and failed
both with `AT+DS44=2` (our decoder active). The stream first differed at
byte offset 2979 on our receive side with either P0=2 or P0=3. In the
duplex bulk diagnostic the decoder reached history position 3069 of
3072 and refused a five-byte string with three bytes left (V.44
§§6.4.1, 7.11.4). The cause of the history disagreement remains open.
An RX limit of 32 per string, a negotiated RX history of 6144, and
both together all still failed bulk. The V.42bis control passed bulk.

### ESS V.44 receive limits resolved

CRC-checked V.42 §8.10 XID taps show ESS proposed TX and RX
2048/255/6144 (codewords/string/history). Our response selected
1024/255/3072 in each direction. A capture-only receiver logged the
accepted LAPM payload before decompression and kept collecting past the
first error. The independent Python decoder reproduced the 2979-byte
stream and 3069-byte bulk boundaries. With room for the original proposal
it recovered 14004 stream bytes and all 32768 source bytes exactly.
The stream contained REINIT at history counts 6144 and 6144. In the
source transfer the decoder needed dictionary indices beyond 1023,
with the next free index at 1028 or 1029 before resets. The divergence
is in the limits observed before REINIT (V.44 §§7.4, 7.11.3–4).
These observations do not establish how ESS counts entries internally.

Holding our TX at 1024/255/3072 and both maximum strings at 255,
the first 131072 bytes of modem_engine.c gave these results.

| Our RX codewords/history | Result |
|---|---|
| 2048/3072 | Five-byte string at history position 3069 |
| 1024/6144 | Dictionary insertion at index 1024 |
| 2048/6144 | 131072 bytes exact each way |

The opt-in V.250 §6.6.2 +DS44 offer now uses the last RX pair.
Explicit smaller settings remain available. No decoder limit was relaxed.
The updated ESS build also passed STREAM=24 (13579 and 14393 bytes)
and BULK=65536 in both directions. The 32768-byte source check passed
on all nine peers using SM56 and PCTel V.90 and the other seven V.34.
SM56 V.34 separately failed twice during establishment. These are offline
emulations. Recheck ESS with
`CHECK=1 bash tools/dmodem_matrix.sh "$out" '^ess_v34_v44_ulaw'`.

### SM56 on V.34: a lost precoder and an early §11.6 (2026-12-26)

SM56 into our V.34 answerer connected but got garbled data, or retrained until the
call was lost. Two faults, both ours, both in our own optional §11.6 speed-up:

- *Precoder zeroed.* V.34 10.1.3.9: the coefficients are 0 before the first MP of
  Phase 4, and "If a Type 0 sequence is received, the precoding coefficients are
  unaffected." SM56 sends MP1 with coefficients at startup and MP0 in a
  renegotiation. `start_rate_renegotiation()` clears `last_rx_mp_valid` for its
  own exchange, and `mp_or_mph_baud_init()` took that for a new Phase 4 and zeroed
  them. Our data then went out unprecoded, and SM56 retrained after every §11.6.
  They are now kept while `reneg_active`; startup and an §11.5 retrain still begin
  from 0. Test: `v34_phase4_16pt_test` (`check_reneg_keeps_precoder`, which fails
  without the fix).
- *Asked too early.* The speed-up went out as soon as V.42 detection ended, in the
  middle of XID/SABME. SM56 then gave up on V.42 and connected without it while we
  went on sending LAPM. `v34_fall_forward_check_locked()` now waits for the data
  link to be ready. Lowering the rate does not wait.

`half_sm56` into `half_v90modem`, line delays 0, 25, 40, 55, 70, 90, 115 and 140 ms:

| Build | `AT+MS=V34` | `AT+MS=X2,1` |
|---|---|---|
| Before | 0 of 4 | 0 (no carrier) |
| Speed-up waits for the link, x2 JM fallback | 8 of 8 | 5 of 8 |
| Precoder kept as well | 8 of 8 | 8 of 8 |

Of the last 16 calls, 15 had no retrain, and all 11 speed-ups that were asked for on
those calls were confirmed. The exception is `AT+MS=V34` at 70 ms: it started at
33600 without LAPM, stopped decoding, and settled at 28800 after four retrains with
exact data. Its later speed-up to 31200 still ended in a retrain. Followed up in the
next section.

### 33600 entered data white, and two faults in our §11.6 receiver (2026-12-26)

HSF, and sometimes SM56, into our V.34 answerer at `AT+MS=V34`. Three faults, all ours.

**The data clock loop started at zero.** Of 11 HSF calls that entered data at 33600, 6
decoded nothing (0.65 from the grid), on the wall clock and the media clock alike.
The HSF's clock is about 57 ppm slow. The Mueller-Muller loop learned that from zero,
while the sampling instant walked off the eye. The training phases do not show the
offset, because the taps absorb it, but the carrier does: V.34 5.2 and 5.3 make the
carrier a ratio of the symbol rate, and one crystal makes both. In
`v34_duplex_test` at 3429 baud the trained carrier reads a known offset to within
9 ppm over -100..+100 ppm. `v34_rx_carrier_clock_frequency()` now starts the loop there.

- 38 replays that entered at 33600 (five recordings, 20 start offsets each): 26 white
  before, 0 after.
- Full duplex only. A fax primary channel trains too briefly after a turnaround: with no
  offset the carrier read up to 140 ppm there, and 7 of the 8 3429/33600 turnaround
  rows failed until this was excluded.
- A start at the right frequency then showed the loop ringing with a ~600 symbol period.
  At +60 ppm 31200 went from 24 of 24 loopbacks to 18. Its gain is now 2.5, was 5.0,
  in full duplex.
- Loopback at -60, -25, 0, +25 and +60 ppm, 3429 at 28800/31200/33600 and 3200 at
  31200, both laws, 8 delays: 270 of 320 before, 320 of 320 after.

**The end of the SM56's §11.6 TRN went unseen.** 11.6.1.1.1 and 11.6.1.2.2 bound that TRN
at 2000 ms and set no minimum. The SM56's lasts 2000 to 3500 bauds; we stayed in it for a
start-up's 4800. `phase4_reneg_trn_ended()` leaves once the ones are lost at a good SNR.

**A false MP lock repeated for good.** A 16-of-18 near match inside the HSF's MP1 (its
precoder coefficients) was taken for the preamble. The lock used up the symbols past the
true one, was rejected, and met the same near match 94 bauds later, 30 times running. An
exact preamble cannot occur inside a framed MP (Tables 20 and 21 put a 0 start bit after
every 16 bits), so for three frames after an inexact lock only an exact one counts.

Final build, 35 calls (18 HSF delays, 7 SM56, 2 each of Intel, ESS, Agere, Broadcom and
SmartLink): 35 of 35 with no retrain, 11 of 11 speed-ups confirmed, 8 entries at 33600 all
decoding. Regression recordings: `reference-data/v34-reneg-clock-offset`; each row fails on
the previous build.

Five 10 dB echo rows (one in `fast.list`, four in `slow.list`) expected "MNP connected".
Their caller receives at 12 dB, and its first seconds of data used to be white (0.65, then
0.50 from the grid), so it missed V.42 detection and fell back to MNP. It now decodes from
the start and gets LAPM, which the rows expect instead.

**Open:**

- About 1 SM56 speed-up in 10 still ends in a retrain (5 of 46 on the two builds before
  the last, 0 of 7 on it). We decode one MP0 and send E; the SM56 then breaks off. It
  recovers at the old rate. Not explained.
- One HSF speed-up in the same rounds went to 4800 bauds with no TRN seen (3.2 dB).

### V.92: SUVd that nothing answers had no end (2026-12-26)

`hsf_v92_alaw` failed intermittently: 5 of 50 calls on 69e71202, 19 of 82 on 22885922
(the samples do not show whether the rates differ, and none of the 8 logs kept reached
code that commit changed). In all 8 the HSF's three pairs of CPt decoded, then nothing:
no SUVu and no CPu, at a steady 3467 RMS. This is the third form of the wait in "our CPd
went unacknowledged forever" and "retrain when no CPd can be designed" above. Both
deadlines count from something received or sent after SUVu, so neither started, and we
sent SUVd about 11,900 times until the HSF hung up.

`v90_v92_awaiting_first_suvu()` puts the same deadline (5 s plus 5 round trips) on it,
counted from our first SUVd. 9.6.2.1.2 has the analogue modem answer that one. The
retrain drops the PCM upstream offer, as the other two do. Test: two `fast.list` rows with
the hook `ME_V92_DROP_SUVU=1`, which fail with the deadline disabled.

`hsf_v92_alaw`, 40 calls each, run together: 33 of 40 before, 40 of 40 after. D-Modem
matrix 27 of 27 offline rows.

Why the HSF's TRN2u is sometimes unreadable to us is not explained by this.

## USRobotics 3453: 69 ones, then its transmit ring (2026-12-27)

A 3453C (firmware 2.3.33, emulated by courieremulib; no real one was asked)
called us at V.34 and got `NONE` and damaged data at five of eight line delays
at 28800, and at some at 33600. Its first 8 symbols of B1 were our template's
exactly, at offset 0 from the reset state. The rest was on the grid, elsewhere.
Decoded, it is 69 ones and then the 16-byte ring the DSP transmits from, over
and over until its CPU fills it. When our signal reaches it early enough the
ring holds ones already, and B1 is right.

69 bits are the whole first mapping frame up to 31200, and 6 of its 8 symbols
at 33600 (79 bits). That is below the four frames D-Modem's rule above needs.
Calibrating on 8 symbols alone was not enough: the decisions stayed ten times
further from the grid than with a whole B1.

**Fix.** `b1_complete_from_grid()`: when nothing else fits and the first 6
symbols correlate at 0.98 or more, they place the others on the odd grid, and
those points complete the template. It is refused when they are further than
0.3 from the grid in the mean square (points at random are 0.67).

**Check.** `V34_TEST_SHORT_B1=1` makes our transmitter do the same;
`v34_duplex_test` fails with it at every rate tried without the fix. Rows are in
`tests/fast.list`.
