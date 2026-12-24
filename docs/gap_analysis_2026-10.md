# Open work: what still needs real hardware

**Refreshed 21 December 2026.** This is a review of the topic notes and history
through `ab38ab70`, not a new test run. It replaces the layered October,
18 November and 1 December lists. Those, including the 5 October capability
matrix and its suggested order, are in history (`git show
ab38ab70:docs/gap_analysis_2026-10.md`). The live CPU-per-line measurement is
kept at the end.

Evidence comes in levels, and only the last one counts here:
1. engine-pair or loopback (two copies of our engine);
2. D-Modem (vendors' own DSP code on emulated hardware;
   [dmodem_interop.md](dmodem_interop.md));
3. slmodemd (a foreign implementation, but software);
4. a physical modem or gateway on a wired rig call (tower or CT 117, not this
   Mac's Wi-Fi; see [rig/README.md](../rig/README.md)).

Each item says what has been shown, what is missing, and the call that
would settle it.

## 1. Re-check what shipped on 21 December

`d29e3143` (TX frames sent from their own thread at fixed media-clock instants,
`ME_TX_LEAD_FRAMES=2`, +20 ms constant latency), `736f028b` and `5e3be35c`
(a retrain after V.34/V.90 data that fails, or runs out its training window,
clears down instead of falling to V.22bis) are on `v90ras` and `v90isdn`
([deploy notes](../rig/v90ras/README.md)).

- **Shown:**
  - RasFinder 600 s soak: 6/6 calls held V.90 data with no retrain; the
    largest TX gap was 25.0 ms ([RasFinder note](v90_rasfinder_phase4.md)).
  - Our analogue role into the Diva 7920/7930: V.90 56000/31200, 60/60 pings,
    largest TX gap 21.2 ms.
  - The clear-down path, in engine pairs only (fast.list, V.34 and V.90-digital
    rows).
- **25 December:** both services moved to `441113e6` (LAPM recovery, V.44
  rework). RasFinder 4/4 and four D-Modem PPP callers pass, but with no bulk
  payload to hardware, no LAPM recovery on a live line and no live V.44
  hardware call.
- **Missing:**
  - The Diva cards **dialling into** `v90ras`. On 21 December every
    Diva-originated call (controllers 3, 4, 7 and 8, speech or data, including
    the ISDN call to 2691 that worked on 20 December) ended `NO ANSWER` within
    4-9 s. The PBX captured no SIP from the TopRouter, so the fault is between
    the Diva and the Cisco, before anything of ours runs. Cause found the
    same day: the Cisco's ISDN process had run out of timers
    (`%ISDN-6-NO_TIMER ... timers used 89262`, `%ISDN-1-NOMEMORY ...
    L3_Init_NLCB`), so it could set up no ISDN call in either direction (see
    [rig/v90ras/README.md](../rig/v90ras/README.md)). After a reload (13:42), the Diva dialled `v90ras`
    again: controller 7 V.90 56000/31200, 145/145 pings, no retrain;
    controller 4 lost pings on its own receive side, as controller 3 does.
    The timers leak because of layer-1 flaps on the Cisco's slot-0/2 BRI
    card (BRI0/2/x, controllers 3 and 4): about 105 flaps an hour, each
    leaking one NLCB and about 22 LIF timers, so the pool empties about
    37 h after a reload. Each flap is a 2.5 ms burst in the B channel on a
    whole-second grid, which points to Diva card 1331's clock sync rather
    than the Cisco card. A cable swap between slots 0/1 and 0/2 would
    confirm it.
  - The USB modems, the Courier and the HT802 Apple bench on the new send
    path. (A 2 x V.90 Diva MLPPP bundle passed on it on 21 December.)
  - The clear-down path on a live call. It only fires when a call fails, and
    no live call has failed that way since the fix.

## 2. V.90 digital (the server)

- **Upstream at 3429 baud.**
  - Some analogue modems pick INFO1a upstream code 5 (3429) even though we
    advertise INFO0d bit 40 = 0. The Intel/Conexant serial modem does this.
    Since f2ef2dea (7 October) we treat that INFO1a as invalid unless 3429 is
    offered ([phase 3/4 audit, row 5](v90_phase3_4_spec_audit.md)).
  - That fix has not been re-run against this modem, which left ext 8411 on
    14 November.
  - The opt-in 3429 upstream (`ME_V90_UPSTREAM_3429`; 24000 -> 33600
    offline) lost its live A/B on the Agere and stays off.
- **Diva MLPPP** ([open issues](eicon_mlppp_20261107.md#open-issues)):
  - A retrain whose Tone A reversal we miss never recovers (3/3).
  - A failed retrain has no deadline, so the bundle stalls for 100-140 s.
  - `36a574cd` (V.90 9.2.2.2.2 Tone A re-reversal, 24 November) may cover the
    first. Since `5e3be35c` the second clears down when the training window
    runs out. A 2 x V.90 bundle re-run on 21 December was exact both ways
    (96.0 / 55.0 kbit/s) with no retrain, so neither issue has been seen
    again.
- **Diva 4BRI controller 3** still slips ±1 on 1 s marks, so V.90 soaks on
  that controller fail. Controllers 7 and 8 are clean.
- **Deployed but never verified live on hardware:**
  - post-§9.6 B1 re-acquisition (`60ecf54c`);
  - the Sd round-trip hold (`49a33091`) on the AudioCodes path;
  - DIL repeat-until-S (`809636b2`) rates on peers other than the Diva.

## 3. V.92: no hardware peer has carried it

- **PCM upstream.** This works only against slmodemd (36000 up, 5/5 since
  `9d69c8cf`; retrains since `308c99ab`).
  - The Intel 537EP acknowledges our CPd without a CPu and ends on V.90.
    Since `ccd7b329` we retrain without the PCM-upstream offer.
  - The HSF falls back to V.34 26400 at our -6 dBm0 INFO0d. Keeping -6 dBm0
    was the maintainer's decision.
  - **Missing:** exact payload over PCM upstream from any physical modem. The
    CX93001 is the candidate.
- **Quick Connect / short Phase 1-2** (`AT+PQC`) has run only against
  slmodemd/D-Modem truth captures. The CX93001 is the only V.92 peer known to
  ask for QC2 ([V.8bis scope](v8bis_engine_scope.md)).
- **Modem-on-hold** (`+PMH`, V.92 9.10) has never met a foreign V.92 modem, so
  it stays off by default.
- **V.92 analogue role.** The new analogue controller is linked into the
  server but not wired into the SIP analogue role
  ([v92_full_startup.md](v92_full_startup.md#remaining-limits)). Hardware work
  starts only after that wiring.

## 4. V.34

- **ESS calling us at 3200** (the `v90ras` pin): about half the calls retrain
  once or twice before LAPM. At 3429 it is clean, but that drops the Broadcom
  from 31200 to 26400 ([dmodem_interop.md](dmodem_interop.md)). This is
  D-Modem evidence. A physical ESS-class modem would show whether a real line
  behaves the same.
- **§11.7 cleardown** has been implemented since `cca01923`/`d65c2a8c`, but
  only engine pairs have exercised it. No foreign modem has been seen to
  complete or refuse the zero-rate MP exchange
  ([duplex audit](v34_spec_gap.md)).
- The clause-by-clause qualification list is in
  [v34_spec_gap.md](v34_spec_gap.md). Peer-specific retrain results are in
  [retrain_and_resync.md](retrain_and_resync.md).

## 5. Fax

- **Classes 1, 2.0 and 2.1 against a real fax machine.** Shown so far:
  - local and engine checks;
  - Asterisk SendFAX;
  - a physical MT9234ZBA sending a Class 2.1 page at 33600 to the lab
    receiver. That receiver was an experimental build, so the default
    receiver is not qualified ([fax_class_at.md](fax_class_at.md)).
  - **To settle:** one call each way per class against a stand-alone fax
    machine.
- **V.34 HDX fax.** Pages work both ways with the Diva card only. T.30
  Annex F has been checked only offline
  ([t30_annex_f_v34_fax.md](t30_annex_f_v34_fax.md)).

## 6. Clear channel and ISDN

- CLEAR and V.120 carry PPP live into the Diva (2026-11-11), and V.120 had five
  Q.922 recovery fixes on 8 December that have not been run live since.
- **V.110:** the rig has no permanent V.110 answerer (profile 14 settles on
  HDLC), so V.110 is untested since the temporary `AT&F3` answerer of
  8 October ([clear_channel_v120.md](clear_channel_v120.md)).
- **RFC 4040 CLEARMODE in SDP** has never met a real gateway and is off by
  default.

## 7. Secondary

- **K56flex:** both roles connect against hardware (7910; MT5634MU 44000/46000).
  The 1-13 December client changes (compact CL, retrain after downstream loss,
  LAPM across retrain) have no live call on them yet
  ([k56flex_implementation.md](k56flex_implementation.md)).
- **x2:** real Courier 5/5 at 50666/31200, and A-law in firmware is live. The
  13 December retrain on persistent bank errors (`5129b597`) has not been
  run against the Courier yet.
- **MNP 5:** implemented (`4b6a4bb0`). One V.90/MNP5 call to a USB
  modem held 120 s with every byte verified both ways. Its repeat had one
  inserted byte at offset 313132, so this is bounded, not qualified
  ([v90_hardware_interop.md](v90_hardware_interop.md#first-mnp5-checked-hardware-traffic-not-an-insertion-cure)).
- **Automode:** a V.8-less caller that opens with V.32 AA/AC has never been
  tried from hardware ([nonstandard_modulation_inventory.md](nonstandard_modulation_inventory.md)).
- **Analogue front ends:** the HT802 Apple bench reaches 45333 down only with
  our bench echo canceller, and the Apple's TX bursts are handled by redialling,
  not fixed ([apple_usb_modem_sm56.md](apple_usb_modem_sm56.md)). The HSF path
  is in [hsf_analogue_v90_coupler.md](hsf_analogue_v90_coupler.md#open).
- **Multi-line capacity:** `v90ras` runs 10 lines live, but CPU under many
  simultaneous Phase 4 setups has not been re-measured since the October
  single-call figures below.

## Closed since the October list: don't restart these

- AT configuration: `AT+MS`, strict command-line parsing, stored profiles and a
  classified knob inventory.
- V.32/V.32bis in the engine. V.25/Annex A automode to V.21, V.23,
  Bell 103/212A and V.22/V.22bis.
- Process-per-line multi-line, live as the 10-line `v90ras` MLPPP server.
- `tools/run_tests.py`, which runs every test independently. The
  `k56flex_client_test` x86-64 row was resolved on 6 December.
- RasFinder Phase 4: the peer now connects every call. The minute-boundary
  drops were OPNsense (fixed by moving MP-114 RTP off the router, 20 December),
  and the 38 ms B1 stall was our TX path (`d29e3143`).
- V.90 digital with live data from Win95/Cisco, Diva (both laws), Courier,
  MT5634, MT9234, CX93001, Intel and RasFinder. Courier `x2` on real hardware.
- V.90 analogue role against both Diva cards.
- V.34 to 31200 live (3200 dense path), with §11.5/§11.6 recovery in both
  roles.
- V.92 PCM upstream against slmodemd.
- V.91 audit items closed; live against D-Modem.
- Answerer crash after `ATH` (issue #3, `a9350b5b`).

## CPU per line, measured live (2026-10-10)

One live V.90 call against the d-modem/slmodemd rig, from tower: `main` at
175ccb33, `-O2 -g`, `--verbose`, μ-law, `CONNECT 54666` down / 31200 up, 128 s
of bidirectional payload (13429 U-lines, 43141 D-lines). Tower is a Ryzen 7
5700X (8 cores, 16 threads) with other load on it (load average ~3).
`tools/soak/cpu_sampler.py` read every thread's utime+stime from `/proc`
every 0.5 s. Phases are aligned to the server log's wall clock.

| Window | Duration | CPU (% of one core) |
|---|---|---|
| Registered, idle | 49 s | 0.3 |
| V.8 | 6.6 s | 0.5 |
| Phase 2-4 training | 21.1 s | 29.1 average |
| Data mode, both directions | 128 s | 6.6 (6.3 in the steady 100 s) |

- **The real-time work is cheap.** The engine runs in pjmedia's `clock`
  thread, at 5-6% through training and data and 10% at its peak.
- **The one burst is the strict live CP worker** (`v90_cp_live_worker`,
  `modem_engine.c`). It runs at ~98% of a core for the ~3.5 s between TRN2d
  and the first valid data-mode CP, about 4.3 CPU-s per call. Each attempt
  re-demodulated everything from 8 s before Ri to the newest sample (about
  10 s, and growing) at 16 timings, and on alternate attempts the
  classifier searched it again for CPt. A new attempt starts 320 samples
  (40 ms) after the last one finishes, so the thread never idles. It is a
  separate thread, so the media clock was not starved on this call.
- **Rough capacity.** At 6.3% a line in data mode, about 15 lines per core
  are steady-state. Call setup costs about 6 CPU-s, 4.3 of them in the CP
  worker. That only matters when many calls reach Phase 4 together.
- **Caveats.** This is one call, with verbose logging included, on a shared
  host. The Ja worker (Phase 3) was ~5% and is not a factor.

### Bounding the CP worker's search (same day)

`v90_cp_live_recover()` now searches at most the newest 5 s
(`V90_CP_LIVE_SEARCH_WINDOW`). That is enough for 13 periods of the
largest Table 14 frame at 2400 baud, the most the repeated-copy vote reads.
The peer repeats CPt and CP until our response (V.90 9.4.2.1-9.4.2.4), so
every frame falls wholly inside some attempt's window. Separately, the
first-CPt decoder now checks the 18-bit frame sync after 9 symbols. It used
to descramble the full 894-symbol frame at every symbol offset first. The
bits are identical; it was the worker's dominant cost.

- **Offline equivalence.** 20 earlier live recordings, 1040 snapshots across
  Phase 4, old against new. 923 agree byte for byte. All 117 differences are
  the old code returning a CPt or CP' that had ended more than 5 s
  (40240-40822 samples) before the snapshot. Each frame is still found at
  the same first snapshot. The early-sync change alone is byte-identical,
  `ME_V90_CP_DIAG` trace included. Decode time is 342 s against 92 s.
- **Live A/B.** Six alternated calls against slmodemd, three per arm, all
  `CONNECT 54666` with payload both ways. Ri to DATA is 4.50 s in every
  call. Worker CPU fell from 4.04-4.12 s to 3.24-3.30 s, a 20% cut.
- **Why the cut is only 20%.** Faster attempts mean more of them: 8
  classifier lines per call instead of 2, about four times as many
  attempts, each on fresher audio. The worker still runs flat out until CP
  arrives. Its CPU per call is set by the retry cadence, 40 ms after each
  attempt ends, not by the search. Cutting it further means pacing the
  retries, which trades away detection latency that 9.4.1.1 cares about.
  On this peer the SpanDSP path delivers CP first, so the batch path's
  latency did not decide any of the six calls.
