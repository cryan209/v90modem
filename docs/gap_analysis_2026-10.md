# Open work: reliability and interoperability

## Refresh, 1 December 2026 (read first)

A documentation review against history through `9d787c77`, not a new test
run. Where the 18 November refresh or the 29 October list below disagrees,
this wins. The [README status table](../readme.md#status-1-december-2026) is
the summary; this is the work list.

**New evidence since 18 November.** D-Modem runs other vendors' own soft-modem
DSP code (Agere, Broadcom, ESS, HSF, Intel 537EP, PCTel, SM56, SmartLink, an
emulated Courier) on emulated hardware. It calls our engine offline through
`half_v90modem`, and live over SIP into `v90ras`
([dmodem_interop.md](dmodem_interop.md), [v90ras deploys](../rig/v90ras/README.md)).
That is the vendors' real code, not their chips on a real line.
- Offline matrix: every row passes (27/27 at the last full run).
- Live V.90: 14/14 with PPP on 705e04e7.
- Live V.34: 12/12 with LAPM and PPP on aee37bb4.
- Live V.92 offer: 8/8 on ccd7b329.

**Closed since 18 November:**
- Diva over an A-law route (23 Nov): it was the route's A-mu-A hop, not our
  A-law. 56000 A-law, 600 s soaks on two controllers, no errors or retrains.
- Upstream U0 constraint dropped on noise (705e04e7): ESS "V0 phase lost"
  317 -> 0 in the same live window.
- The Intel 537EP got no LAPM: our ODP detector judged spacing, not
  characters (6bfe0648, V.42 7.2.1.3). Intel V.90/V.92 now 54666 with LAPM,
  12/12 live, and its one-step renegotiation 5 s into data (13b33ae1, "open,
  not power") is gone with it: it followed our V.14 fallback.
- V.34 answerer L2 ended before Tone B (aee37bb4, 11.2.1.2.6): the Broadcom
  read our probe as a 9600 line. Broadcom and Agere now 31200 with no
  startup retrain.
- Our V.34 MP offered the peer's INFO1 projection instead of our ceiling
  (8f09ee82, 10.1.3.9), and JM carried the PCM category without the CM's
  (176e851e, V.8 7.4): Agere and Broadcom failed every V.34 answer.
- MNP establishment lost across a retrain (043d9794, V.42 A.7.1.2/A.7.1.3).
- ESS echo/ping loss: our 2 s renegotiation TRN2d against its rate hunting
  (7f093948, §9.6.1.2.2-.3), live 11/12.
- V.32bis PPP loss on a 20 ms jitter-buffer fill (122f34c7 carrier hold,
  c632dfa9 deaf retrain); every mode now passes inserted 60-500 ms gaps.
- Agere V.34 fallback NO CARRIER: our pre-PP eye window (42901c91), 8/8 live.
  Agere/Broadcom b2 = -65/64 shaping: clamp on by default (33e2069e).
- Intel V.92 with no CPu: we kept repeating an acknowledged CPd. We now stop
  on SUVu' and retrain without the PCM upstream offer (ccd7b329, 9.6.1.1.3),
  so the Intel lands on V.90 at 52000 offline, 3/3.

**Still open (P1/P2):**
- **V.34 duplex recovery qualification:** local `ATH` now exchanges
  zero-rate MP/MP-prime (§11.7) before release. Both engine-pair roles
  transferred exact payload and signalled carrier loss to the remote DTE;
  an unanswered request released without retraining. Foreign-peer
  cleardown remains unqualified ([duplex audit](v34_spec_gap.md)).
- ~~**Agere first-attempt retrain.**~~ Closed 2 December as the peer's own
  behaviour. D-Modem's `half_open8` sends a byte-identical Sd/TRN1d. Over the
  same 24 round trips the Agere gets first-attempt V.90 15/24 against it,
  against 18/24 for us, and final V.90 15/24 against our 21/24. Only Sd timing
  avoids the window, and that is peer-specific (the steer breaks Broadcom and
  Intel live). Our retry already recovers it
  ([dmodem_interop.md](dmodem_interop.md), "The Agere's Sd/Ja window is the
  peer's"). The Phase 4 (tx_phase 15) retrain after a good TRN1d was ours
  and is fixed: the Phase-3 equalizer went back in under CP'/E (Agere CP'
  61 -> 84 of 96, E-only 21 -> 0, retrains 1 -> 0; same doc, 2 December).
- **Live V.92 PCM upstream is untested.** Every live vendor-peer V.92 offer
  settled on V.90 with a V.34 upstream. Only the offline matrix and slmodemd
  exercise PCM upstream. No hardware V.92 peer yet (CX93001 is the candidate).
- **HSF V.92 at our -6 dBm0 INFO0d** falls back to V.34 26400; -12 dBm0
  connects but costs other peers rate. Kept at -6 by decision.
- **ESS calling us at V.34, 3200 baud:** about half the calls retrain once or
  twice before LAPM. 3429 is clean 12/12 but drops the Broadcom from 31200 to
  26400, so the `v90ras` 3200 pin stays.
- **3429-baud V.90 upstream** (41-tap FSE, 24000 -> 33600 offline) is off by
  default: the live A/B lost on the Agere.
- **Still deployed and never live-verified:** post-§9.6 B1 re-acquisition
  (60ecf54c); the Sd round-trip hold (49a33091) on the AudioCodes path; the
  rate A/B for DIL repeat-until-S (809636b2) on peers other than the Diva.
- **Not retried since October:** the Intel/Conexant serial modem that stalled
  after our Jd. Its VG224 port now carries the Courier.
- **K56flex client:** the compact-CL MS and the MP stop on the final record
  (9d787c77) are offline only; no live K56flex call on them yet.
- **V.91:** the old "upstream mask and data-mode renegotiation" item was
  never a V.91 gap. V.91's CP has no rate mask (Table 4 bits 35:101 are
  reserved, set to 0), and a new rate comes only from a retrain (8.4), which
  we do. Every clause in [the audit](v91_conformance_audit.md) has been closed
  since 17 October. D-Modem's V.91 is a foreign peer (23 November: 52000 /
  62666, LAPM + V.42bis, data exact). What a retrain lacked was a lower rate:
  it measured the same DIL and picked the same drn. A repeat receive failure
  now steps our drn down (see the audit's 1 December section). Retrain both
  ways, escape to V.34 both ways and transparent mode (refused, with and
  without bit 41) now pass live against D-Modem
  (`tools/soak/dmodem_v91_call.py`, 2/2 each). Four of our defects were
  fixed to get there. (The V.91 loopback pair's random failures were its
  answerer advertising the WireGuard address; it binds 127.0.0.1 now.)
  Plain V.34 against D-Modem's own pump now passes too (33600 both ways,
  LAPM, 2/2). Its B1 turns to data after 8 mapping frames, and we were
  calibrating on the whole frame; see `dmodem_interop.md`, 1 December.
- **V.92 retrain:** the analogue role now answers Tone B (9.7.2.2) and
  resumes PCM upstream and LAPM. Engine pairs carry 32 KiB exact each way
  across retrains initiated by either modem in both laws, with a separate
  Quick Connect and reversed-call case. Hardware remains unqualified.
  A late rate renegotiation also no longer trips the expired startup B1d
  deadline ([V.92 startup](v92_full_startup.md#analogue-response-to-a-digital-retrain-9722),
  [V.92 9.8](v92_quick_connect.md#late-rate-renegotiation-and-the-startup-b1d-deadline)).

## Refresh, 18 November 2026

A documentation review against history through `6c3a41f7`, not a new test
run. Where the 29 October list below disagrees, this wins:

- **Closed:** x2 on real hardware (Courier 5/5, 50666/31200); MNP5 is
  implemented (4b6a4bb0), not "unimplemented"; V.92 PCM upstream against
  slmodemd 5/5 first attempt at 36000/54666 (9d69c8cf); V.90 analogue role
  against both Diva cards (bb4e1b79, the slips were the TopRouter clock).
- **V.90 digital upstream** (P1) has moved: the `v90ras` server now carries
  live data from Win95/Cisco, Diva, Courier, MT5634 and RasFinder peers.
  Open: Courier-class noisy upstream B1 (shape gate 9ca245ef, watch for false
  accepts), the Intel serial modem stalling after our Jd. (Diva over an A-law
  route failing Phase 4 is closed as of 2026-11-23. It was an A-mu-A hop in the
  Cisco/Asterisk route, fixed by endpoint `6501-bri`. A truthful bit 39 now
  gets 56000 and holds through 600 s soaks; see `docs/v90_analogue_role.md`.)
- **Deployed but never live-verified:** post-§9.6 B1 re-acquisition
  (60ecf54c); the Sd round-trip hold (49a33091) on the AudioCodes path; the
  rate A/B for DIL repeat-until-S (809636b2) on peers other than the Diva.
- **V.92:** slmodemd's retrained V.92 startup now trains (2026-11-23: 250 ms
  Sd + Jp 38969c on retrains; the B1u solve now drops off-model precoder
  targets and an unlocked B1u retrains after 5 s); our analogue role does not answer V.92 retrains; no hardware V.92
  peer yet (CX93001 is the candidate).
- **V.91:** upstream mask and data-mode renegotiation still missing.

## Current backlog (evidence through 29 October 2026)

This is the working list, refreshed from the topic notes and committed history
through `25a482fe`. It is a documentation review, not a new test run or hardware
qualification. The original 5 October assessment is retained below as historical
evidence; its capability matrix, failures and suggested order are **not** the
current backlog. Topic notes also contain superseded investigations: use their
latest applicable results, not an isolated early failure.

The priority is sustained, byte-exact data in both roles, not more modulation
names. CONNECT, engine-pair payload, firmware-emulator payload and physical
hardware payload are different levels of evidence.

### P1: reproducible defects and core interoperability

| Work | Current evidence / limit | Next action and acceptance | Source |
|---|---|---|---|
| **V.90 digital upstream continuity and recovery** | RasFinder hardware reaches DATA, but recent calls lose upstream synchronisation about 2 s in. Early V.90 §9.6 renegotiation is unanswered and falls back to a lengthy retrain, losing the login banner. The old live/replay discrepancy is closed. The 28 October gradient correction has bounded MT9234 hardware payload evidence, but the retained RasFinder discontinuity still reproduces at +27.7 s. Sustained transfers remain unqualified across chipsets. | Reproduce the first discontinuity from taps, check our TX before attributing it to the peer, distinguish tracking failure from a signal change, and validate acquisition/recovery. Require exact bidirectional payload over sustained calls and repeated starts, including renegotiation/retrain. | [recent RasFinder comparison](slmodemd_vs_hardware_20261029.md), [upstream investigation and continuity follow-up](v90_upstream_data_path.md), [MT9234 gradient correction](mt9234_v90_gradient.md), [hardware results](v90_hardware_interop.md) |
| **V.34 Phase-4 S generation and acquisition** | The recent transmit audit identifies the wrong S orientation relative to V.34 §10.1.3.7. Correcting TX alone moves loopback failures because our caller's S/S-bar acquisition is fragile. This is separate from the fixed answer-side J-to-S delay. 29 October (x86-64 rows 136/202/260, which fail at exactly a 250 ms §11.3.1.1.3 caller wait and pass at 225/275): (1) we reverse §11.4.1.1.1. The caller sends J' on S *onset* and arms its junction detector only after J', with the front end reset. The sample-domain watch needs 30 ms and 128T of S is 37 ms at 3429 baud, so S and S-bar are always over by then, and every junction it reports is a chance pattern in TRN data. (2) Fixing that alone (junction found during J, alt=32/32; not landed) only moved which wait failed. The real cause was the Phase 4 TRN absolute slicer: a +45 degree bias put every 4-point TRN symbol on a decision boundary. Against the transmitted TRN a converged eye agreed 100% under one rotation while the scorer read 50%, so the 65% ones-lock was chance. Fixed, together with the carrier-tracking freeze it had been hiding (an 80% TRN lock froze carrier tracking; once the lock was real it froze before the loop settled and DATA went white). 72 duplex rows by 8 delays: macOS 442 -> 461/520, Linux 437 -> 458/520; rows 136/202/260 pass at every caller wait 0-500 ms on Linux (HEAD failed all three at 250). The junction-during-J receiver adds +3/+5 but fails rows 136/260 at a 500 ms wait on both platforms, and changes J' timing to real peers: not landed. | Live A/B of the slicer fix against RasFinder/slmodemd (it changes when Phase 4 stops tracking). Then land the §11.4.1.1.1 junction-during-J receiver once its 500 ms failure is understood and correct the transmitter together; grade payload and acquisition pass rates over `V34_DUPLEX_DELAY` and the caller wait, on both macOS/ARM and Linux/x86-64, both G.711 laws and relevant rates. Retain a regression for the normative S waveform. | [Phase-4 investigation, item 1](slmodemd_vs_hardware_20261029.md#what-this-says-about-us) |
| **V.34 negotiated-option and recovery coverage** | Negotiated symbol rates now reach 3429/33600; that is not the old fixed-3200 blocker. Exact waveform coverage for all shaping/nonlinear/precoder combinations and plain-V.34 recovery remains incomplete. The duplex audit lists V.34 §§11.5–11.7 qualification gaps. | Refresh the clause matrix against current code before implementing old audit items. Exercise caller/answerer retrain, rate renegotiation, zero-rate MP cleardown and deterministic DTE carrier loss, plus directional encoder options. | [duplex clause audit](v34_spec_gap.md), [3429 data](v34_3429_dense_data.md), [retrain/resync](retrain_and_resync.md) |

V.90 digital upstream continuity is the main product-level qualification
gate. The V.34 caller-direction corruption is closed (see Completed below).

### P2: qualification, portability and operation

| Work | What is already demonstrated | Remaining qualification / next action | Source |
|---|---|---|---|
| **V.92 with physical hardware** | slmodemd PCM upstream at 36000 / 53333 downstream, clean for 170 s; Quick Connect in engine tests. The old claim that PCM upstream has never worked is superseded. | Full startup and exact payload with a hardware V.92 peer, then retrain, Quick Connect/short phases and modem-on-hold. slmodemd's retrained PCM-upstream startup is separately open. | [V.92 startup](v92_full_startup.md), [Quick Connect](v92_quick_connect.md), [README status](../readme.md#status-1-december-2026) |
| **Broader hardware coverage** | V.90 analogue caller has Eicon hardware soaks, both laws, LAPM/V.42bis, PPP and exact HTTP. Legacy families have engine-pair payload; V.22bis also has hardware evidence. | Expand peers and networks for V.90 analogue, V.92 analogue and the legacy ladder. V.91/V.110/V.120 need a foreign digital endpoint and byte-exact bearer. Do not infer qualification from two instances of our own engine. | [Eicon soaks](eicon_soak_ppp.md), [hardware procedure](v90_hardware_interop.md), [README status](../readme.md#status-1-december-2026) |
| **Fax upper rate and robustness** | Real Eicon pages in both directions and both laws up to 28800. T.30 Annex F is no longer a missing integration task. | Qualify 33600/class 2.1 on hardware and extend page/turnaround/recovery coverage. Check the later results in the fax notes rather than their early “absent” descriptions. | [Eicon fax results](eicon_v34_fax_20261009.md), [Annex F investigation](t30_annex_f_v34_fax.md), [HDX audit](v34_hdx_conformance_audit.md) |
| **Multi-line deployment and setup load** | `--lines N` provides supervised process-per-line operation; local concurrent payload and a single-line CPU measurement exist. A per-call context rewrite is not a prerequisite for a pool of lines. | Qualify the supervisor behind the rig PBX, including registration/contact limits, restart/recycle, simultaneous training and sustained payload. Re-measure CPU under concurrent setup; the 10 October numbers below are not a current capacity guarantee. | [multi-line](multi_line.md), historical CPU measurement below |
| **Cross-platform test baseline** | `tools/run_tests.py` runs fast/slow lists independently and reports all failures; the old stop-at-first-failure runner blocker is resolved. A fresh clone builds with `make -j` on macOS/ARM and on Debian 12 x86-64 (gcc 12, glibc 2.36; 29 October, a new CT on vmhost). `make test-fast` there: 638/645. Two are the HSF rows (they need the sibling `../cruft` checkout). The other five were V.34 duplex rows (fast.list 136, 180, 190, 202, 260), traced to the Phase 4 TRN slicer in P1 and fixed; `make test-fast` is now 645/645 on macOS and 643/645 on Linux, the two being the HSF rows that need `../cruft`. Row 180's rates are identical on both platforms; the 40 dB A-law row is bounded (`V34_DUPLEX_EXPECT_MAX_RATES`) because its step within the noise band is platform-dependent. | Run the HSF rows on Linux with a `cruft` checkout. Establish clean macOS/ARM and Linux/x86-64 results. The historical K56flex floating-point-margin row was rechecked on 6 December 2026: `k56flex_client_test` passes on Linux x86-64, so the old 86/87 count no longer applies. | [test runner](../tools/run_tests.py), [fast list](../tests/fast.list), [slow list](../tests/slow.list) |

All live PCM qualification requires law-matched, byte-exact G.711. The recent
A↔mu-law-transcoded Diva comparisons are not evidence of a V.90 datapump defect.
Use wired tower calls, alternating A/B arms and one changed variable; retain
both taps and grade only completed runs.

### P3: secondary and experimental work

- **K56flex:** no longer “neither side completes a call”. The client achieved
  52000/31200, LAPM/PPP and zero ping loss against hardware 7910 (4/4 calls
  completing V.8bis in the cited series); the MT5634MU hardware client later
  connected to our server, with the evening Phase-2 fixes yielding 8/8
  connections. Expand sustained, checked duplex payload and impairment/peer
  coverage rather than treating CONNECT as full qualification. See the later
  27–28 October entries in [K56flex](k56flex_implementation.md) and the
  [MT5634MU note](mt5634mu_usb_modem.md).
- **x2:** duplex LAPM against original Courier firmware in an emulator is
  demonstrated; real-hardware qualification remains open
  ([x2](x2_implementation.md)).
- **MNP 5:** compression remains unimplemented; establish a bit-exact reference
  before adding it. MNP 2–4 already has live connections (8/9 in the README
  summary), not merely self-loopback evidence ([MNP](mnp.md)).
- **Analogue USB front ends:** qualify each device/path independently. Recent
  Apple law/forwarding work is bounded evidence, not general V.90/V.92
  analogue hardware qualification ([Apple SM56](apple_usb_modem_sm56.md),
  [HSF coupler](hsf_analogue_v90_coupler.md)).
- **Configuration cleanup:** keep supported controls on the AT interface and
  experimental knobs classified. `AT+MS`, strict option parsing, stored
  profiles and the environment inventory already exist; their implementation
  is not an open product blocker ([AT commands](at_commands.md),
  [environment inventory](env_knobs.md)).

### Completed or superseded: do not restart these from the old list

- AT modulation/rate selection and strict command-line parsing.
- V.32/V.32bis engine integration and legacy V.25/Annex A automode, including
  V.21, V.23 and Bell 103/212A selection.
- Supervised process-per-line multi-line operation.
- Independent test execution with every failure reported.
- T.30 Annex F integration and initial real-hardware fax pages.
- V.90 analogue Eicon data/PPP/HTTP qualification on the measured path.
- Initial V.92 PCM-upstream payload against slmodemd.
- V.34 caller-direction data corruption against slmodemd: our Phase 3 S
  started inside its echo-canceller freeze window; the caller now waits
  250 ms after J (V.34 §11.3.1.1.3), 4/4 calls clean both ways
  ([slmodemd comparison](slmodemd_vs_hardware_20261029.md#slmodemd-as-the-answerer-us-dialling-it)).
  slmodemd answering now completes V.8 without `ME_V8_NO_CI=1` (CI held out of the V.25 4.3 answer-tone window).
- V.34 answer-side J-to-S wait (V.34 §11.3.1.2.6): slmodemd's former 9600
  limitation is fixed by the 250 ms delay.
- V.34 fixed-3200 ceiling: symbol rate is negotiated through 3429; the
  RasFinder B1 switching-pattern alignment was corrected.
- Initial hardware K56flex connections in both client and server roles.
- RTP send gap at V.34 DATA entry (the AudioCodes playout move behind
  RasFinder white-after-B1): the expected-B1 build no longer runs the T/3 CMA
  measurement on the T/2 path, and the B1 search seeds its model once; worst
  gap 26-45 ms -> 22-27 ms live, 19/20 -> 20/20
  ([slmodemd comparison](slmodemd_vs_hardware_20261029.md)).
- Fixed 2026-10-30: our V.34 MP asked the 7910 for 26400 where it carries
  31200.  The TRN reading carried the 127-tap LMS equaliser's tap noise, which
  DATA's B1 fit never sees; the 3429 ask and B1 now read a B1-style refit of
  the TRN tail, live 31200 on 3 of 4 calls
  ([rates](v34_data_mode_rates.md)).  The 7910 still answers no §11.6.

## Historical assessment — 5 October 2026 (with original appended updates)

**Historical only.** The following is preserved to explain the original gaps
and subsequent measurements. References to “today”, “current source”, missing
features and failing tests describe that assessment, not the refreshed tree.
Use the current backlog above to select work.

The target is one softmodem that works in two roles:

- **Voice-modem mode.** The SIP/G.711 bearer behaves like an ordinary phone
  line. We are one of two analogue-style modems and support the usual ladder:
  V.21/Bell 103 up through V.34, plus V.90/V.92 as the *analogue* modem, plus
  fax.
- **PCM server mode.** We are the *digital* modem (V.90/V.92/V.91), answering
  many callers at once.

Everything below was checked against the current source (`SRCS` in `makefile`,
the dispatch in `v8_result_handler()`, `sip_modem.c`) and against the test
suite run on this date. Interop claims come from the dated entries in
`CLAUDE.md` and `docs/`, and are attributed to them.

## 1. Where it stands today (measured)

- **Build.** A fresh Linux clone did not build without three local fixes, all
  committed with this note:
  - `spandsp-master/test-data/itu/tiff-fx/Makefile.in` was gitignored, so
    configure failed. A stub is now force-added.
  - The link lacked `-luuid`; the makefile now adds `pkg-config --libs uuid`.
  - `v34_gardner_test.c` used `uint32_t` without `<stdint.h>`.
- **Build prerequisites.** The readme's apt package list really is required:
  libtiff, libjpeg, alsa, opus, ffmpeg, v4l and uuid.
- **`make test`.** At the time of the first Linux build (October), 86 of the
  87 steps passed, in ~150 s on 4 cores.
  - **Resolved (6 December 2026).** The one failure then was a
    `k56flex_client_test` row ("RC loop + HP + noise, A 32k"; PRIME failed on
    x86-64). That row no longer exists in the test source, and a clean rebuild
    of the K56 objects at HEAD on Debian x86-64 (vmhost CT 128) ends with
    `k56flex_client_test: 0 failures`, as on macOS/ARM.
  - The runner now runs each binary independently (`tools/run_tests.py`), so
    one platform-sensitive row can no longer stop the rest.

## 2. Capability matrix

| Modulation | Engine (live call) | Offline / loopback | Foreign hardware |
|---|---|---|---|
| V.90 digital (server) | yes, default | full Phase 1-4, data | **SmartLink/slmodemd: data mode, LAPM, V.42bis, 52000/31200.** RasFinder: Phase 4 abort (peer never sends CP). USR Courier: retrains after DIL/Jd. |
| V.92 digital | opt-in (`ME_MODE=v92`, `ME_V92_PCM_UPSTREAM`) | startup, 9.8/9.9/9.10/9.11 in harnesses | PCM upstream never validated: the slmodemd transmitter for it is malformed, and no other peer has been tried. MH, QC and short phases not proven live. |
| V.91 | yes (V.8 PCM bit) | loopback | none |
| V.90 analogue (client) | yes (`ME_V90_ROLE=analogue`) | yes | Eicon emulator: reaches V.42 detection, then a peer retrain. Over a real loop the codeword receiver has no timing loop. |
| V.92 analogue | wired (`v92a`); **2026-10-11: whole engines reach V.92 data mode against our digital side, payload both ways** (`AT+PIG=0`) | ideal-bearer harness, `engine_pair_test` | stops at Sd-bar timeout over a real loop. Phase 4 audio DATA assertion known-failing in the full `v92_startup_test` audio case. |
| V.34 duplex | yes | 2400-3429 baud, up to 28800, echo, 11.6 | SmartLink: data mode, LAPM. RasFinder: `CONNECT 19200`, held 300 s calls. Intermittent MP'/E; first ask too high. |
| V.34 half-duplex (fax) | probe only (`ME_V34_FAX_PROBE`) | control channel end to end | Canon reaches control-channel data. **T.30 Annex F absent.** |
| V.32bis / V.32 | **yes** (2026-10-05): V.8 when it is the carrier, V.32bis Annex A automode otherwise, `AT+MS=V32B`/`V32` | clause 6/8 dialogue; `engine_pair_test` engine against engine, both laws | none |
| V.22bis / V.22 | yes (V.8, Annex A automode, pre-V.8 USB1 both roles; `AT+MS=V22B`, `AT+MS=V22` = V.22 at 1200) | SpanDSP; `engine_pair_test` incl. V.22 vs V.22bis and V.8-less peers | HSF loop: V.22bis carried traffic |
| V.21, Bell 103 | **yes, fixed mode** (2026-10-11): `AT+MS=V21` / `B103`, no V.8, circuit 109 qualified per V.21 §8.2.2 (`docs/v21.md`) | `engine_pair_test` both laws, plus a mismatched-family no-connect case | none |
| Bell 212A | **yes, fixed mode** (2026-10-11): `AT+MS=B212`, 2225 Hz answer tone, answerer falls back to Bell 103 (`docs/bell212a.md`) | `bell212a_test` (datapump, bearer delay to 400 ms), `engine_pair_test` | none |
| V.23 | **yes, fixed mode** (2026-10-11): `AT+MS=V23C`, 1200/75, +MS receive bounds pick the direction (`docs/v23.md`) | `engine_pair_test` both laws and both directions | none |
| Fax class 1 / 2.0 (V.17/V.29/V.27ter/V.21) | yes, via T.31 / T.32 | `fax_class_test`, `fax_class2_test` | **none** |
| x2, K56flex | experimental | receive replay | neither completes a call |
| V.42 LAPM / V.42bis / V.44 | yes | yes | LAPM + V.42bis live; V.44 never offered by a peer |
| MNP 2-4 (V.42 Annex A) | yes (2026-10-21, `docs/mnp.md`); MNP 5 absent | `v42_stress_test`, `engine_pair_test` | none |

## 3. Gaps, ranked by what blocks the stated goal

### P0: product and architecture blockers

1. **The engine handles one call per process.**
   - `modem_engine.c` holds its call state in ~327 file-scope statics, and
     `sip_modem.c` tracks a single `g_call_id`/`g_ringing_call`.
   - A second INVITE overwrites the ringing call.
   - A PCM server is, by definition, a pool of lines. Two options:
     - *Cheap:* one process per line (one registration and PTY each) under a
       supervisor that answers and spreads calls across a worker pool.
     - *Proper:* hoist the globals into a per-call `me_ctx_t`. This is
       mechanical but large; 12.8k lines touch them.
   - Do the cheap one first.
2. **Configuration lives in environment variables, not in the modem.**
   - There are 603 distinct `getenv` knobs.
   - The modulation family comes from `ME_MODE`/`--mode`. There is no
     `AT+MS` (modulation selection), and `--mode` does not accept `v22` even
     though `ME_MODE=v22` exists.
   - Unknown command-line flags are silently ignored. For example,
     `--pty` silently becomes `/tmp/modem0`, and
     `docs/v90_hardware_interop.md` still tells people to pass `--pty`.
   - A usable softmodem needs `AT+MS=<mod>,<auto>,<min>,<max>` to drive the V.8
     offer and fallback ladder, S-registers for the few knobs users really
     change, and a hard error on unknown flags.
   - The hundreds of experiment knobs should then become a small set of
     validated defaults.
3. **Linux portability of the test suite.** See section 1. The suite should
   run each binary independently so that one platform-sensitive row does not
   hide the others. Done: `tools/run_tests.py`; `k56flex_client_test` passes on
   x86-64 (6 December 2026).

### P1: voice-modem mode is missing most of the legacy ladder

4. **There is no V.25 / V.32 automode.**
   - A non-V.8 caller goes straight to V.22bis (`V8_STATUS_NON_V8_CALL`), and
     V.8 failure just hangs up.
   - Real answer-side automode sends ANS. With no CM it listens for:
     - V.32 AA
     - V.22 USB1 / V.22bis S1
     - V.21 and Bell 103 marks
     - Bell 212A
   - It then starts the matching datapump.
   - The calling side has the mirror problem: an answerer that sends plain ANS
     with no ANSam gets CM it does not understand.
   - Without this, any pre-1994 modem, and many embedded or industrial ones,
     cannot connect.
5. **V.32bis/V.32 is finished in SpanDSP but not wired.**
   - `v32bis.c` runs the full clause 6 dialogue, the tone phases with measured
     NT/MT, Note 3 echo-canceller training, and clause 8 renegotiation.
   - Its duplex harness passes in `make test`.
   - What is missing is engine integration: a `ME_MOD_V32BIS`, V.8's
     `V8_MOD_V32` bit, V.25 AA/AC detection (item 4), the V.14/V.42 data stack
     and the PTY.
   - This is the biggest coverage win for the least DSP work.
6. **V.21, V.23, Bell 103 and Bell 212A are not wired.**
   - V.21, V.23 and Bell 103 are SpanDSP `fsk.c` presets, about 200 lines of
     engine glue.
   - Bell 212A is V.22's modulation with a different answer tone and no
     guard tone, so it is a small variant on the V.22bis path.
7. **No MNP 5.** MNP 2-4 landed 2026-10-21 (`docs/mnp.md`), against itself
   only; MNP 5 needs a bit-exact reference first.

### P1: PCM server mode only works against one peer family

8. **V.90 digital against non-SmartLink peers.**
   - RasFinder: the peer abandons Phase 4 at TRN2d + 2240 ms and never sends
     CP, although our TRN2d and MP were verified against the text.
     `docs/v90_rasfinder_phase4.md` says to suspect the VG224's
     modem-passthrough path.
   - Courier: Jd is not accepted.
   - These two are the interop work that decides whether "V.90 server" means
     anything beyond slmodemd.
9. **V.90 upstream reliability.**
   - What is still open: busy-start frame-phase acquisition, and recovery
     from an eye collapse.
   - `docs/v90_upstream_data_path.md` carries the current state.
   - The live/replay divergence is now closed, so this can be worked offline.
10. **V.92 digital is unproven live.**
    - PCM upstream needs a peer whose transmitter is not malformed. The
      CX93001 at 6004 is the named candidate.
    - QC / short Phase 1-2 are offline analysers only.
    - Modem-on-hold has never met a real V.92 modem.
11. **V.34 robustness.** All of the following come from the dated
    `CLAUDE.md` entries:
    - The rate is configured, not measured. The first ask is typically
      31200, which goes white.
    - The MP'/E exchange is intermittent.
    - A retrain taken from Phase 4 can deadlock in `FIRST_B_SILENCE`.
    - Phase 4 receive at 2400 baud is weak.
    - Clause 11.7 cleardown is missing entirely; clause 11.6 is the nearest
      neighbour.
    - The 3429/9600 rows still do not train.

### P2: fax

12. **T.30 Annex F (V.34 fax) is absent.**
    - The clause 12 modem layer reaches control-channel data against a real
      Canon, and nothing above it consumes that channel.
    - `docs/t30_annex_f_v34_fax.md` lists exactly what F.3 requires.
13. **Class 1 / 2.0 have no hardware interop at all.** One real
    fax-to-softmodem call in each direction and each class would establish it.

### P3: secondary

14. **x2 and K56flex** are archaeology. Neither completes a call; leave them
    behind their opt-in modes.
15. **Analogue front ends (HSF, Apple SM56).**
    - These show the stack working over real loops, which is what
      voice-modem mode means when the bearer is a physical line.
    - The V.90/V.92 analogue receivers still lack continuous symbol-timing
      tracking. Measured: 163 ppm against the SIP side's clock.
    - The V.92 Phase 3 receiver has no equaliser.

## Progress since this note

- **2026-10-05, items 2, 4 and 5 (mostly) done.**
  - `AT+MS` (V.250 6.4.1) now selects the carrier, automode and rate limits
    for the next call. Unknown command-line flags are an error, and `--mode`
    takes `v22` and `v32`.
  - V.32bis runs in the engine.
  - V.32bis Annex A automode connects pre-V.8 V.32bis and V.22bis modems in
    both roles.
  - `engine_pair_test` grades all of it with two whole engines.
  - Still open from those items: the hundreds of experiment knobs are still
    environment variables.
- **New finding from the same harness.** V.34 engine-against-engine does
  not train: both ends stall in Phase 2's INFO0 exchange. The bare
  `v34_duplex_test` does train, so the fault is in the engine's V.34 path.
  Reproduce with
  `./engine_pair_test --seconds 60 --expect V34 --both-env ME_MODE=v34`.

- **2026-10-11, item 6 (part).** V.21 and Bell 103 run as fixed modes on one
  FSK path. Their carrier detect now follows V.21 §8.2.2: it qualifies on
  the receive channel's tones for 400 ms. Before this, either family
  connected in 20 ms to any energy, including the other family.
  - `--mode` is now validated by the engine's own mode parser. The
    hard-coded list had rejected `v21` and `v110`, which the docs and the
    GUI both used.
  - Still open from item 6: V.23, Bell 212A, and V.25 automode detection
    of FSK callers.
- **2026-10-11, Bell 212A.** It runs on SpanDSP's V.22 datapump; the
  `V22BIS_BELL212A_COMPATIBILITY_MODE` option that SpanDSP had declared but
  never implemented is now implemented. Two things were needed beyond the
  tone:
  - The caller detects the answer tone with the engine's Goertzel qualifier,
    not by demodulating it. Demodulating it dragged the caller's carrier
    21 Hz, and the 200 ms SIP jitter buffer then broke the data every time.
  - Both ends refuse to train on a Bell 103 tone. A constant tone
    descrambles to all ones. The answerer falls back to Bell 103 instead.
  - Still open from item 6: V.23, and V.25 automode detection of FSK and
    212A callers.
- **2026-10-11, V.23.** `AT+MS=V23C` runs mode 2 with the 75 bit/s backward
  channel on the FSK path, with V.23's circuit-109 qualification. As V.250
  6.4.1 describes, the receive bounds choose which end sends 1200; by
  default the answerer does. Item 6 now lacks only V.25 automode detection
  of FSK and 212A callers.
- **2026-10-11, legacy automode (item 4's remainder, and item 6 done).**
  Under +MS automode, a V.8 call that meets a V.8-less V.21, Bell 103/212A
  or V.23 modem moves to that datapump, in either role
  (`docs/legacy_automode.md`). Each peer is recognised by the steady mark
  it sends once the answer tone ends (V.25 3.10).
  - The work found that FSK carrier detect admitted a 2100 Hz answer tone
    as V.23 carrier. It now qualifies on the mark only, as V.21 8.2.1.1 and
    V.23 8.3.1.1 define the response time.

- **2026-10-11, item 1 (cheap option).** `--lines N` runs N lines as N
  worker processes under a supervisor (`docs/multi_line.md`). Each worker has
  its own ports, console, profile file and diagnostic paths, and dead workers
  are restarted. `--recycle` gives each call a fresh process.
  - The "second INVITE overwrites the ringing call" above was already stale:
    a busy line answers 486, and +PCW handles call waiting.
  - Local tests run concurrent calls echoed byte-exact: 3 lines V.22bis,
    4 lines V.34, and 4 lines V.90 at 56000.
  - At 8 lines V.90, one payload fails. It also fails alone on a single
    line: a content-dependent V.90 upstream defect, not the supervisor.
  - Not yet tried behind the rig's Asterisk, which needs `max_contacts` on
    the AOR.

## 4. Original suggested order (historical; superseded above)

1. Build fixes (done with this note). Test runner and the
   `k56flex_client_test` x86-64 failure are both resolved (6 December 2026).
2. AT/configuration layer: `AT+MS`, strict command-line parsing,
   `--mode v22`, and a documented short list of supported knobs.
3. V.25 answer/originate automode plus the V.32bis engine integration. Do
   these together, because automode is what selects V.32bis.
4. FSK family (V.21, V.23, Bell 103) and Bell 212A on the same automode
   detector.
5. Multi-line PCM server via process-per-line, then measure CPU per line.
   `docs/v90_rasfinder_phase4.md` already shows the Ja scanner at ~40x real
   time once, so a per-line budget matters.
6. Interop campaign for the V.90 server (RasFinder, Courier) and V.92 PCM
   upstream (CX93001). Use the existing taps-and-replay method.
7. V.34: measured-SNR rate selection, the 11.7 cleardown, and the Phase 4
   retrain deadlock.
8. T.30 Annex F; real-machine class 1/2 fax tests.

Steps 2-4 are mostly integration of DSP that already exists and is tested.
Steps 6-8 are where the open signal-processing problems are.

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
