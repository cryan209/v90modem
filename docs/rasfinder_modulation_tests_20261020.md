# RasFinder modulation checks, 20 October 2026

**Superseded for current builds by the [22 December re-run](#re-run-on-5e3be35c-21-22-december-2026-8-of-8): V.34, V.32bis, V.32 9600 and V.22bis 8/8 with LAPM, 300 s holds.**

Twelve bounded outbound calls test the current working tree on extensions
6311/6312/6313. V.34 reaches LAPM and the readable MULTITECH login banner
on all three lines at `CONNECT 24000`. V.90 remains inconsistent: one
48,000/21,600 call delivers the banner and holds about 61 seconds, one
45,333/21,600 call decodes white and retrains, and one reaches login only
after V.34 fallback. V.32bis times out training on every line.

This is a current-state hardware check, not a controlled improvement A/B.
The 16 October results in `v90_rasfinder_phase4.md` already reached login
on 15 of 19 V.90 data-mode calls; the 17 October interleaved batch reached
V.90 data on 4/6 current-main calls, with login on three. Today's three
V.90 offers do not demonstrate a higher success rate or establish a
regression. Direct V.34's three 24,000 login results are encouraging
relative to the earlier 16,800 fallback observations, but differ in host,
date and call path.

## Re-run on 5e3be35c, 21-22 December 2026: 8 of 8

Eight 300 s outbound calls from vmhost CT 117 with the deployed `v90ras`
binary (`/root/deploy-5e3be35c`, so the `d29e3143` TX send thread is in),
`tools/soak/rasfinder_call.sh`, accounts 2900/2902, PCMU, two lines at a
time with 90 s between rounds (`rf-20261221m-r{1..4}-631{1,3}-*`). 6312
was left out; it has not answered since 20 December.

| Offer | 6311 | 6313 |
| --- | --- | --- |
| V.34 (`ME_MODE=v34`) | DATA 33600 at +17.3 s, then 31200 | DATA 33600 at +16.8 s, then 31200 |
| V.32bis (`ME_MODE=v32bis`) | 14400 at +13.0 s | 14400 at +12.9 s |
| V.32 9600 (`ME_MODE=v32 ME_V32BIS_MAX_BPS=9600`) | 9600 at +12.9 s | 9600 at +13.0 s |
| V.22bis (`ME_MODE=v22`) | 2400 at +8.0 s | 2400 at +8.0 s |

- Every call reached V.42 LAPM and delivered the `MULTITECH ... login:`
  banner, then stayed in DATA until the harness hung up at +298 s:
  no retrain, no resync, no `NO CARRIER` before the hangup.
- V.34 opens at 33600 now (24000 on 20 October). B1 measures 34.6 dB, so we
  ask for 31200 by §11.6 at +18 s. The peer opens one §11.6 of its own at
  about +41 s, we answer for 31200 at 35.8 dB, and it opens no more in the
  remaining 255 s. On 3 October it opened one every ~22 s. Data-mode SNR
  held 34.7-36.2 dB to the end.
- Largest TX inter-packet gap 20.6-23.4 ms; largest RX gap 29.5-32.4 ms.
  No `TX send late`.
- Only the banner crossed the link (86-87 PTY bytes). This shows the link
  holds for about 280 s of idle LAPM in each modulation, not error-free
  payload or throughput: that needs a login, which the maintainer does.

So the 20 October open rows are closed on this binary: V.32bis now trains
on every line (fixes in [v32bis_compliance_plan.md](v32bis_compliance_plan.md)),
V.32 9600 held 2/2, and V.22bis LAPM 2/2.

## Method and provenance

Tower SSH timed out. Calls instead ran on the wired vmhost CT 117, an
existing rig host, from the isolated `/root/rf-current-20261020` tree.
No other modem server was stopped. The existing `/root/rf-head` tree was
left intact. Four available CPUs supported three concurrent calls, one
per extension, with separate u-law accounts 2901/2902/2903, SIP ports
5090/5092/5094, RTP ports 15000/15100/15200 and PTYs. Each call was allowed
90 seconds after dialling; each round was followed by 90 seconds without
calls before redialling those lines.

The source snapshot is HEAD `3d21a8ff` plus the existing uncommitted tracked
changes. `source-manifest.json` hashes every archived input;
`working-tree.patch` records those existing changes. The isolated build
used vendored pjproject and SpanDSP, `make -j4 CC=clang sip_v90_modem`,
with a clean SpanDSP source build to account for private-header changes.
The clang-only selective V.90 acquisition optimization was enabled.
Binary SHA-256:
`11d323aa7ad230236c94719e13195161e3fb900b8cbd013d2782a3a3810a9613`.

The existing `tools/soak/rasfinder_call.sh` drove the calls. `ME_MODE`
selected each power-on offer, PCMU was forced, and V.90 offers used the
previous comparison ceiling `ME_V90_UPSTREAM_MAX_BPS=21600`. Other DSP
switches were left at defaults. The harness uses automatic LAPM XID
compatibility. After a readable login appeared, a separate observer sent
one empty CR and retained any response; it did not submit credentials.
This does not establish an error-free payload transfer or throughput.

## Per-call results

`CONNECT` is the DTE-reported rate; V.90 upstream/downstream rates come
from the startup trace. V.34 MP rates are retained in `results.json`.
Durations use each call's own `[TRACE +Nms]` clock, measured from DATA
entry to the first logged loss/retrain or harness termination, not from
log interleaving across processes.

| Offer | Extension | Result |
| --- | --- | --- |
| V.90 | 6311 | V.34 fallback: 31,200 then 19,200; LAPM + login at 19,200. Peer rate renegotiations at +66.0 s and +88.7 s. Not a V.90 data success. |
| V.90 | 6312 | V.90 DATA at +25.545 s, downstream 45,333 / upstream 21,600. No LAPM/login; receiver reports white output (decision error around 0.61–0.67, bit statistics in the log), peer retrain at +40.104 s. Later V.34 21,600 also fails to sustain data. |
| V.90 | 6313 | V.90 DATA at +27.685 s, downstream 48,000 / upstream 21,600; LAPM + login. No logged resync before harness termination at +88.675 s: about 61 s in DATA. |
| V.34 | 6311 | `CONNECT 24000`, LAPM + login. DATA +14.491 s through termination +88.649 s, about 74 s, no logged decoding loss. |
| V.34 | 6312 | `CONNECT 24000`, LAPM + login, then receiver stops decoding and initiates V.34 §11.6 renegotiation twice. |
| V.34 | 6313 | `CONNECT 24000`, LAPM + login. DATA +17.398 s through termination +88.623 s, about 71 s, no logged decoding loss. |
| V.32bis | 6311 | V.8 selects V.32bis; 60 s TRAINING timeout, NO CARRIER. |
| V.32bis | 6312 | V.8 selects V.32bis; 60 s TRAINING timeout, NO CARRIER. |
| V.32bis | 6313 | Annex A USB1 → Tc → AC path enters V.32bis training; 60 s TRAINING timeout, NO CARRIER. |
| V.22bis | 6311 | `CONNECT 2400`, LAPM + login. Training complete +10.099 s, termination +88.606 s: about 79 s with no logged carrier loss after training. |
| V.22bis | 6312 | `CONNECT 2400`, LAPM + login. Training complete +8.179 s, termination +88.710 s: about 81 s with no logged carrier loss after training. |
| V.22bis | 6313 | Physical training complete at 2400, V.42 detection succeeds, but LAPM never connects; disconnect at +39.128 s with NO CARRIER and no banner. |

## Bearer checks and limits

All 12 calls use RTP payload type 0 (PCMU). Across 46,668 received and
47,579 transmitted packets, the local traces contain zero sequence gaps
and zero timestamp discontinuities. There are no logged slow media
callbacks at the default logging threshold. Maximum observed RX packet
spacing is 30.20 ms; maximum TX spacing is 49.98 ms on the failed V.90/6312
call. That spacing is an observation, not proof of causation. These local
traces do not show packets lost downstream of our transmit tap. No bulk
payload, BER or throughput test was performed.

The failed V.90/6312 call advertised LAPM in V.8, started V.42 detection,
then timed out to buffered V.14 and delivered unreadable bytes. This is
not merely a binary login banner: the receiver's own symbol measurements
also report white output. Its subsequent restart follows the existing
V.90 §9.5 / V.34 §11.5 recovery path. These measurements do not isolate
which component caused the initial bad decode. Check our own transmit tap
before attributing it to the RasFinder or gateway.

Evidence is retained locally under
`reference-data/artifacts/rf-modulation-20261020/`: per-call `run.json`,
server log, PTY bytes, raw G.711 taps, RTP traces and interaction metadata;
aggregate `results.json`; source manifest and patch; source archive;
tested binary and build log; runner, observer and analysis scripts.
The remote originals are under
`/root/rf-current-20261020/artifacts/rf-20261020/` in CT 117.
These are retained hardware evidence, not new regression-test fixtures.
