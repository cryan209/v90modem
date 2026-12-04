# Eicon sustained transfers and PPP

The answerer source is now preserved in `tools/eicon/bri_test_answerer.py`,
with its shared binary test in `tools/eicon/stream_test.py`. Install both
beside each other in `/usr/local/sbin` on eicon420. The existing service and
four-channel configuration continue to apply. Menu options 1–5 and Q retain
their existing meanings; option 6 selects timed binary traffic and option 7
starts an explicit PPP session.

Run from the LAN on Tower. The Mac WireGuard path has independently measured
RTP loss and is unsuitable for grading hardware performance. The current
isolated modem build is `/tmp/eicon-current-20261008` in `v90modem-sip`.
Only one caller may use SIP port 5078 / RTP port 14600 at a time.

```sh
python3 tools/eicon_soak_test.py artifacts/soak-v90-ulaw --mode v90 --law ulaw
```

Defaults are 610 seconds download, 610 seconds upload, then 310 seconds
simultaneous download/upload, on one call. Success requires both endpoints
agree on byte counts, zero sequence/CRC/exact-payload errors, and at least
600 seconds of received traffic for the one-direction tests or 300 seconds
in **both** directions for the simultaneous test. Startup and end-marker waiting
are excluded from the receive span; queued payload drain counts as received
traffic. Every frame carries 1024 bytes
from SHAKE256 of the direction and sequence, preventing V.42bis from turning
a repetitive text test into a misleading throughput result. Frames and
end markers are handled independently in each direction with bounded
application buffering. A timeout or dropped carrier fails the run.

Per-direction progress is saved every 30 seconds; `summary.json` contains
both endpoints' results. The modem log, DS0 taps and I/O schedule are kept
in the same output directory. Short runs can exercise the protocol with
`--download-seconds 3 --upload-seconds 3 --duplex-seconds 3`, but deliberately
fail the long-run duration requirement. Local framing checks:

```sh
python3 tools/eicon/stream_test_test.py
```

## PPP

PPP belongs above the modem byte stream. The engine must transport its
async HDLC bytes unchanged; it does not need to implement IP or LCP itself.
The menu explicitly hands its connected descriptor to host `pppd`, rather
than guessing from incoming bytes. Both hosts need the Debian `ppp` package,
Linux PPP support and `/dev/ppp`. A Docker caller needs `--cap-add NET_ADMIN`
and `--device /dev/ppp`. The ordinary Tower modem container has neither;
a temporary `eicon-ppp-test` runner supplies them.

```sh
python3 tools/eicon_soak_test.py artifacts/ppp-v90-ulaw --test ppp
```

Option 7 supplies a distinct pair per tty: ttyds1 uses 10.254.91.1/.2,
ttyds2 10.254.92.1/.2, ttyds3 10.254.93.1/.2, ttyds4 10.254.94.1/.2.
The server owns .1; the caller owns .2. The test waits for IPCP then checks
30 ICMP replies with zero loss. `pppd.log` and `ping.log` preserve evidence.
Sessions have a 30-minute limit and LCP echo monitoring. This is an
unauthenticated lab IP link; no default route, proxy ARP or Internet sharing
is configured. PPP compression is disabled to simplify measurement.
The caller hangs up after PPP teardown; the answerer does not inject menu
text into the PPP stream.

Options follow the [PPP project's pppd manual](https://ppp.samba.org/pppd.html).
This PPP session check does not substitute for sustained TCP/IP testing.

## Deployment

Back up the live answerer, install both Python files, syntax-check them and
restart `bri-test-answerer` only when its calls are idle. Install `ppp` with
`apt-get install ppp` on the answerer and PPP runner. The service configuration
remains `/etc/bri-test/config.json`; channel numbering determines the PPP
address pair.

For repeatable test runs, copy `tools/eicon/` and `tools/eicon_soak_test.py`
into the modem build. A second concurrent call must use the other SIP account
(`--law alaw`) and separate `--local-port 5080 --rtp-port 14800`. Snapshotting
a running test container with Docker's default `commit` **pauses it** and
invalidates modem measurements. Use an existing build image, or explicitly
`docker commit --pause=false` while idle; never pause an active media test.

## Live validation, 8 October 2026

PPP completed IPCP and 30/30 ICMP replies with zero loss in both laws,
with normal LCP teardown. Mean RTT was 398.277 ms for PCMA and 389.972 ms
for PCMU. Evidence is in `reference-data/artifacts/eicon-ppp-v90-alaw-20261008/` and
`reference-data/artifacts/eicon-ppp-v90-ulaw-20261008/`.

The first transfer attempt crossed the answerer deployment restart. A second
attempt was invalidated by the Docker snapshot pause and deliberately stopped.
Neither is counted as a sustained-transfer result. The fresh runs are
`reference-data/artifacts/eicon-soak-v90-ulaw-20261008-r3/` and
`reference-data/artifacts/eicon-soak-v90-alaw-20261008/`; both passed all three phases
on one uninterrupted call per law.
Each call lasted about 26 minutes 37 seconds. Every payload frame was checked
exactly, and both ends agreed on all byte counts. Neither modem log records
a retrain; final RTP statistics report zero lost packets in both directions.

| Law | Test | Download bytes | Upload bytes | Download receive span (s) | Upload receive span (s) |
|---|---|---:|---:|---:|---:|
| PCMU | download | 3,315,712 | 0 | 623.06 | 0.00 |
| PCMU | upload | 0 | 2,236,416 | 0.00 | 621.24 |
| PCMU | duplex | 1,505,280 | 1,157,120 | 324.62 | 321.34 |
| PCMA | download | 3,141,632 | 0 | 623.60 | 0.00 |
| PCMA | upload | 0 | 2,236,416 | 0.00 | 621.24 |
| PCMA | duplex | 1,427,456 | 1,157,120 | 325.28 | 321.34 |

Total checked payload: **16,177,152 bytes**, with zero sequence, CRC or
exact-payload errors. Download alone averaged 5.32 kB/s (PCMU) / 5.04 kB/s
(PCMA); upload alone 3.60 kB/s in both. During simultaneous traffic, measured
download was 4.63 / 4.39 kB/s, with upload 3.59 kB/s. Rates use receiver
elapsed time and decimal kB; these are observed payload rates, not raw
negotiated bit rates. The soak and PPP calls negotiated V.90 56000
downstream / 31200 upstream with LAPM and V.42bis.

The local artifacts include the full modem logs, DS0 taps, schedule,
progress and summaries. `reference-data/artifacts/eicon-answerer-soak-20261008.log`
preserves the peer journal; `reference-data/artifacts/eicon-soak-build-20261008.sha256`
identifies the tested modem binary and core sources.

The final source was loaded at an idle interval after all tests. The temporary
PPP runner and snapshot image were removed after copying evidence locally.
The existing Tower modem container remains running. These results establish
the tested V.90 LAN calls and basic PPP sessions; native V.34 long runs and
ten-minute TCP/IP soaks are separate tests.

## HTTP over PPP

The same caller can download and POST an incompressible binary payload:

```sh
python3 tools/eicon_soak_test.py artifacts/http-ppp-ulaw \
  --test ppp --http-bytes 1048576 --law ulaw
```

Start the temporary endpoint on Eicon before dialling:

```sh
python3 tools/eicon/http_test_server.py --bind 10.254.93.1 --port 19890
```

It waits for IPCP to assign the specified address and binds only that PPP
address. For PCMA on ttyds1, use 10.254.91.1. If another channel answers,
use its assigned address from the menu's PPP banner. End the temporary HTTP
server after the test. No LAN or Internet HTTP listener is configured.

The caller disables HTTP proxies, requests `/download/<size>`, checks the
received length and SHA-256, then POSTs the same payload to `/upload` and
checks the server's received length and SHA-256. HTTP status, byte counts,
hashes, elapsed time and payload throughput are saved under `http` in
`summary.json`. The downloaded binary and upload's JSON receipt are also
preserved. The endpoint accepts up to 16 MiB; the CLI's `--http-bytes 0`
default retains the original ping-only PPP test.

This validates HTTP/TCP/IP through the modem PPP link to its peer. External
Internet routing, DNS and HTTPS are separate from this local endpoint test.

### HTTP hardware results, 8 October 2026

Both laws passed one 1 MiB HTTP GET and one 1 MiB POST over the same PPP
session, with status 200, exact byte counts and matching SHA-256 at both
receivers. Payload was incompressible.

| Law | Download seconds | Download kB/s | Upload seconds | Upload kB/s |
|---|---:|---:|---:|---:|
| PCMU | 200.572 | 5.228 | 301.418 | 3.479 |
| PCMA | 200.209 | 5.237 | 301.438 | 3.479 |

Tower route evidence records `ppp1` for 10.254.93.1 and `ppp0` for
10.254.91.1. The HTTP server logs requests from the corresponding PPP client
addresses. Neither HTTP call logs a modem retrain, and final RTP reports
zero packet loss both ways.

Evidence is preserved in `reference-data/artifacts/eicon-http-ppp-v90-ulaw-20261008/` and
`reference-data/artifacts/eicon-http-ppp-v90-alaw-20261008/`, including downloaded binaries,
upload receipts, route records, modem/PPP logs and DS0 taps. The temporary
HTTP listeners and PPP runner were removed after the test.

## Tower LAN throughput profile, 8 October 2026

A controlled PCMU comparison kept the same binary, V.90 56000/31200 call,
LAPM parameters and 90/90/30-second binary probe. The only media setting
changed was fixed RTP prefetch: 200 ms versus 40 ms. The caller can now
select it explicitly with `--jitter-buffer-ms 40`; leaving this flag absent
retains the engine/environment default. The requested setting is saved in
new summaries. `--test probe` grades the selected short receive spans
(with a two-second tolerance), rather than claiming a ten-minute soak.

```sh
V42_STATS=5 python3 tools/eicon_soak_test.py artifacts/lan-perf \
  --test probe --download-seconds 90 --upload-seconds 90 --duplex-seconds 30 \
  --jitter-buffer-ms 40
```

| PCMU binary payload | 200 ms | 40 ms |
|---|---:|---:|
| Download alone | 5,320.5 B/s | 6,444.6 B/s |
| Upload alone | 3,583.8 B/s | 3,590.2 B/s |
| Simultaneous download | 4,673.2 B/s | 6,447.0 B/s |
| Simultaneous upload | 3,566.4 B/s | 3,576.7 B/s |

Both probes passed all exact payload/count checks, with no retrains or
reported RTP loss. The improved download is **92.1% of 56,000/8 B/s**;
simultaneous download also reaches 92.1%. Steady downstream LAPM information
rate rose from 5,425 to 6,572 octets/s. Steady saturated upstream I-frame
acknowledgement RTT fell from 345 to 194 ms, and both arms had zero LAPM
retransmissions. The negotiated window was k=15 and N401=128 in both arms.

The window permits 1,920 information octets outstanding. At roughly 350 ms
round trip it cannot sustain the full 7,000 B/s raw downstream rate. The
latency reduction and matching throughput increase are consistent with that
window limit. The caller's `idle-window` statistic describes its **upstream**
transmitter; it does not directly measure the Eicon's downstream window stalls.
Statistics must be separated by test phase; averages across download,
upload and duplex periods are not continuous-direction throughput.

Evidence: `reference-data/artifacts/eicon-throughput-baseline-20261008/` and
`reference-data/artifacts/eicon-throughput-jb40-20261008/`. This is one call per arm and
shorter than the earlier 26-minute soaks. The 40 ms setting is verified on
the wired Tower LAN path; the engine's general 200 ms default is unchanged.

HTTP confirmation at 40 ms used a 512 KiB GET followed by a 512 KiB POST
on one PCMU PPP call. Both passed exact length and SHA-256 checks. Download
was **6,212.5 B/s in 84.392 s**, versus the earlier 200 ms HTTP result of
5,227.9 B/s (1 MiB). Upload was **3,474.9 B/s in 150.879 s**, essentially
unchanged. HTTP download therefore reached **88.8%** of the raw downstream
rate, close to 90%; it must not be reported as exceeding 90%. The comparison
uses different payload lengths and includes HTTP connection/setup time.
Evidence: `reference-data/artifacts/eicon-http-ppp-jb40-20261008/`.

```sh
python3 tools/eicon_soak_test.py artifacts/lan-http \
  --test ppp --http-bytes 1048576 --jitter-buffer-ms 40
```

## 4 November 2026: vmhost to new BRI spans 7920/7930

Deployed CT117 build `d6859491`, analogue V.90 role, PCMA, reaches
56000 downstream / 31200 upstream on both targets. The answerer is
`bri-new-spans.service` on eicon420 (SSH user `scottcryan`), not
`bri-test-answerer.service`: 7920 uses controller 8 / ttyds14–15 and
7930 controller 7 / ttyds12–13.

Three-minute simultaneous binary attempts receiver-check **891904 downstream
bytes on 7920** and **890880 on 7930**, zero payload errors, with last received
blocks around 197/195 seconds. Answerer progress independently checks
**647168/646144 upstream bytes** through the 180-second checkpoints, zero
errors. Neither duplex call completes its final exchange; these are not
complete duplex passes.

Separate upstream checks do complete with matching sender/receiver totals:

| Target | Receiver-verified upstream bytes | Receive span | Result |
|---|---:|---:|---|
| 7920, unrestricted application writes | 737280 | 204.553 s | 720 blocks, zero sequence/CRC/exact-payload errors; final report received |
| 7930, application paced at 2800 bytes/s | 503808 | 179.594 s | 492 blocks, zero errors; final report received |

An unrestricted 7930 upload checks **726016 bytes**, zero errors, before
carrier loss leaves **11264 queued payload bytes** unconfirmed. Pacing is an
application diagnostic, not a modem/DS0 change or a proven fix. A paced 7920
attempt is invalidated by overlapping scratch-driver cleanup; exclude it.
Do not infer an error-free unrestricted duplex qualification from these
separate upstream successes. End-marker/completion failure remains unresolved.

Provenance on vmhost: `/root/bri-long-20261104.log`,
`/root/bri-upload-20261104.log`, `/root/bri-paced-20261104.log`; modem logs/taps
under `/root/slmx/bri-{long,upload,paced}-20261104/`. These scratch drivers use
the deployed build, not the Mac's pending DSP changes. Receiver observations
come from eicon420's `bri-new-spans` journal. No DSP constants, G.711 processing,
thresholds or defaults changed.

## 6 November 2026: 7920/7930 modulation matrix

Build `1662ce8a` (clean build in a CT117 tmpfs tree), PCMA leg, account 6002,
our modem originating. The 7920/7930 answerers are now pppd bundle members
(`eicon-79x0-*.service`, card init `AT+MS=V90,1`, `require-pap`), not the
`bri-new-spans` echo menu. Grade per call: CONNECT, then an LCP probe
(Configure exchange, then 190-byte Echo-Requests every 0.5 s with the echoed
payload compared byte-exact). Two rounds × five arms × two targets = 20 calls,
alternating targets.

| Arm (`AT+MS`, role) | Card's V.8 offer | Trained | 7920 | 7930 |
|---|---|---|---|---|
| V90,0 analogue | V.34, V.90 | V.90 56000 down / 31200 up | 2/2 | 2/2 |
| V90,0 digital | V.34 only | V.34 24000 | 2/2 | 2/2 |
| V34,0 | V.34 | V.34 | 21600 2/2 | 24000 2/2 |
| V92,0 analogue | V.34, V.90 (no V.92) | V.90 56000/31200 | 2/2 | 2/2 |
| V32B,0 | V.32bis | V.32bis 14400 | 2/2 | 2/2 |

All 20 calls connect, LCP opens, **zero FCS errors**, and 45–47 of 46–48
echoes per call return byte-exact (the missing one is in flight at
hang-up). Every call ends at about 37.5 s after CONNECT. The answerer's pppd
sends `TermReq "Authentication failed"` 30 s after LCP opens, because the probe
does not do PAP. This is the rig's grade limit, not a modem drop.

- **V.90 digital role** cannot run PCM here. The Diva is itself the digital
  end, so its V.8 menu omits V.90 and the call is plain V.34 (V.90 needs one
  analogue end). Our digital role needs an analogue peer.
- **V.92** is not offered by the card; the analogue role falls back to V.90.
- **V.34 on 7920 retrains itself downward, 2/2.** The B1 estimate reads
  30.9 dB as "about 21600", while the same span reads 31.3–32.1 dB as 24000 on
  the V90-digital arm. We cap our TX, ask for 21600 and retrain per §11.5. The
  retrained B1 then reads **20.4 / 22.2 dB** (16800/19200 class), about 10 dB
  worse than before the retrain, and the call stays at 21600. 7930 stayed at
  24000 (31.2–33.3 dB) and did not retrain. Data-mode SNR on these calls reads
  32.7–33.5 dB while the rate estimate still says 24000, so 24000 at ~33 dB
  is itself conservative.

**The "10 dB lower" was a B1 misreading, not the line (same day).** An offline
`v90_engine_replay --dial --sync --echo-ref` of calls 05 and 15 reproduces both
readings exactly. After the retrain, B1 carries a residual carrier of
0.1366 and 0.1106 degrees/symbol (1.21 and 0.98 Hz); every first training reads
under 0.005. Across B1's 128 symbols that ramp alone caps the normalised
correlation at 0.996–0.997, which reads as 20–22 dB. DATA is entered
de-rotated by that same rate and measures 30.3–33.7 dB. The far end is not
off frequency: a z⁴ estimate on the raw tap over 25 s of post-retrain data gives
+0.04 and +0.13 Hz from nominal. The error is our NCO, which sits at 1827.4 Hz
against 1828.6. Fixed: `v34rx_data.c` now reads B1's correlation with the
measured ramp removed, as DATA will see it. On replay the post-retrain readings
become 29.4 / 31.4 dB, and the six first trainings are unchanged. This is a
measurement only.

Three defects remain open, all ours:
1. **Phase 4 S detection misses on half of the entries.** FIXED the same
   day, see below. The eye explanation first recorded here was wrong.
2. **The carrier loop drags while stuck in S.** It tracks TRN symbols against
   S targets for the whole timeout. On first trainings TRN then pulls it back
   to 1828.6. On both retrains (the card's J asks us for 4-point TRN there)
   it stays 1.2 Hz low into MP, where tracking freezes.
3. **The rate rule at 3200 baud** (FIXED the same day: calibrated table, live 26400
   on 12 of 12 with no retrain; see `docs/v34_data_mode_rates.md`) was the uncalibrated (SNR+13)/6. With
   the 1.0 dB margin, 24000 needs B1 >= 31.0 dB, and 7920 reads 30.9 against
   Phase 4 TRN's 32.9. So its first B1 asks for a retrain to 21600 on a line
   DATA decodes at 33 dB (distance to grid 0.036).

**Phase 4 S: we enter after the S has gone (same day).** The receiver's S
was not misread. As caller we enter Phase 4 only after Phase 3 has
confirmed the answerer's S (11.4.1.1: S is answered with J'), and the Phase
4 conditioning reset then costs about 37 bauds before |z| settles. Against
the 7920, Phase 3 confirmed S about 20 ms later than against the 7930 (J
lasted 855 against 835 ms), so the Phase 4 receiver saw only the last
~20 alternating bauds of S-bar before a 16-point TRN, and on a retrain no
alternation at all. The 24-of-32 window can't be met then, and the stage
sat out its 2048-baud timeout (640 ms) while TRN went by. HEAD timed out
the same way on the RasFinder 3429 fixture. `v34rx.c` now also takes TRN
as begun when S/S-bar's +/-90 alternation (10.1.3.7) stops, junction or
not. Two triggers:
- a run of 8 strict alternations has been seen and the last 8 bauds hold at
  most 2 (TRN alternates with probability 1/4);
- 28 of the last 32 bauds carry signal and at most 12 alternated.

Replays (`--dial --sync --echo-ref`) of the eight V.34/V.90-digital calls
went from 4 S timeouts (two first trainings, both retrains) to none, with
hand-over at baud 55–96. Two more first trainings had reported a
"junction" at baud 124 and 154, which falls inside TRN; they now hand over
at 56 and 66. The 7930's junction entries are unchanged.
Loopback `v34_duplex_test` over 26 rows x 8 delays: 206/208 on both builds,
the same two rows failing. The fallback never fires there, because loopback
always finds the junction. Live A/B, 24 calls, HEAD and fix alternated per
round, v34 and v90d against both cards: all 24 connect and pass the LCP
probe. Retrains: HEAD 3 of 12, fix 4 of 12. First B1 means: HEAD 31.43,
fix 31.57 dB. Every retrain is a first B1 of 30.7–31.0 dB against the 31.0
cut-off, i.e. defect 3, and the extra 640 ms is not visible in time to
CONNECT. So the fix is neutral live and removes a timeout. New fast row:
`reference-data/artifacts/eicon7920-p4-late-s-20261106` (14 s of call 03);
it fails on HEAD and passes with the fix.

**B1 on the RasFinder 3429 fixture is luck.** With `--sync`, B1's
normalised correlation reads 1.000 (36 dB) only when Phase 4 S exits
between baud 2016 and 2056. Any other exit, by timeout or by the new rule,
reads 0.999 (27.1–28.2 dB), with TRN SNR flat at 33.3–34.1. HEAD's
2048-baud timeout landed in that window, and the fast row had pinned
"1.000". The row now asserts what it exists for: B1 8 symbols after E,
trellis state 13, correlation >= 0.99. Without `--sync` the same replay
flips between 28 and 36 dB with CPU load, so don't grade B1 on it unsynced.
Defect 2 (carrier drag while stuck in S) now arises only when the fallback
doesn't fire.

A/B provenance: `/root/e79_ab.py`, batch log `/root/e79/ab1.log`, per-call
`/root/e79/ab1/`, server logs in CT 117 `/tmp/e79runs/ab1/`.

Provenance on vmhost: driver `/root/e79_matrix.py` (uses `/root/slm_targets.py`),
batch log `/root/e79/m1.log`, per-call summaries `/root/e79/m1/`, server logs
`/root/e79/m1-ct117-logs.tgz`.

## 6 November 2026: six SIP destinations and PAP/IP boundary

A wired CT117 probe using `/tmp/e79/sip_v90_modem` dialled 7900, 7910,
7920, 7930, 7940 and 7950 with `AT+MS=V90,0`, analogue role. The first
four trained at **31200 bit/s in V.34**, not V.90: the captured 7900 V.8
peer menu offered V.34 only. LCP opened on all four. Exact LCP echoes
returned **21/22, 21/22, 22/22 and 22/23** respectively; PPP FCS errors
were **1, 0, 0 and 0**. These probes omit PAP and do not qualify IP service.
7950 trained at **24000 bit/s**, but supplied no decoded PPP frames during
45 seconds after CONNECT. 7940 returned **NO DIAL** after 8 seconds.

An authenticated PCMA call to 7900 using PAP user `v90modem` assigned peer
**10.254.104.13**, completed five pings with **0% packet loss**, and finished
in **34.7 seconds**. Separate 7910 (PCMU and PCMA), 7920 (PCMA), and 7930
(PCMA, V.34 ceiling 26400, trained 24000) calls did not complete IP setup.
Server diagnostics confirm PAP success followed by **`Couldn't create ppp
interface mtppp0: File exists`** on ttyM4, ttyds14 and ttyds13. Thus at least
some 7910 calls are answered by the MultiTech ttyM services, rather than the
Diva ttyds services. Both sets of peers force the same interface name.
Do not label these failures bad credentials or a demonstrated codec defect.

The PBX has routes for all six numbers via 192.168.88.62. A missing 7940
answerer was added as `eicon-7940-7.service`, ttyds7, bound explicitly to Diva
controller 3, copying the existing 7930 PPP policy. It remains ready but a
repeat call still failed before SIP connection; card-to-gateway span routing
is unverified. The proposed unique PPP interface-name fix was blocked by
automatic approval review pending explicit approval; it was **not applied**.
Gateway SSH access as scottcryan was denied. A separate unrestricted-digital
17950 call (`AT+MS=CLEAR,0`, `ME_DATA_FRAMING=ppp`) reported CONNECT 64000 but
received no LCP and is not a working PPP connection.

`tools/eicon_ppp_direct.py` now accepts `--ppp-user` with password in
`EICON_PPP_PASSWORD`, hides passwords in pppd diagnostics, supports an explicit
binary/SIP account, and requires zero ping loss for a pass. It clears both
inherited G.711 force flags before selecting the requested law. No DSP or
sample-path changes were made. PAP is RFC 1334 §2; async PPP framing remains
RFC 1662 §4, with the existing clear-channel conversion in §5 on the DS0.

Provenance on vmhost: `/root/e79/sip-six-20261106/`; CT117 modem evidence:
`/tmp/e79runs/sip-six-20261106/` and `/tmp/e79-auth-*-20261106/`.

### Follow-up: approved PPP fixes and four complete IP checks

With explicit approval, the eleven Diva/MultiTech peers that shared
`ifname mtppp0` were assigned `e79p0` through `e79p10`, and address pairs
`10.254.110.1:10.254.110.2` through `10.254.120.1:10.254.120.2`, in this order:
7900-1, 7900-2, 7910-c, 7910-d, 7920-14, 7920-15, 7930-12, 7930-13,
7940-7, multitech-7910, multitech-7910-b. Backups have suffixes
`.before-ifname-20261106` and `.before-address-20261106`. Restarts require
both a waiting descendant `chat` process and no `/dev/ppp` descriptor;
connected channels were left running.

The first retest negotiated IP but lost all five pings: **PAP's address
policy still forced every client to 10.254.104.2**, overriding each peer's
new default. The return route belonged to another active call. The approved
address fix therefore also replaces that pin in the four `multitech-7910`
PAP policy records with the eleven per-port /24 ranges, preserving passwords
and making a mode-0600 `pap-secrets.before-address-20261106` backup. The new
per-port default is now permitted rather than overridden. PAP is RFC 1334
§2; the measured address exchange is IPCP (RFC 1332 §3.3).

Completed PCMA checks from wired CT117, analogue role, fixed 40 ms local RTP
prefetch, five ICMP pings after PAP and IPCP:

| Destination | CONNECT | PPP peer | Pings | Total probe duration |
|---|---:|---|---|---:|
| 7900 | 31200 | 10.254.104.13 | 5/5, 0% loss | 34.8 s |
| 7910 | 31200 | 10.254.119.1 | 5/5, 0% loss | 34.4 s |
| 7920 | 31200 | 10.254.114.1 | 5/5, 0% loss | 31.4 s |
| 7930 | 31200 | 10.254.117.1 | 5/5, 0% loss | 31.3 s |

These are short **V.34** IP checks, not V.90 or sustained-transfer
qualification. 7900's answering MultiTech service uses its separate existing
address policy. Example from a Linux build on the wired rig, with
`EICON_PPP_PASSWORD` already exported:

```sh
ME_JB_MS=40 python3 tools/eicon_ppp_direct.py artifacts/eicon-7920-ppp \
  --ext 7920 --law alaw --mode v90 --role analogue \
  --ppp-user v90modem --pings 5 --local-port 5092 --rtp-port 14920
```

**7940 remains unresolved.** Its AT log confirms `AT&F14`, `AT+iQ=a3`,
`AT+iA7940`, `AT+MS=V90,1` and auto-answer were all accepted. Cisco BRI0/2/0
and Diva controller 3 have Layer 1 active. Resetting only that Cisco port
established an additional Layer 2 instance but did not fix calls. Q.931
SETUP repeats at four seconds and ends with cause **102 (timer expiry)**;
a 30-second Diva D-channel trace independently sees the SETUP for 7940,
so the message reaches the card. The approved `isdn skipsend-idverify`
experiment did not help and was reverted; all Cisco debugging was disabled.
Attempts to select controller 4's stable-L2 mode through mantool did **not**
change controller 3: the verified readback remains **On demand (0)**. Do not
report that mode change as applied. Controller 3 also reports **u-Law TRUE**,
whereas gateway voice-port 0/2/0 is A-law and the PBX `toprouter-bri` endpoint
allows only A-law. End-to-end law alignment requires the corresponding
SIP route/endpoint as well as gateway configuration; it must not add a
transcoding step. That additional change awaits explicit approval.

**7950 is not qualified.** Its idle `isdn-7950` service was switched from
profile 9 to a profile-14 modem chat script on controller 4, with peer backup
`.before-modem-profile-20261106`. The card then reports V.90
**56000 TX / 21600 RX**, but the caller receives no PPP LCP and retrains.
A V.34 call (26400 ceiling) trains at **24000**, completes PAP/IPCP, and
returns only **1 of 5 pings (80% loss)**. Its receive distance to grid rises
from **0.0697 to 0.6703**, with a peer retrain; reported RTP packet loss and
discard are **zero**. A 14400-ceiling attempt retrains to **4800** and times
out in IPCP. A 9600-ceiling attempt CONNECTs at **9600** and receives LCP, but does not
complete LCP or PAP within **55.0 s**. A clean V.32bis attempt does not
CONNECT. An earlier overlapping
V.32bis attempt is excluded. No DSP constants or DS0 processing changed.

Additional provenance in CT117: `/tmp/e79-final-7900-20261106/`,
`/tmp/e79-addressfix-{7910,7920,7930}-20261106/`,
`/tmp/e79-modemfix{,-v34}-7950-20261106/`, and
`/tmp/e79-dchannel-7940-20261106/`. These paths are disposable provenance;
the measured results above are the retained findings.

### Windows 95 on 7920: named-account address-policy regression

At **19:58:42 and 20:03:05 NZDT on 6 November**, the server authenticated
Windows 95 account `snuggi` with PAP, negotiated client **10.254.114.2** and
server **10.254.114.1**, then sent IPCP TermReq **"Unauthorized remote IP
address"** and LCP TermReq **"No network protocols running"**. The client
acknowledged termination. These calls were actively closed by PPP address
authorization, not evidence of a physical carrier failure.

Cause: the earlier address-policy edit replaced the old address text inside
existing quotes. Three named-account records consequently contained all
eleven permitted subnets in **one quoted address token**. The wildcard record
used by the successful `v90modem` tests contained eleven separate tokens and
worked. Those tests did not cover named-account policy. The three malformed
records are now normalized to eleven distinct subnet tokens, preserving the
original client/server/secret fields verbatim. A mode-0600 backup is
`/etc/ppp/pap-secrets.before-address-token-fix-20261106`. Parsed verification
confirms `snuggi` / `multitech-7910` permits **10.254.114.2**. pppd reads this
policy for the next authentication; no answerer restart is needed. A fresh
Windows 95 call opens IPCP at **20:06:43 NZDT**, keeps `e79p4` up at
**10.254.114.1 peer 10.254.114.2**, and returns **10/10 server-originated
pings, 0% loss**, RTT **133.002–164.736 ms** (mean **143.438 ms**). The user
independently confirms the Windows 95 connection is up. This verifies the
immediate PPP teardown is fixed; it is not a long soak qualification.

The separately approved 7940 law alignment is applied: only its PBX route
now selects existing endpoint `6501` (allows PCMU), Cisco voice-port 0/2/0
reports **u-law**, and the probe forces PCMU. The PBX backup is
`/etc/asterisk/extensions.conf.before-7940-ulaw-20261106`; other dialplan
routes are unchanged. The bounded test still returns **NO DIAL after 8 s**
(no SIP CONNECT), so law alignment does not resolve its signaling failure.
The Cisco change is verified in running configuration; no whole-router
startup-config save was performed.

### MLPPP stats and network access after interface/address changes

The Windows 95 bundle stays on **e79p4 / kernel PPP unit 0** while additional
links configured as e79p5 and e79p6 join it. The old stats collector required
each peer's configured interface to exist before querying its TTY, so it
omitted the joined links. `/usr/local/lib/ppp-web/collect-members.py` now
queries PPPIOCGUNIT first, maps the original modem from the interface-up
record to the live interface, and groups all members by kernel unit. A
validated ifindex mapping persists when the first modem leaves. An interface
name reused with a new ifindex cannot inherit the old mapping. The last
CONNECT report is selected rather than the first historical report.

Canonical collector and three regressions are now in
`tools/eicon/collect_ppp_members.py` and `test_collect_ppp_members.py`, with a
fast-tier row. The regressions cover a joined member whose configured
interface does not exist, departure of the first modem, and stale interface
name reuse. Live `/stats.json` and `/stats` on port 8085 both show **3 active
links**: ttyds14 (**49333/31200** down/up), ttyds15 (**50666/26400**) and
ttyds12 (**52000/31200**), combined initial rates **151999/88800 bit/s**.
These are negotiated line rates, not measured aggregate throughput. The
collector deployment backup is `collect-members.py.before-unit-map-20261106`.
PPP calls were not restarted.

The address/interface changes also regressed Internet/LAN web access: NAT
only covered the old client IPs, web redirects matched only ppp*/mtppp*, and
the proxy's CLIENTS set rejected the new addresses. After explicit approval,
`/etc/nftables.d/ppp-internet.nft` and its live table were updated atomically:
redirects also match **e79p*/isdnppp***, and outbound masquerading includes
**10.254.110–120.2**, plus existing clients **10.254.104.10, 10.254.104.14,
10.254.105.2**. `/usr/local/lib/ppp-web/addon.py` permits those same clients;
its script watcher reloads the change without restarting PPP or the proxy.
Both files have `.before-e79-network-20261106` backups. Other nftables tables
and existing clients are preserved.

Verification used a temporary network namespace with client **10.254.120.2**
and host-side **e79pcheck** to exercise the same approved address and interface
rules: **3/3 pings to 1.1.1.1**, RTT **1.503–1.731 ms**, **HTTP 200** from
`http://192.168.1.100:83/welcome.htm`, and **HTTP 200** from
`http://example.com/`. The namespace and veth were removed afterward. This
checks forwarding, NAT, legacy LAN redirect, external web proxying and client
authorization; it does not substitute for a sustained Windows 95 download.

The user subsequently confirms that website browsing from the connected
Windows 95 machine works again after refreshing. The live stats endpoint
continues to report the three-member bundle; its calls were preserved during
both the collector and NAT/proxy updates.

## Wired V.34 check of 18ca578f on the 7930 Diva span (2026-12-03)

The isolated CT 117 build dialled the dedicated 7930 span over Asterisk
with PCMA passthrough and 40 ms of local RTP prefill. The caller used
`AT+MS=V34,0`. One call offered up to 3429 baud and one capped the offer
at 3200. Both completed the same check.

| Caller baud ceiling | CONNECT time | Negotiated | Exact 200-byte LCP echoes | PPP FCS errors |
|---|---:|---|---:|---:|
| 3429 | 19.27 s | 3200 baud, 31200 bit/s both ways | 10/10 | 0 |
| 3200 | 19.41 s | 3200 baud, 31200 bit/s both ways | 10/10 | 0 |

The two transmit taps show S at 229, 1829 and 3429 Hz, with 1600 Hz
spacing confirming 3200 baud. The RTP statistics report zero packet
loss in both directions on each call. Each call established LAPM and
reported exactly one CONNECT.

Both calls retried Phase 2 once after the first INFO1c while we still
heard Tone A (V.34 §§11.2.2.1.6 and 11.5.1.2). Independent 600-baud
demodulation found valid CRCs on both transmitted INFO1c frames per
call. In each call the 3200 and 3429 rows were unchanged across the
retry. The receive tap had one CRC-valid INFO1a per call, on the
successful attempt, selecting 3200 in both directions (Tables 15 and
16). B1 measured 38.5 and 38.7 dB. Neither call exercised the
bad-B1-to-V.42 recovery path. These were LCP echo checks over real
hardware; PAP and IPCP were outside the probe.

The build, logs and transmit/receive captures are under
`/tmp/eicon-18ca578f.Fm4RNu` on CT 117. The probe originated without SIP
registration and used its own ports and PTY.

### Follow-up on the saved 3429-baud taps (2026-12-04)

Independent 600-baud demodulation of the Phase 2 taps found the following
CRC-valid frames. INFO1c rows give the projected bit rates for the caller's
receive direction (V.34 Table 15). INFO1a selects the symbol rate in
both directions (Table 16).

| Caller | Pertinent INFO1c rows | Answerer's INFO1a |
|---|---|---|
| Our normal open offer | 3200: 31200, 3429: 33600 | Diva selected 3200 both ways, projected 31200 |
| Our 3429-only test | 3429: 33600, every other row zero | Diva selected 2400 both ways, projected 24000 |
| Diva, with our test answerer | 2400: 24000, 3200: 31200, 3429: zero | Test answerer sent 3429 both ways, projected rate zero |

The Diva advertised 3429 capability in INFO0 in both roles. As caller
it excluded 3429 from this call's receive options. As answerer it chose
2400 even though the 3429-only caller had zeroed that row. Both forced
selections therefore contradicted the caller's INFO1c. In the 3429-only
call the Diva sent Phase 3 S at about 400/1600/2800 Hz, confirming
2400 baud. In the reverse call our answerer sent S at 246/1959/3672 Hz,
confirming 3429 baud. Our receive tap stayed at A-law idle from 2.33 s
through 3.33 s, during and after the 3429-baud S transmission.

The Diva's received L2 spectrum at our end was within 0.5 dB of its
1650 Hz tone at 3150 and 3300 Hz, then fell by 1.5, 3.7 and 7.2 dB at
3450, 3600 and 3750 Hz respectively. Those levels repeated with the
normal offer, the 3200 ceiling and the forced tests. Our own L2 transmit
tap was flat within 0.1 dB at those frequencies. The captures establish
what each endpoint selected and sent. The Diva's internal probe decision
and the spectrum at its receiver remain unmeasured. The qualified
configuration is still the normal negotiation at 3200 on this path.

The forced taps were analysed from local scratch copies under
`/tmp/eicon-force3429-taps.4bQx2o`. The original caller logs on eicon420
recorded `NO CARRIER` on all three reverse tests: uncapped V.34, a
33600 receive minimum and maximum, and 33600 minimum and maximum in
both directions. The Diva accepted the requested limits and reported
them back in `AT+MS?`. The three summaries are under
`/tmp/eicon3429-{client.3O3cNY,strict.qHiAIX,both.nvV1sS}/run/` on
eicon420.

### Recovering before Phase 3 when there is no compatible pair

The plain V.34 answerer now retrains according to §11.5.2.1 if the
caller's INFO1c and its own L2 probe leave no compatible symbol-rate
pair. It skips the invalid INFO1a so neither side starts equalizer
training on an excluded Table 15 row. The existing startup retry can
try another profile within the configured limits, using the original
INFO0 capabilities.

An A-law engine-pair test sent a 3429-only INFO1c on its first attempt
to an answerer preferring 3200. The control sent a 3200-baud INFO1a with
zero projected rate and connected at 19.14 s after recovery. The revised
answerer retrained immediately, retried with 3429, and connected at
16.96 s. Both builds carried exact payload at 33600 bit/s each way
after recovery. This is a software A/B. The wired confirmation below
covers a normal Diva caller with a compatible pair.

### Checking the selected INFO1c row on receipt of INFO1a

Re-demodulating the forced caller tap found two CRC-valid INFO1c frames
at 3.13 s and 7.01 s. Both offered 33600 bit/s at 3429 baud and zero
at all other symbol rates. The Diva's CRC-valid INFO1a at 7.32 s selected
2400 baud in both directions, with a 24000 bit/s projection for the
caller-to-answer direction. The trace establishes that the Diva sent the
selection. Its firmware's reason for selecting 2400 remains unknown.

V.34 §10.1.2.3.4, Table 15 defines a zero projection as an unusable
symbol rate for answer-to-caller transmission. The answerer decodes the
caller's per-rate rows, combines the usable rows with its own L2 results
for the opposite direction, and encodes the pair in INFO1a
(§11.2.1.2.9 and §10.1.2.3.5, Table 16). In the reverse capture, our
older answerer received the Diva's INFO1c at 2.05 s with 2400 and 3200
available and 3429 excluded. When its pair search failed, it reused its
startup symbol rates and transmitted 3429 in both directions at 2.23 s.
The answerer retrain described above replaces that fallback.

Our caller used to accept the Diva's 2400 selection because its INFO1a
parser checked the CRC and field ranges but did not check the outgoing
offer. It now retains the usable rows it sends in INFO1c and rejects
an excluded answer-to-caller selection (Table 16 bits 34–36) before
retuning or advancing to Phase 3. The caller-to-answer selection is
based on the answerer's receive probe.

The focused regression reproduced acceptance of the 2400/2400, 24000
bit/s reply with the old parser. With the check, the same selection
leaves the receiver waiting for INFO1a and a valid 3429/3429 reply
is accepted. On the answerer side, a 3200-baud ceiling plus a 3429-only
offer requests retrain before INFO1a, while a 3200-only offer yields
3200/3200. The 3200-baud A-law loopback negotiated 31200 bit/s both
ways and received 1,000,584 and 1,001,676 bits with zero errors.
The filtered V.34 fast tier passed all 133 cases, including the duplex
matrix and engine-pair calls.

### Wired confirmation on the 7930 span (2026-12-04)

An isolated CT 117 build of `393c9d10` used PCMA with 40 ms local
prefill. The spare Diva caller on ttyds6 dialled test endpoint 2906.
The received, CRC-valid INFO1c offered 24000 bit/s at 2400 baud and
31200 bit/s at 3200, with 3429 excluded. Our answerer sent a CRC-valid
INFO1a selecting 3200 in both directions and projecting 31200 bit/s
upstream. Both sides connected at 31200 bit/s. The engine entered V.34
data 14.284 s after its trace origin, established LAPM, and both sides
received all 10 test lines exactly.

In the outgoing control, the same build dialled 7930 with its normal
3429-baud ceiling. The Diva selected 3200 both ways in its CRC-valid
INFO1a. The call reported one CONNECT at 31200 bit/s after 19.61 s,
established LAPM, and returned 10/10 exact 200-byte LCP echoes with zero
PPP FCS errors. Both calls reported zero RTP packet loss in either
direction.

A separate caller fixture zeroed every INFO1c row below 3429 while
leaving the production negotiation code in use. Independent tap
demodulation found four CRC-valid 3429-only INFO1c offers. The Diva
answered all four with CRC-valid INFO1a selecting 2400 in both
directions and projecting 24000 bit/s upstream. The revised caller
stayed out of Phase 3 on all four attempts and restarted Phase 2
each time the Diva returned to Tone A (§§11.2.2.1.6 and 11.5.1.2).
The bounded call ended at the 30 s probe deadline without CONNECT.
The Diva still selects an excluded rate on this forced offer.

The test artifacts are under `/tmp/eicon-393c9d10.EE9IXb` on CT 117
and `/tmp/eicon393c9d10-caller.rA34Vx` on eicon420. The temporary
modems exited and the Diva caller port was idle after the checks.

### The Diva's 3429 control and measured modem delay (2026-12-04)

Controller 7 reports `Config\Modem\Disabled Symb.` as `0000:0000`.
The Linux TTY driver writes zero to the per-call disabled-symbol byte
when it includes that field. Its `AT+MS` parser sets modulation and
bit-rate limits. The CAPI V.34 Options word can disable 3429 with
`0x2000`; the board loader has a separate `ModemOptions2` disable bit
at `0x20000000`. The card's INFO0 and the management mask both show
that 3429 is permitted on this controller.
[Dialogic AT command reference](https://www.dialogic.com/webhelp/diva/9.5lin/206-324-14/at-command_set.htm)
and [Dialogic CAPI modem reference](https://www.dialogic.com/~/media/manuals/divasdk5.0/206-446-06.pdf#page=12).

With the same V.34 caller build and PCMA route to 7930, the connected
channel's Diva management telemetry reported:

| Local RTP prefill | Diva modem round trip | Diva symbol rate | CONNECT | Exact LCP echoes |
|---|---:|---:|---:|---:|
| 40 ms fixed | 138 ms | 3200 | 31200 bit/s | 10/10 |
| 20 ms fixed | 127 ms | 3200 | 31200 bit/s | 10/10 |
| 0 ms configured (legacy adaptive) | 118 ms | 3200 | 31200 bit/s | 10/10 |
| 0 ms configured, repeat | 118 ms | 3200 | 31200 bit/s | 10/10 |

All four calls had zero PPP FCS errors and zero RTP packet loss.
The Diva reports these round-trip values at
`State\B1\Modem\Roundtrip ms`. The separate Diva firmware emulator trace in
`modem-dsp-emu/docs/v34_33600_20261014.md` locates a 3429 rejection
at a compensated round trip of 280 ticks at 2400 Hz (116.7 ms).
All four live readings are above that threshold. This supports the
delay explanation on 7930. The isolated runs are
`delay-{40,20,0,0-repeat}` under
`/tmp/eicon-393c9d10.EE9IXb` on CT 117.

The same calls used 20 ms RTP packets and reported mean RTCP RTT of
1.013–1.213 ms on the CT 117 to Asterisk leg. Asterisk's live
`7930@default` route sends the call to the Cisco BRI gateway via
`toprouter-bri` with direct media disabled. The Diva's V.34 phase
reversal timing (§11.2.1.2.4) includes the audio path through that
gateway and the softmodem's packet and playout scheduling. Reducing
local prefill lowered the reported modem round trip by 20 ms. The
remaining 118 ms has not been divided among the media stages.

Two follow-up calls on the same 20 ms route used `ME_JB_MS=1` and
`ME_JB_MS=10`. Both held 138 ms in data mode, selected 3200 baud and
returned 10/10 exact LCP echoes at 31200 bit/s with zero PPP FCS errors.
The 1 ms arm showed 147 ms during training. PJMEDIA converts prefetch
from milliseconds to codec frames and applies adaptive defaults to
these sub-frame requests, so the configured values do not produce
1 ms or 10 ms of fixed playout on this path.

Shorter packets crossed the cutoff. With 10 ms RTP packets and
`ME_JB_MS=0`, two wired CT 117 calls using the scratch build with
10 ms packetization both reported a 107 ms modem round trip on
the Diva, selected 3429 baud both ways, and connected at 33600
bit/s. Both returned 10/10 exact 200-byte LCP echoes with zero
PPP FCS errors. The stream wrapper handled 80 G.711 codewords per
frame. Mean RTCP RTT on the first call was 1.415 ms. The 20 ms
comparison with transmit defer disabled connected at 2400 baud and
21600 bit/s with a 133 ms modem round trip.

The current build exposes the shorter packetization as
`--rtp-ptime 10`. With `ME_JB_MS=0` and `ME_TX_LOOP_TIMING=0`, the
current build dialled 7930 twice and selected 3429 in both directions
at modem round trips of 106 and 107 ms. Both calls connected at
33600 bit/s and returned 10/10 exact LCP echoes with zero PPP FCS
errors. With loop-timed transmit, the current build selected 3200
on the 10 ms path at 118 ms. Disabling only transmit defer brought
that to 117 ms, where the Diva also selected 3200. A 10 ms fixed
receive prefill with loop timing read 128 ms and also selected 3200.
Locally, two simultaneous mixed 10/20 ms SIP calls using the new
option negotiated 33600 and transferred 416 exact bytes per call.

Two longer LCP-only trials used 512-byte pseudorandom echoes with
the same 10 ms host-clock setup. One selected 3200 at 117 ms and
returned 44 exact echoes (22 KiB); the other selected 3429 at 106 ms
and returned 42 exact echoes (21 KiB). Both had zero PPP FCS errors.
The answering PPP service ended both sessions with `No network
protocols running` before the 80-echo target. In total the current
host-clock setup reached 3429 in three of four 3429-ceiling calls.

The 10 ms trials with 2743 and 3000 ceilings still selected 2400.
Both connected at 21600 bit/s and returned 10/10 exact LCP echoes.
The Diva reported 121 and 130 ms modem round trips respectively.
The current build using 10 ms packets and host-clock transmit also
selected 2400 at the 2743, 2800 and 3000 ceilings, with modem round
trips of 101, 111 and 110 ms respectively. Its three calls returned
10/10 exact LCP echoes each. The lower-rate selection persists below
the 3429 delay cutoff.

An alternate-carrier test on the same 10 ms host-clock setup offered
the high carriers at 2743 and 3000 with the lower rows still enabled.
Both calls had a 110 ms modem round trip. The Diva again selected
2400 both ways, projected 24000 bit/s upstream in INFO1a, and
connected at 21600 bit/s. Each returned 10/10 exact LCP echoes with
zero PPP FCS errors and zero RTP loss. V.34 §5.3/Table 2 permits
both carrier choices at these rates.

### Wired V.34 test at the lower baud ceilings (2026-12-04)

The same isolated CT 117 caller dialled the 7930 Diva over PCMA with
40 ms local prefill. Each run changed only the caller's symbol-rate
ceiling. The rates below are from the CRC-valid INFO1 exchange and the
final MP negotiation. A2C is answerer to caller and C2A is caller to
answerer.

| Caller ceiling | Nonzero INFO1c rows (baud / bit/s) | Diva's selection, both ways | A2C / C2A bit/s | CONNECT time |
|---|---|---:|---:|---:|
| 2400 | 2400 / 21600 | 2400 | 19200 / 21600 | 18.85 s |
| 2743 | 2400 / 21600, 2743 / 26400 | 2400 | 21600 / 21600 | 20.39 s |
| 2800 | 2400 / 21600, 2743 / 26400 | 2400 | 21600 / 21600 | 20.45 s |
| 3000 | 2400 / 21600, 2743 / 26400, 3000 / 28800 | 2400 | 21600 / 21600 | 20.31 s |

All four calls opened LCP and returned 10/10 exact 200-byte echoes
with zero PPP FCS errors and zero RTP loss. The Diva's CRC-valid
INFO0a advertises 2743 and both 3000-baud carriers. Its 2800 capability
bit is clear, so the caller leaves the optional 2800 row zero
(V.34 §5.2 and §10.1.2.3.3, Table 14).

A lab-only fixture then sent only the 2743 row on one call and only
the 3000 row on another, using the normal probe results for those
rows. Each call sent four CRC-valid INFO1c frames. In all eight
CRC-valid replies, the Diva selected 2400 in both directions and
projected 24000 bit/s C2A. That selection contradicted the single
offered row. The caller stayed out of Phase 3 and both calls reached
the 28 s probe deadline without CONNECT. The results apply to the
Diva answering on this route. The earlier capture with the Diva as
caller offered only 2400 and 3200, leaving neither 2743 nor 3000
available to select in that direction.

The runs are `baud-sweep-{2400,2743,2800,3000}` and
`baud-only-{2743,3000}` under `/tmp/eicon-393c9d10.EE9IXb` on CT 117.
The test span had zero channels in use after the sweep.

### Caller transmit audit and L2 grading correction (2026-12-04)

The local RTP transmit taps from the working 3200 call and the two
single-rate trials contain an identical A-law probe sequence across
160 ms of L1 and approximately 540 ms of L2. L2 is 6.02 dB below L1.
The 21 occupied tone levels span 0.20 dB, and the largest of the four
omitted bins is 40.3 dB below the median probe tone. These measurements
are at the softmodem transmit tap. The probe at the Diva receiver
was outside this capture.

The audit found a local L2 grading defect. A second tone mask in
`v34_l2_probe_result()` treated 750, 1050, 1650 and 2250 Hz as
omitted even though V.34 §10.1.2.4, Table 17 transmits them. The
scorer now uses all measured bins inside the candidate's band.
The receive analyser already leaves the four omitted
bins (900, 1200, 1800 and 2400 Hz) at zero. The focused regression
puts a notch at each previously skipped tone in turn and checks
that the projected rate drops from 21600 to 19200 bit/s. The old
scorer failed that test. With the fix, 133 selected V.34 cases and
13 shared-path K56/V.90/V.92/V.56 cases passed.

On the wired retest, the corrected 2743-only and 3000-only INFO1c
still asked for the low carrier, pre-emphasis 0, and projected
26400 and 28800 bit/s respectively. The captures contain seven
CRC-valid Diva replies across those two trials, all selecting
2400 in both directions. Both trials reached the 28 s deadline
without entering Phase 3. The 3200-ceiling control selected 3200,
connected at 31200 bit/s both ways in 19.47 s, and returned 10/10
exact LCP echoes with zero PPP FCS errors. All three calls reported
zero RTP loss. The retest is under `l2-audit-{3200,2743,3000}`
in `/tmp/eicon-393c9d10.EE9IXb` on CT 117.
