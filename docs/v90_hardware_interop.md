# V.90 Hardware Interoperability Procedure

## Required bearer

- analogue modem connected to an FXS gateway
- SIP server, gateway, and modem server on the same LAN for the first tests
- PCMU or PCMA with no transcoding
- VAD/CNG, PLC, AGC, noise suppression, and gateway echo cancellation disabled
- raw RTP capture when the gateway or PBX can provide it

## One bounded attempt

```bash
./tools/v90_hardware_interop.py \
  --label "modem-chipset_gateway-model_pcmu" \
  --duration 180 \
  -- \
  --sip-server asterisk.example \
  --username 6001 \
  --password 'secret' \
  --pty-link /tmp/v90modem
```

During the run, place one call from the analogue modem. After connection, send
a deterministic payload through the PTY. Keep the generated directory intact;
`manifest.json` hashes the log and raw G.711 taps, while `summary.json` records
the first failed protocol layer when DATA is not reached.

## Evidence to record

- analogue modem manufacturer, model, firmware, and chipset
- FXS gateway model, firmware, port settings, and PCM law
- PBX version and codec configuration
- negotiated downstream and upstream rates shown by the analogue modem
- whether CPt, CP, MP, MP-prime, E, B1d, and DATA were observed
- first failure point from `summary.json`
- RTP loss, reordering, duplicate packets, and timestamp discontinuities
- downstream and upstream byte/bit error counts from the deterministic payload
- for USRobotics Courier tests, run the post-call diagnostic bundle before
  resetting the analogue modem:
  `./.venv/bin/python tools/cx_at.py --dev /dev/cu.usbserial-21210 usrdiag`
- for a Courier failure that reaches V.90 Phase 3/4 and then retrains, also run
  the verbose hidden-Y diagnostic bundle once:
  `./.venv/bin/python tools/cx_at.py --dev /dev/cu.usbserial-21210 usrdeepdiag`
- when the Courier itself is originating the analogue call, use its hidden Y4
  call-progress dial form for one repro run:
  `./.venv/bin/python tools/cx_at.py --dev /dev/cu.usbserial-21210 usry4dial 6001 --wait 120`

## Progression

1. V.8 and V.90 selection.
2. CRC-valid INFO0a/INFO1a.
3. S/Jd/DIL Phase 3 completion.
4. Strict CPt and TRN2d.
5. Data-mode CP, MP/MP-prime, E, and B1d.
6. Downstream unframed payload transfer.
7. Upstream V.34 payload transfer.
8. Simultaneous full-duplex transfer.
9. Retrain and rate renegotiation.

Do not promote a combination to interoperable until two consecutive fresh
calls reach the same negotiated rate and transfer the deterministic payload
without unexplained errors.

## SmartLink current-main recovery checks, 2 November 2026

Isolated committed main `2aa59757` on vmhost CT117 against slmodemd CT100:
**5/5 calls pass**, each with **262144 receiver-verified binary bytes in each
direction**, mutual acknowledgements and confirmed AT/ATH after teardown.
Two fresh baselines use 54666/31200. One §9.6 renegotiation preserves the
exact stream at those rates; two §9.5 retrains preserve it at 54666/31200
and AT-capped 54666/26400. Retrain-to-DATA times are **17.778/17.780 s**.
All five receive RTP traces have zero missing packets at the end. No pending
local DSP edits or physical USB modems were included. This does not resolve
the physical USB insertion or RasFinder continuity failures below.

See [recovery measurements and test limits](retrain_and_resync.md#current-main-smartlink-binary-recovery-checks-2-november-2026)
for the binary identity, exact transfer times, transmitted Rd check and knobs.

### Long-call follow-up

Five longer attempts yield **four exact-payload passes and one carrier-loss
failure**. Each pass delivers **2359296 bytes (2.25 MiB) each way**: two
baselines last **647.668/649.709 s**, the successful §9.6 repeat **649.728 s**,
and the §9.5 call **680.130 s** (client transfer times). The full retrain
needs two Phase-2 attempts and **32.438 s** to regain DATA.

The failed §9.6 call completes its planned five-minute exchange, then later
has **21 missing receive RTP packets**, an upstream discontinuity and a
second exchange that completes downstream but leaves upstream in `V90_CP`
without E/B1. Its DTE suffix is **NO CARRIER**, after **2126113 exact
downstream / 1836110 exact upstream bytes**, not an inserted data byte.
The repeated §9.6 and final §9.5 calls have no RTP sequence gaps in captures
at either container interface. Packet-loss location and the incomplete
upstream-recovery watchdog remain open. Full measurements are in the
[long-call recovery note](retrain_and_resync.md#longer-smartlink-transfers-and-a-late-carrier-loss-2-november-2026).

## slmodemd and physical MultiTech repeats, 31 October–1 November 2026

The tested Linux binary is SHA-256
`8f56027bdfce716e4a28050bf040395166c41574bf38a072fe3406bf144d6a7c`:
local source `c9b70f21` plus the then-uncommitted four SpanDSP source/header
changes, clean-built separately in CT117. This is **not** the older corrected
baseline used for the 28 October MT5634 result. No production DSP edits,
AT&W commands or gateway configuration changes were made during these tests.
All peers originated calls to our V.90 digital server over PCMU; no historical
Ja timing overrides or USB benchmark rate caps were added.

**SmartLink slmodemd: 3/3 additional calls passed**, each at 54666 down /
31200 up, V.90 DATA at approximately 24.14 s, followed by LAPM. Received
numbered lines down/up were **11650/11700, 11450/11500, 11500/11550**;
each sequence starts at zero and is ordered without missing/duplicate lines.
The rig used its prescribed sinc interpolation and headroom 0.25. Payload
started after CONNECT in each recorded call, not during training.

Physical USB identification and current route matter: MT5634MU is
`06e0:f103`, Lucent firmware **8.18j**, arriving as **6314 / AudioCodes 1.4**;
MT9234ZBA-USB is `06e0:0319`, TI serial bridge with Agere OCM firmware
**1.02e**, arriving as **6009**. These are not the historical 6004/6005 paths,
and the MT9234 must not use the MT5634's vendor USB protocol.

Eight actual USB calls used **32768 deterministic pseudorandom bytes each
way**, independent seeds, full comparison/SHA-256, and a verified peer upload
acknowledgement. V.90 Phase 4/DATA (§9.4) and retraining (§9.5) were recorded
separately from DTE payload success:

| Modem | Observed results, four calls each |
|---|---|
| MT5634MU | **3/4 exact bidirectional V.90 payload passes**. Two fresh-server passes at **49333/31200**, unchanged rates and zero retrains; their download payload rates were **43.750 and 41.337 kbit/s**, uploads **22.964 and 22.722 kbit/s**. One call retrained/fell back and ended NO CARRIER. A shared-server pass began **50666/31200**, ended **48000/26400**, reported local=1/remote=1 retrains, and delivered only **4.719 kbit/s** downstream. |
| MT9234ZBA | **1/4 exact bidirectional V.90 payload passes**, at **45333/26400**, zero retrains/frame errors, measured **38.118 down / 23.652 up kbit/s**. The others were exact data only after **V.34** fallback (4800 down), V.90 CONNECT followed by a **downstream binary mismatch**, and a fresh-server **100 s dial timeout** with V.34 fallback. |

The two 49333 MT5634 passes each reported one transmit-frame error; the later
also one receive-frame error. Exact LAPM-delivered bytes do not imply a
zero-error physical link. Neither USB modem meets the two-consecutive,
same-rate, unexplained-error-free qualification rule above.

**Harness caveat:** after a failed call, the initial benchmark's termination
left an emulator child alive. Three subsequent calls used that same server
process; their replacement server logs show bind failures and are **not**
the actual media logs. The live server's combined log/taps were recovered.
These outcomes remain evidence of shared-server calls, not independent
fresh-server runs. The first mismatching buffer was not saved, so its byte
corruption mechanism is unknown. Do not attribute it to the peer or USB.
The scratch runner was corrected to handle termination/child cleanup, reject
an exited server, use unique PTYs, and save raw DTE bytes. A further MT9234
timeout and MT5634 exact pass were then collected with confirmed new servers.
One bind failure detected **before dialling** is excluded from call counts.

Both physical modems were finally confirmed idle with AT/ATH; the MT9234's
original volatile `+MS=V92,1,0,31200,0,56000` policy and initial command echo
were restored. Both USB bridges and rig modem processes were stopped.
Local provenance: `artifacts/v90-repeat-usb-20261031/RESULTS.md`,
`usb-detailed-summary.json`, `slm-summary.json`, per-call ATI11 and captures,
and `shared-server-after-r3/` for the reused process. No new retained waveform
fixture was created. Next diagnosis must inspect our own transmit tap and
per-call reset, not infer hardware reliability from the slmodemd passes.

## CX93001 USB serial → Eicon, 28 October 2026

The currently attached `/dev/cu.usbmodem246802461` is USB `0572:1349`,
serial `24680246`, firmware `CX93001-EIS_V0.2013-V92`. It responds normally to
AT commands. Live PBX channel inspection identifies its source as **6004 /
Grandstream FXS1**, whereas the Apple was identified by the user as **6005 /
FXS2**. These are different analogue ports: serial-modem success does not
validate the Apple's seizure path or establish identical line conditions.

Sequential bounded calls produced these checked results (rates are carrier
rates, **not** the leading DTE `CONNECT 115200`):

| Requested mode | 7910 | 7900 |
|---|---|---|
| V.22bis, forced `V22B` | 2400; LAPM/V.42bis; 3 exact PPP LCP echoes | 2400; LAPM/V.42bis; 3 exact text echoes |
| V.32bis, forced `V32B` | 14400; LAPM/V.42bis; 3 exact PPP LCP echoes | 14400; LAPM/V.42bis; 3 exact text echoes on checked repeat |
| V.34, ceiling 21600 both ways | 21600 TX/RX; LAPM/V.42bis; 3 exact PPP LCP echoes | NO CARRIER |
| V.34, uncapped | First call 28800 TX / 31200 RX with LAPM/V.42bis and 2 CRC-valid peer LCP frames; later call falls back to no EC and fails | 26400 TX / 31200 RX, LAPM/V.42bis, menu received, disconnect before echo proof |
| V.90 requested | Negotiates **V.34**, 28800 TX / 31200 RX; 2 exact LCP echoes within the initial probe's window | Not attempted |

These are short single-call data checks, **not two-fresh-call qualification,
a soak, V.90/V.92 operation or full PPP/IP connectivity**. 7910 starts PPP
immediately; 7900 presents the BRI test menu. The initial 7900 V.32bis call
only observed that menu; the checked repeat selected text echo and validated
three independent numbered blocks. Initial PPP probing incorrectly ACKed
PAP without implementing authentication; it was corrected to Configure-Reject
unsupported authentication, as `pppd noauth` would. The final checked PPP
runs above use this correction and require matching, CRC-valid echo replies.
No credentials or user data were sent to an authentication service. One early
V.90-requested call needed a separate command-mode cleanup after escape failed;
ATH0 and ATZ were subsequently confirmed. The runner now uses verified `&D2`
DTR fallback before diagnostics/reset when escape fails.

All captured SIP legs use `ulaw` and Asterisk reports no read/write
transcoding. This does not establish byte-exact PCM through the Cisco/ISDN
leg or rule out gateway law conversion for the historically A-law 7900
controller. No gateway/PBX settings, stored modem profiles or DSP code were
changed. The serial saved profile is restored after each final checked call
(`ATZ`, then `AT+MS?` → `V92,1,300,48000,300,56000`).

`tools/cx_eicon_test.py` preserves raw serial RX/attempted TX, timed AT events,
last-call `AT&V1`/`AT#UD`, requested versus negotiated carrier information,
checked payload counts and verified cleanup. It supports both services and
returns nonzero for insufficient echoes or unconfirmed cleanup. Example:

```sh
.venv/bin/python tools/cx_eicon_test.py --number 7910 --mode V34 \
  --max-rate 21600 --output artifacts/cx-7910-v34
.venv/bin/python tools/cx_eicon_test.py --number 7900 --mode V32B \
  --output artifacts/cx-7900-v32bis
```

Allow at least 65 seconds between calls to the same Eicon controller. The
hardware-free fast-tier `tools/test_cx_eicon.py` covers fragmented PPP/FCS,
exact reply matching, rejection of authentication, menu exchange, rate parsing,
DTR recovery and failure to confirm cleanup. Serial writes have a timeout and
do not use an unbounded `tcdrain()` with CTS held low. Local evidence and PBX
codec snapshots: `artifacts/cx-eicon-current/`; no new retained waveform
fixture is needed for these synthetic regression tests.

### Intended same-line swap: mapping did not change

After the user reported swapping the connections, a fresh serial V.32bis
call to 7910 again passed three exact LCP echoes at 14400, with verified
hangup/profile restoration. Its linked PBX source channel was still
`PJSIP/6004-0000114c`, unique/linked ID `1793220667.6694`, not 6005.

Two independent bounded incoming calls then monitored both devices without
answering (Apple threshold 9 bursts, serial saved S0=0). Calling 6005 asserted
the Apple's validated RDT and produced no serial RING. Calling 6004 produced
three serial RING indications and no Apple ring. Both calls expired normally;
the Apple finished hook/monitor off and protection enabled. Thus the observed
mapping remains 6004→serial, 6005→Apple. No same-6005 serial data comparison is
established, whatever physical change was intended. The directory name
`artifacts/cx-6005-swapped/` records the intended experiment, not a verified
6005 source; it holds the serial summary, linked PBX snapshot and both-device
ring observations. Require this mapping check after changing telephone leads.

### Verified second swap: Apple now passes payload on 6004

The next lead swap was verified by calling 6005: serial RING, no Apple ring.
On that verified 6005 path the CX93001's forced-V.32bis 7910 attempt returned
**NO DIALTONE**, without an outbound PBX channel, with hangup/profile restored.
The Apple on the other lead now seized normally (current code 9, no dropout)
and its dialled PBX source was **6004**. No production code or ATA settings
changed. The earlier seizure failure follows the 6005 **line path**; the
specific cable/contact/feed/configuration cause remains unisolated.

| Apple on verified 6004 | Result |
|---|---|
| 7910, forced V.32bis | CONNECT 14400 and V.42 LAPM/V.42bis; zero data-PTY bytes during 25 s observation, later rate renegotiation to 12000; **payload unverified**. Probe waited for peer PPP, so no client LCP was sent. |
| 7900, forced V.22bis | CONNECT 2400, buffered V.14 fallback without LAPM/MNP; test menu received, **three distinct exact text echoes**. Detection garbage preceded menu: not an error-free whole-stream or EC qualification. |

Both calls had zero audio render errors and transmit ring under/overruns,
ulaw/no PBX-reported transcoding, and confirmed hook/monitor off, protection
on after cleanup. This is a short payload proof, not a soak test, V.34/V.90
success or PPP/IP qualification. Full controls, caveats and local evidence
paths: [`apple_usb_modem_sm56.md`](apple_usb_modem_sm56.md), “Verified line swap
restores Apple seizure and checked data”.

### Apple improvement: checked 9600 with direct/required LAPM

On the unchanged Apple executable and the verified 6004 line, the opt-in
profile `AT+MS=V32B,0,300,9600,300,9600` followed by `AT+ES=2,3,5` passes
**2/2 fresh 7910 calls** (three exact LCP echoes, eight valid PPP frames,
zero bad FCS per call) and **2/3 7900 attempts** (three exact text echoes per
pass; one physical-training failure). All passing calls establish LAPM and
V.42bis. The failed 7900 attempt overlapped hardware-free regression checks;
a following quiet repeat passes, but that does not prove the cause or erase
the failure. These are short data checks, not measured bulk throughput or
PPP/IP qualification.

A preceding longer-T400 experiment restores LAPM at V.22bis, while a rotated
default-timer call falls back to V.14. Rather than change V.42 §9.1.1's
mandatory default, the profile uses V.250 Table 20's existing direct-LAPM
policy (+ES originator request 2, LAPM required). It is peer-specific and
opt-in. V.34 still stalls/retrains after a single exact echo; native 9000 Hz
and clock-off do not qualify as improvements. No DSP or audio-path default
was changed. See [`../profiles/README.md`](../profiles/README.md) for the
shipped presets, commands, caveats and the six-check Apple regression tier.

## Results matrix

| Modem/chipset | Gateway | Law | V.8 | Phase 3 | CPt/CP | E/B1d | DATA | Rates | Evidence |
|---|---|---:|---:|---:|---:|---:|---:|---|---|
| _pending_ | _pending_ | - | - | - | - | - | - | - | - |

### Wired RasFinder matrix, 20 October 2026

The outbound digital-role calls on wired vmhost CT 117 are recorded in
[`rasfinder_modulation_tests_20261020.md`](rasfinder_modulation_tests_20261020.md).
Across extensions 6311–6313, three V.90 offers produced one V.34 fallback,
one white-decoding V.90 DATA entry followed by retrain, and one V.90
48000/21600 LAPM login held about 61 s. All three direct V.34 calls reached
24000/LAPM/login; all three V.32bis calls timed out training. V.22bis reached
2400/LAPM/login on two lines; the third completed physical training and
V.42 detection but not LAPM.

This is a 12-call current-state snapshot, not a controlled acquisition A/B,
checked bulk-payload result, or two-fresh-call qualification. The source was
`3d21a8ff` plus archived working-tree changes, **not a clean main build**.
Use the snapshot manifest and binary hash in that note when reproducing it.
The soak script's default extension is still historical 8416: explicitly
set `RF_EXT=6311`, `6312` or `6313` for these routes rather than copying its
default. Keep account, SIP/RTP ports and PTY isolated per concurrent call.

### Conexant CX93001 direct Apple waveform leg, 18 October 2026

USB `0572:1349`, firmware `CX93001-EIS_V0.2013-V92`, originates into our
digital-role software through the remaining physical Apple USB modem on
the powered direct pair. V.8 selects V.90, but received INFO1a selects V.34
(V.90 Tables 10/11, §9.2); no CP′/B1 or V.90 DATA is established. Trials
cover native 9000/9600 Hz and hardware upstream ceilings 9600/33600 bit/s.
The uncapped call retrains from 21600/21600 to 16800/16800 and transfers
4096-byte bodies with exact framing both ways, without LAPM/compression.
There are extra bytes before the payloads; a preceding lower-rate call
has six corrupted downstream bytes. This is not an interoperability pass.
See `apple_usb_modem_sm56.md`, “Foreign USB hardware peer”, and retained
`reference-data/artifacts/apple-cx-direct-20261018/` for diagnostics and grading.

### Conexant CX93001 declines V.90: our Phase 2 sequencing, 21 October 2026

The CX93001 (`AT\N2`, `AT+MS=V90,1,300,33600,300,56000`) dials our
answerer at **2904**, originating as **6314 (AudioCodes port 4)** in the
21–23 October V.90 captures. The CX is attached to the dev Mac as
`/dev/cu.usbmodem246802461`. The older MNP calls used Grandstream line
6005; the current SIP caller identity is verified in each server log.
The answerer runs on vmhost CT 117
(`tools/soak/answer_ec_call.sh ... v90`, `tools/cx_hold_dial.py`). It had
declined V.90 at INFO1a since 23 July. It sent a V.34 INFO1a (Table 11),
which describes our transmit direction as 2400 baud with projected N=1.
That is the reading of a probe it could not measure. A poor downstream
measurement rules out PCM.

**Cause: ours.** On the taps, the CX sends L1 at 7.20-7.36 s and L2 until
7.84 s. We reversed Tone B at 7.62 s and started our L1 at 7.64 s, while
it was still sending L2. §9.2.1.1.6 lets the digital modem reverse only
after "detecting Tone A and the subsequent Tone A phase reversal". Under
§9.2.2.1.6 the CX sends that Tone A, reverses it and goes silent to wait
for our reversal, but our reversal had already passed (Tone A 7.84 s,
reversal 7.89 s). Our L1/L2 had arrived before it was listening.

Why we reversed early: `v34_rx()` advances `rx.sample_time` by each
demodulator's return value. Every demodulator except SILENCE returns 0,
the SpanDSP convention for "consumed the block", so the receive clock
stayed at 0 for the whole call. `tone_ab_hop_time` held only the in-block
offset of the second Tone A reversal. `v90_tone_a_reversal_recovery_due()`
compares it with the transmit clock, so the §9.2.1.2.4 deadline (900 ms +
RTD) read as expired when `SECOND_B` started. The replay logs "recovery
deadline reached at SECOND_B after 2 bauds" (tx_time 9440, rx_time 0,
hop 140). This came in on 23 July (6b30ac32), when the deadline replaced a
fixed 333 ms stage timer that happened to cover the CX's 300 ms. That is
the July regression window: the CX had accepted V.90 on 19 July.

The fix counts the rest of the block in `v34_rx()`. Which samples go to
which demodulator, and the return value, are unchanged. In replay,
`SECOND_B` now waits 193 bauds for the CX's real reversal (fast-tier
fixture `reference-data/artifacts/cx93001-v90-phase2`). On the wire, the
CX's Tone A reversal now comes first, then our reversal, then our L1/L2.
Our L1/L2 itself was always conformant: 25 equal tones, the four
§10.1.3.5 omissions, and L1 6 dB above L2.

**Live, after the fix: the CX selects V.90 on 8 of 11 calls** (0 of 2
earlier today, and none since July):

| Declared max power (INFO0d 33:37) | Calls | V.90 (UINFO) | Declined (first INFO1a, our direction) |
|---|---|---|---|
| default −6 dBm0 | 5 | 3 (95) | 2 (2400 baud N=5; 2400 baud N=0) |
| −7 / −9 / −12 / −13 dBm0 | 1 each | 4 (91 / 85 / 79 / 75) | — |
| −11 dBm0 | 1 | — | 1 (2800 baud N=7) |

So the maximum-power declaration is not the switch. The CX honours it
(UINFO falls as the ceiling falls, §8.2.3.2), and the declines are
scattered. Every decline has a poor first-probe reading. Two of the three
ran Phase 2 with the same stage timing as accepted calls. The third went
through INFO0 recovery. Our RTP transmit timing during L1/L2 is clean on
every call (largest gap 21.7 ms). The retrain Phase 2 of one declined call
read our probe as 3200 baud N=13, but still chose V.34.

**Next layer.** On the −13 dBm0 call we reached V.90 DATA at 46666/31200.
Our T/3 upstream B1 then gave up ("the upstream has no carrier"). The CX
never reported CONNECT and retrained at 67 s.

Also noted, not changed: the round-trip delay estimate is only measured on
the V.92 short Phase 2 path. Every V.90/V.34 Phase 2 deadline uses RTD = 0.
INFO0d bits 29:32 declare −13 dBm0 while the tap shows Phase 2 at about
−10 dBm0 (L2 −10.2, Tone B −9.9). `v90_info0d_nominal_power_code()` is meant
to declare the actual level. Why it does not is not yet investigated.

### Conexant CX93001 upstream: CP framing, B1 location and rate, 21 October 2026

"B1 giving up; the upstream has no carrier" on the CX was three separate
faults. The first two were ours and are fixed. The third is a rate policy.

**1. We discarded every CP frame the CX sent (fixed).** The CX's CP′
frames were on the line, valid, from 20.53 s, one every 181 ms. We
accepted the first one at 23.37 s. On the calls where that took longer
than about 2 s, the CX retrained. To establish this I demodulated the CX's
upstream independently, outside the receiver: blind CMA, 4-point
decisions, GPA descrambler, Table 14 framing. Its frames carry the CRC at
273:288 (remainder 0), then **one** zero fill bit, and the next frame's
sync starts at bit 290. Table 14 asks for three fill bits. Our framer
rejected every such frame on its fill bits (`structure` reject). The two
ones it had read as fill also left the next sync two ones short, so that
frame was missed as well. Fill bits now gate nothing (`vpcm_cp.c`, like
the reserved bits). Ones read as fill go back to the sync counter
(`v90_cp_rx.c`). `vpcm_loopback_test`'s new short-fill case accepts 0 of
6 back-to-back frames on the old code (3 syncs, 3 structure rejects,
exactly the live signature) and 6 of 6 now. Live, the renegotiation's CP
now decodes on every frame (`source=spandsp`, every 60-80 ms). In
replay, CP′ is accepted at 20.88 s instead of 23.16 s.

**2. The 4-point locator trained in the wrong place (fixed).**
`v90_t3_blind_locate()` assumed E is recognised a few dozen symbols after
the 4-point CP′/E ends, and trained on the 600 symbols ending 60 before
E. On the CX, E is recognised about 380 symbols after that, so the window
was mostly B1 and data. It trained to 0.27 and returned −1 without
logging. It now steps back one window per packet, up to 1 s, until a
window trains cleanly. Offline it finds the CX's CP′/E at a 0.0013
decision error (28.8 dB), ending exactly where the template search put
B1.

**3. 31200 is more than this upstream carries (open).** We always offer
the 3200-baud maximum in MP. Nothing measures the upstream before MP.
At 28.8 dB a 31200 constellation (power ≈ 725, about 1000 points) is
noise-limited. The template fits 60% (95% is needed), and the data
decodes white (distance to grid 0.68) at every rate the receiver
assumes. The same line with `ME_V90_UPSTREAM_MAX_BPS=24000`, live
(`cxfix24000-b1`):

- **B1 template fit 100%**, B1-era distance to grid 0.077, data symbol
  error 0.12-0.19.
- V.42 LAPM connected. The CX reported **`CONNECT 50667`**: its first
  V.90 connection.

The cap alone is not the fix. Of three 24000 calls, one is above. One was
declined at INFO1a. On the third (`cxfix24000-b3`) the template again fit
only 60%. The step-back found no 4-point CP′/E either: with CP′ now
accepted early, the T/3 capture was armed only 1280 samples before E, so
the CX's CP′/E was never in the receiver's history. The three 31200 calls
reached DATA twice. Neither acquired B1.

It did not last. The upstream symbol clock is about −127 ppm from ours,
and the decision error crept from 0.12 to 0.34 over 3 s. That set off two
§9.6 renegotiations (to 21600, then 19200). The CX retrained during the
second, and the call fell back to V.34. Holding that timing in data mode
is the next layer after B1.

The CX also retrains exactly 2.0 s after our TRN2d starts if it has not
recognised our MP (`cxfixnone-2/-3`, `cxup-21600`). It recognised MP on 2
of 5 Phase 4 attempts. That gate is downstream, and the B1 work does not
touch it.

**Measured rate, and the data path behind it (22 October 2026).** Five
changes, each checked offline against the recordings and then live:

1. **The MP's upstream offer is measured (`v90_upstream_measure_locked()`).**
   The T/3 capture now starts when CPt is accepted, not at CP′. During our
   500 ms TRN2d the CX sends CPt/SCR/CP, all 4-point (our Jd bit 47 is 0).
   The T/3 equaliser is trained on the newest 600 symbols, and the SNR
   caps the offer. Calibration, replayed with the real echo reference:
   SmartLink 36.9–37.3 dB, RasFinder 35.4–36.4 dB (both carry 31200),
   CX93001 28.1–28.6 dB. The rule: 31200 needs 35.0 dB, and each
   2400 bit/s less needs 2.0 dB less, so the CX is offered 21600 and the
   others are not capped. `ME_V90_UPSTREAM_NO_SNR_CAP=1` turns it off.
   Live at 21600, B1 is acquired at a 99.9% template fit, the upstream
   settles at 0.044, LAPM comes up and lines cross both ways
   (`cxfull-2`). An attempt to use the T/2 receiver's Phase 3 TRN for this
   was discarded: it read 4.6 dB on six unrelated calls.
2. **The timing loop starts at the measured clock offset.** The baud-line
   phase of the T/3 history before B1 gives −44 to −46 ppm on the CX,
   matching what the loop converged to. Before this, the loop took ~2.5 s
   to pull in from zero.
3. **The fractional timing actuator is a windowed sinc, not linear
   interpolation.** At 0.21 of the T/3 rate, linear interpolation passes
   0.79 at a fraction of 0.5 and 1 at a fraction of 0. A −45 ppm offset
   sweeps the fraction through a whole sample every 2.1 s, so the
   equaliser chased a gain change at the band edge. On the CX's 21600
   recording the radial error grew 0.17 → 0.37, with the gain wandering
   +2% then −4%, while the input level held to 0.15 dB. With the 8-tap
   sinc, the gain holds to ±0.2% and the error stays at 0.05.
4. **A repeated, identical B1 window settles at once.** The out-of-sample
   check read 0.00206 against a 0.002 "good" line (passable by a factor
   of two) on all seven windows of `cxfull-2`. Each window was the same
   B1 at the same place. The call spent six retries, 3 s, before
   settling, and each look was a 25–44 ms media callback.
5. **(Step-back, CP framing: see above.)**

**What still breaks the CX upstream, measured.**

- **Our callback stalls move the gateway's playout, and with it our
  echo.** In `cxfull-2` our RTP sends stalled 53–64 ms every 0.54 s from
  23.9 s to 26.6 s. Over the same period the echo on the wire moved in
  5 ms steps: 1882 → 1922 → 2042 → 2082 → 2122 samples. The line echo
  canceller's tracker followed each move, but too late, and the upstream
  broke every ~6.4 s, each time just after a move. Change 4 removes most
  of those stalls. One template fit is still a 25–44 ms callback.
  Holding the tracker (`ME_LEC_NO_TRACK=1`) is worse, because the Phase 3
  fit is already stale by data mode.
- **The CX recognises our MP on about 40% of Phase 4 attempts.** It
  retrains exactly 2.0 s after our TRN2d starts. At 8000T TRN2d, 2 of 3
  attempts got past MP. Too few calls to decide.
- **A false E can fire when the CX never acknowledges.** Accepting its
  plain CP early arms our E watch. If the CX then degrades (it is about
  to retrain), the watch fires and we go to DATA with no B1 to find
  (`cxsnr-3`, `cxsettle-2`).

## Eicon, 8 October 2026: clean LAN results and native V.34 corrections

Using our analogue caller against Eicon endpoints 7910 (PCMU) and 7900
(PCMA), the current-source LAN build passes V.90 checked echo: 10 and 30
201-byte lines respectively, at 56000 downstream / 31200 upstream.
The simultaneous PCMU capture has 4257 upstream RTP packets with no loss
and 536875 continuous exact decoded samples at the card input; no card CRC
errors. Earlier Mac failures show actual packet loss after entering the
cryanfw WireGuard tunnel, verified by captures at both ends.

Native V.34 on the clean LAN exposes two additional defects: exact
Table-18 J(16) was forced to J(4), and the selected 16-point Phase 4
constellation added 10 dB because its energy was not normalized. Corrected
per V.34 10.1.3/10.1.3.3/10.1.3.8/10.1.3.9, native V.34 now passes ten
201-byte echoes in each law at 31200 upstream / 21600 downstream, with
Eicon aborted/CRC 0/0 on both calls. Details and artifact paths are in
`eicon_rtp_causality_20261008.md` and `v34_tx_eicon_audit.md`.

### Menu ZMODEM upload and download

`reference-data/artifacts/eicon-zmodem-20261008/` tests both transfers on one Tower LAN
V.90 PCMU call using the corrected isolated build. Menu option 2/Z receives
65536 binary bytes (including every byte value) with an exact SHA-256 match,
in 20.61 s measured by the card menu, approximately 3179 bytes/s. Option 3/Z
then sends 65536 bytes of the menu's repetitive text payload; the downloaded
file matches the generator exactly by SHA-256 and length, completing in
2.82 s locally. The download payload is compressible under V.42bis, so that
elapsed time is not an uncompressed line-rate benchmark. Both lrzsz commands
exit 0 and the menu reports Transfer complete. Upload test files are
verified and then discarded by the menu's existing implementation.

`tools/eicon_zmodem_test.py` repeats the checks with exclusive binary-safe
PTY ownership by sz/rz, preserving the ZMODEM headers after textual prompts.
Run it inside the LAN modem build; it uses the isolated 5078/14600 ports.

## Phase 2 transmit contracts, 22 October 2026

The transmitter corrections address three independent wire defects:

- **INFO0d nominal power (V.90 Table 7, bits 29:32).** The declaration was
  fixed at -13 dBm0 even when the selected Phase 2 level was -10 dBm0.
  It now follows the existing transmit gain calibration, rounded and bounded
  to Table 7's -6..-21 dBm0 range. This changes signalling, not waveform gain.
- **INFO0d final fill (Table 7, bits 58:61).** The stage initializer could
  reset the differential point before the last fill bit was emitted. Save
  that baud's point before changing stage; contiguous recovery repeats retain
  its differential history. No sample or baud is added.
- **INFO1d repetition (8.2.3.1 and Table 9).** The generic INFO1c path added
  eight bits and rounded to a byte, making each digital message 120 bits
  instead of 109. Digital INFO1d now sends four contiguous 109-bit messages,
  preceded by one arbitrary-phase point for the group. V.92 Table 17 uses
  the same message length. Ordinary V.34 framing is unchanged.

`v34_phase4_16pt_test` checks the production generators' differential output:
CRC, final fill, exact frame boundaries and recovery repeats, in both PCM
laws. Power checks select -6, -10, -14 and -21 dBm0 and independently measure
Tone B and L2 after G.711 encode/decode; each is within 0.25 dB of the
declaration. These checks fail against the pre-change transmitter: stale
power, final fill and INFO1d length each have an independent failing check.

The review also found undefined signed left shifts in the Q7 precoder
projection (V.34 9.6.2/Table 11). Multiplication by 128 retains the same
scale for negative constellation coordinates. The complete generator test
passes UBSan after that correction; its directly included transmitter is
instrumented, while the linked SpanDSP archive is not.

Build verification exposed a separate stale-object trap: `make clean`
deleted all dependency files but omitted some test objects, including
`v34_hdx_test.o`. The old half-duplex test produced 102 failures; compiling
the same source afresh restored the nonlinear-primary case with zero payload
errors. Clean now removes all root and tools object files before the
existing explicit cleanup. Validation used a clean application build and a
clean vendored SpanDSP build.

Final validation: `make -j6` builds the application and tests; the runner
with `-j 6 tests/fast.list tests/slow.list` completes **615 passed, 0 failed**
in 223 seconds after integrating the newer upstream receiver corrections.
Logs: `test-logs/dsp-review-integrated/`. The equivalent cleanup fix already
present upstream is retained. The two multiline SIP
tests require localhost socket permission, which the initial sandboxed run
lacked. The K56flex RX rollback and V.FC/USB bridge work already pending in
this working tree are separate from these transmitter corrections.

These are transmitter conformance results, not hardware qualification or
evidence that any particular peer's training failure is fixed. A new live
comparison must check our transmitted tap and complete checked payload
traffic before claiming an interoperability improvement.

## CX93001 Ja recognised by template (23 October 2026)

**Symptom.** Six of six CX93001 V.90 calls on CT 117 selected V.90, then the CX
retrained 3.4 s after Phase 3 began and finally declined at INFO1a; the same
build had reached data mode on 21-22 October. A build of 191312a0 behaved the
same, so the line, not a code change, had moved.

**Cause.** V.90 9.3.2.4: the analogue modem sends TRN then Ja and retrains if no
Sd-to-Sd-bar transition arrives within 1500 ms of the start of Ja. The CX's
TRN lasts ~2 s and its Ja descriptor is the same in every call (N=119 LSP=124
LTP=126, identical across `cxfull-2` and `cxsettle-2`). On the failing calls the
Phase 3 equaliser had been conditioned on a late PP start (`onset 92 ago`, PP
residual 0.62 against 0.26, TRN lock 63% against 98%), so the Ja bits carried
too many errors for any frame's CRC to pass -- yet the frame IS captured: on
hypothesis 8 it agrees with the known frame at 77% over 1800 bits (noise: 50%).
We waited for a CRC-valid descriptor, the CX got no Sd, and it retrained. The
500 ms bound of 9.3.1.3 never started because that clock keys on a heuristic
Ja candidate, and the CX has no TRN-to-Ja gap to offer one.

**Fix.** `v90_ja_template_scan()` compares each hypothesis' newest Ja bits with
a 384-bit stretch of the CX's frame body; 70% agreement is 8 sigma from
chance, and 9.3.1.3 makes Sd follow the receipt of Ja, not a valid CRC. On a
match the engine answers with the CX's own descriptor (`v90_dil_load_cx93001`).
`ME_V90_JA_TEMPLATE=0` disables it. `v34_v90_copy_phase3_ja_bits_from()` copies
only the bits that arrived since the last look.

**Result.** Offline, the failing tap now recognises Ja at 281/384 (fixture
`reference-data/artifacts/cx93001-ja-crc-fails-20261023`, in `fast.list`).
Live, 3 of 4 calls recognised Ja and sent Sd/TRN1d/Jd; one completed Phase 3 and
reached Ri and Phase 4 CP before the CX retrained (the known MP-recognition
gap), and one lost the CX's S after Jd. Arming Phase 3 tracking after the TRN
refinement was tried and changed the Ja agreement by 0.8 points; not kept.

**Jd S-wait widened (same day).** With Ja recognised, the CX's S after Jd arrived
21324-32364 Jd symbols in (2 of 5 calls) -- it uses 9.3.2.7's whole 5000 ms,
counted from its own detection of Sd, and we then need the S's 128T and the line
watch. The resync budget (5100 ms - TRN1d + 4000 symbols = 24796) had expired
on calls where the S was found a few frames later. `v90_jd_s_wait_symbols()` now
allows 12000 symbols of round trip and detection (`ME_V90_JD_RTD_ALLOWANCE`).
Live (CT 117, 5 calls): 2 reached CPt/TRN2d/MP, and one completed the whole
startup -- CX recognised MP (data-mode CP drn=15), MP' and E exchanged, "DATA
upstream=12000 downstream=46666" -- then failed at T/3 4-point training
(decision error 0.0134) and B1 acquisition (fit 56-63%). The 4-point SNR before
MP read 19.4 dB that day against 28.5 on 22 October, so the offer fell to
12000 bps. The other 3 calls never got an S (the CX retrained during Jd).

**T/3 4-point training gate (23 October, not yet live-validated).** The CX's
4-point CP'/E signal measured 19.4 dB on the one call that reached data mode;
`v90_t3_blind_acquire()` trained it to a decision error of 0.0134 and rejected it
against a fixed 0.01 (-20 dB) -- below the line's own noise floor (error ~ 1/SNR).
The gate is now 0.03; an unconverged filter reads 0.05 or more, which
`v90_t3_blind_locate()` already rejects. The following 8-call run never reached
this stage (Ja recognised on 5/5 but the CX sent no S after Jd), so the effect is
unmeasured. S arrival is not explained by our TX stalls (checked against
rtp-tx.csv gaps after Sd on 15 calls).

**Why the CX sometimes never sends S after Jd (23 October, measured).** The CX
goes silent 0.60 s after our Sd starts and resumes *exactly* 4.10 s later on every
one of 16 calls (rx tap, `lag.py`): then it sends S if it has decoded Jd, or its
Tone A retrain if not. That instant does not move with TRN1d length (8004T and
20004T alike), RTP jitter (no correlation with >25 ms TX gaps, no seq/ts
discontinuities), or the pre-Sd wait. The CX's own `AT&V1` after a failed call shows
Rx LEVEL 215 / Line QUALITY 255 / EQM 0 (never measured) and Highest Rx State 62, and
on the one success level 10, quality 64, state 67, EQM 00E5: on failures it never
completes receive-side training on TRN1d/Jd, so the channel it hears is the
suspect, not our Jd timing. A 500 ms pre-Sd wait (`ME_V90_SD_DELAY_MS`, new,
default unchanged) completed Phase 3 on 3/6 calls against 2/6 for 0 ms -- no
evidence either way. Success over the day ran 2/5, 3/5, 0/8, 1/6, 1/10 on the same
build: the rig itself drifts.

## False E from an unqualified streaming decoder (23 October 2026)

A new wired CX93001 call reproduced the previously noted false-E path.
With `ME_V90_TRN2D_SYMBOLS=8000` (7998 transmitted symbols after frame
alignment), `cx-work-20261023-trn8k1` accepted CP from the batch decoder,
then reported upstream E at TRACE +21143 ms and entered DATA. Its streaming
framer had accepted **zero** frames (`cp_valid=0`). Independent DQPSK/GPA
recovery of the RX tap finds CRC-valid **unacknowledged CP** continuously
from RX-file 20.740313 s through 23.868750 s: no E/B1 transition occurred
there. B1 searches on that continuing CP scored 17–20% and stalled media
callbacks for 21–48 ms. These were searches for a B1 the peer had not sent.

The engine now qualifies its streaming E watch only after that same stream
has delivered an accepted CRC-valid CPt/CP. Rejecting a frame and changing
its hypothesis revokes that qualification and clears the ones counter;
new calls/retrains reset both. A batch CP still prepares the upstream rate,
but cannot validate another demodulator's bits. V.90 9.4.1.4 explicitly
allows E instead of a decoded CP prime, so the qualified E alternative is
retained. Sections 9.4.1.6 and 9.4.2.4–.5 require actual E before B1.

When the batch decoder recovers CP prime and the streaming path remains
unqualified, the existing independently validated B1 search is now also
available on a G.711 frontend. It reports no E and releases no bits before
its full B1/out-of-sample checks pass. This preserves A-law engine-pair
payload delivery when the live CP hypothesis loses lock; requiring a live
CRC without that recovery regressed two existing A-law rows.

Regression: paired first-24-second taps in
`reference-data/artifacts/cx93001-unqualified-e-20261023/`, now in
`tests/fast.list`. Pre-change synchronous echo-reference replay falsely
reports E at +22100 ms. Corrected replay accepts batch CP, then streaming
CP, with no E/DATA in the prefix. This is a negative handover regression;
it cannot qualify subsequent peer behavior after our first divergent TX.

**Our own TX checked first.** On the preceding default-TRN2d baseline,
independent spec decoding recovers all 11322 TRN2d bits as ones and validates
336/336 MP CRCs. On the failing 8000T call, the independent waveform
generator reproduces **all 7998 magnitudes and all 7998 signs exactly**
from the peer's CPt (Ucodes 97/85/42/41, Sr=1, ld=1, a1=1, other
coefficients zero). That clears the generated sequence, not the waveform
the CX ultimately hears through its analogue path.

**Live candidate limits.** Two candidate calls used the same 8000T setting.
The first retrained 2 s after TRN2d, before data CP; the second recovered
repeated CRC-valid CP on the streaming path, remained in MP/MP prime with
no false E/DATA, and followed the peer's retrain at +29204 ms. Both fell
back to V.34/LAPM. Neither establishes sustained V.90 payload or a startup
pass-rate improvement. The unresolved gate is still the CX recognizing our
MP and returning CP prime/E. Do not change the default TRN2d duration on
this evidence.

Baseline executable SHA-256:
`c45298f20df66df783a7e8c3bd2bd200d14d4a5c8195aa857d38e6b6bf5dd627`;
candidate:
`19218ec1bc18939758864a4902fa61a478b4d08e73d023bb41229d0275dac65c`.
Both use CT 117 `/root/mnp-live`, with the pre-existing deferred line-echo
fit and V.34 working-tree changes. The candidate changes only the engine's
E qualification and CP-prime recovery from that baseline.

Validation: full fast/slow run **620 passed**, with only the two localhost
SIP tests denied socket access by the sandbox; both pass when rerun with
localhost access (**622 tests passing across the runs**). Logs:
`test-logs/cx-e-qualified/` and `test-logs/cx-e-qualified-sockets/`.

Retained full call evidence, independent decode output, source diff, test
summaries and SHA-256 manifest: `reference-data/artifacts/cx-work-20261023/`.
The completed baseline and both candidate fallback calls each delivered
all 20 numbered lines exactly once, in order, in both directions; these
are V.34 payload results. The false-E V.90 call delivered none.

## RTP path checked at both PBX legs (23 October 2026)

The earlier route correction to Grandstream/6005 was itself wrong: it used
an older MNP note. `cxfull-2`, `cxsettle-2` and all the new V.90 server logs
identify the current caller as **6314, AudioCodes 1.4**. The CX dials **2904**.
The MP-114 registers at **10.69.70.221**; the PBX is **192.168.88.122** and
CT 117 is **192.168.88.230**. The host also has a direct wired VLAN-70
address, **10.69.70.16**. No network/gateway/PBX configuration changed.

Two further calls used the same candidate binary and 8000T TRN2d setting.
Call 1 failed at MP and fell back to V.34/LAPM. Call 2 reached two V.90
Phase-4 attempts; the first retrained ~2 s after TRN2d, the second kept
sending unacknowledged CP while we stayed in MP/MP prime, then retrained.
It never connected. Neither call qualifies V.90 payload.

**Engine to wire, call 1.** Host Ethernet capture contains 4711 TX packets,
753760 payload codewords, byte-identical to the complete TX tap, with no
sequence/timestamp gaps. The reverse 4709-packet wire stream matches the
RX tap over 752000 aligned codewords with zero mismatches, at a constant
1760-sample tap offset. That offset includes jitter-buffer/startup delay;
it is not a physical propagation-delay measurement. Host TX's largest
packet interval was 54.36 ms; RX's was 28.41 ms.

**Both PBX legs, call 2.** All 2599 downstream packets, 415840 codewords,
pass from CT 117 through the PBX toward the gateway in identical order,
with identical SSRC/sequence/timestamp and payload. The gateway-egress
payload is also byte-identical to our entire engine TX tap. All 2597
upstream packets, 415520 codewords, are identical across the reverse PBX
bridge. There are no captured sequence/timestamp gaps. This clears
transcoding, byte replacement and packet omission at the captured PBX
relay; it does not prove delivery to the gateway or its D/A playout.

**Gateway RTCP reports a downstream concern.** Its cumulative-loss counter
is 0 near the first packet, 2 at +4.79 s, 4 at +10.31 s, 5 at +25.77 s,
6 at +33.11 s, and 7 at +37.69 s (relative to the first RTP packet in the
PBX capture), remaining 7 through +48.37 s. The two senders' other reception
reports show no loss. This puts the reported loss beyond the captured PBX
egress. RTCP alone cannot distinguish network loss from gateway receiver
behavior, locate each missing packet, or prove it caused MP rejection.
The PBX-egress largest TX gap was 46.02 ms; the second MP interval includes
that gap. Captures reported zero kernel drops.

Reproduce the packet-identity, payload and RTCP checks with:

```sh
python3 tools/rtp_path_check.py \
  reference-data/artifacts/cx-wire-20261023/call2/pbx.pcap \
  --source 192.168.88.230 --relay 192.168.88.122 --peer 10.69.70.221 \
  --tx-tap reference-data/artifacts/cx-wire-20261023/call2/live-tx.g711
```

The diagnostic requires a relay that preserves RTP identity. It reports
changed bytes, missing/added packets and reordered/duplicate identities;
an empty capture is never a positive transparency result. Its fast-tier
negative controls include a changed mu-law negative-zero codeword, loss,
reordering, duplication, sequence wrap, a changed timestamp, RTP extension
and padding, capture truncation, compound RTCP and signed cumulative loss.
They use the RFC 3550 6.4.1/.2 reception-block layout, cross-checked against
the vendored `pjmedia/rtcp.h`.

**Direct wired isolation was blocked before training.** The identical
binary runs on vmhost with CT 117's existing loader/libraries, bound to
10.69.70.16, and can directly INVITE the gateway without registering or
changing infrastructure. Both CX auto-answer and explicit first-RING ATA
attempts fail to complete SIP answer setup. The second capture proves why:
the gateway sends final `200 OK` and BYE to **192.168.88.122:5060**, despite
Via/rport and Contact naming **10.69.70.16:5098**. The PBX answers BYE with
`481 Call/Transaction Does Not Exist`. The direct caller sees only ringing
and one-way early RTP. These calls cannot compare V.90 audio or packet-loss
performance. Both ended on-hook, CX S0 restored to 0, all test servers and
capture processes stopped.

Raw pcaps, matched taps, transcripts, reproduction scripts, JSON reports
and hash manifest: `reference-data/artifacts/cx-wire-20261023/`. This is
retained local evidence, not an added hardware qualification. The remaining
software timing concern is measurable Ja-search work: call 1 logged three
21–22 ms RX callbacks, of which 14.7–16.1 ms was the DIL/Ja search. Reducing
that work without changing which template windows match is a concrete next
step; it does not by itself resolve or explain the RTCP loss reports.

## Ja template comparison cost reduced without changing matches (23 October 2026)

The byte-per-bit template loop dominated an instrumented replay of the
21–22 ms live callbacks noted above. Replace eight scalar comparisons
with an unaligned-safe `memcpy`/XOR/popcount over eight 0/1 bytes. The
capture API and template both produce only 0/1, so each differing bit
contributes exactly one set bit. Byte order is immaterial. Rejected windows
may stop up to seven comparisons later, but accepted mismatch counts and
which first window is accepted are unchanged. The 384-bit window,
115-error budget, hypothesis order, scan cursor and V.90 9.3.1.3 timing
policy are unchanged; no signal constants or sample accounting change.

Instrumented offline replay of `cx-wire-20261023/call1`, 213 template calls
and 530 surrounding DIL/Ja search calls on each arm:

| Host | Template total before / after | Whole search total before / after |
|---|---|---|
| Mac ARM64 | 177.552 / 9.809 ms (18.1x) | 209.529 / 39.882 ms |
| Wired Linux x86-64 | 215.813 / 17.898 ms (12.1x) | 252.811 / 54.796 ms |

On Linux the largest template invocation was 2.600 / 0.221 ms; the largest
whole-search invocation was 3.283 / 1.301 ms. These are one controlled
replay per host/arm, not a live real-time guarantee. Temporary scope timers
were identical on both arms, accumulated counts/total/max without per-call
printing, and are absent from the delivered binary. The Linux candidate
was rebuilt after profiling and its SHA-256 matches the uninstrumented
candidate saved before profiling.

Three independent engine replay inputs (noisy Ja, false-E regression,
second wire-captured call) retain the same hypothesis, score, capture-bit
position and sample-clock recognition time. Their complete generated TX
taps are byte-identical over **94880 + 192000 + 415840 = 702720** codewords.
This checks implementation equivalence on fixed inputs; it does not claim
hardware behavior after a divergent transmission.

`v90_ja_match_test` exercises every error count at all eight alignments,
including the 115/116 boundary and non-word-aligned lengths. The Linux
ASan/UBSan build passes. Mac ASan stalled in shadow-memory initialization
before main, so no Mac ASan result is claimed. Full fast/slow validation:
**622 passed**, with only the two localhost socket rows denied by the
sandbox; both pass on their required-access rerun (**624 rows passing
across the runs**). Logs: `test-logs/cx-ja-cost/` and
`test-logs/cx-ja-cost-sockets/`.

Four live calls were alternated **A1/B1/A2/B2**, baseline/candidate, same
8000T TRN2d, `AT\N2`, `ATS7=60`, V.90 +MS bounds and a 15-second payload
hold after CONNECT. All calls recognized Ja. Neither arm had a
Ja-attributed RX callback over 20 ms in this batch, so it cannot establish
a live stall-rate or acquisition pass-rate improvement. None qualified
sustained V.90 data:

- A1: V.90 MP retrains, then V.34/LAPM at 4800.
- B1: valid batch CP prime, V.90 50666/21600 DATA announcement, but upstream
  B1 never acquires; the CX never CONNECTs. Its CP-prime search explicitly
  disables the four-point/blind fallback. The best template fits 61% and
  repeated searches make 21–56 ms callbacks. Independent raw demodulation
  confirms CP ends near RX-file 20.59 s; later symbols cease being 4-point.
  This is an acquisition lead, not proof that enabling blind fallback will
  recover data. Our own DTE later prints `CONNECT 50666/V90` after the
  error-control timeout falls back to V.14, despite the missing upstream
  lock. That is a separate CONNECT-gating defect to fix.
- A2: a streaming CP validates; E is accepted at +30900 ms, just 60 ms
  before the peer-retrain event. No V.90 link. This still needs a check
  against the raw retrain tone before treating the E as real.
- B2: V.90 retrains, then V.34/MNP at 21600; the short payload hold is not
  a sustained-link qualification.

Baseline Linux binary SHA-256:
`19218ec1bc18939758864a4902fa61a478b4d08e73d023bb41229d0275dac65c`;
candidate:
`ac4346df6274a4a2825518c9338f92d60a576e3def4457a2426687931d7396e4`.
Both retain the pre-existing deferred echo-fit/V.34 working-tree changes;
the comparison changes only this matcher. All live test processes stopped.
Evidence, profile sources/logs, replay equivalence, matched taps and manifest:
`reference-data/artifacts/cx-ja-cost-20261023/`.

## DTE CONNECT gated on upstream B1 (23 October 2026)

`cx-ja-B1` exposes an actual DTE defect, not only an optimistic engine
log: after seven failed B1 windows, the data stack's optional +ES fallback
reports `DS_LINK_FALLBACK` and the DTE receives **CONNECT 50666**, despite
no upstream carrier. The fallback callback previously checked only
whether a CONNECT had already been reported. V.90 9.4.1.6 requires B1
reception before turning on circuit 109; optional error control does not
relax that requirement.

Native V.90 CONNECT paths now require acquired, non-lost upstream carrier
and completed downstream startup. The data stack remains running so that
acquisition can deliver ODP/LAPM/MNP normally. If framing/link readiness
arrives first, the RX callback reports the deferred CONNECT when upstream
acquisition succeeds. This changes the DTE result, not the sample stream,
mapper or error-control negotiation. The analogue role, V.92's existing
PCM-upstream lock gate and established-call retrain reporting are retained.

A paired 45-second prefix is tracked as
`reference-data/artifacts/cx93001-connect-without-b1-20261023/`.
`tools/replay_dte_check.py` reads the real PTY under default V1/Q0 settings;
it does not mistake an engine DATA announcement for a CONNECT. Unmodified
replay emits one `CONNECT 50666`; the corrected replay emits none, with
B1-give-up, +ES fallback and CONNECT-deferral log evidence all present.
Both mu-law and A-law V.14 engine-pair rows now require the initial
CONNECT-deferral log and still deliver checked payload in both directions,
so a deferred connection is not simply suppressed forever.

Validation: all 42 focused V.90/V.92 engine-pair rows pass. The full
fast/slow run passes 623 rows; the only two initial failures are sandbox
localhost socket denials, and both pass with socket access (**625 rows
passing across the runs**). Logs: `test-logs/cx-connect-gate/` and
`test-logs/cx-connect-gate-sockets/`. Before/after PTY replay logs and probe
evidence are retained in `reference-data/artifacts/cx-connect-gate-20261023/`.
No new live acquisition success is claimed.

The same capture's standalone upstream probe can set the acquisition flag
via the E/4-point route where CP-prime search fails, but that probe has no
live echo cancellation and no decoded-FCS assertion. It is evidence for
investigating the CP-prime/blind policy, not permission to enable a weaker
acquisition path or claim working payload. That remains open.

The forced-E probe was subsequently checked at its decoded-bit output:
`V90_REPLAY_QUIET=1 V90_REPLAY_BITS_OUT=/tmp/cx-e-probe.bits
./v90_upstream_replay
reference-data/artifacts/cx93001-connect-without-b1-20261023/live-rx.g711
ulaw 3200 21600 20.8 2.95`. It publishes 526,716 bits and sets acquired,
but `tools/hdlc_bit_check.py` finds **zero valid complete frames**, 1,008 bad
complete frames and 1,051 aborted segments. This is a negative diagnostic,
not a validated alternative to the CP′ search: forced E and absent echo
cancellation both limit the experiment. Do not enable blind acquisition on
the strength of its acquired flag. The replay's optional ASCII bit output
allows independent CRC checking; `V90_REPLAY_QUIET` suppresses forced-mode
FLOW logging without changing the receiver.

### Nonzero B1 trellis-state probe (23 October 2026)

The same 45-second capture was tested with temporary offline builds, leaving
production sources and binaries unchanged. Sweeping 9600..31200 in 2400-bit/s
steps at 3000 and 3200 baud finds the strongest raw-template fit only at the
negotiated 3200/21600 (58.4%; other supported combinations at most 30.3%).
That does not support changing the negotiated rate to rescue acquisition.

Sweeping initial encoder states 0..15 instead finds **97.7%** at state 4,
GPA/16-state trellis, against 58.4% for the default zero state. The raw
standalone probe still rejects its out-of-sample lattice distance (0.736).
With the whole engine and recorded TX echo reference, state 4 fits **99.9%**,
passes the existing validation after a repeated window (distance 0.227),
and acquires B1. This is evidence that the zero-state template misses this
captured B1; it does not establish why the peer differs from the reset in
V.34 10.1.3.1. The plain V.34 receiver already searches nonzero states for
a different captured peer; the V.90 T/3 path currently does not.

The acquired engine emits clean all-ones windows at 0.1 and 0.3 seconds,
then deteriorates by 0.5 seconds. Its decoded bits have **zero valid HDLC
frames**, 680 bad complete frames and 752 aborted segments. Two independent
negative controls do not recover frames: freezing echo-delay tracking gives
0/1016/987 (valid/bad/aborted), and disabling V0 phase acquisition gives
0/684/747 with the same early deterioration. Neither control is a proposed
production change. Constant ones alone remain insufficient payload proof;
replay cannot validate the peer's reaction to divergent transmission.

Temporary sources, sweep logs, compressed decoded bits and checksums are
retained under `reference-data/artifacts/cx-b1-state-20261023/`. The next
acquisition change should search states with bounded work, preserve the
complete-frame and out-of-sample gates, and then be graded on live framed
payload rather than its acquisition flag. No fixed state-4 exception is
justified, and sustained data reception remains unresolved.

### Rejected B1 windows preserve prepared parameters (23 October 2026)

A bounded state-refinement candidate exposed a separate state-management
bug: loading a window's best template wrote its trellis and scrambler into
the durable receiver settings **before** held-out validation. A rejected
noise window could therefore replace the prepared 16-state code with the
64-state code for later searches. Those assignments now occur only at the
validated acquisition commit point (V.34 10.1.3.1); fitting and validation
thresholds are unchanged. The standalone replay checks that an unacquired
run preserves both prepared parameters. Against the paired 45-second CX
fixture that assertion fails with the previous receiver and passes with
the corrected receiver; the negative capture is now a quick-tier row.

The first general state-refinement candidate was **not shipped**. It found state 4
at 99.9% without a special-case override, but the actual-PTY regression
then reports CONNECT followed by garbage. Acquisition alone is therefore
insufficient to accept this candidate. Its source, decoded bits and PTY
log are retained as `candidate-*` in the same local evidence directory.
The original no-CONNECT regression remains required. This is a controlled
negative result, not successful hardware or sustained-data qualification.

Validation: clean rebuild; full existing suite 623 passing, with only two
sandbox socket-bind failures; both socket rows pass with access. The ten
focused replay rows, including the newly added negative row, also pass:
**626 distinct test rows passing across the runs**. Logs are under
`test-logs/cx-rejected-hypothesis{,-focused,-sockets}/`. The regression's
previous-receiver negative control exits 1 with `rejected B1 changed
prepared trellis or measured scrambler`.

### Tracking controls on the acquired capture (23 October 2026)

Isolated builds based on `5f8b263e`, with the captured state-4 template
override only, reproduce the early deterioration. Disabling each loop
separately still gives zero valid HDLC frames: default 680 bad/752 aborted,
no equalizer DD adaptation 778/814, no timing recovery 971/1011, no carrier
tracking 37/52. The smaller last counts do not indicate success; that arm
publishes fewer bits. No diagnostic override is shipped.

For the default run, mean squared lattice distance over consecutive
320-symbol windows is 0.051, 0.046, 0.132, 0.220, 0.680. With equalizer
adaptation disabled it is 0.054, 0.049, 0.138, 0.225, 0.676: adaptation is
not the cause of this early loss. Local timing-offset sweeps at 1600 and
3200 data symbols do not recover a clean lattice (best 0.600 and 0.618).
Later default-run windows return to small lattice distances but still
decode unstructured bits; a clean lattice alone is not frame recovery.

Generated TX taps pin the replay's limits: production and the state-4 probe
are byte-identical until sample 310240 (**38.78 seconds**), well after the
early deterioration. Both first differ from the recorded live TX at sample
42720 (**5.34 seconds**). Thus these are controlled receiver comparisons on
a fixed recording, not evidence of how the hardware would respond to the
candidate. Retained sources, logs, symbol and bit dumps, TX taps and
checksums: `reference-data/artifacts/cx-tracking-20261023/`. A new live
exchange is still needed to qualify any acquisition change.

### Wired rig prepared; CX93001 disconnected (23 October 2026)

CT117's idle `/root/mnp-live` build now includes the CONNECT gate and
rejected-window parameter fix. Its existing private-header/line-EC worktree
matches this Mac's pre-existing worktree; the two updated source hashes
were verified after transfer. Original sources and executable were saved
under `/root/cx-current-20261023-56624aea/`. The new executable and saved
`sip.current` have SHA-256
`da34f7b5c83dc8d61affe21b702133c478a088f70297510e1ad7ccaf5b84c0e5`.
The paired 45-second actual-PTY regression passes on Linux with zero
CONNECT results, B1 give-up and CONNECT-deferral evidence. No live server
is left running. Build and replay logs are retained under
`reference-data/artifacts/cx-rig-ready-20261023/`.

A new physical call could not start: `/dev/cu.usbmodem246802461` is absent
and pyserial's port inventory has no CX93001. The unrelated FTDI serial
port was not opened. Reconnecting the CX93001 is required for that test;
this preparation is not hardware qualification.

`tools/cx_hold_dial.py` also now cleans up failed and interrupted dial
attempts, rather than exiting before ATH and AT&V1. Guarded escape is
followed by a command terminator (a failed dial may already be in command
mode), hangup and the last-call report; serial and log handles are closed.
The quick-tier helper test exercises NO CARRIER, BUSY, NO DIALTONE,
timeout, interruption and normal CONNECT without touching hardware.
Payload grading is still required separately; a successful dial exit code
does not qualify sustained data.

### Early carrier loss remains visible until recovery (23 October 2026)

The receiver's loss timer previously required the good-symbol baseline to
finish learning. A clean acquired B1 followed by an early collapse could
prevent that baseline completing, so loss was never reported. A controlled
fault test using the retained Apple acquisition prefix followed by seeded
G.711 noise reproduces this: noise beginning at 0.8 seconds leaves acquired
set but carrier_lost clear after four seconds; starting the same noise at
2 seconds does report loss. These are synthetic test stimuli, not modified
hardware evidence or an interop qualification.

The loss timer now operates after acquisition even before baseline learning
finishes, with its existing error threshold and 3200-symbol duration.
Completed loss saturates until the public recovery acknowledgement clears
it; a brief return to the lattice does not prove frame synchronization.
The diagnostic reports whether the baseline is ready instead of printing
its unfinished sum as a settled mean. `tools/test_v90_early_loss.py` checks
clean input, early and late sustained noise, loss followed by clean samples,
a short burst, and clearing through the public API. Reinstating the old
baseline prerequisite fails the early-loss case; removing only the latch
fails the loss-then-clean case.

The engine also used to acknowledge loss even when policy/dwell/caps
prevented starting recovery. That acknowledgement is removed: only actual
recovery clears it. Initial CONNECT additionally waits while rate
renegotiation is pending or active. Deferral logs distinguish missing B1
from lost/recovering carrier.

The captured state-4 diagnostic (still an isolated, unshipped override)
exercises this through the real PTY: before the engine fix it reports one
CONNECT and garbage; with persistent loss and the engine gate it reports
**zero CONNECTs**, with the lost/recovering deferral reason. This addresses
the false-CONNECT symptom of that experiment, not its inability to recover
payload. The production zero-state receiver retains the existing captured
no-CONNECT regression. Sources, negative-control logs and PTY results are
retained under `reference-data/artifacts/cx-early-loss-20261023/`. The CX93001
remains disconnected; no new live hardware success is claimed.

Final validation: **628 test rows passing across runs**: the complete suite
reports 626 passing and only two sandbox socket-bind failures, and both
socket rows pass with access. Final logs are
`test-logs/v90-early-loss-final3/` and
`test-logs/v90-early-loss-final3-sockets/`. The five new controlled cases and
the captured no-CONNECT PTY regression also pass on the idle wired Linux
rig. Its final binary SHA-256 is
`7994490b6d3038dd4fbfa78dc236e311de63ed1d1aa357be51849c6553bae282`;
pre-update binary and Linux logs are saved under
`/root/cx-early-loss-20261023-3ede2ce0/`.

### General B1 initial-state refinement with exact payload (23 October 2026)

The receiver now tries alternate initial trellis states after the ordinary
reset-state templates fail. It refines the strongest existing candidate
only when coarse correlation is at least 40%, using the negotiated code
and measured scrambler in a bounded +/-16-symbol neighbourhood. Each state
gets a separate receive callback. State zero remains the ordinary path;
the complete-frame 95% fit and held-out DATA validation are unchanged
(V.90 8.5.1 / V.34 10.1.3.1). No fixed state-4 exception or weaker blind
acquisition is enabled. A template match does not establish why the
captured peer differs from the specified reset-state B1.

The winning initial state seeds the Viterbi metrics. Best-window snapshots
now retain the matching template, code, scrambler, shaping and mapper
moments with the filter, so settling on an earlier window cannot load the
latest attempted state's template instead. This also avoids running a
32000-symbol mapper rebuild in that restoration callback.

`v90_b1_state_test` generates four-point lead-in, B1 and known PRBS payload
through the actual transmitter, G.711 quantization and the T/3 receiver.
All 16 initial values of the 16-state code pass, along with representative
32/64-state cases, 3000 baud, and 21600 bit/s. Across 22 positive cases,
**1,683,635 known payload bits decode with zero errors**. Training-only and
noise-only cases reject acquisition. The previous receiver fails the
nonzero-state cases. These are synthetic receiver tests, not hardware
interop or error-control qualification.

The captured CX93001 regression now acquires B1 at 99.9%, then reports
carrier loss and emits **zero CONNECTs** with the lost/recovering reason.
Its quick-tier row and fixture README reflect that new acquisition result;
the original raw files are unchanged. This supersedes the first candidate's
false-CONNECT result after the early-loss/acknowledgement fixes, but the
captured DATA still does not establish sustained payload.

Final validation: **629 test rows pass across runs** (627 in the complete
suite; two sandbox socket-bind failures pass with access). The full suite
includes x2 and V.92 paths and follows a clean rebuild after private-header
changes. Logs: `test-logs/v90-b1-states{,-sockets}/`. All 24 new cases, early
loss checks and the captured actual-PTY check also pass on wired Linux.
In isolated callback profiling, the maximum state-refinement callback is
0.665 ms on this Mac and 5.858 ms on wired Linux, below the 20 ms packet
interval in these measurements; this does not claim a live pass-rate gain.
The receiver and new payload-test objects also pass all 24 cases with Linux
AddressSanitizer/UBSan and leak detection; the remaining vendored objects
in that diagnostic link are not instrumented.

Evidence and temporary profiling sources are retained under
`reference-data/artifacts/cx-b1-states-20261023/`. The Linux binary SHA-256 is
`dfdf7c5b96988012e6f341534ae488e5c7e2ccdc03a15aecb795d1f7208fbbbe`;
pre-update sources/binary and logs remain in
`/root/cx-b1-states-20261023-2c572237/`. The CX93001 is still disconnected,
so a new physical exchange and sustained bidirectional payload remain
required before hardware qualification.

## USB full-duplex endurance investigation, 1 November 2026

Using the same `8f56027b…` CT117 binary documented above, simultaneous
4096-byte pseudorandom streams exposed failures that the earlier sequential
32768-byte transfers did not qualify:

- MT5634MU V.90 initially connected at **49333/31200**, verified **8192
  downstream / 4096 upstream bytes at the receiving endpoints**, then stalled. Its final diagnostics report V.34 at
  **4800 downstream**. The 32-second harness endpoint is a traffic timeout,
  not a measured spontaneous carrier-loss time.
- MT9234 V.90 at **46666/26400** twice inserted exactly **one `0xc6` byte**
  downstream: at stream offsets **134588** and **128850**, after about
  **36 and 33 seconds**. Following bytes remain correctly aligned after
  removing that insertion. The second call's saved outgoing LAPM information
  stream independently decodes through the Python V.42bis reference to
  **297962 exact DTE-prefix bytes**. This clears that captured compressor
  boundary, not the complete transmit/mapping path or physical peer.
- MT5634MU V.34 traffic lasted **1338 seconds** before the harness's receive
  timeout, with **1249280 verified downstream bytes**. ATI11 reports **60
  local retrains**; this is not a stable 22-minute physical link.
- The corrected K56 server setup is **`AT+MS=K56`**, not `K56,0`, which this
  implementation rejects. The MT5634 connected **44000/31200**, but our own
  server logged upstream carrier loss **4.565 seconds after DATA entry**.
  Its subsequent DTE `NO CARRIER`/command responses contaminated the pending
  receive buffer; that buffer is not evidence of independent payload corruption.

**First compression control:** with the TI bridge held constant, the
MT9234 compression-on arm failed at **33.488 seconds** with the extra `0xc6`;
turning compression off using **`AT+DS=0` and `AT+DS44=0` on the answerer**
then reached a **180-second checked full-duplex cap**, receiving **733184
exact downstream / 552960 exact upstream bytes at the receiving endpoints**. ATI11 confirms **V90, 46666/26400, LAPM, NONE**,
unchanged initial/final rates, **one local retrain**, and TX/RX frame-error
counts **2/1**. This is an initial diagnostic contrast, not a proven fix or
error-free qualification; alternated repeats and longer holds are required
(V.42bis 5.1/Annex A; V.90 9.4/9.5). The next compression-on start ended
`NO CARRIER`; the next compression-off start connected **4800 V.34**, so
neither supplies a second V.90 endurance contrast. Follow-up holds must
reject a `/V34/` CONNECT rather than count it as V.90.

**Transport/harness limits:** a separate MT9234 call ended when the TI USB
bridge exited on a **5000 ms bulk-OUT timeout**, closing its PTY. An isolated
bridge candidate raises only that completion deadline to **120000 ms**;
it does not retry an uncertain write, change G.711, or change sample timing.
USB backpressure/retrain timeouts and modem carrier loss must be reported
separately. Both arms of the contrast above used this candidate. The earlier
batch stopped at its K56 setup error rather than completing three rounds.
A zero process exit from the scratch stream helper is not a payload pass:
check both endpoints' `summary.json`, final modulation, errors and diagnostics.
`tx_blocks` counts bytes queued at the DTE, not acknowledged peer delivery;
only the other endpoint's `rx_blocks` counts verified delivery. The earlier
status description of 8192 MT5634 bytes "each way" conflated these counts.

Local provenance: `artifacts/usb-endurance/`, including raw mismatching
buffers, AT/stream events, server taps, `tx-frames.txt`, independent decoder
output and ATI11. These runs use an isolated known binary, not the Mac's
pending DSP edits. Do not lower carrier-loss thresholds or blame peer/USB
hardware on these observations alone.

The MT5634 V.90 capture's **28.88-second prefix**, ending before the first
logged 28.884-second resynchronization request, reproduces the receiver's
three failed local timing searches offline. Its fast window error rises
**0.333 → 0.436 → 0.542** despite the last slow average being **0.193**.
Thus that slow average is not evidence that recovery was unnecessary.
The 28.8-second prefix emits **65 CRC-valid HDLC frames**, with **one bad
complete frame and four aborted segments**. This is a fixed-recording
receiver diagnostic with independently fitted echo cancellation, not a live
counterfactual; it does not justify weakening loss/recovery thresholds.
The existing V.42bis and data-stack binaries pass, as do **79 independent
V.42bis interop cases**. Those codec checks do not qualify the physical link.

### Phase-2-consistent upstream cap, alternated MT5634 trials (1 November 2026)

An AT-controlled ceiling was not equivalent to the existing diagnostic
ceiling: the earlier **21600** `+MS` trial still trained at **31200** and sent
**INFO1d N=13 at 3200 baud**, while its MP/B1 receiver expected 21600. The
engine now applies the digital modem's local RX maximum at Phase 2 as well
(V.250 6.4.1; V.90 8.2.3.2/Table 9). Four new software pairs check the actual
peer-decoded advertisement, both call directions, non-ladder rounding and
an additional diagnostic cap. **51 selected V.90/V.92 engine pairs and all
685 fast-tier rows pass.** This corrects the configured-rate negotiation
path, not the subsequent physical discontinuity.

Before changing hardware defaults, an **A/B/B/A** used the same isolated
`8f56027b…` Linux binary, MT5634 bridge and compression-off setup throughout.
A left the upstream ceiling at 31200; B used
`ME_V90_UPSTREAM_MAX_BPS=24000`, which already binds Phase 2/INFO1d/MP/B1.
This tests the existing coherent cap, **not a new Linux build of the AT fix**.
Both B calls advertise N=10 and reach V.90 DATA at 24000; neither is a
verified-traffic success:

| Arm, in order | Receiver-verified downstream / upstream bytes | Classification |
|---|---:|---|
| A1, 31200 | 327680 / 167936 | Both endpoints reach the 60-second cap. ATI11 confirms V.90, unchanged 49333/31200, zero local retrains and one remote retrain. |
| B1, 24000 | 0 / 0 complete checked blocks | No verified stream; upstream resynchronization 1.145 s after DATA, later V.34 fallback. Client reports NoEC rather than a qualifying LAPM connection. |
| B2, 24000 | 0 / 0 complete checked blocks | Server reports V.90/LAPM CONNECT but both streams time out with partial blocks; upstream resynchronization 2.683 s after DATA, final ATI11 V.34 at 4800 downstream. |
| A2, 31200 | 315392 / 155648 | Both endpoints reach the 60-second traffic cap, but USB/AT cleanup times out and no final ATI11 is obtained. Not a fully qualified V.90 pass. |

The MT5634 bridge logs bulk-OUT timeouts during A2 cleanup. That transport
failure is distinct from its completed traffic hold; do not count the latter
as a clean end-to-end second pass. The runner stops further dialling on the
cleanup error. **No 30-minute hold was promoted.**

The B1/B2 receive observers contain **5502/2855 RTP packets, zero packets
missing at the end**, respectively. This does not locate the impairment or
clear the entire network. Both later log echo-delay changes; log interleaving
and a later delay estimate do not prove such a change caused the original
collapse. Neither loss/recovery thresholds nor default rates are changed:
**this comparison argues against shipping a lower default**, not for it.

Local provenance: `artifacts/usb-endurance/connect-{a1,b1,b2,a2}-mt5634/`,
`connects.log`, the two `connect-b*-gap-audit.json` reports and
`test-logs/v90-connect-{ceiling-final,ceiling-wire,fast-complete}/`.
The isolated hardware binary does not contain the pending local DSP work;
that work was left untouched.

### Insertion audit beyond the compressor (1 November 2026)

The MT9234 corruption is not limited to an inserted `c6`: another checked
stream inserts **`be` at downstream offset 8482**. A receiver-side comparison
of actual recorded **transmitted G.711 codewords**, not just the compressor
callback, reconstructs B1/data with the accepted CP, unstuffs/checks HDLC and
compares the in-sequence LAPM information with the source dump. Decoding the
reconstructed information produces the exact seeded DTE prefix in both
examined calls:

| Call | Complete CRC-valid frames / CRC failures | Accepted I-frames / duplicates | Reconstructed information bytes | Exact decoded seeded-prefix bytes |
|---|---:|---:|---:|---:|
| Earlier `c6` insertion | 2399 / 0 | 2336 / 0 | 298891 | 297706 |
| Offset-8482 `be` insertion | 1442 / 0 | 1382 / 14 | 176779 | 176083 |

There are zero aborted segments in either extracted data interval. The
inverse mapper shares our mapper implementation; this is not an independent
ITU mapper-conformance oracle or a recording at the peer's input. It does
establish that these inserted DTE bytes are absent from the reconstructed
LAPM payload of our recorded DS0, well beyond the earlier compressor-only
check. Network, analogue receive/decompression and USB/UART delivery remain
outside that check.

Both examined insertion positions fall at **decoded offset 64 within a
LAPM information field**. A scratch same-binary callback cap of 64 information
octets does **not** cure it: default-sized frames fail after **159744 verified
downstream bytes / 42.94 s**, and 64-octet frames fail after **40960 bytes /
23.43 s**. Their extra bytes are `c6` and `be`; the latter is at decoded
**offset 0** of its 64-octet information field. A further forced-compressed
V.42bis DATA attempt fails after **81920 verified bytes / 28.37 s**, again
with an inserted `be`. Neither frame shortening nor always-compressed transfer
is a qualified workaround; no production default was changed.

Local provenance: `artifacts/usb-endurance/cp-probe/{c6,be}/`,
`frame64-{a1,b1}/` and `compwire2-b2/`.

### First MNP5 checked hardware traffic, not an insertion cure

An isolated Linux build from committed main plus the retrain-ceiling fix
(SHA256 **1ad4f0c1aed8ad300b5d6fb24e3ec921354485c7bdc957601b62ca9498f7a305**)
was clean-rebuilt with the vendored SpanDSP, without the unrelated local
DSP edits. Its Linux MNP5 reference test and all **111 stress runs** pass.
`AT+MS` now supplies the coherent 26400 upstream ceiling on the live rig;
no diagnostic rate override is needed. One unsuccessful MNP-only attempt
still falls back to V.34, but all three restarted Phase-2 profiles correctly
remain **26400**, rather than silently restoring 31200.

Both endpoints use `AT+ES=4,4,6` and `AT%C1`. One actual V.90/MNP5 attempt
completes the **120-second bounded traffic hold**: **430080 downstream and
98304 upstream bytes are receiver-verified**, with zero application errors.
The endpoint elapsed times are **141.047 / 120.682 s** (client/server);
queued DTE bytes are not counted. Final ATI11 reports **V90**, unchanged
**46666/26400**, **MNP/MNP5**, zero transmit frame errors, **four receive
frame errors and one local retrain**, no rate renegotiations and termination
cause zero. The unsolicited NO CARRIER wait times out; subsequent AT/ATH
return OK and the complete paged ATI11 is obtained. This is bounded hardware
MNP5 interoperability, not a flawless physical link or fully warning-free
cleanup.

The repeat is **not** an insertion-free success: it verifies **311296
bytes downstream** before an inserted **`be` at offset 313132**, ending the
checked stream at **87.163 s**. Independently executing HSF's original MNP5
decoder on the in-sequence LT payload from our transmitted data-stack bit
dump reconstructs **329534 exact seeded DTE-prefix bytes** through and beyond
that position: **1460 accepted LTs, 15 duplicates, zero CRC failures** in the
examined prefix. This latter check is before PCM mapping, unlike the LAPM
DS0 check above. The same inserted byte across two codecs makes their shared
post-codec/receive/USB path important to investigate; it does not itself prove
a peer or USB defect. **No long hold was promoted.**

Two attempted same-build LAPM controls did not dial: the MT9234 rejects
`AT%C3` (our server supports it, the hardware does not). They are **setup
rejections, not training failures**. Future hardware controls use the accepted
`AT+DS=3`; the MNP5 attempts' `AT%C1` was accepted.

Local provenance: `artifacts/usb-endurance/mnp5-ti-{1,2,3,4}/`,
`mnp-physical/reference-check.json`, and `test-logs/v90-retrain-ceiling/`.

A subsequent matched-DTE-rate probe also rejects a simple baud workaround:
at **57600 DTE baud**, with RTS/CTS retained and the G.711 clock untouched,
V.90/LAPM/V.42bis verifies **282624 downstream / 225280 upstream bytes**
before another inserted **`c6` at downstream offset 285512**, at **72.894 s**.
The later 115200 arm has a different failure: the USB reader exits with
**`e00002e8` (`kIOReturnOverrun`)**, then the PTY and AT cleanup fail. Dialling
stops; USB recovery and successful idle AT/ATH/profile readback precede any
new call. Do not classify that arm as merely another compression insertion
or retry an uncertain bulk-OUT prefix. Further probes isolate USB read sizes
and retain a raw pre-PTY bulk-IN tap; they are not yet qualified fixes.
Local provenance: `artifacts/usb-endurance/uart4-{b1,a1,a2}/`.

## INFO1a reserved bits are not checked (2026-11-09)

The Win95 modem on FXS 7801 sends a V.90 INFO1a with bit 33 set
(raw 32:33 = 2; it is V.92 Table 19's upstream-carrier bit) and otherwise a
normal request: U_INFO=78, upstream 3200, downstream PCM. We required bits
12:17 and 32:33 to be zero and rejected it, so 2 of 2 live calls from 7801
fell back to V.34. V.90 Table 10 says those bits are "not interpreted by the
digital modem". The acceptance test now ignores them and keeps checking only
the fields we act on (U_INFO, upstream rate 3/4, downstream 6, ranges); the CRC
still guards the frame. Fixture: `reference-data/artifacts/win95-7801-info1a-bit33-20261109`.

## A CRC-valid INFO1a out of Tone A (2026-11-09)

After the 7801 fix above, the MultiTech's next call lost V.90 another way.
While the receiver was still in TONE_A during the peer's Tone A retrain, a
54-bit frame (raw `00 80 02 00 a0 54 35`) passed the CRC and decoded as a
V.90 Table 11 "V.34 selected" INFO1a: 2400/2400 baud, pre-emphasis 10,
projected rate 0. Table 16 defines a projected rate of 0 as "the symbol rate
cannot be used", so selecting that rate contradicts itself. We switched to
V.34 on it, and the peer retrained and hung up. SpanDSP now rejects a Table 11
INFO1a with an out-of-range field or a projected rate of 0, as the plain
V.34 path already did for out-of-range fields. Every caller now honours that
result, including the boundary-shift and local-slip recovery paths, which
search several alignments for a CRC match and so raise the false-accept rate.
Fixture: `reference-data/artifacts/multitech-7801-info1a-tone-a-false-20261109`.

## The Courier sends INFO1a before our INFO1d (2026-11-09)

Every first Phase 2 from the Courier on 7802 failed and restarted, which is
the ragged-sounding start. On the second attempt we went straight from
SECOND_NOT_B to INFO1d, and the INFO1a decoded. On the first we took the
§9.2.1.1.7 "wait for Tone A before INFO1d" branch (V90_WAIT_TONE_A, 7.87-8.47 s
on the 20:50 call). The Courier sent its INFO1a inside that wait: a replay of
the recording places its end at ~8.36 s. `v90_wait_tone_a_init` had reset the
receiver to TONE_A with `v90_info1d_sent` false, which turns INFO1a framing
off, so the frame was never decoded. We then timed out on INFO1d twice and
restarted Phase 2. The wait now keeps the receiver framing the 54-bit INFO1a
(and keeps any frame already accumulating), and the sync search stays on
through Tone A events while that framing is armed. The wait's getbaud already
handled an INFO1a arriving there. Not verifiable offline: the replayed
transmitter drifts ~450 ms from the live one, so this needs live calls.

## Lucent/Agere V.90 upstream: B1 is not 9 symbols after the 4-point signal (2026-11-09)

Per line since 1 November, the V.90 upstream was all or nothing by **modem
family, not rate**: 7800 decoded 36/36 (16800 and 19200), the Courier on 7802
1/1, our own analogue client on 2903 2/2; the Lucent MultiTech on 7801 **0/12**
(14400, both carriers) and this Mac's Agere MT9234ZBA-USB on 7803 **0/2**
(14400 and 16800). (A first reading grouped journal lines by RING across
concurrent lines and blamed 14400; c7d77d0d stopped offering it and was
reverted.)

The symbols were clean (all 32 points of Table 10 at 0.15 from the grid; 56
at 0.21 for 16800) and descrambled white on every superframe phase. These
modems' B1 template never fits (their scrambler is not reset, as on the
MT5634SMI), so B1 is placed from the end of the 4-point CP'/E signal
(`v90_t3_blind_acquire()`), at a fixed **9 symbols** after it -- the
MT5634SMI's figure. The Agere starts B1 **7** symbols after it (MT9234 call
of 23:25, 16800 high carrier): a gap sweep 1-16 decodes only at 7 and 15,
where the stream is the peer's continuous HDLC flags (`11111001...`, a
rotation of 0x7E, 75% ones); every other gap reads 48-52%. Off by a symbol,
every mapping frame (V.34 9.4/9.5) straddles two, which the frame-phase
sweep (whole data frames) cannot repair. There is no visible silence between
the two signals on this modem to place B1 by power.

Fix: while a 4-point-placed B1 decodes white, the DATA path tries the eight
symbol offsets, one window (~0.07 s) each, skipping one symbol from the
stream per step -- equivalent to moving B1, since the scrambler is
self-synchronising and the quadrant differentially coded. A reading 20% from
white is kept at once (10% for the offset B1 gave); otherwise the clearest of
the eight, else up to three passes, because a timing-loop sample slip inside
a window can drop even the right offset to 54-59%. On the replays: the
MT9234 tap locks at +6 on pass 2 (1.1 s), the Lucent 7801 tap (14400 low
carrier, 22:43) at +7 -- both then carry flags until the point where the live
peer gave up. Regression: `tools/v90_b1_offset_test.py`
(`reference-data/artifacts/mt9234-v90ras-b1-offset-20261109`). Not yet
verified live.

Kept from c7d77d0d: the §9.6 upstream fall-back no longer acts on rates with
no measured threshold (below 14400 `v34_rx_data_snr_threshold_db()` returns
99), which walked a clean 12000 down to 4800 one renegotiation at a time.

After the white upstream these modems fall back to `CONNECT 4800 NoEC`, which
corrupted every PPP frame (bad FCS) in the MT9234 soak -- a separate defect.

## Analogue modems on their own clock: MT9234ZBA and CX93001 (2026-11-12)

Dial-in to the V.90 digital server on CT 117 from this Mac's two USB modems,
150-180 s holds with a numbered line a second each way, server and modem
logs both kept. The MultiTech MT9234ZBA-USB (Agere, via a Cisco FXS, RTP
+61 ppm) transmits its V.34 upstream at **+103 to +107 ppm** against the
gateway clock; the Conexant CX93001 at **-44 ppm**. slmodemd and the
RasFinder are loop-timed (0 ppm). Everything below is that clock, met in five
places, all ours.

Baseline at 6d377c76: MT9234 **0 of 6** calls held V.90 for 60 s (3 of 6 gave
`CONNECT` at all); CX93001 1 of 4 held; slmodemd V.90 4 of 4 (54666/31200,
59100-60450 lines each way in 180 s).

**1. The symbol-offset search stepped past the right offset and then locked on
it.** (`v34rx.c`, `v90_t3_sym_search`.) A B1 placed from the end of the
4-point signal is searched over eight symbol offsets. An offset is kept at
once only at 70% ones; the MT9234's right offset (+5) read 63% and 68% on the
two calls whose window caught XID frames between the flags, so the search
moved on to +6 -- and the frame-phase lock, further down the same window,
fired on that window's HDLC flags (90 and 97 per mille) and ended the search
one symbol out. Eye 0.009 from the grid, bits white (395 flags in 74196
bits), our LAPM never saw the modem's XID, and the modem retrained 10.5 s
into data (Tone A, then L1/L2) and declined V.90 on the way back (INFO1a in
the V.34 layout). A window that shows the flags now keeps its offset, and no
lock is taken on a window whose offset has just moved: 8344 flags on the same
recording. Regression: second case of `tools/v90_b1_offset_test.py`
(`reference-data/artifacts/mt9234-v90-offset-lock-20261112`).

**2. The pre-MP "4-point SNR" measured the clock, not the line.**
(`v34_v90_upstream_4point_snr()`.) It fits one filter to 600 symbols. Over
600 symbols at 3200 baud and 1829 Hz, +105 ppm slides the sampling instant
0.063 T (-29.6 dB) and turns the carrier +/-0.114 rad (-23.6 dB): -22.6 dB
together, and the MT9234 read **22.7-22.9 dB** on every call while its data
mode ran at 33-34 dB. At -44 ppm the same sum is -30 dB against the CX's
28.3-28.9. So MP offered 14400 and 21600 to lines that carry 26400, and every
call then depended on a 9.6 step-up 12 s into data. The measurement now also
fits the taps as `w0 + t*w1` (first order in both the sliding instant and the
turning carrier) and corrects the residual for the extra unknowns: MT9234
**36.0**, CX93001 **33.7**, slmodemd 38.1 (unchanged from 38.1). One rate
step (2 dB) is held back when the two fits differ by more than 3 dB, which
puts both modems at 26400. `ME_V90_4POINT_FIXED_FIT=1` restores the old
measurement.

**3. A B1 placed from the 4-point signal got a filter half a window stale.**
(`v90_t3_blind_acquire()`.) The same fixed fit is right for the middle of its
600 symbols; by B1 the signal is 0.033 T later, 0.117 rad round and turning
0.00038 rad a symbol. That is 0.8 of a grid unit at the edge of the 14400
constellation, which the loops pull in, and 2.6 at the edge of 26400's: the
first call offered 26400 from MP read 0.73 from the grid from its first
window and decoded nothing. Where tracking explains the stretch better by
3 dB, B1 now gets the tracked filter evaluated at its own first symbol, and
the carrier loop starts at the rate measured across the stretch's two halves
(-0.00038 rad/symbol on the MT9234, where the loop settles). The same
recording then decodes at 35.8-36.0 dB, flags at 125 per mille, XID
negotiated.

**4. A 9.6 renegotiation restarted the timing loop at 0 ppm.** The pre-B1
clock estimate needs 0.7 s of signal; a renegotiation has 0.45 s, so the
estimate was "none" and every slip recovery put the loop back to zero. At
26400 the eye (0.045 through B1) was white 0.2 s later. The call's last
measured offset is kept (`v90_t3_freq_call`).

**5. A renegotiation's upstream was never acquired when the batch CP decoder
caught CP'.** Three parts. The CP'-started B1 search
(`v34_v90_begin_b1_search()`) forbade the 4-point fallback, the only way a B1
with an unreset scrambler is acquired: it now runs a second, E-style pass from
the CP' anchor when no template fits, looking for the 4-point signal's end in
everything received. The T/3 capture started only when the first CRC-valid CP
had been decoded, by which time CP'/E could be gone: it now starts when the
peer's S answer is seen. And 9.6.1's E timer was never discharged on this
path: an acquired B1 implies its E (9.4.2.5). After a step-up the peer
settles below, that rate is the call's ceiling (the MT9234 enables 26400 and
was asked for 28800 every 23 s).

| Build | MT9234ZBA | CX93001 |
|---|---|---|
| 6d377c76 | 0/6 held V.90 60 s | 1/4 held |
| + 1 and 4 | 5/5 `CONNECT` 46666-48000 in 28 s; 0/5 survive the step-up at 12 s | -- |
| + 2, 3 and 5 (CP' fallback) | 3/3 held 180 s, 26400 up from MP, lines 177/177, 176/177, 146/177 | 5/5 held 180 s at 50666/26400, three with no retrain or renegotiation |
| + 5 complete (early capture, ceiling) | 6/6 `CONNECT` 46666-48000 in 27.7-28.3 s; 5/6 held 180 s, 176-177 of 177 lines, one renegotiation each (the 28800 the modem does not enable) | 6/6 `CONNECT` in 25.3-26.3 s; 3/6 held 180 s (175-177 of 177 lines) |

(Two further MT9234 attempts in the third batch got BUSY from the PBX after
the previous call's leg had not cleared: not counted. The MT9234 call lost in
the last batch was the rig's: a 424 ms stall of our media thread, 6.8 s into
data, while a build was running in the same 4-core container -- "upstream
discontinuity", an Rd the modem never answered, its retrain 6.6 s later. Do
not build on CT 117 during a live batch.)

**6. A B1 search that gives up now retrains (9.5.1.1).** The three CX93001
calls lost in the last batch all followed a renegotiation or resync after
which our upstream was not re-acquired. On one the modem lowered its
downstream by 9.6 at 106 s (50666 -> 49333); the downstream came back, the
B1 template fitted 55% (99.9% at start-up of the same call), the search
logged "only a retrain can give it one" after 7 windows -- and nothing acted
on it, because loss recovery is off by default (`ME_V90_RENEG`,
`ME_V90_RETRAIN_ON_LOSS`). V.42's T401 ran out 25 s later (N400 20,
`vs=84 va=81`) and took the call; the modem reports LINK DISCONNECT. An
abandoned acquisition is not a drifting receiver: there is no upstream to
protect, so it now starts a retrain, twice a call at most
(`v34_v90_upstream_acq_abandoned()`). Retrains to this modem return to V.90
in 15 s. **Not verified live**: both USB modems left the Mac's USB bus before
the batch that would have tested it.

Still open on the CX93001: why its B1 after a renegotiation fits 55% where
the start-up B1 fits 99.9%, and the out-of-sample check that follows B1 with
a fixed filter (0.418 from the grid at start-up, 0.628 after the
renegotiation; a -44 ppm carrier turns 0.06 rad across its 256 symbols).

**7. B1 re-acquisition after a renegotiation (2026-11-12, offline).** Four
changes in `v34rx.c`'s B1 search:

- **Carrier drift removed before the out-of-sample check.** The check
  holds the B1 filter still for 256 symbols. The peer's carrier rate is
  now measured on B1 itself (the angle between its two halves against the
  template) and taken out first. CX93001 start-up: 0.418 -> 0.215 from the
  grid.
- **The 4-point placement gets a second chance.** Before, it was only
  tried when every template failed *in* sample. After the CX's own 9.6,
  the wrong template "state 11" fitted 97.6% in sample, was refused out of
  sample seven times, and the upstream was abandoned. The 4-point
  placement is now tested the same way (its own carrier rate, zero phase
  at its first symbol), and is taken when the template is refused. On
  f4cx-4 it reads 0.266-0.270 and the upstream comes back clean.
- **The 4-point placement must pass out of sample before it commits.**
  If the 256 symbols after it have not arrived, the search retries. If
  they have arrived and are off the lattice, the refusal counts against
  the windows like any other, instead of re-running the same placement.
  On `cx93001-connect-without-b1-20261023` it reads 0.597, where the old
  code handed DATA a white B1 (that route decodes zero valid frames).
  It now retrains at 9.4.1's B1 deadline; the `fast.list` row asserts
  that.  Since 2 December this capture decodes CP' and E and takes the E route,
  which stays unvalidated (the MT9234 replays need it). The B1 deadline
  now keeps running through an upstream lost before CONNECT, so it still
  retrains ([dmodem_interop.md](dmodem_interop.md), "The tx_phase 15
  retrain").
- **A grid-distance limit on "good".** An acquisition also needs to be
  at most 0.30 from the grid (`V34_V90_T3_ACQ_GOOD_DIST`). The power ratio
  passes white at 31200. On the Diva re-acquisitions that went on to lose
  the upstream, the distance was 0.392-0.646; on the ones that held it was
  0.036-0.176.

Search steps on V.90 are now three packets apart
(`V34_V90_T3_ACQ_STEP_SPACING`, after one CX call where a step in every
packet made the gateway move its playout +25 ms). K56flex and x2 keep one
packet: at three, the K56flex 56000 +10 ppm pair lost its downstream
payload 4 of 4 times. Cost on V.90: acquisition and LAPM come about
1.1 s later on the MT9234 replays.

Deterministic replays (`--sync --echo-ref`) of six own-clock calls,
against bf4a3fbb:

| Call | bf4a3fbb | Now |
|---|---|---|
| f4cx-4 | post-9.6 B1 refused 7 times, abandoned | re-acquired, 608/608 windows < 0.3 |
| f4cx-6 | 5 acquisitions, 165/232 windows clean | 1 acquisition, 91/92 |
| f4cx-1 | 8/81 windows clean | 46/86 |
| f4mt-1 | 36/36 | 36/36 |

f4mt-2 and f4mt-5 match until the live fall-forward. The later acquisition
moves our fall-forward past the S the modem sent in answer to the live
call's Rd, and the replays diverge there (not a receiver change). **Not
verified live.**

### Regression check on the Diva 4BRI cards (2026-11-12, bf4a3fbb on v90ras)

Diva V90A caller on eicon420 (`/dev/ttyds6`, `CTRL=7` and `CTRL=8`, the
controllers clocked to the Cisco), dialling 2950, 180 s holds with a PPP ping
a second graded byte for byte (`/tmp/diva_batch.sh`, `ppp_ping_soak.py`).
The Diva is loop-timed (+2 ppm measured), so none of the own-clock fixes
should act on it, and the pre-MP measurement reads the same either way (37.0
dB by one filter, 37.0 tracked).

**10 of 10** calls `CONNECT 40000` (27-31 s) and kept PPP up for 180 s; 8 of
10 pass the 95% ping criterion (174-176 of 174-177 intact). Seven ran
40000/31200 for the whole call with no event, upstream 36.4-36.8 dB. Three
had retrains, all opened by the Diva ("Supervisor retrain start 20 0" in its
mlog, 17-25 s or 82 s into data, RTP clean both ways at our end):

- vg8-2: retrained to V.90 38666/28800, where our upstream re-acquired on a
  poor B1 (fit 98.7%, 0.495 from the grid out of sample, 28-29 dB against
  36.7 at start-up) and stayed white; second Diva retrain 16 s later, V.34
  14400 for the rest. 118 of 174 pings.
- vg7-4: the retrain came back as V.34 28800. 120 of 177 pings.
- vg7-5: recovered to V.90 31200 (0.097 and 0.164 out of sample); 174 of 176.

The poor post-retrain acquisition of vg8-2 is the open one: an accepted B1
at 0.4-0.65 from the grid after a retrain or renegotiation on these cards.
Why the Diva retrains in the first place is not visible from our side.

## USB modems into v90ras after ae59c34a (2026-11-13)

This Mac's two USB modems dialling the v90ras pilot 2950, 180 s holds with a
PPP ping a second graded byte for byte (`tools/soak/ppp_ping_soak.py`,
`AT+MS=V90`, `ATM0`). The MT9234ZBA arrives on Cisco FXS 7803; the CX93001
arrives on AudioCodes 6314.

| Modem | Calls | Result |
|---|---|---|
| MT9234ZBA | 3 | 2 pass (46666/26400 `CONNECT 46666 V42bis`, 175/175 and 174/175 pings); 1 lost after our fall-forward (below) |
| CX93001 | 6 | 0 pass: `CONNECT 9600` or none; data dies in renegotiations and retrains, then falls back to V.34 |

The trellis-from-B1 change (ae59c34a) is not implicated. Every start-up B1
was template-fitted at 99.9% with "V0 epoch kept from B1", and the CX's
9600 upstream decoded at 32.4-32.7 dB with flags and XID.

**Our fall-forward asked above the peer's own CP (fixed).** On every call
the V.90 upstream fall-forward asked for a rate the analogue modem's CP did
not enable:

- The MT9234 (CP upstream mask 0x03FF, 26400) was asked for 28800.
- The CX93001 (mask 0x0004, 9600 only) was asked for 26400.

§9.4.2.4 has the analogue modem transmit the highest rate both modems
enable, so each renegotiation settled where it started ("settled at 26400
bps, not 28800"). The ceiling was learned only afterwards. The ask was not
free:

- On mt-3 the post-renegotiation B1 never fitted (18-24%, out-of-sample
  0.488 from the grid). The pings stopped 4 s later and the modem retrained
  13 s after that. Its USB then dropped mid-retrain: the TUSB3410
  re-enumerated without firmware, and the bridge had to be restarted.
- On the CX, each ask began a run of renegotiations ending in "no answer
  within 32000 symbols" and a retrain.

The ask is now bounded by the latest CP's mask (`v90_peer_upstream_max_bps()`),
the V.90 counterpart of the V.34 MP guard. The fast-tier row (an analogue
caller at `AT+MS=V90,0,0,24000`) asks 24000 once. On the old code it asks
31200 and settles at 24000.
Live on 121c6c53, the MT9234 is 3 of 3: 175/175, 175/175 and 174/174 pings,
no renegotiation or retrain in 180 s.

**Open: the CX offers only 9600 upstream to v90ras.** On the test answerer
(2026-11-12, `/root/vg/f4cx-*`), the same modem on the same route sent a
292-bit CPt with mask 0x1FFF and ran 50666/26400 on 6 of 6 calls. Against
v90ras it sends a 428-bit CPt with mask 0x0004 and drn 9 on every call,
whatever its `+MS`. The modem had been left at
`+MS: V90,1,9600,33600,9600,56000`; `AT+MS=V90,1,300,33600,300,56000` changed
nothing.

The candidate difference is v90ras's `sip.env`:
`ME_V90_MAX_TX_DBM0_CODE=23` (INFO0d declares -13 dBm0, which the CX honours:
U_INFO 95 -> 79) and `ME_V90_TRN2D_SYMBOLS=6000`, both from the Eicon recipe
of 9 October. The CX also opens §9.6 renegotiations of its own a few seconds
into data, and after one of them our upstream did not re-acquire (fit 21%).

**A/B on the test answerer (2903, the 121c6c53 binary, one variable per arm,
150 s holds, 2026-11-13 08:00-08:40):**

| Arm | Calls | CX CP upstream mask | U_INFO | Start-up rates | CX result |
|---|---|---|---|---|---|
| no knobs | 2 | 0x0004 | 95 | 50666/9600 | `CONNECT 9600`, held, 0 and 1 retrains |
| `ME_V90_TRN2D_SYMBOLS=6000` | 2 | 0x0004 | 95 | 50666/9600 | `CONNECT 9600`, held, no retrain |
| `ME_V90_MAX_TX_DBM0_CODE=23` | 1 | 0x0004 | 79 | 40000/9600, then 38666/9600 | 1 retrain |
| no knobs, CX `AT&F` | 1 | 0x0004 | 95 | 50666/9600 | `CONNECT 9600`, held |
| no knobs, 2026-11-12's test binary | 1 | 0x0004 | 95 | 50666/9600 | `CONNECT 9600`, 4 retrains, NO CARRIER |

(Two more power-code calls got BUSY: the CX's AudioCodes leg had not
cleared from the previous call. A 60 s gap before redialling avoids it.)

So:

- **The 9600-only upstream is the modem's.** It persists with no knobs,
  after `AT&F`, and against the exact binary that saw mask 0x1FFF on
  2026-11-12. The CPt frame formats are the same as then (292 and 428
  bits); only the mask differs. Nothing we send explains it. What changed
  in the CX between the two days is unknown. Both USB modems had left the
  Mac's bus since then; a USB power cycle of the CX is the next thing to
  try.
- **The Eicon card gets the same.** The CX dialling the Diva V.90 answerer
  on 7930 (`AT+MS=V90,1,300,33600,300,56000`, 45 s hold) reports, in its
  own `AT&V1`: `LAST TX rate 9600`, `HIGHEST TX rate 9600`, RX
  49333-52000, V90, LAPM/V.42bis, one remote retrain. Its upstream ceiling
  is the same against a digital modem that shares none of our code.
- The CX's stored profiles match the 28 October dump except `W0` for `W2`.
  Restoring its October `+MS=V92,1,300,48000,300,56000` still gives mask
  0x0004. The last calls with mask 0x1FFF were `/root/vg/f4cx-6` (2026-11-12
  06:12). The first with 0x0004 was v90ras at 00:01 on 2026-11-13. The cause
  lies in the CX or its line (AudioCodes 6314) in that window.
- **The MT9234 against the same Eicon answerer (7930, `AT+MS=V90`, two
  120 s holds) does not get V.90 at all.** Its `ATI11` reports V.34 both
  times: 26400 TX / 31200 RX with one local retrain, then 24000 / 31200.
  Both had LAPM/V.42bis and a 177 ms round trip. Against our server it runs
  V.90 46666-48000 / 26400 (3 of 3 since 121c6c53), so its upstream is
  about the same either way. The CX, by contrast, gets V.90 from 7930. The
  two modems reach 7930 by different paths (Cisco FXS 7803 and AudioCodes
  6314), so this does not compare the digital modems on one line.
- **Both paths to 7930 have one µ-law/A-law conversion, in different
  places.**
  - The CX's call is in Asterisk's CDR: 6314 (allows ulaw only) to
    `toprouter-bri` (allows alaw only), transcoded by Asterisk.
  - The MT9234's two calls have no CDR. The Cisco matched them to pots
    dial-peer 7930 (BRI 0/1/1) and hairpinned them inside the router.
  - The router's last saved config (2026-11-10, read in an earlier session;
    not re-read now) has FXS 0/3/3 at the default µ-law (0 dB; EC, NLP, VAD
    and CNG off) and BRI 0/1/1 at `compand-type a-law`. So the Cisco's DSP
    converts on the MT's path.
  - The CX still got V.90 through its conversion, so the conversion alone
    does not explain the MT's V.34.
  - The MT9234 previously reached V.90 on this path (reported by the user;
    there is no record in the repository). The FXS-to-BRI hairpin had **no**
    conversion until 2026-11-08: the FXS ports were `compand-type a-law`,
    like the BRI ports. The 2026-11-08 modem-safe change (rig/v90ras/README.md,
    "Cisco 2911 FXS gateway") set them to µ-law, so that v90ras's µ-law SIP
    leg would carry no conversion. That moved the conversion onto the
    FXS-to-BRI path.
  - **Confirmed 2026-11-13.** We set voice-port 0/3/3 to `compand-type
    a-law` (not saved to startup-config) and redialled 7930 twice, 70 s
    apart. Both calls reached V.90 at 50666 down / 26400 up, LAPM/V.42bis,
    held 120 s. The modem's `ATI11` showed no retrains, digital loss 0 dB,
    and no robbed-bit signalling. With the port at µ-law the same calls were
    V.34 at 24000-26400 / 31200.
  - So the Agere modem does not get V.90 through the Cisco's µ-law/A-law
    hairpin, even though the CX gets V.90 through Asterisk's conversion. One
    port setting cannot serve both paths: v90ras is µ-law on SIP (A-law on
    the FXS converts there instead), and the Eicon BRI is A-law.
- **TRN2d 6000 does nothing measurable on this modem.**
- **Power code 23 costs the CX about 10 kbit/s downstream.** It honours the
  -13 dBm0 declaration (U_INFO 95 -> 79), and drn falls from 50666 to
  38666-40000. v90ras carries the code for the Eicon cards (9 October
  recipe). It is a cost to every analogue caller that honours INFO0d.

## V.90 from the hardware Courier: our repeated INFO1d lay over its Phase 3 echo training (2026-11-16, fixed)

Courier V.Everything (ID_SDL 4.03) on Cisco FXS 7800, dialling our digital
side. It reached V.90 on some calls with a 40 ms receive buffer and never
with the default 200 ms; the rest fell back to V.34 after a retrain.

**Cause.** V.90 9.2.1.1.8 has the digital modem silent after INFO1d. We sent
four INFO1d sequences as one group (8.2.3.1 permits a group; f2f8fe8b) and cut
the group only when INFO1a had been decoded. The Courier answers the first
sequence, is silent 70 ms and starts Phase 3, training its echo canceller on
its own S, PP and TRN. On our taps our transmit stopped as its INFO1a ended
and its S began 80 ms later, so at the Courier our second and third INFO1d
lay over its INFO1a, its 70 ms and the first (round trip - 80) ms of S and
PP: 69 ms at a 149 ms round trip, 229 ms at 309 ms.

**Symptom.** The Courier then missed our Sd-to-S-bar-d transition under its
own Ja (9.3.2.4): Ja ran on and it retrained 500 to 541 ms after Sd left us,
about 350 ms after Sd reached it, whatever the time since it started Ja
(3400, 3440 and 3520 ms after its S on three failing calls). On a passing
call Ja stops 160 to 170 ms after Sd leaves us. Our Sd was byte-identical on
both. First Phase 3 past Sd, old code, by `ME_JB_MS` (RTDEd): 40 ms (149 ms)
5 of 12; 60 ms (159 ms) 1 of 6; 80 to 200 ms (179 to 309 ms) 0 of 13.

**Fix.** The first attempt is one INFO1d, then silence; each INFO1a timeout
adds a sequence to the next group, up to the old four, for a peer that needs
a second sync word (`info1d_copies()`, `ME_V90_INFO1D_COPIES=4` restores the
fixed group). Live, same day, calls that reached Phase 3: 200 ms buffer 5 of
5 and 40 ms buffer 4 of 4 past Sd first time, all CONNECT 52000 V.90; the
old group alternated at 200 ms, 0 of 3.

**What misled.** "It gives up 1.0 s after it starts Ja" was read off calls
with one round trip; aligned on Sd across round trips the retrain follows
Sd, not Ja. The emulated Courier on a clean line has no echo to cancel, so
it never showed this.

Still open, seen on this rig and not touched by the fix (the Phase 2
fallback that was listed here is the next section):

- **The Courier's own limit on Sd is about 1.0 to 1.1 s after it starts
  Ja**, inside 9.3.2.4's 1500 ms. Emulated 403, clean line: Sd arriving
  904 ms after Ja starts connects, 1164 ms does not; live, 987 ms connects.
  The 9.3.1.3 hold of 49a33091 puts arrival at three round trips plus
  60 ms, which passes that at a round trip of about 315 ms; the rig's
  default buffer gives 309 ms. slmodemd needs the hold at 317 to 339 ms, so
  above about 300 ms no one setting serves both.
  2026-11-17, emulated 403 on a clean line, Sd arrival moved with
  `ME_V90_SD_RTD_MARGIN_MS` (arrival = RTDEd + Ja age + hold, after the
  Courier starts Ja): at RTDEd 218 ms, 804 to 954 ms connect V.90 and
  1004 to 1104 ms fail; at 288 ms, 864 to 964 ms connect and 1014 to
  1164 ms end in V.34 31200. **The deadline is fixed, about 960 to 1000 ms,
  not tied to the round trip.** The hold's 3 x RTDEd + 60 ms crosses it at
  about 300 to 315 ms, live slightly later (1017 ms passed 5 of 6).
  slmodemd's need scales with the round trip (three bulk delays), so above
  about 320 ms the two cannot both be met by any hold. Most of a round
  trip that long is our own receive jitter buffer (`ME_JB_MS`, default
  200 ms; v90ras runs 40 ms, RTDEd about 150 ms). Since d75fc379 the hold
  caps arrival at 950 ms, and the two LAN rig scripts
  (`tools/soak/courier_serial_server.sh`, `tools/soak/qc_slm_pve.sh`) now
  run `ME_JB_MS=40` as v90ras does: their paths jitter 3 to 5 ms. The
  200 ms default stays for paths that jitter all call (HSF and RasFinder
  calls: 80 to 195 ms in every 5 s window); the fixed no-discard buffer
  also keeps a setup burst (300 ms on the tower interop calls) for the
  rest of the call, on top of `ME_JB_MS`.
- With hybrid echo (`--line-echo-db 14.4`) or a +80 ppm line clock the
  emulated Courier passes Sd and retrains later, in DIL or Phase 4; not
  compared with the hardware.

`tools/soak/courier_serial_server.sh` forces x2 by default (`AT+MS=X2`); a
V.90 call needs `--env MODE=v90 --env 'SRV_INIT=ATE0;ATS0=1'`.

## V.90 from the hardware Courier: its repeated INFO0a read as Tone A reversals (2026-11-16, fixed)

Same rig. On 5 of 14 calls (old code, alternated) Phase 2 ended in an INFO1a
that is not V.90's and the call ran as V.34 at 21600 to 31200.

**What the Courier does.** When its INFO0a and our INFO0d cross it goes into
the INFO0 recovery of V.34 11.2.2.2.1 (V.90 9.2.2.2.1): it repeats INFO0a,
about 95 ms of frame, one more phase change 45 ms after the last bit we
frame, then 170 to 185 ms of Tone A, until an INFO0d with bit 28 set has
reached it. Its repeats never carry bit 28 themselves. Every INFO0d that
reaches it after it has stopped starts it again.

**What we did.** INFO0a is binary DPSK on Tone A, so each 0 bit is a phase
reversal of Tone A and the reversal detector counted them as 9.2.2.1.3's.
Measured on one call (RTDEd 309 ms): we answered the first repeat's first
0 bit with our Tone B reversal and silence, re-sent INFO0d from the
silence, took a count left over from the repeats as the next reversal the
moment that ended, and were then one whole reversal transaction ahead: the
Courier sent its first real reversal at 7.96 s, 455 ms after its last
INFO0a, when what reached it was our second Tone B. Its INFO1a after that
fails the V.90 form check (`reserved=33/00 U_INFO=1`).

**Fix** (`v34tx.c`, digital modem, full Phase 2; `ME_V90_INFO0A_REPEAT_CHECK=0`
restores the old behaviour):

- A first "reversal" followed by the INFO sync code inside our 40 ms of
  11.2.1.1.3 is taken back; Tone B continues while the frame is read.
- Reversals counted while INFO0a was repeating are dropped when Tone B
  resumes after the acknowledged INFO0d.
- For one second after that INFO0d, further repeats are let pass under Tone
  B instead of being answered. Answering each repeat still in flight never
  ends: with the first two points alone, 2 of 5 live calls exchanged INFO0a
  and INFO0d every 480 ms until the call dropped.
- In the recovery only, a "reversal" less than 120 ms after an INFO frame
  is the frame's trailing phase change, not the reversal (which needs 50 ms
  of our Tone B at the Courier first).

Live, alternated, 309 ms round trip: with the fix 14 of 14 CONNECT 52000
V.90, 10 of them through the recovery, all on the first Phase 2; without it
9 of 14, and all 5 calls that met the repeat fell back to V.34. The recovery
costs about 1.9 s (first reversal answered at 8.86 s instead of 6.96 s).
Regression: `reference-data/artifacts/courier-v90-info0a-repeat` in
`tests/fast.list`.

Why the Courier repeats at all is the next section.

## V.90 from the hardware Courier: the INFO0a repeats were caused by our 16 bauds of carrier before INFO0d (2026-11-16, fixed)

V.90 8.2.3.1 has an INFO sequence preceded by one point at an arbitrary
carrier phase. SpanDSP's `transmission_preamble_init()` sends 16 bauds
(27 ms) of unmodulated carrier "to allow things to stabilise", and INFO0d
opens with four fill ones, so the Courier heard 33 ms of Tone B before any
INFO0d bit. Detecting Tone B before INFO0d has been received is exactly what
9.2.2.2.1 (V.34 11.2.2.2.1) has the analogue modem answer with repeated
INFO0a.

- Live, alternated, same build: 16 bauds, INFO0 recovery on 5 of 14 calls;
  one baud, 0 of 14, and 14 of 14 CONNECT 52000 V.90. A further 30 calls
  with one baud as the default: 0 recoveries, 29 CONNECT 52000 V.90.
- Emulated Courier 403 on a band-limited line (`probe_x2_host_courier.py
  --modulation v90 --clock-ppm 80 --line-linear --codec-cutoff 3400`):
  recovery on every run with 16 bauds, none with one. That line is the
  offline bench for this; on a codeword-exact line it never repeats.

So the digital modem now sends one point (`ME_V34_INFO0_PREAMBLE_BAUDS`).
The other roles keep 16: with one point everywhere `v34_duplex_test` at
10 dB SNR no longer holds its 2400 bit/s start, so our own INFO0 receiver
leans on the lead-in at low SNR. The handling of repeats in the previous
section stays for peers that repeat for their own reasons.

Our analogue role had the mirror defect, shown by `engine_pair_test` with
`V92_SHORT_TEST_INFO0_RECOVERY=1` once the two ends' lead-ins differed: it
took the first 0 bit of a repeated INFO0d for the Tone B reversal (V.92
9.4.1.1.3). It now waits out a "reversal" that the INFO sync code follows
inside its 40 ms, as the digital side does.

**The silence after JM.** V.8 7.4 has 75 +- 5 ms between JM and INFO0d. The
V.8 answerer hands over as soon as its FSK transmitter has drained (the
timer in `V8_SIGA` is commented out, as in upstream SpanDSP) and V.90 mode
skips the V.34 startup silence, so it was 22 ms on the line on every call
(28 taps). The engine now holds the first INFO0d 53 ms more
(`v34_tx_hold_first_info0()`, `ME_V90_PHASE2_START_SILENCE_MS`). Against
the Courier this did not change the repeats (1 of 5 calls with 82 ms, 1 of
5 with 22 ms, 16-baud lead-in on both). It is there because the clause asks
for it. Plain V.34 is untouched (97 ms: 22 plus its own 75; making it one
75 ms broke a V.34 engine pair) and so is a Quick Connect start, which
keeps its own 600 codewords.

Corrections to the list two sections up, from the day's calls:

- "The Courier's own limit on Sd is about 1.0 to 1.1 s" does not hold as a
  hard limit: with Sd arriving 1017 ms after its Ja starts (RTDEd 319 ms)
  5 of 6 calls passed Sd. First attempt past Sd by RTDEd, new code: 299 ms
  21 of 21, 309 ms 17 of 17, 319 ms 5 of 6.
- Still seen about once in 20 calls and not explained: Sd and Jd go out,
  no S comes back, and the Courier retrains 3.3 s after Jd; its next
  INFO1a is then not V.90's and the call runs as V.34.
  2026-11-17, from the one such call with taps (`d3_v90_4`, RTDEd 299 ms;
  one in about 50 V.90-mode calls after 8223cf37): the Courier does react
  to Sd (its Ja stops, then 5.4 s of silence at the level of a passing
  call's) and never sends S; on passing calls S follows our Jd by about
  0.7 s. Everything of ours matches the passing calls at the same round
  trip: Sd hold plus Ja age 658 ms against 658 ms, our transmitted Jd
  byte-identical (`tools/v90_jd_decode.py`: same frame, CRC 0x76ee valid),
  no transmit RTP gap over 32 ms. It is the only failing call with receive
  RTP loss (18 single packets spread over the call), but `p2_1_4` lost 17
  at the same density and reached V.90, so that does not separate them.
  The Courier's `ATI11` gives `V.90 Status 00EF`, the same word as every
  V.34 fallback, so it carries no reason. Not ours on any evidence we
  hold; the open question is what reached the Courier (the Cisco port's
  per-call packet counters were not captured).
  **Offline reproduction (2026-11-17): one lost downstream packet inside
  Sd.** `tools/probe_x2_host_courier.py --modulation v90 --pty-source
  --path-delay-ms 75 --line-drop N` drops the 20 ms packet starting at
  Courier-side sample N and plays the previous packet again, as gateway
  concealment does (`--line-drop-fill silence` for idle). Our Sd is at
  samples 96288-96672 (64 x 6), S-bar-d from 96672, TRN1d after it, Jd
  from about 116600, identical on every run. One lost packet:
  - starting at 96300 or 96640: the live failure exactly. The Courier stops
    Ja, is silent, sends no S, retrains 3.24 s after our Jd (live 3.3 s),
    and its next INFO1a is not V.90's.
  - 96400 or 96560: same retrain, CONNECT 31200/V34 after three.
  - 96500, 96700: V.90 at 48000 and 54666. 96000, 96150, 96250, 96780 and
    later, one in mid-Phase 2, three in TRN1d, one or two in Jd (also as
    silence): 52000/V90 like the no-loss baseline.
  So the exposed window is about 500 samples, three packets, at the
  Sd-to-S-bar-d transition (9.3.2.4), which the Courier times its Jd
  search from; a repeated packet slips Sd's 6-symbol period (160 mod 6 =
  4). At the 0.2 to 0.9 % packet loss seen on lossy calls that is roughly
  one call in 50 to 200, consistent with what was seen live. TRN1d and Jd
  tolerate loss because Jd repeats. Not yet confirmed live: whether a
  failing call has a lost packet in our-to-Cisco direction at that instant
  (`tools/soak/cisco_call_poll.py` logs the router's per-call counters
  every 2 s; the Courier's serial adapter was not attached).
  **Where Sd sits in our RTP packets does not fix it (2026-11-17).** A
  diagnostic knob (not kept) started Sd at sample P of a 160-sample packet,
  P = 0, 6 ... 156, and each of our real packets overlapping Sd, S-bar-d
  and the start of TRN1d was lost in turn (102 runs, emulated Courier, 75 ms
  each way). With the lost packet replaced by the previous one, P = 54 to
  72 survives every single loss (16 of 16 V.90) and every other P loses
  V.90 on one to three. With the lost packet played as silence, P = 54 and
  60 lose V.90 on 2 of 4, 66 and 72 on 1 of 4, P = 120 on 1 of 4 and P = 0
  on 1 of 3; the packet in the middle of Sd fails at every P. So the best
  phase depends on the gateway's concealment, which neither model is, and
  no phase makes Sd survive both. Sd (384T) and S-bar-d (48T) are fixed
  (8.4.4); our Jd no-S resync waits for the 9.3.1.5 S deadline, which the
  Courier's retrain beats; and after the retrain the Courier itself
  chooses V.34 (its INFO1a c2a baud 6 -> 4) although our INFO0d/INFO1d
  still offer PCM. Batch note: a shell `while read` loop that starts the
  probe in the background must give it `< /dev/null`; under zsh every such
  run failed V.8 and connected V.32 14400.
- One plain V.34 call of 8 that day (server in V.34 mode) stalled in Phase 3
  with our J unanswered until the Courier dropped the line; not looked at,
  and none of the changes above is on the plain V.34 path.

## V.90 from the hardware Courier: upstream B1 refused at 0.34-0.41 lattice distance (2026-11-17, fixed offline)

Courier (FT4TQOFT, FXS 7800) into v90ras at INFO0d code 21 and 23: V.90 data on
3 of 8 calls, every one abandoned by our upstream receiver ("B1 giving up after
7 windows (out-of-sample distance)"), a 9.5.1.1 retrain, then V.34. Into the
x2live server (`courier_serial_call.py --env MODE=v90`): call 1 52000/28800
with LAPM, 40/40 lines both ways; call 2 abandoned the same way.

- Both calls do find the right B1: in-sample fit 100.0% (template tap 4,
  trellis 0; call 2 only after the 4-point training placement). Out of sample
  they read 0.380/0.344 (call 1) and 0.404 (call 2) at symbol power 418-438.
  `V34_V90_T3_ACQ_GOOD_DIST` (0.30) refuses all of them; call 1 survived only
  because its 0.344 passes the last-resort 0.40 once the retries are spent,
  and call 2's 0.404 misses that by 0.004. The rejection line quotes only the
  relative limit (0.00093 against 0.002, which passes), not the absolute
  0.30 that fails.
- The replay (`v90_engine_replay live-rx.g711 ulaw --sync --echo-ref`, on CT
  117) reproduces call 2 exactly: 0.405 on all 7 windows, give-up. All seven
  retries re-run the same placement and get the same answer.
- Call 1's DATA symbols (`ME_V90_UPSTREAM_SYM_DUMP`, 28000 symbols) are
  noise, not a wrong scale or lattice: radial bias under 0.02 at every
  amplitude, mean |error| per axis 0.167 on the inner points rising to 0.244
  on the outermost (about 35 dB). The logged "sym err" sits at 0.11 all call
  and LAPM carried the data clean. So the Courier's acquisitions are real
  and merely noisier than the Diva's held ones (0.036-0.176); they overlap
  the Diva's lost re-acquisitions (0.392-0.646) in absolute distance.
- An absolute distance cannot separate a noisy real constellation from a
  white one at this power. A whiteness test would: white puts |error| uniform
  on [0,1) per axis (mean 0.5, half the components beyond 0.5), call 1's
  error is peaked at 0.17-0.24. Validating that needs the Diva's lost
  re-acquisition taps (2026-11-10, ctrl 8) as the negative fixture.
- The v90ras call at code 23 read 0.688 (template) and 0.523 (4-point
  placement): white, a separate failure from the noisy-but-real case.

**Fix (shape gate).** The out-of-sample check now also counts the components
within 0.5 of the grid (white: 50% at any power) and calls an acquisition good
at >= 60% with distance <= 0.50, as well as at distance <= 0.30. Replayed on CT
117: Courier 69.7-77.7%, held 31200 acquisitions 88.9-92.6%, white windows
46.7-50.6% (three v90ras Courier calls, still refused 7/7 and given up).
Courier call 1 is now accepted on its first window, call 2 instead of being
abandoned. Call 2 then runs upstream DATA at decision error 0.11 and our own
9.6 renegotiation steps it to 26400 after 1 s; the replay diverges there, so
whether that step holds needs live calls.
