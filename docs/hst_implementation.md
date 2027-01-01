# USRobotics HST: startup, channel receivers and lab data exchange

`AT+MS=HST` still selects the existing automode fallback (V.32bis or
V.22bis). There is no HST call path in `modem_engine.c` yet.

## What the Courier actually sends

The sibling `courier-emu` notes `docs/hst.md` recover the late Courier
4.03 back-channel coder from its DSP. Replaying recordings from a different
implementation, the 1991 Courier Dual Standard SUP0305/DSP0529, confirms the
450-bit/s mode on the wire:

- The active symbols are 8-DPSK at **375 Hz and 150 active symbols/s**.
  In the 4.03 description these are every other symbol of a 300-baud stream;
  zero symbols don't advance the scrambler or differential state.
- The phase step for an LSB-first scrambled tribit 0 through 7 is
  `1,6,2,5,0,7,3,4` in units of 45 degrees. Descramble the recovered stream
  with `1 + x^-14 + x^-17`. The receiver can join midstream and discard
  the first 17 bits rather than assuming a seed.
- The recovered bits have HDLC flags, zero insertion, and a 16-bit reflected
  FCS (same wire convention as V.42 §8.1). This does **not** identify the
  link as LAPM or assign meanings to the HST frame fields.

`tools/hst_backchannel_replay.py` mixes down and filters a selected steady
window, searches the active-symbol timing phase, and reports frames only
when their FCS passes. It accepts mono 16-bit PCM WAV at 9600 or 8000 Hz. The
latter uses fractional active-symbol spacing with interpolation. This is
an offline tool, not a receiver that can follow carrier/clock drift or a
channel reversal. No codec or sample accounting in the live engine changes.
The 350 Hz / 300-bit/s hypothesis is available from the 4.03 description;
there is no positive recording for that mode here.

## Independent replay results

- A fresh native pair at 14400 (20 ms one-way, gain 0.5, 100 Hz high-pass)
  delivered **1024 of 1024 bytes both ways**, no faults or DSP restarts.
  Over 8–10 s, the caller yielded 103 flags and one valid `06 01 04`
  frame; the answerer's forward-channel audio gave no valid frames in
  the same interval. Over 11–12 s, the answerer carried the back channel
  after reversal: `04 01 ff` and `08 02 07 08 fe fd fc fb fa f9 f8 f7`
  passed FCS, with nine flags. The latter carries the descending data
  pattern sent to the answerer's DTE in this run.
- The caller of the corrected-clock 128 KiB **answerer-to-caller** run in
  `courier-emu/docs/hst-14400-throughput.md` yielded **10 FCS-valid frames**
  over 9–11 s. Offline conversion to 8 kHz and a PCMU or PCMA round trip
  preserved all 10. One second of the PCMU result (10–11 s) retains six
  frames and 14 flags. This is a companding check, not a SIP or hardware test.
- The two one-second excerpts are in `reference-data/hst-backchannel/`.
  The fast test compares complete recovered frames, including FCS. Silence
  and the wrong 300-bit/s mode do not produce valid frames.

```sh
python3 tools/hst_backchannel_replay.py reference-data/hst-backchannel/answer-9600.wav
python3 tools/test_hst_backchannel_replay.py
```

To reproduce the fresh pair, use the `courier_hst_variable_pair` harness
and ROM paths in `courier-emu/docs/hst-1991-binary-duplex.md`, with a fresh
output directory and the same 14400 settings; replace the DTE and input
options with `--tail-steps 16000000 --dte-baud 19200 --payload-size 1024`.
The reported offsets are relative to the two WAV files from that harness.

## Forward 14400 and the first reversal

`tools/hst_forward_replay.py` recovers the **1800 Hz, 2400-baud** forward
carrier from steady excerpts. It uses blind fractionally spaced equalization
followed by decision-directed fitting to the vendored V.32bis 128-point map.
The recovered labels obey the V.32bis §5 trellis (as reported for the late
Courier in `courier-emu/docs/hst.md`). The decoder undoes differential coding
and the `1 + x^-18 + x^-23` scrambler, LSB first. The same coder works when
either modem owns the forward channel. Trellis checks are diagnostic; the
offline receiver hard-slices points and does not correct them with Viterbi.
It also does not track clocks or infer where a reversal occurs.

With `&K0` appended to **both** setup commands in the reproduction above,
both modems report `CONNECT 14400/ARQ/HST/HST` (no V.42bis) and still transfer
1024 of 1024 bytes each way. The two synchronous TX-tap windows show:

| WAV time | 14400-bit/s forward channel | 450-bit/s back channel |
|---|---|---|
| 9.20–9.85 s | Answerer: `05 00 08` and `07 01` pass FCS | Caller: `06 01 04` passes FCS |
| 12.00–13.00 s | Caller: seven FCS-valid frames, sequence byte `0b`–`11`; **448 payload bytes**, exact against caller DTE offsets 496–943 | Answerer: `08 04 0f 08` plus **23 payload bytes**, exact against answerer DTE offsets 22–44 |

Between these windows the answerer changes TX codec rate from 7200 to 3000 Hz
at 9.872 s and the caller from 3000 to 7200 Hz at 9.964 s, from their codec
logs. The rate swap is not simultaneous. Neither window decodes any frames
when each channel is given to the opposite receiver.

The sustained forward data has `04 <sequence> <payload>` or `08 <sequence>
<peer-sequence> <value> <payload>`. Specifically, forward frame `08 10 04 08`
acknowledges or otherwise references peer sequence `04`, and the back-channel
frame `08 04 0f 08` references forward sequence `0f`; both carry real DTE bytes
starting at octet five. Independent audio and DTE comparison establish the
header lengths and sequence correspondence, **not** which frames cumulatively
acknowledge data, what the last octet measures, or what triggers reversal.
The forward fits have about **0.031 lattice units RMS**, with zero trellis
mismatches in both windows. An offline 8 kHz PCMU or PCMA round trip of the
second forward window keeps all seven frames and zero trellis mismatches;
fit RMS is 0.072 and 0.073 respectively.

The synchronized clips and matching DTE slices are in
`reference-data/hst-forward/`. With NumPy and SciPy installed, run:

```sh
make hst-replay-test HST_PYTHON=.venv/bin/python
.venv/bin/python tools/hst_forward_replay.py reference-data/hst-forward/after-0.wav
```

## Entry from V.22bis: XID, DM, then carrier loss

SUP0305/DSP0529 first trains **V.22bis at 2400**, not an HST-specific QAM
preamble. The unmodified vendored V.22bis RX (ITU-T V.22bis §6.3.1.1) trains
on a recording from each Courier role. No DSP state or decoded bits are
injected. The host-to-DSP nibbles preceding the flags carry standard V.42
§7.2 detection: caller `11 91` (DC1 with alternating parity), answerer
`45 43` (E, C), with nine extra mark bits between characters. On 8 kHz PCMU
replay, ordinary vendored HDLC RX accepts these CRC-16 frames:

| Sender | Fixed `&N8`, `&K0` on both sides | FCS bytes |
|---|---|---|
| Caller | `03 af 82 80 00 13 03 03 8a 89 00 05 02 04 00 06 02 04 00 07 01 0f 08 01 0f ff ff 03 48 53 54 c0 02 05 40` | `ac 86` |
| Answerer | Same XID (including address `03`, control `af`) | `ac 86` |
| Caller | `01 0f` (V.42 §8.2.4.11 DM, F clear) | `68 ee` |

The first part of the XID is the normal `82` format and `80` LAPM group.
The private tail is `ff ff 03 "HST" c0 02 <options> <rate-mask>`. Do not
search for an `HST` substring or follow the `ff ff` as if it were an
ordinary group length. With V.42bis allowed, the observed `f0 00 0f` group
with ID `V42` precedes this tail; it shifts the caller's XID completion by
60 ms and DM completion by 123 ms. It does not replace the HST tail.

| Matching profile at both ends | Measured options / rate mask | CONNECT |
|---|---|---:|
| `&N4` | `05 04` | 4800 |
| `&N5` | `05 08` | 7200 |
| `&N6` | `05 10` | 9600 |
| `&N7` | `05 20` | 12000 |
| `&N8` | `05 40` | 14400 |
| `&N0` | `07 1c` | 9600 |

In the fixed-14400, no-compression run, the closing flags for caller XID,
answerer XID and caller DM are at 7.239, 7.401 and 7.456 s respectively
in the supervisor TX logs. The caller then changes codec mode at 7.510 s
(TX 3000 / RX 7200 Hz) and goes AC-quiet; the answerer changes at 7.619 s
(TX 7200 / RX 3000 Hz), **108 ms later**. The caller does not wait for an
answerer UA here. A B0 run delays the XID exchange by about 3.38 s but
transmits the same three frames and connects at 14400. These are measured
transitions from a single profile, not specified timers or a proof that
DM alone causes the answerer to switch.

**Negative control:** a fixed `&N8` caller against a fixed `&N6` answerer
sent the same initial HST XID. The answerer replied with an **ordinary
LAPM XID with no HST tail**. On V.22bis they sent `03 7f` (SABME) and
`03 73` (UA); neither entered the HST codec modes or reported CONNECT.
Do not treat ordinary XID, UA, or standalone DM as evidence for HST.

`hst_startup.[ch]` parses and builds this observed XID profile without FCS
(the HDLC layer owns framing). It does not negotiate a rate, send DM, or
attach to the live engine. The fast regression `hst_startup_test` decodes
the matched, compressed and mismatched profiles from
`reference-data/hst-startup/`, and verifies byte-exact XID generation.
Those are 8 kHz PCMU conversions starting at 4.2 s in the original TX WAV.

```sh
make hst_startup_test
./hst_startup_test
./hst_startup_test caller reference-data/hst-startup/14400-0.ulaw
```

## Active V.22bis endpoint against the native Courier

`tools/hst_v22_peer_probe.cpp` replaces one board in the call with our
vendored SpanDSP V.22bis, HDLC, and `hst_startup` XID. It exchanges only 8 kHz
line samples with the original SUP0305/DSP0529, at half amplitude each way;
no replies or DSP state are injected into the native peer. The default
probe stops at the native codec-rate change. That result alone does not
prove HST waveform training or data.

| Native role | One change from the positive run | Observed through end of trial |
|---|---|---|
| Caller | None | Our answerer trains at 2400, receives HST XID then DM; native switches to TX 3000 / RX 7200 Hz at 7.401 s |
| Answerer | None | Our caller trains at 2400, receives HST XID, sends DM and mutes; native switches to TX 7200 / RX 3000 Hz at 7.314 s |
| Caller | Ordinary XID reply without HST tail | Native sends ordinary `03 7f` SABME and repeats it; no HST switch |
| Answerer | Send DM but keep the 2400 carrier and flags | No HST switch |
| Answerer | Mute at the same point without sending DM | No HST switch |
| Answerer | Do not handle the 2225 Hz answer tone | No 2400 training or HST switch |

The native answerer in this B1 profile sends **2225 Hz**, not the 2250 Hz
USB1 expected by the stock V.22bis caller. Our lab endpoint waits for
1.2 s of confirmed 2225 Hz, kicks off ordinary 100 ms S1, and resets the
local RX carrier estimate to 2400 Hz before acquisition. The native
answerer then trains normally. This is a lab policy for this special
answer-tone path, not a global V.22bis change. In the two positive calls
there were no native DSP faults, resets or line underruns. The controls
ran to 10.5 s; they establish that neither DM nor carrier loss alone is
sufficient in this tested profile, not timer values for every firmware.

```sh
make hst_v22_peer_probe HST_COURIER_DIR=../courier-emu
# R is the local SUP0305/DSP0529 ROM directory used in the native pair above.
./hst_v22_peer_probe "$R/courier-dual-standard-SUP0305-80188.rom" \
    "$R/courier-dual-DSP0529-tms320c25-words-be.bin" answerer artifacts/hst-answerer.log
```

Repeat with `caller` for the other native role. Optional controls are
`--plain-xid` for the native caller and `--hold-carrier`, `--omit-dm`, or
`--no-2225-kick` for the native answerer. The probe is not part of `make test`:
it needs the sibling emulator and local ROMs.

## Generated 450 bit/s back channel against the native answerer

Use the `answerer` probe command above and append `--back-tx` to exercise
one HST direction after the codec switch. The replacement caller generates
8-DPSK at 375 Hz and 150 symbols/s with a short root-raised-cosine pulse,
the observed back-channel differential map and scrambler, and HDLC bits
from vendored SpanDSP. It sends a short mark lead-in, flags and one
10-octet test frame (including `00 ff 7e`), without replaying native audio.
The probe detects renewed activity after a quiet interval, then waits 60 ms
before transmitting. This is a lab gate, not a measured HST protocol timer
or a forward QAM detector. In this setup it starts at 7.470 s; the native
DSP reports back-channel acquisition (`0347`) at 7.617 s.

The native DSP demodulates and descrambles the signal. The probe passively
grades fresh `3f40`–`3f47` receive words from its host interface, feeding
the low three bits LSB first into an independent HDLC receiver. Passing
requires both the DSP acquisition indication and exact frame bytes with a
valid FCS. These diagnostic words do not drive the waveform or replace
anything in the original firmware.

| Probe mode | Native RX acquisition | Exact marker at the DSP/host boundary |
|---|---|---|
| `--back-tx` | Yes | 1 valid, 0 bad FCS |
| `--back-pcmu` (one back-channel G.711 round trip) | Yes | 1 valid, 0 bad FCS |
| `--back-pcma` (one back-channel G.711 round trip) | Yes | 1 valid, 0 bad FCS |
| `--back-bad-fcs` (only the marker FCS changed) | Yes | 0 valid, 1 bad FCS |
| `--back-silent` | No | No marker |

All five trials had zero DSP faults, resets or line gaps. **The native
supervisor printed `CONNECT 14400/ARQ/HST/HST` even with the replacement
caller silent after DM.** The report is therefore not an acceptance
criterion. This experiment proves one-way 450 bit/s physical-layer frame
transfer to the original answerer's DSP, not peer DTE delivery, ARQ, or a
bidirectional HST connection. No `AT+MS` behavior changed.

## Forward receiver trained on original waveforms

In the matched native 14400 call, the first stable forward segment
(7.712–7.734 s) has three strong lines at 600, 1800 and 3000 Hz, consistent
with two alternating points rather than a single 1800 Hz answer tone. By
7.735–7.740 s the 1800 Hz power fraction drops from 46% to 7%.

The following 3096-symbol segment is reproducible: clock the
`1 + D^18 + D^23` scrambler, seeded with `0x1f7310`, with two mark bits at a
time and use the output dibit **directly** as the index into the 4800
constellation. In this training segment, applying the 4800 data differential
encoder does not match the wire. `tools/hst_forward_training.py` correlates
against the generated symbols, fits the carrier, sample clock and linear
equalizer on training only, and checks an independent 844-symbol holdout.
It then uses that same estimate for the 128-point 14400 data after the
24-symbol rate segment. It does not use data or CRC to pick an orientation,
fit the equalizer, or search for a working clock.

In the capture with our synthesized 450 bit/s signal active, long training
starts 123.6 ms after the codec switch. The holdout had **zero wrong symbols**
(RMS 0.031); the following 898 data symbols had **zero hard-sliced trellis
errors** and yielded `05 00 08`, FCS `39 73`. The exact frame also survived
separate PCMU and PCMA trials (companding in the live back-channel path and
applied to the captured forward audio before replay). The regression
recovers it with a shortened acquisition window and with fixed ±200 ppm
sample-clock offsets plus same-sign ±4 Hz carrier shifts. Silence and data
without training do not acquire. The original native/native capture also
passes the training receiver and yields the same initial control frame.

**The silent return-channel control also emits that same forward frame.**
The two checked directions in the active trial therefore prove physical
frame transfer, not that the forward frame acknowledges our marker, nor
DTE delivery or an ARQ exchange. This receiver is offline; it estimates
fixed slopes and has no live tracking or reacquisition loop.

To reproduce, append `--back-tx --forward-wav artifacts/hst-forward.wav`
to the native-answerer probe command above. The WAV begins at the codec
switch, at the actual 8 kHz PCM input to our endpoint. Then run:

```sh
.venv/bin/python tools/hst_forward_training.py artifacts/hst-forward.wav --duration 1.8
make hst-replay-test HST_PYTHON=.venv/bin/python
```

The first 1.8 seconds are indexed in `reference-data/hst-training/`; the
regression does not need the ROMs.

## Streaming 14400 receiver in the probe

`tools/hst_probe_forward_rx.hpp` consumes causal 8 kHz samples directly
in the probe, starting at our local V.22bis mute. The native codec rate
change is **not** an input to the receiver. A bounded streaming history
holds the first training samples; a one-time fit estimates fixed clock
and carrier slopes and 21 half-symbol-spaced equalizer taps. A disjoint
844-symbol holdout gates entry to the 128-point slicer. The receiver then
feeds differential-decoded and descrambled bits into HDLC as samples
arrive. In data mode, confident decisions drive a residual carrier phase
loop and an early/late equalizer-gradient timing loop; they adjust the
fractional sampling instant without changing line sample accounting. The
initial fit is a lab batch operation; there is no Viterbi decoder or
reversal reacquisition yet.

The linear, PCMU and PCMA waveform trials each delivered `05 00 08` with
valid FCS and zero holdout symbol errors; their holdout RMS was 0.074,
0.102 and 0.110 respectively. Companding now runs in both directions in
the probe, not just on forward replay. The ROM-free `hst-replay-test`
feeds the same existing training fixture to both receivers, including
the shortened window and fixed ±200 ppm / ±4 Hz offsets. Both reject
silence and the capture stripped of training.

## Byte-exact exchange across the first forward transmit window

With the native answerer kept in the forward role, queue a 23-byte binary
marker on its DTE. In `--duplex-dte`, the probe reacts to FCS-valid audio
frames, not trace events:

1. In response to the first native `05 00 08`, send `05 00 08` back.
2. Collect contiguous `04 <seq>` payloads starting at sequence 1. At
   sequence 8, send `05 08 08`. The eighth frame completed at about
   11.094 s and the ninth at 11.262 s in the measured run.
3. Once sequence 9 arrives, send `08 01 09 08` followed by our eight
   return bytes (`48 45 4c 4c 4f 00 7e ff`), acknowledging forward
   sequence 9 while carrying our first return frame. The native peer
   delivered the eight bytes on its DTE and sent `05 01 08` on the wire.

| Answerer probe arm | Forward bytes recovered / 23 | Return bytes delivered to native DTE / 8 |
|---|---:|---:|
| `--duplex-dte` | 23 byte-exact (through sequence 9) | 8 byte-exact |
| `--duplex-bad-data` (only return data FCS changed) | 23 byte-exact | 0; no `05 01 08` |
| `--forward-no-start-ack` (omit `05 00 08`, keep valid `05 08 08`) | 15 byte-exact (through sequence 8) | Not sent |
| `--forward-bad-ack` (valid startup reply, corrupt `05 08 08` FCS) | 15 byte-exact (through sequence 8) | Not sent |

In each control, the native DSP's receive-word tap verified the expected
presence/absence and FCS of the injected frames. All four ran to 15.5 s
with no DSP resets, faults or line gaps. The two window controls show
that merely delivering the `05 08 08` bytes to the DSP does not release
the ninth frame: both a valid startup reply and a valid window reply
were required in this profile. This is a bounded exchange with the
emulated original firmware, not a general ARQ engine or proof of physical
hardware interoperability.

To reproduce, append `--duplex-dte` (or one control from the table) to the
native-answerer probe command above. No new ROM-dependent data is needed
by `make hst-replay-test`.

## Long forward transfer, sequence wrap, and loss recovery

The answerer probe now has a separate receive-side ARQ test. The original
supervisor reads a deterministic **36 KiB** binary stream from its simulated
19,200 bit/s DTE with `&K0`; the probe compares its recovered bytes against that
independent source. `04 <seq>` and `08 <seq> …` add payload only in contiguous
order, with an observed **`ff → 00 → 01`** sequence wrap. The probe ACKs the
contiguous prefix after eight outstanding frames or 100 ms of partial-window
idle (a local policy, not a measured native timer). It re-ACKs exact recent
repeats without delivering their bytes again, and discards frames above a hole
until the native peer replays them.

| Probe option | Result | Loss/replay observation |
|---|---|---|
| `--long-forward` | 36,864 byte-exact, 270 contiguous frames, one wrap | No duplicates or out-of-order frames |
| `--long-forward-loss` | 36,864 byte-exact, 276 contiguous frames, one wrap | Corrupted only the first window ACK (`05 08 08`) and waited for a repeat. First exact repeat arrived 3500.2 ms after the bad ACK was queued; 12 exact repeats were suppressed over the trial. The native receive-word tap records one bad and a later valid window ACK. |
| `--long-forward-gap` | 36,864 byte-exact, 274 contiguous frames, one wrap | Dropped the first FCS-valid sequence-5 frame at the local ARQ input. Seven out-of-order arrivals were discarded before replay filled the hole. This is a frame-loss test, not a line-noise injection. |

All three completed with zero DSP resets, faults or line gaps. On these
long calls a frozen forward clock/carrier estimate lost valid frames that
training-directed offline replay could still read; the decision-directed
loops were required for the tested streaming setup. The earlier short
bidirectional and PCMU/PCMA waveform tests still pass. The ROM-free tests
also exercise the busy ACK slot, wrap, matching and conflicting repeats,
out-of-order frames, and the partial-window timer.

Use the native-answerer probe command above with one `--long-forward*`
option. The 100-second simulated deadline is a test bound, not a protocol
timer. These trials prove receiver-side recovery while the answerer keeps
the fast channel; they do not qualify a general HST transmitter, long
back-channel delivery, or hardware.

## Sustained return data and simultaneous transfer

The probe sends `04 <seq>` frames carrying up to 64 bytes over the
450 bit/s channel, with at most four unacknowledged frames. A valid
standalone `05 <ack> 08` or piggyback `08 <seq> <ack> 08 <payload>` on the
forward audio advances the cumulative send window. If the oldest
unacknowledged frame has been queued for four seconds, the probe replays
from that frame (five attempts maximum). The four-second interval is our
lab policy, not a native firmware timer. Neither the DSP receive-word tap
nor native DTE readback advances the send window.

| Probe option | Byte-exact data | Retransmission evidence |
|---|---|---|
| `--long-back` | 4096 bytes to the native DTE; 64 frames ACKed | 0 retries; final ACK at 82.101 s from first data queueing |
| `--long-back-bad-frame` | Same 4096 bytes | First sequence-5 attempt reached the DSP with a bad FCS. The probe replayed four frames and received the final ACK at 87.234 s. |
| `--long-back-ack-loss` | Same 4096 bytes, no duplicates at the native DTE | Two final ACK indications were deliberately ignored **after** audio/FCS decoding. Two frames were retried; sequence 64 reached the native DSP twice with valid FCS but appeared only once at the DTE. |
| `--long-duplex` | 36,864 bytes from the native DTE and a distinct 4096-byte stream to it in the same call | Seven native piggyback ACKs advanced the return window. No return retries; final return ACK at 88.340 s. |
| `--long-duplex-no-piggy` | Same two byte-exact streams | Ignoring the native piggyback ACKs (but still delivering their data) produced seven return retries; final return ACK at 95.647 s. |

All five trials had zero DSP resets, faults or line gaps. The native
answerer held the fast direction throughout. In the duplex test the two
local send paths share the 450 bit/s HDLC slot; pending forward ACKs get
priority over return data. The return sender doesn't yet wrap its sequence
at `ff`, request a reversal, or interpret other ACK formats. The ROM-free
regression checks the busy slot, cumulative ACK bounds, retry timer, replay,
and piggyback-ACK control. To reproduce a firmware trial, append the option
above to the native-answerer probe command.

## Next step

Qualify the opposite call role and live channel reversal/reacquisition,
then turn the probe state machines into an engine datapump with hardware
qualification. Keep `AT+MS=HST` fallback until then.
