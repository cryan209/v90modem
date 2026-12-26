# Apple USB modem HT802 bench

Our V.90 **analogue** role on a real line: the engine drives the Apple USB
modem (SM56 codec, USB audio + HID line control, no DSP), which dials a
V.90 digital modem through a Grandstream HT802 FXS port. Findings and the
reasoning behind every default here are in `docs/apple_usb_modem_sm56.md`.
None of this is built by the main `makefile` or run by the test tiers.

| File | Role |
|---|---|
| `apple-native-call.c` | The call program: libusb audio at 9600 Hz, resampled to the engine's 8 kHz, clock fit, DTMF dialler, USB re-arm, duplex guard, TX/RX taps |
| `apple_rs.h` | Polyphase resampler, scaled by the measured codec clock offset (V.34 5.2 loop timing) |
| `apple.mk` | Extra make rule for `apple-native-call` |
| `engine-bench.patch` | Bench-only engine hooks, all behind `APPLE_BENCH_*` (shared CP alphabets, data Ucode lists, B1 confirm, PR4 window, LAPM N401, Phase 3 TRN and Phase 4 Ri entry counts) |
| `txlevel_ab.sh` | One bounded call with the bench defaults; writes `<name>.log`, `.rx.s16`, `.tx.s16`, `.cw`, `.bits` |
| `soak.sh` | `soak.sh <tag> <calls> [gap_s]`: repeated calls, one summary line each |
| `cx_call.py` | Dials the same number from a CX93001 on `/dev/ttyACM0` (second HT802 port), for comparison |
| `phaseprobe.c` | On-hook USB OUT packet-phase probe (inconclusive: IN is constant on-hook) |
| `loopprobe.c` | On-hook digital loopback check of the USB transmit path; needs no phone line. `gcc -O2 -I. -I/usr/include/libusb-1.0 loopprobe.c -lusb-1.0 -lm` |
| `ecpost.c` | Applies the echo canceller to saved taps, for replays of calls recorded without it |
| `hwloop.h`, `hwcall.sh` | A whole V.90 call through the modem's digital loopback against `v90_engine_peer`; no phone line. `bash hwcall.sh <name> <down\|up> <seconds> [HWLOOP_PPM=-44 HWLOOP_DRIFT_PPM=-0.5 HWLOOP_DROP_AT=30]`; needs the bulk PPP build, which is not in the repo |
| `lcp_responder.py` | The PPP LCP peer on the far engine's PTY for `hwcall.sh` |
| `usbreset.py` | `USBDEVFS_RESET` on the modem, rarely needed now |

## Build (on the bench host, from the repo root)

```bash
git apply tools/ht802_bench/engine-bench.patch
C_INCLUDE_PATH=/usr/include/libusb-1.0 make -f makefile -f tools/ht802_bench/apple.mk apple-native-link LIBUSB_LIBS=-lusb-1.0
```

There is no dependency tracking across the patch: after changing an engine
header, remove the objects that include it. Never relink while
`apple-native-ca` is running.

## Run

```bash
export APPLE_BENCH_NUMBER=<digits of the digital modem>
tools/ht802_bench/soak.sh a 15 60
```

`BENCH_DIR` sets the working directory for the scripts (default
`/root/ht802-bench/engine-head`).

Defaults set in `apple-native-call.c` with `setenv(..., 0)`, so an explicit
value wins:

- `ME_V34_TX_DBM0=-17`: the Apple TX path overloads above it.
- `APPLE_BENCH_DUPLEX_GUARD=-55`, `APPLE_BENCH_DUPLEX_DB=10`: measures the
  receive band above 3.9 kHz against 1.4-2.2 kHz over our CM +0.5 to +1.5 s.
  Above -55 dB the Apple TX path is throwing broadband bursts, and the call
  fails unless our TX drops 10 dB (3, 6 and 8 dB did not save it).
- `APPLE_BENCH_TRN_GUARD=-76` (dBFS): the same bursts can start after the CM
  window, at the end of INFO1 or at our Phase 3 TRN, and then v90d never
  answers our Ja. v90d is silent during TRN, so the 4.0-4.6 kHz band over
  TRN +0.1 to +0.5 s holds only our bursts (clean calls read -82 dBFS or
  less, bursting ones -71 or more). It needs the engine hook
  `me_bench_v90a_trn_entries` from `engine-bench.patch`.
- `APPLE_BENCH_RI_GUARD=-75` (dBFS): bursts that start after TRN stop v90d
  accepting our CPt, and it holds Ri until the 12 s Phase 4 deadline. Ri's
  own 4000 Hz component fills the band, but Ri repeats every 36 samples at
  9600 Hz, so the check measures 4.0-4.6 kHz of x[n]-x[n-36] over Ri +0.12
  to +0.27 s (clean calls -85 dBFS, stalls -58 to -67). Engine hook:
  `me_bench_v90a_ri_entries`.

Under `APPLE_BENCH_BURST_HANGUP=1` (set by `txlevel_ab.sh` while redials
remain) any of the three guards hangs up with exit 5, and the script resets and
redials.

- `APPLE_BENCH_EC=1` (`=0` turns it off): `near_echo`, least squares on
  echo-only blocks, cancels our transmit echo from the device-rate receive
  samples. Its window is `APPLE_BENCH_EC_LAG`/`APPLE_BENCH_EC_TAPS`, default
  48/480 (5-55 ms); the echo here peaks 17-19 ms after the TX tap. Without
  it, downstream above 34667 decides wrong on clean signal; with it,
  37333-45333 decode clean (see the doc). `APPLE_BENCH_EC_DRY=1` runs the
  canceller but subtracts nothing, for A/Bs.

- `APPLE_BENCH_LOOP_TIMING=1`: in data mode, steers the resamplers by the
  engine's decision-directed timing error (V.34 5.2). Without it the clock is
  whatever the answer tone gave, and downstream decays after 40 s or more.
  `=0` measures only. `[LOOP]` lines report every 5 s.

- `APPLE_BENCH_IMPLICIT_FB=1`: size each USB OUT packet from the oldest
  unused IN packet (the OUT endpoint is asynchronous with IN as its implicit
  feedback). `=0` is the fixed 9/10 pattern, which drops 13.5 ms about every
  90 s and turns any USB stall over 32 ms into transmit bursts. Never sleep while
  the stream runs: use `stream_wait()`.

- `APPLE_BENCH_RING_CHECK=1`: before off-hook, sends 0.4 s of a known pattern
  through digital loopback and exits 4 (reset and retry) if the device's OUT
  ring opened bad, about 1 session in 15-30.
- `APPLE_BENCH_RETRAIN_ON_LOSS=1`: asks for a V.90 9.5.2.1 retrain when trusted
  decisions collapse for 2 s. `=0` only reports (`[LOSS]`); use it in replays.

A call that ends at once with `Off hook: ... status=64, sense=0` has no loop
current (a good line reads 75 and about 250): check the cord and HT802 port.

`txlevel_ab.sh` adds the downstream defaults: `DRN=14` (45333) on the
max-min-gap Ucode list, data level 5500, slow DTMF, and the shared CP6 wide
alphabet.

Outcome words in `soak.sh` lines: `PPP` (PPP frames verified through LAPM),
`DATA` (data mode, no PPP check), `NODATA`, `BUSY` (no answer tone),
`USBDEAD` (USB IN delivered nothing).

## Compare completed batches offline

Use fresh tags and the same HT802, digital destination, codec and time
window. Alternate equal numbers of Apple and CX calls with the same idle
gap after each. For example, from the bench root with BENCH_DIR and
APPLE_BENCH_NUMBER set as above, run these one pair at a time on the rig
(use a new i for each pair). Keep the CX hold time fixed.

```bash
i=1
tools/ht802_bench/txlevel_ab.sh "pair-a-$i"
sleep 60
python3 tools/ht802_bench/cx_call.py "pair-c-$i" 25
sleep 60
```

After all calls finish, from the directory containing the raw logs run
(adjust the script path if the logs are elsewhere)

```bash
python3 tools/ht802_bench/summarize.py --apple pair-a-*.log --cx pair-c-*.cx.log
```

Existing soak logs work too, e.g. replace the Apple glob with
`soak-o-*.log`. Supply all calls including failures. Keep CX logs binary.
The tool warns about unequal counts and missing final reports. Check those
warnings before interpreting results. It cannot detect absent files or
verify matching settings.

* One file counts as one call. Apple PPP requires an exact echo on the
  last attempt. Rates use its last B1d startup, including data without PPP.
  Analogue retrain starts count across all attempts (V.90 §9.5.2,
  V.92 §9.7.2). A burst or SIT counts as a redial only if another attempt
  follows. The soak's reset metric is silent-start reset requests.
  Confirmed USB resets also include successful resets after bursts and SIT.
* CX PPP means at least one received frame with valid FCS after CONNECT
  (default async escaping). This is weaker evidence than Apple's two-way
  echo. Flag presence alone is listed separately. RX is downstream and TX
  upstream. Rates and local/remote retrains use AT&V1 only on connected
  calls. Missing counters are excluded from totals. The CX holds for a
  fixed interval while Apple can exit on echo, so retrain exposure differs.
