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
| `engine-bench.patch` | Bench-only engine hooks, all behind `APPLE_BENCH_*` (shared CP alphabets, data Ucode lists, B1 confirm, PR4 window, LAPM N401) |
| `txlevel_ab.sh` | One bounded call with the bench defaults; writes `<name>.log`, `.rx.s16`, `.tx.s16`, `.cw`, `.bits` |
| `soak.sh` | `soak.sh <tag> <calls> [gap_s]`: repeated calls, one summary line each |
| `cx_call.py` | Dials the same number from a CX93001 on `/dev/ttyACM0` (second HT802 port), for comparison |
| `phaseprobe.c` | On-hook USB OUT packet-phase probe (inconclusive: IN is constant on-hook) |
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

- `APPLE_BENCH_EC=1` (`=0` turns it off): `near_echo`, least squares on
  echo-only blocks, cancels our transmit echo from the device-rate receive
  samples. Its window is `APPLE_BENCH_EC_LAG`/`APPLE_BENCH_EC_TAPS`, default
  48/480 (5-55 ms); the echo here peaks 17-19 ms after the TX tap. Without
  it, downstream above 34667 decides wrong on clean signal; with it,
  37333-45333 decode clean (see the doc). `APPLE_BENCH_EC_DRY=1` runs the
  canceller but subtracts nothing, for A/Bs.

`txlevel_ab.sh` adds the downstream defaults: `DRN=14` (45333) on the
max-min-gap Ucode list, data level 5500, slow DTMF, and the shared CP6 wide
alphabet.

Outcome words in `soak.sh` lines: `PPP` (PPP frames verified through LAPM),
`DATA` (data mode, no PPP check), `NODATA`, `BUSY` (no answer tone),
`USBDEAD` (USB IN delivered nothing).
