# USRobotics HST: offline forward and back-channel receivers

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

## Next step

Qualify the initial 2400-bit/s handshake (the 1991 firmware trains at 2400
before switching to HST; see `courier-emu/docs/hst-1991-timer-and-handshake.md`).
Use synchronized traces to distinguish requests, grants and acknowledgments
around a reversal and measure their timers. These results are needed for the
startup and ARQ state machines; steady-window decoding is not enough to
advertise HST on a real call.
