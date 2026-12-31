# USRobotics HST: offline back-channel receiver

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

## Next step

Recover the forward QAM stream from the same pair and correlate its frames
with these back-channel captures across a channel reversal. In parallel,
qualify the initial 2400-bit/s handshake (the 1991 firmware trains at 2400
before switching to HST; see `courier-emu/docs/hst-1991-timer-and-handshake.md`).
Those results should drive the startup state machine and framing; decoded
back-channel frames alone are not enough to advertise HST in a real call.
