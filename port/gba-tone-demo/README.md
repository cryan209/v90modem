# Baud GBA modem lab

A tiny bare-metal ARM7TDMI speaker experiment, not a complete V.90 modem.
Open `build/baud-modem.gba` in mGBA (or a GBA flash cartridge). It starts
automatically; **A** restarts, **B** stops. The screen follows the scripted
call stages. No inbound audio, actual network connection, data-mode
handshake, receiver, or pre-recorded modem audio.

The live synthesizer generates dial tone and DTMF 2900, V.8 ANSam/ (2100 Hz
carrier, 20% 15 Hz AM and 450 ms polarity reversals), real V.21 300 bit/s
CM/JM/CJ octets and 8N1 framing (V.8 6.3/7.4), V.34 Tone A/B and the 21-component
L1/L2 line probe (V.34 10.1.2, with L1 6 dB above L2), then the V.90 digital
side's Sd/Sd-bar and GPC-scrambled TRN1d (V.90 8.4.4/8.4.5; 384+48+8004
µ-law DS0 codewords with U_INFO=80). These are independent standard signal
generators, not the full modem protocol state machines. The transitions
are scripted and omit INFO, Jd, subsequent training and data mode; the
final **SIM CONNECT** stage is explicitly simulated.

## Build and test

Requires an ARM-targeting Clang and ARM bare-metal binutils, Python 3.
For example, on Scott's Mac:

```sh
make CC_ARM=/opt/homebrew/opt/llvm/bin/clang
make test CC_ARM=/opt/homebrew/opt/llvm/bin/clang
```

The optional test links against mGBA (default `/opt/homebrew/opt/mgba`, override
`MGBA_PREFIX`). It runs the ROM with mGBA's HLE BIOS, tests controls and
compares generated sample CRCs with native execution. It captures the
**emulated speaker output** to `build/actual-speaker.wav`, then independently
decodes the V.21 messages and measures ANSam and the V.34 probe spectrum.

The ARM7 generates four signed samples directly into Direct Sound A's
FIFO per timer-1 tick. Timer 0 divides the GBA's 16.777216 MHz clock by 2048
to give 8192 samples/s, timer 1 cascades every fourth sample, and the CPU
polls its interrupt flag. There are 16 initial silent FIFO samples and no
large software sample buffer. V.90's 8000 DS0/s source is held/resampled for
the 8192 Hz *speaker*; it is not asserted to be an interoperable analog
line signal. Code, sine table and small state fit in IWRAM, with 4 KiB
reserved for stack; a few words of diagnostic state are in EWRAM.

## Verified in mGBA (Jan 1, 2027)

- 8,168-byte ROM, 140-byte BSS; 87,942 generated speaker samples per
  scripted call, checksum `422770b5`, byte-exact against native DSP.
- No missed 4-sample timer deadlines; restart/stop/repeat controls passed.
- 570/570 CM/JM/CJ bits independently recovered from actual emulated speaker
  sound, not from the synthesizer bit queue.
- ANSam sideband ratios 0.101/0.100 (20% AM), all five phase reversals.
- All 21 probe tones and four spectral nulls detected, L1/L2 6.01 dB.
- All 8,436 digital-side V.90 DS0 codewords matched the independent
  expected checksum `acbec9a1` before speaker conversion.
- No physical GBA hardware or modem interop qualification yet.

The audio test checks the emulated sound, not just execution of the DSP.
Actual GBA hardware, speaker frequency response and FIFO behavior still
need a real-cartridge test.
