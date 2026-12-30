# DSVD 1.0 voice (`AT+DSVD`)

Voice beside V.42 data as the DSVD modems of 1995-96 did it. This is **not V.70**
([v70_dsvd.md](v70_dsvd.md)): there is no V.76 multiplex, only a second LAPM address. No
specification is in `ITU Docs`; the protocol below was read off a USRobotics Sportster Vi
(emulated in courier-emu, its own firmware), and only that modem has been tried.

| Layer | File |
|---|---|
| Frames for another DLCI | `v42_set_aux_handler()`, `v42_tx_aux_frame()` in `v42.c` |
| Protocol | `dsvd.c/.h` |
| Coders | `dsvd_codec.c/.h` |
| Engine end, WAV files | `dsvd_voice.c/.h` |
| Microphone and loudspeaker | `dsvd_audio.h`, `dsvd_audio_dev.c` (pjmedia) |

## Use

`AT+DSVD=<enable>,<handset>,<codec>`; factory `0,2,0`.

- enable: 1 offers it when calling and accepts it when called.
- handset: 0 down, 1 up (rings the far end), 2 up whenever the far one is. Obeyed during a call.
- codec: 0 any, 1 TrueSpeech, 2 Opus, 3 GSM 06.10, 4 ADPCM (G.726, 16 kbit/s), 5 G.729A.

`sip_v90_modem --voice-mic default --voice-speaker default` gives it sound devices; part of
a device's name picks another, and a wrong name lists them. They are open only while both
handsets are up, and the **microphone only with the handset at 1**: a call that is answered
automatically is listen-only until `AT+DSVD=1,1`. Echo is cancelled when both are open.
Silence is not sent, which leaves the line to the data. macOS asks once whether the terminal
may use the microphone; if that is refused, silence is all it gives.

`ME_DSVD_RX_WAV` records what is heard and `ME_DSVD_TX_WAV` is said once as the voice path
opens, before the microphone.

## Coders

The Sportster Vi speaks **TrueSpeech 8.5** only. libavcodec decodes it; nothing free
encodes it, so to a Vi we can **listen but not speak**. The other coders work between two
of this program. TrueSpeech and Opus are built in when pkg-config finds libavcodec and
libopus. G.729A needs `make clean; make G729A_SRC=...` with the ITU's source
([v70_dsvd.md](v70_dsvd.md)). Other makers' ADPCM and G.729 modems have not been seen: how
those announce their coder is unknown, so ours will not match them.

## Protocol

Address octet 83 for the calling modem's commands and their responses, 81 for the answering
modem's.

1. Once the link is up the caller sends an XID, up to 3 times. The answerer returns it.
   ```
   83 AF  82 FF FF  06 "DSVD10"  02 01 01  05 01 00  06 01 02  07 01 01  08 02 00 3C
   ```
   Tag, length, value: 6 is the speech frames in a packet (the Vi's `AT-SSB`); 2 is taken to
   be the coder, 1 TrueSpeech; the rest are not known. An answerer never offers. A calling Vi
   holds back its own CONNECT for about 6 s if nobody answers.
2. Lifting a handset sends SABME (7F), repeated until UA (73): this is the ring. Speech
   starts when both ends have done so. DISC puts it down.
3. Speech is UI (03), an octet of 2n+1 with n counting modulo 32, then two 32-octet
   TrueSpeech frames: one packet in 60 ms.

Our own addition: a caller with more than TrueSpeech appends parameter 40h, its codecs in
order of preference; the answerer returns the one it takes. Without parameter 40h it is
TrueSpeech. A Vi that was sent the parameter still agreed on TrueSpeech.
