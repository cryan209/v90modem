# Native CourierEmu against the current v90modem engine

This tool compiles the existing CourierEmu C++ `pcm_call.cpp` fixture against
its native `libcourieremulib.a`, replacing only 86Box's embedded modem bridge
with a raw G.711 pipe to this checkout's `v90_engine_peer`. The peer's actual
PTY carries binary data. Original supervisor and DSP firmware do the
training and modulation; no firmware patches or replayed handshake are used.
The existing fixture compares the entire received payload from each DTE.
The adapter also requires clean child exit. Both ends run on a common
simulated clock, with the fixture's 40 ms pipeline and line-level calibration;
this is not a real telephone line or a live SIP test.

Build the engine and CourierEmu's library first. Supply local firmware files
and a new output directory; neither this tool nor Git contains the ROMs:

```sh
make v90_engine_peer
# In ../courier-emu, build courieremulib/build as described in its README.
tools/courier_peer/run.sh /path/to/403.rom /path/to/dsp.bin v90 out 16384 /tmp/courier-v90
ME_V8_SMARTLINK_COMPAT=1 tools/courier_peer/run.sh /path/to/403.rom /path/to/dsp.bin v90 out 16384 /tmp/courier-v90-compat
ME_V92_PCM_UPSTREAM=1 tools/courier_peer/run.sh /path/to/3453c.flash /path/to/c52.bin v92 in 16384 /tmp/courier-v92
```

`out` means the Courier calls our digital engine; `in` means our engine
calls the Courier. Optional final arguments are the pre-call delay in ms
and simulated training/data deadline in seconds. The adapter uses µ-law.
The Courier's CONNECT report and engine.log identify the modulation;
the engine log also gives both link rates (the fixture's Far callback
gets only the DTE CONNECT rate through this adapter). x2 into an analogue
403 is a negative role control, not a backend-supported digital originating
x2 call.

Set COURIER_EMU_ROOT or ENGINE_PEER to use another exact checkout or binary.
The tool preserves the caller's V.8 compatibility choice; absent that choice
the general engine's normal JM timing applies.
