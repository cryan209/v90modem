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
COURIER_PEER_LAW=alaw ME_V92_PCM_UPSTREAM=1 tools/courier_peer/run.sh /path/to/3453c.flash /path/to/c52.bin v92 out 262144 /tmp/courier-v92-alaw 0 180
```

`out` means the Courier calls our digital engine; `in` means our engine
calls the Courier. Optional final arguments are the pre-call delay in ms
and simulated training/data deadline in seconds. The adapter defaults to µ-law. Set `COURIER_PEER_LAW=alaw` to exercise
the A-law DS0 (particularly relevant for NZ/European networks). The simulated
analogue waveform is quantized once at the chosen network A/D; the receiving
D/A decodes that same law. No A-law/µ-law transcoding is involved. The original
Courier firmware is unchanged and determines the codec law from the exchange.
The Courier's CONNECT report and engine.log identify the modulation;
V.90/V.92 runs also require both endpoints to report the requested standard
and write the engine's negotiated rates to `negotiated.log`. A byte-perfect
fallback is still recorded, but exits nonzero. The engine log gives both link
rates (the fixture's Far callback
gets only the DTE CONNECT rate through this adapter). x2 into an analogue
403 is a negative role control, not a backend-supported digital originating
x2 call.

Set COURIER_EMU_ROOT or ENGINE_PEER to use another exact checkout or binary.
The tool preserves the caller's V.8 compatibility choice; absent that choice
the general engine's normal JM timing applies.

The runner defaults `ME_DUMP_DIR` to its fresh output directory to keep
simultaneous calls' diagnostic captures separate.

### 2026-12-30 qualification

At engine `42e7c53c`, eight simulated calls (both roles, both G.711 laws,
403 V.90 and 3453C V.92) each transferred 256 KiB in **each** direction,
byte exact. V.90 DS0 rates were 53,333/31,200 µ-law and 54,666/31,200
A-law (downstream/upstream); V.92 52,000/38,666 except A-law with the
Courier answering (48,000/38,666). All negotiated the requested modulation
with LAPM/V.42bis.

With the Jd hold made opt-in, eight additional 3453C V.92 calls compared
`ME_V92_JP_STATES=none` and `smartlink`, both roles and laws, 32 KiB each
direction. All were byte exact at the same respective negotiated rates.
The SmartLink profile did not add Jd repetitions in these particular calls;
the independent `v92_startup_test --jp-policy` tests the actual boundary
where the legacy hold would occur. These results are simulated, not
qualification of a physical modem or ATA.

### First-attempt V.92 startup (Su-bar receiver correction)

Swept the initial Sd wait on the unmodified engine, then fixed reception of
the original firmware's short, half-symbol-shifted Su-bar rather than
selecting an arbitrary wait. See [V.92 startup notes](../../docs/v92_full_startup.md).

16 fresh 3453C calls (both roles, both laws, 0/1/3/5 ms pre-call offsets)
with the normal initial Sd timing: all negotiated V.92/LAPM/V.42bis on
their first attempt and transferred 64 KiB each way, byte exact (2 MiB
total). The Courier-originated calls went from 24.5 s with one Phase 2
restart to 16.6–16.7 s without a restart. Courier-answering calls trained
in 18.4–18.5 s. Across all cases downstream was 48,000–52,000 and
upstream 36,000–38,666. For the directly matched outgoing zero-offset
case, downstream decreased from 52,000 after retraining to 50,666
(µ-law) and 48,000 (A-law) on the initial attempt. Upstream remained
38,666. Its CPu rate request is lower on that attempt; rate optimization
remains separate from fixing the missed transition.

12 independent libv90modem 0.10.5 originator cases (both laws, 0/0.2/0.65T
fractional analogue-path delays, exact/rounded Jp) also negotiated V.92,
transferred 16 KiB each way byte exact and held idle for 4 s. No physical
modem settings or production media path were changed.
