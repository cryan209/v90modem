# Labs: interactive pages

Four HTML pages let you explore the modem without a phone line. All of them run
locally; none fetches anything from the network.

| Lab | What it is | How to open |
|---|---|---|
| **The Modem Lab** | Two real engines (WebAssembly) call each other on a virtual line: V.21 to V.92, x2 and K56flex. Its Terminals panel gives you both modems' AT command ports; its Test suite panel runs `fast.list`'s 239 engine-pair rows | `make labs`, then the link it prints |
| **V.90 DIL Lab** | Author a Ja descriptor, impair the DS0, see the downstream rate (V.90 §8.4.1, §9.3.2.9) | `make labs`, or open [`tools/v90_dil_lab.html`](../tools/v90_dil_lab.html) directly |
| **Live signal monitor** | Waveforms, constellations, eye, DS0 bytes and AT console of a running modem | `./sip_v90_modem --gui-web --loopback` ([GUI mode](gui_mode.md)) |
| **Call HTML export** | One self-contained page decoding a recorded call | `./vpcm_decode --visualize-html call.html recording.wav` ([export](html_call_export.md)) |

## Opening the browser labs

```bash
make labs
```

This serves the repository on `http://127.0.0.1:8781/` (bound to localhost
only) and prints the address of the index, [`web/index.html`](../web/index.html),
which links every lab. `make labs LABS_PORT=9000` picks another port; Ctrl-C
stops it.

A server is needed because the Modem Lab loads JavaScript modules, which
browsers refuse from `file://`. For a single file that works offline from
disk, run `python3 tools/package_modem_demo.py` and open
`reference-data/artifacts/modem-lab.html` (it is generated, not tracked). The DIL
Lab is one file and opens from disk as it is.

## The Modem Lab

Pick a modem, type a message (or switch to **File**), and press **Dial & send**,
or Ctrl/⌘+Enter from anywhere on the page. Playback is sample-timed, and the
received text is checked against what was sent.

- **Deep links.** The URL fragment names the modem and follows the selection,
  so a link opens the lab ready to dial: `#v21`, `#bell103`, `#v22`, `#v22bis`,
  `#bell212`, `#v23`, `#v32`, `#v32bis`, `#v34`, `#v90`, `#v91`, `#v92`, `#x2`,
  `#k56flex` (`#k56` also works).
- **Line impairments** (analogue modes): noise, attenuation, clock drift and
  one-way delay, each direction seeded independently.
- **Signal inspector:** V.8 menus, INFO, Ja/DIL and LAPM frames decoded from
  the real exchange, with a time slider and JSON export.
- **Reliability test:** repeated fresh V.34/V.90/V.92 calls with 30 or 60 s of
  verified traffic each way; results export as JSON.

It is a closed-loop software demonstration: two copies of our own engine. It
says nothing about interoperability with hardware modems. Signal paths,
rebuilding the WASM and the test suite are in
[browser_modem_demo.md](browser_modem_demo.md).

**Engine freshness.** The WASM in `web/modem-lab/dist/` is a checked-in build;
`dist/build-info.json` records the hash of every C source it was built from, so
any source whose hash differs means the lab lags `main`. Last rebuilt
2026-12-07 from 3bfbbb96. Rebuild with `tools/build_modem_wasm.py` (Emscripten
4.0.16; see [browser_modem_demo.md](browser_modem_demo.md#rebuild-and-verify)).

## Terminals

The Modem Lab's **Terminals** panel is two modems you type at. Each is a
complete engine (`suite-peer.wasm`, `v90_engine_peer --interactive`) with
the AT interpreter `sip_v90_modem` serves on its PTY (data_interface.c), so
every result code, `CONNECT` line and data byte comes from the engines.
`web/modem-lab/dist/suite/terminal-pair.mjs` is the telephone line between
them and does what sip_modem.c does over SIP:

- `ATD` on one side rings the other: `RING` every 6 s, ten rings, then the
  caller is told there was no answer (SIP 480; the engine reports
  `NO CARRIER`). Dialling a side that is already in a call is busy (486).
- `ATA` while ringing, or `ATS0=n` beforehand, connects both sides; from
  then on 160-octet G.711 frames cross each way with one frame of delay.
- `ATH` (after `+++`) or a call the engine ends itself (`ME_HANGUP`)
  disconnects the other side, which prints `NO CARRIER`.

Each side is either the V.90/V.92 analogue client (`ME_V90_ROLE=analogue`)
or the digital server, chosen before power-on; other modulations ignore the
role.

**The line.** It is clean unless you set it otherwise before power-on:

- *One-way delay* (0 to 200 ms, both directions) holds whole 20 ms frames
  back; the codewords are untouched.
- *Noise, loss and clock* belong to an analogue side's own loop. They act on
  what that modem receives, after the network's D/A, through
  `web/modem-lab/wasm/line_model.c`: the same model the rest of the lab uses,
  now shared by both WASM builds. Each side has its own seed. A digital
  (server) side is on the DS0, which stays byte-exact, so its loop
  controls are disabled. V.34 and the other analogue-only modulations ignore
  the role, so set both sides to analogue to impair both loops.

Measured with fixed seeds, analogue left calling digital right in V.90:
noise at −66 dBm0 with 6 dB loss and 40 ms, −56 dBm0 at +30 ppm, or
−46 dBm0 all connect at 31200 / 56000 with data both ways. At −41 and
−36 dBm0 the call reaches data only after 69 s, at 2400 both ways, rather
than falling back to V.34. V.34 between two analogue sides: −56 dBm0 gives
33600 both ways, −46 dBm0 gives 28800 both ways, and ±50 ppm with 100 ms
gives 31200 both ways. (Noise levels as in
[browser_modem_demo.md](browser_modem_demo.md): the model's setting 30 is
−46 dBm0.)

A worker runs the line in real time, because the AT interpreter's
guard times (`+++`, 1 s each side) are wall-clock. Data mode does not echo
locally, as a real modem does not. The engine logs are under **Engine
logs**. The panel needs the suite build, so the single-file lab leaves it
out. `node web/modem-lab/test-terminals.mjs` scripts three calls on the same
two engines: a V.34 call answered with `ATA` and hung up from the far end,
a V.90 call auto-answered by `ATS0=1` (`CONNECT 31200` / `CONNECT 56000`),
and an unanswered call. A fourth pair calls in V.34 with both loops at
−46 dBm0 noise and 80 ms of delay: `CONNECT 28800` on the caller and `26400` on
the answerer, with data both ways. A fifth calls in V.90 with the analogue
caller's loop at −41 dBm0 noise: `CONNECT 31200` / `CONNECT 56000` in about
17 s (it used to be `CONNECT 2400` at 69 s; see
[v90_analogue_role.md](v90_analogue_role.md), "INFO0d missed outright").

## Test suite in the browser (prototype)

The Modem Lab's **Test suite** panel runs the 239 `engine_pair_test` rows
of [`tests/fast.list`](../tests/fast.list) in WebAssembly: two complete
engines, configured with AT commands over their DTE ports, call each other and
are graded by the same C driver as natively. Filter the rows, pick a worker
count, press **Run**; click a row for its output. With `make labs` it reads
the live `fast.list`, otherwise the copy in `dist/suite/rows.json` made at
build time. The same runner works in Node:

```bash
node web/modem-lab/test-suite.mjs [--grep V34] [--jobs 8] [--json out.json]
```

It is not a replacement for `make test-fast`, which stays the gate. The other
573 fast-tier rows (Python, shell, and the other C test programs) do not run
here, and nor do fax paths (SpanDSP's T.4/T.42 code is compiled but libtiff
and libjpeg are not linked).

**How it works.** Natively `engine_pair_test` forks two `v90_engine_peer`
processes, sends them frames over pipes and talks to each one's DTE over a
PTY. [`tools/build_suite_wasm.py`](../tools/build_suite_wasm.py) builds two
modules into `web/modem-lab/dist/suite/`:

- `suite-driver.wasm`: `engine_pair_test.c` and `fdm_bank.c`. Under
  `__EMSCRIPTEN__` only `spawn()` differs, handing over to
  `web/modem-lab/suite/suite_driver.c`.
- `suite-peer.wasm`: the engine (`SRCS` less `sip_modem.c`, with the real
  `data_interface.c` and AT interpreter), all of SpanDSP, and
  `v90_engine_peer.c`'s `peer_setup()`/`peer_frame()`/`peer_finish()`.
  `suite_peer.c` provides `openpty()`.

[`suite-runner.mjs`](../web/modem-lab/dist/suite/suite-runner.mjs) creates
a fresh peer instance per side and joins them to the driver through emulated
devices: frames in and out, and each PTY as a non-blocking queue of 1 KB in
each direction (as a real PTY holds). `data_interface.c`'s reader thread is
`di_reader_step()` (`DI_EXTERNAL_READER`), run before every frame and
whenever the driver touches the PTY. The driver's waits are real `usleep`s,
so the `+++` guard time holds. Native builds are unchanged: the same three
peer functions are driven by `main()`, and the reader thread loops on the
same step.

**Agreement with native** (7 December 2026, arm64 Mac): 238/238 pass in
Node and in the browser. Comparing every row's CONNECT, timing and
`closed loop:` lines with native, 238/238 are identical.

The last row to differ was the V.90 `--gap-ms 140 --gap-insert
--hold-seconds 30` row with `ME_V90_UPSTREAM_3429=0`: WASM ended at 398720
samples against native's 397600. That was not arithmetic. The strict V.90
CP receiver runs on a worker thread (`v90_cp_live_worker` in modem_engine.c),
and WASM has no threads. When the thread did not start,
`v90_cp_live_capture_append()` returned at once, so the browser build never
ran that decoder at all. A native peer with only that `pthread_create`
disabled ended at WASM's 398720; with only the Ja scan worker disabled it
stayed at 397600. The native peer also never synced the worker, so it raced
the media loop. One native run of the V.90 3429-baud upstream row ended at
127680 samples where 17 others ended at 128800.

Now `v90_engine_peer` calls `me_replay_wait_workers()` after each receive
and transmit, as `v90_engine_replay --sync` does. Where the CP worker cannot
start, the capture still runs and that call serves the posted request
itself, at the same frame boundary. Live calls are unchanged: no media
callback syncs, and a native process always has the thread. The gap row now
ends at 396320 samples in both builds. The Modem Lab's own engine
(`web/modem-lab/wasm/browser_peer.c`) syncs the same way each frame, so a
V.90 call in the lab now runs the strict CP receiver too; its CPt is
recovered CRC-clean.

Until 7 December 2026 the V.34 gap row differed too, and the cause was
floating-point contraction. clang on arm64 fuses `a*b+c` into one
multiply-add, even in SpanDSP's unoptimised build, and WebAssembly has no
such instruction. In that row both sides' input is byte-identical up to
15.89 s, but the answer's transmit diverges at 15.71 s. Its first DATA
receiver figures differed: answer distance to grid 0.1412 / 36.9 dB natively
against 0.1426 / 36.8 dB in WASM, and call 0.1352 against 0.1297. The 140 ms
gap's §11.6 retrain then amplified that into different ones-lock, baud and
refit decisions. The makefile now builds SpanDSP and the engine with
`-ffp-contract=off` (`FP_CFLAGS`). Apple clang still fuses multiply-adds
inside `#pragma clang optimize off` (optnone) code whatever the flag says.
So v34rx.c now drops its optimisation regions and is built whole at -O2
under clang, as under gcc. With that the row ends at WASM's 376960 samples
(375520 before). The same change moved two v34_duplex_test rows in
tests/fast.list off their old draws. Neither fault is in the flags, and each
row now pins a seed that passes with and without contraction. The 3429/28800
row fails on 1 seed of 32 in either build (seed 17 with FMA, seed 1 without).
The 2743-baud 26400 pick is a coin flip in both builds, made each way on only
1-2 of seeds 1-8, at 48, 50 and 52 dB alike. Before 1 KB was imposed on the
engine-to-DTE side as well, five payload-heavy rows also differed, which
is how the PTY depth was found. The browser build now runs the strict CP
decoder too, so a full Node run takes about 200 s with 6 workers (136 s
before).

## V.90 DIL Lab

Choose a preset (the Courier and SmartLink ones are descriptors recovered from
real modems' Ja; the V.91 Table 5 default is there too), or edit N, LSP, LTP,
SP, TP, H and the training Ucodes. The page draws the DIL the
descriptor asks for, applies the impairments you choose to the DS0, and shows
the constellation per data-frame interval, the CP offer (V.90 Table 14) and the
resulting downstream rate. **Ladder from audio** builds a training ladder from
a sound clip. The same parser and DIL generator back
[`tools/v90_ja_scan.js`](../tools/v90_ja_scan.js), which searches demodulated
Ja bits for a descriptor and aligns it against a G.711 capture.
