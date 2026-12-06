# Labs: interactive pages

Four HTML pages let you explore the modem without a phone line. All of them run
locally; none fetches anything from the network.

| Lab | What it is | How to open |
|---|---|---|
| **The Modem Lab** | Two real engines (WebAssembly) call each other on a virtual line: V.21 to V.92, x2 and K56flex | `make labs`, then the link it prints |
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
`dist/build-info.json` records the hash of every C source it was built from. On
6 December 2026, 31 of its 132 sources had changed since the 19 November build,
so the lab lags `main`. Rebuild with `tools/build_modem_wasm.py` (Emscripten
4.0.16; see [browser_modem_demo.md](browser_modem_demo.md#rebuild-and-verify)).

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
