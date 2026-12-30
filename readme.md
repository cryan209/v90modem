# SIP V.90 Modem

A softmodem that answers and places modem calls over SIP. The RTP payload of a
G.711 call (PCMU or PCMA) carries exactly what a telephone network's digital
DS0 channel carries, so this program can be the **digital side of a V.90/V.92
call**: an ordinary analogue modem dials in through an FXS port, and we train,
send PCM codewords downstream, and bridge the data to a PTY.

It also runs V.34, V.32bis, V.22bis, V.21, V.23 and Bell 103/212A, the V.90
analogue role, V.91, clear channel (V.110/V.120), x2, K56flex, and fax (T.31
class 1, T.32 class 2.0, V.34 half-duplex). DSP is native where the standards
need it, with vendored SpanDSP and PJSIP for the rest.

**Documentation:** [user guide](docs/usage.md) · [docs index](docs/README.md) ·
[AT command reference](docs/at_commands.md) · [tools and make targets](tools/README.md) ·
[environment variables](docs/env_knobs.md) · [browser labs](docs/labs.md)

## Quick start

Install the [build dependencies](#building) first. From the repository root:

```bash
make sip_v90_modem
# Terminal 1: keep the modem running
./sip_v90_modem --sip-server pbx.example.net \
                --username modem --password 'your-password' \
                --pty-link /tmp/v90modem
```

In a second terminal, open the command/data port (picocom is optional):

```bash
picocom --baud 115200 --flow n /tmp/v90modem
```

Type `AT` then Enter; expect `OK`. `ATD6001` dials extension 6001 through your
PBX. Incoming calls are answered after two rings (`ATS0=0` selects manual
`ATA`). After `CONNECT`, the PTY carries data rather than commands. To hang up,
wait one second, type `+++` **without Enter**, wait another second for `OK`,
then send `ATH`. Exit picocom with Ctrl-A, Ctrl-X; stop the modem with Ctrl-C
in terminal 1.

The PTY is not a login or PPP server: an application must handle the payload.
See the [user guide](docs/usage.md) for a full first-call walkthrough, split
control/data ports, saving settings and troubleshooting. `AT$` lists AT help;
`./sip_v90_modem --help` lists launch options. Password arguments may be visible
in shell history and process listings; use a dedicated test account.

### Try it without a phone line

Two real engines calling each other in your browser, V.21 through V.92, with
no build needed (the WebAssembly is checked in):

```bash
make labs
# then open http://127.0.0.1:8781/web/
```

The index links the **Modem Lab** (type a message, pick a modem, hear and see
it cross the wire; `#v90`-style links jump to a modem) and the **V.90 DIL Lab**
(author a Ja descriptor and see the downstream rate it yields). See
[docs/labs.md](docs/labs.md).

To watch the native modem itself, with waveforms, constellations and the AT
console:

```bash
./sip_v90_modem --gui-loopback
# Browser alternative: ./sip_v90_modem --gui-web --loopback
```

Loopback demonstrates the modem but does not validate a real phone path.

## Status (6 December 2026)

Data connections work, but this is an interoperability project, not a
qualified replacement for every hardware modem. A loopback pass or a CONNECT
message alone does not show hardware compatibility, so each row says what the
evidence is.

"Vendor peers" below are other vendors' own soft-modem DSP code (Agere,
Broadcom, ESS, HSF, Intel 537EP, PCTel, SM56, SmartLink, and an emulated USR
Courier) run on emulated hardware by [D-Modem](docs/dmodem_interop.md). They
call us offline through `half_v90modem`, and live over SIP into `v90ras`. That
is the vendors' real code, but not their chips on a real line.

| Area | Evidence | Still open |
|---|---|---|
| **V.90 digital answerer** (the main goal) | The `v90ras` 10-line dial-in server takes live V.90 calls into data mode from Win95/Cisco FXS modems, Eicon Diva cards (56000 A-law since 23 Nov, 600 s soaks on two controllers with no errors or retrains), a USR Courier (52000/50666 from `AT&F1`, 6/6), the MT5634 and the RasFinder (20/24). Vendor peers live: 14/14 with PPP over Agere, Broadcom, ESS, HSF, PCTel, Intel and SM56 (30 Nov, 705e04e7); Intel 54666 with LAPM, 12/12; live round 8/8 at V.90 (Agere 4/4) since the Phase 4 equalizer fix (eebdc452, 2 Dec) | The Agere's occasional first-attempt retrain is its own: it does the same against D-Modem's digital modem (15/24 there, 18/24 against us); ESS renegotiates its own rate in data; the Intel/Conexant serial modem (stalled after our Jd) has not been retried since October |
| **V.90 analogue caller** | Eicon Diva hardware: 56000 down / 31200 up, both laws, LAPM/V.42bis, 26-minute transfers, PPP and HTTP; connects to both Diva cards again since the TopRouter BRI clock fix (bb4e1b79) | Other peers and networks |
| **V.92** | slmodemd: PCM upstream 36000 / downstream 54666, 5/5 first attempt, 240 s gapless payload (9d69c8cf); Quick Connect in engine tests and against slmodemd. Vendor-peer matrix offline: every row passes (27/27 at its last full run), with PCM upstream against SmartLink, ESS and Broadcom. The Intel acknowledges our CPd but sends no CPu, so we retrain it into V.90 (52000, 3/3, ccd7b329). Live V.92-offer round 8/8 with PPP. libv90modem (software, 6 Dec): V.92 with LAPM in both roles, both laws and 10/20 ms blocks, 16 KiB exact each way on all eight calls (47897f17). Engine pairs resume V.92 after retrains initiated by either modem, 32 KiB exact each way in both laws | A hardware V.92 peer; live vendor peers all settled on V.90 with a V.34 upstream, so live PCM upstream is untested; HSF V.92 fails at our -6 dBm0 INFO0d (falls back to V.34 26400; -12 dBm0 connects) |
| **V.34** | Eicon hardware both laws to 31200 (3200 dense path, 7/7 against the 7930); all six symbol rates at their Table 8 maxima in both laws on a software bearer (48/48 duplex combinations), and the automatic selector now reaches 2743/26400 and 3000/28800 when Phase 4 TRN qualifies (de766ccd); `--rtp-ptime 10` for a lower-delay bearer; 35-minute soaks; Diva modulation matrix passes V.90/V.34/V.32bis/V.22bis/V.22/V.21 on both cards. Vendor peers live: 12/12 with LAPM and PPP, Agere/Broadcom/Intel at 31200 with no retrain (aee37bb4) | ESS retrains in startup at 3200 baud (28800-31200; 3429 is clean but costs the Broadcom rate); sustained transfers as answerer; V.34 §§11.5-11.7 recovery coverage |
| **V.32bis, V.22bis, V.21, V.23, Bell 103/212A** | Engine-pair payload, now including inserted 60-500 ms gaps; Diva matrix above; emulated Courier V.32bis/V.22bis both directions, offline and live (Courier V.32bis PPP 4/4); V.21/V.23/Prestel against the CompuSpec M1000 | Broad hardware coverage |
| **Error control** | V.42/LAPM, V.42bis, V.44; MNP 2-4 on 8 of 9 live calls, and MNP establishment restarts across a retrain (043d9794); LAPM detection judges ODP characters, not spacing, which gave the Intel 537EP LAPM (6bfe0648); MNP5 implemented and reference-checked (4b6a4bb0) | MNP5 against hardware |
| **Fax** | Eicon pages both ways, both laws, up to 28800 bit/s | 33600 (class 2.1) on hardware |
| **x2** | Real USR Courier hardware: 5/5 at 50666/31200; client and server live over Asterisk with 10-minute byte-exact soaks | Wider peer coverage |
| **K56flex** | Client to the Eicon 7910 at 52000/31200 with PPP; the MT5634MU hardware client connects to our server at 44000/46000 with V.42bis. Retrain from data mode, started by either side: against the native HSF client, 8 KiB exact both ways after the retrain at 44000/28800 (3620962d) | Downstream at 48000/52000 degrades after a retrain (the client's probe-clock estimate, 974d8009); sustained checked payload |
| **V.91, clear channel, V.110/V.120** | V.91 against D-Modem's own V.91 over SIP (52000/62666, LAPM + V.42bis, data exact); retrain, escape to V.34 and transparent-mode refusal against D-Modem too; every V.91 clause checked against our own endpoints, including retrain with rate step-down; V.120 and clear channel through the Eicon 7900 TA | V.91 transparent mode granted by a foreign peer |

Headline result: on 8 October, two unbroken V.90 calls to the Eicon card ran
about 26.5 minutes each and checked **16,177,152 payload bytes** with no
sequence, CRC or payload errors. Both laws passed PPP (30/30 pings) and exact
1 MiB HTTP transfers. Measured application rates on that LAN path, with a
40 ms jitter buffer, were 6.44 kB/s binary and 6.21 kB/s HTTP.

Where the evidence lives: [hardware procedure and results](docs/v90_hardware_interop.md),
[Eicon soaks](docs/eicon_soak_ppp.md), [RasFinder](docs/v90_rasfinder_phase4.md),
[V.92](docs/v92_full_startup.md), [vendor peers](docs/dmodem_interop.md),
[live `v90ras` deploys](rig/v90ras/README.md), [MNP](docs/mnp.md),
[fax](docs/eicon_v34_fax_20261009.md), [x2](docs/x2_implementation.md),
[K56flex](docs/k56flex_implementation.md), and the open list in the
[gap analysis](docs/gap_analysis_2026-10.md).

## What the line must provide

V.90 downstream works only if the codewords we send reach the far end's D/A
converter unchanged. Everything between us and the FXS port must therefore:

- carry G.711 (PCMU or PCMA, the right law) with **no transcoding**;
- have no VAD or comfort noise, no echo cancellation, no gain or noise
  suppression;
- use a minimal, fixed jitter buffer (ours defaults to 200 ms, `ME_JB_MS`);
- end at an FXS port with a real D/A converter.

`make g711-path-test` probes a PBX path for byte-exact G.711. It is a live
network test, not a self-contained check: it needs an Answer()+Echo() extension
and account details passed through `G711_TEST_ARGS`. See the
[tool reference](tools/README.md#make-targets-outside-make-test).

## Configuration

The AT commands on the PTY are the supported interface: `AT+MS` chooses the
modulation for the next call, `AT+ES`/`AT+DS` error control and compression,
`ATS0` auto-answer. All are in the [AT command reference](docs/at_commands.md).

Start-up options set the power-on state:

| Option | Effect |
|---|---|
| `--sip-server`, `--username`, `--password` | Registrar and account; dialled numbers go to `sip:n@server`. Omit the server for peer-to-peer listening |
| `--no-register` | Keep outbound authentication without registering a new Contact; not the usual incoming-call setup |
| `--local-port`, `--rtp-port`, `--bind-addr` | Local SIP port, RTP port, address |
| `--rtp-ptime 10\|20` | G.711 RTP packetization in milliseconds (default 20) |
| `--pty-link path` | One console for commands and data (`+++` / `ATO`) |
| `--control-link path --data-link path` | A command console that always speaks AT, and a data-only port |
| `--mode name` | Power-on modulation offer (default `v90`): `v21`, `b103`, `b212`, `v23c`, `v22`, `v22-1200`, `v32`, `v32bis`, `v34`, `v90`, `v92`, `v91`, `k56`, `x2`, `x2-symm`, `clear`, `clear56`, `v120`, `v120-56`, `v110` |
| `--voice-mic name`, `--voice-speaker name` | Sound devices for DSVD voice (`AT+DSVD`), `default` or part of a name ([docs/dsvd.md](docs/dsvd.md)) |
| `--auto-answer rings`, `--connect-timeout s` | Factory S0 (default 2) and S7 (default 120 s) |
| `--profile file` | Keep `AT&W` profiles and stored numbers across restarts ([details](docs/at_stored_profiles.md)) |
| `--lines N [--recycle]` | N lines, one worker process each ([multi-line](docs/multi_line.md)) |
| `--gui`, `--gui-web`, `--gui-loopback` | Live signal monitor (below) |
| `--verbose` | Detailed engine log |

`--mode v90` also offers V.34, V.32bis and V.22bis as fallbacks, and V.32bis Annex A
automode meets a modem that has no V.8. `ME_MODE` takes the same names as
`--mode`. Most other `ME_*`, `V34_*` and `V90_*` environment variables are
diagnostics or experiments, not settings; [env_knobs.md](docs/env_knobs.md)
lists the few that are settings.

## How it fits together

```
 analogue modem ── FXS gateway ── SIP / RTP (G.711, untouched) ──┐
                                                                 │
 ┌───────────────────────────── sip_v90_modem ───────────────────▼────┐
 │  sip_modem.c        PJSIP: registration, calls, G.711 passthrough  │
 │  clock_recovery.c   fixed jitter buffer, exact 8000 Hz accounting  │
 │  modem_engine.c     call state, V.8/V.8bis, choice of datapump:    │
 │                       V.90/V.92 (vpcm_*, v90*, v92*), V.34 and     │
 │                       older (SpanDSP), x2, K56flex, clear channel, │
 │                       fax                                          │
 │  data_stack.c       V.14, V.42/LAPM, V.42bis, V.44; MNP (mnp.c)    │
 │  data_interface.c   AT interpreter and the PTY consoles            │
 └────────────────────────────────────────────────────────────────────┘
```

Each source file's header comment states its role and the spec clauses it
implements. `vpcm_*.c` is the layer V.90 and V.92 share. Not every decoder in
the tree is on the live path: `SRCS` in the `makefile` is the list that is.

## Building

`make` builds `sip_v90_modem` and the test binaries. SpanDSP
(`spandsp-master/`) and PJSIP (`pjproject/`) are vendored and always used; system
copies are not substitutes. Both are rebuilt automatically when the host OS or
architecture changes.

- **macOS:** install Apple's command-line tools (`xcode-select --install`) and
  Homebrew, then:

  ```bash
  brew install autoconf automake libtool pkg-config libtiff jpeg-turbo openssl@3 picocom
  make
  ```

  The makefile finds Homebrew itself. The vendored PJSIP build selects its own
  architecture suffix; no `ARCH_SUFFIX` override is needed.
- **Debian/Ubuntu:**

  ```bash
  sudo apt install build-essential autoconf automake libtool pkg-config \
                   libasound2-dev libssl-dev libopus-dev libtiff-dev \
                   libjpeg-dev uuid-dev python3 picocom \
                   libavformat-dev libavcodec-dev libswscale-dev \
                   libavutil-dev libv4l-dev
  make
  ```

`picocom` is only a terminal client; another serial terminal can be used.
For just the application, use `make sip_v90_modem`. Python 3 runs the GUI
launcher and test tools. See the [user guide](docs/usage.md#2-build) for build
checks and first-use steps.

Python analysis tools use a repo-local virtualenv:

```bash
python3 -m venv .venv
./.venv/bin/python -m pip install -r requirements-tools.txt
```

## Testing

| Command | What it runs |
|---|---|
| `make test-fast` | The quick tier ([tests/fast.list](tests/fast.list)), about 45 s |
| `make test-slow` | Long matrices ([tests/slow.list](tests/slow.list)) |
| `make test` | Both fast and slow tiers |
| `make pcm-loopback-test`, `make pcm-matrix` | V.90/V.92 PCM datapump, startup and recovery checks; all-profile matrix ([notes](docs/pcm_loopback_testing.md)) |
| `make v56-test`, `make v56-sweep` | V.34 modem pairs through synthetic noise, loss, delay and echo ([notes](docs/v56_loopback.md)) |
| `make v34-tone-matrix` | Score recorded modem tones for INFO0a, INFO1a and Phase 3 |
| `make x2-test x2-session-test x2-sym-test` | x2 components and sessions |

The runner is parallel, gives each test its own temporary directory, and keeps
the log of every failure in `test-logs/`. These are offline measurements; they
say nothing about hardware interoperability. Other targets are listed in
[tools/README.md](tools/README.md#make-targets-outside-make-test).

## Diagnostics

**Live GUI.** `--gui` opens a native macOS console, `--gui-web` the same in a
local browser. It shows RX/TX waveforms, constellations, eye diagrams, the
datapump and DS0 bytes, the AT console and training transitions, all held in
memory. `--gui-loopback` runs a local echo pair with V.21, V.22/V.32/V.34,
V.90/V.91 and V.92 profiles. See [GUI mode](docs/gui_mode.md).

**After a call.** `ATI6` shows the link (rates, protocol, octets, line level,
why it ended), `ATI11` the training detail, `ATY11` the line spectrum.

**Raw G.711 taps.** Set `VPCM_G711_TAP_DIR` to an existing directory to record
the bearer as `live-rx.g711` and `live-tx.g711`:

```bash
mkdir -p /tmp/v90-g711
VPCM_G711_TAP_DIR=/tmp/v90-g711 ./sip_v90_modem ...
```

**A recorded hardware run.** `tools/v90_hardware_interop.py` runs one bounded
call and keeps the log, both taps, hashes, the build revision and a parsed
timeline under `reference-data/artifacts/v90-hardware/` (passwords are
redacted; `--dry-run` checks the command):

```bash
./tools/v90_hardware_interop.py --label "Courier-V-Everything" --duration 180 -- \
  --sip-server asterisk.example --username 6001 --password 'secret' \
  --pty-link /tmp/v90modem
```

**Eicon soaks.** `tools/eicon_soak_test.py` runs timed download, upload and
simultaneous transfers, or PPP with pings and HTTP, against the Eicon answerer.
Run it from the wired Tower LAN ([setup](docs/eicon_soak_ppp.md)).

**Without G.711 passthrough.** If the local pjproject lacks passthrough codecs,
the modem falls back to a linear PCM bridge (the log says `falling back to
linear PCM bridge`). That is good enough for softmodem debugging, not for V.90.
`./scripts/softmodem_debug.sh` builds and launches in that mode
(`--log-file`, `--no-build`, `--skip-preflight`).

## License

GPL-2.0 (SpanDSP is LGPL; linmodem heritage is GPL).
