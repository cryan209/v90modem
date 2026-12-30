#!/usr/bin/env python3
"""Regenerate docs/env_knobs.md: every environment variable the code reads.

Usage: tools/env_knobs_inventory.py > docs/env_knobs.md   (from the repo root)
       tools/env_knobs_inventory.py --check   (fails if the committed doc differs;
       in tests/fast.list, so hand edits and unregenerated knobs are caught)

Finds names passed as string literals to getenv(), parse_env_int(), env_or(),
V34_DIAG_GETENV() and v34_diag_flag().  A name read through any other path
is missed, so keep new knobs on one of those readers.  For each name it
records where it is read, the default when the call states one, the nearest
comment, and whether any test, script, current doc or the project history
mentions it.  SETTINGS below is the hand-kept list of real settings; the rest
is classified by name.
"""

import glob
import io
import os
import re
import subprocess
import sys

# The knobs a user is expected to set.  Everything else is a diagnostic, a
# test hook, or a switch left over from an experiment.  Keep this short.
SETTINGS = [
    ("ME_MODE", "Power-on modulation offer (`--mode`); `AT+MS` overrides it per call."),
    ("ME_V90_ROLE", "`digital` (default) or `analogue` for V.90/V.92."),
    ("ME_V92_PCM_UPSTREAM", "Offer V.92 PCM upstream (Table 18)."),
    ("ME_V92_JP_PHASE", "Default exact Table 22 fractional Su extension. rounded selects old SmartLink-safe 0/T/2, off sends zero, numeric [0,1) forces that fraction."),
    ("ME_V90_UPSTREAM_3429", "1 enables V.90 6.2's optional 3429-baud upstream (to 33600): as the digital modem INFO0d bit 40 and INFO1d's 3429 row, as the analogue modem 3429 when offered. Off until the live V.34 fallbacks are fixed (docs/dmodem_interop.md)."),
    ("ME_DATA_FRAMING", "Force `v14` or `lapm`; normally `AT+ES` decides."),
    ("ME_DATA_COMPRESSION", "Force a compressor; normally `AT+DS`/`AT+DS44` decide."),
    ("ME_DSVD_RX_WAV", "File for the speech heard on a DSVD call (`AT+DSVD`)."),
    ("ME_DSVD_TX_WAV", "WAV file to say on a DSVD call (16-bit mono, 8 or 16 kHz)."),
    ("ME_V42_T400_MS", "V.42 T400 (9.1.1)."),
    ("ME_JB_MS", "Fixed RX jitter buffer depth in ms (default 200; 0 = pjmedia adaptive)."),
    ("ME_V8", "0 replaces V.8 with V.25 ANS."),
    ("ME_V8BIS", "1 runs V.8bis before V.8."),
    ("ME_V8_ADVERTISE_V32", "0 withdraws the V.32 bit from V.8."),
    ("ME_V8_ADVERTISE_V91", "1 offers V.91 in V.8."),
    ("ME_V8_TX_POWER_DBM0", "V.8 transmit level."),
    ("ME_V34_TX_DBM0", "V.34 nominal transmit level before INFO1 power reduction (default -14)."),
    ("ME_V25_ANS_AA", "1 answers plain ANS with V.32bis AA (Annex A.2.1.3)."),
    ("ME_V22_LEGACY", "0 withdraws the V.8-less V.22bis (USB1) path."),
    ("ME_LEGACY_AUTOMODE", "0 withdraws automode detection of V.21, Bell 103/212A and V.23 peers."),
    ("ME_V22_GUARD", "V.22bis guard tone in Hz (0, 550 or 1800)."),
    ("ME_V34_BAUD", "V.34 symbol-rate ceiling (default 3429)."),
    ("ME_V34_PREFERRED_BAUD", "First-attempt ceiling for the plain duplex V.34 answerer. Before CONNECT, an 11.5 retrain can try another symbol rate within the configured ceiling and the peer's INFO0 capabilities."),
    ("ME_V34_BPS", "V.34 start bit rate ceiling (0 = the symbol rate's maximum)."),
    ("ME_V90_MAX_TX_DBM0_CODE", "INFO0d bits 33:37, the transmit power we can honour."),
    ("ME_V92_MH", "1 arms V.92 modem-on-hold (9.10)."),
    ("ME_K56FLEX", "0 disables; 1 is AT+MS=K56 (a K56flex client call when we dial, a server call when we answer); probe also runs the transmit-only probe when V.8bis fails. Overrides AT+MS=K56."),
    ("ME_CLEARMODE", "1 offers RFC 4040 CLEARMODE for CLEAR/V.110/V.120."),
    ("ME_V110_SYNC", "1 runs V.110 synchronous."),
    ("ME_V120_ACK", "1 runs V.120 acknowledged mode."),
    ("ME_V120_VERIFY", "1 runs V.120 XID link verification."),
    ("ME_V120_COMPRESS", "1 runs V.120 Annex C compression (needs ME_V120_ACK)."),
    ("SIP_FORCE_PCMU", "1 offers PCMU only."),
    ("ME_V32BIS", "0 withdraws V.32bis entirely (V.8 bit and Annex A)."),
    ("ME_V32BIS_MAX_BPS", "V.32bis rate ceiling (default 14400)."),
    ("ME_V8_ANSWER_TONE", "Answer tone: ANS or ANSam, with or without phase reversals."),
    ("ME_V8_ON_EARLY_MEDIA", "0 waits for the 200 OK before starting V.8."),
    ("ME_V8_RING_TIMEOUT_MS", "How long a caller sends CI through ringback (default 60000)."),
    ("ME_V8_CI_REPEATS", "CI repetitions while ringing a hunt group."),
    ("ME_V8_SMARTLINK_COMPAT", "1 opts into the legacy SmartLink ANSam hold and extended CJ timeout; default 0 replies to validated CM immediately. Set only on known SmartLink test lines."),
    ("ME_V34_ECHO", "Receive-path echo handling: none, notch or canceller."),
    ("ME_V34_RENEG", "0 never initiates a V.34 11.6 rate renegotiation (answering one is unaffected)."),
    ("ME_V34_RETRAIN_ON_LOSS", "Per-call cap on V.34 retrains when the receiver stops decoding (default 4)."),
    ("ME_V90_RETRAIN_ON_LOSS_DWELL_MS", "Minimum time between those retrains."),
    ("ME_V90_MAX_DOWNSTREAM_RATE", "V.90 downstream ceiling in bit/s (AT+MS does the same per call)."),
    ("ME_V90_DATA_LEAN", "1 drops the V.90 data-mode measurement work (embedded targets)."),
    ("ME_DUMP_DIR", "Non-empty enables selected asynchronous engine training PCM dumps; also scopes other diagnostics. Set one directory per process."),
    ("ME_G711_CAPTURE", "Record the wire codewords both ways."),
    ("VPCM_ME_VERBOSE", "Engine log verbosity."),
]

# Switches kept deliberately although nothing in the tree sets them, with the
# reason, so the removal backlog does not list them.
KEPT = {
    "V90_T3_FSE_TAPS": "experiment: V.90 upstream T/3 FSE length (odd 7..41; default 41 at every rate since 2026-12-12, was 21 at 3000/3200). 41 at 3200 won live (Agere/Broadcom 28800 -> 31200 up); three timing-sensitive slow rows pin 21",
    "ME_V90_UPSTREAM_T2": "pending experiment: the V.90 upstream through the ordinary V.34 receiver has never been compared",
    "ME_V90_PHASE_SWEEP": "diagnostic mode: holds one upstream frame-phase candidate for grading",
    "ME_V90_CP_BAUD_CODE": "offline CP search control (v90_cp_live.c)",
    "ME_V90_CP_BROAD_MAP": "offline CP search control (v90_cp_live.c)",
    "ME_V90_CP_CARRIER": "offline CP search control (v90_cp_live.c)",
    "ME_V90_CP_CARRIER_STEP": "offline CP search control (v90_cp_live.c)",
    "ME_V90_CP_DIRECT_CARRIER_STEP": "offline CP search control (v90_cp_live.c)",
    "ME_V90_CP_DISABLE_DIRECT": "offline CP search control (v90_cp_live.c)",
    "ME_V90_CP_ENABLE_ADAPTIVE_FALLBACK": "offline CP analysis: the slow adaptive receiver",
    "ME_V90_CP_FREEZE_SAMPLE": "offline CP search control (v90_cp_live.c)",
    "ME_V90_CP_MAP": "offline CP search control (v90_cp_live.c)",
    "ME_V90_CP_ORDER": "offline CP search control (v90_cp_live.c)",
    "ME_V90_CP_SEARCH_END": "offline CP search control (v90_cp_live.c)",
    "ME_V90_CP_SEARCH_START": "offline CP search control (v90_cp_live.c)",
    "ME_V90_CP_TIMING": "offline CP search control (v90_cp_live.c)",
    "ME_V90_SMARTLINK_DUMMY_CPT": "interop: the only way to enable v90_repair_smartlink_dummy_cpt() (tested in vpcm_loopback_test)",
    "ME_TRAINING_TIMEOUT_MS": "interop: lengthens the 60 s training cap for multi-retrain calls",
    "V8_GUARD_TONE_HZ": "national V.8 guard-tone option, off by default",
    "V8_GUARD_TONE_LEVEL": "national V.8 guard-tone option, off by default",
    "ME_V92_MH_INITIATE": "test hook: provokes V.92 9.10 modem-on-hold against a real peer",
    "ME_V92_MH_GRANT": "test hook: V.92 9.10 modem-on-hold grant/deny",
    "ME_V90A_CHOOSE_V34": "test hook: the V.90 analogue role's first INFO1a chooses V.34 (Table 11, 9.2.2.1.9)",
    "ME_V90A_V34_AFTER_FAILURES": "V.90 analogue role: choose V.34 in INFO1a after N 9.4.2 Phase 4 failures (default 2, 0 never)",
    "ME_V90A_8K_FEED": "open investigation: V.90 analogue role over a real loop",
    "ME_V90A_DIL_REQUIRE_PLAN": "open investigation: V.90 analogue role over a real loop",
    "ME_V90A_TRN1D_ADAPT": "open investigation: V.90 analogue role over a real loop",
    "ME_V90A_TRN1D_MU": "open investigation: V.90 analogue role over a real loop",
    "ME_K56FLEX_BLIND": "experimental V.8bis: nonempty/nonzero-prefix enables blind exchange; normally unset",
    "ME_K56FLEX_RATE": "experimental PCM probe mapper rate, default 56000 bit/s; not an upstream rate",
    "ME_K56FLEX_ROLE": "client: client-model V.8bis octets, and no server call when answering; server: keep the calling-server exchange instead of a client call",
    "ME_X2_SYMMETRIC": "diagnostic override of AT+MS=X2S: nonzero selects symmetric DS0 mode",
    "ME_V34_TX_PREEMP": "diagnostic: forces Phase 3 pre-emphasis to measure a peer against a flat spectrum",
    "ME_ANS_NOTCH_RATIO": "interop: lets ANSam through band noise on a poor line (a caller otherwise sends CI all call)",
    "ME_SOUNDER_RMS": "measurement: level of the channel sounder (ME_SOUNDER)",
    "V32BIS_TRN_SYMBOLS": "test hook: a far end that sends long TRN (slmodemd runs to ~8000)",
    "V32BIS_DATA_CARRIER": "experiment: data-mode carrier loop gains as i:p (default 100:500000, V.17's tracking values; 0:0 keeps the acquisition gains 5000:40000, which ring)",
    "V32BIS_S_FREQ_EST": "experiment: default on; 0 drops the received-carrier offset measured from S (2.1's +-7 Hz), so start-up fails from 2 Hz as before",
    "V32BIS_TEST_DROP_FIRST_R": "test hook: the answer modem ignores the first rate signal, so the far end's start-up restart (AA) is exercised",
    "ME_V90_ANALOGUE_DIL": "V.90 analogue role: configuration and the open real-loop investigation",
    "ME_V90_ANALOGUE_INFO1A_REPEATS": "V.90 analogue role: configuration and the open real-loop investigation",
    "ME_V90_ANALOGUE_INFO1D_TIMEOUT": "V.90 analogue role: configuration and the open real-loop investigation",
    "ME_V90_ANALOGUE_INFO1D_WAIT_MS": "V.90 analogue role: configuration and the open real-loop investigation",
    "ME_V90_ANALOGUE_JA_SD_BAR_MS": "V.90 analogue role: configuration and the open real-loop investigation",
    "ME_V90_ANALOGUE_LD": "V.90 analogue role: configuration and the open real-loop investigation",
    "ME_V90_ANALOGUE_RATE_RENEGOTIATE_MS": "V.90 analogue role: configuration and the open real-loop investigation",
    "ME_V90_ANALOGUE_SCR": "V.90 analogue role: configuration and the open real-loop investigation",
    "ME_V90_ANALOGUE_SD_LINE": "V.90 analogue role: configuration and the open real-loop investigation",
    "ME_V90_ANALOGUE_SD_LINE_MIN": "V.90 analogue role: configuration and the open real-loop investigation",
    "ME_V90_ANALOGUE_STARTUP_DRN": "V.90 analogue role: configuration and the open real-loop investigation",
    "ME_V90_ANALOGUE_SR": "V.90 analogue role: configuration and the open real-loop investigation",
    "ME_V90_ANALOGUE_UINFO": "V.90 analogue role: configuration and the open real-loop investigation",
    "ME_V90_ANALOGUE_UPSTREAM_MAX_N": "V.90 analogue role: configuration and the open real-loop investigation",
    "ME_V90A_SLOT_LEVELS": "V.90 analogue role: configuration and the open real-loop investigation",
    "ME_SOUNDER": "measurement mode: transmit the channel sounder instead of a modem",
    "ME_V8_TE_MS": "open experiment: enforce V.8's Te silence (live A/B owed)",
    "ME_V90_JA_FALLBACK_ANCHOR": "open: anchor the 9.3.1.3 Sd allowance on the first Ja bit (real-loop work)",
    "ME_V90_SLIP_ROT_SWEEP": "diagnostic: static-rotation sweep in the upstream slip search",
    "V34_MP_TX_BITS": "diagnostic: dump the transmitted MP bits",
    "V32BIS_DATA_EYE": "diagnostic: V.32bis data-mode eye log",
    "P3_LEGACY_FRONTEND": "offline decoders compare the old Phase 3 front end",
    "V34_HDX_SPEC_TRAINING": "recent fix (2026-10-09): A/B against other fax peers still useful",
    "V34_DUPLEX_SPEC_S": "recent fix (default since 2026-11-26): the V.34 10.1.3.7 Phase 4 S/S-bar; 0 restores the old 0/90-degree generator for an A/B",
    "V34_P4_ANSWER_J_FRAMING": "experiment (2026-11-26): 1 keeps the answerer's Phase 3 receiver into Phase 4 and frames the caller's J' (loopback 139/144 vs 143/144); off until live evidence",
    "V90_CARRIER_TRACK_P": "experiment (2026-11-26): proportional gain of the V.90 primary training carrier loop (default 40000; plain V.34 uses 2000000); D-Modem V.90 rows A/B 35/40 vs 34/40 at 2000000, no difference; docs/v34_carrier_loop.md",
    "V34_P4_KEEP_BAUD_PHASE": "recent fix (default since 2026-11-26): the plain V.34 TX symbol clock runs on into Phase 4; 0 restores the reset for an A/B",
    "ME_V90_T3_NO_CARRIED_B1": "recent fix (2026-11-26): 1 skips the B1 template seeded from the scrambler/trellis state read off CP'/E (ESS V.90 carries both into B1)",
    "ME_V92_MH_T1": "test hook: V.92 9.10 modem-on-hold T1 code",
    "ME_K56FLEX_GATE_MS": "experimental probe gate wait, default 8000 ms, quantized to 12-sample pairs",
    "ME_X2_UPSTREAM_ACQUIRE": "default on: 0 disables server V.34 upstream B1/DATA acquisition for comparison",
    "ME_X2_UPSTREAM_MAX_RATE": "server upstream diagnostic ceiling, default 33600; 2400..33600 in 2400 steps; AT+MS also bounds rates",
    "ME_V8_X2_PHASE_REVERSAL": "0 disables proprietary V.8 phase signature; default on for x2 offers without V.90",
}

READERS = r"getenv|parse_env_int|V34_DIAG_GETENV|env_or|v34_diag_flag|parse_v8_answer_tone_env"
CALL = re.compile(r"\b(?:%s)\(\s*\"([A-Z][A-Z0-9]*_[A-Z0-9_]+)\"\s*(?:,\s*([^)]{0,40}))?" % READERS)
COMMENT = re.compile(r"(?:/\*|//|^\*)\s*(.+?)\s*(?:\*/)?$")


def live_sources():
    out = subprocess.run(["make", "-pn"], capture_output=True, text=True).stdout
    for line in out.splitlines():
        if re.match(r"^SRCS :?= ", line):
            return set(w for w in line.split() if w.endswith(".c"))
    return set()


def tracked(paths):
    """Only files in git: the doc describes the repository, not a working tree."""
    out = subprocess.run(["git", "ls-files"], capture_output=True, text=True).stdout
    known = set(out.split())
    return [p for p in paths if p in known]


def read_all(paths):
    texts = []
    for p in paths:
        try:
            with open(p, errors="replace") as f:
                texts.append(f.read())
        except OSError:
            pass
    return texts


def classify(name):
    if name == "ME_GUI_PORT":
        return "diagnostic"
    if re.search(r"DUMP|_LOG|LOG_|TRACE|DEBUG|_TAP|TAP$|VERBOSE|CAPTURE|STATS|PRINT|_DIAG|DIAG_", name):
        return "diagnostic"
    if re.search(r"AFTER_MS|FORCE|INJECT|DISRUPT|_HOLD|HOLD$|TEST|_PROBE$|SIMULAT|_SIM_", name):
        return "test hook"
    return "switch"


def main():
    live = live_sources() | set(os.path.basename(p) for p in glob.glob("spandsp-master/src/*.c"))
    files = tracked(glob.glob("*.c") + glob.glob("spandsp-master/src/*.c") + glob.glob("tools/*.c")
                    + glob.glob("rig/**/*.c", recursive=True))
    info = {}
    for path in files:
        try:
            with open(path, errors="replace") as f:
                lines = f.read().split("\n")
        except OSError:
            continue
        for i, line in enumerate(lines):
            for m in CALL.finditer(line):
                d = info.setdefault(m.group(1), {"files": set(), "default": None, "ctx": ""})
                d["files"].add(os.path.basename(path))
                if m.group(2) and d["default"] is None:
                    d["default"] = m.group(2).strip()
                if not d["ctx"]:
                    for j in range(i, max(-1, i - 14), -1):
                        c = COMMENT.search(lines[j].strip())
                        if c and len(c.group(1)) > 12 and not c.group(1).startswith("-"):
                            d["ctx"] = c.group(1)[:100].replace("|", "/")
                            break

    tests = read_all(["makefile"] + glob.glob("tests/*.list") + glob.glob("*_test.c"))
    scripts = read_all([p for p in glob.glob("tools/**/*", recursive=True) + glob.glob("rig/**/*", recursive=True)
                        if os.path.isfile(p) and p.endswith((".sh", ".py"))
                        and not p.endswith("env_knobs_inventory.py")])
    docs = read_all([p for p in glob.glob("docs/*.md")
                     if not p.endswith(("project_history.md", "env_knobs.md"))] + ["readme.md"])
    history = read_all(["docs/project_history.md"])
    # A program that sets a variable for code it calls (vpcm_decode sweeping
    # VPCM_V90_PP_PHASE) is a user of it.
    setters = set()
    for text in read_all(files):
        setters.update(re.findall(r'\bsetenv\(\s*"([A-Z][A-Z0-9]*_[A-Z0-9_]+)"', text))

    # \bNAME\b matches exactly when NAME is a whole \w+ run, so one word set
    # per corpus gives the same answer as a regex per name, in a fraction
    # of the time (it keeps --check inside the fast tier).
    words = {}

    def used(name, texts):
        key = id(texts)
        if key not in words:
            words[key] = set(w for t in texts for w in re.findall(r"\w+", t))
        return name in words[key]

    settings = dict(SETTINGS)
    rows = []
    for name, d in sorted(info.items()):
        rows.append({
            "name": name,
            "files": ", ".join(sorted(d["files"])),
            "live": any(f in live for f in d["files"]),
            "cat": "setting" if name in settings else "kept" if name in KEPT else classify(name),
            "default": d["default"] or "",
            "ctx": settings.get(name, KEPT.get(name, d["ctx"])),
            "refs": ("c" if name in setters else "")
                    + "".join(c for c, t in (("t", tests), ("s", scripts), ("d", docs), ("h", history))
                              if used(name, t)),
        })

    live_rows = [r for r in rows if r["live"]]
    off_rows = [r for r in rows if not r["live"]]
    w = sys.stdout.write
    w("# Environment variables\n\n")
    w("Generated by `tools/env_knobs_inventory.py`; regenerate it rather than editing the\n"
      "tables. %d names are read: %d on the live call path (`SRCS` and SpanDSP) and %d only\n"
      "by offline tools and tests.\n\n" % (len(rows), len(live_rows), len(off_rows)))
    w("The supported interface is the AT command set on the PTY (`AT+MS`, `AT+ES`, `AT+DS`, ...).\n"
      "Environment variables are, in decreasing order of legitimacy:\n\n"
      "- **settings**: the short list below;\n"
      "- **diagnostics**: dumps, traces and logs, safe to leave in;\n"
      "- **test hooks**: provoke an event (`*_AFTER_MS`, `*_FORCE*`) for a harness;\n"
      "- **switches**: everything else. Nearly all of these either restore the behaviour\n"
      "  before a measured fix (`=0 disables`) or enable an experiment that was measured\n"
      "  and left off. They are the removal backlog: hard-code the default that the\n"
      "  measurement chose and delete the other branch.\n\n"
      "`refs` says where a name is used outside the code that reads it: `c` code that\n"
      "sets it for a callee, `t` a test\n"
      "or the makefile, `s` a script, `d` a current doc, `h` `docs/project_history.md`\n"
      "(where the measurement behind most switches is recorded). A switch with no `c`,\n"
      "`t`, `s` or `d` is the first thing to remove.\n\n")

    w("## Settings\n\n| name | read in | meaning |\n|---|---|---|\n")
    for name, meaning in SETTINGS:
        r = next((r for r in rows if r["name"] == name), None)
        w("| `%s` | %s | %s |\n" % (name, r["files"] if r else "**not found**", meaning))

    for title, cat in (("Live-path switches", "switch"), ("Kept on purpose", "kept"),
                       ("Live-path diagnostics", "diagnostic"), ("Live-path test hooks", "test hook")):
        sel = [r for r in live_rows if r["cat"] == cat]
        unused = sum(1 for r in sel if not set(r["refs"]) & set("ctsd"))
        w("\n## %s (%d, %d with no test/script/doc reference)\n\n" % (title, len(sel), unused))
        w("| name | read in | default | refs | nearest comment |\n|---|---|---|---|---|\n")
        for r in sel:
            w("| `%s` | %s | %s | %s | %s |\n" % (r["name"], r["files"], r["default"].replace("|", "/"),
                                                  r["refs"] or "-", r["ctx"]))

    removed = []
    if os.path.exists("tools/env_knobs_removed.tsv"):
        with open("tools/env_knobs_removed.tsv") as f:
            removed = [l.rstrip("\n").split("\t") for l in f if l.strip() and not l.startswith("#")]
    w("\n## Removed (%d)\n\n" % len(removed))
    w("Switches that used to exist and are gone; the behaviour is fixed at what was\n"
      "their default.  Older docs and the project history still mention them.\n"
      "Kept in `tools/env_knobs_removed.tsv`.\n\n| name | removed by |\n|---|---|\n")
    for name, commit in removed:
        w("| `%s` | %s |\n" % (name, commit))

    w("\n## Offline tools and tests (%d)\n\n" % len(off_rows))
    w("Options of analysis tools and harnesses, not of the modem. These belong on\n"
      "the tools' command lines; listed here so nothing reads an environment silently.\n\n")
    w("| name | read in | refs |\n|---|---|---|\n")
    for r in off_rows:
        w("| `%s` | %s | %s |\n" % (r["name"], r["files"], r["refs"] or "-"))


if __name__ == "__main__":
    if sys.argv[1:] == ["--check"]:
        real, sys.stdout = sys.stdout, io.StringIO()
        main()
        generated, sys.stdout = sys.stdout.getvalue(), real
        with open("docs/env_knobs.md") as f:
            committed = f.read()
        if generated != committed:
            sys.stderr.write("docs/env_knobs.md is stale or hand-edited: run\n"
                             "  python3 tools/env_knobs_inventory.py > docs/env_knobs.md\n"
                             "and put any description in a comment at the read site.\n")
            sys.exit(1)
        print("env_knobs.md matches the source")
    else:
        main()
