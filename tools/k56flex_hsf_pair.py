#!/usr/bin/env python3
"""Bounded whole-engine K56flex call against cruft's native legacy HSF client.

Direct byte-exact PCMU socket, no SIP/PBX or forced gates. The peer uses its
normal Flex-only V.8bis -> V.8 -> K56 startup. Carrier observations alone
are not success: --payload-bytes/--require-payload checks actual duplex DTE.
"""
import argparse
import random
import errno
import hashlib
import json
import os
import re
from pathlib import Path
import socket
import struct
import subprocess
import sys
import tempfile
import time
import tty

ROOT = Path(__file__).resolve().parents[1]


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def drain(fd, output):
    while True:
        try:
            data = os.read(fd, 4096)
        except OSError as exc:
            if exc.errno in (errno.EAGAIN, errno.EWOULDBLOCK, errno.EIO):
                return
            raise
        if not data:
            return
        output.extend(data)


def _ulaw_decode(b):
    # G.711 mu-law expansion, 14-bit range scaled to 16 bits.
    b = ~b & 0xff
    t = (((b & 0x0f) << 3) + 0x84) << ((b & 0x70) >> 4)
    return (0x84 - t) if b & 0x80 else (t - 0x84)


def _ulaw_encode(x):
    x = int(max(-32635, min(32635, x)))
    sign = 0x80 if x < 0 else 0
    x = (-x if x < 0 else x) + 0x84
    exp = 7
    while exp and not x & (0x4000 >> (7 - exp)):
        exp -= 1
    return ~(sign | (exp << 4) | ((x >> (exp + 3)) & 0x0f)) & 0xff


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--cruft", type=Path, default=ROOT.parent / "cruft")
    ap.add_argument("--seconds", type=int, default=35)
    ap.add_argument("--output", type=Path, required=True)
    ap.add_argument("--engine", type=Path, default=ROOT / "audio_sock_modem")
    ap.add_argument("--max-upstream-rate", type=int, default=9600,
                    help="native client's upstream ceiling (bit/s, multiple of 2400)")
    ap.add_argument("--downstream-rate", type=int, choices=range(32000, 56001, 2000),
                    help="require this exact native RX rate; set native min/max and server ceiling")
    ap.add_argument("--expect-downstream-rate", type=int, choices=range(32000, 60001, 2000),
                    help="check actual native RX statistic without changing its configured bounds")
    ap.add_argument("--dac-taps", type=int, default=129,
                    help="analogue peer reconstruction FIR length (DS0 remains unchanged)")
    ap.add_argument("--rx-noise-dbfs", type=float,
                    help="test-only AWGN RMS dBFS after 16 kHz analogue reconstruction")
    ap.add_argument("--rx-gain-db", type=float, default=0,
                    help="test-only downstream analogue gain, -40..6 dB")
    ap.add_argument("--rx-clock-ppm", type=float, default=0,
                    help="test-only RX sampling-clock error, +/-200 ppm; upstream unchanged")
    ap.add_argument("--rx-delay-samples", type=int, default=0,
                    help="test-only causal delay at 16 kHz; 32 matches +/-10 ppm controls over 40 s")
    ap.add_argument("--rx-seed", type=int, default=1)
    ap.add_argument("--rx-burst", type=float, nargs=3, metavar=("START_S", "DUR_S", "DBFS"),
                    help="test-only extra AWGN window (seconds of channel time since Phase 2 "
                         "pump creation) to force a native retrain mid-call")
    ap.add_argument("--tx-burst", type=float, nargs=3, metavar=("START_S", "DUR_S", "DBFS"),
                    help="test-only AWGN window on the client's upstream into the engine "
                         "(seconds of audio-socket time), so that only OUR receiver fails "
                         "and the server has to start the retrain")
    ap.add_argument("--require-startup", action="store_true",
                    help="fail unless native K56 reaches Phase 3 through real V.8/INFO1")
    ap.add_argument("--require-audio-gates", action="store_true",
                    help="require audio-derived S/S-bar/report gates and native Phase 4 (not CONNECT)")
    ap.add_argument("--payload-bytes", type=int, default=0,
                    help="check this many raw 8N1 host bytes in each direction after carrier")
    ap.add_argument("--require-payload", action="store_true")
    ap.add_argument("--post-retrain-payload-bytes", type=int, default=0,
                    help="after the native client loses DATA and regains it (a retrain, see "
                         "--rx-burst), send a second distinct payload of this size each way "
                         "and require it intact; the first payload is only required to be "
                         "present, since a retrain may add octets around it")
    args = ap.parse_args()
    if (args.downstream_rate is not None and args.expect_downstream_rate is not None
            and args.downstream_rate != args.expect_downstream_rate):
        ap.error("--downstream-rate and --expect-downstream-rate disagree")
    expected_rate = args.expect_downstream_rate or args.downstream_rate
    if not 1 <= args.seconds <= 120:
        ap.error("--seconds must be 1..120")
    if not 9 <= args.dac_taps <= 513 or args.dac_taps % 4 != 1:
        ap.error("--dac-taps must be 4n+1 in 9..513")
    if not 0 <= args.payload_bytes <= 65536 or (args.require_payload and not args.payload_bytes):
        ap.error("--payload-bytes must be 0..65536, and nonzero with --require-payload")
    from analogue_rx_channel import AnalogueRxChannel, ImpairedDAC
    rx_channel = None
    if (args.rx_noise_dbfs is not None or args.rx_gain_db or args.rx_clock_ppm
            or args.rx_delay_samples or args.rx_burst):
        try:
            rx_channel = AnalogueRxChannel(gain_db=args.rx_gain_db, noise_dbfs=args.rx_noise_dbfs,
                clock_ppm=args.rx_clock_ppm, delay_samples=args.rx_delay_samples, seed=args.rx_seed,
                burst=args.rx_burst)
        except ValueError as exc:
            ap.error(str(exc))
        drift = args.seconds*16000*abs(rx_channel.step-1)
        if args.rx_clock_ppm and drift+16 >= args.rx_delay_samples:
            ap.error("RX delay must exceed the maximum clock drift plus 16 interpolation samples")
    cruft = args.cruft.resolve()
    sys.path.insert(0, str(cruft))
    from native.hsf.k56_client import K56Client, PCMUStream
    from native.hsf.pcm import LIBRARY
    from native.hsf.serial_bits import encode_8n1, Decoder8N1

    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=False)
    executable = args.engine.resolve()
    env = dict(os.environ, ME_K56FLEX="probe", ME_MODE="k56", ME_V8="1",
               ME_MEDIA_CLOCK="1", VPCM_G711_TAP_DIR=str(out))
    native_rates = {}
    if args.downstream_rate is not None:
        # The native wrapper qualifies RX limits only through 56000. Do
        # not patch its configuration/state to manufacture a higher rate.
        native_rates = dict(min_downstream_rate=args.downstream_rate,
                            max_downstream_rate=args.downstream_rate)
        env["ME_K56FLEX_RATE"] = str(args.downstream_rate)
    client = K56Client(modulation="flex", max_upstream_rate=args.max_upstream_rate,
                       dac_taps=args.dac_taps, **native_rates)
    if rx_channel is not None:
        client.dac = ImpairedDAC(client.dac, rx_channel)
    phase2_events = []
    symbol_events = []
    probe_clock_events = []
    last_probe_clock = None
    last_phase2_state = None
    last_symbol_state = None
    carrier_seen, carrier_active, carrier_interruptions = False, False, 0

    def observe(peer):
        nonlocal last_phase2_state, last_symbol_state, carrier_seen, carrier_active, carrier_interruptions, last_probe_clock
        if peer.pump is None:
            return
        carrier = peer.pump.env.datapump_carrier == 3 and bool(peer.pump.state()["data"])
        if carrier_active and not carrier:
            carrier_interruptions += 1
        carrier_active = carrier
        carrier_seen |= carrier
        # Read-only original K56 diagnostics. 1203a1df branches to state
        # 0x28/1203b470 (DEMY) on a low-power rejection. Only 1203a3a4
        # changes RX+66c0 to the actual symbol path after INFO1/70 ms.
        pump = peer.pump
        cpu = pump.cpu
        rx = pump.object + 0x2338
        config = cpu._read32(rx + 0x4b0)
        # Original 1203c700 fits phase change across nine probe tones.
        # RX+a94 is its probe-analysis object; 2474/2478 accumulate timing
        # slope/count, copied by 1201f... into the PCM resampler. Read only.
        probe = rx + 0xa94
        probe_clock = (cpu._read32(probe + 0x2a4), cpu._read32(probe + 0x2478))
        if probe_clock != last_probe_clock and 1 <= probe_clock[1] <= 12:
            last_probe_clock = probe_clock
            floating_probe = lambda offset: struct.unpack("<f", cpu._read32(probe + offset).to_bytes(4, "little"))[0]
            probe_clock_events.append({"block": peer.block, "part": probe_clock[0],
                "count": probe_clock[1], "stage": cpu._read32(probe + 0x2a0),
                "frequency_offset": floating_probe(0x2470),
                "timing_sum": floating_probe(0x2474),
                "tone_phase_differences": [floating_probe(0x243c + 4*i) for i in range(9)]})
        # Original K56 symbol state machine (12022710 onward). Read only;
        # these diagnostics never feed a gate, decision, or waveform.
        symbol_state = (cpu._read32(rx + 0x94f4), cpu._read32(rx + 0x97d8))
        if (cpu._read32(rx + 0x66c0) or last_symbol_state is not None) and (
                symbol_state != last_symbol_state or peer.block % 16 == 0
                or cpu._read32(rx + 0x7f2c) > 16000
                or symbol_state[1] == 12
                or (symbol_state[1] == 7 and cpu._read32(rx + 0x7f2c) > 8000)):
            last_symbol_state = symbol_state
            floating_at = lambda address: struct.unpack("<f", cpu._read32(address).to_bytes(4, "little"))[0]
            signed_at = lambda address: struct.unpack("<i", cpu._read32(address).to_bytes(4, "little"))[0]
            dfe = cpu._read32(rx + 0x7370)
            dfe_taps = [signed_at(dfe + 4*i)*floating_at(0x1200621c) for i in range(16)]
            dfe_reference = floating_at(0x12006210) - sum(dfe_taps)*floating_at(0x12006220)
            symbol_events.append({
                "block": peer.block, "handler": hex(symbol_state[0]),
                "state": symbol_state[1], "clock": cpu._read32(rx + 0x8060),
                "counter": cpu._read32(rx + 0x7f2c),
                "receiver": cpu._read32(rx + 0x7f28),
                "loop6_variance": sum((x - dfe_reference)**2 for x in dfe_taps),
                "loop6_threshold": floating_at(0x12006224),
                "dfe_taps": dfe_taps,
                "training_generator": [cpu._read32(rx + 0x97e0 + 4*i) for i in range(10)],
                "training_level_table": [struct.unpack("<h", bytes(cpu._read8(0x12009a54 + 2*i + j) for j in range(2)))[0] for i in range(12)],
                "pad_level_table": [struct.unpack("<h", bytes(cpu._read8(0x12009b34 + 2*i + j) for j in range(2)))[0] for i in range(8)],
                "training_mode": cpu._read32(cpu._read32(rx + 0x94d8) + 0xde8),
                "probe_drift": floating_at(rx + 0x7d74),
                "resampler_rate": signed_at(rx + 0x7164),
                "resampler_correction": signed_at(rx + 0x809c),
                "r_detector": [cpu._read32(rx + 0x9788 + 4*i) for i in range(13)],
                "equalized_sample": struct.unpack("<h", bytes(cpu._read8(rx + 0x8090 + j) for j in range(2)))[0],
                "sliced_sample": struct.unpack("<h", bytes(cpu._read8(rx + 0x7d70 + j) for j in range(2)))[0],
                "pad_statistics": [[cpu._read32(rx + 0x9580 + group + 4*i) for i in range(6)]
                                   for group in (0x154, 0x16c, 0x184, 0x19c, 0x1b4)],
                "pad_decisions": [[signed_at(rx + 0x9580 + 20*i + 4*j) for j in range(5)] for i in range(6)],
                "policy": peer.pump.link_diagnostics(),
            })
        state = (cpu._read32(rx + 0x28), cpu._read32(rx + 0x66c0))
        if state == last_phase2_state:
            return
        last_phase2_state = state
        floating = lambda address: struct.unpack("<f", cpu._read32(address).to_bytes(4, "little"))[0]
        limits = struct.unpack("<hh", cpu._read32(config + 0x14).to_bytes(4, "little"))
        phase2_events.append({"block": peer.block, "rx_state": state[0],
                              "symbol_path": state[1],
                              "handler": hex(cpu._read32(rx + 0x14)),
                              "flex_classifier": hex(cpu._read32(cpu._read32(rx) + 0x84)),
                              "flex_symbol_receiver": cpu._read32(rx + 0x7f28),
                              # 1201efa0 compares these original INFO1 fields:
                              # enable bit 0, server law bit 2/client law bit 3.
                              "server_k56_flags": cpu._read32(cpu._read32(rx + 0x4ac) + 0x30) & 0x3ff,
                              "client_k56_flags": cpu._read32(cpu._read32(rx + 0x4a4) + 0x42) & 0x3ff,
                              # 1203a231 passes RX+a94 as this to 1203d7a0.
                              "measured_power": floating(rx + 0xa94 + 0x24b4),
                              "power_limits": list(limits),
                              "power_threshold": sum(limits)})

    stream = PCMUStream(client, observe)
    upstream, downstream, dte, client_received = bytearray(), bytearray(), bytearray(), bytearray()
    client_serial, serial_decoder = bytearray(), Decoder8N1()
    expected_up = hashlib.shake_256(b"v90modem Flex upstream payload").digest(args.payload_bytes)
    expected_down = hashlib.shake_256(b"v90modem Flex downstream payload").digest(args.payload_bytes)
    packed_up = encode_8n1(expected_up)
    expected_up2 = hashlib.shake_256(b"v90modem Flex upstream payload after retrain").digest(args.post_retrain_payload_bytes)
    expected_down2 = hashlib.shake_256(b"v90modem Flex downstream payload after retrain").digest(args.post_retrain_payload_bytes)
    packed_up2 = encode_8n1(expected_up2)
    sent_up2 = sent_down2 = 0
    data_was_up = data_lost = False
    regained_frame = None
    sent_up = sent_down = 0
    carrier_frame = None
    fd, frames, end_reason = None, 0, "duration limit"
    start_wall = time.monotonic()
    tx_burst = None
    if args.tx_burst:
        tx_burst = (int(args.tx_burst[0]*50), int((args.tx_burst[0]+args.tx_burst[1])*50),
                    32768*10**(args.tx_burst[2]/20), random.Random(args.rx_seed))
    final_state = None
    proc = None
    try:
        # Keep socket paths short enough for macOS sockaddr_un. All paths
        # are unique; there are no fixed scratch-file names across runs.
        with tempfile.TemporaryDirectory(prefix="k56hsf-") as scratch:
            sock_path = Path(scratch) / "audio"
            pty_path = Path(scratch) / "dte"
            with (out / "server.log").open("wb") as log:
                proc = subprocess.Popen(
                    [str(executable), "--listen", str(sock_path),
                     "--pty-link", str(pty_path), "--verbose"],
                    cwd=ROOT, env=env, stdout=log, stderr=subprocess.STDOUT)
                try:
                    deadline = time.monotonic() + 15
                    while not (sock_path.exists() and pty_path.exists()):
                        if proc.poll() is not None:
                            raise RuntimeError("engine exited during startup; see server.log")
                        if time.monotonic() > deadline:
                            raise RuntimeError("engine socket/PTY startup timed out")
                        time.sleep(0.02)
                    fd = os.open(pty_path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
                    tty.setraw(fd)
                    # The native peer's host is raw 8N1 with no V.42, so ask
                    # for none (V.250 +ES=1, V.14 only). Otherwise our V.42
                    # 8.10 detection pattern (ODP, DC1 even/odd parity)
                    # reaches its host ahead of the payload.
                    os.write(fd, b"AT+ES=1\r")
                    time.sleep(0.1)
                    os.write(fd, b"ATD1\r")
                    # Let the DTE thread accept ATD before connecting. The
                    # socket log is checked below: incoming/answer role is
                    # not a valid substitute for the intended digital caller.
                    time.sleep(0.2)
                    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as sock:
                        sock.settimeout(15)
                        sock.connect(str(sock_path))
                        tx = b"\xff" * 160
                        for _ in range(args.seconds * 50):
                            if time.monotonic() - start_wall > 180:
                                raise RuntimeError("wall-clock limit")
                            if tx_burst and tx_burst[0] <= frames < tx_burst[1]:
                                tx = bytes(_ulaw_encode(_ulaw_decode(b) + tx_burst[3].gauss(0, tx_burst[2]))
                                           for b in tx)
                            try:
                                sock.sendall(tx)
                                incoming = bytearray()
                                while len(incoming) < 160:
                                    data = sock.recv(160 - len(incoming))
                                    if not data:
                                        break
                                    incoming.extend(data)
                            except (BrokenPipeError, ConnectionResetError):
                                end_reason = "engine closed audio socket"
                                break
                            if len(incoming) != 160:
                                end_reason = "engine closed audio socket"
                                break
                            upstream.extend(tx)
                            downstream.extend(incoming)
                            tx = stream.exchange(bytes(incoming))
                            if client.pump:
                                # Drain the local host queue, including idle
                                # packed marks. This never controls the peer.
                                received = client.pump.read()
                                client_received.extend(received)
                                client_serial.extend(serial_decoder.feed(received))
                            frames += 1
                            drain(fd, dte)
                            if (args.payload_bytes and client.pump
                                    and client.pump.env.datapump_carrier == 3
                                    and client.pump.state()["data"] and b"CONNECT" in dte):
                                if carrier_frame is None:
                                    carrier_frame = frames
                                # A host-side two-second idle guard. This
                                # schedules DTE data, never training/gates.
                                if frames >= carrier_frame + 100:
                                    if sent_up < len(packed_up):
                                        sent_up += client.pump.write(packed_up[sent_up:])
                                    if sent_down < len(expected_down):
                                        try:
                                            sent_down += os.write(fd, expected_down[sent_down:])
                                        except BlockingIOError:
                                            pass
                            if args.post_retrain_payload_bytes and client.pump:
                                up_now = bool(client.pump.state()["data"]
                                              and client.pump.env.datapump_carrier == 3)
                                if data_was_up and not up_now:
                                    data_lost = True
                                if up_now:
                                    data_was_up = True
                                    if data_lost and regained_frame is None:
                                        regained_frame = frames
                                if regained_frame is not None and frames >= regained_frame + 100:
                                    if sent_up2 < len(packed_up2):
                                        sent_up2 += client.pump.write(packed_up2[sent_up2:])
                                    if sent_down2 < len(expected_down2):
                                        try:
                                            sent_down2 += os.write(fd, expected_down2[sent_down2:])
                                        except BlockingIOError:
                                            pass
                            if client.failure:
                                end_reason = client.failure
                                break
                        # The last drain belongs before the audio socket
                        # closes: closing it is our hangup, and the engine's
                        # NO CARRIER for it is not upstream data. Drained
                        # after, it raced into the graded bytes under load
                        # (8192 exact octets + "\r\nNO CARRIER\r\n").
                        drain(fd, dte)
                finally:
                    if fd is not None:
                        os.close(fd)
                        fd = None
                    proc.terminate()
                    try:
                        proc.wait(timeout=10)
                    except subprocess.TimeoutExpired:
                        proc.kill()
                        proc.wait()
        final_state = client.pump.state() if client.pump else None
        (out / "client-tx.g711").write_bytes(upstream)
        (out / "server-tx.g711").write_bytes(downstream)
        (out / "dte.bin").write_bytes(dte)
        (out / "client-received-packed.bin").write_bytes(client_received)
        (out / "client-received-serial.bin").write_bytes(client_serial)
        (out / "client-events.json").write_text(json.dumps(client.events, indent=2) + "\n")
        (out / "client-phase2.json").write_text(json.dumps(phase2_events, indent=2) + "\n")
        (out / "client-symbols.json").write_text(json.dumps(symbol_events, indent=2) + "\n")
        (out / "client-probe-clock.json").write_text(json.dumps(probe_clock_events, indent=2) + "\n")
        server_log = (out / "server.log").read_text(errors="replace")
        if "outgoing (completes ATD)" not in server_log:
            raise RuntimeError("wrong engine role; see server.log")
        notices = [notice for event in client.events
                   for notice in event.get("notifications", [])]
        phase3_seen = any(e["symbol_path"] == 1 and e["rx_state"] != 0x28
                          for e in phase2_events)
        flex_phase3_seen = any(e["symbol_path"] == 1 and e["rx_state"] != 0x28
                               and e["flex_symbol_receiver"] == 1
                               for e in phase2_events)
        phase2_handoff = (client.flex_agreed and client.v8_modulations == 1
                          and client.selected_modulation == "k56" and flex_phase3_seen
                          and "K56flex Phase 2 complete; starting PCM probes" in server_log)
        native_phase4 = any(13 <= e["state"] <= 20 and e["receiver"] == 1
                            for e in symbol_events)
        sbar_from_audio = "K56flex upstream S/S-bar from audio" in server_log
        report_from_audio = "K56flex upstream report from audio" in server_log
        end_from_audio = "K56flex upstream 899F from audio" in server_log
        connect = re.search(rb"\r\nCONNECT[^\r\n]*\r\n", dte)
        server_serial = bytes(dte[connect.end():]) if connect else b""
        negotiated_rates = client.pump.negotiated_rates() if client.pump else None
        rate_ok = (expected_rate is None or bool(negotiated_rates
                   and negotiated_rates["downstream"] == expected_rate))
        payload_ok = bool(rate_ok and args.payload_bytes and connect and final_state and final_state["data"]
                          and client.pump.env.datapump_carrier == 3
                          and carrier_seen and carrier_interruptions == 0
                          and sent_up == len(packed_up) and sent_down == len(expected_down)
                          and server_serial == expected_up and client_serial == expected_down
                          and serial_decoder.framing_errors == 0)
        (out / "server-received-serial.bin").write_bytes(server_serial)
        report = {
            "transport": "lockstep 8 kHz PCMU, whole audio_sock_modem engine",
            "peer": "cruft native legacy HSF, Flex-only (no V.90/V.34 fallback)",
            "dac_taps": args.dac_taps,
            "analogue_rx_channel": rx_channel.statistics() if rx_channel else None,
            "analogue_rx_scope": "K56 pump only (Phase 2 onwards); V.8bis/V.8 unchanged",
            "audio_seconds": frames / 50, "end_reason": end_reason,
            "wall_seconds": time.monotonic() - start_wall,
            "flex_agreed": client.flex_agreed,
            "v8_started": client.v8 is not None,
            "v8_modulations": client.v8_modulations,
            "selected_modulation": client.selected_modulation,
            "phase2_handoff": phase2_handoff,
            "client_phase3_seen": phase3_seen,
            "client_flex_phase3_seen": flex_phase3_seen,
            "client_phase2_rejected": any(e["rx_state"] == 0x28 for e in phase2_events),
            "client_phase4_seen": native_phase4,
            "server_sbar_from_audio": sbar_from_audio,
            "server_report_from_audio": report_from_audio,
            "server_jtag_from_audio": end_from_audio,
            "final_client_state": final_state, "failure": client.failure,
            "client_carrier": client.pump.env.datapump_carrier if client.pump else 0,
            "client_rates": negotiated_rates,
            "requested_downstream_rate": args.downstream_rate,
            "expected_downstream_rate": expected_rate,
            "downstream_rate_exact": rate_ok if expected_rate is not None else None,
            "server_downstream_ceiling": env.get("ME_K56FLEX_RATE", "56000"),
            "client_carrier_interruptions": carrier_interruptions,
            "client_received_packed_bytes": len(client_received),
            "post_retrain_payload_bytes": args.post_retrain_payload_bytes,
            "post_retrain_data_lost": data_lost,
            "post_retrain_regained_at_s": None if regained_frame is None else regained_frame / 50,
            "post_retrain_sent_up": sent_up2, "post_retrain_sent_down": sent_down2,
            "post_retrain_upstream_exact": bool(args.post_retrain_payload_bytes
                                                and expected_up2 in server_serial),
            "post_retrain_downstream_exact": bool(args.post_retrain_payload_bytes
                                                  and expected_down2 in client_serial),
            "payload_bytes_requested": args.payload_bytes,
            "upstream_serial_bytes": len(server_serial),
            "downstream_serial_bytes": len(client_serial),
            "client_framing_errors": serial_decoder.framing_errors,
            "upstream_payload_exact": bool(args.payload_bytes and server_serial == expected_up),
            "downstream_payload_exact": bool(args.payload_bytes and client_serial == expected_down),
            "downstream_payload_offset": (bytes(client_serial).find(expected_down)
                                          if args.payload_bytes else None),
            "downstream_extra_octets": (len(client_serial)-len(expected_down)
                                         if args.payload_bytes and expected_down in client_serial else None),
            "client_tx_training_completed": any(n[0] == 1000 for n in notices),
            "client_rx_training_completed": any(n[0] == 1001 for n in notices),
            "server_dte_connect": b"CONNECT" in dte,
            "verified_connection": payload_ok,
            "limits": ("Checked raw duplex payload over local PCMU; no hardware qualification."
                       if payload_ok else "No checked duplex payload qualification."),
            "inputs": {str(executable): digest(executable), str(LIBRARY): digest(LIBRARY),
                       str(Path(__file__).resolve()): digest(Path(__file__))},
        }
        (out / "report.json").write_text(json.dumps(report, indent=2) + "\n")
        print(json.dumps(report, indent=2))
        if expected_rate is not None and not rate_ok:
            raise SystemExit("K56flex actual native downstream rate requirement failed")
        if args.require_startup and not phase2_handoff:
            raise SystemExit("K56flex V.8/Phase-2 startup requirement failed")
        if args.require_audio_gates and not (phase2_handoff and native_phase4
                                             and sbar_from_audio and report_from_audio):
            raise SystemExit("K56flex audio-gate/Phase-4 requirement failed")
        if args.require_payload and not payload_ok:
            raise SystemExit("K56flex checked duplex payload requirement failed")
    finally:
        client.close()
        if proc is not None and proc.poll() is None:
            proc.kill()
            proc.wait()


if __name__ == "__main__":
    main()
