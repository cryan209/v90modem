#!/usr/bin/env python3
"""Local live modem console. Python standard library only; --gui invokes this."""
import base64
import collections
import http.server
import json
import os
from pathlib import Path
import secrets
import plistlib
import shutil
import signal
import socket
import subprocess
import sys
import tempfile
import termios
import threading
import time
import tty
import webbrowser
import datetime
import ipaddress


LOOPBACK_PROFILES = {
    'v21': ('V.21 · 300', 'V21,0,300,300'),
    'b103': ('Bell 103 · 300', 'B103,0,300,300'),
    'v91': ('V.91 · symmetric PCM', 'V91,0'),
    'v92': ('V.92 · PCM upstream', 'V92,0'),
    'v90': ('V.90 · analogue ↔ digital', 'V90,0'),
    'v22-1200': ('V.22 · 1200', 'V22B,0,1200,1200'),
    'b212': ('Bell 212A · 1200', 'B212,0,1200,1200'),
    'v23': ('V.23 · 1200/75', 'V23C,0'),
    'v22': ('V.22bis · 2400', 'V22B,0,2400,2400'),
    'v32': ('V.32 · 9600', 'V32,0,9600,9600'),
    'v32bis': ('V.32bis · 14400', 'V32B,0,14400,14400'),
    'v34-9600': ('V.34 · 9600', 'V34,0,9600,9600'),
    'v34-21600': ('V.34 · 21600', 'V34,0,21600,21600'),
}

def local_sip_ports():
    # Reserve both sockets together so the allocator cannot return one twice.
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as a, socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as b:
        a.bind(('127.0.0.1', 0)); b.bind(('127.0.0.1', 0))
        return a.getsockname()[1], b.getsockname()[1]

def parse_ipv4_interfaces(text):
    """(name, address, point_to_point) per IPv4 address in `ifconfig -a`
    output: macOS/BSD, Linux net-tools new ("flags=...<...>") and old
    ("Link encap", "inet addr:", "UP POINTOPOINT RUNNING") formats."""
    import re
    found = []
    for block in re.split(r'\n(?=\S)', text):
        name = re.match(r'([^\s:]+)', block)
        if not name: continue
        p2p = 'POINTOPOINT' in block or 'Point-to-Point' in block
        loop = 'LOOPBACK' in block or 'Local Loopback' in block
        for address in re.findall(r'\binet (?:addr:)?(\d+\.\d+\.\d+\.\d+)', block):
            found.append((name.group(1), address, p2p or loop))
    return found

def lan_ipv4_address(interfaces=None, route_address=None):
    """The address a LAN ATA should send SIP and RTP to.  The default route
    is wrong when a VPN owns it: on a WireGuard Mac it is utun4, so the ATA
    would be told to send media through the tunnel (85-105 ms stalls, burst
    loss; docs/v91_conformance_audit.md).  Tunnels are point-to-point, so
    take the default route's address only on a broadcast interface, else
    the first private broadcast-interface address."""
    if route_address is None:
        try:
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as route:
                route.connect(('192.0.2.1', 9)); route_address = route.getsockname()[0]
        except OSError: route_address = ''
    if interfaces is None:
        try:
            interfaces = parse_ipv4_interfaces(subprocess.run(['ifconfig', '-a'],
                capture_output=True, text=True, timeout=5).stdout)
        except (OSError, subprocess.SubprocessError): interfaces = []
    lan = [a for _, a, p2p in interfaces if not p2p
           and not ipaddress.IPv4Address(a).is_loopback and not ipaddress.IPv4Address(a).is_link_local]
    if route_address in lan: return route_address
    for address in lan:
        if ipaddress.IPv4Address(address).is_private: return address
    if lan: return lan[0]
    return route_address or '127.0.0.1'

def main():
    args = sys.argv[1:]
    web = bool(args and args[0] == "--web")
    if web:
        args.pop(0)
    if not args:
        raise SystemExit('Usage: tools/modem_gui.py ./sip_v90_modem [modem options]')
    ata = '--ata-server' in args
    if ata and any(flag in args for flag in ('--apple','--loopback','--sip-server','--username','--password','--profile')):
        raise SystemExit('ATA test server owns its local SIP account; omit Apple, loopback and upstream account options')
    apple = '--apple' in args
    if apple:
        args.remove('--apple')
        if sys.platform != 'darwin': raise SystemExit('Apple USB modem support requires macOS')
        conflicts = ('--loopback','--sip-server','--username','--password','--mode','--dial','--answer','--hook','--rx-replay')
        if any(flag in args for flag in conflicts):
            raise SystemExit('Apple GUI starts idle; dial with ATD or wait for a ring with ATA. Use ME_MODE for the power-on offer.')
        args += ['--gui-control']
    loopback = '--loopback' in args
    if loopback:
        args.remove('--loopback')
        conflicts = ('--sip-server', '--username', '--password', '--local-port', '--bind-addr', '--rtp-port', '--auto-answer', '--profile')
        if any(flag in args for flag in conflicts):
            raise SystemExit('Loopback owns SIP/network settings; omit server, credentials, ports, profile and auto-answer options')
    if '--pty-link' in args:
        raise SystemExit('--gui requires split consoles; use --control-link and --data-link instead of --pty-link')
    stop = threading.Event()
    lock = threading.Lock()
    telemetry = {}
    peer_telemetry = {}
    test = {"busy": False, "status": "Ready · local peer echoes serial bytes", "echoed": 0}
    condition = threading.Condition(lock)
    test_lock = threading.Lock()
    streams = {name: collections.deque(maxlen=256) for name in ('at', 'data', 'log')}
    if loopback: streams['peer_at'] = collections.deque(maxlen=256)
    seq = {name: 0 for name in streams}
    ports = {}
    token = secrets.token_urlsafe(24)

    def record(name, data):
        with lock:
            for offset in range(0, len(data), 4096):
                seq[name] += 1
                streams[name].append([seq[name], base64.b64encode(data[offset:offset+4096]).decode()])
            condition.notify_all()

    udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    udp.bind(('127.0.0.1', 0))
    udp.settimeout(.2)
    env = dict(os.environ, ME_GUI_PORT=str(udp.getsockname()[1]))
    temp = tempfile.TemporaryDirectory(prefix='modem-gui-')
    apple_home = Path(env.get('APPLE_GUI_HOME', str(Path(__file__).resolve().parents[1]/'artifacts/gui-apple')))
    apple_options = {'auto_answer':0, 'capture':False, 'capture_path':'', 'devices':{'usb':[], 'audio':[]}, 'replay':False}
    if apple:
        apple_home.mkdir(parents=True,exist_ok=True)
        config_path = apple_home/'hardware.json'
        if config_path.exists():
            config = json.loads(config_path.read_text())
            apple_options['auto_answer'] = config.get('auto_answer',0)
            for key in ('APPLE_MODEM_ADDR','APPLE_MODEM_AUDIO_UID'):
                if key not in env and config.get(key): env[key] = config[key]
        env['APPLE_GUI_PROFILE'] = str(apple_home/'profile.at')
        env.setdefault('APPLE_MODEM_LINE_EVENTS',str(apple_home/'line-events.jsonl'))

    def discover_apple():
        result = subprocess.run([args[0],'--devices'],env=env,capture_output=True,timeout=5,check=True)
        devices = json.loads(result.stdout)
        with lock: apple_options['devices'] = devices
        return devices

    def apple_captures():
        directory = apple_home/'captures'
        if not directory.exists(): return []
        items = []
        for path in sorted(directory.glob('*/session.json'),reverse=True)[:100]:
            try:
                meta = json.loads(path.read_text())
                if (path.parent/'rx.s16').exists(): items.append({'id':path.parent.name,'label':meta.get('created',path.parent.name), 'rate':meta.get('rate',9600)})
            except (ValueError,OSError): pass
        return items

    def apple_process(replay=None):
        call_env = dict(env)
        call_args = list(args)
        if replay:
            call_args += ['--gui-replay',str(replay[0])]
            if '--rate' in call_args: call_args[call_args.index('--rate')+1] = str(replay[1])
            else: call_args += ['--rate',str(replay[1])]
        elif apple_options['capture']:
            directory = apple_home/'captures'; directory.mkdir(parents=True,exist_ok=True)
            stamp = datetime.datetime.now(datetime.timezone.utc).strftime('%Y%m%dT%H%M%SZ-')
            capture = Path(tempfile.mkdtemp(prefix=stamp,dir=directory))
            rate = float(args[args.index('--rate')+1]) if '--rate' in args else 9600
            metadata = {'created':datetime.datetime.now(datetime.timezone.utc).isoformat(), 'rate':rate,
                'usb_address':env.get('APPLE_MODEM_ADDR','Automatic'),'audio_uid':env.get('APPLE_MODEM_AUDIO_UID','Automatic')}
            (capture/'session.json').write_text(json.dumps(metadata,indent=2)+'\n')
            call_env.update(APPLE_MODEM_RX_TAP=str(capture/'rx.s16'),APPLE_MODEM_TX_TAP=str(capture/'tx.s16'),APPLE_MODEM_LINE_EVENTS=str(capture/'line-events.jsonl'))
            with lock: apple_options['capture_path'] = str(capture)
        with lock: apple_options['replay'] = replay is not None
        process = subprocess.Popen(call_args,env=call_env,stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.STDOUT)
        if not replay and apple_options['auto_answer'] > 0:
            process.stdin.write(b'watch1\n'); process.stdin.flush()
        return process

    if apple:
        try: discover_apple()
        except (OSError,ValueError,subprocess.SubprocessError) as error:
            record('log',f'Apple discovery: {error}\n'.encode())

    ata_settings = None
    if ata:
        def option(flag, default): return args[args.index(flag)+1] if flag in args else default
        def replace_option(call_args, flag, value):
            if flag in call_args: call_args[call_args.index(flag)+1] = str(value)
            else: call_args += [flag,str(value)]
        address = option('--bind-addr','')
        if not address: address = lan_ipv4_address()
        ata_settings = {'address':address,'sip_port':int(option('--local-port',5060)),
            'rtp_port':int(option('--rtp-port',4000)), 'rings':int(option('--auto-answer',1)),
            'username':env.get('ATA_TEST_USER','modem'),'authenticated':bool(env.get('ATA_TEST_PASSWORD')),
            'running':True}
        for flag,key in [('--bind-addr','address'),('--local-port','sip_port'),('--rtp-port','rtp_port'),('--auto-answer','rings')]:
            replace_option(args,flag,ata_settings[key])

    peer = None; peer_udp = None
    if loopback:
        env.setdefault('ME_DATA_FRAMING', 'v14')
        mode = args[args.index('--mode')+1] if '--mode' in args else 'v22'
        if mode not in ('v21', 'b103', 'b212', 'v23c', 'v90', 'v91', 'v92', 'v22', 'v22-1200', 'v32', 'v32bis', 'v34'):
            raise SystemExit('GUI loopback supports v21, b103, b212, v23c, v22, v22-1200, v32, v32bis, v34, v90, v91 and v92')
        if '--mode' not in args: args += ['--mode', mode]
        caller_port, peer_port = local_sip_ports()
        args += ['--bind-addr', '127.0.0.1', '--local-port', str(caller_port), '--sip-server', f'127.0.0.1:{peer_port}', '--auto-answer', '0']
        ports['peer_at'] = str(Path(temp.name)/'peer-at')
        ports['peer_data'] = str(Path(temp.name)/'peer-data')
        peer_udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        peer_udp.bind(('127.0.0.1', 0)); peer_udp.settimeout(.2)
        peer_env = dict(env, ME_GUI_PORT=str(peer_udp.getsockname()[1]))
        peer_args = [args[0], '--mode', mode, '--bind-addr', '127.0.0.1', '--local-port', str(peer_port), '--auto-answer', '1', '--control-link', ports['peer_at'], '--data-link', ports['peer_data']]
        test['profiles'] = [[key, label] for key,(label,_) in LOOPBACK_PROFILES.items()]

    for name, flag in [('at', '--control-link'), ('data', '--data-link')]:
        if flag in args:
            ports[name] = args[args.index(flag)+1]
        else:
            ports[name] = str(Path(temp.name)/name)
            args += [flag, ports[name]]
    native = None
    native_binary = Path(__file__).resolve().parents[1]/'modem_gui_native'
    native_source = Path(__file__).with_name('modem_gui_native.swift')
    if not web and sys.platform == 'darwin' and (not native_binary.exists() or native_binary.stat().st_mtime < native_source.stat().st_mtime):
        with tempfile.TemporaryDirectory(prefix='modem-gui-build-') as cache:
            subprocess.run(['swiftc', '-module-cache-path', cache, '-O',
                str(Path(__file__).with_name('modem_gui_native.swift')), '-o', str(native_binary)], check=True)
    if loopback: peer = subprocess.Popen(peer_args, env=peer_env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    try:
        child = apple_process() if apple else subprocess.Popen(args, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    except Exception:
        if peer is not None: peer.terminate(); peer.wait(timeout=5)
        raise
    fds = {}
    generation = 0
    port_stop = threading.Event()
    port_threads = []
    lifecycle = threading.RLock()

    def reader(sock=udp, destination=telemetry):
        while not stop.is_set():
            try:
                payload, _ = sock.recvfrom(65535)
                value = json.loads(payload)
                with lock:
                    if value.pop('kind',None) == 'apple_device':
                        destination.update(value)
                    else:
                        raw = destination.get('hardware_audio')
                        cid = destination.get('caller_id')
                        line = destination.get('line_diagnostics')
                        events = destination.get('line_events')
                        loop = destination.get('loopback_test')
                        destination.clear()
                        if raw is not None: destination['hardware_audio'] = raw
                        if cid is not None: destination['caller_id'] = cid
                        if line is not None: destination['line_diagnostics'] = line
                        if events is not None: destination['line_events'] = events
                        if loop is not None: destination['loopback_test'] = loop
                        value["epoch"] = value.get("epoch", 0)+generation*1000000
                        destination.update(value, received=time.monotonic())
            except socket.timeout:
                pass
            except (ValueError, OSError):
                if stop.is_set():
                    break

    def log_reader(process=child, prefix=b''):
        while data := process.stdout.readline(4096):
            record('log', prefix+data)

    def port_reader(name, process, halt):
        while not stop.is_set() and not halt.is_set() and process.poll() is None:
            try:
                fd = os.open(ports[name], os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
                tty.setraw(fd, termios.TCSANOW)
                fds[name] = fd
                break
            except OSError:
                time.sleep(.1)
        else:
            return
        while not stop.is_set() and not halt.is_set():
            try:
                data = os.read(fd, 4096)
                if data:
                    if name == 'peer_data':
                        # Echo at most one 4 KiB block, with no growing queue.
                        pending = memoryview(data)
                        while pending and not stop.is_set() and not halt.is_set():
                            try:
                                n = os.write(fd, pending); pending = pending[n:]
                                with lock: test['echoed'] += n
                            except BlockingIOError:
                                stop.wait(.02)
                    else:
                        record(name, data)
                else:
                    time.sleep(.02)
            except BlockingIOError:
                time.sleep(.02)
            except OSError:
                break

    def at_transaction(name, command):
        with condition:
            start = seq[name]
            if name not in fds: raise ValueError('Local modem interfaces are still starting')
            payload = (command+'\r').encode()
            if os.write(fds[name], payload) != len(payload): raise ValueError('Partial AT command write')
        if name == 'at': record(name, b'\n> '+payload+b'\n')
        deadline = time.monotonic()+5
        with condition:
            while not stop.is_set():
                response = b''.join(base64.b64decode(chunk) for ident,chunk in streams[name] if ident > start)
                if b'ERROR' in response: raise ValueError(f'{name}: {command} rejected')
                if b'OK' in response: return
                remaining = deadline-time.monotonic()
                if remaining <= 0: raise ValueError(f'{name}: AT response timed out')
                condition.wait(min(.2,remaining))
        raise ValueError('Loopback stopped')

    def launch_ports():
        nonlocal port_stop, port_threads
        port_stop = threading.Event(); port_threads = []
        names = [('at',child),('data',child)]
        if peer is not None: names += [('peer_at',peer),('peer_data',peer)]
        for name,process in names:
            thread = threading.Thread(target=port_reader,args=(name,process,port_stop),daemon=True)
            thread.start(); port_threads.append(thread)

    def terminate_pair():
        for process in (child,peer):
            if process is not None and process.poll() is None: process.terminate()
        for process in (child,peer):
            if process is not None:
                try: process.wait(timeout=5)
                except subprocess.TimeoutExpired: process.kill(); process.wait()

    def start_test(profile):
        nonlocal child, peer, generation
        try:
            # Test isolation: a profile starts with fresh DSP/SIP instances.
            # This does not reset or alter the production receiver algorithms.
            with lifecycle:
                port_stop.set()
                for thread in port_threads: thread.join(timeout=1)
                terminate_pair()
                for fd in list(fds.values()): os.close(fd)
                fds.clear()
                if stop.is_set(): raise ValueError('Loopback stopped')
                with lock:
                    generation += 1; telemetry.clear(); peer_telemetry.clear()
                    test['status'] = 'Starting fresh local pair · '+LOOPBACK_PROFILES[profile][0]
                # V.90 §5: unlike QAM pairs, PCM needs complementary roles.
                caller_env = dict(env, ME_V90_ROLE='analogue' if profile in ('v90','v92') else 'digital')
                answer_env = dict(peer_env, ME_V90_ROLE='digital')
                caller_args, answer_args = list(args), list(peer_args)
                if profile in ('v90','v92'):
                    caller_args[caller_args.index('--mode')+1] = profile
                    answer_args[answer_args.index('--mode')+1] = profile
                    answer_env['ME_V90_JA_HEURISTIC_FALLBACK_MS'] = '0'
                if profile == 'v91':
                    caller_args[caller_args.index('--mode')+1] = 'v91'
                    answer_args[answer_args.index('--mode')+1] = 'v91'
                child = subprocess.Popen(caller_args,env=caller_env,stdout=subprocess.PIPE,stderr=subprocess.STDOUT)
                peer = subprocess.Popen(answer_args,env=answer_env,stdout=subprocess.PIPE,stderr=subprocess.STDOUT)
                for process,prefix in [(child,b''),(peer,b'[peer] ')]:
                    threading.Thread(target=log_reader,args=(process,prefix),daemon=True).start()
                launch_ports()
                deadline = time.monotonic()+5
                while not stop.is_set() and not all(name in fds for name in ('at','data','peer_at','peer_data')):
                    if time.monotonic()>deadline: raise ValueError('Local modem interfaces did not start')
                    stop.wait(.05)
                at_transaction('peer_at', 'AT+MS='+LOOPBACK_PROFILES[profile][1])
                at_transaction('at', 'AT+MS='+LOOPBACK_PROFILES[profile][1])
                if profile == 'v92':
                    # +PIG is factory 1 here (docs/v250_command_conformance_audit.md).
                    at_transaction('peer_at', 'AT+PIG=0')
                    at_transaction('at', 'AT+PIG=0')
                payload = b'ATD6004\r'
                if os.write(fds['at'], payload) != len(payload): raise ValueError('Partial dial command')
                record('at', b'\n> '+payload+b'\n')
                with lock: test['status'] = 'Dialling local echo peer · '+LOOPBACK_PROFILES[profile][0]
        except (ValueError,OSError) as error:
            with lock: test['status'] = str(error)
        finally:
            with lock: test['busy'] = False
            test_lock.release()

    class Handler(http.server.BaseHTTPRequestHandler):
        def log_message(self, *_):
            pass

        def respond(self, code, data, kind='application/json'):
            self.send_response(code)
            self.send_header('Content-Type', kind)
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            if self.path == '/'+token+'/':
                self.respond(200, Path(__file__).with_name('modem_gui.html').read_bytes(), 'text/html; charset=utf-8')
            elif self.path == '/'+token+'/state':
                with lock:
                    value = dict(telemetry)
                    value['age'] = time.monotonic()-value.pop('received', time.monotonic())
                    value['streams'] = {k: list(v) for k, v in streams.items()}
                    value['ports'] = ports
                    value['interfaces_ready'] = all(name in fds for name in ('at','data'))
                    if ata: value['ata_server'] = dict(ata_settings, realm='modem-test')
                    value['backend'] = 'Apple USB modem' if apple else 'SIP/G.711'
                    if apple: value['hardware'] = dict(apple_options, usb_address=env.get('APPLE_MODEM_ADDR','Automatic'), audio_uid=env.get('APPLE_MODEM_AUDIO_UID','Automatic'), profile_path=env['APPLE_GUI_PROFILE'], captures=apple_captures())
                    value['exit'] = None if test['busy'] or (ata and not ata_settings['running']) else child.poll()
                    pair_ready = bool(value.get('data_ready') and peer_telemetry.get('data_ready'))
                    if not pair_ready: test['connected_since'] = None
                    elif test.get('connected_since') is None: test['connected_since'] = time.monotonic()
                    settled = pair_ready and (test.get('profile') not in ('v90','v92') or time.monotonic()-test['connected_since'] >= 1)
                    value['loopback'] = dict(test, pattern_ready=settled, ready=all(name in fds for name in ('at','data','peer_at','peer_data')), peer_exit=peer.poll(), peer_state=peer_telemetry.get('state', 0)) if peer is not None else None
                self.respond(200, json.dumps(value).encode())
            else:
                self.respond(404, b'{}')

        def do_POST(self):
            # Capability URL + same-origin check: arbitrary websites cannot operate PTYs.
            origin = self.headers.get('Origin')
            expected = f'http://127.0.0.1:{self.server.server_port}'
            if self.path not in ('/'+token+'/send', '/'+token+'/loopback', '/'+token+'/apple', '/'+token+'/ata') or origin != expected:
                return self.respond(403, b'{}')
            try:
                length = int(self.headers.get('Content-Length', '0'))
                if not 0 < length <= 16384:
                    raise ValueError('Invalid message size')
                req = json.loads(self.rfile.read(length))
                if not isinstance(req,dict): raise ValueError('Expected a JSON object')
                if self.path.endswith('/ata'):
                    ata_action(req)
                    return self.respond(200,b'{}')
                if self.path.endswith('/apple'):
                    apple_action(req)
                    return self.respond(200,b'{}')
                if self.path.endswith('/loopback'):
                    profile = req.get('profile')
                    if not loopback or profile not in LOOPBACK_PROFILES: raise ValueError('Unknown loopback profile')
                    if not test_lock.acquire(blocking=False): raise ValueError('Loopback setup is already running')
                    with lock:
                        if telemetry.get('state', 0) != 0 or peer_telemetry.get('state', 0) != 0 or peer.poll() is not None:
                            test_lock.release(); raise ValueError('Hang up first; local peer must be running')
                        test.update(busy=True, status='Configuring both local modems', echoed=0, profile=profile, connected_since=None)
                    threading.Thread(target=start_test,args=(profile,),daemon=True).start()
                    return self.respond(200, b'{}')
                name = req['port']
                if name not in ('at','data'): raise ValueError('Use the caller AT or serial interface')
                if test.get('busy'): raise ValueError('Wait for loopback setup to finish')
                data = base64.b64decode(req['data'], validate=True)
                if apple and name == 'at' and data.strip().upper().startswith((b'ATD',b'ATA')):
                    data = b'AT&W0\r'+data
                with lifecycle:
                    if name not in fds:
                        raise ValueError('Port not ready')
                    written = os.write(fds[name], data)
                    if written != len(data):
                        raise ValueError(f'Only {written} of {len(data)} bytes sent')
                record(name, b'\n> '+data+b'\n')
                self.respond(200, b'{}')
            except (KeyError, ValueError, OSError) as e:
                self.respond(400, json.dumps({'error': str(e)}).encode())

    server = http.server.ThreadingHTTPServer(('127.0.0.1', 0), Handler)
    for target in [reader, log_reader]:
        threading.Thread(target=target, daemon=True).start()
    if loopback:
        for target in [lambda: reader(peer_udp,peer_telemetry), lambda: log_reader(peer,b'[peer] ')]:
            threading.Thread(target=target,daemon=True).start()
    launch_ports()
    url = f'http://127.0.0.1:{server.server_port}/{token}/'
    print(f'Modem GUI: {url}', flush=True)
    if not web and sys.platform == 'darwin':
        bundle = native_binary.with_name('Modem GUI.app')
        macos = bundle/'Contents'/'MacOS'
        macos.mkdir(parents=True, exist_ok=True)
        executable = macos/native_binary.name
        if not executable.exists() or executable.stat().st_mtime < native_binary.stat().st_mtime:
            shutil.copy2(native_binary, executable)
        with (bundle/'Contents'/'Info.plist').open('wb') as info:
            plistlib.dump({'CFBundleExecutable': native_binary.name,
                'CFBundleIdentifier': 'nz.cryan.v90modem.gui', 'CFBundleName': 'Modem GUI',
                'CFBundlePackageType': 'APPL', 'NSPrincipalClass': 'NSApplication',
                'NSHighResolutionCapable': True}, info)
        native = subprocess.Popen([str(executable), url])
    else:
        webbrowser.open(url)
    threading.Thread(target=server.serve_forever, daemon=True).start()

    def ata_action(req):
        nonlocal child, generation
        if not ata: raise ValueError('Launch with --ata-server first')
        action = req.get('action')
        if action not in ('start','stop'): raise ValueError('Choose start or stop')
        with lifecycle:
            if action == 'start':
                with lock:
                    if telemetry.get('state',0) != 0 and child.poll() is None: raise ValueError('Hang up before changing listener settings')
                address = str(ipaddress.IPv4Address(req.get('address','')))
                if address == '0.0.0.0': raise ValueError('Choose the actual LAN address for SIP and RTP advertisement')
                def number(key,low,high):
                    value = req.get(key)
                    if type(value) is not int or not low <= value <= high: raise ValueError('Invalid '+key)
                    return value
                sip_port = number('sip_port',1024,65535); rtp_port = number('rtp_port',1024,65534)
                rings = number('rings',0,9)
                if rtp_port % 2 or sip_port in (rtp_port,rtp_port+1): raise ValueError('Use an even RTP port and separate SIP port')
                username = req.get('username','modem'); password = req.get('password','')
                if not isinstance(username,str) or not username or len(username)>64 or not all(c.isascii() and (c.isalnum() or c in '_.-') for c in username): raise ValueError('Use a short SIP username with letters, digits, dot, dash or underscore')
                if not isinstance(password,str) or len(password)>256 or '\x00' in password: raise ValueError('Invalid password')
            if child.poll() is None:
                child.terminate()
                try: child.wait(timeout=5)
                except subprocess.TimeoutExpired: raise ValueError('SIP backend did not stop')
            port_stop.set()
            for thread in port_threads: thread.join(timeout=1)
            for fd in list(fds.values()): os.close(fd)
            fds.clear()
            with lock:
                generation += 1; telemetry.clear(); ata_settings['running'] = False
            if action == 'stop': return
            for path in ports.values():
                if os.path.islink(path): os.unlink(path)
            call_args = list(args)
            for flag,value in [('--bind-addr',address),('--local-port',sip_port),('--rtp-port',rtp_port),('--auto-answer',rings)]: replace_option(call_args,flag,value)
            call_env = dict(env,ATA_TEST_USER=username,ATA_TEST_PASSWORD=password)
            child = subprocess.Popen(call_args,env=call_env,stdout=subprocess.PIPE,stderr=subprocess.STDOUT)
            with lock: ata_settings.update(address=address,sip_port=sip_port,rtp_port=rtp_port,rings=rings,username=username,authenticated=bool(password),running=True)
            threading.Thread(target=log_reader,args=(child,),daemon=True).start()
            launch_ports()

    def restart_apple(replay=None):
        nonlocal child, generation
        with lifecycle:
            port_stop.set()
            for thread in port_threads: thread.join(timeout=1)
            for fd in list(fds.values()): os.close(fd)
            fds.clear()
            if stop.is_set(): return
            # A fresh process owns every call: no CoreAudio or DSP state leaks.
            for path in ports.values():
                try:
                    if os.path.islink(path): os.unlink(path)
                except FileNotFoundError: pass
            with lock:
                generation += 1; telemetry.clear()
            child = apple_process(replay)
            threading.Thread(target=log_reader,args=(child,),daemon=True).start()
            launch_ports()

    def apple_action(req):
        with lifecycle:
            return apple_action_locked(req)

    def apple_action_locked(req):
        if not apple: raise ValueError('Apple backend is not selected')
        action = req.get('action')
        if action == 'refresh':
            try: discover_apple()
            except (OSError,ValueError,subprocess.SubprocessError) as error: raise ValueError(str(error))
            return
        if action == 'stop':
            with lifecycle:
                if child.poll() is None: child.terminate()
            return
        with lock:
            if telemetry.get('state',0) != 0 or telemetry.get('line_health',{}).get('call_pending') or apple_options['replay']:
                raise ValueError('Hang up or stop replay before changing hardware options')
        if action == 'auto_answer':
            rings = req.get('rings')
            if type(rings) is not int or not 0 <= rings <= 9: raise ValueError('Choose 0 through 9 rings')
            at_transaction('at',f'ATS0={rings}&W0')
            with lock: apple_options['auto_answer'] = rings
            config = {key:env.get(key,'') for key in ('APPLE_MODEM_ADDR','APPLE_MODEM_AUDIO_UID')}
            config['auto_answer'] = rings
            config_path.write_text(json.dumps(config,indent=2)+'\n')
            if rings > 0:
                child.stdin.write(b'watch1\n'); child.stdin.flush()
            return
        if action == 'save_settings':
            at_transaction('at','AT&W0')
            return
        if action in ('probe','monitor','watch','loopback'):
            if action == 'loopback' and apple_options['capture']: raise ValueError('Stop raw recording before the hardware self-test')
            if action not in ('probe','loopback') and type(req.get('enabled')) is not bool: raise ValueError('Monitoring requires a boolean')
            command = action if action in ('probe','loopback') else action+('1' if req.get('enabled') is True else '0')
            with lifecycle:
                if child.poll() is not None or child.stdin is None: raise ValueError('Backend is starting')
                child.stdin.write((command+'\n').encode()); child.stdin.flush()
            return
        replay = None
        if action == 'configure':
            choices = apple_options['devices']
            for field,key,group in [('usb_address','APPLE_MODEM_ADDR','usb'),('audio_uid','APPLE_MODEM_AUDIO_UID','audio')]:
                value = req.get(field,'')
                if not isinstance(value,str) or value and value not in [item['id'] for item in choices[group]]:
                    raise ValueError('Refresh and select an enumerated device')
            for field,key in [('usb_address','APPLE_MODEM_ADDR'),('audio_uid','APPLE_MODEM_AUDIO_UID')]:
                value = req.get(field,'')
                if value: env[key] = value
                else: env.pop(key,None)
            config_path.write_text(json.dumps(dict({key:env.get(key,'') for key in ('APPLE_MODEM_ADDR','APPLE_MODEM_AUDIO_UID')},auto_answer=apple_options['auto_answer']),indent=2)+'\n')
        elif action == 'capture':
            if not isinstance(req.get('enabled'),bool): raise ValueError('Capture requires a boolean')
            with lock: apple_options['capture'] = req['enabled']; apple_options['capture_path'] = ''
        elif action == 'replay':
            ident = req.get('id')
            capture = next((item for item in apple_captures() if item['id'] == ident),None)
            if not capture or capture['rate'] not in (8000,9600): raise ValueError('Select a capture at 8000 or 9600 Hz')
            path = (apple_home/'captures'/ident/'rx.s16').resolve()
            if not path.is_relative_to((apple_home/'captures').resolve()): raise ValueError('Invalid capture path')
            replay = (path,capture['rate'])
        else: raise ValueError('Unknown Apple action')
        at_transaction('at','AT&W0')
        with lifecycle:
            if child.poll() is None:
                child.terminate()
                try: child.wait(timeout=5)
                except subprocess.TimeoutExpired: raise ValueError('Backend did not stop')
        restart_apple(replay)

    def shutdown(*_):
        stop.set()
    signal.signal(signal.SIGTERM, shutdown)
    signal.signal(signal.SIGINT, shutdown)
    try:
        while not stop.wait(.2):
            with lifecycle:
                if not test["busy"] and child.poll() is not None:
                    if ata:
                        with lock: ata_settings['running'] = False
                    else:
                        if not apple or not telemetry: break
                        record('log',f'Apple session ended ({child.returncode}); returning to on-hook command mode\n'.encode())
                        restart_apple()
            if not test["busy"] and peer is not None and peer.poll() is not None:
                record('log', b'Local loopback peer exited\n'); break
            if native is not None and native.poll() is not None:
                break
    finally:
        stop.set()
        if native is not None and native.poll() is None:
            native.terminate()
            native.wait(timeout=5)
        with lifecycle:
            port_stop.set()
            terminate_pair()
            for thread in port_threads: thread.join(timeout=1)
        if peer_udp is not None: peer_udp.close()
        server.shutdown()
        server.server_close()
        udp.close()
        for fd in fds.values():
            os.close(fd)
        temp.cleanup()


if __name__ == '__main__':
    main()
