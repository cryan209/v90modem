// Browser test suite runner: one tests/fast.list engine_pair_test row, in
// WebAssembly, with no processes.  See docs/labs.md.
//
// The driver (suite-driver.wasm) is engine_pair_test.c; each side it spawns
// is a fresh suite-peer.wasm instance (v90_engine_peer.c and the whole
// engine).  What native runs over pipes and a PTY runs here over emulated
// devices backed by byte queues:
//
//   driver to_fd   -> frames into peer_frame()   (2-byte length, codewords)
//   driver from_fd <- what peer_frame() transmitted
//   driver pty     <-> the peer's openpty() master, read by data_interface.c
//
// The peer's reader thread is di_reader_step(), run before each frame and
// whenever the driver reads or writes the PTY.  The peer's stderr goes to the
// driver's log file, which the driver greps as it does natively.

import createSuiteDriver from './suite-driver.mjs';
import createSuitePeer from './suite-peer.mjs';

const EAGAIN = 6, POLLIN = 1, POLLOUT = 4;
// A PTY holds about 1 KB each way (engine_pair_test.c: "The PTY is
// non-blocking and holds about 1 KB").  Bounding both directions matters: with
// an unbounded engine-to-DTE side, a stalled DTE never pushed back on the
// engine, and payload-heavy rows finished frames away from native.
const PTY_DEPTH = 1024;

let peerModule = null, driverModule = null;

export async function load(base) {
  if (peerModule) return;
  const fetchBytes = async name => {
    const url = new URL(name, base);
    if (url.protocol === 'file:') {
      const fs = await import('node:fs/promises');
      return fs.readFile(url);
    }
    return new Uint8Array(await (await fetch(url)).arrayBuffer());
  };
  [peerModule, driverModule] = await Promise.all([
    fetchBytes('suite-peer.wasm').then(b => WebAssembly.compile(b)),
    fetchBytes('suite-driver.wasm').then(b => WebAssembly.compile(b)),
  ]);
}

// Shell words for one list row: 'single', "double" and \-escapes.
export function shellWords(line) {
  const words = []; let cur = null, i = 0;
  while (i < line.length) {
    const c = line[i];
    if (/\s/.test(c)) { if (cur !== null) { words.push(cur); cur = null; } i++; continue; }
    cur ??= '';
    if (c === "'") { const j = line.indexOf("'", i + 1); cur += line.slice(i + 1, j); i = j + 1; }
    else if (c === '"') {
      i++;
      while (i < line.length && line[i] !== '"') {
        if (line[i] === '\\' && '"\\$`'.includes(line[i + 1])) { cur += line[i + 1]; i += 2; }
        else cur += line[i++];
      }
      i++;
    } else if (c === '\\') { cur += line[i + 1] ?? ''; i += 2; }
    else { cur += c; i++; }
  }
  if (cur !== null) words.push(cur);
  return words;
}

// fast.list rows this runner can execute: [ENV=val ...] ./engine_pair_test ...
export function parseRow(line) {
  const words = shellWords(line.trim());
  const env = [];
  while (words.length && /^[A-Za-z_][A-Za-z0-9_]*=/.test(words[0])) env.push(words.shift());
  if (words[0] !== './engine_pair_test') return null;
  return { env, args: words.slice(1) };
}

export function engineRows(listText) {
  const rows = [];
  let group = [];
  for (const raw of listText.split('\n')) {
    const line = raw.trim();
    if (!line) continue;
    if (line.startsWith('@group')) { group = line.split(/\s+/).slice(1); continue; }
    if (line.startsWith('#')) continue;
    const row = parseRow(line);
    if (row) rows.push({ line, group, ...row });
  }
  return rows;
}

function queue() { return { bytes: [], push(a) { for (const b of a) this.bytes.push(b); }, take(n) { return this.bytes.splice(0, n); } }; }

let deviceMajor = 200;
function device(FS, path, ops) {
  const id = FS.makedev(deviceMajor++, 0);
  FS.registerDevice(id, {
    open() {}, close(stream) { ops.close?.(); },
    read(stream, buffer, offset, length) {
      const got = ops.read(length);
      if (got === null) throw new FS.ErrnoError(EAGAIN);
      new Uint8Array(buffer.buffer, buffer.byteOffset + offset, got.length).set(got); return got.length;
    },
    write(stream, buffer, offset, length) {
      // Emscripten passes HEAP8: view it unsigned, as the C side means it.
      const n = ops.write(new Uint8Array(buffer.buffer, buffer.byteOffset + offset, length));
      if (n === 0 && length > 0) throw new FS.ErrnoError(EAGAIN);
      return n;
    },
    poll() { return ops.poll ? ops.poll() : POLLIN | POLLOUT; },
  });
  const dir = path.slice(0, path.lastIndexOf('/')) || '/';
  try { FS.mkdirTree(dir); } catch {}
  try { FS.unlink(path); } catch {}
  FS.mkdev(path, 0o666, id);
}

// The environment engine_pair_test gives a side: ME_MEDIA_CLOCK=1, then its
// --both-env / --<side>-env entries in order (spawn(), main()).
function sideEnv(args, name) {
  const env = ['ME_MEDIA_CLOCK=1'];
  for (let i = 0; i + 1 < args.length; i++)
    if (args[i] === '--both-env' || args[i] === `--${name}-env`) env.push(args[++i]);
  return env;
}

// A peer instance, created ahead of the driver: the generated loader is
// asynchronous, and the driver's spawn() is not.  terminal-pair.mjs makes
// its two interactive peers with it too (after load()).
export async function preparePeer(name, rowEnv, args) {
  const toModem = queue(), toDte = queue();
  const lines = [];
  const env = ['TMPDIR=/tmp', 'ME_DUMP_DIR=/tmp', ...rowEnv, ...sideEnv(args, name)];
  const peer = {
    suiteHost: {
      openpty(FS, which) {
        const path = which === 0 ? '/dev/suite_ptm' : '/dev/suite_pts';
        device(FS, path, which === 0 ? {
          read: n => toModem.bytes.length ? Uint8Array.from(toModem.take(n)) : null,
          write: a => { const n = Math.min(Math.max(0, PTY_DEPTH - toDte.bytes.length), a.length); toDte.push(a.subarray(0, n)); return n; },
          poll: () => (toModem.bytes.length ? POLLIN : 0) | POLLOUT,
        } : { read: () => null, write: a => a.length, poll: () => POLLOUT });
        return FS.open(path, 'r+').fd;
      },
    },
    print: line => peer.log(line), printErr: line => peer.log(line),
    log: line => lines.push(line),
    instantiateWasm(imports, done) {
      WebAssembly.instantiate(peerModule, imports).then(instance => done(instance, peerModule));
      return {};
    },
    preRun: [m => { for (const kv of env) { const i = kv.indexOf('='); m.ENV[kv.slice(0, i)] = kv.slice(i + 1); } }],
  };
  await createSuitePeer(peer);
  return { name, peer, toModem, toDte, lines, expectedEnv: sideEnv(args, name) };
}

// Run one row. Returns {passed, code, output, seconds}.  Debugging hooks in
// options: tap(side, framesIn, frameOut) sees every frame a peer takes and
// sends, and peerLog(side, line) every line of its stderr, for comparing a
// row against native's (docs/labs.md).
export async function runRow(row, options = {}) {
  const { base = import.meta.url, onLine } = options;
  await load(base);
  const started = performance.now();
  const output = [];
  const peers = [];
  const say = text => { output.push(text); onLine?.(text); };
  const trace = text => options.trace?.(text);
  trace('loaded');
  const prepared = Object.fromEntries(await Promise.all(['call', 'answer'].map(async n => [n, await preparePeer(n, row.env, row.args)])));

  const host = {
    spawn(driverFS, spec) {
      const id = peers.length;
      trace(`spawn ${spec.name}`);
      const side = prepared[spec.name];
      if (!side || side.used) { say(`runner: no prepared peer for ${spec.name}`); return -1; }
      side.used = true;
      if (spec.env.join('\n') !== side.expectedEnv.join('\n')) {
        say(`runner: ${spec.name} env differs from the prepared one:\n  wanted ${spec.env.join(' ')}\n  prepared ${side.expectedEnv.join(' ')}`);
        return -1;
      }
      const { peer, toModem, toDte } = side;
      const inBuf = [], out = queue();
      let log = side.lines.map(l => l + '\n'), logBytes = 0, finished = false;
      const flushLog = () => {
        if (!log.length) return;
        const bytes = new TextEncoder().encode(log.join(''));
        log = []; logBytes = 0;
        const stream = driverFS.open(spec.logPath, 'a');
        driverFS.write(stream, bytes, 0, bytes.length);
        driverFS.close(stream);
      };
      peer.log = line => { options.peerLog?.(spec.name, line); log.push(line + '\n'); logBytes += line.length; if (logBytes > 65536) flushLog(); };
      const argv = ['./v90_engine_peer', spec.ptyPath];
      if (spec.call) argv.push('--call');
      if (spec.alaw) argv.push('--alaw');
      if (spec.linear) argv.push('--linear');
      const ptrs = argv.map(a => { const n = peer.lengthBytesUTF8(a) + 1; const p = peer._malloc(n); peer.stringToUTF8(a, p, n); return p; });
      const argvPtr = peer._malloc(4 * ptrs.length);
      new Uint32Array(peer.HEAPU8.buffer, argvPtr, ptrs.length).set(ptrs);
      trace(`setup ${spec.name}`);
      if (peer._peer_setup(ptrs.length, argvPtr) !== 0) { flushLog(); return -1; }
      trace(`setup done ${spec.name}`);
      const rx = peer._malloc(4096), rx8 = peer._malloc(2048), rx16 = peer._malloc(4096),
            tx = peer._malloc(4096), tx8 = peer._malloc(2048);
      const step = () => { for (let i = 0; i < 4 && !finished; i++) peer._di_reader_step(); };
      const frameBytes = n => spec.linear ? 6 * n : n;
      const finish = () => { if (finished) return; peer._peer_finish(); finished = true; flushLog(); };
      peers.push({ name: spec.name, finish });

      device(driverFS, `/dev/suite_in_${id}`, {
        read: () => null,
        write(a) {
          for (const b of a) inBuf.push(b);
          for (;;) {
            if (inBuf.length < 2) break;
            const n = inBuf[0] | inBuf[1] << 8, need = frameBytes(n);
            if (inBuf.length < 2 + need) break;
            const body = Uint8Array.from(inBuf.splice(0, 2 + need).slice(2));
            step();
            if (spec.linear) {
              peer.HEAPU8.set(body.subarray(0, 2 * n), rx8);
              peer.HEAPU8.set(body.subarray(2 * n), rx16);
            } else peer.HEAPU8.set(body, rx);
            if (peer._peer_frame(n, rx, rx8, rx16, tx, tx8)) throw new Error(spec.name + ': malformed frame');
            const at = spec.linear ? tx8 : tx;
            const sent = peer.HEAPU8.slice(at, at + (spec.linear ? 2 * n : n));
            options.tap?.(spec.name, body, sent);
            out.push(sent);
          }
          return a.length;
        },
        close: finish,
      });
      device(driverFS, `/dev/suite_out_${id}`, {
        read: n => out.bytes.length ? Uint8Array.from(out.take(n)) : null,
        write: () => 0,
      });
      device(driverFS, spec.ptyPath, {
        read(n) { step(); return toDte.bytes.length ? Uint8Array.from(toDte.take(n)) : null; },
        write(a) {
          const n = Math.min(Math.max(0, PTY_DEPTH - toModem.bytes.length), a.length);
          toModem.push(a.subarray(0, n)); step();
          return n;
        },
        poll: () => (toDte.bytes.length ? POLLIN : 0) | POLLOUT,
      });
      return id;
    },
  };

  const Module = {
    suiteHost: host,
    print: say, printErr: say,
    instantiateWasm(imports, done) {
      WebAssembly.instantiate(driverModule, imports).then(instance => done(instance, driverModule));
      return {};
    },
    preRun: [m => { for (const kv of ['TMPDIR=/tmp', ...row.env]) { const i = kv.indexOf('='); m.ENV[kv.slice(0, i)] = kv.slice(i + 1); } }],
  };
  let code;
  try {
    trace('peers ready');
    await createSuiteDriver(Module);
    trace('driver ready');
    code = Module.callMain(row.args);
  } catch (e) {
    if (e?.name === 'ExitStatus') code = e.status;
    else { say('runner error: ' + (e?.stack || e)); code = 99; }
  }
  for (const p of peers) { try { p.finish(); } catch {} }
  return { passed: code === 0, code, output: output.join('\n'), seconds: (performance.now() - started) / 1000 };
}
