// Two complete engines with their DTE ports open: the Modem Lab's two
// terminals.  Each side is a suite-peer.wasm instance run as
// `v90_engine_peer --interactive`, so its AT interpreter (data_interface.c)
// is the one sip_v90_modem uses.  This module is the telephone line between
// them, doing what sip_modem.c does over SIP:
//
//   ATD on one side   -> the other rings (RING every 6 s, ATS0 auto-answers)
//   ATA while ringing -> both connected; 160-octet G.711 frames each way
//   ATH / NO CARRIER  -> the other side disconnected
//
// The line is a clean DS0 unless options.line says otherwise:
//   line.delayMs       one-way propagation delay, both directions, in whole
//                      frames (the codewords stay byte-exact)
//   line.left/right    {noiseDb, lossDb, ppm} for a side on an analogue loop:
//                      the lab's line_model.c on that modem's receive
//                      waveform, after the network D/A.  Leave it out for a
//                      side on the DS0 (a V.90/V.92 digital server).
//
// Nothing is synthesised for the DTE: every result code, CONNECT line and
// data byte comes out of the engines.  Time is frames: tick(n) advances the
// line n x 20 ms, so the caller chooses real time (the lab) or as fast as
// possible (tests).
import { load, preparePeer } from './suite-runner.mjs';

const FRAME = 160, MS_PER_FRAME = 20;
const RING_EVERY_MS = 6000, RINGS_BEFORE_NO_ANSWER = 10;
const EV_DIAL = 1, EV_ANSWER = 2, EV_HANGUP = 4;
// G.711 idle: the codeword for zero in each law.
const SILENCE = { ulaw: 0xff, alaw: 0xd5 };

export const SIDES = ['left', 'right'];

export async function createTerminalPair(options = {}) {
  const { base = new URL('./suite-runner.mjs', import.meta.url).href, law = 'ulaw',
          env = {}, line: lineOptions = {}, onOutput = () => {}, onLog = () => {}, onLine = () => {} } = options;
  await load(base);
  const sides = {};
  for (const name of SIDES) {
    const prepared = await preparePeer(name, env[name] ?? [], []);
    const { peer } = prepared;
    peer.log = line => onLog(name, line);
    for (const line of prepared.lines) onLog(name, line);
    const argv = ['./v90_engine_peer', `/tmp/terminal_${name}`, '--interactive'];
    if (law === 'alaw') argv.push('--alaw');
    const ptrs = argv.map(a => { const n = peer.lengthBytesUTF8(a) + 1, p = peer._malloc(n); peer.stringToUTF8(a, p, n); return p; });
    const argvPtr = peer._malloc(4 * ptrs.length);
    new Uint32Array(peer.HEAPU8.buffer, argvPtr, ptrs.length).set(ptrs);
    if (peer._peer_setup(ptrs.length, argvPtr) !== 0) throw new Error(`${name}: peer setup failed`);
    const analogue = lineOptions[name];
    if (analogue) {
      const seed = name === 'left' ? 1234 : 4321;
      if (peer._suite_line_config(analogue.noiseDb || 0, analogue.lossDb || 0, analogue.ppm || 0, seed) !== 0)
        throw new Error(`${name}: line settings out of range`);
    }
    const buf = { rx: peer._malloc(4096), rx8: peer._malloc(2048), rx16: peer._malloc(4096), tx: peer._malloc(4096), tx8: peer._malloc(2048) };
    sides[name] = { ...prepared, buf, pending: [], sent: [] };
  }
  const other = name => name === 'left' ? 'right' : 'left';
  const delayFrames = Math.max(0, Math.round((lineOptions.delayMs || 0) / MS_PER_FRAME));
  const silence = new Uint8Array(FRAME).fill(SILENCE[law]);

  // The line: idle, ringing (caller -> callee) or up.
  let line = { state: 'idle' }, frames = 0;
  const setLine = next => { line = next; onLine({ ...line }); };

  function pump(side) {
    const s = sides[side];
    // DTE keystrokes into the PTY, as far as its ~1 KB allows.
    if (s.pending.length) {
      const room = Math.max(0, 1024 - s.toModem.bytes.length);
      if (room) s.toModem.push(s.pending.splice(0, room));
    }
    for (let i = 0; i < 4; i++) s.peer._di_reader_step();
    if (s.toDte.bytes.length) onOutput(side, Uint8Array.from(s.toDte.take(s.toDte.bytes.length)));
  }

  function handle(side, ev) {
    const s = sides[side], o = sides[other(side)];
    if (ev & EV_DIAL) {
      if (line.state === 'idle') { setLine({ state: 'ringing', caller: side, callee: other(side), rings: 0, nextRingAt: frames }); }
      else s.peer._peer_disconnected(486);   // the other end is busy
    }
    if (ev & EV_ANSWER && line.state === 'ringing' && line.callee === side) {
      for (const n of SIDES) { sides[n].sent = []; sides[n].peer._peer_connected(); }
      setLine({ state: 'up', caller: line.caller, since: frames });
    }
    if (ev & EV_HANGUP) {
      if (line.state === 'up') { o.peer._peer_disconnected(0); setLine({ state: 'idle' }); }
      else if (line.state === 'ringing') {
        // The caller gave up, or the callee rejected the call.
        if (line.callee === side) sides[line.caller].peer._peer_disconnected(486);
        setLine({ state: 'idle' });
      }
    }
  }

  function events() { for (const n of SIDES) { const ev = sides[n].peer._peer_events(); if (ev) handle(n, ev); } }

  function frame() {
    // One 20 ms frame each way; each side hears what the other sent
    // 1 + delayFrames frames ago.
    const sent = {};
    for (const n of SIDES) {
      const queue = sides[other(n)].sent;
      const heard = queue.length > delayFrames ? queue.shift() : silence;
      const s = sides[n], b = s.buf;
      s.peer.HEAPU8.set(heard, b.rx);
      if (s.peer._peer_frame(FRAME, b.rx, b.rx8, b.rx16, b.tx, b.tx8)) throw new Error(`${n}: frame rejected`);
      sent[n] = s.peer.HEAPU8.slice(b.tx, b.tx + FRAME);
    }
    for (const n of SIDES) sides[n].sent.push(sent[n]);
  }

  return {
    get line() { return { ...line }; },
    get seconds() { return frames * MS_PER_FRAME / 1000; },
    // Bytes typed at one terminal.
    write(side, bytes) { for (const b of bytes) sides[side].pending.push(b); },
    // Advance the line n frames.
    tick(n = 1) {
      for (let i = 0; i < n; i++) {
        for (const s of SIDES) pump(s);
        events();
        if (line.state === 'ringing') {
          if (frames >= line.nextRingAt) {
            if (line.rings >= RINGS_BEFORE_NO_ANSWER) {
              sides[line.caller].peer._peer_disconnected(480);
              setLine({ state: 'idle' });
            } else {
              sides[line.callee].peer._peer_ring();
              setLine({ ...line, rings: line.rings + 1, nextRingAt: frames + RING_EVERY_MS / MS_PER_FRAME });
            }
          }
        }
        if (line.state === 'up') { frame(); events(); }
        frames++;
      }
      for (const s of SIDES) pump(s);
    },
    close() { for (const n of SIDES) { try { sides[n].peer._peer_finish(); } catch {} } },
  };
}
