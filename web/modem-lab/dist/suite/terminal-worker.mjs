// The Terminals panel's background worker: runs terminal-pair.mjs in real
// time (one 20 ms frame per 20 ms of wall clock), so the AT interpreter's
// guard times (+++) and the ring cadence mean what they say.
import { createTerminalPair } from './terminal-pair.mjs';

const MAX_CATCH_UP = 25;   // frames: after a stall, skip rather than race
let pair = null, timer = null, started = 0, done = 0, logs = [];

function stop() {
  clearInterval(timer); timer = null;
  pair?.close(); pair = null;
}

function run() {
  const due = Math.floor((performance.now() - started) / 20) - done;
  if (due > 0) {
    const n = Math.min(due, MAX_CATCH_UP);
    pair.tick(n);
    done += due;   // a stall is skipped, not replayed faster than real time
  }
  if (logs.length) { self.postMessage({ type: 'log', lines: logs }); logs = []; }
  self.postMessage({ type: 'clock', seconds: pair.seconds });
}

self.onmessage = async ({ data }) => {
  if (data.type === 'start') {
    stop();
    try {
      pair = await createTerminalPair({
        law: data.law, env: data.env, line: data.line,
        onOutput: (side, bytes) => self.postMessage({ type: 'output', side, bytes }, [bytes.buffer]),
        onLog: (side, line) => logs.push([side, line]),
        onLine: line => self.postMessage({ type: 'line', line }),
      });
    } catch (e) {
      self.postMessage({ type: 'error', message: String(e?.stack || e) });
      return;
    }
    started = performance.now(); done = 0;
    timer = setInterval(run, 10);
    self.postMessage({ type: 'ready' });
  } else if (data.type === 'input') {
    pair?.write(data.side, data.bytes);
  } else if (data.type === 'stop') {
    stop();
    self.postMessage({ type: 'stopped' });
  }
};
