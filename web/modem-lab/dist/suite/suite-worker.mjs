// One browser worker of the Suite panel: runs the rows it is sent, one at a
// time.  engine_pair_test's waits (usleep) spin, so they belong off the page.
import { runRow } from './suite-runner.mjs';

self.onmessage = async ({ data: row }) => {
  try {
    const r = await runRow(row);
    self.postMessage({ line: row.line, passed: r.passed, code: r.code, seconds: r.seconds, output: r.output });
  } catch (e) {
    self.postMessage({ line: row.line, passed: false, code: 99, seconds: 0, output: String(e?.stack || e) });
  }
};
