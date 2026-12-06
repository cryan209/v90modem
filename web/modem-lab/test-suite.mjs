// Run tests/fast.list's engine_pair_test rows in WebAssembly, in Node, in
// parallel worker threads: the same runner the lab's Suite panel uses.
//
//   node web/modem-lab/test-suite.mjs [--jobs N] [--grep TEXT] [--limit N] [--json out.json]
//
// Exit status 0 only if every selected row passed.  Native is the gate
// (make test-fast); this checks the browser build against it.
import { Worker, isMainThread, parentPort, workerData } from 'node:worker_threads';
import fs from 'node:fs';
import os from 'node:os';
import { fileURLToPath } from 'node:url';

const runnerUrl = new URL('./dist/suite/suite-runner.mjs', import.meta.url);

if (!isMainThread) {
  const { runRow } = await import(runnerUrl);
  parentPort.on('message', async row => {
    const r = await runRow(row);
    parentPort.postMessage({ line: row.line, passed: r.passed, code: r.code, seconds: r.seconds, output: r.output });
  });
} else {
  const args = process.argv.slice(2);
  const opt = (name, dflt) => { const i = args.indexOf(name); return i >= 0 ? args[i + 1] : dflt; };
  const jobs = Number(opt('--jobs', Math.max(1, os.availableParallelism() - 1)));
  const grep = opt('--grep', '');
  const limit = Number(opt('--limit', 0));
  const jsonOut = opt('--json', '');
  const { engineRows } = await import(runnerUrl);
  const list = fs.readFileSync(new URL('../../tests/fast.list', import.meta.url), 'utf8');
  let rows = engineRows(list).filter(r => r.line.includes(grep));
  if (limit) rows = rows.slice(0, limit);
  console.log(`${rows.length} engine_pair_test rows, ${jobs} workers`);
  const started = Date.now();
  const results = [];
  let next = 0;
  await Promise.all(Array.from({ length: Math.min(jobs, rows.length) }, () => new Promise(resolve => {
    const w = new Worker(fileURLToPath(import.meta.url));
    const feed = () => { if (next < rows.length) w.postMessage(rows[next++]); else { w.terminate(); resolve(); } };
    w.on('message', r => {
      results.push(r);
      console.log(`${r.passed ? 'PASS' : 'FAIL'} ${r.seconds.toFixed(1).padStart(6)}s  ${r.line.slice(0, 150)}`);
      if (!r.passed) console.log(r.output.split('\n').filter(l => !l.startsWith('warning: unsupported syscall')).slice(-12).map(l => '      ' + l).join('\n'));
      feed();
    });
    w.on('error', e => { results.push({ line: '(worker crashed)', passed: false, output: String(e?.stack || e) }); console.log('worker error', e); resolve(); });
    feed();
  })));
  const passed = results.filter(r => r.passed).length;
  console.log(`\n${passed}/${results.length} passed in ${((Date.now() - started) / 1000).toFixed(0)} s`);
  if (jsonOut) fs.writeFileSync(jsonOut, JSON.stringify(results, null, 1));
  process.exitCode = passed === rows.length ? 0 : 1;
}
