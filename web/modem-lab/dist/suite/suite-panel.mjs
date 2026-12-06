// The Modem Lab's Suite panel: tests/fast.list's engine_pair_test rows, run
// in WebAssembly workers (suite-runner.mjs).  docs/labs.md says what this is
// and is not: the native `make test-fast` remains the gate.
import { engineRows } from './suite-runner.mjs';

const $ = id => document.getElementById(id);
let rows = [], workers = [], results = [], next = 0, running = false, source = '';

async function loadRows() {
  // Served from the repository root (make labs): the live list.  Otherwise
  // the copy taken when the suite was built.
  try {
    const r = await fetch(new URL('../../../../tests/fast.list', import.meta.url));
    if (r.ok) { source = 'tests/fast.list'; return engineRows(await r.text()); }
  } catch {}
  const r = await fetch(new URL('./rows.json', import.meta.url));
  if (!r.ok) throw new Error('no row list');
  source = 'the list built with the suite';
  return r.json();
}

function selected() {
  const text = $('suiteFilter').value.trim();
  return rows.filter(r => !text || r.line.includes(text));
}

function renderCount() {
  const n = selected().length;
  $('suiteCount').textContent = `${n} of ${rows.length} engine_pair_test rows from ${source}`;
  $('suiteRun').disabled = running || !n;
}

function addResult(r) {
  const tr = document.createElement('tr');
  tr.className = r.passed ? 'pass' : 'fail';
  const status = document.createElement('td'); status.textContent = r.passed ? 'PASS' : 'FAIL';
  const secs = document.createElement('td'); secs.textContent = r.seconds.toFixed(1) + ' s';
  const line = document.createElement('td'); line.textContent = r.line.replace(/^\.\/engine_pair_test /, '');
  tr.append(status, secs, line);
  tr.addEventListener('click', () => { $('suiteOutput').hidden = false; $('suiteOutput').textContent = r.line + '\n\n' + r.output.split('\n').filter(l => !l.startsWith('warning: unsupported syscall')).join('\n'); });
  $('suiteResults').append(tr);
  $('suiteTable').hidden = false;
}

function progress() {
  const passed = results.filter(r => r.passed).length;
  const total = $('suiteResults').dataset.total;
  $('suiteStatus').textContent = `${results.length}/${total} run · ${passed} passed · ${results.length - passed} failed` + (running ? ' · running…' : '');
  $('suiteExport').disabled = !results.length;
}

function stop() {
  for (const w of workers) w.terminate();
  workers = []; running = false;
  $('suiteStop').disabled = true; renderCount(); progress();
}

function run() {
  const chosen = selected();
  if (!chosen.length) return;
  results = []; next = 0; running = true;
  $('suiteResults').replaceChildren(); $('suiteResults').dataset.total = chosen.length;
  $('suiteOutput').hidden = true; $('suiteRun').disabled = true; $('suiteStop').disabled = false;
  const n = Math.min(Number($('suiteJobs').value), chosen.length);
  progress();
  for (let i = 0; i < n; i++) {
    const w = new Worker(new URL('./suite-worker.mjs', import.meta.url), { type: 'module' });
    const feed = () => {
      if (!running) return;
      if (next < chosen.length) w.postMessage(chosen[next++]);
      else { w.terminate(); workers = workers.filter(x => x !== w); if (!workers.length) stop(); }
    };
    w.onmessage = ({ data }) => { results.push(data); addResult(data); progress(); feed(); };
    w.onerror = e => { results.push({ line: '(worker error)', passed: false, seconds: 0, output: e.message }); progress(); };
    workers.push(w); feed();
  }
}

async function init() {
  const panel = $('suitePanel');
  if (!panel) return;
  const cores = navigator.hardwareConcurrency || 4;
  for (const n of [1, 2, 4, 8, 16].filter(n => n <= Math.max(1, cores))) {
    const o = document.createElement('option'); o.value = n; o.textContent = n;
    $('suiteJobs').append(o);
  }
  $('suiteJobs').value = String([...$('suiteJobs').options].map(o => +o.value).filter(n => n <= Math.max(1, cores - 1)).pop() ?? 1);
  try {
    rows = await loadRows();
  } catch {
    $('suiteCount').textContent = 'The suite build is not available here (it is not part of the single-file lab).';
    return;
  }
  renderCount();
  $('suiteFilter').addEventListener('input', renderCount);
  $('suiteRun').addEventListener('click', run);
  $('suiteStop').addEventListener('click', stop);
  $('suiteExport').addEventListener('click', () => {
    const a = document.createElement('a');
    a.href = URL.createObjectURL(new Blob([JSON.stringify(results, null, 1)], { type: 'application/json' }));
    a.download = 'modem-lab-suite.json'; a.click();
  });
}

init();
