// The Modem Lab's Terminals panel: two modems you type AT commands at,
// joined by a simulated phone line (terminal-pair.mjs in terminal-worker.mjs).
// docs/labs.md says what it is and is not.
const $ = id => document.getElementById(id);
const SIDES = ['left', 'right'];
const SCREEN_LIMIT = 40000;
let worker = null, screens = { left: '', right: '' }, logText = '';

// What a DTE screen shows: CR LF and lone CR as new lines, BS erases.
function render(side, bytes) {
  let text = screens[side];
  for (const b of bytes) {
    if (b === 8 || b === 127) text = text.slice(0, -1);
    else if (b === 13) text += '\n';
    else if (b === 10) { if (!text.endsWith('\n')) text += '\n'; }
    else if (b >= 32 || b === 9) text += String.fromCharCode(b);
  }
  if (text.length > SCREEN_LIMIT) text = text.slice(-SCREEN_LIMIT);
  screens[side] = text;
  const el = $(side === 'left' ? 'termLeft' : 'termRight');
  el.textContent = text;
  el.scrollTop = el.scrollHeight;
}

function send(side, text) {
  if (!worker) return;
  worker.postMessage({ type: 'input', side, bytes: new TextEncoder().encode(text) });
}

function lineText(line) {
  if (line.state === 'ringing') return `${line.caller} is calling ${line.callee}: ring ${line.rings}`;
  if (line.state === 'up') return `call up (${line.caller} dialled)`;
  return 'line idle';
}

function setPowered(on) {
  $('termStart').disabled = on; $('termStop').disabled = !on;
  for (const id of ['termLeftRole', 'termRightRole', 'termLaw', 'termDelay']) $(id).disabled = on;
  syncLineControls(on);
  for (const b of document.querySelectorAll('#terminalPanel .term-quick button')) b.disabled = !on;
}

const role = side => $(side === 'left' ? 'termLeftRole' : 'termRightRole').value;
const loopIds = side => ['Noise', 'Loss', 'Clock'].map(k => `term${side === 'left' ? 'Left' : 'Right'}${k}`);

// A digital (server) modem is on the DS0: its loop settings do not apply.
function syncLineControls(powered) {
  for (const side of SIDES)
    for (const id of loopIds(side)) $(id).disabled = powered || role(side) !== 'analogue';
}

function lineSettings() {
  const line = { delayMs: Number($('termDelay').value) };
  for (const side of SIDES) {
    if (role(side) !== 'analogue') continue;
    const [noiseDb, lossDb, ppm] = loopIds(side).map(id => Number($(id).value));
    if (noiseDb || lossDb || ppm) line[side] = { noiseDb, lossDb, ppm };
  }
  return line;
}

function start() {
  worker?.terminate();
  screens = { left: '', right: '' }; logText = '';
  for (const s of SIDES) render(s, []);
  $('termLog').textContent = '';
  $('termStatus').textContent = 'Loading two engines…';
  worker = new Worker(new URL('./terminal-worker.mjs', import.meta.url), { type: 'module' });
  // The V.90/V.92 analogue (client) role; the default engine is the digital
  // (server) side.  Other modulations ignore it.
  const env = Object.fromEntries(SIDES.map(s => [s, role(s) === 'analogue' ? ['ME_V90_ROLE=analogue'] : []]));
  worker.onmessage = ({ data }) => {
    if (data.type === 'ready') { setPowered(true); $('termStatus').textContent = 'Both modems are on. Click a screen and type, e.g. AT+MS=V90 then ATD on one and ATA on the other.'; $('termLeft').focus(); }
    else if (data.type === 'output') render(data.side, data.bytes);
    else if (data.type === 'line') $('termLine').textContent = lineText(data.line);
    else if (data.type === 'clock') $('termClock').textContent = `${data.seconds.toFixed(1)} s`;
    else if (data.type === 'log') {
      logText += data.lines.map(([s, l]) => `${s.padEnd(5)} ${l}`).join('\n') + '\n';
      if (logText.length > 200000) logText = logText.slice(-200000);
      if ($('termLogBox').open) { $('termLog').textContent = logText; $('termLog').scrollTop = $('termLog').scrollHeight; }
    } else if (data.type === 'error') { $('termStatus').textContent = 'Could not start: ' + data.message; setPowered(false); }
  };
  worker.onerror = e => { $('termStatus').textContent = 'Worker error: ' + e.message; setPowered(false); };
  worker.postMessage({ type: 'start', law: $('termLaw').value, env, line: lineSettings() });
}

function stop() {
  worker?.terminate(); worker = null;
  setPowered(false);
  $('termStatus').textContent = 'Off.'; $('termLine').textContent = 'line idle';
}

// The screens are contenteditable so every way of typing arrives as a
// beforeinput event (keyboards, phones, input methods); nothing is inserted
// locally, the modem's echo is what appears.  Tab and Escape have no input
// event, so keydown sends those.
function inputHandler(side) {
  return e => {
    e.preventDefault();
    const t = e.inputType;
    if (t === 'insertText' || t === 'insertReplacementText' || t === 'insertCompositionText') {
      if (e.data) send(side, e.data);
    } else if (t === 'insertLineBreak' || t === 'insertParagraph') send(side, '\r');
    else if (t === 'deleteContentBackward') send(side, '\b');
  };
}

function keyHandler(side) {
  return e => {
    if (e.metaKey || e.ctrlKey || e.altKey) return;
    const text = e.key === 'Tab' ? '\t' : e.key === 'Escape' ? '\x1b' : null;
    if (text === null) return;
    e.preventDefault();
    send(side, text);
  };
}

function init() {
  if (!$('terminalPanel')) return;
  for (const side of SIDES) {
    const el = $(side === 'left' ? 'termLeft' : 'termRight');
    el.addEventListener('keydown', keyHandler(side));
    el.addEventListener('beforeinput', inputHandler(side));
    el.addEventListener('paste', e => { e.preventDefault(); send(side, e.clipboardData.getData('text').replace(/\r?\n/g, '\r')); });
  }
  for (const b of document.querySelectorAll('#terminalPanel .term-quick button')) {
    b.addEventListener('click', () => {
      const side = b.closest('.term-quick').dataset.side;
      send(side, b.dataset.cmd.replace(/\\r/g, '\r'));
      $(side === 'left' ? 'termLeft' : 'termRight').focus();
    });
  }
  $('termLogBox').addEventListener('toggle', () => { if ($('termLogBox').open) { $('termLog').textContent = logText; $('termLog').scrollTop = $('termLog').scrollHeight; } });
  for (const id of ['termLeftRole', 'termRightRole']) $(id).addEventListener('change', () => syncLineControls(false));
  $('termStart').addEventListener('click', start);
  $('termStop').addEventListener('click', stop);
  setPowered(false);
}

init();
