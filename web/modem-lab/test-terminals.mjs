// The Terminals panel's line and engines, scripted: three calls on the same
// two engines (manual answer + far-end hang-up, auto-answer, no answer), with
// real-time pauses around +++ for the escape guard time, then a V.34 call on
// an impaired line (both loops at −46 dBm0 noise, 80 ms one-way delay).
//   node web/modem-lab/test-terminals.mjs
import assert from 'node:assert/strict';
import { createTerminalPair } from './dist/suite/terminal-pair.mjs';
const out = { left: '', right: '' };
const pair = await createTerminalPair({ env: { left: ['ME_V90_ROLE=analogue'], right: [] }, onOutput: (s, b) => { out[s] += new TextDecoder().decode(b); } });
const type = (s, t) => pair.write(s, new TextEncoder().encode(t));
const until = (pred, max) => { for (let i = 0; i < max && !pred(); i++) pair.tick(1); };
const wait = async ms => { const end = Date.now() + ms; while (Date.now() < end) { pair.tick(1); await new Promise(r => setTimeout(r, 20)); } };
const count = (s, re) => (out[s].match(re) || []).length;
// Call 1: V.34, manual answer, hang up from the right this time.
type('left', 'AT+MS=V34\r'); type('right', 'AT+MS=V34\r'); pair.tick(5);
type('left', 'ATD1\r'); until(() => /RING/.test(out.right), 100); type('right', 'ATA\r');
until(() => count('left', /CONNECT/g) === 1, 3000);
await wait(1200); type('right', '+++'); await wait(1300); type('right', 'ATH\r');
until(() => /NO CARRIER/.test(out.left), 300);
assert.equal(pair.line.state, 'idle'); assert.match(out.right, /CONNECT 33600/); assert.match(out.left, /NO CARRIER/);
console.log('PASS: V.34 call, answered with ATA, far end hangs up');
// Call 2: auto-answer on the right after one ring, V.90.
type('left', 'AT+MS=V90\r'); type('right', 'AT+MS=V90\rATS0=1\r'); pair.tick(10);
type('left', 'ATD2\r'); until(() => count('left', /CONNECT/g) === 2, 3000);
assert.match(out.left, /CONNECT 31200\s*$/); assert.match(out.right, /CONNECT 56000\s*$/);
console.log('PASS: V.90 call on the same engines, auto-answered by ATS0=1');
await wait(1200); type('left', '+++'); await wait(1300); type('left', 'ATH\r'); until(() => count('right', /NO CARRIER/g) === 1, 300);
// Call 3: nobody answers.
type('right', 'ATS0=0\r'); pair.tick(5);
type('left', 'ATD3\r'); until(() => pair.line.state === 'ringing', 50); until(() => pair.line.state === 'idle', 4000);
pair.tick(20);
assert.equal(count('right', /RING/g) - 2, 10); assert.match(out.left, /NO CARRIER\s*$/);
console.log('PASS: unanswered call rings 10 times, caller gets NO CARRIER');
pair.close();
// Call 4: a fresh pair on a noisy (noiseDb 30 = −46 dBm0), delayed line;
// V.34 steps down from 33600.
const noisy = { left: '', right: '' };
const pair2 = await createTerminalPair({
  line: { delayMs: 80, left: { noiseDb: 30 }, right: { noiseDb: 30 } },
  onOutput: (s, b) => { noisy[s] += new TextDecoder().decode(b); } });
const type2 = (s, t) => pair2.write(s, new TextEncoder().encode(t));
type2('left', 'AT+MS=V34\r'); type2('right', 'AT+MS=V34\rATS0=1\r'); pair2.tick(5);
type2('left', 'ATD4\r');
for (let i = 0; i < 4000 && !(/CONNECT/.test(noisy.left) && /CONNECT/.test(noisy.right)); i++) pair2.tick(1);
assert.match(noisy.left, /CONNECT 28800/); assert.match(noisy.right, /CONNECT 26400/);
type2('left', 'left to right over noise\r'); type2('right', 'right to left over noise\r');
for (let i = 0; i < 500 && !(/left to right/.test(noisy.right) && /right to left/.test(noisy.left)); i++) pair2.tick(1);
assert.match(noisy.right, /left to right over noise/); assert.match(noisy.left, /right to left over noise/);
console.log('PASS: V.34 at −46 dBm0 noise, 80 ms: CONNECT 28800 / 26400, data both ways');
pair2.close();
