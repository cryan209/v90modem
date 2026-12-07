// The Terminals panel's line and engines, scripted: three calls on the same
// two engines (manual answer + far-end hang-up, auto-answer, no answer), with
// real-time pauses around +++ for the escape guard time.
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
