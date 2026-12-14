// Node host test for the JS-backend build (src/builderbadger/wasm/js_bindings.nim).
//
// Build first:
//   nim c --backend:js --path:src --outdir:build/agent-wasm-js \
//     src/builderbadger/wasm/js_bindings.nim
// Run:
//   node tools/wasm_js_host_test.js [path/to/js_bindings.js]
//
// Covers spec, session lifecycle, eval, assembly solve and inspect through
// globalThis.DrawingbadgerWasm. Boolean ops are not asserted here: the
// kernel's boolean assembly diverges under the JS backend (see the
// js_bindings module header); the C-ABI wasm build is the supported route
// for boolean-heavy work.

'use strict';
const assert = require('assert');
const path = process.argv[2] || 'build/agent-wasm-js/js_bindings.js';
const W = require(require('path').resolve(path));

function result() {
  return {
    err: !!W.drawingbadger_result_is_err(),
    text: W.drawingbadger_result_string(),
  };
}

let n = W.drawingbadger_spec(0, 0);
let r = result();
assert(!r.err && n === r.text.length, 'drawingbadger_spec');
assert(r.text.startsWith('Drawingbadger-Pipe'), 'spec head: ' + r.text.slice(0, 30));

const id = W.drawingbadger_session_new();
assert(id === 1, 'first session id is 1, got ' + id);

n = W.drawingbadger_session_eval(
  id, 'a = box(1,1,1)\nb = box(1,1,1) | translate(0.5,0,0)\n', 0, 0);
r = result();
assert(!r.err, 'eval failed: ' + r.text.slice(0, 200));
assert(r.text.includes('(vol=1.000)'), 'eval volume: ' + r.text.slice(0, 200));

n = W.drawingbadger_session_solve(id, '["a"]', 0.0, 0);
r = result();
assert(!r.err && r.text.includes('solve: converged=true'),
  'session solve: ' + r.text.slice(0, 200));

n = W.drawingbadger_session_inspect(id);
r = result();
assert(!r.err, 'inspect failed: ' + r.text.slice(0, 200));
const obs = JSON.parse(r.text);
assert(Math.abs(obs.parts.b.bbox_min[0] - 0.5) < 1e-6,
  'b separated to x>=0.5, got ' + obs.parts.b.bbox_min[0]);

W.drawingbadger_session_free(id);
console.log('JS HOST FLOW OK');
