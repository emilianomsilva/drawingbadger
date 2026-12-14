// Leak probe for build/drawingbadger.wasm: one module instance, repeated
// evals via a fresh alloc+eval+dealloc per iteration on a single
// long-lived session. Reports wasm memory growth per iteration.
//
// Usage: node tools/wasm_leak_probe.js [path-to-wasm] [iterations] [fresh]
//   fresh = create+free a session per iteration instead of reusing one.
//
// Findings (2026-12-14, wasi-sdk 24 / clang 18.1.2, Nim 2.4.2):
// - --mm:none (default): wasm memory grows ~0.5 MB/eval and the module
//   traps (memory access out of bounds in genericAssignAux) after ~36
//   same-session evals of a 3-part script.
// - --mm:regions: no trap, but memory grows unboundedly (2.8 GB after
//   1,000 evals; arena doubling plateaus then linear growth).
// - --mm:markAndSweep: traps within the first 25 evals.
// - --mm:refc: GC crashes in forAllChildren during the host flow.
// - --mm:orc: heap corruption in addToSharedFreeListBigChunks (older
//   finding, see build_wasm.sh header).
// No Nim 2.4 memory manager gives bounded memory under wasm32-wasi
// today; hosts must keep batches per module instance small (the host
// test flow of a few evals per instance is the verified shape).
'use strict';
const fs = require('fs');
(async () => {
  const mod = await WebAssembly.compile(fs.readFileSync(process.argv[2] || 'build/drawingbadger.wasm'));
  let ex;
  const u8 = () => new Uint8Array(ex.memory.buffer);
  const dv = () => new DataView(ex.memory.buffer);
  const NOSYS = 52;
  function w32(p, v) { dv().setUint32(p, v, true); }
  function w64(p, v) { const n = typeof v === 'bigint' ? Number(v) : v; dv().setUint32(p, n >>> 0, true); dv().setUint32(p + 4, Math.floor(n / 4294967296), true); }
  const impl = {
    clock_time_get: (id, prec, p) => { w64(p, Date.now() * 1000000); return 0; },
    clock_res_get: (id, p) => { w64(p, 1); return 0; },
    args_sizes_get: (a, b) => { w32(a, 0); w32(b, 0); return 0; },
    args_get: () => 0,
    environ_sizes_get: (a, b) => { w32(a, 0); w32(b, 0); return 0; },
    environ_get: () => 0,
    fd_write: (fd, iovs, len, out) => {
      let total = 0;
      for (let i = 0; i < len; i++) {
        const bp = dv().getUint32(iovs + i * 8, true);
        const bl = dv().getUint32(iovs + i * 8 + 4, true);
        total += bl;
      }
      w32(out, total); return 0;
    },
    fd_read: (fd, iovs, len, out) => { w32(out, 0); return 0; },
    fd_close: () => 0,
    fd_seek: (fd, off, whence, p) => { w64(p, 0); return 0; },
    fd_tell: (fd, p) => { w64(p, 0); return 0; },
    fd_fdstat_get: (fd, p) => { dv().setUint8(p, 2); return 0; },
    fd_fdstat_set_flags: () => 0,
    fd_fdstat_set_rights: () => 0,
    fd_prestat_get: () => 8,
    fd_prestat_dir_name: () => 8,
    fd_advise: () => 0, fd_allocate: () => 0, fd_datasync: () => 0, fd_sync: () => 0,
    proc_exit: (code) => { throw new Error('proc_exit(' + code + ')'); },
    sched_yield: () => 0,
    random_get: (p, len) => { u8().set(require('crypto').randomBytes(len), p); return 0; },
    poll_oneoff: (a, b, c, d) => { w32(d, 0); return 0; },
  };
  const imports = {};
  for (const im of WebAssembly.Module.imports(mod)) {
    imports[im.module] = imports[im.module] || {};
    imports[im.module][im.name] = impl[im.name] || (() => NOSYS);
  }
  const inst = await WebAssembly.instantiate(mod, imports);
  ex = inst.exports;
  ex._initialize();
  ex.NimMain();
  const enc = new TextEncoder();
  function putStr(s) {
    const b = enc.encode(s);
    const p = ex.drawingbadger_alloc(b.length);
    new Uint8Array(ex.memory.buffer).set(b, p);
    return [p, b.length];
  }
  const id = ex.drawingbadger_session_new();
  const code = 'a = box(1,1,1)\nb = box(1,1,1) | translate(0.5,0,0)\nc = box(2,1,1) | translate(3,0,0)\n';
  const N = parseInt(process.argv[3] || '200', 10);
  for (let i = 0; i <= N; i++) {
    if (i % 25 === 0) {
      const mu = process.memoryUsage();
      console.log(`iter=${i} wasmMB=${(ex.memory.buffer.byteLength / 1048576).toFixed(1)} heapMB=${(mu.heapUsed / 1048576).toFixed(1)} rssMB=${(mu.rss / 1048576).toFixed(1)}`);
    }
    if (i === N) break;
    const [cp, cl] = putStr(code);
    const sid = process.argv[4] === 'fresh' ? ex.drawingbadger_session_new() : id;
    ex.drawingbadger_session_eval(sid, cp, cl, 0, 0);
    if (!!ex.drawingbadger_result_is_err()) { console.log('eval failed at', i); break; }
    ex.drawingbadger_dealloc(cp, cl);
    if (process.argv[4] === 'fresh') ex.drawingbadger_session_free(sid);
  }
  console.log('done');
})().catch(e => { console.error('FAIL', e && e.message); process.exit(1); });
