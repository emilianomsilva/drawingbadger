// Node host smoke test for build/drawingbadger.wasm (drawingbadger-wasm reactor module).
//
// Usage: node tools/wasm_host_test.js [path-to-drawingbadger.wasm]
//
// The module is a WASI reactor (--no-entry, no _start): instantiate with
// wasi_snapshot_preview1 imports, call _initialize() (libc ctors) then
// NimMain() (Nim runtime init), then drive the drawingbadger_* C ABI exactly as
// the Rust module's host would: alloc -> write bytes -> call -> read the
// result buffer via drawingbadger_result_ptr/len/is_err -> dealloc.

const fs = require('fs');

const path = process.argv[2] || 'build/drawingbadger.wasm';

function assert(cond, msg) {
  if (!cond) { console.error('FAIL:', msg); process.exit(1); }
}

(async () => {
  const mod = await WebAssembly.compile(fs.readFileSync(path));
  let ex;
  const u8 = () => new Uint8Array(ex.memory.buffer);
  const dv = () => new DataView(ex.memory.buffer);
  const NOSYS = 52; // __WASI_ERRNO_NOSYS
  function w32(p, v) { dv().setUint32(p, v, true); }
  function w64(p, v) {
    const n = typeof v === 'bigint' ? Number(v) : v;
    dv().setUint32(p, n >>> 0, true);
    dv().setUint32(p + 4, Math.floor(n / 4294967296), true);
  }
  // Minimal wasi_snapshot_preview1 surface: clock/env/fd basics succeed,
  // everything else reports NOSYS (the module is filesystem-sandboxed).
  const impl = {
    clock_time_get: (id, prec, p) => { w64(p, Date.now() * 1000000); return 0; },
    clock_res_get: (id, p) => { w64(p, 1); return 0; },
    args_sizes_get: (a, b) => { w32(a, 0); w32(b, 0); return 0; },
    args_get: () => 0,
    environ_sizes_get: (a, b) => { w32(a, 0); w32(b, 0); return 0; },
    environ_get: () => 0,
    fd_write: (fd, iovs, len, out) => {
      let total = 0; const parts = [];
      for (let i = 0; i < len; i++) {
        const bp = dv().getUint32(iovs + i * 8, true);
        const bl = dv().getUint32(iovs + i * 8 + 4, true);
        parts.push(Buffer.from(u8().subarray(bp, bp + bl)));
        total += bl;
      }
      const buf = Buffer.concat(parts);
      if (fd === 1) process.stdout.write(buf);
      else if (fd === 2) process.stderr.write(buf);
      w32(out, total); return 0;
    },
    fd_read: (fd, iovs, len, out) => { w32(out, 0); return 0; },
    fd_close: () => 0,
    fd_seek: (fd, off, whence, p) => { w64(p, 0); return 0; },
    fd_tell: (fd, p) => { w64(p, 0); return 0; },
    fd_fdstat_get: (fd, p) => { dv().setUint8(p, 2); return 0; },
    fd_fdstat_set_flags: () => 0,
    fd_fdstat_set_rights: () => 0,
    fd_prestat_get: () => 8, // BADF: no preopened directories
    fd_prestat_dir_name: () => 8,
    fd_advise: () => 0, fd_allocate: () => 0, fd_datasync: () => 0, fd_sync: () => 0,
    fd_filestat_set_size: () => 0, fd_filestat_set_times: () => 0,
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

  const enc = new TextEncoder(), dec = new TextDecoder();
  function putStr(s) {
    const b = enc.encode(s);
    const p = ex.drawingbadger_alloc(b.length);
    new Uint8Array(ex.memory.buffer).set(b, p);
    return [p, b.length];
  }
  function result() {
    const p = ex.drawingbadger_result_ptr(), l = ex.drawingbadger_result_len();
    return {
      err: !!ex.drawingbadger_result_is_err(),
      text: dec.decode(new Uint8Array(ex.memory.buffer).subarray(p, p + l)),
    };
  }

  // Spec text over the C ABI.
  let n = ex.drawingbadger_spec(0, 0);
  let r = result();
  assert(!r.err && n === r.text.length, 'drawingbadger_spec');
  assert(r.text.startsWith('Drawingbadger-Pipe'), 'spec head: ' + r.text.slice(0, 30));

  // Session lifecycle + eval + inspect + export.
  const id = ex.drawingbadger_session_new();
  assert(id === 1, 'first session id is 1, got ' + id);
  const [cp, cl] = putStr('a = box(2,3,4)');
  n = ex.drawingbadger_session_eval(id, cp, cl, 0, 1);
  r = result();
  ex.drawingbadger_dealloc(cp, cl);
  assert(!r.err, 'eval failed: ' + r.text.slice(0, 120));
  assert(r.text.includes('(vol=24.000)'), 'eval volume: ' + r.text.slice(0, 120));

  n = ex.drawingbadger_session_inspect(id);
  r = result();
  assert(!r.err, 'inspect failed: ' + r.text.slice(0, 120));

  const [ep, el] = putStr('obj');
  const [pp, pl] = putStr('a');
  n = ex.drawingbadger_session_export(id, ep, el, pp, pl, 0);
  r = result();
  ex.drawingbadger_dealloc(ep, el);
  ex.drawingbadger_dealloc(pp, pl);
  assert(!r.err, 'export failed: ' + r.text.slice(0, 120));
  assert(r.text.startsWith('# Exported by drawingbadger-core'), 'obj head');

  // Assembly: separate an overlapping pair, then fuse a flush pair.
  const [ap, al] = putStr(
    'a = box(1,1,1)\nb = box(1,1,1) | translate(0.5,0,0)\n');
  n = ex.drawingbadger_session_eval(id, ap, al, 0, 1);
  r = result();
  ex.drawingbadger_dealloc(ap, al);
  assert(!r.err, 'assembly eval failed: ' + r.text.slice(0, 120));
  const [pp2, pl2] = putStr('["a"]');
  n = ex.drawingbadger_session_solve(id, pp2, pl2, 0.0, 0);
  r = result();
  ex.drawingbadger_dealloc(pp2, pl2);
  assert(!r.err && r.text.includes('solve: converged=true'),
    'session solve: ' + r.text.slice(0, 120));
  n = ex.drawingbadger_session_fuse(id);
  r = result();
  assert(!r.err && r.text.includes('fuse: components=1'),
    'session fuse: ' + r.text.slice(0, 120));

  // Error path: unknown session id reports through the result buffer.
  ex.drawingbadger_session_inspect(9999);
  r = result();
  assert(r.err && r.text === 'invalid session id 9999', 'bad-id error: ' + r.text);

  ex.drawingbadger_session_free(id);
  console.log('HOST FLOW OK');
})().catch(e => { console.error('FAIL', e); process.exit(1); });
