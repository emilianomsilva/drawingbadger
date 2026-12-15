# Port status

Status of the Nim port of `references/sculta-main/` (GPL-3.0-or-later).
Verified with the test suites listed at the bottom.

## Crate summary

| Drawingbadger crate (Nim) | Nim location | Status |
|---|---|---|
| `drawingbadger-core` | `src/builderbadger/core/` | ported (incl. BVH-localized boolean fast path, incremental `certify_from_operand` prover, batch spatial clustering) |
| `drawingbadger-lang` | `src/builderbadger/lang/` | ported (incl. `text3d`) |
| `drawingbadger-cli` | `src/drawingbadger.nim`, `src/builderbadger/cli/` | ported; 31/31 parity fixtures, with and without `--ignore-text` |
| `drawingbadger-mcp` | `src/drawingbadger_mcp.nim`, `src/builderbadger/mcp/` | ported; differential transcripts match after brand-string normalization (timing also normalized) |
| `drawingbadger-cad` | `src/builderbadger/cad/` | ported; STEP import complete |
| `drawingbadger-print` | `src/drawingbadger_print.nim`, `src/builderbadger/print/` | ported; exports match the Rust oracle (GLB/STEP differ only in brand strings); MCP is the binary's own `--mcp` mode, as in Rust |
| `drawingbadger-server` | `src/drawingbadger_server.nim`, `src/builderbadger/server/` | ported; handler/transport differentials match the Rust oracle |
| `drawingbadger-wasm` | `src/builderbadger/wasm/` | ported; `.wasm` artifact builds via `scripts/build_wasm.sh` (clang + wasm-ld + wasi-libc) and passes the Node host test (`tools/wasm_host_test.js`); the 29 Rust-oracle exports are unchanged, plus the assembly additions `drawingbadger_session_solve`/`drawingbadger_session_fuse` (31 total, covered by `twasm_bindings`) |

## BIM module (post-parity addition)

`src/builderbadger/bim/` is new functionality beyond the Rust port: it
interprets generic per-part attributes (set with the `bim(...)` pipe op,
stored by the language layer) and exports IFC4 files. The core B-rep
kernel and its AP214 STEP exporter are untouched; the bim package only
reads finished meshes.

- Classes: IfcWall, IfcSlab, IfcColumn, IfcBeam, IfcDoor, IfcWindow,
  IfcSpace, IfcFooting, IfcRoof, IfcCovering; untagged parts export as
  IfcBuildingElementProxy.
- Geometry: IfcFacetedBrep per element in absolute coordinates (mm),
  deterministic GUIDs from hierarchy-path hashes, IfcMaterial associations
  and basic Pset_*Common properties (LoadBearing, IsExternal, FireRating)
  when set. User labels keep their original language (IFC `\X2\` escaping).
- Surfaces: CLI `--out *.ifc` (single-part and `--scene`) and the MCP
  `export` tool; `spec --topic bim` / MCP `inspect(topic="bim")` document
  the metadata syntax. Worked example: `examples/residencia_pequena.dbadger`.
- Script files use the `.dbadger` extension (loaders also accept legacy
  `.sculta`).

## Module notes

- `math.rs` → `core/vecmath.nim` (renamed so it does not shadow `std/math`).
  Also home of `rustExp`/`rustF32` float formatting and the shared
  `sortByU64Key` ipnsort replica (Rust 1.96 `sort_unstable_by_key` tie order).
- `export.rs` → `core/exporters.nim`; `import.rs` → `core/importers.nim`
  (`export`/`import` are Nim keywords).
- `boolean.rs` → `core/boolean.nim`: global and BVH-localized paths,
  assembly, repair passes, splice proofs, `certifyFromOperand`,
  `booleanOp`/`booleanBatch` with spatial clustering. The owned-splice
  variant is output-identical but slower on huge localized cases (perf only).
- `simd.rs` is scalar-only in Nim (same IEEE values, NaN-lane semantics
  matching `f32::min/max`, no vector intrinsics).
- `drawingbadger-cad` bridges core pieces through public core APIs
  (`core/scene.nim`, `core/features.nim`, `core/fs_roots.nim`) and reports
  unsupported exports through `CadExportError`.
- Serde-faithful JSON text (sorted keys, Ryu floats, parse-error columns)
  lives in `mcp/jsoncodec.nim` and is reused by cad/print/server surfaces.
- `drawingbadger-wasm`: built with clang `--target=wasm32-wasi` (Nim 2.4.2 has
  no `wasm32` OS target, so `--cpu:wasm32 --os:linux` plus passC/passL
  sysroot flags drive the C backend; see `scripts/build_wasm.sh`). The
  module is a reactor (`--no-entry`, `crt1-reactor.o`): hosts call
  `_initialize()` then `NimMain()`. It compiles with `--mm:none` (the
  `NIM_MM` override exists for experiments): measured with
  `tools/wasm_leak_probe.js`, no Nim 2.4 MM is bounded under
  wasm32-wasi — none grows ~0.5 MB/eval and traps after ~36
  same-session evals, regions grows unboundedly (2.8 GB at 1,000
  evals), markAndSweep traps within 25 evals, refc crashes in GC, and
  ORC corrupts its heap under wasi-libc emulated-mman — so hosts
  should instantiate a fresh module per small batch.
  The JS backend (`src/builderbadger/wasm/js_bindings.nim`) also compiles
  the full engine now (the Blender bridge's `osproc` use is isolated
  behind `when not defined(js)`); eval/inspect/solve/export run under
  Node (`tools/wasm_js_host_test.js`), but boolean assembly diverges
  under `--backend:js`, so the C-ABI build remains the supported route
  for boolean-heavy work.

## Assembly module (post-parity addition)

`src/builderbadger/core/assembly.nim` adds opt-in collision solving and
touching-parts fuse on top of `spatial.nim` contact classification:
rich contact info (penetration depth, MTV, coplanar contact area), a
translation-only Gauss-Seidel solver (`solve()` pipe op, CLI
`--fix-collisions`, MCP `fix_collisions`/`seat_gaps`/`pinned`/
`solve_clearance` eval params, `POST /v1/eval` fields,
`drawingbadger_session_solve`) and boolean-union fuse of
touching/interpenetrating parts and placed instances gated by equal
BIM attrs + group (`fuse()` pipe op, CLI `--fuse-touching`, MCP
`fuse_touching`, `POST /v1/eval`, `drawingbadger_session_fuse`);
instance components materialise as parts because a fused solid no
longer shares the prototype. The MTV search is tolerance-free: it
bisects until adjacent doubles against an exact surface-crossing
predicate, so the reported move separates any real overlap while exact
flush contact stays separated. Default evaluation is unchanged; the
Rust parity corpus is unaffected because every entry point is opt-in.
See the README "Assembly" section and
`examples/paredes_solve_fuse.dbadger`.

## Known residuals

1. Wasm builds use `--mm:none`: no Nim 2.4 memory manager is bounded
   under wasm32-wasi (see `tools/wasm_leak_probe.js` findings in the
   module notes), so hosts instantiate a fresh module per small batch.
   The JS backend compiles and runs eval/inspect/solve, but boolean
   assembly diverges there (u64 edge keys / table iteration order under
   `--backend:js`); the C-ABI build is the supported route.
2. Owned boolean splice is perf-only slower than the borrowed finisher
   used in production (undo-token bookkeeping: full vertex copy plus
   saved patch faces per call); kept-face construction was optimized
   2026-12-14 (field-wise in borrowed, move-based loop in owned;
   huge localized eval 37.8 ms -> 35.2 ms, outputs unchanged).
3. `makeGear` lives in `core/curves.nim` rather than `primitives.nim`
   (dependency cycle; cosmetic). Moving it (with `makeExtrude2dWithHoles`
   and helpers) was attempted 2026-12-14 both into `primitives.nim` and
   into a dedicated `polygon2d.nim`: native behavior was identical,
   but the wasm (`--mm:none`) build's heap corruption rate rose
   measurably (host flow 8/10 vs 10/10 without the move, bisect-verified
   with fresh nimcaches). Revisit when a bounded wasm MM exists.
4. Legacy-compatibility spellings are kept in code on purpose: pre-rename
   GLB generator/yup detection (`core/importers.nim`), acceptance of the
   legacy `.sculta` script extension alongside `.dbadger`
   (`cad/loader.nim`, `print/lib.nim`), the Rust-generated STEP fixtures
   (`cad/fixtures/*.step`), and the oracle corpus path/extension in
   `tools/parity.nim`. Everything else is brand-free; differential tests
   normalize brand strings when comparing against the Rust oracle.

## Binary size and runtime (measured)

Release builds (`nimble release`: `-d:release --opt:speed`, bounds and
overflow checks off, clang LTO by default, stripped) vs the locally
built Rust oracle binaries. Sizes from `stat` on 2026-12-14:

| Binary | Nim release | Rust oracle |
|---|---|---|
| `drawingbadger` | 3,620,832 B | 3,334,584 B |
| `drawingbadger-mcp` | 3,628,920 B | 3,395,960 B |
| `drawingbadger-print` | 3,862,944 B | 3,740,600 B |
| `drawingbadger-server` | 3,465,000 B | 3,260,632 B |
| `drawingbadger-cad` | 3,776,936 B | 3,638,328 B |

Timings (`python3 tools/bench.py <binary> 5`, medians, i7-4500U,
2026-12-14). The residence workloads use `bim(...)` ops the older
oracle build predates, so only the kernel rows have a Rust column:

| Workload | Nim release | Rust |
|---|---|---|
| `--version` | 1 ms | 1 ms |
| residence `eval --scene` GLB | 5 ms | — |
| residence `eval --render` 900×900 iso | 17 ms | — |
| kernel boolean chain `eval` | 82 ms | 125 ms |
| kernel `eval --render` 900×900 iso | 116 ms | 208 ms |

Rendered PNGs are byte-identical between the two (same md5:
kernel-render `9d412a58…`, residence-render `f5c9aa50…`); GLB/STEP
exports differ only in brand strings (generator / FILE_NAME). With
the pre-LTO flags (`-d:release --opt:speed` only) the same workloads
measured residence-render 56 ms and kernel-eval 132 ms (≈ the Rust
oracle), so the release-flag change — not kernel rewrites — accounts
for the current lead. `-march=x86-64-v3` measured no further gain.
Development/test builds keep Nim's debug profile on purpose.

## Verification

- `nimble test` runs every `tests/t*.nim` file as its own binary:
  **75 files, 1,113 checks, all passing** — core 421 (incl. legacy
  suites and the new `tcore_assembly`), lang 157 (incl.
  `tlang_solve_fuse`), cli 82, mcp 84, server 46 (all include the new
  assembly-flag checks), strict 2 (the new `tstrict_warnings` warning
  gate), wasm 40 (solve/fuse over native and C-ABI pointers), cad 169,
  bim 33 and print 79.
- `nimble smoke` runs the aggregate suite (`tests/all_tests.nim`, 17
  suites / 310 checks).
- `nimble parity` runs the differential harness against the Rust
  reference: **31/31 fixtures pass**, with and without `--ignore-text`.
  The oracle (`references/sculta-main`) is a vendored, locally renamed
  tree kept out of git, so parity and the MCP differential suites run
  locally; in CI they skip cleanly (the upstream `wrong-nebula/sculta`
  v0.4.6 tag is a different tree — measured 20/31 with topology
  divergences). Push CI (`.github/workflows/ci.yml`) runs the full
  suite minus oracle differentials, the LTO release build, and the
  wasm C-ABI + JS Node host tests.
- Differential probes vs locally built Rust binaries: boolean/batch/
  decimate fuzz, GLB/STEP identity across shapes modulo brand strings,
  print exports (3MF entries identical; GLB/STEP brand-only diffs),
  server handler/transport matrices, MCP float-echo sweep and
  transcript comparison (brand-normalized).
- Live smokes: all five binaries (`drawingbadger`, `drawingbadger-mcp`,
  `drawingbadger-print`, `drawingbadger-server`, `drawingbadger-cad`) build clean under the
  strict profile and answer real requests (eval, MCP initialize/tools/
  eval interactively, HTTP `/health` + `/v1/eval`).
- Wasm: `scripts/build_wasm.sh` produces `build/drawingbadger.wasm`
  (31 `drawingbadger_*` exports, incl. session solve/fuse); `node
  tools/wasm_host_test.js build/drawingbadger.wasm` drives the full
  alloc/session/eval/inspect/export flow through the C ABI. Re-verified
  2026-12-14 with a wasi-sdk 24 tarball (clang 18.1.2 + wasm-ld) via the
  `CLANG`/`WASI_SYSROOT` overrides; the artifact itself is gitignored.
