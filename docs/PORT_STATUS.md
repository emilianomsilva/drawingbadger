# Port status

Status of the Nim port of `references/sculta-main/` (GPL-3.0-or-later).
Verified with the test suites listed at the bottom.

## Crate summary

| Rust crate | Nim location | Status |
|---|---|---|
| `sculta-core` | `src/builderbadger/core/` | ported (incl. BVH-localized boolean fast path, incremental `certify_from_operand` prover, batch spatial clustering) |
| `sculta-lang` | `src/builderbadger/lang/` | ported (incl. `text3d`) |
| `sculta-cli` | `src/sculta.nim`, `src/builderbadger/cli/` | ported; 31/31 parity fixtures, with and without `--ignore-text` |
| `sculta-mcp` | `src/sculta_mcp.nim`, `src/builderbadger/mcp/` | ported; differential transcripts byte-identical (timing normalized) |
| `sculta-cad` | `src/builderbadger/cad/` | ported; STEP import complete |
| `sculta-print` | `src/sculta_print.nim`, `src/builderbadger/print/` | ported; GLB/STEP/3MF exports byte-identical on differential probes; MCP is the binary's own `--mcp` mode, as in Rust |
| `sculta-server` | `src/sculta_server.nim`, `src/builderbadger/server/` | ported; handler/transport differentials match the Rust oracle |
| `sculta-wasm` | `src/builderbadger/wasm/` | logic ported and natively verified (29/29 exports, C ABI host-tested); `.wasm` artifact blocked by toolchain (below) |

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
- `sculta-cad` bridges core pieces through public core APIs
  (`core/scene.nim`, `core/features.nim`, `core/fs_roots.nim`) and reports
  unsupported exports through `CadExportError`.
- Serde-faithful JSON text (sorted keys, Ryu floats, parse-error columns)
  lives in `mcp/jsoncodec.nim` and is reused by cad/print/server surfaces.
- `sculta-wasm`: Nim 2.4.2 has no `wasm32` OS target and this environment
  has no clang/emscripten/wasi-sdk, so no `.wasm` artifact can be built
  here. The JS backend works mechanically but the full engine currently
  hits stdlib limits via core (`osproc` under the JS backend). The C-ABI
  bindings (`wasm_bindings.nim`) need no changes once a wasm toolchain
  exists; `nim c --cc:clang --cpu:wasm32` is the intended command.

## Known residuals

1. Wasm artifact unavailable (toolchain, above). Native module and both
   binding layers are tested and ready.
2. Owned boolean splice is perf-only slower (see module notes).
3. `makeGear` lives in `core/curves.nim` rather than `primitives.nim`
   (dependency cycle; cosmetic).
4. Server uses a fork worker pool (core render state is not thread-safe):
   observable queue/503 semantics match, but after SIGTERM an in-flight
   forked worker may finish its current connection (≤15 s) where Rust
   threads die with the process.
5. cad CLI `--size` values above `i64::MAX` are usage errors (a Nim `int`
   render size cannot represent them); the u64 parsers accept the full
   range elsewhere.

## Verification

- `nimble test` runs every `tests/t*.nim` file as its own binary:
  **69 files, 1,010 checks, all passing** — core 397 (incl. legacy
  suites), lang 124, cli 79, mcp 82, cad 168, print 78, server 44,
  wasm 38.
- `nimble smoke` runs the fast aggregate suite (`tests/all_tests.nim`).
- `nimble parity` runs the differential harness against the Rust
  reference: **31/31 fixtures pass**, with and without `--ignore-text`.
- Differential probes vs locally built Rust binaries: boolean/batch/
  decimate fuzz, GLB/STEP byte-identity across shapes, print exports
  (GLB/STEP/3MF byte-identical), server handler/transport matrices,
  MCP float-echo sweep and transcript comparison.
- Live smokes: all five binaries (`sculta`, `sculta-mcp`,
  `sculta-print`, `sculta-server`, `sculta-cad`) build clean under the
  strict profile and answer real requests (eval, MCP initialize/tools/
  eval interactively, HTTP `/health` + `/v1/eval`).
