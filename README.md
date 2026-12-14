# builderbadger

Drawingbadger is a headless 3D polyhedral modeling engine for AI agents,
ported to Nim from the Rust reference tree under
[`references/sculta-main`](references/sculta-main), which stays untouched
and serves as the behavioral oracle.

Licensed under GPL-3.0-or-later, like the original.

## Status

All eight Rust crates are ported to Nim and covered by tests (74 test
files, 1,098 checks via `nimble test`). The differential parity harness
passes 31/31 fixtures against the Rust reference binary. The
`drawingbadger-wasm` artifact builds to `build/drawingbadger.wasm` via
`scripts/build_wasm.sh` (clang + wasm-ld + wasi-libc) and passes the
Node host test in `tools/wasm_host_test.js`.

| Drawingbadger crate | Nim location | Status |
|---|---|---|
| `drawingbadger-core` | `src/builderbadger/core/` | ported |
| `drawingbadger-lang` | `src/builderbadger/lang/` | ported |
| `drawingbadger-cli` | `src/drawingbadger.nim`, `src/builderbadger/cli/` | ported |
| `drawingbadger-mcp` | `src/drawingbadger_mcp.nim`, `src/builderbadger/mcp/` | ported |
| `drawingbadger-cad` | `src/builderbadger/cad/` | ported (STEP import complete) |
| `drawingbadger-print` | `src/drawingbadger_print.nim`, `src/builderbadger/print/` | ported |
| `drawingbadger-server` | `src/drawingbadger_server.nim`, `src/builderbadger/server/` | ported |
| `drawingbadger-wasm` | `src/builderbadger/wasm/` | ported; `.wasm` builds via `scripts/build_wasm.sh` |

Full module map, known residuals, and verification details:
[`docs/PORT_STATUS.md`](docs/PORT_STATUS.md).

## Layout

```
src/builderbadger/core/   geometry kernel
src/builderbadger/lang/   Drawingbadger-Pipe parser and evaluator
src/builderbadger/cli/    drawingbadger CLI surface (entry: src/drawingbadger.nim)
src/builderbadger/mcp/    MCP server surface (entry: src/drawingbadger_mcp.nim)
src/builderbadger/cad/    CAD surface: STEP import, CNC DFM, fits, params
src/builderbadger/print/  3D-print DFM, orientation, 3MF/STEP export
src/builderbadger/server/ HTTP server surface (entry: src/drawingbadger_server.nim)
src/builderbadger/bim/    BIM metadata interpretation + IFC4 export
src/builderbadger/wasm/   wasm C-ABI/JS bindings over lang+core sessions
tests/                    unit + differential tests
tools/parity.nim          reference-vs-candidate differential harness
references/sculta-main/   read-only Rust oracle
```

## Binaries

| Binary | Entry point | Purpose |
|---|---|---|
| `drawingbadger` | `src/drawingbadger.nim` | CLI: `eval` / `lint` / `render` / `draw` / `inspect` / `spec` for `.dbadger` scripts; exports GLB/OBJ/STL/3MF/STEP/BLEND and IFC (BIM) |
| `drawingbadger-mcp` | `src/drawingbadger_mcp.nim` | Stdio MCP server with `eval`, `inspect`, `tx`, `export` tools |
| `drawingbadger-print` | `src/drawingbadger_print.nim` | 3D-print DFM audit, orientation, `.3mf`/`.step` export; own `--mcp` mode |
| `drawingbadger-server` | `src/drawingbadger_server.nim` | HTTP service: `GET /health`, `GET /spec`, `POST /v1/eval`, `POST /v1/process` |
| `drawingbadger-cad` | `src/builderbadger/cad/cli.nim` | CAD CLI + MCP: STEP import, CNC DFM, ISO fits, parametric schemas, spatial probing |
| `drawingbadger.wasm` | `src/builderbadger/wasm/` | WebAssembly reactor module (C ABI, 31 `drawingbadger_*` exports); see below |

## BIM / IFC export

Tag parts with the `bim(...)` pipe op and export `.ifc` (IFC4, geometry in
millimetres, deterministic GUIDs and storey hierarchy):

```
units("mm")
parede = box(4000, 200, 2600) | bim(ifc="IfcWall", storey="Ground", material="Concrete")
```

```bash
drawingbadger eval --scene --out model.ifc model.dbadger
drawingbadger spec --topic bim   # full class/kwarg reference
```

Supported classes: IfcWall, IfcSlab, IfcColumn, IfcBeam, IfcDoor, IfcWindow,
IfcSpace, IfcFooting, IfcRoof, IfcCovering (untagged parts export as
IfcBuildingElementProxy). See `examples/residencia_pequena.dbadger` for a
complete small-house model. The MCP `export` tool accepts `.ifc` paths too.

Script files use the `.dbadger` extension; loaders also accept the legacy
`.sculta` spelling.

## Assembly: collision solving & fuse (opt-in)

Interpenetrating or merely touching parts are normal in masonry/BIM
plans (wall corners overlap, columns pierce walls). Two opt-in tools
resolve them; plain evaluation never moves or merges parts.

- `solve(pinned=[...], clearance=, seat=true, max_iter=,
  ignore_pairs=[[a, b]], parts=[...])` in a script, or
  `drawingbadger eval --fix-collisions [--seat-gaps] [--pinned a,b]
  [--solve-clearance L]`, translates parts/instances apart along the
  minimum translation vector until no pair interpenetrates. Pinned
  parts never move; free pairs split the move by inverse volume.
  Returns/reports convergence, per-part deltas and residual pairs —
  never a silent success.
- `fuse()` / `fuse(["w1", "w2"], name="wall")` in a script, or
  `--fuse-touching` at export time, boolean-unions connected components
  of interpenetrating or flush-touching (real coplanar area; edge
  touches excluded) parts into single solids. Only parts with equal
  BIM attributes and group fuse, so walls never merge into columns;
  `--fuse-touching` is skipped for `.ifc` exports. Placed instances
  participate: each fuses with instances of its own set, and a merged
  component becomes a normal part (a fused solid no longer shares the
  prototype).

Reports ride along as query notes in scripts, under `solve`/`fuse`
keys in `--json` output, and as appended lines in MCP `eval` and
`POST /v1/eval` results (`fix_collisions` / `seat_gaps` /
`fuse_touching` / `pinned` / `solve_clearance` parameters). The wasm C
ABI mirrors them as `drawingbadger_session_solve` /
`drawingbadger_session_fuse`. See `drawingbadger spec --topic assembly`
and `examples/paredes_solve_fuse.dbadger`.

## Environment variables

| Variable | Used by | Meaning |
|---|---|---|
| `DRAWINGBADGER_BIND` | server | Listen address (default `127.0.0.1:8080`); `--bind` wins |
| `DRAWINGBADGER_WORKERS` | server | Worker count, clamped 1..64 (default: parallelism clamped 1..8); `--workers` wins |
| `DRAWINGBADGER_MCP_ROOT` | mcp, print `--mcp` | Colon-separated filesystem roots scripts may read (also `--root`) |
| `DRAWINGBADGER_MCP_LOG` | mcp | Journal log file path for the MCP session |

## Build and test

```bash
nimble test          # unit + differential test suite (74 files, 1098 checks)
nimble parity        # run the corpus through ref and candidate binaries
nimble release       # optimized binaries into build/release/
```

The parity harness needs the Rust reference binary:

```bash
cd references/sculta-main && cargo build --release
```

Then, from the project root:

```bash
nim c -r tools/parity.nim                      # self-check: ref vs ref
nim c -r tools/parity.nim --candidate=build/drawingbadger
```

Build any of the five binaries the same way, e.g.
`nim c --path:src --outdir:build -o:build/drawingbadger src/drawingbadger.nim`
(replace `drawingbadger`/`src/drawingbadger.nim` with `drawingbadger-mcp`/`src/drawingbadger_mcp.nim`,
`drawingbadger-print`/`src/drawingbadger_print.nim`,
`drawingbadger-server`/`src/drawingbadger_server.nim`, or `drawingbadger-cad` with
`src/builderbadger/cad/cli.nim`).

### Release builds

`nimble release` runs `scripts/build_release.sh`: all five binaries into
`build/release/` with `-d:release --opt:speed`, stripped at link time
(development and test builds keep Nim's debug profile on purpose).
Set `RELEASE_LTO=1` for a clang+LTO build. Sizes and timings against the
Rust reference are recorded in `docs/PORT_STATUS.md`.

### WebAssembly artifact

```bash
sudo apt-get install -y clang-19 lld-19 wasi-libc libclang-rt-19-dev-wasm32
bash scripts/build_wasm.sh        # writes build/drawingbadger.wasm
node tools/wasm_host_test.js build/drawingbadger.wasm
```

The module is a WASI reactor: instantiate with `wasi_snapshot_preview1`
imports, call `_initialize()` then `NimMain()` once, then drive the
`drawingbadger_*` C ABI. It is built with `--mm:none` (see
`docs/PORT_STATUS.md` for why, and the per-instance leak trade-off);
hosts should instantiate a fresh module per long-lived session batch.
Non-system toolchains can be pointed at via the `CLANG`,
`WASI_SYSROOT`, and `CLANG_RESOURCE_DIR` environment variables
documented in the script header.

## Porting policy

- Strict Nim profile in `config.nims`: ORC memory management, style checks as
  errors, every compiler warning promoted to an error (`tstrict_warnings`
  keeps the list in sync with `nim --warnings:list`), no unsafe escape
  hatches outside explicit FFI modules.
- The Rust binary is the oracle. Every ported module gets tests, and every
  surface gets a parity check before it is considered done.
- Numeric parity is semantic, not byte-identical: the harness compares JSON
  fields with a relative tolerance and normalizes timing text. Brand
  strings (binary name, version, GLB generator) intentionally differ
  from the Rust reference after the rename and are normalized away in
  differential tests; geometry and behavior remain byte-identical
  (renders, 3MF entries, GLB binary chunks).
