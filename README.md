# builderbadger

Drawingbadger is a headless 3D polyhedral modeling engine for AI agents,
ported to Nim from the Rust reference tree under
[`references/sculta-main`](references/sculta-main), which stays untouched
and serves as the behavioral oracle.

Licensed under GPL-3.0-or-later, like the original.

## Status

All eight Rust crates are ported to Nim and covered by tests (69 test
files, 1,010 checks via `nimble test`). The differential parity harness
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
src/builderbadger/wasm/   wasm C-ABI/JS bindings over lang+core sessions
tests/                    unit + differential tests
tools/parity.nim          reference-vs-candidate differential harness
references/sculta-main/   read-only Rust oracle
```

## Build and test

```bash
nimble test          # unit + differential test suite (69 files, 1010 checks)
nimble parity        # run the corpus through ref and candidate binaries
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

## Porting policy

- Strict Nim profile in `config.nims`: ORC memory management, style checks as
  errors, selected warnings promoted to errors, no unsafe escape hatches
  outside explicit FFI modules.
- The Rust binary is the oracle. Every ported module gets tests, and every
  surface gets a parity check before it is considered done.
- Numeric parity is semantic, not byte-identical: the harness compares JSON
  fields with a relative tolerance and normalizes timing text. Brand
  strings (binary name, version, GLB generator) intentionally differ
  from the Rust reference after the rename and are normalized away in
  differential tests; geometry and behavior remain byte-identical
  (renders, 3MF entries, GLB binary chunks).
