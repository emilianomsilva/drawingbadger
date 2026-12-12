# builderbadger

Nim port of [Sculta](references/sculta-main), a headless 3D polyhedral
modeling engine for AI agents. The Rust tree under `references/sculta-main/`
stays untouched and serves as the behavioral oracle.

Licensed under GPL-3.0-or-later, like the original.

## Status

All eight Rust crates are ported to Nim and covered by tests (69 test
files, 1,010 checks via `nimble test`). The differential parity harness
passes 31/31 fixtures against the Rust reference binary. The one
exception is the `sculta-wasm` `.wasm` artifact, which the local Nim
toolchain cannot build yet (no wasm32 target or clang/emscripten
installed); its logic and C-ABI bindings are ported and natively tested.

| Rust crate | Nim location | Status |
|---|---|---|
| `sculta-core` | `src/builderbadger/core/` | ported |
| `sculta-lang` | `src/builderbadger/lang/` | ported |
| `sculta-cli` | `src/sculta.nim`, `src/builderbadger/cli/` | ported |
| `sculta-mcp` | `src/sculta_mcp.nim`, `src/builderbadger/mcp/` | ported |
| `sculta-cad` | `src/builderbadger/cad/` | ported (STEP import complete) |
| `sculta-print` | `src/sculta_print.nim`, `src/builderbadger/print/` | ported |
| `sculta-server` | `src/sculta_server.nim`, `src/builderbadger/server/` | ported |
| `sculta-wasm` | `src/builderbadger/wasm/` | ported; wasm artifact toolchain-blocked |

Full module map, known residuals, and verification details:
[`docs/PORT_STATUS.md`](docs/PORT_STATUS.md).

## Layout

```
src/builderbadger/core/   geometry kernel
src/builderbadger/lang/   Sculta-Pipe parser and evaluator
src/builderbadger/cli/    sculta CLI surface (entry: src/sculta.nim)
src/builderbadger/mcp/    MCP server surface (entry: src/sculta_mcp.nim)
src/builderbadger/cad/    CAD surface: STEP import, CNC DFM, fits, params
src/builderbadger/print/  3D-print DFM, orientation, 3MF/STEP export
src/builderbadger/server/ HTTP server surface (entry: src/sculta_server.nim)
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
nim c -r tools/parity.nim --candidate=build/sculta
```

Build any of the five binaries the same way, e.g.
`nim c --path:src --outdir:build -o:build/sculta src/sculta.nim`
(replace `sculta`/`src/sculta.nim` with `sculta-mcp`/`src/sculta_mcp.nim`,
`sculta-print`/`src/sculta_print.nim`,
`sculta-server`/`src/sculta_server.nim`, or `sculta-cad` with
`src/builderbadger/cad/cli.nim`).

## Porting policy

- Strict Nim profile in `config.nims`: ORC memory management, style checks as
  errors, selected warnings promoted to errors, no unsafe escape hatches
  outside explicit FFI modules.
- The Rust binary is the oracle. Every ported module gets tests, and every
  surface gets a parity check before it is considered done.
- Numeric parity is semantic, not byte-identical: the harness compares JSON
  fields with a relative tolerance and normalizes timing text. (Several
  export paths — STEP, GLB binary chunks, 3MF entries — are byte-identical
  in practice; see `docs/PORT_STATUS.md`.)
