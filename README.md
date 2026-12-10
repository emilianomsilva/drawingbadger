# builderbadger

Nim port of [Sculta](references/sculta-main), a headless 3D polyhedral
modeling engine for AI agents. The Rust tree under `references/sculta-main/`
stays untouched and serves as the behavioral oracle.

Licensed under GPL-3.0-or-later, like the original.

## Status

Foundation of the geometry core is ported and tested:

| Rust module | Nim module | Status |
|---|---|---|
| `sculta-core/src/math.rs` | `src/builderbadger/core/vecmath.nim` | done |
| `sculta-core/src/units.rs` | `src/builderbadger/core/units.nim` | done |
| `sculta-core/src/analytic.rs` | `src/builderbadger/core/analytic.nim` | partial: constructors + transforms |
| `sculta-core/src/mesh.rs` | `src/builderbadger/core/mesh.nim` | done |
| `sculta-core/src/invariants.rs` | `src/builderbadger/core/invariants.nim` | done |
| `sculta-core/src/spatial.rs` | `src/builderbadger/core/spatial.nim` | partial: contact types |
| `sculta-core/src/selector.rs` | `src/builderbadger/core/selector.nim` | done |
| `sculta-core/src/primitives.rs` | `src/builderbadger/core/primitives.nim` | partial: box/cone/sphere/torus |
| `sculta-core/src/export.rs` | `src/builderbadger/core/exporters.nim` | partial: GLB/OBJ/STL |

Full module map and remaining work: [`docs/PORT_STATUS.md`](docs/PORT_STATUS.md).

## Layout

```
src/builderbadger/core/   geometry kernel
src/builderbadger/lang/   Sculta-Pipe parser and evaluator (pending)
src/builderbadger/        CLI and MCP surfaces (pending)
tests/                    unit + differential tests
tools/parity.nim          reference-vs-candidate differential harness
references/sculta-main/   read-only Rust oracle
```

## Build and test

```bash
nimble test          # unit + differential test suite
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

## Porting policy

- Strict Nim profile in `config.nims`: ORC memory management, style checks as
  errors, selected warnings promoted to errors, no unsafe escape hatches
  outside explicit FFI modules.
- The Rust binary is the oracle. Every ported module gets tests, and every
  surface gets a parity check before it is considered done.
- Numeric parity is semantic, not byte-identical: the harness compares JSON
  fields with a relative tolerance and normalizes timing text.
