# Port status

Module-by-module map from `references/sculta-main/` to `src/`. Status values:
**done** (ported with tests), **partial** (subset ported), **pending**.

## sculta-core

| Rust | Nim | Status |
|---|---|---|
| `math.rs` | `core/vecmath.nim` | done |
| `units.rs` | `core/units.nim` | done |
| `analytic.rs` | `core/analytic.nim` | partial: types, constructors, translate/rotate/scale/similarity |
| `mesh.rs` | `core/mesh.nim` | done: types, queries, normals, triangulation, transforms, weld |
| `mesh/weld_tests.rs` | `tests/tweld.nim` | done: 18 differential tests |
| `invariants.rs` | `core/invariants.nim` | done: invariant pass + lint types |
| `spatial.rs` | `core/spatial.nim` | partial: `ContactKind`, `PartContact` |
| `selector.rs` | `core/selector.nim` | done |
| `primitives.rs` | `core/primitives.nim` | partial: box, cone/cylinder, sphere, torus |
| `boolean.rs` | `core/boolean.nim` | partial: Tri/TriMeta, TriBvh, ray predicates, point classification, winding number, guarded plane splitting, coplanar overlap, fragment emission, tag interning, arrangement split stage, NormFrame, Frozen seams, edge-key sort, bad-edge counting, long-edge grading, tri/AABB SAT, connected face groups, extractTris variants, LocalPatch data model + select, prepareSplice/finishSpliceBorrowed/finishSpliceOwned, SavedSplice undo token, face signatures, processCsgSide, opposing/duplicate triangle cancellation, bad/unoriented edge counting, point BVH, T-junction elimination, folded-flap pruning, isolated flipped-face repair, micro-hole sealing, pinched-vertex proof, PreparedCsgA.withFaces |
| `bvh4.rs` | `core/bvh4.nim` | done (scalar per-lane f32, same rounding) |
| `cdt.rs` | `core/cdt.nim` | done |
| `simd.rs` | — | pending (folded into scalar lanes for now) |
| `scene.rs` | — | pending |
| `export.rs` | `core/exporters.nim` | partial: GLB, OBJ, binary STL |
| `export_opts.rs` | — | pending |
| `import.rs` | — | pending |
| `render.rs` | — | pending |
| `uv.rs`, `uv_policy.rs`, `deform.rs`, `remesh.rs`, `curves.rs` | — | pending |
| `features.rs`, `instancing.rs`, `step_brep.rs`, `fs_roots.rs` | — | pending |

## sculta-lang

| Rust | Nim | Status |
|---|---|---|
| `pipeline.rs`, `compact.rs`, `lib.rs` | `lang/` | pending |

## Surfaces and addons

| Rust | Nim | Status |
|---|---|---|
| `sculta-cli` | `builderbadger/cli.nim` | pending |
| `sculta-mcp` | `builderbadger/mcp.nim` | pending |
| `sculta-server` | — | pending |
| `sculta-wasm` | — | deferred (not needed for CAD/CLI/MCP goals) |
| `sculta-print` | — | pending |
| `sculta-cad` | — | pending |

## Verification

- `nimble test`: 135 tests (vecmath, units, weld differential, invariants, selectors,
  primitives, exporters, BVH4, CDT, boolean classification, plane splitting,
  arrangement stage, repair scaffolding, localization helpers, operand
  preparation, local patch selection, splice proof, owned splice, per-side
  driver, assembly cleanup, edge accounting, T-junction elimination, flap
  pruning, flipped-face repair, micro-hole sealing).
- `tools/parity.nim`: 31 corpus scripts, self-parity against the Rust binary
  passes. Wire the Nim CLI in as `--candidate` as it comes online.
