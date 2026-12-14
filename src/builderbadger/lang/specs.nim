## Language specs, topic help and dialect selection.
##
## Port of the public constants and helpers in `drawingbadger-lang/src/lib.rs`.

import std/[options, strutils]
import ../core/errors

type
  ## Which surface syntax a script uses.
  Dialect* = enum
    dkPipe,
    dkCompact

## Parse a dialect name (`pipe`, `drawingbadger-pipe`, `a`, `default`, `compact`,
## `dsl`, `drawingbadger-dsl`, `b`), case-insensitively.
proc parseDialect*(s: string): Dialect =
  case s.toLowerAscii()
  of "pipe", "drawingbadger-pipe", "a", "default": dkPipe
  of "compact", "dsl", "drawingbadger-dsl", "b": dkCompact
  else:
    raise newException(
      DrawingbadgerError, "unknown dialect '" & s & "' (use 'pipe' or 'compact')")

## Formal GBNF grammar for zero-syntax-error constrained decoding.
const SPEC_PIPE_GBNF* = """# Formal GBNF (llama.cpp / XGrammar / vLLM) Constrained-Decoding Grammar for Drawingbadger-Pipe
# Guarantees 0% syntax errors under grammar-constrained LLM generation.

root       ::= ws-nl (stmt (nl stmt)*)? ws-nl
stmt       ::= def-stmt | ident ws "=" ws expr | expr
def-stmt   ::= "def" [ \t]+ ident ws "(" ws-nl param-list? ws-nl ")" ws "=" ws expr
param-list ::= param (ws-nl "," ws-nl param)* (ws-nl ",")?
param      ::= ident (ws "=" ws expr)?
expr       ::= add-expr (ws-nl "|" ws pipe-call)*
pipe-call  ::= pipe-op "(" ws-nl arg-list? ws-nl ")"

add-expr   ::= mul-expr (ws ("+" | "-") ws mul-expr)*
mul-expr   ::= unary-expr (ws ("*" | "/" | "%") ws unary-expr)*
unary-expr ::= ("+" | "-") ws unary-expr | atom

atom       ::= call
             | tuple-or-paren
             | list-lit
             | number
             | string
             | ident

call       ::= ident "(" ws-nl arg-list? ws-nl ")"
arg-list   ::= arg (ws-nl "," ws-nl arg)* (ws-nl ",")?
arg        ::= (ident ws "=" ws)? expr

tuple-or-paren ::= "(" ws-nl (expr (ws-nl "," ws-nl expr)* (ws-nl ",")?)? ws-nl ")"
list-lit       ::= "[" ws-nl (list-comp | expr (ws-nl "," ws-nl expr)* (ws-nl ",")?)? ws-nl "]"
list-comp      ::= expr [ \t\r\n]+ "for" [ \t\r\n]+ ident [ \t\r\n]+ "in" [ \t\r\n]+ "range" "(" ws-nl range-args ws-nl ")"
range-args     ::= expr (ws-nl "," ws-nl expr (ws-nl "," ws-nl expr)?)?

pipe-op    ::= "add" | "union" | "cut" | "sub" | "diff" | "intersect"
             | "bevel" | "shell" | "extrude" | "inset" | "subsurf" | "subdiv"
             | "move" | "translate" | "rot" | "rotate" | "scale"
             | "align_z0" | "align" | "on" | "place_on" | "mirror"
             | "pattern_linear" | "pattern_radial" | "array" | "radial"
             | "mat" | "material" | "color"
             | "decimate" | "lod" | "smooth" | "flat" | "solidify" | "deform"
             | "unwrap" | "uv" | "vcolor" | "bake_color" | "remesh" | "bisect" | "pivot" | "group"

ident      ::= [a-zA-Z_] [a-zA-Z0-9_]*
number     ::= ([0-9]+ ("." [0-9]*)? | "." [0-9]+) ([eE] [+-]? [0-9]+)?
string     ::= "\"" [^"\\\n]* "\"" | "'" [^'\\\n]* "'"
nl         ::= ([ \t]* ("#" [^\n]*)? ("\r"? "\n" | ";"))+ [ \t]*
ws-nl      ::= ([ \t\r\n] | "#" [^\n]* "\n")*
ws         ::= [ \t]*
"""

## Concise reference for Drawingbadger-Pipe.
const SPEC_PIPE* = """Drawingbadger-Pipe (Z-up, watertight, default m; scalars persist):
name = expr | op (multi-line |; _tmp local; del("name"); def f(a=1)=expr; [e for i in range(n)] (a mesh list pipes as its union; add/cut/union([..])); math +-*/ sqrt sin cos tan asin acos atan atan2 abs pi; last exports; pass --scene (CLI) or scene=true (MCP) to export/render ALL parts).
Prims (at=(x,y,z)|[...], z0=Z, rot=(rx,ry,rz)):
box(sx,sy,sz) cyl(r,h,segs=32,axis=z) [6:k*60deg] cone(r0,r1,h,segs=32) sphere(r,segs=32,rings=) torus(R,r,segs=32,rings=) pipe(ro,ri,h)
revolve([(r,z),...],segs=32) extrude2d([(x,y),...],z0,z1,holes=) loft([(z,[(x,y),...]),...],t=0) sheet([[(x,y,z),...],...],t=0.02,closed=false) gear(z,m=,h=,bore=)
arc_tube(center=,rx=,rz=,start=-90,end=90,r=) tube([(x,y,z),...],r=) thread(r0,r1,pitch,turns) text3d("T",height=,depth=)
Ops (| or op(m,...); add/cut take at=):
add(b,at=) cut(b,at=) intersect(b) mirror(x|y|z) array(n,step) radial(n,r=,axis=z) shell(t,open_top=true) subsurf(levels=1,crease=false)
bevel(edges,w,segs=1) [vertical|top_rim|bottom_rim|outer_rim|sharp|all] extrude(faces,d) inset(faces,amt,depth=0) [top|bottom|sides|all]
move(x,y,z) rot(rx,ry,rz) scale(sx,sy,sz) align(x|y|z,min|center|max,val) on(base) align_z0(z)
mat(name,color=(r,g,b[,a]),metallic=0,roughness=0.5,alpha=1,emissive=(r,g,b),transmission=0,double_sided=false) color(r,g,b[,a]) smooth(angle=35) flat() group(path) inst(p,at=,rot=,group=) units("mm") [m|cm|mm|um|in|ft] clearance(a,b) section(part,z) features(part) solve(pinned=,clearance=,seat=,max_iter=,ignore_pairs=,parts=) fuse([names],name=)
Topics (inspect): deform(solidify,deform) curves(bezier,nurbs,sweep) uv(unwrap,decimate,vcolor) remesh(remesh,bisect,load) scene(group,inst)"""

## Concise reference and EBNF for Drawingbadger-DSL (compact positional notation).
const SPEC_COMPACT* = """Drawingbadger-DSL (Z-up, default meters, watertight 3D line DSL; last modified part exports):
EBNF:
  stmt := 'new' ID prim | ('add'|'sub'|'int') ID (ID|prim) ['@' x y z (',' x y z)*] | mod | tx
  prim := 'box' sx sy sz [opts] | 'cyl' r h [segs] [ax] [opts] | 'cone' r0 r1 h [segs] [ax] [opts]
        | 'sph' r [opts] | 'tor' R r [opts] | 'rev' segs r0,z0 r1,z1 ...
        | 'arc' cx cy cz rx rz a0 a1 r [segs] | 'tube' r x0,y0,z0 ... | 'ext2' z0 z1 x0,y0 ...
  opts := ('@' x y z | 'z0' z | 'ax' x|y|z | 'rot' rx ry rz)*
  mod  := 'bev' ID vertical|top_rim|bottom_rim|outer_rim|sharp|all w [segs]
        | 'shl' ID t [open|closed] | 'ext' ID top|bottom|sides d | 'ins' ID top|bottom a [d]
        | 'subdiv' ID n | 'mov'|'rot'|'scl' ID a b c | 'z0' ID z | 'mir' ID x|y|z
  tx   := 'ckpt' ID | 'rb' ID | 'undo' | 'units' m|cm|mm|um|in|ft
Notes: centered unless `@ x y z` or `z0 z`. `cyl` 6 segs vertices at k*60deg. `rev` auto-closes to r=0. `arc` is XZ ellipse (deg)."""

## Compact one-line usage signature for progressive-topic ops, appended to
## errors so an agent can self-correct without an extra inspect turn.
proc opUsageHint*(name: string): Option[string] =
  case name
  of "solidify": some("solidify(t, offset=-1.0, open_top=false)")
  of "deform": some("deform(\"bend\"|\"twist\"|\"taper\", axis=x|y|z, angle=45, factor=0.5, subdivs=0) | deform(\"curve\", path=[(x,y,z),...], axis=x|y|z) | deform(\"lattice\", corners=[8 pts])")
  of "bezier": some("bezier([(x,y,z),...], segs=24)")
  of "nurbs", "bspline": some("nurbs([(x,y,z),...], degree=3, segs=32, weights=)")
  of "sweep": some("sweep(profile2d, path3d, scale_end=1.0, twist=0.0, closed=false)")
  of "unwrap", "uv": some("unwrap(angle=45, margin=0.01)")
  of "vcolor", "bake_color": some("vcolor(color=(r,g,b), low=, high=, axis=z, sun=(x,y,z), shadow=, ambient=0.35, steps=0, ao=0, faces=, multiply=false)")
  of "decimate", "lod": some("decimate(ratio=0.5, faces=)")
  of "remesh": some("remesh(voxel_size=0.0)")
  of "bisect": some("bisect(normal=(0,0,1), offset=0.0, clear_inner=false)")
  of "load_scene": some("load_scene(\"path.glb\", yup=)")
  of "load_solid": some("load_solid(\"path.glb\", yup=)")
  of "load", "import": some("load(\"path.glb|obj|stl\", yup=)")
  of "group": some("group(\"parent/child\") or group(\"parent/child\", [\"a\", \"b\"])")
  of "inst", "instance": some("inst(proto, at=[(x,y,z),...], rot=[(rx,ry,rz),...], scale=, group=, name=)")
  of "solve": some("solve(pinned=[\"name\"], clearance=0.0, seat=false, max_iter=64, ignore_pairs=[[\"a\",\"b\"]], parts=[\"name\"], tolerance=)")
  of "fuse": some("fuse([\"a\",\"b\"], name=, tolerance=, min_area=0.0)")
  of "dims": some("dims(part)")
  else: none(string)

## Progressive on-demand domain specs (loaded only when requested).
proc specTopic*(topic: string): string =
  case topic.strip().toLowerAscii()
  of "deform":
    "Drawingbadger-Pipe // Deform & Solidify:\n" &
      "- `solidify(t, offset=-1.0, open_top=false)` — true vertex-normal offset shell (safe on concave/curved shapes)\n" &
      "- `deform(\"bend\"|\"twist\"|\"taper\", axis=x|y|z, angle=45, factor=0.5, subdivs=0)` — auto-subdivides & deforms\n" &
      "- `deform(\"curve\", path=[(x,y,z),...], axis=x|y|z)` — parallel-transport curve warp (accepts `bezier()`/`nurbs()`)\n" &
      "- `deform(\"lattice\", corners=[8 Vec3 points in (x,y,z) bit order: 000,100,010,110,001,101,011,111])` — trilinear 3D FFD cage"
  of "curves":
    "Drawingbadger-Pipe // Curves & Sketch Holes:\n" &
      "- `bezier([(x,y,z),...], segs=24)` -> returns 3D path list for `tube()`, `sweep()`, `deform(\"curve\")`\n" &
      "- `nurbs([(x,y,z),...], degree=3, segs=32, weights=)` -> clamped Cox-de Boor NURBS 3D path\n" &
      "- `extrude2d(outer, z0, z1, holes=[[(x,y),...], ...])` -> watertight extrusion with inner holes (no booleans)\n" &
      "- `sweep(profile2d, path3d, scale_end=1.0, twist=0.0, closed=false)` -> tapered/twisted 3D rail sweep"
  of "uv", "normals":
    "Drawingbadger-Pipe // Smooth Normals & LSCM UVs:\n" &
      "- `smooth(angle=35, weighted=true)` / `flat()` — auto-smooth & area/angle-weighted normals in GLB\n" &
      "- Bare `smooth(50)` or bare `flat()` (no part) changes the default for every part that never calls `smooth()`/`flat()`\n" &
      "- `unwrap(angle=45, margin=0.01)` — pure-Nim LSCM conformal UV unwrap + MaxRects atlas pack into [0,1]^2\n" &
      "- `vcolor(color=, low=, high=, axis=z, sun=, shadow=, ambient=0.35, steps=0, ao=0, faces=, multiply=false)` — bake per-corner vertex colors (gradients, directional/toon ramps, base/underside AO) exported as glTF 2.0 `COLOR_0`\n" &
      "- `decimate(ratio=0.5, faces=)` — Link-Condition QEM LOD reduction keeping WT=ok NM=0"
  of "remesh":
    "Drawingbadger-Pipe // Remesh, Bisect & Import:\n" &
      "- `remesh(voxel_size=0.0)` — Surface Nets voxel remesh (0 = auto diag/28; heals dirty/multi-shell meshes to watertight)\n" &
      "- `bisect(normal=(0,0,1), offset=0.0, clear_inner=false)` — exact watertight half-space plane cut + planar cap\n" &
      "- `load(\"path.glb|obj|stl\")` — import external 3D asset (or uploaded key in drawingbadger-server)\n" &
      "- `features(part)` — compile & cache compact CAD facts (planes, bores/bosses, symmetry, wall thickness)"
  of "scene":
    "Drawingbadger-Pipe // Multi-Object Scene Graph, Hierarchy & Instancing:\n" &
      "- `part = expr | group(\"pavilion/drum\")` or `group(\"pavilion/drum\", [\"a\", \"b\"])` — build nested glTF parent/child node hierarchies with zero booleans.\n" &
      "- `inst(proto, at=[(x,y,z),...], rot=[(rx,ry,rz),...], scale=..., group=\"pavilion/grille\", name=\"bar\")` — spawn lightweight instances sharing 1 `Arc<PolyMesh>` prototype (O(1) RAM, 1-line observe summary, shared glTF mesh).\n" &
      "- Automatic O(V) GLB deduplication also collapses identical/translated/rotated/scaled parts into 1 shared glTF mesh automatically.\n" &
      "- Engine-ready GLB nodes: bare `pivot(\"base\"|\"center\"|\"origin\")` sets every node's origin (geometry is stored relative to it; world placement unchanged); per part `| pivot(\"base\")` or a hinge point `| pivot((x,y,z))` (set last). A scene that uses pivots keeps one mesh per part (no deduplication).\n" &
      "- Pass `scene: true` to MCP `export` (or `--scene` in `drawingbadger eval` / `drawingbadger render` / `drawingbadger draw`) to export ALL named parts & instances together (`.glb`/`.blend` hierarchy, `.obj` `o <name>` groups, multi-`<object>` `.3mf`, multi-solid `.step`, combined `.stl`, and full-scene `.png`/`.svg` previews). Without `--scene`, only the last-modified part exports.\n" &
      "- Prefix temporary/helper meshes with `_` (e.g. `_bar = ...`) so they stay local and do not appear in `scene.parts` or `scene: true` exports; remove an existing named part or instance set with `del(\"name\")`."
  of "assembly":
    "Drawingbadger-Pipe // Assembly: Collision Solving & Fuse:\n" &
      "- `solve()` — translate-only collision solver over all named parts and placed instances: intersecting pairs are separated along the minimum translation vector (split between both parts in inverse proportion to volume; `pinned=[...]` parts never move). Returns `true` iff converged; the report (moves, residual pairs) is left as a query note. Opt-in only; plain evaluation never moves parts.\n" &
      "- `solve(clearance=0.1)` adds a 0.1 gap along the MTV direction after separation; `solve(seat=true)` also closes NEAR_GAP pairs flush; `solve(max_iter=32)`, `solve(ignore_pairs=[[\"a\",\"b\"]])`, `solve(parts=[\"a\",\"b\"])` bound or scope the run. `parts=` and `pinned=` accept part names, instance names and whole instance-set names (a set pins every instance).\n" &
      "- `clearance(a, b)` returns the minimum distance (0 when intersecting/touching) and notes the full classification with closest points.\n" &
      "- `fuse()` / `fuse([\"w1\", \"w2\"], name=\"wall\")` — boolean-union connected components of parts that interpenetrate or touch flush with real coplanar area (edge/corner touches excluded). Only parts with equal BIM attributes and group fuse, so walls never merge into columns; the merged part keeps the first member's name/attrs/group (`name=` renames it when exactly one component fuses). Returns the number of fused components; failures are noted per component and leave parts untouched.\n" &
      "- CLI equivalents: `drawingbadger eval --fix-collisions [--seat-gaps] [--pinned a,b] [--solve-clearance L] [--fuse-touching]`; reports ride in `--json` under `solve`/`fuse`. `--fuse-touching` is export-time only and skipped for `.ifc`.\n" &
      "- Instances: solve moves instances by adjusting their placement (their `at` translations, never the prototype); fuse includes placed instances, fusing each with instances of its own set and materialising any merged component as a normal part (a fused solid no longer shares the prototype).\n" &
      "- Limits: the solver only translates (no rotation/scale). The contact sweep has a pair budget (`incomplete=true` in the report when it runs out); the MTV is the exact minimum for convex parts, while concave parts separate along the best verified candidate axis and may report residual pairs. Fuse requires the union to yield a single solid, else the component is reported as failed and left untouched.\n" &
      "- Server `POST /v1/eval` accepts `fix_collisions`, `seat_gaps`, `fuse_touching`, `pinned`, `solve_clearance`; the wasm C ABI exports `drawingbadger_session_solve` and `drawingbadger_session_fuse`."
  of "bim":
    "Drawingbadger-Pipe // BIM Metadata (IFC Tagging):\n" &
      "- Purpose: attach generic per-part BIM attributes (IFC class, storey, material, ...) that travel with the named part and are consumed by BIM/IFC export. The language layer stores keys/values as opaque strings; unknown keys are kept verbatim for forward compatibility.\n" &
      "- `bim(...)` pipe form: `wall1 = box(4, 0.2, 3) | bim(ifc=\"IfcWall\", storey=\"Ground\", material=\"Concrete\", load_bearing=true)` — attributes apply to the part produced by the pipeline (the assigned part; a bare `existing | bim(...)` tags `existing` in place).\n" &
      "- `bim(\"wall1\", ifc=\"IfcWall\", ...)` named form: first positional string is the existing part name; the call errors when that part does not exist. Keys are lowercased; string/number/bool values are stored as strings (`true`/`false`, numbers in plain form). Repeated calls merge, later values overwrite.\n" &
      "- Recognized keys: `ifc`, `storey`, `material`, `load_bearing`, `is_external`, `fire_rating`, `roof_type`, `slab_type`, `covering_type`, `name`.\n" &
      "- Valid IFC classes for `ifc=`: IfcWall, IfcSlab, IfcColumn, IfcBeam, IfcDoor, IfcWindow, IfcSpace, IfcFooting, IfcRoof, IfcCovering. A part with no `ifc` tag exports as IfcBuildingElementProxy (the fallback).\n" &
      "- Units: geometry is exported in mm regardless of the scene unit; attribute values are not unit-converted.\n" &
      "- Example:\n" &
      "  units(\"mm\")\n" &
      "  wall1 = box(4000, 200, 3000) | bim(ifc=\"IfcWall\", storey=\"Ground\", material=\"Concrete\", load_bearing=true)\n" &
      "  slab1 = box(5000, 5000, 300) | bim(ifc=\"IfcSlab\", storey=\"Ground\")\n" &
      "  bim(\"wall1\", fire_rating=60)"
  else:
    raise newException(
      DrawingbadgerError,
      "unknown spec topic '" & topic.strip().toLowerAscii() &
        "' (valid: deform, curves, uv, remesh, scene, bim, assembly)")
