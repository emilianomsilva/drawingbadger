## `drawingbadger --help` text, byte-identical to the reference CLI.

const HelpText* = """drawingbadger 0.1.0 — pure-Nim headless 3D polyhedral modeling engine for AI agents

USAGE:
drawingbadger eval [--scene] [--out FILE] [--render PNG] [--view VIEW] [--size 512] [--draw SVG] [--unit UNIT] [--strict|--no-strict] [--no-fs] [--allow-import-dir DIR] [--critique] [--profile general|mechanical|print] [--raw-box] [--pivot origin|center|base] [--smooth DEG] [--json] [--dialect pipe|compact] [file|-]
drawingbadger lint [--unit UNIT] [--profile general|mechanical|print] [--strict|--no-strict] [--no-fs] [--allow-import-dir DIR] [--raw-box] [--contact-tolerance LEN] [--report-disjoint] [--json] [--dialect pipe|compact] [file|-]
drawingbadger render [--scene] [--no-fs] [--allow-import-dir DIR] [--size 512] [--view quad|front|back|right|left|top|iso] --out preview.png [file|-]
drawingbadger draw [--scene] [--no-fs] [--allow-import-dir DIR] --out blueprint.svg [file|-]
drawingbadger inspect [--unit m|cm|mm|um|in|ft] [--yup|--no-yup] [--json] <file.(glb|obj|stl)>
drawingbadger spec [--dialect pipe|compact] [--topic deform|curves|uv|remesh|scene|bim|assembly] [--gbnf]
drawingbadger version | --version | -V
drawingbadger --help

KEY OPTIONS:
--scene               Export/render/draw ALL named parts together
(default without --scene exports ONLY the last-modified part)
--out, -o FILE        Export mesh (.glb, .obj, .stl, .3mf, .step, .blend)
--render PNG          Render studio preview PNG (combine with --scene for full assembly)
--view VIEW           Preview angle: quad|front|back|right|left|top|iso (default: quad)
--size PX             Preview PNG size in pixels (default: 512)
--camera FILE         Render one JSON camera frame (eye, target, up, width, height,
and ortho_height or fov_y_degrees)
--draw SVG            Emit 3-view orthographic blueprint SVG (combine with --scene for full assembly)
--unit, -u UNIT       Model unit: m|cm|mm|um|in|ft (default: m)
--strict/--no-strict  Enforce watertight manifold geometry (default: --strict)
--critique            Run deterministic craftsmanship lint & assembly contact checks
--contact-tolerance L Absolute NEAR_GAP window in model units (default: 5e-4 * scene diagonal)
--report-disjoint     Also list DISJOINT pairs in the contact graph
--fix-collisions      Translate parts/instances apart until no pair interpenetrates (report in --json under "solve")
--seat-gaps           With --fix-collisions, also seat NEAR_GAP pairs flush
--fuse-touching       Boolean-union touching/interpenetrating parts before export/render (skipped for .ifc; report under "fuse")
--pinned a,b          Parts the collision solver must never move (comma-separated, repeatable)
--solve-clearance L   Extra gap added along the separation direction
--json                Emit machine-readable JSON observation to stdout
--pivot MODE          glTF node origin for every part: origin|center|base (default: origin)
--smooth DEG          Default auto-smooth angle for parts that never call smooth()/flat() (0 = flat)

EXAMPLES:
drawingbadger eval --scene --out scene.glb --render preview.png scene.dbadger
drawingbadger spec --topic deform     # also: curves, uv, remesh, scene, bim, assembly

EXIT CODES:
0  Success
1  Script, I/O, or export error
2  Invalid CLI usage or flag
3  Strict manifold/invariant check failed"""
