## Script evaluation bridge: Drawingbadger-Pipe -> `drawingbadger_core.Scene`.
##
## The language layer evaluates into `LangScene`; the CAD surface works on the
## kernel `Scene`. This module evaluates a script in a fresh `LangScene` and
## copies the resulting named parts, instance sets, part groups, scalars,
## assets, unit and filesystem roots into a core `Scene`, mirroring
## `drawingbadger-cad`'s `eval_drawingbadger_scene` (which evaluates directly into a core
## `Scene`, preserving all of that state). Evaluation failures surface as
## `LangError`, matching Rust's `CadError::Lang` wrapping of the lang error.

import std/tables
import ../core/[errors, export_opts, instancing, scene, units]
import ../lang/[pipe, specs]
import ../lang/scene as langScene
import ./errors

## Evaluate `script` (Drawingbadger-Pipe dialect) into a new core scene.
proc evalDrawingbadgerScene*(
    script: string,
    strictManifold: bool = false,
    roots: seq[string] = @[],
    unit: Unit = DefaultUnit,
): Scene =
  let ls = newLangScene()
  ls.strictManifold = strictManifold
  ls.fsImportRoots = roots
  ls.unit = unit
  try:
    evalScript(ls, dkPipe, script)
    result = newScene()
    result.strictManifold = strictManifold
    result.setFsImportRoots(roots)
    result.unit = ls.unit
    for name in ls.partNames():
      discard result.setPart(name, ls.getPart(name))
    for name, entries in ls.instances:
      if entries.len > 0:
        var transforms: seq[Trs] = @[]
        for e in entries:
          transforms.add(e.trs)
        discard result.addInstances(
          name, entries[0].mesh, transforms, entries[0].group)
    for name, group in ls.partGroups:
      result.setPartGroup(name, group)
    for name, value in ls.scalars:
      result.setScalar(name, value)
    for name, bytes in ls.assets:
      result.insertAsset(name, bytes)
    result.exportSettings = export_opts.ExportSettings(
      pivot: ls.exportSettings.pivot, smoothDeg: ls.exportSettings.smoothDeg)
  except DrawingbadgerError as e:
    raise newException(LangError, e.msg)
