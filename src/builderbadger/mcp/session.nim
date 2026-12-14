## Stateful MCP session: transactional Drawingbadger-Pipe evaluation, checkpoints,
## staleness tracking, and the four agent tools (`eval`, `inspect`, `tx`,
## `export`).
##
## Port of the tool handlers in `drawingbadger-mcp/src/main.rs`. Evaluation runs on
## `lang/scene.nim` (`LangScene`), the language layer's scene state, with the
## same checkpoint/rollback/undo semantics as the reference. For `inspect`
## lint output and every export, the state is mirrored into the kernel
## `core/scene.nim` `Scene` so those paths use the reference implementation
## (multi-node scene GLB, STEP/3MF/OBJ/STL writers, PNG previews, SVG
## blueprints and the pairwise contact graph).

import std/[algorithm, json, math, options, os, strutils, tables, times]

import ../bim/[ifc_export, meta]
import ../core/[assembly, errors, exporters, features, fs_roots, instancing, invariants, mesh, render, units]
import ../core/scene as coreScene
import ../lang/[pipe, scene, specs]
import ./jsoncodec

type
  ## Result of one MCP tool call.
  ToolResult* = object
    isError*: bool
    text*: string
    pngBlocks*: seq[seq[byte]]

  ## One MCP session (state survives across JSON-RPC requests).
  Session* = object
    scene*: LangScene
    lastRendered: Option[uint64]
    lastExported: Option[uint64]
    roots: seq[string]
    ## Prototype mesh captured when an instance set was first created. The
    ## language scene only keeps the instance transforms, so this recovers the
    ## prototype for kernel exports/lint (cleared on rollback/undo/reset).
    instanceProtos: Table[string, PolyMesh]
    ## Single-entry lint cache keyed by scene revision. Lint opts are the
    ## constant `defaultLintOptions()` and neither `critique` nor the
    ## inspect lint report takes request params, so revision is the whole
    ## key. Cleared on reset, where revision restarts at 0.
    cachedLintRev: Option[uint64]
    cachedLint: LintReport

# ---------------------------------------------------------------------------
# Construction, revision and staleness
# ---------------------------------------------------------------------------

proc canonicalRoots(roots: seq[string]): seq[string] =
  ## The reference resolves `--root` folders to canonical paths once at
  ## startup (`parse_roots_from`); mirror that so root lists printed in
  ## error text match byte-for-byte.
  for r in roots:
    if r.strip.len == 0:
      result.add r
      continue
    try:
      result.add canonicalPath(r)
    except DrawingbadgerError:
      result.add r

proc newSession*(roots: seq[string] = @[]): Session =
  result = Session(
    scene: newLangScene(),
    lastRendered: none(uint64),
    lastExported: none(uint64),
    roots: canonicalRoots(roots),
    instanceProtos: initTable[string, PolyMesh](),
    cachedLintRev: none(uint64),
    cachedLint: LintReport(clean: true, findings: @[], contacts: @[]),
  )
  # Like `main`: the scene itself carries the limit so `load()` inside eval
  # is confined, not just MCP `out`/`path` arguments.
  result.scene.fsImportRoots = result.roots

proc revision*(s: Session): uint64 =
  s.scene.revision

proc isStaleSinceRender*(s: Session): bool =
  s.lastRendered.isSome and s.lastRendered.get < s.scene.revision

proc isStaleSinceExport*(s: Session): bool =
  s.lastExported.isSome and s.lastExported.get < s.scene.revision

## Compact verification/export freshness summary (None unless stale when
## `onlyIfStale` is set).
proc syncStatus*(s: Session, onlyIfStale: bool): Option[string] =
  let staleR = s.isStaleSinceRender
  let staleE = s.isStaleSinceExport
  if onlyIfStale and not staleR and not staleE:
    return none(string)
  let fmtSlot = proc(label: string, rev: Option[uint64]): string =
    if rev.isNone:
      label & "=none"
    elif rev.get == s.scene.revision:
      label & "=r" & $rev.get & "(ok)"
    else:
      label & "=r" & $rev.get & "(stale)"
  some("sync: rev=r" & $s.scene.revision & " " & fmtSlot("render", s.lastRendered) &
    " " & fmtSlot("export", s.lastExported))

proc markRendered*(s: var Session) =
  s.lastRendered = some(s.scene.revision)

proc markExported*(s: var Session) =
  s.lastExported = some(s.scene.revision)

proc partListStr(scene: LangScene): string =
  let names = scene.partNames()
  if names.len == 0: "none" else: names.join(", ")

proc unknownPart(name: string, scene: LangScene): ref DrawingbadgerError =
  newException(
    DrawingbadgerError,
    "unknown part '" & name & "' (existing parts: " & partListStr(scene) & ")")

type InstCall = object
  proto: string
  setName: string

proc isIdent(s: string): bool =
  if s.len == 0 or not (s[0].isAlphaAscii or s[0] == '_'):
    return false
  for c in s:
    if not (c.isAlphaNumeric or c == '_'):
      return false
  true

proc splitTopLevel(args: string): seq[string] =
  var depth = 0
  var inStr = false
  var cur = ""
  for i, c in args:
    if inStr:
      cur.add c
      if c == '"' and (i == 0 or args[i - 1] != '\\'):
        inStr = false
    else:
      case c
      of '"':
        inStr = true
        cur.add c
      of '(', '[':
        inc depth
        cur.add c
      of ')', ']':
        dec depth
        cur.add c
      of ',':
        if depth == 0:
          result.add cur.strip
          cur = ""
        else:
          cur.add c
      else:
        cur.add c
  if cur.strip.len > 0:
    result.add cur.strip

proc callArgsText(code: string, start: int): string =
  var depth = 0
  var inStr = false
  var i = start
  while i < code.len:
    let c = code[i]
    if inStr:
      if c == '\\':
        inc i
      elif c == '"':
        inStr = false
    else:
      case c
      of '"': inStr = true
      of '(': inc depth
      of ')':
        if depth == 0:
          return code[start..<i]
        dec depth
      else: discard
    inc i
  code[start..^1]

## Best-effort scan of `inst(proto, ..., name="set")` calls. The language scene
## keeps only instance transforms, so the MCP layer recovers the prototype name
## from the source until `LangScene` stores the prototype mesh itself.
proc scanInstCalls(code: string): seq[InstCall] =
  var i = 0
  while i < code.len:
    var hit = -1
    var nameLen = 0
    for name in ["inst(", "instance("]:
      let idx = code.find(name, i)
      if idx >= 0 and (hit < 0 or idx < hit):
        hit = idx
        nameLen = name.len
    if hit < 0:
      break
    i = hit + nameLen
    if hit > 0 and (code[hit - 1].isAlphaNumeric or code[hit - 1] == '_'):
      continue
    let args = splitTopLevel(callArgsText(code, hit + nameLen))
    if args.len == 0:
      continue
    let proto = args[0].strip
    if not isIdent(proto):
      continue
    var setName = proto.strip(leading = true, trailing = false, chars = {'_'})
    if setName.len == 0:
      setName = "inst"
    for a in args[1..^1]:
      let eq = a.find('=')
      if eq <= 0:
        continue
      let key = a[0..<eq].strip
      if key in ["name", "part", "proto"]:
        var v = a[eq + 1..^1].strip
        if v.len >= 2 and v[0] == '"' and v[^1] == '"':
          v = v[1..^2]
        setName = v
    result.add InstCall(proto: proto, setName: setName)

## Mirror the language scene into the kernel `Scene` so exports, lint and
## contact checks use the reference implementation. `LangScene` instances
## carry their prototype mesh, so instance sets are copied directly; the
## captured-prototype table and same-named part are only fallbacks for sets
## whose stored mesh is somehow empty.
proc toCoreScene(s: Session): coreScene.Scene =
  result = coreScene.newScene()
  result.unit = s.scene.unit
  result.exportSettings.pivot = s.scene.exportSettings.pivot
  result.exportSettings.smoothDeg = s.scene.exportSettings.smoothDeg
  var names = s.scene.partNames()
  let last = s.scene.lastPartName()
  if last.isSome:
    var ordered: seq[string] = @[]
    for n in names:
      if n != last.get:
        ordered.add n
    ordered.add last.get
    names = ordered
  for name in names:
    discard coreScene.setPart(result, name, s.scene.parts[name].mesh)
  for name, group in s.scene.partGroups:
    coreScene.setPartGroup(result, name, group)
  for name, value in s.scene.scalars:
    coreScene.setScalar(result, name, value)
  for name in s.scene.consumed:
    coreScene.markConsumedOperand(result, name)
  for setName, entries in s.scene.instances:
    if entries.len == 0:
      continue
    var proto: PolyMesh
    if entries[0].mesh.verts.len > 0 or entries[0].mesh.faces.len > 0:
      proto = entries[0].mesh
    elif s.instanceProtos.hasKey(setName):
      proto = s.instanceProtos[setName]
    elif s.scene.parts.hasKey(setName):
      proto = s.scene.parts[setName].mesh
    else:
      continue
    var transforms: seq[Trs] = @[]
    for entry in entries:
      transforms.add entry.trs
    var group = none(string)
    if entries[0].group.isSome:
      group = entries[0].group
    discard coreScene.addInstances(result, setName, proto, transforms, group)
  for note in s.scene.queryNotes:
    coreScene.pushNote(result, note)
  for warn in s.scene.evalWarnings:
    coreScene.pushWarning(result, warn)

# ---------------------------------------------------------------------------
# Observation text
# ---------------------------------------------------------------------------

## Observe with the reference's trailing sync line (only when stale). The
## LangScene observation does not know about render/export marks.
proc observeWithSync(s: Session, prev: Option[OrderedTable[string, MeshInvariants]],
    elapsedMs: float): string =
  result = s.scene.observe(elapsedMs, prev).text
  let sync = s.syncStatus(true)
  if sync.isSome:
    result.add "\n" & sync.get

## Full Layer A report (per-part, self-intersection, instances and the
## pairwise assembly contact graph) from the kernel scene.
proc lintScene(s: var Session): LintReport =
  ## Revision-keyed cache: every critique-relevant scene mutation bumps
  ## `scene.revision` (part/instance writes, consumed flags only change
  ## alongside a part write, solve/fuse bump when they touch geometry),
  ## and tx undo/rollback bump it too, so a matching revision means the
  ## mirrored core scene would lint identically. Transaction abort
  ## restores both state and revision together, preserving that meaning.
  if s.cachedLintRev.isSome and s.cachedLintRev.get == s.scene.revision:
    return s.cachedLint
  result = coreScene.lint(s.toCoreScene(), defaultLintOptions())
  s.cachedLintRev = some(s.scene.revision)
  s.cachedLint = result

## Auto-lint critique appended to `eval` (zero tokens when clean).
proc critique(s: var Session): Option[string] =
  critiqueText(lintScene(s))

proc observePart(s: Session, name: string): string =
  if not s.scene.parts.hasKey(name):
    raise unknownPart(name, s.scene)
  var lines: seq[string] = @[summaryLine(s.scene.parts[name].inv, name)]
  if s.scene.unit != DefaultUnit:
    lines.add "unit=" & symbol(s.scene.unit)
  let sync = s.syncStatus(false)
  if sync.isSome:
    lines.add sync.get
  lines.join("\n")

# ---------------------------------------------------------------------------
# Argument helpers (serde_json `Value::as_*` semantics)
# ---------------------------------------------------------------------------

proc field(args: JsonNode, key: string): Option[JsonNode] =
  if args.kind == JObject and args.hasKey(key):
    some(args[key])
  else:
    none(JsonNode)

proc strArg(args: JsonNode, key: string): Option[string] =
  let f = field(args, key)
  if f.isSome and f.get.kind == JString and not isBigU64(f.get):
    some(f.get.getStr())
  else:
    none(string)

proc orDefault(o: Option[string], d: string): string =
  if o.isSome: o.get else: d

proc boolArg(args: JsonNode, key: string, default: bool): bool =
  let f = field(args, key)
  if f.isSome and f.get.kind == JBool: f.get.getBool() else: default

proc numberArg(args: JsonNode, key: string, default: float): float =
  let f = field(args, key)
  if f.isSome and f.get.kind == JFloat: f.get.getFloat()
  elif f.isSome and f.get.kind == JInt: float(f.get.getInt())
  else: default

proc stringListArg(args: JsonNode, key: string): seq[string] =
  let f = field(args, key)
  if f.isSome and f.get.kind == JArray:
    for item in f.get.items:
      if item.kind == JString and not isBigU64(item):
        result.add item.getStr()

proc u64Arg(args: JsonNode, key: string, default: uint64): uint64 =
  let f = field(args, key)
  if f.isSome and f.get.kind == JInt and f.get.getInt() >= 0:
    uint64(f.get.getInt())
  elif f.isSome and f.get.kind == JString:
    # Marker-carried integer above i64max (serde `as_u64` semantics).
    asBigU64(f.get).get(default)
  else:
    default

proc trimmedPartArg(args: JsonNode, key: string): Option[string] =
  let v = strArg(args, key)
  if v.isSome:
    let t = v.get.strip
    if t.len > 0:
      return some(t)
  none(string)

proc toolErr(msg: string): ToolResult =
  ToolResult(isError: true, text: msg, pngBlocks: @[])

proc toolOk(msg: string): ToolResult =
  ToolResult(isError: false, text: msg, pngBlocks: @[])

proc collectEvalOutPaths(args: JsonNode): seq[string] =
  let val = field(args, "out")
  if val.isNone or val.get.kind == JNull:
    return @[]
  if val.get.kind == JString and not isBigU64(val.get):
    let trimmed = val.get.getStr().strip
    if trimmed.len == 0:
      raise newException(DrawingbadgerError, "ERR: 'out' path must be non-empty")
    return @[trimmed]
  if val.get.kind != JArray:
    raise newException(DrawingbadgerError, "ERR: 'out' must be a path string or array of path strings")
  for item in val.get.items:
    if item.kind != JString or isBigU64(item) or item.getStr().strip.len == 0:
      raise newException(DrawingbadgerError, "ERR: every entry in 'out' must be a non-empty string")
    let trimmed = item.getStr().strip
    if trimmed notin result:
      result.add trimmed

proc collectExportPaths(args: JsonNode): seq[string] =
  if field(args, "path").isSome:
    let p = strArg(args, "path")
    if p.isNone or p.get.strip.len == 0:
      raise newException(DrawingbadgerError, "ERR: 'path' must be a non-empty string")
    result.add p.get.strip
  if field(args, "paths").isSome:
    let arr = field(args, "paths").get
    if arr.kind != JArray:
      raise newException(DrawingbadgerError, "ERR: 'paths' must be an array of non-empty strings")
    for item in arr.items:
      if item.kind != JString or isBigU64(item) or item.getStr().strip.len == 0:
        raise newException(DrawingbadgerError, "ERR: every entry in 'paths' must be a non-empty string")
      let trimmed = item.getStr().strip
      if trimmed notin result:
        result.add trimmed
  if result.len == 0:
    raise newException(DrawingbadgerError, "ERR: missing 'path' or non-empty 'paths'")

proc checkOutPaths(roots: seq[string], paths: seq[string]) =
  for p in paths:
    try:
      checkInsideRoots(roots, p, "output path")
    except DrawingbadgerError as e:
      raise newException(DrawingbadgerError, "ERR: " & e.msg)

# ---------------------------------------------------------------------------
# Export
# ---------------------------------------------------------------------------

proc extOf(path: string): string =
  let e = splitFile(path).ext
  if e.len > 1: e[1..^1].toLowerAscii() else: ""

const SingleExportExts = ["glb", "obj", "stl", "3mf", "step", "stp", "blend", "ifc"]
const SceneExportExts = ["glb", "blend", "obj", "3mf", "stl", "step", "stp", "png", "svg", "ifc"]

proc unsupportedExtMsg(ext: string, isScene: bool): string =
  if isScene:
    "operation failed: unsupported scene export extension '." & ext &
      "' (supported: .glb, .blend, .obj, .3mf, .stl, .step, .png, .svg, .ifc)"
  else:
    "operation failed: unsupported export extension '." & ext &
      "' (supported: .glb, .obj, .stl, .3mf, .step, .blend, .ifc)"

proc bytesToString(bytes: seq[uint8]): string =
  result = newString(bytes.len)
  for i, b in bytes:
    result[i] = char(b)

## Write a blueprint SVG.
proc writeBlueprintSvg(mesh: PolyMesh, title, path: string, unit: Unit) =
  let svg = renderBlueprintSvgStringWithUnit(mesh, title, unit)
  writeFile(path, svg)

## `(width, height)` from a PNG IHDR header, like the reference helper.
proc pngDimensions(bytes: seq[uint8]): Option[(uint32, uint32)] =
  const Magic = [0x89'u8, 0x50, 0x4e, 0x47, 0x0d, 0x0a, 0x1a, 0x0a]
  if bytes.len >= 24:
    var magicOk = true
    for i in 0..<8:
      if bytes[i] != Magic[i]:
        magicOk = false
        break
    if magicOk and bytes[12] == 0x49'u8 and bytes[13] == 0x48 and
        bytes[14] == 0x44 and bytes[15] == 0x52:
      let w = (uint32(bytes[16]) shl 24) or (uint32(bytes[17]) shl 16) or
        (uint32(bytes[18]) shl 8) or uint32(bytes[19])
      let h = (uint32(bytes[20]) shl 24) or (uint32(bytes[21]) shl 16) or
        (uint32(bytes[22]) shl 8) or uint32(bytes[23])
      return some((w, h))
  none((uint32, uint32))

## Resolve the part a single-part export targets: the requested part, else
## the last modified part, else `none` (merged/all-instances mesh, like
## `Scene::merged_mesh`/`Scene::export` on an instances-only scene),
## reproducing the reference's error order.
proc resolveChosen(scene: coreScene.Scene, part: Option[string]): Option[string] =
  if part.isSome:
    try:
      discard coreScene.getPart(scene, part.get)
    except DrawingbadgerError as e:
      raise newException(DrawingbadgerError, "ERR: " & e.msg)
    return part
  let last = coreScene.lastPartName(scene)
  if last.isSome:
    return last
  if coreScene.totalInstanceCount(scene) > 0:
    return none(string)
  raise newException(DrawingbadgerError, "ERR: scene has no parts to export")

## Rust `io::Error` Display text (`<strerror> (os error N)`) for the
## create/write failures reachable from export paths. Nim's IO errors lose
## the errno (`Failed to create '<dir>'`, `cannot open: <path>`), so the
## failure is reclassified from the path state the way the kernel would.
proc dirWriteBlocked(dir: string): bool =
  if not dir.dirExists:
    return false
  try:
    let perms = getFilePermissions(dir)
    fpUserWrite notin perms and fpGroupWrite notin perms and
      fpOthersWrite notin perms
  except CatchableError:
    false

proc fileComponentOf(path: string): string =
  ## First existing component of `path` (walking up) that is a regular file.
  var cur = path
  while cur.len > 0:
    if cur.fileExists:
      return cur
    let parent = cur.parentDir
    if parent == cur or parent.len == 0:
      break
    cur = parent
  ""

proc rustIoText(path: string, fallback: string): string =
  if path.dirExists:
    return "Is a directory (os error 21)"
  let blocker = fileComponentOf(path.parentDir)
  if blocker.len > 0:
    return if blocker == path.parentDir:
      "File exists (os error 17)"
    else:
      "Not a directory (os error 20)"
  var anc = path.parentDir
  while anc.len > 0 and not anc.dirExists:
    let parent = anc.parentDir
    if parent == anc:
      break
    anc = parent
  if anc.len > 0 and dirWriteBlocked(anc):
    return "Permission denied (os error 13)"
  fallback

proc rustDirCreateText(dir: string, fallback: string): string =
  ## `create_dir_all` failure text for `dir` itself.
  if dir.fileExists:
    return "File exists (os error 17)"
  let blocker = fileComponentOf(dir)
  if blocker.len > 0:
    return "Not a directory (os error 20)"
  var anc = dir
  while anc.len > 0 and not anc.dirExists:
    let parent = anc.parentDir
    if parent == anc:
      break
    anc = parent
  if anc.len > 0 and dirWriteBlocked(anc):
    return "Permission denied (os error 13)"
  fallback

proc coreWriteErrText(p: string, fallback: string): string =
  ## Core writers report `create <path>: <io error>` in the reference.
  if fallback.startsWith("cannot open:"):
    "create " & p & ": " & rustIoText(p, fallback)
  else:
    rustIoText(p, fallback)

## MCP wraps `SceneError` with its Display form: `UnknownPart`/`EmptyScene`
## stay bare, `OpFailed` gains an `operation failed:` prefix. Core errors
## may already carry that prefix (its `OpFailed` Display form), so wrapping
## is idempotent - the reference prints it exactly once.
proc wrapExportError(msg: string): ref DrawingbadgerError =
  if msg.startsWith("unknown part") or msg == "scene has no parts to export":
    newException(DrawingbadgerError, "ERR: " & msg)
  elif msg.startsWith("operation failed: "):
    newException(DrawingbadgerError, "ERR: " & msg)
  else:
    newException(DrawingbadgerError, "ERR: operation failed: " & msg)

proc elapsedMsSince(t0: float): string =
  formatFloat((epochTime() - t0) * 1000.0, ffDecimal, 2) & "ms]"

proc bimPartsForScene(s: Session): seq[BimPart] =
  ## BIM parts for IFC export from the language scene: named parts in
  ## partNames order plus placed instances (prototype attrs), skipping
  ## `_` helpers.
  for name in s.scene.partNames():
    if name.startsWith("_"):
      continue
    result.add BimPart(
      name: name,
      mesh: s.scene.parts[name].mesh,
      group: s.scene.partGroup(name),
      attrs: s.scene.getPartAttrs(name),
    )
  var protoNames: seq[string] = @[]
  for protoName in s.scene.instances.keys:
    protoNames.add protoName
  protoNames.sort()
  for protoName in protoNames:
    var protoMesh: PolyMesh
    if s.instanceProtos.hasKey(protoName):
      protoMesh = s.instanceProtos[protoName]
    elif s.scene.parts.hasKey(protoName):
      protoMesh = s.scene.parts[protoName].mesh
    else:
      continue
    for inst in s.scene.instances[protoName]:
      if inst.name.startsWith("_"):
        continue
      result.add BimPart(
        name: inst.name,
        mesh: inst.trs.transformMesh(protoMesh),
        group: inst.group,
        attrs: s.scene.getPartAttrs(protoName),
      )

proc writeIfcText(s: var Session, p: string, parts: seq[BimPart]): int =
  ## Export IFC text to `p`; returns byte count. Marks exported.
  var text: string
  try:
    text = exportIfc(parts, s.scene.unit)
  except CatchableError as e:
    raise wrapExportError(e.msg)
  try:
    writeFile(p, text)
  except IOError as e:
    raise newException(DrawingbadgerError,
      "ERR: operation failed: create " & p & ": " & rustIoText(p, e.msg))
  s.markExported()
  text.len

proc exportSinglePath(
    s: var Session,
    p: string,
    part: Option[string],
    isScene: bool,
    size: int,
    view: string,
): tuple[msg: string, png: Option[seq[byte]]] =
  let parent = p.parentDir
  if parent.len > 0:
    try:
      createDir(parent)
    except CatchableError as e:
      raise newException(DrawingbadgerError, "ERR: " & rustDirCreateText(parent, e.msg))
  let ext = extOf(p)
  let core = s.toCoreScene()

  if isScene:
    if ext == "ifc":
      let bp = bimPartsForScene(s)
      let byteLen = s.writeIfcText(p, bp)
      return (
        msg: "OK exported IFC scene '" & p & "' (" & $byteLen &
          " bytes, parts=" & $bp.len & ")",
        png: none(seq[byte]),
      )
    if ext == "png":
      let t0 = epochTime()
      var bytes: seq[byte] = @[]
      try:
        bytes = coreScene.renderPreviewSceneViewBytes(core, size, view)
      except DrawingbadgerError as e:
        raise wrapExportError(e.msg)
      try:
        writeFile(p, bytesToString(bytes))
      except IOError as e:
        raise newException(DrawingbadgerError,
          "ERR: operation failed: " & rustIoText(p, e.msg))
      s.markRendered()
      let (w, h) = pngDimensions(bytes).get((uint32(size), uint32(size)))
      return (
        msg: "OK rendered " & $w & "x" & $h & " scene " & view & " preview '" & p &
          "' (parts=" & $coreScene.partNames(core).len & ") [" & elapsedMsSince(t0),
        png: some(bytes),
      )
    if ext == "svg":
      let t0 = epochTime()
      var svg: string
      try:
        svg = coreScene.exportBlueprintSvgSceneString(core)
      except DrawingbadgerError as e:
        raise wrapExportError(e.msg)
      try:
        writeFile(p, svg.replace("\\\"", "\""))
      except IOError as e:
        raise newException(DrawingbadgerError,
          "ERR: operation failed: create " & p & ": " & rustIoText(p, e.msg))
      s.markExported()
      return (
        msg: "OK drew scene engineering blueprint '" & p & "' (parts=" &
          $coreScene.partNames(core).len & ") [" & elapsedMsSince(t0),
        png: none(seq[byte]),
      )
    if ext notin SceneExportExts:
      raise newException(DrawingbadgerError, "ERR: " & unsupportedExtMsg(ext, true))
    try:
      let byteLen = coreScene.exportScenePath(core, p)
      s.markExported()
      return (
        msg: "OK exported multi-node scene '" & p & "' (" & $byteLen &
          " bytes, parts=" & $coreScene.partNames(core).len & ")",
        png: none(seq[byte]),
      )
    except DrawingbadgerError as e:
      raise wrapExportError(e.msg)
    except IOError as e:
      raise newException(DrawingbadgerError,
        "ERR: operation failed: " & rustIoText(p, e.msg))

  # Single-part paths resolve the part (or last-modified part) before the
  # extension is dispatched, like `Scene::export`.
  let chosen = resolveChosen(core, part)

  if ext == "ifc":
    var m: PolyMesh
    try:
      m = coreScene.mergedMesh(core, chosen)
    except DrawingbadgerError as e:
      raise wrapExportError(e.msg)
    let nm = chosen.orDefault("drawingbadger_part")
    var attrs: Table[string, string]
    if chosen.isSome:
      attrs = s.scene.getPartAttrs(chosen.get)
    let grp =
      if chosen.isSome: s.scene.partGroup(chosen.get) else: none(string)
    let byteLen = s.writeIfcText(p, @[BimPart(
      name: nm, mesh: m, group: grp, attrs: attrs)])
    return (
      msg: "OK exported IFC part '" & p & "' (" & $byteLen & " bytes)",
      png: none(seq[byte]),
    )
  if ext == "png":
    let t0 = epochTime()
    var bytes: seq[byte] = @[]
    try:
      bytes = coreScene.renderPreviewViewBytes(core, chosen, size, view)
    except DrawingbadgerError as e:
      raise wrapExportError(e.msg)
    try:
      writeFile(p, bytesToString(bytes))
    except IOError as e:
      raise newException(DrawingbadgerError,
        "ERR: operation failed: " & rustIoText(p, e.msg))
    s.markRendered()
    let (w, h) = pngDimensions(bytes).get((uint32(size), uint32(size)))
    return (
      msg: "OK rendered " & $w & "x" & $h & " " & view & " preview '" & p & "' [" &
        elapsedMsSince(t0),
      png: some(bytes),
    )
  if ext == "svg":
    let t0 = epochTime()
    try:
      let m = coreScene.mergedMesh(core, chosen)
      writeBlueprintSvg(m, chosen.orDefault("drawingbadger_part"), p, core.unit)
    except DrawingbadgerError as e:
      raise wrapExportError(e.msg)
    except IOError as e:
      raise newException(DrawingbadgerError,
        "ERR: operation failed: create " & p & ": " & rustIoText(p, e.msg))
    s.markExported()
    return (
      msg: "OK drew engineering blueprint '" & p & "' [" & elapsedMsSince(t0),
      png: none(seq[byte]),
    )
  if ext notin SingleExportExts:
    raise newException(DrawingbadgerError, "ERR: " & unsupportedExtMsg(ext, false))
  var inv: MeshInvariants
  try:
    if ext == "blend":
      let m = coreScene.mergedMesh(core, chosen)
      writeBlendWithUnit(m, p, core.unit)
      inv = if chosen.isSome: coreScene.getInvariants(core, chosen.get) else: compute(m)
    else:
      inv = coreScene.exportPart(core, p, chosen)
  except DrawingbadgerError as e:
    raise wrapExportError(e.msg)
  except IOError as e:
    raise newException(DrawingbadgerError,
      "ERR: operation failed: " & coreWriteErrText(p, e.msg))
  s.markExported()
  (
    msg: "OK exported '" & p & "' V=" & $inv.verts & " F=" & $inv.faces &
      " WT=" & (if inv.watertight: "ok" else: "BAD") & " NM=" & $inv.nonManifoldEdges &
      " vol=" & displayVolume(inv.volume),
    png: none(seq[byte]),
  )

proc multiPartSingleExportNote(s: Session, part: Option[string], isScene: bool): Option[string] =
  if isScene or part.isSome:
    return none(string)
  let count = s.scene.parts.len
  if count <= 1:
    return none(string)
  let last = s.scene.lastPartName().orDefault("last")
  some("NOTE: exported last part '" & last & "' only (parts=" & $count &
    "); pass scene=true for all parts")

proc consumedHelperExportNote(s: Session, isScene: bool): Option[string] =
  if not isScene:
    return none(string)
  if s.scene.consumed.len == 0:
    return none(string)
  var names = s.scene.consumed
  names.sort()
  some("note: scene includes " & $names.len & " consumed helper(s) [" &
    names.join(", ") & "]; prefix with '_' or del() to omit")

# ---------------------------------------------------------------------------
# eval
# ---------------------------------------------------------------------------

proc handleEval(s: var Session, args: JsonNode): ToolResult =
  let code = strArg(args, "code")
  if code.isNone:
    return toolErr("ERR: missing 'code' string")
  var outPaths: seq[string] = @[]
  try:
    outPaths = collectEvalOutPaths(args)
    checkOutPaths(s.roots, outPaths)
  except DrawingbadgerError as e:
    return toolErr(e.msg)

  let strict = boolArg(args, "strict", true)
  s.scene.strictManifold = strict
  let prevInv = s.scene.invariantsMap()
  var prevParts = initTable[string, PolyMesh]()
  for name, entry in s.scene.parts:
    prevParts[name] = entry.mesh
  var prevInstanceNames: seq[string] = @[]
  for setName in s.scene.instances.keys:
    prevInstanceNames.add setName
  let t0 = epochTime()
  try:
    evalScript(s.scene, dkPipe, code.get)
  except DrawingbadgerError as e:
    return toolErr("ERR: " & e.msg)
  except CatchableError as e:
    return toolErr("ERR: " & e.msg)
  let elapsedMs = (epochTime() - t0) * 1000.0

  # Remember prototypes of instance sets created by this script; later edits
  # to the prototype part do not change what the instances were built from.
  let instCalls = scanInstCalls(code.get)
  for setName in s.scene.instances.keys:
    if setName in prevInstanceNames or s.instanceProtos.hasKey(setName):
      continue
    var protoName = setName
    for call in instCalls:
      if call.setName == setName:
        protoName = call.proto
    if prevParts.hasKey(protoName):
      s.instanceProtos[setName] = prevParts[protoName]
    elif s.scene.parts.hasKey(protoName):
      s.instanceProtos[setName] = s.scene.parts[protoName].mesh

  # Opt-in assembly fixes after a successful eval. The script remains
  # the source of truth: moved/fused state lives in the session (tx
  # undo still applies) and the deltas ride along as report lines.
  var assemblyLines: seq[string] = @[]
  try:
    if boolArg(args, "fix_collisions", false) or
        boolArg(args, "seat_gaps", false):
      var sopts = defaultSolveOptions()
      sopts.seatGaps = boolArg(args, "seat_gaps", false)
      sopts.pinned = stringListArg(args, "pinned")
      let clearance = numberArg(args, "solve_clearance", 0.0)
      if not (clearance >= 0.0 and clearance < Inf):
        return toolErr("ERR: solve_clearance must be a non-negative number")
      sopts.clearance = clearance
      let srep = s.scene.solveSceneCollisions(sopts)
      assemblyLines.add assembly.summary(srep)
    if boolArg(args, "fuse_touching", false):
      var wantsIfc = false
      for p in outPaths:
        if splitFile(p).ext.toLowerAscii() == ".ifc":
          wantsIfc = true
      if wantsIfc:
        assemblyLines.add "fuse skipped for .ifc export (IFC keeps one element per part)"
      else:
        let frep = s.scene.fuseSceneParts(@[], defaultFuseOptions())
        assemblyLines.add assembly.summary(frep)
  except DrawingbadgerError as e:
    return toolErr("ERR: " & e.msg)
  except CatchableError as e:
    return toolErr("ERR: " & e.msg)

  var lines = s.observeWithSync(some(prevInv), elapsedMs)
  let crit = s.critique()
  if crit.isSome:
    lines.add "\n" & crit.get
  for line in assemblyLines:
    lines.add "\n" & line

  if outPaths.len > 0:
    let part = trimmedPartArg(args, "part")
    let isScene = boolArg(args, "scene", false)
    let size = int(min(u64Arg(args, "size", 512), uint64(high(int))))
    let view = trimmedPartArg(args, "view").orDefault("quad")
    var pngs: seq[seq[byte]] = @[]
    for p in outPaths:
      try:
        let (msg, maybePng) = exportSinglePath(s, p, part, isScene, size, view)
        lines.add "\n" & msg
        if maybePng.isSome:
          pngs.add maybePng.get
      except DrawingbadgerError as e:
        let detail = if e.msg.startsWith("ERR: "): e.msg[5..^1] else: e.msg
        lines.add "\nERR: export '" & p & "' failed after eval succeeded (scene at r" &
          $s.scene.revision & "): " & detail
        return ToolResult(isError: true, text: lines, pngBlocks: @[])
    let note = multiPartSingleExportNote(s, part, isScene)
    if note.isSome:
      lines.add "\n" & note.get
    let helperNote = consumedHelperExportNote(s, isScene)
    if helperNote.isSome:
      lines.add "\n" & helperNote.get
    return ToolResult(isError: false, text: lines, pngBlocks: pngs)
  ToolResult(isError: false, text: lines, pngBlocks: @[])

# ---------------------------------------------------------------------------
# inspect
# ---------------------------------------------------------------------------

proc handleInspect(s: var Session, args: JsonNode): ToolResult =
  let topic = trimmedPartArg(args, "topic")
  if topic.isSome:
    try:
      return toolOk(specTopic(topic.get))
    except CatchableError as e:
      return toolErr("ERR: " & e.msg)
  if boolArg(args, "lint", false):
    return toolOk(fullText(lintScene(s)))
  let part = trimmedPartArg(args, "part")
  if part.isSome:
    if not s.scene.parts.hasKey(part.get):
      return toolErr("ERR: " & unknownPart(part.get, s.scene).msg)
    var text = observePart(s, part.get)
    # The reference silently omits the features block when extraction fails
    # (`if let Ok(...) = scene.features(...)`).
    try:
      let feats = extractFeatures(s.scene.parts[part.get].mesh)
      text.add "\n" & feats.summary(part.get, s.scene.unit)
    except CatchableError:
      discard
    return toolOk(text)
  var text = s.scene.observe(0.0, none(OrderedTable[string, MeshInvariants])).text
  if not text.contains("\nsync: "):
    let sync = s.syncStatus(false)
    if sync.isSome:
      text.add "\n" & sync.get
  toolOk(text)

# ---------------------------------------------------------------------------
# tx
# ---------------------------------------------------------------------------

proc handleTx(s: var Session, args: JsonNode): ToolResult =
  let action = strArg(args, "action").orDefault("")
  let tag = trimmedPartArg(args, "tag")
  case action
  of "checkpoint":
    let t = tag.orDefault("default")
    s.scene.checkpoint(t)
    toolOk("OK checkpoint '" & t & "' saved (parts=" & $s.scene.parts.len &
      ", rev=r" & $s.scene.revision & ")")
  of "rollback":
    try:
      var rolledTag: string
      if tag.isSome:
        s.scene.rollback(tag.get)
        rolledTag = tag.get
      else:
        let latest = s.scene.latestCheckpointTag()
        if latest.isNone:
          raise newException(
            DrawingbadgerError,
            "no checkpoints saved (save one with tx checkpoint, or use undo)")
        s.scene.rollback(latest.get)
        rolledTag = latest.get
      s.instanceProtos.clear()
      toolOk("OK rolled back to '" & rolledTag & "'\n" &
        s.observeWithSync(none(OrderedTable[string, MeshInvariants]), 0.0))
    except DrawingbadgerError as e:
      toolErr("ERR: " & e.msg)
  of "undo":
    try:
      s.scene.undo()
      s.instanceProtos.clear()
      toolOk("OK undo\n" &
        s.observeWithSync(none(OrderedTable[string, MeshInvariants]), 0.0))
    except DrawingbadgerError as e:
      toolErr("ERR: " & e.msg)
  of "reset":
    # A fresh scene keeps the --root limit and the fs-import switch.
    let allowFsImport = s.scene.allowFsImport
    s.scene = newLangScene()
    s.scene.fsImportRoots = s.roots
    s.scene.allowFsImport = allowFsImport
    s.instanceProtos.clear()
    s.cachedLintRev = none(uint64)
    s.lastRendered = none(uint64)
    s.lastExported = none(uint64)
    toolOk("OK scene reset")
  else:
    toolErr("ERR: unknown tx action '" & action &
      "' (valid: checkpoint, rollback, undo, reset)")

# ---------------------------------------------------------------------------
# export
# ---------------------------------------------------------------------------

proc handleExport(s: var Session, args: JsonNode): ToolResult =
  var paths: seq[string] = @[]
  try:
    paths = collectExportPaths(args)
    checkOutPaths(s.roots, paths)
  except DrawingbadgerError as e:
    return toolErr(e.msg)
  let part = trimmedPartArg(args, "part")
  let isScene = boolArg(args, "scene", false)
  let size = int(min(u64Arg(args, "size", 512), uint64(high(int))))
  let view = trimmedPartArg(args, "view").orDefault("quad")
  var messages: seq[string] = @[]
  var pngs: seq[seq[byte]] = @[]
  for p in paths:
    try:
      let (msg, maybePng) = exportSinglePath(s, p, part, isScene, size, view)
      messages.add msg
      if maybePng.isSome:
        pngs.add maybePng.get
    except DrawingbadgerError as e:
      return toolErr(e.msg)
  let note = multiPartSingleExportNote(s, part, isScene)
  if note.isSome:
    messages.add note.get
  let helperNote = consumedHelperExportNote(s, isScene)
  if helperNote.isSome:
    messages.add helperNote.get
  ToolResult(isError: false, text: messages.join("\n"), pngBlocks: pngs)

# ---------------------------------------------------------------------------
# Dispatch
# ---------------------------------------------------------------------------

proc handleToolCallInner(s: var Session, name: string, args: JsonNode): ToolResult =
  case name
  of "eval": s.handleEval(args)
  of "inspect": s.handleInspect(args)
  of "tx": s.handleTx(args)
  of "export": s.handleExport(args)
  else:
    toolErr("ERR: unknown tool '" & name & "' (valid: eval, inspect, tx, export)")

## Run one MCP tool by name. Never raises for tool-level errors; unknown tools
## and bad arguments become `isError` results like the reference. Mirrors the
## reference's `catch_unwind` isolation: an unexpected panic inside a tool
## becomes `ERR: internal panic in tool '<name>': <msg>` and the session
## survives.
proc handleToolCall*(s: var Session, name: string, args: JsonNode): ToolResult =
  try:
    s.handleToolCallInner(name, args)
  except CatchableError as e:
    toolErr("ERR: internal panic in tool '" & name & "': " &
      (if e.msg.len > 0: e.msg else: "internal panic"))
  except Defect as e:
    if ($e.name) in ["StackOverflowError", "OutOfMemError"]:
      raise
    toolErr("ERR: internal panic in tool '" & name & "': " &
      (if e.msg.len > 0: e.msg else: "internal panic"))
