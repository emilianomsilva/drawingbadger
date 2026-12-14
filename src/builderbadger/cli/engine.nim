## Script evaluation adapter for the `drawingbadger` CLI.
##
## Mirrors `eval_script_typed` in the reference CLI driver: build a scene with
## the CLI settings, evaluate transactionally in the chosen dialect, then
## format the observation. The language layer performs the strict-solid
## validation itself, so an invariant failure surfaces as a `SceneError`
## whose message is recognised here for exit code 3.

import std/[algorithm, options, strutils, tables, times]

import ../core/[errors, invariants, mesh, units]
import ../lang/[pipe, scene]

import ./scenestate
import ../lang/specs

type
  ## CLI settings that shape one script evaluation.
  EvalSettings* = object
    dialect*: Dialect
    unit*: Option[Unit]
    strict*: bool
    allowFsImport*: bool
    fsImportRoot*: Option[string]
    pivot*: Pivot
    smoothDeg*: Option[float]

  ## Successful evaluation: observation plus the scene state the CLI needs
  ## for exports, renders and lint.
  EvalOutcome* = object
    observation*: LangObservation
    parts*: OrderedTable[string, PolyMesh]
    unit*: Unit
    lastPart*: string
    ## Named parts plus instances.
    objectCount*: int
    ## Sorted names of parts consumed as intermediate helpers and still present.
    consumedHelpers*: seq[string]
    ## Effective glTF defaults after the script (script statements override CLI flags).
    exportPivot*: Pivot
    exportSmoothDeg*: Option[float]
    ## Part hierarchy paths set by `group(...)`.
    partGroups*: Table[string, string]
    ## Per-part BIM attributes set by `bim(...)` (empty for untagged parts).
    partAttrs*: Table[string, Table[string, string]]
    ## Placed instances with their prototype mesh and world placement.
    instances*: seq[InstanceEntry]
    ## Number of instance sets (prototypes) in the scene.
    instanceSetCount*: int
    ## Live scene, kept so opt-in assembly fixes run through the same
    ## language API as MCP/server and the outcome can be re-observed.
    scene*: LangScene
    ## Invariants before evaluation, reused when re-observing after a fix.
    prevInvs*: OrderedTable[string, MeshInvariants]

## Defaults matching the reference CLI.
func defaultEvalSettings*(): EvalSettings =
  EvalSettings(
    dialect: dkPipe,
    unit: none(Unit),
    strict: true,
    allowFsImport: true,
    fsImportRoot: none(string),
    pivot: Pivot(kind: pkOrigin),
    smoothDeg: none(float),
  )

## True when an evaluation error was a strict manifold/invariant violation.
func isInvariantViolation*(e: ref CatchableError): bool =
  e of SceneError and e.msg.contains("invariant violation on '")

## Rebuild the outcome's parts/instances and metadata from its live scene.
proc refreshDerived(outcome: var EvalOutcome) =
  let sc = outcome.scene
  outcome.parts = initOrderedTable[string, PolyMesh]()
  for name, entry in sc.parts:
    outcome.parts[name] = entry.mesh
  outcome.partGroups = sc.partGroups
  outcome.partAttrs = sc.partAttrs
  outcome.instances = @[]
  # Each `SceneInstance` carries its prototype mesh, so instances survive
  # even when the prototype was an anonymous expression (no part exists).
  var protoNames: seq[string] = @[]
  for protoName in sc.instances.keys:
    protoNames.add protoName
  protoNames.sort()
  outcome.instanceSetCount = protoNames.len
  for protoName in protoNames:
    for inst in sc.instances[protoName]:
      outcome.instances.add InstanceEntry(
        protoName: protoName, name: inst.name, mesh: inst.mesh,
        trs: inst.trs, group: inst.group,
      )
  let last = sc.lastPartName()
  if last.isSome:
    outcome.lastPart = last.get
  outcome.objectCount = sc.parts.len + sc.totalInstanceCount()
  outcome.consumedHelpers = @[]
  for name in sc.consumed:
    if sc.parts.hasKey(name):
      outcome.consumedHelpers.add name
  outcome.consumedHelpers.sort()

## Evaluate a script exactly like the reference CLI. Strict-solid validation
## (including shell-overlap and self-intersection checks) and the matching
## observation warnings are emitted by the language layer itself, so the CLI
## adds no findings of its own here.
proc evaluateScript*(src: string, settings: EvalSettings): EvalOutcome =
  let sc = newLangScene()
  sc.strictManifold = settings.strict
  sc.allowFsImport = settings.allowFsImport
  if settings.fsImportRoot.isSome:
    sc.fsImportRoot = settings.fsImportRoot
  sc.unit = if settings.unit.isSome: settings.unit.get else: DefaultUnit
  sc.exportSettings.pivot = settings.pivot
  sc.exportSettings.smoothDeg = settings.smoothDeg
  let prev = some(sc.invariantsMap())
  let t0 = epochTime()
  let langDialect =
    if settings.dialect == dkPipe: dkPipe else: dkCompact
  evalScriptWithUnit(sc, langDialect, src, none(Unit))
  let elapsedMs = (epochTime() - t0) * 1000.0
  result.observation = sc.observe(elapsedMs, prev)
  result.scene = sc
  result.prevInvs = prev.get
  result.unit = sc.unit
  result.exportPivot = sc.exportSettings.pivot
  result.exportSmoothDeg = sc.exportSettings.smoothDeg
  refreshDerived(result)

## Refresh the fields derived from `outcome.scene` after a post-eval
## mutation (assembly fix/fuse), then re-observe so JSON and text describe
## the final scene.
proc resyncOutcome*(outcome: var EvalOutcome) =
  refreshDerived(outcome)
  outcome.observation = outcome.scene.observe(
    outcome.observation.elapsedMs, some(outcome.prevInvs))
