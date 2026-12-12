## Scene-level lint adapter for the `drawingbadger` CLI.
##
## Port of the non-instance half of `Scene::lint`
## (`drawingbadger-core/src/scene.rs`): per-part invariant findings, the
## `OVERLAPPING_SHELLS` / `SELF_INTERSECTION` checks and the pairwise
## assembly contact graph.

import std/[algorithm, json, math, options, strutils, tables]

import ../core/[boolean, instancing, invariants, mesh, spatial, vecmath]
import ./scenestate

type
  ## A named mesh plus its bounds in the contact graph.
  ContactEntry = object
    name: string
    mesh: PolyMesh
    bounds: Aabb

## Deterministic Layer A craftsmanship lint plus pairwise assembly contacts.
proc lintScene*(
    parts: OrderedTable[string, PolyMesh],
    instances: seq[InstanceEntry],
    opts: LintOptions,
): LintReport =
  var names: seq[string] = @[]
  for name in parts.keys:
    names.add name
  sort(names)

  # One instance set per prototype, in sorted order.
  var protoNames: seq[string] = @[]
  for inst in instances:
    if inst.protoName notin protoNames:
      protoNames.add inst.protoName
  sort(protoNames)
  let totalObjs = parts.len + protoNames.len

  var findings: seq[LintFinding] = @[]
  for name in names:
    let m = parts[name]
    let inv = compute(m)
    lintPartInvariants(name, inv, totalObjs, opts, findings)
    if inv.isValidSolid():
      var overlap = ocClear
      if inv.components > 1:
        overlap = checkOverlappingComponents(m)
      if overlap == ocOverlap:
        findings.add LintFinding(
          severity: lsWarn,
          code: "OVERLAPPING_SHELLS",
          part: name,
          message: "overlapping multi-shell mesh (" & $inv.components &
            " components overlap; boolean-union or split)",
        )
      else:
        let selfIx = checkSelfIntersections(m, SelfIntersectionBudget)
        if selfIx == ocOverlap:
          findings.add LintFinding(
            severity: lsWarn,
            code: "SELF_INTERSECTION",
            part: name,
            message: "self-intersecting surface (faces of one shell pass through each other)",
          )
  for protoName in protoNames:
    var proto: Option[PolyMesh] = none(PolyMesh)
    for inst in instances:
      if inst.protoName == protoName:
        proto = some(inst.mesh)
        break
    if proto.isNone:
      continue
    let inv = compute(proto.get)
    lintPartInvariants(protoName, inv, totalObjs, opts, findings)
    if inv.isValidSolid():
      let overlap =
        if inv.components > 1: checkOverlappingComponents(proto.get)
        else: ocClear
      if overlap == ocOverlap:
        findings.add LintFinding(
          severity: lsWarn,
          code: "OVERLAPPING_SHELLS",
          part: protoName,
          message: "instance prototype has overlapping shells (" &
            $inv.components & " components)",
        )
      elif checkSelfIntersections(proto.get, SelfIntersectionBudget) == ocOverlap:
        findings.add LintFinding(
          severity: lsWarn,
          code: "SELF_INTERSECTION",
          part: protoName,
          message: "self-intersecting instance prototype",
        )

  var entries: seq[ContactEntry] = @[]
  for name in names:
    entries.add ContactEntry(name: name, mesh: parts[name], bounds: parts[name].aabb())
  for inst in instances:
    entries.add ContactEntry(
      name: inst.name,
      mesh: inst.trs.transformMesh(inst.mesh),
      bounds: inst.trs.transformAabb(inst.mesh.aabb()),
    )
  entries.sort(proc(x, y: ContactEntry): int =
    result = totalCmp(x.bounds.min.x, y.bounds.min.x)
    if result == 0:
      result = cmp(x.name, y.name)
  )

  var sceneBounds = emptyAabb()
  for entry in entries:
    sceneBounds.includePoint(entry.bounds.min)
    sceneBounds.includePoint(entry.bounds.max)
  let margin =
    if opts.reportDisjoint: Inf
    elif opts.contactTolerance.isSome: max(opts.contactTolerance.get, 1e-12)
    else: opts.grazingRatio * max(sceneBounds.size().len, 1e-9)

  var contacts: seq[PartContact] = @[]
  var incomplete = false
  var remaining = 4096
  var pairs: seq[(int, int)] = @[]
  block pairLoop:
    for i in 0 ..< entries.len:
      for offset in 0 ..< entries.len - i - 1:
        let j = i + 1 + offset
        if entries[j].bounds.min.x > entries[i].bounds.max.x + margin:
          break
        if not opts.reportDisjoint and not entries[i].bounds.overlaps(entries[j].bounds, margin):
          continue
        if remaining == 0:
          incomplete = true
          break pairLoop
        dec remaining
        if entries[i].name <= entries[j].name:
          pairs.add (i, j)
        else:
          pairs.add (j, i)
  # Deterministic order: by part name, then by the other part's name.
  pairs.sort(proc(a, b: (int, int)): int =
    result = cmp(entries[a[0]].name, entries[b[0]].name)
    if result == 0:
      result = cmp(entries[a[1]].name, entries[b[1]].name)
  )
  for (ia, ib) in pairs:
    let (kind, dist) = classifyContact(
      entries[ia].mesh, entries[ib].mesh, opts.grazingRatio, opts.contactTolerance
    )
    let aName = entries[ia].name
    let bName = entries[ib].name
    if kind != ckDisjoint or opts.reportDisjoint:
      contacts.add PartContact(a: aName, b: bName, kind: kind, minDistance: dist)
    case kind
    of ckIntersecting:
      findings.add LintFinding(
        severity: lsWarn,
        code: "PART_INTERSECTION",
        part: aName & "<->" & bName,
        message: "parts volumetrically interpenetrate (add clearance or boolean-union)",
      )
    of ckNearGap:
      findings.add LintFinding(
        severity: lsWarn,
        code: "GRAZING_GAP",
        part: aName & "<->" & bName,
        message: "unintended micro-gap (min_dist=" & formatFloat(dist, ffDecimal, 5) &
          "); seat flush with on()/align() or widen clearance",
      )
    of ckFlushContact, ckDisjoint:
      discard
  if incomplete:
    findings.add LintFinding(
      severity: lsWarn,
      code: "CONTACT_CHECK_INCOMPLETE",
      part: "scene",
      message: "contact check reached its pair budget; some pairs were not checked",
    )
  LintReport(clean: findings.len == 0, findings: findings, contacts: contacts)

# ---------------------------------------------------------------------------
# JSON form (reference serde shape)
# ---------------------------------------------------------------------------

func contactKindJson(k: ContactKind): string =
  case k
  of ckIntersecting: "Intersecting"
  of ckFlushContact: "FlushContact"
  of ckNearGap: "NearGap"
  of ckDisjoint: "Disjoint"

## Serialize a lint report exactly like the reference `serde_json` output.
proc lintJson*(r: LintReport): JsonNode =
  var findings = newJArray()
  for f in r.findings:
    findings.add %*{
      "severity": (if f.severity == lsWarn: "warn" else: "info"),
      "code": f.code,
      "part": f.part,
      "message": f.message,
    }
  var contacts = newJArray()
  for c in r.contacts:
    contacts.add %*{
      "a": c.a,
      "b": c.b,
      "kind": contactKindJson(c.kind),
      "min_distance": (if c.minDistance.isFinite: %c.minDistance else: newJNull()),
    }
  %*{"clean": r.clean, "findings": findings, "contacts": contacts}
