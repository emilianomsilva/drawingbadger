## IFC4 export for drawingbadger BIM models.

import std/[options, strutils, tables]
import ../core/mesh

type
  BimPart* = object
    name*: string
    mesh*: PolyMesh
    group*: Option[string]
    ## Attribute keys: `ifc`, `storey`, `material`, `load_bearing`,
    ## `is_external`, `fire_rating`, `roof_type`, `slab_type`,
    ## `covering_type`, `name` (display name override).
    attrs*: Table[string, string]

const ValidIfcClasses* = [
  "IfcWall", "IfcSlab", "IfcColumn", "IfcBeam", "IfcDoor", "IfcWindow",
  "IfcSpace", "IfcFooting", "IfcRoof", "IfcCovering", "IfcBuildingElementProxy",
]

proc bimClass*(part: BimPart): string =
  ## IFC class for `part`: `attrs["ifc"]` when present and valid, otherwise
  ## `IfcBuildingElementProxy`. An unknown non-empty class raises
  ## `ValueError` listing the valid classes.
  if part.attrs.hasKey("ifc"):
    let cls = part.attrs["ifc"].strip()
    if cls.len > 0:
      if cls in ValidIfcClasses:
        return cls
      raise newException(
        ValueError,
        "unknown IFC class '" & cls & "' (valid: " & ValidIfcClasses.join(", ") & ")",
      )
  "IfcBuildingElementProxy"

proc bimStorey*(part: BimPart): string =
  ## Storey name for `part`: `attrs["storey"]`, else `"Level 1"`.
  if part.attrs.hasKey("storey"):
    let storey = part.attrs["storey"]
    if storey.strip().len > 0:
      return storey
  "Level 1"
