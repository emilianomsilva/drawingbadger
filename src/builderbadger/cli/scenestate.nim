## Shared scene snapshot types for the CLI adapters.
##
## The language layer keeps instance placement (name, transform, group) but
## not the prototype mesh, so the CLI recovers the prototype from the part of
## the same name when it is still in the scene.

import std/options

import ../core/[instancing, mesh]

type
  ## One placed instance with its recovered prototype mesh.
  InstanceEntry* = object
    ## Instance-set (prototype) name.
    protoName*: string
    ## Per-instance node name (`proto` for a single transform, `proto_N`).
    name*: string
    ## Prototype geometry (shared).
    mesh*: PolyMesh
    ## World placement.
    trs*: Trs
    ## Optional hierarchy path.
    group*: Option[string]
