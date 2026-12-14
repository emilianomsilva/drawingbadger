## JSON schemas advertised by `tools/list`.
##
## Port of `tools_schema()` in `drawingbadger-mcp/src/main.rs`. The four tool
## definitions plus `SPEC_PIPE` are the whole prompt surface of the server.

import std/json
import ../lang/specs

const EvalViews* = ["quad", "front", "back", "right", "left", "top", "iso"]
const InspectTopics* = ["deform", "curves", "uv", "normals", "remesh", "scene", "bim", "assembly"]

## The `eval` tool: run Drawingbadger-Pipe transactionally, optionally export in the
## same turn.
proc evalToolSchema(): JsonNode =
  %*{
    "name": "eval",
    "description": "Run Drawingbadger-Pipe (strict=true default auto-rolls back; auto-lints; out[] exports + inline PNG).\n" &
      SPEC_PIPE,
    "inputSchema": {
      "type": "object",
      "properties": {
        "code": {"type": "string"},
        "strict": {"type": "boolean"},
        "fix_collisions": {"type": "boolean", "description": "After eval, translate parts apart until no pair interpenetrates (report appended)."},
        "seat_gaps": {"type": "boolean", "description": "With fix_collisions, also seat NEAR_GAP pairs flush."},
        "fuse_touching": {"type": "boolean", "description": "After eval, boolean-union touching/interpenetrating parts with equal bim attrs/group (skipped for .ifc out paths)."},
        "pinned": {"type": "array", "items": {"type": "string"}, "description": "Parts the collision solver must never move."},
        "solve_clearance": {"type": "number", "description": "Extra gap added along the separation direction."},
        "out": {
          "type": "array",
          "items": {"type": "string"},
          "description": "Export/render paths (.png returns inline).",
        },
        "part": {"type": "string"},
        "scene": {"type": "boolean", "description": "All parts."},
        "size": {"type": "integer"},
        "view": {"type": "string", "enum": EvalViews},
      },
      "required": ["code"],
    },
  }

## The `inspect` tool: scene invariants, part features, lint or a topic spec.
proc inspectToolSchema(): JsonNode =
  %*{
    "name": "inspect",
    "description": "Scene invariants, single-part features, full lint/contacts, or topic spec.",
    "inputSchema": {
      "type": "object",
      "properties": {
        "topic": {
          "type": "string",
          "enum": InspectTopics,
          "description": "Spec topic.",
        },
        "part": {"type": "string"},
        "lint": {"type": "boolean"},
      },
    },
  }

## The `tx` tool: copy-on-write snapshot control.
proc txToolSchema(): JsonNode =
  %*{
    "name": "tx",
    "description": "CoW snapshot (eval strict=true already auto-rolls back errors).",
    "inputSchema": {
      "type": "object",
      "properties": {
        "action": {"type": "string", "enum": ["checkpoint", "rollback", "undo", "reset"]},
        "tag": {"type": "string"},
      },
      "required": ["action"],
    },
  }

## The `export` tool: write one or more artifacts from the current scene.
proc exportToolSchema(): JsonNode =
  %*{
    "name": "export",
    "description": "Export .glb/.step/.3mf/.stl/.obj/.svg/.blend/.png/.ifc (PNGs return inline).",
    "inputSchema": {
      "type": "object",
      "properties": {
        "path": {"type": "string"},
        "paths": {"type": "array", "items": {"type": "string"}},
        "part": {"type": "string"},
        "scene": {"type": "boolean", "description": "All parts."},
        "size": {"type": "integer", "description": "PNG px."},
        "view": {"type": "string", "description": "quad|front|back|right|left|top|iso"},
      },
    },
  }

## All four tool definitions, in the reference order.
proc toolsSchema*(): JsonNode =
  %*[evalToolSchema(), inspectToolSchema(), txToolSchema(), exportToolSchema()]
