## CLI spec surface: dialect aliases, spec texts and progressive topics.

import std/[strutils, unittest]

import builderbadger/lang/specs
import builderbadger/core/errors

suite "CLI spec":
  test "dialect aliases":
    for s in ["pipe", "Drawingbadger-Pipe", "A", "default", "PIPE"]:
      check parseDialect(s) == dkPipe
    for s in ["compact", "DSL", "drawingbadger-dsl", "b", "Compact"]:
      check parseDialect(s) == dkCompact

  test "dialect errors":
    try:
      discard parseDialect("bogus")
      check false
    except DrawingbadgerError as e:
      check e.msg == "unknown dialect 'bogus' (use 'pipe' or 'compact')"

  test "spec texts":
    check SPEC_PIPE.startsWith("Drawingbadger-Pipe (Z-up")
    check SPEC_COMPACT.startsWith("Drawingbadger-DSL")
    check SPEC_PIPE_GBNF.startsWith("# Formal GBNF")
    check SPEC_PIPE_GBNF.endsWith("ws         ::= [ \\t]*\n")
    check SPEC_PIPE.contains("--scene")
    check SPEC_PIPE.contains("alpha=")
    check SPEC_PIPE.contains("emissive=")
    check SPEC_PIPE.contains("transmission=")

  test "topics":
    check specTopic("deform").contains("solidify")
    check specTopic("curves").contains("bezier")
    check specTopic("uv").contains("unwrap")
    check specTopic("normals") == specTopic("uv")
    check specTopic("remesh").contains("load(")
    check specTopic("scene").contains("--scene")
    check specTopic("scene").contains(".obj")
    check specTopic("scene").contains(".3mf")
    check specTopic("scene").contains(".step")
    check specTopic("assembly").contains("solve()")
    check specTopic("assembly").contains("fuse()")
    check SPEC_PIPE.contains("solve(pinned=")

  test "topic errors":
    try:
      discard specTopic("bogus")
      check false
    except DrawingbadgerError as e:
      check e.msg == "unknown spec topic 'bogus' (valid: deform, curves, uv, remesh, scene, bim, assembly)"
