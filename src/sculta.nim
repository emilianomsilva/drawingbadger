## `sculta` CLI - native command-line surface.
##
## Partial port of `sculta-cli`: eval with GLB/OBJ/STL export, JSON or text
## observation. Unsupported Sculta-Pipe constructs fail with an explicit error.

import std/[json, os, strutils, tables, times]
import builderbadger/lang/pipe
import builderbadger/core/[errors, exporters, mesh, units]

const Version = "0.1.0"

proc usage() =
  echo "sculta " & Version & " - Nim port of the Sculta modeling engine"
  echo ""
  echo "USAGE:"
  echo "  sculta eval [--out FILE] [--json] [--strict|--no-strict] [--unit UNIT] [file|-]"
  echo "  sculta version"
  echo ""
  echo "PARTIAL PORT: unsupported Sculta-Pipe constructs fail with an explicit error."

proc main() =
  var args = commandLineParams()
  if args.len == 0:
    usage()
    quit(2)
  case args[0]
  of "eval":
    var outPath = ""
    var asJson = false
    var scriptPath = ""
    var unit = DefaultUnit
    var i = 1
    while i < args.len:
      let a = args[i]
      case a
      of "--out", "-o":
        inc i
        if i >= args.len:
          echo "ERR: --out needs a value"
          quit(2)
        outPath = args[i]
      of "--json":
        asJson = true
      of "--strict", "--no-strict", "--scene":
        discard
      of "--unit", "-u":
        inc i
        if i >= args.len:
          echo "ERR: --unit needs a value"
          quit(2)
        try:
          unit = parseUnit(args[i])
        except ScultaError as e:
          echo "ERR: " & e.msg
          quit(2)
      else:
        if a.startsWith("-") and a != "-":
          echo "ERR: unknown flag '" & a & "'"
          quit(2)
        scriptPath = a
      inc i
    let src =
      if scriptPath.len == 0 or scriptPath == "-":
        stdin.readAll()
      else:
        try:
          readFile(scriptPath)
        except IOError as e:
          echo "ERR: " & e.msg
          quit(1)
    let t0 = epochTime()
    try:
      let ev = evaluate(src, unit)
      let elapsed = (epochTime() - t0) * 1000.0
      if outPath.len > 0:
        if ev.parts.len == 0:
          raise newException(ExportError, "no mesh to export")
        var last: PolyMesh
        for _, m in ev.parts:
          last = m
        exportMesh(last, outPath)
      if asJson:
        echo $observationJson(ev, elapsed)
      else:
        echo observationText(ev, elapsed)
    except ScultaError as e:
      echo "ERR: " & e.msg
      quit(1)
    except CatchableError as e:
      echo "ERR: " & e.msg
      quit(1)
  of "version", "--version", "-V":
    echo "sculta " & Version & " (builderbadger Nim port)"
  of "--help", "-h", "help":
    usage()
  else:
    usage()
    quit(2)

main()
