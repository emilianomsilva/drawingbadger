## `drawingbadger-mcp`: compact stdio JSON-RPC 2.0 MCP server.
##
## Port of `drawingbadger-mcp/src/main.rs`. Serves the stateful `eval`, `inspect`,
## `tx`, and `export` tools over newline-delimited JSON-RPC on stdin/stdout.
##
## Usage: drawingbadger-mcp [--root DIR]... [--log FILE]
## (or DRAWINGBADGER_MCP_ROOT=DIR[:DIR] / DRAWINGBADGER_MCP_LOG=FILE).

import std/[options, os]

import builderbadger/core/[errors, fs_roots]
import builderbadger/mcp/[framing, journal, server]

proc envOption(name: string): Option[string] =
  let v = getEnv(name)
  if v.len > 0: some(v) else: none(string)

proc main() =
  let args = commandLineParams()
  let logPath = parseLogPathFrom(args, getEnv("DRAWINGBADGER_MCP_LOG"))
  var roots: seq[string] = @[]
  try:
    roots = parseRootsFrom(args, envOption("DRAWINGBADGER_MCP_ROOT"))
  except DrawingbadgerError as e:
    stderr.writeLine("ERR: " & e.msg)
    quit(2)
  var state = newServerState(roots, logPath)
  var source = initFileSource(stdin)
  serve(state, source)

when isMainModule:
  main()
