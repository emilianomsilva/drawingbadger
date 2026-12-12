## `sculta-mcp`: compact stdio JSON-RPC 2.0 MCP server.
##
## Port of `sculta-mcp/src/main.rs`. Serves the stateful `eval`, `inspect`,
## `tx`, and `export` tools over newline-delimited JSON-RPC on stdin/stdout.
##
## Usage: sculta-mcp [--root DIR]... [--log FILE]
## (or SCULTA_MCP_ROOT=DIR[:DIR] / SCULTA_MCP_LOG=FILE).

import std/[options, os]

import builderbadger/core/[errors, fs_roots]
import builderbadger/mcp/[framing, journal, server]

proc envOption(name: string): Option[string] =
  let v = getEnv(name)
  if v.len > 0: some(v) else: none(string)

proc main() =
  let args = commandLineParams()
  let logPath = parseLogPathFrom(args, getEnv("SCULTA_MCP_LOG"))
  var roots: seq[string] = @[]
  try:
    roots = parseRootsFrom(args, envOption("SCULTA_MCP_ROOT"))
  except ScultaError as e:
    stderr.writeLine("ERR: " & e.msg)
    quit(2)
  var state = newServerState(roots, logPath)
  var source = initFileSource(stdin)
  serve(state, source)

when isMainModule:
  main()
