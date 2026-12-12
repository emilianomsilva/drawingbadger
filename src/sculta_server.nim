## `sculta-server`: zero-dependency multi-threaded headless HTTP/1.1 3D
## microservice.
##
## Port of `crates/sculta-server/src/main.rs`. Serves `GET /health`,
## `GET /spec`, `POST /v1/eval` and `POST /v1/process` over raw HTTP/1.1.
##
## Usage: sculta-server [--bind 127.0.0.1:8080] [--workers 4]
## (or SCULTA_BIND=127.0.0.1:8080 / SCULTA_WORKERS=4).

import std/[options, os]

import builderbadger/server/[args, server]

proc envOption(name: string): Option[string] =
  if existsEnv(name): some(getEnv(name)) else: none(string)

proc main() =
  let parsed = parseArgs(commandLineParams(), envOption("SCULTA_BIND"),
    envOption("SCULTA_WORKERS"))
  if parsed.kind == akHelp:
    echo helpText()
    quit(0)
  runServer(parsed.config)

when isMainModule:
  main()
