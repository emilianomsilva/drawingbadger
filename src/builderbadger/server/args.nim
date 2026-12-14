## Startup configuration: `parse_args` / `parse_worker_count` from
## `crates/drawingbadger-server/src/main.rs`.
##
## Configuration sources, lowest to highest precedence: compiled-in
## defaults (`127.0.0.1:8080`, available-parallelism clamped to 1..8),
## the `DRAWINGBADGER_BIND` / `DRAWINGBADGER_WORKERS` environment variables, then the
## `--bind`/`-b` and `--workers`/`-w` flags. `-h`/`--help` anywhere the
## parser reaches it prints the usage text and exits 0. Unknown arguments
## are ignored one at a time, exactly like the reference loop -- including
## the quirk that a bad `--workers` value falls back to the compiled-in
## default, not to the environment value.

import std/[cpuinfo, options]

const ServerVersion* = "0.1.0"
  ## `env!("CARGO_PKG_VERSION")` in the reference (workspace version).

const DefaultBind* = "127.0.0.1:8080"

type
  ## Resolved server configuration (`Config` in the reference).
  ServerConfig* = object
    bindAddr*: string
    workers*: int

  ArgsKind* = enum
    akRun
    akHelp

  ## Outcome of argument parsing: run with a config, or print help.
  ArgsResult* = object
    kind*: ArgsKind
    config*: ServerConfig

## Parse a Rust `usize` (`u64` on this platform): an optional leading
## `+`, then digits, rejecting overflow, signs other than `+`, spaces and
## empty input.
proc parseUsize*(s: string): Option[uint64] =
  if s.len == 0:
    return none(uint64)
  var i = 0
  if s[0] == '+':
    if s.len == 1:
      return none(uint64)
    i = 1
  var acc: uint64 = 0
  while i < s.len:
    let c = s[i]
    if c notin {'0'..'9'}:
      return none(uint64)
    let d = uint64(ord(c) - ord('0'))
    if acc > (high(uint64) - d) div 10:
      return none(uint64)
    acc = acc * 10 + d
    inc i
  some(acc)

proc clampWorkers(v: uint64): int =
  if v == 0: 1
  elif v > 64: 64
  else: int(v)

## `parse_worker_count`: parse or fall back to `defaultWorkers`, clamped
## to 1..=64 either way.
proc parseWorkerCount*(raw: Option[string], defaultWorkers: int): int =
  let v =
    if raw.isSome:
      parseUsize(raw.get).get(uint64(defaultWorkers))
    else:
      uint64(defaultWorkers)
  clampWorkers(v)

## `available_parallelism().clamp(1, 8)`, defaulting to 4 when the count
## is unavailable.
proc defaultWorkerCount*(): int =
  let n = countProcessors()
  if n <= 0: 4
  else: max(1, min(8, n))

## The `-h`/`--help` text (without the trailing newline `println!` adds).
## The reference's string-literal `\` continuations strip the source
## indentation, so no line is indented in the actual output.
proc helpText*(): string =
  "drawingbadger-server " & ServerVersion &
    " \u2014 headless pure-Nim 3D HTTP microservice\n" &
    "USAGE: drawingbadger-server [--bind 127.0.0.1:8080] [--workers 4]\n" &
    "ENDPOINTS:\n" &
    "GET  /health\n" &
    "GET  /spec[?dialect=compact|gbnf=1|topic=deform|curves|uv|remesh|scene|bim|assembly]\n" &
    "POST /v1/eval\n" &
    "POST /v1/process"

## Parse the flag list against the environment. `envBind`/`envWorkers`
## are `some` when the variable is present (even when empty), mirroring
## `std::env::var` + `unwrap_or_else`/`ok()`.
proc parseArgs*(args: seq[string], envBind: Option[string],
    envWorkers: Option[string]): ArgsResult =
  var bindAddr = envBind.get(DefaultBind)
  let defaultWorkers = defaultWorkerCount()
  var workers = parseWorkerCount(envWorkers, defaultWorkers)
  var i = 0
  while i < args.len:
    case args[i]
    of "--bind", "-b":
      if i + 1 < args.len:
        bindAddr = args[i + 1]
        i += 2
      else:
        inc i
    of "--workers", "-w":
      if i + 1 < args.len:
        # A parse failure falls back to the compiled-in default, NOT the
        # environment value (reference behaviour).
        let parsed = parseUsize(args[i + 1])
        workers =
          if parsed.isSome: clampWorkers(parsed.get)
          else: defaultWorkers
        i += 2
      else:
        inc i
    of "-h", "--help":
      return ArgsResult(kind: akHelp)
    else:
      inc i
  ArgsResult(kind: akRun, config: ServerConfig(bindAddr: bindAddr, workers: workers))
