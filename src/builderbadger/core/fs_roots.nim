## Opt-in file-access roots shared by the MCP servers: `--root DIR`
## (repeatable) or `DRAWINGBADGER_MCP_ROOT=DIR[:DIR]`.
##
## Port of `drawingbadger-core/src/fs_roots.rs`.
##
## An empty root list means unrestricted (the default). With roots set, every
## path is resolved through symlinks (including dangling links) and `..` before
## it is compared, so neither existing nor newly-created files can escape a
## root.

import std/[options, os, strutils]
import ./errors

const
  ## Environment variable naming the allowed roots, separated like `PATH`.
  RootEnv* = "DRAWINGBADGER_MCP_ROOT"
  MaxSymlinkHops = 40

# ---------------------------------------------------------------------------
# Path helpers
# ---------------------------------------------------------------------------

## Collapse `.` and `..` that remain in the not-yet-existing tail of a path.
func normalizeLexically*(p: string): string =
  var parts: seq[string] = @[]
  for comp in p.split('/'):
    case comp
    of "", ".":
      discard
    of "..":
      if parts.len > 0:
        discard parts.pop()
    else:
      parts.add(comp)
  let absolute = p.startsWith("/")
  result = if absolute: "/" else: ""
  result.add(parts.join("/"))

## Symlink probes: the JS backend has no filesystem, so no path is a link
## (every entry simply does not exist there, reported as errno 2).
when defined(js):
  proc linkExists(p: string): bool = false
  proc expandLink(p: string): string = p
  proc existsDir(p: string): bool = false
  proc existsFile(p: string): bool = false
else:
  proc linkExists(p: string): bool = p.symlinkExists()
  proc expandLink(p: string): string = expandSymlink(p)
  proc existsDir(p: string): bool = p.dirExists()
  proc existsFile(p: string): bool = p.fileExists()

## Real path of an existing entry, resolving symlinks like
## `std::fs::canonicalize`; `none` (with errno 2, or 40 on a symlink
## loop) when the path does not exist. `p` must be absolute.
proc canonicalizeExisting(p: string): tuple[value: Option[string], errno: int] =
  var pending: seq[string] = @[]
  for comp in p.split('/'):
    if comp.len > 0:
      pending.add(comp)
  var resolved = "/"
  var hops = 0
  var i = 0
  while i < pending.len:
    let comp = pending[i]
    inc i
    case comp
    of ".":
      discard
    of "..":
      resolved = resolved.parentDir()
    else:
      let next = if resolved == "/": "/" & comp else: resolved / comp
      if linkExists(next):
        inc hops
        if hops > MaxSymlinkHops:
          return (none(string), 40)
        let target = expandLink(next)
        var targetParts: seq[string] = @[]
        if target.startsWith("/"):
          resolved = "/"
        for tc in target.split('/'):
          if tc.len > 0:
            targetParts.add(tc)
        # Splice the link target in front of the still-unprocessed tail.
        pending = targetParts & pending[i..^1]
        i = 0
      elif existsDir(next) or existsFile(next):
        resolved = next
      else:
        let errno = int(osLastError())
        return (none(string), if errno == 0: 2 else: errno)
  (some(resolved), 0)

## Rust `io::Error` display text for an errno (`No such file or directory
## (os error 2)`), as produced by `std::fs::canonicalize` failures.
func rustIoErrorText*(errno: int): string =
  case errno
  of 2: "No such file or directory (os error 2)"
  of 13: "Permission denied (os error 13)"
  of 17: "File exists (os error 17)"
  of 20: "Not a directory (os error 20)"
  of 21: "Is a directory (os error 21)"
  of 24: "Too many open files (os error 24)"
  of 28: "No space left on device (os error 28)"
  of 30: "Read-only file system (os error 30)"
  of 32: "Broken pipe (os error 32)"
  of 36: "File name too long (os error 36)"
  of 40: "Too many levels of symbolic links (os error 40)"
  else: "os error " & $errno

## `std::fs::canonicalize` equivalent (the import-path resolution in
## `scene.rs`): the path must already exist (symlinks resolved, dangling
## links are an error); raises `DrawingbadgerError` carrying the Rust
## `io::Error` display text otherwise.
proc canonicalizePath*(p: string): string =
  let abs = if p.isAbsolute: p else: getCurrentDir() / p
  let (value, errno) = canonicalizeExisting(abs)
  if value.isSome:
    return value.get
  raise newException(DrawingbadgerError, rustIoErrorText(errno))

## Resolve symlinks (including dangling links) on the path and its ancestors,
## then collapse `.` and `..` in the part of the path that does not exist yet.
proc canonicalPath*(p: string): string =
  var abs =
    if p.isAbsolute: p
    else: getCurrentDir() / p
  for _ in 0..<MaxSymlinkHops:
    var cur = abs
    var tail: seq[string] = @[]
    var next = ""
    var restart = true
    while true:
      let real = canonicalizeExisting(cur).value
      if real.isSome:
        var outPath = real.get
        for k in countdown(tail.len - 1, 0):
          outPath = outPath / tail[k]
        return normalizeLexically(outPath)
      if linkExists(cur):
        let target = expandLink(cur)
        var nxt =
          if target.isAbsolute: target
          else: cur.parentDir() / target
        for k in countdown(tail.len - 1, 0):
          nxt = nxt / tail[k]
        next = normalizeLexically(nxt)
        restart = false
        break
      let parent = cur.parentDir()
      let name = cur.lastPathPart()
      if name.len > 0 and name != "." and name != "..":
        tail.add(name)
        cur = parent
      elif name == "..":
        tail.add("..")
        cur = parent
      elif name == ".":
        cur = parent
      else:
        return normalizeLexically(abs)
    if not restart:
      abs = next
      continue
  raise newException(
    DrawingbadgerError, "path '" & p & "' exceeds symlink resolution limit"
  )

# ---------------------------------------------------------------------------
# Root parsing
# ---------------------------------------------------------------------------

## Split a `PATH`-like value the way `std::env::split_paths` does on Unix.
func splitPaths(env: string): seq[string] =
  for piece in env.split(':'):
    result.add(piece)

## Collect roots from `--root DIR` / `--root=DIR` arguments (other arguments
## are skipped) plus the `DRAWINGBADGER_MCP_ROOT` value, resolved to canonical folders.
##
## Fails closed: a bare `--root`, a blank value, a blank piece of a non-empty
## `DRAWINGBADGER_MCP_ROOT` or a value that is not an existing folder is an error,
## never a dropped root.
proc parseRootsFrom*(args: openArray[string], envRoot: Option[string]): seq[string] =
  var raw: seq[string] = @[]
  var i = 0
  while i < args.len:
    let s = args[i]
    if s == "--root":
      if i + 1 < args.len:
        raw.add(args[i + 1])
        i += 2
      else:
        raise newException(DrawingbadgerError, "--root needs a folder")
    elif s.startsWith("--root="):
      raw.add(s[len("--root=")..^1])
      inc i
    else:
      inc i
  if envRoot.isSome and envRoot.get.len > 0:
    raw.add(splitPaths(envRoot.get))
  for s in raw:
    let dir = s.strip()
    if dir.len == 0 or not existsDir(dir):
      raise newException(DrawingbadgerError, "--root '" & dir & "' is not a folder")
    try:
      result.add(canonicalPath(dir))
    except DrawingbadgerError as e:
      raise newException(
        DrawingbadgerError, "--root '" & dir & "' cannot be resolved: " & e.msg
      )

## Parse the arguments that follow `--mcp` for `drawingbadger-print` / `drawingbadger-cad`:
## only `--root DIR` and `--root=DIR` are accepted, so a typo such as `--roots`
## fails loudly instead of starting an unrestricted server.
proc parseMcpRootArgs*(args: openArray[string], envRoot: Option[string]): seq[string] =
  var i = 0
  while i < args.len:
    let s = args[i]
    if s == "--root":
      if i + 1 < args.len and args[i + 1].strip().len > 0:
        i += 2
      else:
        raise newException(DrawingbadgerError, "--root needs a folder")
    elif s.startsWith("--root="):
      if s[len("--root=")..^1].strip().len == 0:
        raise newException(DrawingbadgerError, "--root needs a folder")
      inc i
    else:
      raise newException(
        DrawingbadgerError, "--mcp only accepts --root DIR (got '" & s & "')"
      )
  parseRootsFrom(args, envRoot)

## Refuse `p` when roots are set and it does not resolve inside one of them.
## `what` names the path in the error (for example "output path").
proc checkInsideRoots*(roots: seq[string], p, what: string) =
  if roots.len == 0:
    return
  let real = canonicalPath(p)
  for root in roots:
    if real == root or real.startsWith(root & "/") or root == "/":
      return
  raise newException(
    DrawingbadgerError,
    what & " '" & p & "' is outside the allowed --root folder(s): " &
      roots.join(", "),
  )
