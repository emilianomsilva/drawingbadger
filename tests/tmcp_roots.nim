import std/[options, os, strutils, unittest]

import builderbadger/core/[errors, fs_roots]

proc tempBase(): string =
  getTempDir() / ("builderbadger-mcp-roots-" & $getCurrentProcessId())

proc removeTree(path: string) =
  if dirExists(path):
    for kind, entry in walkDir(path):
      case kind
      of pcDir: removeTree(entry)
      else: removeFile(entry)
    removeDir(path)
  elif fileExists(path) or symlinkExists(path):
    removeFile(path)

proc freshBase(): string =
  result = tempBase()
  removeTree(result)
  createDir(result / "root")
  createDir(result / "outside")

suite "MCP file-access roots":

  test "unset or empty roots are unrestricted":
    check parseRootsFrom([], none(string)).len == 0
    check parseRootsFrom([], some("")).len == 0
    checkInsideRoots(@[], "/anywhere/at/all.stl", "output path")

  test "a real folder is accepted":
    let base = freshBase()
    let dir = base / "root"
    check parseRootsFrom(["--root", dir], none(string)).len == 1
    check parseRootsFrom([], some(dir)).len == 1
    removeTree(base)

  test "every way of naming no folder fails closed":
    let base = freshBase()
    let dir = base / "root"
    let missing = base / "no-such-folder"
    let sep = if defined(windows): ";" else: ":"
    let cases: seq[(seq[string], Option[string], string)] = @[
      (@["--root"], none(string), "--root needs a folder"),
      (@["--root", ""], none(string), "--root '' is not a folder"),
      (@["--root", "  "], none(string), "--root '' is not a folder"),
      (@["--root="], none(string), "--root '' is not a folder"),
      (@["--root", missing], none(string), "no-such-folder' is not a folder"),
      (@["--root", "--log", "x.jsonl"], none(string), "--root '--log' is not a folder"),
      (@[], some(sep), "--root '' is not a folder"),
      (@[], some(dir & sep), "--root '' is not a folder"),
      (@["--root", dir, "--root="], none(string), "--root '' is not a folder"),
    ]
    for (args, env, message) in cases:
      var got = ""
      try:
        discard parseRootsFrom(args, env)
      except DrawingbadgerError as e:
        got = e.msg
      check got.contains(message)
    removeTree(base)

  test "paths inside a root are allowed, escapes are refused":
    let base = freshBase()
    let root = base / "root"
    let outside = base / "outside"
    let roots = parseRootsFrom(["--root", root], none(string))
    checkInsideRoots(roots, root / "nested" / "a.stl", "output path")
    var dotdotErr = ""
    try:
      checkInsideRoots(roots, root / ".." / "outside" / "b.stl", "output path")
    except DrawingbadgerError as e:
      dotdotErr = e.msg
    check dotdotErr.contains("outside the allowed --root")
    var absErr = ""
    try:
      checkInsideRoots(roots, outside / "c.stl", "output path")
    except DrawingbadgerError as e:
      absErr = e.msg
    check absErr.contains("outside the allowed --root")
    removeTree(base)

  test "symlinks cannot escape a root":
    when defined(posix):
      let base = freshBase()
      let root = base / "root"
      let outside = base / "outside"
      let roots = parseRootsFrom(["--root", root], none(string))
      createSymlink(outside, root / "link")
      var viaLink = ""
      try:
        checkInsideRoots(roots, root / "link" / "d.stl", "output path")
      except DrawingbadgerError as e:
        viaLink = e.msg
      check viaLink.contains("outside the allowed --root")
      createSymlink(outside / "new_outside.stl", root / "dangling.stl")
      var dangling = ""
      try:
        checkInsideRoots(roots, root / "dangling.stl", "output path")
      except DrawingbadgerError as e:
        dangling = e.msg
      check dangling.contains("outside the allowed --root")
      removeTree(base)
