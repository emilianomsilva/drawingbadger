## Tests for core/fs_roots.nim (port of `fs_roots.rs` tests plus path cases).

import std/[options, os, strutils, unittest]
import builderbadger/core/[errors, fs_roots]

suite "fs_roots":
  test "mcp_root_args_reject_unknown_flags":
    check parseMcpRootArgs([], none(string)).len == 0
    check parseMcpRootArgs(["--root", "/tmp"], none(string)).len == 1
    check parseMcpRootArgs(["--root=/tmp", "--root", "/"], none(string)).len == 2
    expect DrawingbadgerError:
      discard parseMcpRootArgs(["--roots", "/tmp"], none(string))
    expect DrawingbadgerError:
      discard parseMcpRootArgs(["--root"], none(string))
    expect DrawingbadgerError:
      discard parseMcpRootArgs(["--root="], none(string))
    check parseMcpRootArgs([], some("/tmp")).len == 1

  test "roots_fail_closed":
    let dir = getTempDir()
    let missing = getTempDir() / "drawingbadger-no-such-root-folder"

    # Unset or empty: unrestricted, as before.
    check parseRootsFrom([], none(string)).len == 0
    check parseRootsFrom([], some("")).len == 0
    check parseRootsFrom(["--root", dir], none(string)).len == 1
    check parseRootsFrom([], some(dir)).len == 1

    # Every way of naming no folder is an error, never a dropped root.
    let cases: seq[(seq[string], Option[string])] = @[
      (@["--root"], none(string)),
      (@["--root", ""], none(string)),
      (@["--root", " "], none(string)),
      (@["--root="], none(string)),
      (@["--root", missing], none(string)),
      (@["--root", dir, "--root="], none(string)),
      (@[], some(":")),
      (@[], some(dir & ":")),
      (@[], some(dir & "::" & dir)),
      (@[], some(missing)),
    ]
    for (args, env) in cases:
      var refused = false
      try:
        discard parseRootsFrom(args, env)
      except DrawingbadgerError:
        refused = true
      check refused
      # drawingbadger-print and drawingbadger-cad read the same environment variable.
      if args.len == 0:
        var mcpRefused = false
        try:
          discard parseMcpRootArgs([], env)
        except DrawingbadgerError:
          mcpRefused = true
        check mcpRefused
    expect DrawingbadgerError:
      discard parseMcpRootArgs(["--root", missing], none(string))

  test "normalize_lexically":
    check normalizeLexically("/a/./b/../c") == "/a/c"
    check normalizeLexically("/a/../..") == "/"
    check normalizeLexically("a/b/../c") == "a/c"

  test "canonical_path_resolves_and_normalizes":
    let dir = getTempDir()
    check canonicalPath(dir) == canonicalPath(dir / "." / "sub" / "..")
    check canonicalPath(dir / "does-not-exist" / ".." / "x") ==
      canonicalPath(dir) / "x"
    # A relative path resolves against the current directory.
    check canonicalPath(".") == getCurrentDir()

  test "canonical_path_follows_symlinks":
    let base = getTempDir() / "drawingbadger-fs-roots-test"
    removeDir(base)
    createDir(base / "real")
    createDir(base / "real" / "sub")
    createSymlink(base / "real", base / "link")
    createSymlink(base / "does-not-exist", base / "dangling")
    defer: removeDir(base)
    check canonicalPath(base / "link" / "sub") == canonicalPath(base / "real" / "sub")
    # Dangling links resolve through their target, which may not exist yet.
    check canonicalPath(base / "dangling") == canonicalPath(base) / "does-not-exist"

  test "canonicalize_path_requires_existence":
    # Rust `std::fs::canonicalize` (scene `resolve_import_path`): missing
    # and dangling paths are errors, unlike dangling-tolerant
    # `canonical_path` used for not-yet-created outputs.
    let base = getTempDir() / "drawingbadger-canonicalize-test"
    removeDir(base)
    createDir(base / "real")
    writeFile(base / "real" / "file.txt", "x")
    createSymlink(base / "real", base / "link")
    createSymlink(base / "does-not-exist", base / "dangling")
    createSymlink(base / "loop", base / "loop")
    defer: removeDir(base)
    check canonicalizePath(base / "link" / "file.txt") ==
      canonicalizePath(base / "real" / "file.txt")
    var msg = ""
    try:
      discard canonicalizePath(base / "does-not-exist")
    except DrawingbadgerError as e:
      msg = e.msg
    check msg == "No such file or directory (os error 2)"
    msg = ""
    try:
      discard canonicalizePath(base / "dangling")
    except DrawingbadgerError as e:
      msg = e.msg
    check msg == "No such file or directory (os error 2)"
    msg = ""
    try:
      discard canonicalizePath(base / "loop")
    except DrawingbadgerError as e:
      msg = e.msg
    check msg == "Too many levels of symbolic links (os error 40)"
    # A plain file used as a directory reports the real errno (ENOTDIR),
    # not a hardcoded ENOENT.
    msg = ""
    try:
      discard canonicalizePath(base / "real" / "file.txt" / "sub")
    except DrawingbadgerError as e:
      msg = e.msg
    check msg == "Not a directory (os error 20)"

  test "check_inside_roots":
    let base = getTempDir() / "drawingbadger-fs-roots-check"
    removeDir(base)
    createDir(base / "allowed")
    createDir(base / "outside")
    defer: removeDir(base)
    let roots = @[canonicalPath(base / "allowed")]
    checkInsideRoots(roots, base / "allowed" / "file.glb", "output path")
    checkInsideRoots(roots, base / "allowed" / "new" / "file.glb", "output path")
    var refused = false
    try:
      checkInsideRoots(roots, base / "outside" / "file.glb", "output path")
    except DrawingbadgerError as e:
      refused = true
      check "outside the allowed --root" in e.msg
    check refused
    # No roots = unrestricted.
    checkInsideRoots(@[], base / "outside" / "file.glb", "output path")
