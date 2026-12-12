## Optional JSONL session journal (`--log <path>` / `DRAWINGBADGER_MCP_LOG`).
##
## Port of `parse_log_path_from` and `append_journal_record` from
## `drawingbadger-mcp/src/main.rs`. One record per `tools/call`, appended as a single
## JSON line; logging failures never fail the request.

import std/[json, math, options, os, strutils]

import ./[jsoncodec, session]

proc parseLogPathFrom*(args: openArray[string], envLog: string): Option[string] =
  var i = 0
  while i < args.len:
    let s = args[i]
    if s == "--log":
      if i + 1 < args.len:
        let trimmed = args[i + 1].strip
        if trimmed.len > 0:
          return some(trimmed)
        i += 2
      else:
        inc i
    elif s.startsWith("--log="):
      let trimmed = s[len("--log=")..^1].strip
      if trimmed.len > 0:
        return some(trimmed)
      inc i
    else:
      inc i
  let env = envLog.strip
  if env.len > 0: some(env) else: none(string)

## Append one structured record. `args` is the raw `arguments` value, echoed
## verbatim. Open/write errors are swallowed like the reference.
proc appendJournalRecord*(
    logPath: string,
    recSeq: uint64,
    tool: string,
    args: JsonNode,
    s: Session,
    res: ToolResult,
    elapsedMs: float,
) =
  let parent = logPath.parentDir
  if parent.len > 0:
    try:
      createDir(parent)
    except CatchableError:
      discard
  let rounded = round(elapsedMs * 100.0) / 100.0
  let entry = %*{
    "rec": "r" & $recSeq,
    "tool": tool,
    "rev": s.revision,
    "ms": rounded,
    "ok": not res.isError,
    "stale_render": s.isStaleSinceRender,
    "stale_export": s.isStaleSinceExport,
    "images": (if res.isError: 0 else: res.pngBlocks.len),
    "args": args,
    "summary": res.text.splitLines()[0],
    "text": res.text,
  }
  try:
    var f = open(logPath, fmAppend)
    try:
      f.writeLine(toJsonString(entry))
    finally:
      f.close()
  except CatchableError:
    discard
