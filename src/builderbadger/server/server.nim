## Listener and bounded worker pool: `main` in
## `crates/drawingbadger-server/src/main.rs`.
##
## The reference accepts on the main thread and `try_send`s each socket
## into a `sync_channel` bounded at `workers * 8`; up to `workers`
## connections are processed at once and overflow gets a 503 instead of
## blocking the accept loop. This port keeps the same accounting with
## forked worker processes: at most `workers` children run
## `handleConnection` at a time, up to `workers * 8` more wait on a
## per-child release pipe, and anything beyond that is answered 503 by
## the parent. Forking (rather than threads) keeps the kernel's shared
## render framebuffer (`core/render.nim`) per-worker with no locking,
## and lets every core/lang entry point run unmodified.

import std/[atomics, nativesockets, net, options, os, oserrors, strutils, times]

import ./args
import ./connection
import ./httpio

when defined(posix):
  from std/posix import poll, TPollfd, Tnfds, POLLIN, EINTR, strerror,
    Pid, fork, waitpid, WNOHANG, pipe, read, write, close, kill, SIGTERM,
    SIGINT, SIGKILL, signal, exitnow

# `std/posix` does not export its Sighandler type; an identical local
# signature is accepted by `signal`.
type RawSighandler = proc (a: cint) {.noconv.}

var gStopRequested: Atomic[bool]

when defined(posix):
  proc onStopSignal(sig: cint) {.noconv.} =
    discard sig
    gStopRequested.store(true)

type
  ## Bind failure whose `msg` is the reference's `io::Error` display text
  ## (the `ERR: failed to bind ...` prefix is added by `runServer`).
  BindError* = object of CatchableError

  QueuedChild = object
    pid: int
    goWriteFd: cint

proc ioErrorText(code: int): string =
  when defined(posix):
    $strerror(cint(code)) & " (os error " & $code & ")"
  else:
    "os error " & $code

proc parseBindTarget(bindAddr: string): tuple[host: string, port: Port,
    err: string] =
  # Mirrors `(&str).to_socket_addrs` in the reference: split at the last
  # colon, parse the port as `u16`, then resolve the host. Bracketed
  # IPv6 hosts lose their brackets; anything else is looked up verbatim.
  let colon = bindAddr.rfind(':')
  if colon < 0:
    return ("", Port(0), "invalid socket address")
  let portText = bindAddr[colon + 1..^1]
  let port = parseUsize(portText)
  if port.isNone or port.get > 65535:
    return ("", Port(0), "invalid port value")
  var host = bindAddr[0..<colon]
  if host.len >= 2 and host.startsWith("[") and host.endsWith("]"):
    host = host[1..^2]
  (host, Port(int(port.get)), "")

proc lookupErrorText(e: ref OSError): string =
  # `std/net`'s getaddrinfo failure carries the gai_strerror text after
  # an "Additional info: " prefix; the reference prints
  # `failed to lookup address information: <gai text>`.
  let marker = "\nAdditional info: "
  let msg =
    if e.msg.startsWith("Additional info: "):
      e.msg[len("Additional info: ")..^1]
    elif marker in e.msg:
      e.msg[e.msg.find(marker) + marker.len..^1]
    else:
      e.msg
  "failed to lookup address information: " & msg

const LookupFailedText =
  "failed to lookup address information: Name or service not known"

## Bind and listen on `bind` (`host:port`, bracketed IPv6 supported),
## with `SO_REUSEADDR` and a 128 backlog like the reference listener.
## Resolution is AF_UNSPEC like Rust's `TcpListener::bind`: addresses
## are tried in getaddrinfo order and the first successful bind wins
## (so `localhost` binds `::1` on this host, matching the reference).
## Raises `BindError` with the Rust `io::Error` display text on failure.
proc bindListener*(bindAddr: string): Socket =
  let (host, port, err) = parseBindTarget(bindAddr)
  if err.len > 0:
    raise newException(BindError, err)
  if host.len == 0:
    raise newException(BindError, LookupFailedText)
  var aiList: ptr AddrInfo
  try:
    aiList = nativesockets.getAddrInfo(host, port, AF_UNSPEC, SOCK_STREAM,
      IPPROTO_TCP)
  except OSError as e:
    raise newException(BindError, lookupErrorText(e))
  var lastErrCode = 0
  var it = aiList
  while it != nil:
    let domOpt = nativesockets.toKnownDomain(it.ai_family)
    if domOpt.isSome:
      var candidate = newSocket(domOpt.get, SOCK_STREAM, IPPROTO_TCP)
      var bound = false
      try:
        candidate.setSockOpt(OptReuseAddr, true)
        if nativesockets.bindAddr(candidate.getFd(), it.ai_addr,
            it.ai_addrlen) == 0:
          candidate.listen(128)
          bound = true
        else:
          lastErrCode = int(osLastError())
      except OSError as e:
        lastErrCode = int(e.errorCode)
      if bound:
        freeAddrInfo(aiList)
        return candidate
      try:
        candidate.close()
      except CatchableError:
        discard
    it = it.ai_next
  freeAddrInfo(aiList)
  raise newException(BindError, ioErrorText(lastErrCode))

proc listenerReady(listener: Socket, timeoutMs: int): bool =
  when defined(posix):
    let fd = cint(listener.getFd())
    var pfd: TPollfd
    pfd.fd = fd
    pfd.events = cshort(POLLIN)
    while true:
      let rc = poll(addr(pfd), Tnfds(1), cint(timeoutMs))
      if rc > 0:
        return true
      if rc == 0:
        return false
      if cint(osLastError()) != EINTR:
        return false
  else:
    true

## Child-side teardown shared by running and queued workers: drop the
## listener and every queued sibling's release-pipe write end (inherited
## across fork), which would otherwise block EOF-based shutdown.
proc childCleanup(listenerFd: cint, queued: seq[QueuedChild]) =
  discard close(listenerFd)
  for q in queued:
    discard close(q.goWriteFd)

## Run one accepted connection in the forked child, then `_exit` so no
## parent stdio buffers or destructors run twice. Never returns.
proc runChild(fd: cint, workers: int, listenerFd: cint,
    queued: seq[QueuedChild], goReadFd: cint) {.noreturn.} =
  when defined(posix):
    # The parent's stop handler only sets its own flag; restore the
    # default disposition so the parent's teardown SIGTERM kills us.
    discard signal(SIGTERM, cast[RawSighandler](0))
    discard signal(SIGINT, cast[RawSighandler](0))
  childCleanup(listenerFd, queued)
  if goReadFd >= 0:
    var token: char
    var n = read(goReadFd, addr token, 1)
    while n < 0 and cint(osLastError()) == EINTR:
      n = read(goReadFd, addr token, 1)
    discard close(goReadFd)
    if n <= 0:
      # Parent closed the release pipe (shutdown): drop the connection.
      discard close(fd)
      exitnow(1)
  handleConnection(fd, workers)
  exitnow(0)

## Accept loop over an already-bound listener, feeding the bounded
## fork pool. Shutdown comes from `stopFlag` (tests) or, when it is
## `nil` (production), from SIGTERM/SIGINT setting `gStopRequested`;
## either way the loop notices within ~10 ms, closing release pipes,
## terminating children and reaping them (bounded, then SIGKILL).
proc serveListener*(listener: Socket, workers: int,
    stopFlag: ptr Atomic[bool] = nil) =
  let stop = stopFlag
  when defined(posix):
    if stop == nil:
      gStopRequested.store(false)
      discard signal(SIGTERM, onStopSignal)
      discard signal(SIGINT, onStopSignal)
  let effectiveStop =
    if stop != nil: stop else: addr gStopRequested
  let listenerFd = cint(listener.getFd())
  var running: seq[int] = @[]
  var queued: seq[QueuedChild] = @[]
  let capacity = workers * 9

  proc reap() =
    while true:
      var status: cint
      let pid = waitpid(Pid(-1), status, WNOHANG)
      if int(pid) <= 0:
        break
      let idx = running.find(int(pid))
      if idx >= 0:
        running.delete(idx)
    while running.len < workers and queued.len > 0:
      let next = queued[0]
      queued.delete(0)
      var token: char = 'g'
      discard write(next.goWriteFd, addr token, 1)
      discard close(next.goWriteFd)
      running.add next.pid

  while true:
    if effectiveStop[].load():
      break
    reap()
    if not listenerReady(listener, 10):
      continue
    var client: Socket
    var peerName = ""
    try:
      listener.acceptAddr(client, peerName)
    except OSError as e:
      stderr.writeLine("WARN: accept failed: " & ioErrorText(int(e.errorCode)))
      sleep(10)
      continue
    let fd = cint(client.getFd())
    if running.len + queued.len >= capacity:
      send503(fd, "worker queue saturated")
      closeFd(fd)
      continue
    if running.len < workers:
      let pid = fork()
      if int(pid) == 0:
        runChild(fd, workers, listenerFd, queued, cint(-1))
      elif int(pid) > 0:
        running.add int(pid)
        closeFd(fd)
      else:
        send503(fd, "worker pool unavailable")
        closeFd(fd)
    else:
      var fds: array[0..1, cint]
      if pipe(fds) != 0:
        send503(fd, "worker pool unavailable")
        closeFd(fd)
        continue
      let pid = fork()
      if int(pid) == 0:
        discard close(fds[1])
        runChild(fd, workers, listenerFd, queued, fds[0])
      elif int(pid) > 0:
        discard close(fds[0])
        queued.add QueuedChild(pid: int(pid), goWriteFd: fds[1])
        closeFd(fd)
      else:
        discard close(fds[0])
        discard close(fds[1])
        send503(fd, "worker pool unavailable")
        closeFd(fd)

  when defined(posix):
    var childPids: seq[int] = @[]
    for q in queued:
      discard close(q.goWriteFd)
      discard kill(Pid(q.pid), SIGTERM)
      childPids.add q.pid
    for pid in running:
      discard kill(Pid(pid), SIGTERM)
      childPids.add pid
    # Bounded reap: TERM'd children exit at once (default disposition);
    # give them up to a second, then SIGKILL whatever ignores it.
    let deadline = epochTime() + 1.0
    while childPids.len > 0 and epochTime() < deadline:
      var status: cint
      let pid = waitpid(Pid(-1), status, WNOHANG)
      if int(pid) > 0:
        let idx = childPids.find(int(pid))
        if idx >= 0:
          childPids.delete(idx)
      elif int(pid) < 0 and cint(osLastError()) != EINTR:
        break
      else:
        sleep(5)
    for pid in childPids:
      discard kill(Pid(pid), SIGKILL)
      var status: cint
      discard waitpid(Pid(pid), status, 0)
  try:
    listener.close()
  except CatchableError:
    discard

## `main` after argument parsing: bind, announce, serve forever.
proc runServer*(cfg: ServerConfig) =
  var listener: Socket
  try:
    listener = bindListener(cfg.bindAddr)
  except BindError as e:
    stderr.writeLine("ERR: failed to bind " & cfg.bindAddr & ": " & e.msg)
    quit(1)
  stderr.writeLine("drawingbadger-server " & ServerVersion & " listening on http://" &
    cfg.bindAddr & " (workers=" & $cfg.workers & ")")
  serveListener(listener, cfg.workers)
