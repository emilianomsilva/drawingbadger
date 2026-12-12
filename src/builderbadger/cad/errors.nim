## Error hierarchy for the opt-in CAD companion crate.
##
## Port of `drawingbadger-cad/src/lib.rs`'s `CadError` enum. Rust models the variants
## as one enum; Nim uses a typed exception hierarchy rooted at the shared
## `DrawingbadgerError` so callers can catch broadly or by variant.

import ../core/errors

type
  CadError* = object of DrawingbadgerError
  ## STEP parse error.
  StepParseError* = object of CadError
  ## NURBS construction/evaluation error.
  NurbsError* = object of CadError
  ## Invalid CNC profile or option.
  InvalidOptionError* = object of CadError
  ## ISO 286 fit error.
  InvalidFitError* = object of CadError
  ## Invalid or empty geometry.
  InvalidGeometryError* = object of CadError
  ## Export error.
  CadExportError* = object of CadError
  ## Scene bookkeeping error.
  CadSceneError* = object of CadError
  ## Drawingbadger-Pipe evaluation error.
  LangError* = object of CadError
  ## I/O error.
  CadIoError* = object of CadError

## Rust `core::str::Utf8Error` `Display` text for `bytes` (empty when valid):
## `invalid utf-8 sequence of {len} bytes from index {valid_up_to}`, or
## `incomplete utf-8 byte sequence from index {valid_up_to}` when the input
## ends mid-sequence. `len` is the maximal subpart of the ill-formed
## sequence, exactly as Rust's validator bounds it.
func rustUtf8Error*(bytes: string): string =
  let n = bytes.len
  var i = 0
  while i < n:
    let b0 = ord(bytes[i])
    if b0 < 0x80:
      inc i
      continue
    if b0 in 0xC2 .. 0xDF:
      if i + 1 >= n:
        return "incomplete utf-8 byte sequence from index " & $i
      if ord(bytes[i + 1]) notin 0x80 .. 0xBF:
        return "invalid utf-8 sequence of 1 bytes from index " & $i
      i += 2
      continue
    if b0 in 0xE0 .. 0xEF:
      let lo = if b0 == 0xE0: 0xA0 else: 0x80
      let hi = if b0 == 0xED: 0x9F else: 0xBF
      if i + 1 >= n:
        return "incomplete utf-8 byte sequence from index " & $i
      if ord(bytes[i + 1]) notin lo .. hi:
        return "invalid utf-8 sequence of 1 bytes from index " & $i
      if i + 2 >= n:
        return "incomplete utf-8 byte sequence from index " & $i
      if ord(bytes[i + 2]) notin 0x80 .. 0xBF:
        return "invalid utf-8 sequence of 2 bytes from index " & $i
      i += 3
      continue
    if b0 in 0xF0 .. 0xF4:
      let lo = if b0 == 0xF0: 0x90 else: 0x80
      let hi = if b0 == 0xF4: 0x8F else: 0xBF
      if i + 1 >= n:
        return "incomplete utf-8 byte sequence from index " & $i
      if ord(bytes[i + 1]) notin lo .. hi:
        return "invalid utf-8 sequence of 1 bytes from index " & $i
      if i + 2 >= n:
        return "incomplete utf-8 byte sequence from index " & $i
      if ord(bytes[i + 2]) notin 0x80 .. 0xBF:
        return "invalid utf-8 sequence of 2 bytes from index " & $i
      if i + 3 >= n:
        return "incomplete utf-8 byte sequence from index " & $i
      if ord(bytes[i + 3]) notin 0x80 .. 0xBF:
        return "invalid utf-8 sequence of 3 bytes from index " & $i
      i += 4
      continue
    return "invalid utf-8 sequence of 1 bytes from index " & $i
  ""

## Rust `CadError` `Display` text for an exception raised by this crate.
func cadErrorMessage*(e: ref CatchableError): string =
  if e of StepParseError:
    "STEP parse error: " & e.msg
  elif e of NurbsError:
    "NURBS error: " & e.msg
  elif e of InvalidOptionError:
    "invalid CNC profile or option: " & e.msg
  elif e of InvalidFitError:
    "ISO 286 fit error: " & e.msg
  elif e of InvalidGeometryError:
    "invalid or empty geometry: " & e.msg
  elif e of CadExportError:
    "export error: " & e.msg
  elif e of CadSceneError:
    "scene error: " & e.msg
  elif e of LangError:
    "drawingbadger-lang evaluation error: " & e.msg
  elif e of CadIoError:
    "I/O error: " & e.msg
  else:
    e.msg
