## Operating-system error text in the reference's Rust style
## (`No such file or directory (os error 2)`).
##
## Formatting is core's single source (`core/fs_roots.rustIoErrorText`);
## this module only owns the capture timing: `rustIoReasonForPath` reads
## the errno before its own `dirExists` stat clobbers it.

import std/os

import ../core/fs_roots

## Human-readable reason for the last OS error.
proc rustIoReason*(): string =
  rustIoErrorText(int(osLastError()))

## Reason for a failed read of `path`. Nim's `readFile` on a directory raises
## with errno 0, so name the directory case explicitly (Rust reports 21).
proc rustIoReasonForPath*(path: string): string =
  let reason = rustIoReason() # capture errno before the stat below clobbers it
  if dirExists(path):
    "Is a directory (os error 21)"
  else:
    reason
