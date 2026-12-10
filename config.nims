# Strict-by-default compiler profile for builderbadger.
# Keep unsafe escape hatches confined to explicit FFI modules.
#
# Nim only reads the config file next to the main source file, so
# `src/config.nims` and `tests/config.nims` include this one.

switch("path", "src")
switch("mm", "orc")
switch("styleCheck", "error")
switch("hints", "off")

# Nim has no global "warnings as errors"; promote the ones that matter.
const strictWarnings = [
  "UnusedImport",
  "XIsNeverRead",
  "XmightNotBeenInit",
  "BareExcept",
  "CStringConv",
  "PtrToCstringConv",
  "CastSizes",
  "ImplicitRangeConversion",
  "ImplicitDefaultValue",
  "CaseTransition",
  "HoleEnumConv",
  "UnreachableElse",
  "UnsafeCode",
  "ResultShadowed",
]
for w in strictWarnings:
  switch("warningAsError", w & ":on")
