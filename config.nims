# Strict-by-default compiler profile for builderbadger.
# Keep unsafe escape hatches confined to explicit FFI modules.
#
# Nim only reads the config file next to the main source file, so
# `src/config.nims` and `tests/config.nims` include this one.

switch("path", "src")
switch("mm", "orc")
switch("styleCheck", "error")
switch("hints", "off")

# Warnings are errors. Nim has no `warningAsError:all:on` (only
# `all:off`), so every warning the active compiler knows is promoted
# here. `tests/tstrict_warnings.nim` cross-checks this list against
# `nim --warnings:list` and fails when a compiler upgrade adds one.
const warningsAsErrors = [
  "CannotOpenFile",
  "OctalEscape",
  "XIsNeverRead",
  "XmightNotBeenInit",
  "Deprecated",
  "ConfigDeprecated",
  "DotLikeOps",
  "SmallLshouldNotBeUsed",
  "UnknownMagic",
  "RedefinitionOfLabel",
  "UnknownSubstitutionX",
  "AmbiguousLink",
  "BrokenLink",
  "LanguageXNotSupported",
  "FieldXNotSupported",
  "UnusedImportdoc",
  "warnRstStyle",
  "CommentXIgnored",
  "TypelessParam",
  "UseBase",
  "WriteToForeignHeap",
  "UnsafeCode",
  "UnusedImport",
  "InheritFromException",
  "EachIdentIsTuple",
  "UnsafeSetLen",
  "UnsafeDefault",
  "ProveInit",
  "ProveField",
  "ProveIndex",
  "UnreachableElse",
  "UnreachableCode",
  "IndexCheck",
  "GcUnsafe",
  "GcUnsafe2",
  "Uninit",
  "GcMem",
  "Destructor",
  "LockLevel",
  "ResultShadowed",
  "Spacing",
  "CaseTransition",
  "CycleCreated",
  "ObservableStores",
  "StrictNotNil",
  "ResultUsed",
  "CannotOpen",
  "FileChanged",
  "EnumConv",
  "AnyEnumConv",
  "HoleEnumConv",
  "CStringConv",
  "PtrToCstringConv",
  "Effect",
  "CastSizes",
  "AboveMaxSizeSet",
  "ImplicitTemplateRedefinition",
  "UnnamedBreak",
  "StmtListLambda",
  "BareExcept",
  "ImplicitDefaultValue",
  "IgnoredSymbolInjection",
  "StdPrefix",
  "UnknownNotes",
  "LongLiterals",
  "User",
  "GlobalVarConstructorTemporary",
  "ImplicitRangeConversion",
  "SystemRangeConversion",
  "InvalidCmpOp",
  "ImplicitCyclicImport",
]
for w in warningsAsErrors:
  switch("warningAsError", w & ":on")
