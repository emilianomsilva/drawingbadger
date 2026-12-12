## Print error hierarchy.
##
## Port of the `PrintError` enum in `drawingbadger-print/src/lib.rs`. Rust models
## failures with `Result`; the Nim port uses a typed exception hierarchy
## caught at the CLI/MCP boundary. Message text matches the Rust
## `thiserror` variants exactly:
##   UnknownPrinter  -> "unknown printer profile '<id>'"
##   UnknownMaterial -> "unknown material profile '<id>'"
##   UnknownHeatInsert -> "unknown heat-set insert spec '<id>'"
##   InvalidUnit     -> "invalid unit or scale: <detail>"
##   InvalidMesh     -> "invalid or empty mesh: <detail>"
##   Render          -> "render error: <detail>"
##   Export          -> "export error: <detail>"
##   Scene           -> "scene error: <detail>" (core SceneError text)
##   Lang            -> "drawingbadger-lang evaluation error: <detail>"
##   Io              -> "I/O error: <detail>"

import ../core/errors

type
  PrintError* = object of CatchableError
  UnknownPrinterError* = object of PrintError
  UnknownMaterialError* = object of PrintError
  UnknownHeatInsertError* = object of PrintError
  InvalidUnitError* = object of PrintError
  InvalidMeshError* = object of PrintError
  RenderError* = object of PrintError
  ExportPrintError* = object of PrintError
  ScenePrintError* = object of PrintError
  LangPrintError* = object of PrintError
  IoPrintError* = object of PrintError

func unknownPrinter*(id: string) {.noreturn.} =
  raise newException(UnknownPrinterError, "unknown printer profile '" & id & "'")

func unknownMaterial*(id: string) {.noreturn.} =
  raise newException(UnknownMaterialError, "unknown material profile '" & id & "'")

func unknownHeatInsert*(id: string) {.noreturn.} =
  raise newException(
    UnknownHeatInsertError, "unknown heat-set insert spec '" & id & "'")

func invalidUnit*(detail: string) {.noreturn.} =
  raise newException(InvalidUnitError, "invalid unit or scale: " & detail)

func invalidMesh*(detail: string) {.noreturn.} =
  raise newException(InvalidMeshError, "invalid or empty mesh: " & detail)

func renderError*(detail: string) {.noreturn.} =
  raise newException(RenderError, "render error: " & detail)

func exportError*(detail: string) {.noreturn.} =
  raise newException(ExportPrintError, "export error: " & detail)

func scenePrintError*(detail: string) {.noreturn.} =
  raise newException(ScenePrintError, "scene error: " & detail)

func langError*(detail: string) {.noreturn.} =
  raise newException(LangPrintError, "drawingbadger-lang evaluation error: " & detail)

func ioError*(detail: string) {.noreturn.} =
  raise newException(IoPrintError, "I/O error: " & detail)

## Wrap a core `DrawingbadgerError` (scene/lang/import/export failures) the way the
## Rust `#[from]` conversions do. Kept for boundary use in `lib.nim`; the
## direct constructors above are preferred inside the print modules.
func wrapScene*(e: ref DrawingbadgerError): ref ScenePrintError =
  newException(ScenePrintError, "scene error: " & e.msg)
