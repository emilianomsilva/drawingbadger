## Shared error hierarchy for the builderbadger kernel and surfaces.
##
## Rust models expected failures with `Result`. Nim's generic `Result`
## cannot infer type parameters that only appear in the return type, so the
## port uses a typed exception hierarchy instead, caught at the CLI/MCP
## boundary. Annotate fallible procs with `.raises: [...]` where practical.

type
  ScultaError* = object of CatchableError
  ParseError* = object of ScultaError
  OpError* = object of ScultaError
  ImportError* = object of ScultaError
  ExportError* = object of ScultaError
  SceneError* = object of ScultaError
