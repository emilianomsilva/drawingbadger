## BIM surface integration: CLI and MCP IFC export end to end.

import std/[json, options, os, strutils, tables, unittest]

import builderbadger/cli/[engine, exporting]
import builderbadger/mcp/server

const MiniScript = """
units("mm")
parede = box(4000, 200, 2600) | translate(0, 0, 1300) | bim(ifc="IfcWall", storey="Térreo", material="Concrete", load_bearing=true)
telhado = box(4504, 6000, 100) | rotate(0, -30, 0) | translate(-1950, 0, 3926) | bim(ifc="IfcRoof", storey="Térreo", material="Wood", roof_type="GABLE")
"""

proc tempDir(): string =
  let d = getTempDir() / ("builderbadger-bim-surfaces-" & $getCurrentProcessId())
  createDir(d)
  d

suite "BIM CLI export":
  test "scene IFC export carries bim metadata":
    let outcome = evaluateScript(MiniScript, defaultEvalSettings())
    check outcome.partAttrs["parede"]["ifc"] == "IfcWall"
    check outcome.partAttrs["parede"]["storey"] == "Térreo"
    let path = tempDir() / "house.ifc"
    writeIfcScene(outcome.parts, outcome.instances, path, outcome.unit,
      outcome.partAttrs, outcome.partGroups)
    let text = readFile(path)
    check text.contains("IFCWALL(")
    check text.contains("IFCROOF(")
    check text.contains(".GABLE.")
    check text.contains("T\\X2\\00E9rreo")
    check "Térreo" notin text
    check "LoadBearing" in text

  test "single-part IFC export uses the last part":
    let outcome = evaluateScript(MiniScript, defaultEvalSettings())
    let path = tempDir() / "roof_only.ifc"
    writeIfcLast(outcome.parts, path, outcome.unit,
      outcome.partAttrs, outcome.partGroups)
    let text = readFile(path)
    check text.contains("IFCROOF(")
    check "IFCWALL(" notin text

suite "BIM MCP export":
  test "export tool writes IFC for a scene":
    var st = newServerState()
    let evalReq = %*{
      "jsonrpc": "2.0", "id": 1, "method": "tools/call",
      "params": {"name": "eval", "arguments": {"code": MiniScript}},
    }
    let evalResp = st.dispatch(evalReq).get
    check evalResp["result"]["isError"].getBool() == false
    let path = tempDir() / "mcp_house.ifc"
    let exportReq = %*{
      "jsonrpc": "2.0", "id": 2, "method": "tools/call",
      "params": {"name": "export", "arguments": {"path": path, "scene": true}},
    }
    let resp = st.dispatch(exportReq).get
    check resp["result"]["isError"].getBool() == false
    let textOut = resp["result"]["content"][0]["text"].getStr()
    check "IFC scene" in textOut
    let text = readFile(path)
    check text.contains("IFCWALL(")
    check text.contains("IFCROOF(")
    check text.contains("T\\X2\\00E9rreo")
