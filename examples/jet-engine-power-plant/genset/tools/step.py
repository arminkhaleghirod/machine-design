"""Write STEP files that keep the assembly tree, part names, colours and shared instances.

  python -m genset.tools.step gearbox couplings         one file per subsystem in out/step/
  python -m genset.tools.step --all                     every subsystem, in parallel, plus the full package file
Repeated parts are stored once and placed many times, so files stay small and import as a proper assembly.
"""
from __future__ import annotations

import json
import re
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

BUILD = Path(__file__).resolve().parents[2] / "build"
OUT = Path(__file__).resolve().parents[2] / "out" / "step"
FINISH = {k: (int(c, 16), m) for k, c, m in re.findall(r"(\w+):\[0x([0-9a-f]{6}),([\d.]+)", (Path(__file__).resolve().parents[2] / "live" / "viewer.js").read_text(encoding="utf-8"))}


def write(subs, path, title):
    """One STEP file holding the given subsystems."""
    import numpy as np
    from build123d import import_brep
    from OCP.gp import gp_Trsf
    from OCP.IFSelect import IFSelect_ReturnStatus
    from OCP.Interface import Interface_Static
    from OCP.Quantity import Quantity_Color, Quantity_TOC_sRGB
    from OCP.STEPCAFControl import STEPCAFControl_Writer
    from OCP.STEPControl import STEPControl_StepModelType
    from OCP.TCollection import TCollection_ExtendedString
    from OCP.TDataStd import TDataStd_Name
    from OCP.TDocStd import TDocStd_Document
    from OCP.TopLoc import TopLoc_Location
    from OCP.XCAFApp import XCAFApp_Application
    from OCP.XCAFDoc import XCAFDoc_ColorType, XCAFDoc_DocumentTool
    from genset.tools.clash import rigid
    static = lambda cls, n: getattr(cls, n + "_s", None) or getattr(cls, n)
    t0 = time.time()
    app = static(XCAFApp_Application, "GetApplication")()
    doc = TDocStd_Document(TCollection_ExtendedString("XmlXCAF"))
    app.NewDocument(TCollection_ExtendedString("MDTV-XCAF"), doc)
    st = static(XCAFDoc_DocumentTool, "ShapeTool")(doc.Main())
    ct = static(XCAFDoc_DocumentTool, "ColorTool")(doc.Main())
    name = lambda lab, s: static(TDataStd_Name, "Set")(lab, TCollection_ExtendedString(s))
    root = st.NewShape()
    name(root, title)
    pieces = 0
    for sub in subs:
        data = json.loads((BUILD / sub / "items.json").read_text(encoding="utf-8"))
        asm = st.NewShape() if len(subs) > 1 else root
        if len(subs) > 1:
            name(asm, sub)
        for i in data["items"]:
            lab = st.AddShape(import_brep(BUILD / sub / f"{i['pn']}.brep").wrapped, False)
            name(lab, f"{i['pn']} {i['name']}".encode("ascii", "replace").decode())
            rgb = FINISH.get(i["finish"], (0x9AA3AA, "1"))[0]
            ct.SetColor(lab, Quantity_Color((rgb >> 16) / 255, (rgb >> 8 & 255) / 255, (rgb & 255) / 255, Quantity_TOC_sRGB), XCAFDoc_ColorType.XCAFDoc_ColorSurf)
            for m in i["matrices"]:
                t = gp_Trsf()
                t.SetValues(*[float(v) for v in rigid(m)[:3].ravel()])
                st.AddComponent(asm, lab, TopLoc_Location(t))
                pieces += 1
        if len(subs) > 1:
            st.AddComponent(root, asm, TopLoc_Location())
    st.UpdateAssemblies()
    w = STEPCAFControl_Writer()
    w.SetNameMode(True)
    w.SetColorMode(True)
    static(Interface_Static, "SetCVal")("write.step.schema", "AP214IS")
    static(Interface_Static, "SetCVal")("write.step.product.name", title)
    w.Transfer(doc, STEPControl_StepModelType.STEPControl_AsIs)
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    if w.Write(str(path)) != IFSelect_ReturnStatus.IFSelect_RetDone:
        raise RuntimeError(f"could not write {path}")
    return f"{path.name}: {pieces} pieces, {path.stat().st_size/1e6:.1f} MB, {time.time()-t0:.0f} s"


def main(args):
    have = sorted(p.parent.name for p in BUILD.glob("*/items.json") if p.parent.name != "setup" or __import__("os").environ.get("SETUP"))
    jobs = [([s], OUT / f"{s}.step", s) for s in (have if "--all" in args else [a for a in args if not a.startswith("-")])]
    if "--all" in args:
        jobs.insert(0, (have, OUT / "_full_package.step", "Jet engine generator package"))
    with ProcessPoolExecutor(min(6, len(jobs))) as ex:
        for r in ex.map(write, *zip(*jobs)):
            print(r)


if __name__ == "__main__":
    main(sys.argv[1:])
