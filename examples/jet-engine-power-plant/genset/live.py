"""Send finished parts to the live viewer.

Each unique part is written once as a triangle mesh plus a list of placements, so thousands of
identical blades or bolts cost one mesh. The CAD solids themselves are never touched.
"""
from __future__ import annotations

import json
import os
import struct
import time
from pathlib import Path

import numpy as np
from OCP.BRep import BRep_Tool
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.TopAbs import TopAbs_ShapeEnum, TopAbs_Orientation
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS

DATA = Path(__file__).resolve().parents[1] / "live" / "data"
_as_face = getattr(TopoDS, "Face_s", None) or TopoDS.Face


def mesh(shape, tol: float = 1.0, ang: float = 0.35):
    """Triangulate a shape. Vertices are kept per face, which keeps edges crisp and curves smooth."""
    topo = shape.wrapped
    BRepMesh_IncrementalMesh(topo, tol, False, ang, True)
    verts, tris, base = [], [], 0
    exp = TopExp_Explorer(topo, TopAbs_ShapeEnum.TopAbs_FACE)
    while exp.More():
        face = _as_face(exp.Current())
        loc = TopLoc_Location()
        tri = BRep_Tool.Triangulation_s(face, loc)
        if tri is not None:
            n = tri.NbNodes()
            p = np.empty((n, 3))
            for i in range(1, n + 1):
                q = tri.Node(i)
                p[i - 1] = q.X(), q.Y(), q.Z()
            if not loc.IsIdentity():
                m = trsf_matrix(loc.Transformation())
                p = p @ m[:3, :3].T + m[:3, 3]
            t = np.empty((tri.NbTriangles(), 3), dtype=np.int64)
            for i in range(1, len(t) + 1):
                t[i - 1] = tri.Triangle(i).Get()
            t -= 1
            if face.Orientation() == TopAbs_Orientation.TopAbs_REVERSED:
                t = t[:, ::-1]
            verts.append(p)
            tris.append(t + base)
            base += n
        exp.Next()
    if not verts:
        raise ValueError("shape has no faces to draw")
    v, t = np.vstack(verts), np.vstack(tris)
    a, b, c = v[t[:, 0]], v[t[:, 1]], v[t[:, 2]]
    fn = np.cross(b - a, c - a)
    nrm = np.zeros_like(v)
    for k in range(3):
        np.add.at(nrm, t[:, k], fn)
    ln = np.linalg.norm(nrm, axis=1, keepdims=True)
    nrm /= np.where(ln > 0, ln, 1)
    return v, nrm, t


def trsf_matrix(trsf) -> np.ndarray:
    m = np.eye(4)
    for r in range(3):
        for c in range(4):
            m[r, c] = trsf.Value(r + 1, c + 1)
    return m


def loc_matrix(location) -> np.ndarray:
    return trsf_matrix(location.wrapped.Transformation())


def write_part(sub: str, pid: str, header: dict, v, nrm, t, matrices) -> int:
    """Write one part file. The final rename is atomic, so the viewer never reads half a file."""
    inst = np.asarray(matrices, dtype=np.float32).reshape(-1, 4, 4).transpose(0, 2, 1)  # column-major
    head = dict(header, id=pid, sub=sub, nv=len(v), ni=int(t.size), n=len(inst))
    raw = json.dumps(head, separators=(",", ":")).encode()
    raw += b" " * (-len(raw) % 4)
    n8 = np.zeros((len(v), 4), dtype=np.int8)
    n8[:, :3] = np.round(nrm * 127)
    blob = b"".join([b"GSP1", struct.pack("<I", len(raw)), raw, v.astype("<f4").tobytes(),
                     n8.tobytes(), t.astype("<u4").tobytes(), inst.astype("<f4").tobytes()])
    folder = DATA / sub
    folder.mkdir(parents=True, exist_ok=True)
    tmp = folder / f"{pid}.{os.getpid()}.tmp"
    tmp.write_bytes(blob)
    _replace(tmp, folder / f"{pid}.part")
    return len(blob)


def _replace(src: Path, dst: Path):
    for attempt in range(40):  # Windows refuses the rename while the server is reading the old file
        try:
            os.replace(src, dst)
            return
        except PermissionError:
            time.sleep(0.05)
    os.replace(src, dst)


def say(who: str, text: str):
    """Add a line to the activity feed. `who` is the subsystem doing the work."""
    folder = DATA / "_feed"
    folder.mkdir(parents=True, exist_ok=True)
    with open(folder / f"{who}.jsonl", "a", encoding="utf-8") as f:
        f.write(json.dumps({"t": time.time(), "who": who, "text": text}) + "\n")


def set_meta(**kw):
    """Merge headline information (title, facts, subsystem names) shown by the viewer."""
    DATA.mkdir(parents=True, exist_ok=True)
    path = DATA / "_meta.json"
    meta = json.loads(path.read_text(encoding="utf-8")) if path.exists() else {}
    for k, val in kw.items():
        if isinstance(val, dict) and isinstance(meta.get(k), dict):
            meta[k].update(val)
        else:
            meta[k] = val
    tmp = DATA / f"_meta.{os.getpid()}.tmp"
    tmp.write_text(json.dumps(meta, indent=1), encoding="utf-8")
    _replace(tmp, path)


def clear(sub: str):
    """Remove a subsystem's parts from the viewer before rebuilding it."""
    folder = DATA / sub
    if folder.exists():
        for f in folder.glob("*.part"):
            f.unlink(missing_ok=True)
