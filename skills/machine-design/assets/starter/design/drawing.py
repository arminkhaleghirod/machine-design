"""Manufacturing drawings: projected views, sections, dimensions, tolerances and a title block, printed to PDF.

Sheets are ISO sizes in millimetres, first drawn as SVG and printed through the browser engine, so everything stays vector.
Model coordinates on a view are (u, v): u to the right, v up. Sheet coordinates are millimetres from the top left.

  View      exact views and sections of one part (every shape on its own)
  Proj      exact view of several parts together, so that they hide each other; parts can be cut or left whole
  MeshView  fast view of whole assemblies from the published model, with true hidden line removal
  Sheet     the paper: views, dimensions, tables, notes, title block. Sheet.lint() lists text that overlaps or leaves the frame
  book      print sheets to one PDF;  png  print one sheet to a picture
"""
from __future__ import annotations

import datetime
import html
import json
import math
import re
import shutil
import struct
import subprocess
import tempfile
from functools import lru_cache
from pathlib import Path

import numpy as np
from build123d import Compound, GeomType, Location, Plane, Solid, Vector

SIZES = {"A4": (297, 210), "A3": (420, 297), "A2": (594, 420), "A1": (841, 594), "A0": (1189, 841)}
TEXT = {"A4": 2.8, "A3": 3.0, "A2": 3.2, "A1": 3.9, "A0": 5.0}          # normal lettering height on each sheet size
BLOCK = {"A4": 0.9, "A3": 1.0, "A2": 1.0, "A1": 1.22, "A0": 1.6}        # size of the title block
DIRS = {  # name: (camera direction from the part, up)
    "side": ((0, -1, 0), (0, 0, 1)), "far": ((0, 1, 0), (0, 0, 1)), "top": ((0, 0, 1), (0, 1, 0)), "bottom": ((0, 0, -1), (0, -1, 0)),
    "aft": ((1, 0, 0), (0, 0, 1)), "front": ((-1, 0, 0), (0, 0, 1)), "iso": ((-1, -1.15, 0.8), (0, 0, 1)), "iso2": ((1, -1.15, 0.8), (0, 0, 1))}
SCALES = (10, 5, 4, 2, 1, 1 / 2, 1 / 2.5, 1 / 4, 1 / 5, 1 / 7.5, 1 / 8, 1 / 10, 1 / 12.5, 1 / 15, 1 / 20, 1 / 25, 1 / 30, 1 / 40, 1 / 50, 1 / 60, 1 / 75, 1 / 100)
FONTS = "Bahnschrift, Segoe UI, Segoe UI Symbol, Arial, sans-serif"


def scale_text(s):
    """The scale of a view as it is written on the sheet, worked out from the number the view was drawn with."""
    if s >= 1:
        return f"{s:g}:1"
    return f"1:{round(1 / s, 3):g}"


@lru_cache(maxsize=None)
def _font(bold):
    from PIL import ImageFont
    f = None
    for n in ("bahnschrift.ttf", "segoeui.ttf", "arial.ttf", "Helvetica.ttc", "DejaVuSans.ttf"):          # measured with what the browser will print with
        try:
            f = ImageFont.truetype(n, 200)
            break
        except OSError:
            continue
    if f is None:
        return ImageFont.load_default(200)
    try:
        f.set_variation_by_axes([600 if bold else 400, 100])
    except Exception:
        pass
    return f


@lru_cache(maxsize=20000)
def text_w(s, size=1.0, bold=False):
    """Printed width of a line of lettering, mm."""
    try:
        return _font(bold).getlength(str(s)) / 200 * size
    except Exception:
        return len(str(s)) * size * 0.52


def wrap(s, width, size, bold=False):
    """Split a text into lines no wider than width."""
    out, cur = [], ""
    for w in str(s).split():
        t = (cur + " " + w).strip()
        if cur and text_w(t, size, bold) > width:
            out.append(cur)
            cur = w
        else:
            cur = t
    return out + [cur]


def _poly(edge, tol=0.05):
    """An edge as a list of 2D points."""
    if edge.geom_type == GeomType.LINE:
        n = 2
    else:
        n = int(min(90, max(8, edge.length / max(tol * 40, 0.4))))
        if edge.geom_type == GeomType.CIRCLE:
            n = max(n, 24)
    return [(p.X, p.Y) for p in (edge.position_at(i / (n - 1)) for i in range(n))]


def _curve(edge, tol):
    """An OCC edge as 2D points, dense only where it bends."""
    from OCP.BRepAdaptor import BRepAdaptor_Curve
    from OCP.GCPnts import GCPnts_TangentialDeflection
    c = BRepAdaptor_Curve(edge)
    q = GCPnts_TangentialDeflection(c, 0.12, tol)
    return [(p.X(), p.Y()) for p in (q.Value(i + 1) for i in range(q.NbPoints()))]


def _face(s):
    from OCP.TopoDS import TopoDS
    return getattr(TopoDS, "Face_s", None)(s) if hasattr(TopoDS, "Face_s") else TopoDS.Face(s)


def _edge(s):
    from OCP.TopoDS import TopoDS
    return getattr(TopoDS, "Edge_s", None)(s) if hasattr(TopoDS, "Edge_s") else TopoDS.Edge(s)


def _edges_of(compound, tol):
    from OCP.BRepLib import BRepLib
    from OCP.TopAbs import TopAbs_EDGE
    from OCP.TopExp import TopExp_Explorer
    if compound is None or compound.IsNull():
        return []
    BRepLib.BuildCurves3d_s(compound)
    out, ex = [], TopExp_Explorer(compound, TopAbs_EDGE)
    while ex.More():
        out.append(_curve(_edge(ex.Current()), tol))
        ex.Next()
    return out


def hlr(shape, origin, right, d, tol):
    """Hidden line removal of one shape. Returns lists of 2D polylines: visible edges, visible tangent edges, hidden edges."""
    from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt
    from OCP.HLRAlgo import HLRAlgo_Projector
    from OCP.HLRBRep import HLRBRep_Algo, HLRBRep_HLRToShape
    a = HLRBRep_Algo()
    a.Add(shape.wrapped)
    a.Projector(HLRAlgo_Projector(gp_Ax2(gp_Pnt(*origin), gp_Dir(*d), gp_Dir(*right))))
    a.Update()
    a.Hide()
    s = HLRBRep_HLRToShape(a)
    vis = _edges_of(s.VCompound(), tol) + _edges_of(s.OutLineVCompound(), tol)
    return vis, _edges_of(s.Rg1LineVCompound(), tol), _edges_of(s.HCompound(), tol) + _edges_of(s.OutLineHCompound(), tol)


class View:
    """A projection of one or more solids, or a half section when cut is given."""

    def __init__(self, shapes, direction="side", scale=0.2, at=(100, 100), cut=None, hidden=False, center=None, hatch=45, tol=0.05):
        self._frame(direction, scale, at, center)
        shapes = shapes if isinstance(shapes, (list, tuple)) else [shapes]
        d = self.dir
        for s in shapes:
            if cut is not None:                              # keep the half away from the camera, hatch what the plane slices
                s = self._half(s, cut, hatch)
            v, h = s.project_to_viewport(tuple(self.o + d * 1e5), viewport_up=tuple(self.up), look_at=tuple(self.o))
            self.vis += [_poly(e, tol / scale) for e in v]
            if hidden:
                self.hid += [_poly(e, tol / scale) for e in h]

    def _frame(self, direction, scale, at, center):
        d, up = DIRS[direction] if isinstance(direction, str) else direction
        self.scale, self.at = scale, at
        d, up = Vector(*d).normalized(), Vector(*up)
        self.right = up.cross(d).normalized()
        self.up = d.cross(self.right).normalized()
        self.dir = d
        self.o = Vector(*(center or (0, 0, 0)))
        self.vis, self.hid, self.faces, self.thin, self.bold = [], [], [], [], []

    def _half(self, s, cut, hatch, gap=None):
        """Cut a solid at a plane this far toward the camera, note the cut faces for hatching and return what is left."""
        big = 4e4
        d = self.dir
        pl = Plane(origin=self.o + d * cut, x_dir=self.right, z_dir=d)
        sec = s.intersect(pl)
        half = Solid.make_box(big, big, big).moved(Location(pl) * Location((-big / 2, -big / 2, 0)))
        r = s.cut(half)
        for f in (sec.faces() if sec is not None and hasattr(sec, "faces") else []):
            self.faces.append(([self._loop(w) for w in [f.outer_wire(), *f.inner_wires()]], hatch) if gap is None else ([self._loop(w) for w in [f.outer_wire(), *f.inner_wires()]], hatch, gap))
        return r

    def _loop(self, w):
        """Outline of a cut face, true to the curves."""
        from OCP.BRepAdaptor import BRepAdaptor_Curve
        from OCP.BRepTools import BRepTools_WireExplorer
        from OCP.GCPnts import GCPnts_TangentialDeflection
        from OCP.TopAbs import TopAbs_REVERSED
        pts, ex = [], BRepTools_WireExplorer(w.wrapped)
        while ex.More():
            e = ex.Current()
            q = GCPnts_TangentialDeflection(BRepAdaptor_Curve(e), 0.10, 0.04 / self.scale)
            p = [self._uv((v.X(), v.Y(), v.Z())) for v in (q.Value(i + 1) for i in range(q.NbPoints()))]
            pts += (p[::-1] if e.Orientation() == TopAbs_REVERSED else p)[:-1]
            ex.Next()
        return pts

    def _uv(self, p):
        q = Vector(*p) - self.o
        return q.dot(self.right), q.dot(self.up)

    def bounds(self):
        a = np.array([p for l in self.vis + self.bold for p in l])
        return a.min(0), a.max(0)

    def xy(self, u, v):
        return self.at[0] + u * self.scale, self.at[1] - v * self.scale

    def move(self, x, y):
        self.at = (x, y)
        return self


class Proj(View):
    """Several parts in one view, hiding each other. parts: solids, or dicts with
    shape; cut (False leaves the part whole, as shafts, bolts and keys are drawn); hatch angle; gap between hatch lines in mm on paper."""

    def __init__(self, parts, direction="side", scale=0.2, at=(100, 100), cut=None, hidden=False, center=None, tol=0.04, smooth=True):
        self._frame(direction, scale, at, center)
        parts = parts if isinstance(parts, (list, tuple)) else [parts]
        rest = []
        for i, p in enumerate(parts):
            p = p if isinstance(p, dict) else dict(shape=p)
            s = p["shape"]
            for s in (s if isinstance(s, (list, tuple)) else [s]):
                if cut is not None and p.get("cut", True) is not False:
                    s = self._half(s, cut, p.get("hatch", 45), p.get("gap", 2.4))
                for q in (s if isinstance(s, (list, tuple)) else [s]):
                    rest += q.solids()
        c = Compound(children=rest) if len(rest) > 1 else rest[0]
        v, t, h = hlr(c, tuple(self.o), tuple(self.right), tuple(self.dir), tol / scale)
        if cut is not None and all(not isinstance(p, dict) or p.get("cut", True) is not False for p in parts):
            v, t = self._behind(v), self._behind(t)           # nothing stands in front of a cut face, so a line inside one is a slip of the solver
        self.vis += v
        if smooth:
            self.thin += t
        if hidden:
            self.hid += h


    def _behind(self, lines):
        """Drop lines that lie wholly inside a cut face."""
        out = []
        edges = [np.concatenate([np.stack([np.array(l), np.roll(np.array(l), -1, 0)], 1) for l in f[0]]) for f in self.faces]
        near = 0.12 / self.scale
        for l in lines:
            a = np.array(l, float)
            m = np.concatenate([(a[1:] + a[:-1]) / 2, a])
            gone = False
            for e in edges:
                p, q = e[:, 0], e[:, 1]
                x, y = m[:, 0, None], m[:, 1, None]
                with np.errstate(divide="ignore", invalid="ignore"):
                    hit = ((p[:, 1] > y) != (q[:, 1] > y)) & (x < (q[:, 0] - p[:, 0]) * (y - p[:, 1]) / (q[:, 1] - p[:, 1]) + p[:, 0])
                inside = hit.sum(1) % 2 == 1
                if not inside[:len(a) - 1].all():
                    continue
                d = q - p
                t = np.clip(((x - p[:, 0]) * d[:, 0] + (y - p[:, 1]) * d[:, 1]) / np.maximum((d**2).sum(1), 1e-12), 0, 1)
                far = np.hypot(p[:, 0] + t * d[:, 0] - x, p[:, 1] + t * d[:, 1] - y).min(1)
                if far[:len(a) - 1].min() > near:
                    gone = True
                    break
            if not gone:
                out.append(l)
        return out


# ================================================================ whole assemblies, from the published model
@lru_cache(maxsize=None)
def _items(sub):
    from .kit import BUILD
    return json.loads((BUILD / sub / "items.json").read_text(encoding="utf-8"))["items"]


@lru_cache(maxsize=4000)
def _mesh(sub, pn):
    """Triangles, feature edges and smooth edges of one part design, from the published model. Kept on disk until the part changes."""
    from .kit import CACHE
    from .live import DATA
    f = DATA / sub / f"{pn}.part"
    st = f.stat()
    name = re.sub(r"[^A-Za-z0-9._-]", "_", pn)
    out = CACHE / "dwg" / "mesh" / f"{sub}-{name}-{int(st.st_mtime)}-{st.st_size}.npz"
    if out.exists():
        try:
            z = np.load(out)
            return z["v"], z["t"], z["e"], z["s"], z["n0"], z["n1"]
        except Exception:
            pass
    raw = f.read_bytes()
    n = struct.unpack("<I", raw[4:8])[0]
    h = json.loads(raw[8:8 + n])
    V = np.frombuffer(raw, "<f4", h["nv"] * 3, 8 + n).reshape(-1, 3).astype(float)
    T = np.frombuffer(raw, "<u4", h["ni"], 8 + n + h["nv"] * 16).reshape(-1, 3).astype(np.int64)
    _, first, inv = np.unique(np.round(V, 2), axis=0, return_index=True, return_inverse=True)
    inv = inv.ravel()
    v, t = V[first], inv[T]
    ok = (t[:, 0] != t[:, 1]) & (t[:, 1] != t[:, 2]) & (t[:, 0] != t[:, 2])
    t, T = t[ok], T[ok]
    nn = np.cross(v[t[:, 1]] - v[t[:, 0]], v[t[:, 2]] - v[t[:, 0]])
    ln = np.linalg.norm(nn, axis=1)
    nn = nn / np.where(ln > 0, ln, 1)[:, None]
    e, o = np.concatenate([t[:, [0, 1]], t[:, [1, 2]], t[:, [2, 0]]]), np.concatenate([T[:, [0, 1]], T[:, [1, 2]], T[:, [2, 0]]])
    who = np.tile(np.arange(len(t)), 3)
    sw = e[:, 0] > e[:, 1]
    e[sw], o[sw] = e[sw][:, ::-1], o[sw][:, ::-1]
    q = np.lexsort((e[:, 1], e[:, 0]))
    e, o, who = e[q], o[q], who[q]
    a = np.flatnonzero((e[1:] == e[:-1]).all(1))
    n0, n1 = nn[who[a]], nn[who[a + 1]]
    cosw = (n0 * n1).sum(1)
    between = (o[a] != o[a + 1]).any(1)                       # each surface has corner points of its own, so shared ones mean one smooth surface
    sharp = (between & (cosw < 0.94)) | (cosw < 0.3)
    lone = np.ones(len(e), bool)
    lone[a] = lone[a + 1] = False
    r = (v.astype("f4"), t.astype("i4"), np.concatenate([e[a[sharp]], e[lone]]).astype("i4"), e[a[~sharp]].astype("i4"), n0[~sharp].astype("f4"), n1[~sharp].astype("f4"))
    out.parent.mkdir(parents=True, exist_ok=True)
    try:
        for old in out.parent.glob(f"{sub}-{name}-*.npz"):
            old.unlink(missing_ok=True)
        np.savez(out, v=r[0], t=r[1], e=r[2], s=r[3], n0=r[4], n1=r[5])
    except OSError:
        pass
    return r


@lru_cache(maxsize=None)
def _box(sub, pn):
    """Corners of a part design in its own axes, straight from the published file."""
    from .live import DATA
    raw = (DATA / sub / f"{pn}.part").read_bytes()
    n = struct.unpack("<I", raw[4:8])[0]
    h = json.loads(raw[8:8 + n])
    v = np.frombuffer(raw, "<f4", h["nv"] * 3, 8 + n).reshape(-1, 3)
    return v.min(0).astype(float), v.max(0).astype(float), h["ni"] // 3


def pick(subs, want=None, least=0.0):
    """Parts of the published model as (subsystem, item, placement numbers). want(sub, item) chooses; least drops parts shorter than this, mm."""
    out = []
    for sub in [subs] if isinstance(subs, str) else subs:
        for it in _items(sub):
            if want is None or want(sub, it):
                if least:
                    a, b, _ = _box(sub, it["pn"])
                    if np.linalg.norm(b - a) < least:
                        continue
                out.append((sub, it, range(len(it["matrices"]))))
    return out


def _depth(T, lo, k, W, H, D):
    """Add triangles seen along z to a depth picture D (flat array): the nearest surface at every dot. k: dots per mm, lo: lower left corner."""
    P = ((T[:, :, :2] - lo) * k + 3).astype("f4")
    Z = T[:, :, 2].astype("f4")
    A = (P[:, 1, 0] - P[:, 0, 0]) * (P[:, 2, 1] - P[:, 0, 1]) - (P[:, 2, 0] - P[:, 0, 0]) * (P[:, 1, 1] - P[:, 0, 1])
    ok = abs(A) > 1e-3
    P, Z, A = P[ok], Z[ok], A[ok]
    a = np.floor(P.min(1)).astype(np.int32)
    n = np.ceil(P.max(1)).astype(np.int32) - a + 1
    for q in range(3):                                          # corners as dots, so slivers are not lost
        ij = np.clip(P[:, q].round().astype(np.int64), 0, [W - 1, H - 1])
        np.maximum.at(D, ij[:, 1] * W + ij[:, 0], Z[:, q])
    steps = np.array([2, 3, 4, 6, 8, 12, 16, 24, 32, 48, 64, 96, 128, 192, 256, 384, 512, 768, 1024, 1536, 2048, 4096, 8192, 16384])
    cls = np.searchsorted(steps, n)                             # triangles of like width and height are filled together
    code = cls[:, 0] * 100 + cls[:, 1]
    order = np.argsort(code, kind="stable")
    cuts = np.flatnonzero(np.r_[True, np.diff(code[order]) != 0, True])
    for i0, i1 in zip(cuts[:-1], cuts[1:]):
        sel = order[i0:i1]
        cw, ch = int(steps[cls[sel[0], 0]]), int(steps[cls[sel[0], 1]])
        gx, gy = np.arange(cw, dtype=np.int32), np.arange(ch, dtype=np.int32)
        step = max(1, int(4e6 // (cw * ch)))
        for i in range(0, len(sel), step):
            j = sel[i:i + step]
            p, z, ar, o = P[j], Z[j], A[j][:, None, None], a[j]
            x = (o[:, 0, None] + gx[None]).astype("f4")
            y = (o[:, 1, None] + gy[None]).astype("f4")
            w0 = ((p[:, 1, 0, None] - x)[:, None, :] * (p[:, 2, 1, None] - y)[:, :, None] - (p[:, 2, 0, None] - x)[:, None, :] * (p[:, 1, 1, None] - y)[:, :, None]) / ar
            w1 = ((p[:, 2, 0, None] - x)[:, None, :] * (p[:, 0, 1, None] - y)[:, :, None] - (p[:, 0, 0, None] - x)[:, None, :] * (p[:, 2, 1, None] - y)[:, :, None]) / ar
            t, r, c = np.nonzero((w0 >= -1e-3) & (w1 >= -1e-3) & (w0 + w1 <= 1.001))
            u, v = w0[t, r, c], w1[t, r, c]
            d = u * z[t, 0] + v * z[t, 1] + (1 - u - v) * z[t, 2]
            ix = np.clip(o[t, 0] + c, 0, W - 1).astype(np.int64)
            iy = np.clip(o[t, 1] + r, 0, H - 1).astype(np.int64)
            np.maximum.at(D, iy * W + ix, d)


class MeshView(View):
    """Assembly view with hidden lines removed by a depth picture. Lines are true vectors taken from the solids' own edges.

    parts: from pick(). clip: ((axis vector), distance) pairs keep what lies on the low side of each plane. px: depth picture dots per sheet mm."""

    def __init__(self, parts, direction="side", scale=0.02, at=(100, 100), center=None, clip=(), px=9.0, eps=6.0, least=0.35, jump=250.0, outline=True):
        self._frame(direction, scale, at, center)
        R = np.array([tuple(self.right), tuple(self.up), tuple(self.dir)])
        o = np.array(tuple(self.o))
        k = scale * px
        inst = []                                              # every placed piece with the rectangle it can cover and its nearest point
        for sub, it, idx in parts:
            a, b, nt = _box(sub, it["pn"])
            c = np.array([[x, y, z, 1.0] for x in (a[0], b[0]) for y in (a[1], b[1]) for z in (a[2], b[2])])
            M = np.array(it["matrices"], float)[list(idx)]
            q = (np.einsum("nij,cj->nci", M[:, :3], c) - o) @ R.T
            for m, u, v in zip(M, q.min(1), q.max(1)):
                inst.append((sub, it["pn"], m, u, v, nt))
        lo = np.min([i[3][:2] for i in inst], 0)
        hi = np.max([i[4][:2] for i in inst], 0)
        W, H = (np.ceil((hi - lo) * k) + 8).astype(int)
        W, H = int(W), int(H)
        D = np.full(W * H, -1e9, "f4")
        pic = D.reshape(H, W)

        def hidden(u, v):
            x0, y0 = np.floor((u[:2] - lo) * k + 2).astype(int)
            x1, y1 = np.ceil((v[:2] - lo) * k + 5).astype(int)
            return pic[max(y0, 0):y1, max(x0, 0):x1].min() > v[2] + 1.0

        def placed(sub, pn, m):
            v, t, e, s, n0, n1 = _mesh(sub, pn)
            w = v @ m[:3, :3].T + m[:3, 3]
            return w, (w - o) @ R.T, t, e, s, n0, n1
        # simple parts that cover a lot go first; whatever is then wholly behind them is never worked on
        inst.sort(key=lambda i: i[5] / (np.prod((i[4] - i[3])[:2]) * k * k + 20))
        seen, i, tris = [], 0, 0
        while i < len(inst):
            T, n = [], 0
            while i < len(inst) and n < 60000:
                sub, pn, m, u, v, nt = inst[i]
                i += 1
                if hidden(u, v):
                    continue
                w, q, t, *_ = placed(sub, pn, m)
                keep = np.ones(len(t), bool)
                for ax, dist in clip:
                    keep &= (w @ np.array(ax, float))[t].max(1) <= dist + 1e-6
                if keep.any():
                    T.append(q[t[keep]]); n += int(keep.sum())
                    seen.append((sub, pn, m, u, v))
            if T:
                _depth(np.concatenate(T), lo, k, W, H, D)
                tris += n
        seg = []
        for sub, pn, m, u, v in seen:
            if hidden(u, v):
                continue
            w, q, t, e, s, n0, n1 = placed(sub, pn, m)
            if len(s):                                         # outline of round shapes: where the surface turns away from the eye
                c = R[2] @ m[:3, :3]
                e = np.concatenate([e, s[(n0 @ c > 0) != (n1 @ c > 0)]])
            for ax, dist in clip:
                e = e[(w @ np.array(ax, float))[e].max(1) <= dist + 1e-6]
            if len(e):
                seg.append(q[e])
        S, D = np.concatenate(seg), pic
        T = range(tris)
        from scipy.ndimage import maximum_filter, minimum_filter
        Dmin = minimum_filter(D, 3)                            # the farthest thing within one dot: an edge in front of that is seen
        # lines: walk along each edge and keep the stretches that are in front
        ln = np.linalg.norm(S[:, 1, :2] - S[:, 0, :2], axis=1) * k
        S, ln = S[ln > 0.35 * px * least], ln[ln > 0.35 * px * least]
        n = np.clip(np.ceil(ln / 2.0).astype(int) + 1, 2, 4000)
        self.res = (int(W), int(H), len(T), len(S))
        far = Dmin < -1e8
        for cnt in np.unique(n):
            G = S[n == cnt]
            for part in range(0, len(G), 20000):
                g = G[part:part + 20000]
                f = np.linspace(0, 1, cnt)[None, :, None]
                p = g[:, None, 0] * (1 - f) + g[:, None, 1] * f
                ix = np.clip(((p[:, :, 0] - lo[0]) * k + 3).round().astype(int), 0, W - 1)
                iy = np.clip(((p[:, :, 1] - lo[1]) * k + 3).round().astype(int), 0, H - 1)
                near = Dmin[iy, ix]
                ok = p[:, :, 2] >= near - eps
                rim = ok & ((p[:, :, 2] - near) > jump)
                for r, (vis, edge) in enumerate(zip(ok, rim)):
                    if not vis.any():
                        continue
                    self._runs(p[r], vis, edge if outline else None)
        self.vis, self.bold = _join(self.vis), _join(self.bold)

    def _runs(self, p, vis, edge):
        i, n = 0, len(vis)
        while i < n:
            if not vis[i]:
                i += 1
                continue
            j = i
            while j + 1 < n and vis[j + 1]:
                j += 1
            if j > i:
                heavy = edge is not None and edge[i:j + 1].mean() > 0.6
                (self.bold if heavy else self.vis).append([tuple(p[i, :2]), tuple(p[j, :2])])
            i = j + 1


def _join(segs, nd=2):
    """Chain segments that share end points and drop repeats, so the file stays small."""
    seen, out = set(), []
    for a, b in segs:
        ka, kb = (round(a[0], nd), round(a[1], nd)), (round(b[0], nd), round(b[1], nd))
        if ka == kb:
            continue
        key = (ka, kb) if ka < kb else (kb, ka)
        if key not in seen:
            seen.add(key)
            out.append((ka, kb))
    ends = {}
    for i, (a, b) in enumerate(out):
        ends.setdefault(a, []).append(i)
        ends.setdefault(b, []).append(i)
    used, chains = [False] * len(out), []
    for i, (a, b) in enumerate(out):
        if used[i]:
            continue
        used[i] = True
        c = [a, b]
        for side in (1, 0):
            while True:
                tip = c[-1] if side else c[0]
                nxt = [q for q in ends[tip] if not used[q]]
                if len(nxt) != 1 or len(ends[tip]) != 2:
                    break
                used[nxt[0]] = True
                p, q = out[nxt[0]]
                r = q if p == tip else p
                c = c + [r] if side else [r] + c
        chains.append(c)
    return chains


# ================================================================ the paper
SYM = {  # geometric tolerance symbols, drawn in a square of side 1 with the origin at its middle
    "runout": "M-.32 .36L.22 -.26M.22 -.26L.17 .02M.22 -.26L-.05 -.19", "total runout": "M-.46 .32L-.02 -.24M-.02 -.24L-.05 .0M-.02 -.24L-.26 -.18M-.02 .32L.42 -.24M.42 -.24L.39 .0M.42 -.24L.18 -.18M-.46 .32H-.02",
    "perpendicular": "M-.36 .32H.36M0 .32V-.36", "parallel": "M-.26 .34L.02 -.34M.0 .34L.28 -.34", "flat": "M-.42 .22H.18L.42 -.22H-.18Z", "cylindrical": "M-.38 .34L-.12 -.34M.12 .34L.38 -.34M.2 0a.2 .2 0 1 0 -.4 0a.2 .2 0 1 0 .4 0",
    "position": "M.27 0a.27 .27 0 1 0 -.54 0a.27 .27 0 1 0 .54 0M-.44 0H.44M0 -.44V.44", "concentric": "M.34 0a.34 .34 0 1 0 -.68 0a.34 .34 0 1 0 .68 0M.17 0a.17 .17 0 1 0 -.34 0a.17 .17 0 1 0 .34 0",
    "profile": "M-.36 .18a.36 .36 0 0 1 .72 0Z", "straight": "M-.4 0H.4"}


class Sheet:
    def __init__(self, number, title, *, size="A2", material="", mass=None, scale="", rev="A", notes=(), treatment="", finish="Ra 3.2 unless noted",
                 tolerance="ISO 2768-mK", sheet="1 of 1"):
        self.w, self.h = SIZES[size]
        self.size, self.number, self.title = size, number, title
        self.ts, self.k = TEXT[size], BLOCK[size]
        self.info = dict(material=material, mass=mass, scale=scale, rev=rev, treatment=treatment, finish=finish, tolerance=tolerance, sheet=sheet)
        self.notes = list(notes)
        self.el, self.defs = [], []
        self.n = 0
        self.tb, self.sg, self.views, self.quiet = [], [], [], False
        self.log = []                                          # every dimension printed: (view, kind, a, b, value, text)

    # ------------------------------------------------ primitives (sheet mm)
    def line(self, x1, y1, x2, y2, w=0.18, dash=None, color="#111"):
        self.sg.append((x1, y1, x2, y2, "line"))
        self.el.append(f'<line x1="{x1:.3f}" y1="{y1:.3f}" x2="{x2:.3f}" y2="{y2:.3f}" stroke="{color}" stroke-width="{w}"' + (f' stroke-dasharray="{dash}"' if dash else "") + "/>")

    def path(self, d, w=0.18, fill="none", dash=None, extra=""):
        self.el.append(f'<path d="{d}" fill="{fill}" stroke="{"#111" if w else "none"}" stroke-width="{w}" stroke-linejoin="round" stroke-linecap="round"' + (f' stroke-dasharray="{dash}"' if dash else "") + f" {extra}/>")

    def text(self, x, y, s, size=3.2, anchor="start", rot=0, bold=False, halo=False, color=None):
        r = f' transform="rotate({rot:.2f} {x:.2f} {y:.2f})"' if rot else ""
        k = ' stroke="#fff" stroke-width="1.1" paint-order="stroke"' if halo else ""
        c = f' fill="{color}"' if color else ""
        self.el.append(f'<text x="{x:.2f}" y="{y:.2f}" font-size="{size}" text-anchor="{anchor}"{" font-weight=" + chr(34) + "600" + chr(34) if bold else ""}{c}{k}{r}>{html.escape(str(s))}</text>')
        if str(s).strip():
            w = text_w(str(s), size, bold)
            x0 = {"start": 0.0, "middle": -w / 2, "end": -w}[anchor]
            t = math.radians(rot)
            c_, s_ = math.cos(t), math.sin(t)
            self.tb.append(([(x + a * c_ - b * s_, y + a * s_ + b * c_) for a, b in ((x0, -0.72 * size), (x0 + w, -0.72 * size), (x0 + w, 0.17 * size), (x0, 0.17 * size))], str(s), halo))

    def arrow(self, x, y, ang, L=2.6):
        a, b = math.radians(ang + 10), math.radians(ang - 10)
        self.el.append(f'<path d="M{x:.3f} {y:.3f}L{x+L*math.cos(a):.3f} {y+L*math.sin(a):.3f}L{x+L*math.cos(b):.3f} {y+L*math.sin(b):.3f}Z" fill="#111"/>')

    def circle(self, x, y, r, w=0.25, fill="none", dash=None):
        self.path(f"M{x-r:.3f} {y:.3f}a{r:.3f} {r:.3f} 0 1 0 {2*r:.3f} 0a{r:.3f} {r:.3f} 0 1 0 {-2*r:.3f} 0Z", w, fill, dash)

    def rect(self, x0, y0, x1, y1, w=0.25, fill="none", dash=None):
        self.path(f"M{x0:.2f} {y0:.2f}H{x1:.2f}V{y1:.2f}H{x0:.2f}Z", w, fill, dash)

    # ------------------------------------------------ views
    def hatch(self, loops, ang=45.0, gap=2.4, w=0.16):
        """Hatch lines clipped to a face given as closed loops in sheet mm (even-odd), as real lines."""
        t = math.radians(ang)
        c, s = math.cos(t), math.sin(t)
        ed = []
        for l in loops:
            q = np.array(l)
            q = np.stack([q[:, 0] * c + q[:, 1] * s, -q[:, 0] * s + q[:, 1] * c], 1)
            ed.append(np.stack([q, np.roll(q, -1, 0)], 1))
        ed = np.concatenate(ed)
        lo, hi = ed[:, :, 1].min(), ed[:, :, 1].max()
        d = []
        for y in np.arange(math.ceil(lo / gap) * gap, hi, gap):
            y += 1e-6
            a, b = ed[:, 0, 1], ed[:, 1, 1]
            m = (a <= y) != (b <= y)
            x = np.sort(ed[m, 0, 0] + (y - a[m]) / (b[m] - a[m]) * (ed[m, 1, 0] - ed[m, 0, 0]))
            for x0, x1 in zip(x[::2], x[1::2]):
                if x1 - x0 > 0.05:
                    d.append(f"M{x0*c-y*s:.2f} {x0*s+y*c:.2f}L{x1*c-y*s:.2f} {x1*s+y*c:.2f}")
        if d:
            self.path("".join(d), w)

    def view(self, v: View, label=None, label_dy=None, w=None, scale_note=None, thin=0.13, sub=None):
        f = lambda pts: "M" + "L".join("%.3f %.3f" % v.xy(*p) for p in pts)
        for loops, ang, *gap in v.faces:
            sl = [[v.xy(*p) for p in l] for l in loops]
            self.hatch(sl, ang, *(gap or (2.4,)))
            self.path("".join(f(l) + "Z" for l in loops), 0.5, extra='fill-rule="evenodd"')
        if v.hid:
            self.path("".join(f(p) for p in v.hid), 0.18, dash="1.8 0.9")
        if v.thin:
            self.path("".join(f(p) for p in v.thin), thin)
        if v.vis:
            self.path("".join(f(p) for p in v.vis), w or 0.42)
        if v.bold:
            self.path("".join(f(p) for p in v.bold), (w or 0.42) * 2.2)
        self.views.append(v)
        if label:
            lo, hi = v.bounds()
            x, _ = v.xy((lo[0] + hi[0]) / 2, 0)
            _, y = v.xy(0, lo[1])
            y += label_dy or 12
            self.text(x, y, label, self.ts * 1.3 if self.size != "A2" else 4.2, "middle", bold=True)
            if scale_note is not None or sub:
                s = "" if scale_note is None else f"Scale {scale_text(v.scale)}"
                self.text(x, y + self.ts * 1.5, " ".join(q for q in (s, sub or "") if q), self.ts, "middle")

    def heading(self, x, y, s, v=None, sub="", anchor="start"):
        """Title of a view at a chosen place, with its scale read from the view."""
        self.text(x, y, s, self.ts * 1.3, anchor, bold=True)
        t = ". ".join(q for q in (f"Scale {scale_text(v.scale)}" if v is not None else "", sub) if q)
        if t:
            self.text(x, y + self.ts * 1.5, t, self.ts, anchor)

    def centerline(self, v: View, a, b, over=5):
        (x1, y1), (x2, y2) = v.xy(*a), v.xy(*b)
        L = math.hypot(x2 - x1, y2 - y1) or 1
        ux, uy = (x2 - x1) / L * over, (y2 - y1) / L * over
        q = self.quiet
        self.line(x1 - ux, y1 - uy, x2 + ux, y2 + uy, 0.18, "7 1.4 1.4 1.4")
        self.sg[-1] = (*self.sg[-1][:4], "centre")
        self.quiet = q

    def pitch_circle(self, v, c, r):
        x, y = v.xy(*c)
        self.circle(x, y, r * v.scale, 0.18, dash="7 1.4 1.4 1.4")

    def cross(self, v, p, r=None, size=2.0):
        """Centre mark: short crossing lines at a hole or shaft centre. r in model mm draws them just past a circle."""
        x, y = v.xy(*p)
        q = (r * v.scale + 1.6) if r else size
        dash = "3 .8 .8 .8" if q > 5 else None
        self.line(x - q, y, x + q, y, 0.15, dash); self.line(x, y - q, x, y + q, 0.15, dash)
        self.sg[-1] = (*self.sg[-1][:4], "centre"); self.sg[-2] = (*self.sg[-2][:4], "centre")

    # ------------------------------------------------ dimensions (model coordinates on a view)
    def dim(self, v: View, a, b, off, text=None, *, axis=None, tol=None, prefix="", size=None, inside=True, shift=0.0, side=1, ref=False, fmt=None, level=None):
        """Linear dimension between model points a and b. axis "h" or "v" forces direction. off is in sheet mm: positive is up or right.
        inside=False puts the lettering outside the arrows; side=-1 on the left or upper end. shift moves the lettering along the line.
        level: sheet position of the dimension line itself (y for "h", x for "v") in place of off, so that several can share a row."""
        size = size or self.ts
        (x1, y1), (x2, y2) = v.xy(*a), v.xy(*b)
        axis = axis or ("h" if abs(x2 - x1) >= abs(y2 - y1) else "v")
        if level is not None:
            off = (min(y1, y2) - level if level < min(y1, y2) else max(y1, y2) - level) if axis == "h" else (level - max(x1, x2) if level > max(x1, x2) else level - min(x1, x2))
        val = abs(b[0] - a[0]) if axis == "h" else abs(b[1] - a[1])
        num = (fmt or "{:.3f}").format(val)
        s = prefix + (text if text is not None else num.rstrip("0").rstrip(".") if "." in num else num)      # only zeros after a decimal point may go
        s += f" {tol}" if tol else ""
        s = f"({s})" if ref else s
        self.log.append((v, "linear " + axis, a, b, val, s))
        tw = text_w(s, size)
        A = max(2.6, size * 0.8)
        if axis == "h":
            y = (min(y1, y2) - off) if off > 0 else (max(y1, y2) - off)
            for x, yy in ((x1, y1), (x2, y2)):
                self.line(x, yy + (-1 if off > 0 else 1), x, y + (-1.5 if off > 0 else 1.5))
            lo, hi = min(x1, x2), max(x1, x2)
            if hi - lo > tw + 2 * A + 1.5 and inside:
                self.line(lo, y, hi, y); self.arrow(lo, y, 0, A); self.arrow(hi, y, 180, A)
                self.text((lo + hi) / 2 + shift, y - 1, s, size, "middle", halo=True)
            elif hi - lo > 2 * A + 1 and not (hi - lo > tw + 2 * A + 1.5) and inside is True and shift == 0.0 and tw < hi - lo + 1:
                self.line(lo, y, hi, y); self.arrow(lo, y, 0, A); self.arrow(hi, y, 180, A)
                self.text((lo + hi) / 2, y - 1, s, size, "middle", halo=True)
            else:
                e0, e1 = (lo - 7, hi + 7 + tw + 2) if side > 0 else (lo - 7 - tw - 2, hi + 7)
                self.line(e0, y, e1, y); self.arrow(lo, y, 180, A); self.arrow(hi, y, 0, A)
                self.text(hi + 7 if side > 0 else lo - 7, y - 1, s, size, "start" if side > 0 else "end", halo=True)
        else:
            x = (max(x1, x2) + off) if off > 0 else (min(x1, x2) + off)
            for xx, y in ((x1, y1), (x2, y2)):
                self.line(xx + (1 if off > 0 else -1), y, x + (1.5 if off > 0 else -1.5), y)
            lo, hi = min(y1, y2), max(y1, y2)
            if hi - lo > tw + 2 * A + 1.5 and inside:
                self.line(x, lo, x, hi); self.arrow(x, lo, 90, A); self.arrow(x, hi, -90, A)
                self.text(x - 1, (lo + hi) / 2 + shift, s, size, "middle", rot=-90, halo=True)
            else:
                e0, e1 = (lo - 7, hi + 7 + tw + 2) if side > 0 else (lo - 7 - tw - 2, hi + 7)
                self.line(x, e0, x, e1); self.arrow(x, lo, -90, A); self.arrow(x, hi, 90, A)
                if side > 0:
                    self.text(x - 1, hi + 7 + tw + 1, s, size, rot=-90, halo=True)
                else:
                    self.text(x - 1, lo - 7, s, size, rot=-90, halo=True)

    def dia(self, v, u, r, text=None, *, tol="", c=0.0, at=0.0, size=None, right=False):
        """Diameter across a shaft seen from the side: a dimension line at station u between the two outlines about centre line c, lettered along it.
        at moves the lettering up the line from the middle, in sheet mm."""
        size = size or self.ts
        x, y0 = v.xy(u, c - r)
        _, y1 = v.xy(u, c + r)
        s = text or (f"Ø{2*r:.3f}".rstrip("0").rstrip(".") + (f" {tol}" if tol else ""))
        self.log.append((v, "diameter", (u, c - r), (u, c + r), 2 * r, s))
        A = max(2.6, size * 0.8)
        self.line(x, y0, x, y1); self.arrow(x, y0, -90, A); self.arrow(x, y1, 90, A)
        self.text(x + (size * 0.98 if right else -1), (y0 + y1) / 2 - at, s, size, "middle", rot=-90, halo=True)

    def ordinate(self, v, us, level, *, zero=0.0, start=None, size=None, down=True, fmt="{:.1f}", labels=None, pitch=None, sign=False):
        """Running dimensions from a datum face: one witness line for each station with its distance lettered along it. level: sheet y where the lettering starts."""
        size = size or self.ts
        labels = labels or {}
        us = sorted(us)
        pitch = pitch or size * 1.32
        xs = [v.xy(u, 0)[0] for u in us]
        pos = list(xs)
        for _ in range(400):                                   # push neighbours apart until every number has room
            moved = False
            for i in range(len(pos) - 1):
                gap = pitch - (pos[i + 1] - pos[i])
                if gap > 1e-3:
                    pos[i] -= gap / 2; pos[i + 1] += gap / 2; moved = True
            if not moved:
                break
        sg = 1 if down else -1
        for u, x, p in zip(us, xs, pos):
            y0 = v.xy(0, (start or {}).get(u, 0.0) if isinstance(start, dict) else (start or 0.0))[1]
            j = level - sg * 7
            self.line(x, y0 + sg * 1, x, j - sg * 2.5, 0.15); self.line(x, j - sg * 2.5, p, j + sg * 1.5, 0.15); self.line(p, j + sg * 1.5, p, level, 0.15)
            val = abs(u - zero) if not sign else u - zero
            s = fmt.format(val)
            s = s.rstrip("0").rstrip(".") if "." in s else s
            s = "0" if abs(u - zero) < 1e-6 else s
            self.log.append((v, "ordinate", (zero, 0), (u, 0), abs(u - zero), s))
            s = labels.get(u, s)
            self.text(p + size * 0.35, level + sg * 1.2, s, size, "end" if down else "start", rot=-90)

    def leader(self, v: View, p, dx, dy, text, size=None, dot=False, elbow=4.0):
        """Note with an arrow at model point p. dx, dy move the text in sheet mm (dy up). text may be a list of lines."""
        size = size or self.ts
        x, y = v.xy(*p)
        lines = [text] if isinstance(text, str) else list(text)
        ex, ey = x + dx, y - dy
        sgn = 1 if dx >= 0 else -1
        self.line(x, y, ex, ey); self.line(ex, ey, ex + elbow * sgn, ey)
        if dot:
            self.el.append(f'<circle cx="{x:.2f}" cy="{y:.2f}" r="0.7" fill="#111"/>')
        else:
            self.arrow(x, y, math.degrees(math.atan2(ey - y, ex - x)), max(2.6, size * 0.8))
        for i, t in enumerate(lines):
            self.text(ex + (elbow + 1) * sgn, ey + size * 0.34 + i * size * 1.35, t, size, "start" if sgn > 0 else "end", halo=True)
        return ex + (elbow + 1) * sgn, ey

    def balloon(self, v, p, n, dx, dy, r=None):
        """Item number in a circle, with a line ending in a dot on the part."""
        r = r or self.ts * 1.15
        x, y = v.xy(*p) if v is not None else p
        ex, ey = x + dx, y - dy
        L = math.hypot(dx, dy) or 1
        self.line(x, y, ex - dx / L * r, ey + dy / L * r)
        self.el.append(f'<circle cx="{x:.2f}" cy="{y:.2f}" r="0.75" fill="#111"/>')
        self.circle(ex, ey, r, 0.3, "#fff")
        self.text(ex, ey + self.ts * 0.36, str(n), self.ts, "middle", bold=True)

    def frame(self, x, y, cells, size=3.2):
        """Feature control frame at sheet position: symbol, tolerance, datums. The first cell may be a name from SYM."""
        h = size * 1.75
        cx = x
        for i, c in enumerate(cells):
            w = h if str(c) in SYM else max(h, text_w(str(c), size) + 2.6)
            self.el.append(f'<rect x="{cx:.2f}" y="{y:.2f}" width="{w:.2f}" height="{h:.2f}" fill="#fff" stroke="#111" stroke-width="0.25"/>')
            if str(c) in SYM:
                self.path(SYM[c], 0.07, extra=f'transform="translate({cx + w/2:.2f} {y + h/2:.2f}) scale({h * 0.82:.2f})"')
            else:
                self.text(cx + w / 2, y + h * 0.70, c, size * (1.15 if i == 0 else 1), "middle")
            cx += w
        return cx

    def fcf(self, v, p, dx, dy, cells, size=None):
        """Feature control frame with a leader to a model point."""
        size = size or self.ts * 0.92
        x, y = v.xy(*p)
        ex, ey = x + dx, y - dy
        self.line(x, y, ex, ey)
        self.arrow(x, y, math.degrees(math.atan2(ey - y, ex - x)), max(2.6, size * 0.8))
        w = sum(size * 1.75 if str(c) in SYM else max(size * 1.75, text_w(str(c), size) + 2.6) for c in cells)
        h = size * 1.75
        if abs(dy) >= abs(dx):
            return self.frame(ex - w / 2 if dx == 0 else (ex if dx > 0 else ex - w), ey - (h if dy > 0 else 0), cells, size)
        return self.frame(ex if dx > 0 else ex - w, ey - h / 2, cells, size)

    def datum(self, v: View, p, letter, dx=0, dy=-9):
        x, y = v.xy(*p)
        ex, ey = x + dx, y - dy
        self.line(x, y, ex, ey)
        q = self.ts / 3.2
        if abs(ey - y) >= abs(ex - x):
            s = 1 if ey > y else -1
            self.el.append(f'<path d="M{x-1.5*q:.2f} {y:.2f}L{x+1.5*q:.2f} {y:.2f}L{x:.2f} {y + 2.4*q*s:.2f}Z" fill="#111"/>')
            self.el.append(f'<rect x="{ex-2.8*q:.2f}" y="{ey - (0 if s > 0 else 5.6*q):.2f}" width="{5.6*q:.2f}" height="{5.6*q:.2f}" fill="#fff" stroke="#111" stroke-width="0.25"/>')
            self.text(ex, ey + (4.0 if s > 0 else -1.6) * q, letter, 3.6 * q, "middle", bold=True)
        else:
            s = 1 if ex > x else -1
            self.el.append(f'<path d="M{x:.2f} {y-1.5*q:.2f}L{x:.2f} {y+1.5*q:.2f}L{x + 2.4*q*s:.2f} {y:.2f}Z" fill="#111"/>')
            self.el.append(f'<rect x="{ex - (0 if s > 0 else 5.6*q):.2f}" y="{ey-2.8*q:.2f}" width="{5.6*q:.2f}" height="{5.6*q:.2f}" fill="#fff" stroke="#111" stroke-width="0.25"/>')
            self.text(ex + 2.8 * q * s, ey + 1.25 * q, letter, 3.6 * q, "middle", bold=True)

    def rough(self, x, y, ra, size=None):
        """Machined surface symbol with a roughness value, tip at (x, y) on the sheet."""
        size = size or 2.6
        q = size / 2.6
        self.path(f"M{x-2*q:.2f} {y-3.4*q:.2f}L{x:.2f} {y:.2f}L{x+4*q:.2f} {y-6.8*q:.2f}L{x+4*q+text_w(ra, size)+1:.2f} {y-6.8*q:.2f}M{x-2*q:.2f} {y-3.4*q:.2f}L{x+2*q:.2f} {y-3.4*q:.2f}", 0.22)
        self.text(x + 4.4 * q, y - 3.9 * q, ra, size)

    def section_marks(self, v, a, b, letter, arrow=(0, -1), size=None):
        """Cutting plane on a view: heavy ends with arrows in the viewing direction (sheet, x right and y down) and the section letter."""
        size = size or self.ts * 1.3
        (x1, y1), (x2, y2) = v.xy(*a), v.xy(*b)
        L = math.hypot(x2 - x1, y2 - y1)
        ux, uy = (x2 - x1) / L, (y2 - y1) / L
        self.line(x1, y1, x2, y2, 0.15, "7 1.4 1.4 1.4")
        self.sg[-1] = (*self.sg[-1][:4], "centre")
        for x, y, s in ((x1, y1, 1), (x2, y2, -1)):
            self.line(x, y, x + ux * 7 * s, y + uy * 7 * s, 0.7)
            ex, ey = x + arrow[0] * 9, y + arrow[1] * 9
            self.line(x, y, ex, ey, 0.3)
            self.arrow(ex, ey, math.degrees(math.atan2(-arrow[1], -arrow[0])), 3.6)
            self.text(ex + arrow[0] * 3.5 - ux * s * (0 if arrow[0] else 4.5), ey + arrow[1] * 3.5 - uy * s * (4.5 if arrow[0] else 0) + size * 0.35, letter, size, "middle", bold=True)

    def detail_mark(self, v, p, r, letter, dx=0.0, dy=0.0):
        """Circle round a feature that is drawn larger elsewhere. r in model mm."""
        x, y = v.xy(*p)
        q = r * v.scale
        self.circle(x, y, q, 0.25)
        self.text(x + (dx or q * 0.8 + 1), y - (dy or q * 0.8 + 1), letter, self.ts * 1.3, bold=True)

    def table(self, x, y, rows, widths, title=None, size=3.0, head=False, align=None, bold_first=False):
        """Ruled table with its top left corner at (x, y). Returns the y below it. Cells too long for their column are wrapped."""
        lh = size * 1.75
        if title:
            self.text(x, y - 1.6, title, size + 0.8, bold=True)
        W = sum(widths)
        yy = y
        marks = [yy]
        for r, row in enumerate(rows):
            cells = [wrap(c, w - 2.4, size, head and r == 0) if text_w(str(c), size, head and r == 0) > w - 2.0 else [str(c)] for c, w in zip(row, widths)]
            n = max(len(c) for c in cells)
            h = lh + (n - 1) * size * 1.28
            if head and r == 0:
                self.el.append(f'<rect x="{x}" y="{yy:.2f}" width="{W}" height="{h:.2f}" fill="#e8eaeb"/>')
            cx = x
            for j, (c, w) in enumerate(zip(cells, widths)):
                al = (align or "")[j:j + 1] or "l"
                for q, t in enumerate(c):
                    tx, an = {"l": (cx + 1.4, "start"), "r": (cx + w - 1.4, "end"), "c": (cx + w / 2, "middle")}[al]
                    self.text(tx, yy + lh * 0.69 + q * size * 1.28, t, size, an, bold=(head and r == 0) or (bold_first and j == 0))
                cx += w
            self._rule(x, yy, x + W, yy)
            yy += h
            marks.append(yy)
        self._rule(x, yy, x + W, yy)
        cx = x
        for w in [0, *widths]:
            cx += w
            self._rule(cx, y, cx, yy)
        return yy

    def _rule(self, x1, y1, x2, y2):
        self.el.append(f'<line x1="{x1:.2f}" y1="{y1:.2f}" x2="{x2:.2f}" y2="{y2:.2f}" stroke="#111" stroke-width="0.13"/>')

    def note_block(self, x, y, lines, size=3.1, width=None, title="Notes"):
        self.text(x, y, title, size + 0.9, bold=True)
        yy = y + size * 1.7
        for i, t in enumerate(lines, 1):
            for j, l in enumerate(wrap(t, (width or 150) - size * 2.4, size)):
                if j == 0:
                    self.text(x, yy, f"{i}.", size)
                self.text(x + size * 1.8, yy, l, size)
                yy += size * 1.45
            yy += size * 0.25
        return yy

    # ------------------------------------------------ checks on the sheet itself
    def block_box(self):
        return self.w - 10 - 184 * self.k, self.h - 10 - 52 * self.k

    def lint(self, lines=True):
        """Problems a checker would mark: lettering that overlaps, leaves the frame, runs into the title block or is crossed by an outline."""
        out = []
        P = [np.array(p) for p, *_ in self.tb]
        S = [s for _, s, _ in self.tb]
        halo = [h for *_, h in self.tb]
        lo = np.array([p.min(0) for p in P]); hi = np.array([p.max(0) for p in P])
        x0, y0 = self.block_box()
        for i in range(len(P)):
            if lo[i][0] < 10.5 or lo[i][1] < 10.5 or hi[i][0] > self.w - 10.5 or hi[i][1] > self.h - 10.5:
                out.append(f"outside the frame: {S[i]!r} at {np.round(lo[i], 1).tolist()}")
            if hi[i][0] > x0 + 0.2 and hi[i][1] > y0 + 0.2:
                out.append(f"in the title block: {S[i]!r}")
        sh = 0.25
        for i in range(len(P)):
            ov = np.flatnonzero((lo[:, 0] < hi[i][0] - sh) & (hi[:, 0] > lo[i][0] + sh) & (lo[:, 1] < hi[i][1] - sh) & (hi[:, 1] > lo[i][1] + sh))
            for j in ov[ov > i]:
                if _quads(P[i], P[j]):
                    out.append(f"overlap: {S[i]!r} and {S[j]!r} at {np.round((lo[i] + hi[i]) / 2, 0).tolist()}")
        if lines:
            segs = [(a, b, c, d, k) for a, b, c, d, k in self.sg]
            for v in self.views:
                if isinstance(v, MeshView):
                    continue
                for l in v.vis + v.bold:
                    q = [v.xy(*p) for p in l]
                    segs += [(*a, *b, "outline") for a, b in zip(q[:-1], q[1:])]
            if segs:
                A = np.array([s[:4] for s in segs], float)
                kinds = np.array([s[4] for s in segs])
                for i in range(len(P)):
                    c, d = lo[i] + 0.35, hi[i] - 0.35
                    q = P[i]
                    m = (np.minimum(A[:, 0], A[:, 2]) < d[0]) & (np.maximum(A[:, 0], A[:, 2]) > c[0]) & (np.minimum(A[:, 1], A[:, 3]) < d[1]) & (np.maximum(A[:, 1], A[:, 3]) > c[1])
                    hits = [k for k in np.flatnonzero(m) if _seg_quad(A[k], q, 0.3)]
                    if hits:
                        ks = sorted(set(kinds[hits]))
                        if ks == ["centre"] and halo[i]:
                            continue
                        out.append(f"crossed by {'/'.join(ks)}: {S[i]!r} at {np.round((lo[i] + hi[i]) / 2, 0).tolist()}")
        return out

    # ------------------------------------------------ output
    def svg(self):
        W, H, m = self.w, self.h, 10
        fr = [f'<rect x="{m}" y="{m}" width="{W-2*m}" height="{H-2*m}" fill="none" stroke="#111" stroke-width="0.7"/>']
        nx, ny = max(4, round(W / 100)), max(3, round(H / 100))
        for i in range(nx):
            x = m + (W - 2 * m) * (i + 0.5) / nx
            for y in (m - 3.2, H - m + 6.2):
                fr.append(f'<text x="{x:.1f}" y="{y:.1f}" font-size="3.2" text-anchor="middle">{i+1}</text>')
            if i:
                xx = m + (W - 2 * m) * i / nx
                fr.append(f'<path d="M{xx:.1f} {m-5}V{m}M{xx:.1f} {H-m}V{H-m+5}" stroke="#111" stroke-width="0.3"/>')
        for i in range(ny):
            y = m + (H - 2 * m) * (i + 0.5) / ny
            for x in (m - 4, W - m + 4):
                fr.append(f'<text x="{x:.1f}" y="{y+1.1:.1f}" font-size="3.2" text-anchor="middle">{"ABCDEFGHJ"[i]}</text>')
            if i:
                yy = m + (H - 2 * m) * i / ny
                fr.append(f'<path d="M{m-5} {yy:.1f}H{m}M{W-m} {yy:.1f}H{W-m+5}" stroke="#111" stroke-width="0.3"/>')
        bw, bh, k = 184, 52, self.k
        x0, y0 = W - m - bw * k, H - m - bh * k
        t = [f'<g transform="translate({x0:.3f} {y0:.3f}) scale({k})">', f'<rect x="0" y="0" width="{bw}" height="{bh}" fill="#fff" stroke="#111" stroke-width="{0.6/k:.2f}"/>']
        ln = lambda *a: t.append(f'<path d="M{a[0]} {a[1]}L{a[2]} {a[3]}" stroke="#111" stroke-width="0.25"/>')

        def lab(x, y, key, v, s=3.3, b=False, room=None):
            v = str(v)
            if room:                                               # letter it a little smaller rather than run over the next box
                s = min(s, s * (room - 3) / max(text_w(v, s, b), 1e-6))
            t.append(f'<text x="{x+1.6}" y="{y+3.3}" font-size="2.2" fill="#555">{key}</text><text x="{x+1.6}" y="{y+8.1}" font-size="{s:.2f}"{" font-weight=" + chr(34) + "600" + chr(34) if b else ""}>{html.escape(v)}</text>')
        for yy in (12, 22, 32, 42):
            ln(0, yy, bw, yy)
        i = self.info
        sc = i["scale"] or self._scales()
        ln(150, 0, 150, 12); ln(150, 12, 150, 32)
        lab(0, 1, "Title", self.title, 4.6, True, 150)
        lab(150, 1, "Units", "mm, kg", 2.9, room=34)
        lab(0, 12, "Material", i["material"], 2.9, room=150)
        schematic = getattr(self, "schematic", "")                  # a diagram names its symbol standard in place of a projection
        lab(150, 12, "Projection" if schematic in ("", "Not applicable") else "Symbols", schematic or "Third angle", 2.9, room=34)
        lab(0, 22, "Treatment and surface", i["treatment"] or "None", 2.7, room=150)
        lab(150, 22, "Issued", f"{datetime.date.today():%Y-%m-%d}", 2.9, room=34)
        for x in (62, 112, 150):
            ln(x, 32, x, 52)
        mass = f"{i['mass']:,.1f} kg" if isinstance(i["mass"], (int, float)) and i["mass"] else (i["mass"] or "See parts list")
        for x, key, v, w_ in ((0, "General tolerance", i["tolerance"], 62), (62, "Surface finish", i["finish"], 50), (112, "Finished weight", mass, 38), (150, "Scale", sc, 34)):
            lab(x, 32, key, v, 2.9, room=w_)
        for x, key, v, b, w_ in ((0, "Drawing number", self.number, True, 62), (62, "Status", "For review, not for manufacture", False, 50), (112, "Sheet", f"{i['sheet']}, {self.size}", False, 38), (150, "Revision", i["rev"], False, 34)):
            lab(x, 42, key, v, 3.4 if b else 2.8, b, room=w_)
        t.append("</g>")
        # third angle symbol: the view from the left stands on the left
        if not schematic:
            t.append(f'<g transform="translate({x0-26*k:.2f} {H-m-9*k:.2f}) scale({k})" fill="none" stroke="#111" stroke-width="0.3"><path d="M12 -2.6L22 -4.6V4.6L12 2.6Z"/><circle cx="4" cy="0" r="4.6"/><circle cx="4" cy="0" r="2.6"/><path d="M-2 0H10M10 0H24M4 -6V6" stroke-dasharray="2 .6 .6 .6" stroke-width="0.15"/></g>')
        if self.notes:
            nb = 2.9 if self.size in ("A2", "A3", "A4") else self.ts * 0.95
            self.note_block(x0, y0 - 6 - self._notes_h(bw * k, nb), self.notes, nb, bw * k)
            self.notes = []
        return (f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {H}" width="{W}mm" height="{H}mm" font-family="{FONTS}" fill="#111">'
                f'<rect width="{W}" height="{H}" fill="#fff"/><defs>{"".join(self.defs)}</defs>{"".join(self.el)}{"".join(fr)}{"".join(t)}</svg>')

    def _scales(self):
        """Scale box, read from the views: one scale if they agree, else the scale of the largest view."""
        s = [v.scale for v in self.views]
        if not s:
            return "None"
        return scale_text(s[0]) if len(set(np.round(s, 6))) == 1 else f"{scale_text(s[0])}, or as noted"

    def _notes_h(self, width, size=2.9):
        return sum(len(wrap(n, width - size * 2.4, size)) * 1.45 + 0.25 for n in self.notes) * size + size * 1.7


def _quads(a, b):
    """Do two rotated boxes overlap? Separating axis test with a hair of tolerance."""
    for p in (a, b):
        for i in range(2):
            e = p[(i + 1) % 4] - p[i]
            n = np.array([-e[1], e[0]]) / (np.linalg.norm(e) or 1)
            u, v = a @ n, b @ n
            if u.max() <= v.min() + 0.2 or v.max() <= u.min() + 0.2:
                return False
    return True


def _seg_quad(s, q, shrink):
    """Does a segment pass through a box (four corners), leaving out a thin rim?"""
    o, ex, ey = q[0], q[1] - q[0], q[3] - q[0]
    w, h = np.linalg.norm(ex) or 1, np.linalg.norm(ey) or 1
    ex, ey = ex / w, ey / h
    p0, p1 = (np.dot(s[:2] - o, ex), np.dot(s[:2] - o, ey)), (np.dot(s[2:] - o, ex), np.dot(s[2:] - o, ey))
    t0, t1 = 0.0, 1.0
    for a, b, lo, hi in ((p0[0], p1[0], shrink, w - shrink), (p0[1], p1[1], shrink, h - shrink)):
        d = b - a
        if abs(d) < 1e-9:
            if a < lo or a > hi:
                return False
            continue
        u, v = sorted(((lo - a) / d, (hi - a) / d))
        t0, t1 = max(t0, u), min(t1, v)
        if t0 >= t1:
            return False
    return True


# ================================================================ printing
def _browser(args, wait=100):
    from .tools.shot import TMP, browser
    TMP.mkdir(exist_ok=True)
    prof = tempfile.mkdtemp(dir=TMP)
    exe = browser()
    try:
        subprocess.run([exe, "--headless=new", "--disable-gpu", "--no-first-run", "--disable-extensions", f"--user-data-dir={prof}", *args], timeout=wait, capture_output=True)
    finally:
        shutil.rmtree(prof, ignore_errors=True)


def _properties(pdf):
    """Blank the field in which the browser names itself and the operating system. Same length, so nothing else in the file moves."""
    d = pdf.read_bytes()
    new = re.sub(rb"(/Creator\s*\()((?:\\.|[^\\)])*)(\))", lambda m: m.group(1) + b"build123d drawing set"[:len(m.group(2))].ljust(len(m.group(2))) + m.group(3), d)
    if len(new) == len(d) and new != d:
        pdf.write_bytes(new)


def book(sheets, out_pdf, svg_dir=None, title=None):
    """Print sheets to one PDF, each page at its own size. Sheets may also be finished SVG text as (svg, width, height, number).
    title: document title in the PDF properties; for one Sheet it is its number and title."""
    from .tools.shot import TMP
    out = Path(out_pdf).resolve()
    out.parent.mkdir(parents=True, exist_ok=True)
    TMP.mkdir(exist_ok=True)
    body, css = [], []
    for k, s in enumerate(sheets):
        v, w, h, no = (s.svg(), s.w, s.h, s.number) if isinstance(s, Sheet) else s
        if svg_dir:
            Path(svg_dir).mkdir(parents=True, exist_ok=True)
            (Path(svg_dir) / f"{no}.svg").write_text(v, encoding="utf-8")
        css.append(f"@page p{k}{{size:{w}mm {h}mm;margin:0}}.p{k}{{page:p{k};width:{w}mm;height:{h - 0.3}mm;overflow:hidden;break-after:page}}")
        body.append(f'<div class="p{k}">{v}</div>')
    if title is None and len(sheets) == 1 and isinstance(sheets[0], Sheet):
        title = f"{sheets[0].number} {sheets[0].title}"
    page = TMP / f"{out.stem}.html"
    page.write_text(f'<!DOCTYPE html><meta charset="utf-8"><title>{html.escape(title or out.stem)}</title><style>body{{margin:0}}svg{{display:block}}{"".join(css)}</style>{"".join(body)}', encoding="utf-8")
    out.unlink(missing_ok=True)
    _browser(["--no-pdf-header-footer", f"--print-to-pdf={out}", page.as_uri()])
    if not out.exists():
        raise RuntimeError("the PDF was not produced")
    _properties(out)
    return out


def png(svg, w, h, out_png, width=1800, zoom=1.0, box=None):
    """Print one sheet (SVG text) to a picture. zoom: more dots for the same page. box: (x0, y0, x1, y1) in sheet mm for a close look."""
    from .tools.shot import TMP
    out = Path(out_png).resolve()
    out.parent.mkdir(parents=True, exist_ok=True)
    TMP.mkdir(exist_ok=True)
    if box:
        x0, y0, x1, y1 = box
        svg = re.sub(r'viewBox="[^"]*" width="[^"]*" height="[^"]*"', f'viewBox="{x0} {y0} {x1-x0} {y1-y0}" width="100%" height="100%"', svg, count=1)
        w, h = x1 - x0, y1 - y0
    else:
        svg = re.sub(r'width="[\d.]+mm" height="[\d.]+mm"', 'width="100%" height="100%"', svg, count=1)
    ht = round(width * h / w)
    page = TMP / f"{out.stem}-png.html"
    page.write_text(f'<!DOCTYPE html><meta charset="utf-8"><style>html,body{{margin:0;background:#fff;overflow:hidden}}div{{width:{width}px;height:{ht}px}}svg{{display:block}}</style><div>{svg}</div>', encoding="utf-8")
    out.unlink(missing_ok=True)
    _browser(["--hide-scrollbars", f"--force-device-scale-factor={zoom:g}", f"--window-size={width},{ht}", f"--screenshot={out}", page.as_uri()])
    page.unlink(missing_ok=True)
    if not out.exists():
        raise RuntimeError("no picture was produced")
    return out
