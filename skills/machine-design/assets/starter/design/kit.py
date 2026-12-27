"""Shared modelling toolkit: materials, part registry, fasteners, pipe, steel sections and common equipment.

Conventions
  Global axes: X along the main shaft or long side, Y across, Z up. Millimetres and kilograms.
  Fasteners: the seat plane is local z = 0. Heads and nuts sit on the +z side, shanks point along -z.
  Threads are modelled as plain cylinders at nominal diameter, and tapped holes are cut at nominal diameter.
"""
from __future__ import annotations

import functools
import hashlib
import inspect
import json
import math
import os
import time
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
from build123d import (Axis, Box, Circle, Compound, Cylinder, Edge, Face, Location, Plane, Polyline, Pos, Rot, Shape, Solid,
                       Vector, Wire, export_brep, import_brep)

from . import live

ROOT = Path(__file__).resolve().parents[1]
BUILD, CACHE = ROOT / "build", ROOT / "cache"


# ================================================================ materials
@dataclass(frozen=True)
class Mat:
    spec: str
    rho: float            # kg/m3
    finish: str           # viewer finish
    fy: float = 0.0       # yield, MPa


MAT = {
    # gears and shafts
    "18CrNiMo7-6": Mat("18CrNiMo7-6, ISO 683-3, case carburised 58-62 HRC, ISO 6336-5 MQ", 7850, "ground", 850),
    "34CrNiMo6": Mat("34CrNiMo6 forging, EN 10250-3, quenched and tempered", 7850, "forged", 800),
    "42CrMo4": Mat("42CrMo4, EN ISO 683-2, quenched and tempered", 7850, "steel", 650),
    "26NiCrMoV": Mat("26NiCrMoV14-5 generator rotor forging, ASTM A469 Class 6", 7850, "forged", 585),
    "18Mn18Cr": Mat("18Mn-18Cr non-magnetic retaining ring steel, ASTM A289 Class C", 7750, "stainless", 1030),
    # structural
    "A572-50": Mat("ASTM A572 Grade 50 plate, blasted and painted", 7850, "grey", 345),
    "A992": Mat("ASTM A992 wide flange, blasted and painted", 7850, "grey", 345),
    "A500C": Mat("ASTM A500 Grade C hollow section, painted", 7850, "grey", 345),
    "A36": Mat("ASTM A36, painted", 7850, "grey", 250),
    "GRATING": Mat("ASTM A1011 bar grating, galvanised (bearing bars 32 x 5 at 30)", 7850, "steel", 230),
    "GALV": Mat("Galvanised sheet, ASTM A653 G90", 7850, "steel", 230),
    "PANEL": Mat("Painted steel sheet, ASTM A1008", 7850, "white", 230),
    "304L": Mat("304L stainless, ASTM A240", 7900, "stainless", 170),
    "316L": Mat("316L stainless, ASTM A240 / A312", 7980, "stainless", 170),
    "321H": Mat("321H stainless, ASTM A240, hot gas duty", 7920, "stainless", 205),
    "409": Mat("409 stainless, ASTM A240", 7700, "stainless", 205),
    # castings
    "GJL-250": Mat("Grey iron EN-GJL-250", 7200, "castiron", 165),
    "GJS-400": Mat("Ductile iron EN-GJS-400-15", 7150, "castiron", 250),
    "WCB": Mat("Cast steel ASTM A216 WCB", 7850, "castiron", 250),
    "A356": Mat("Cast aluminium A356-T6", 2680, "aluminium", 205),
    "6061": Mat("Aluminium 6061-T6", 2700, "aluminium", 276),
    "S235": Mat("Structural steel S235JR, EN 10025-2, painted", 7850, "grey", 235),
    "S355": Mat("Structural steel S355J2, EN 10025-2, painted", 7850, "grey", 355),
    "C45": Mat("Carbon steel C45, EN ISO 683-1", 7850, "steel", 370),
    "7075": Mat("Aluminium 7075-T6", 2810, "aluminium", 500),
    # plastics, wood, composites
    "POM": Mat("Acetal POM-C", 1410, "white", 65),
    "PA12": Mat("Nylon PA12, laser sintered", 1010, "black", 45),
    "ABS": Mat("ABS, moulded", 1050, "black", 40),
    "PC": Mat("Polycarbonate", 1200, "glass", 60),
    "CFRP": Mat("Carbon fibre laminate, quasi-isotropic", 1550, "composite", 400),
    "GLULAM": Mat("Glued laminated timber GL24h", 420, "insulation", 24),
    # piping
    "A106B": Mat("Seamless carbon steel pipe, ASTM A106 Grade B", 7850, "steel", 240),
    "A105": Mat("Forged carbon steel flange, ASTM A105", 7850, "steel", 250),
    "F316L": Mat("Forged stainless flange, ASTM A182 F316L", 7980, "stainless", 170),
    "SPIRAL": Mat("Spiral wound gasket, 316 / graphite, ASME B16.20", 3500, "copper"),
    "HOSE": Mat("Stainless braided PTFE hose", 3200, "stainless"),
    # high temperature and aerospace alloys
    "TI64": Mat("Ti-6Al-4V, AMS 4928", 4430, "titanium", 880),
    "TI17": Mat("Ti-17, AMS 4995", 4650, "titanium", 1030),
    "IN718": Mat("Inconel 718, AMS 5662 / 5663", 8190, "nickel", 1100),
    "IN625": Mat("Inconel 625, AMS 5599", 8440, "nickel", 415),
    "A286": Mat("A286, AMS 5732", 7940, "stainless", 655),
    "17-4PH": Mat("17-4PH H1025, AMS 5643", 7800, "stainless", 1000),
    "N5": Mat("Rene N5 single crystal, thermal barrier coated", 8630, "nickel", 900),
    "R80": Mat("Rene 80 casting", 8160, "nickel", 750),
    "R77": Mat("Rene 77 casting", 7910, "nickel", 700),
    "R88": Mat("Rene 88DT powder metal disc", 8330, "nickel", 1050),
    "HS188": Mat("Haynes 188 sheet, thermal barrier coated", 8980, "nickel", 460),
    "HX": Mat("Hastelloy X", 8220, "nickel", 340),
    "M50": Mat("M50 VIM-VAR bearing steel, AMS 6491", 7870, "ground", 2300),
    "SI3N4": Mat("Silicon nitride balls, ISO 26602 Class I", 3230, "black"),
    "HONEYCOMB": Mat("Hastelloy X honeycomb seal", 1600, "nickel"),
    # electrical
    "LAM": Mat("Electrical steel M250-35A, C5 insulated", 7600, "lamination"),
    "CU": Mat("Copper Cu-ETP", 8900, "copper"),
    "BAR": Mat("Stator bar: Roebel copper, epoxy mica insulation, Class F", 6900, "bronze"),
    "EPOXY": Mat("Epoxy glass laminate, NEMA G11", 1850, "yellow"),
    "PORCELAIN": Mat("Porcelain, ANSI C29", 2400, "white"),
    "CABLE": Mat("Copper cable, EPR insulated, 15 kV", 3600, "black"),
    "PCB": Mat("Electronics", 1500, "black"),
    # bearings, seals, soft parts
    "BABBITT": Mat("Tin babbitt ASTM B23 Grade 2", 7390, "babbitt"),
    "BRONZE": Mat("Bearing bronze C93200", 8930, "bronze", 125),
    "GRAPHITE": Mat("Carbon graphite seal", 1850, "black"),
    "RUBBER": Mat("EPDM", 1150, "rubber"),
    "FKM": Mat("Fluorocarbon elastomer", 1850, "rubber"),
    "FABRIC": Mat("PTFE coated glass fabric, layered", 1300, "black"),
    "WOOL": Mat("Mineral wool, 100 kg/m3", 100, "insulation"),
    "CERAMIC": Mat("Ceramic fibre blanket, 128 kg/m3", 128, "ceramic"),
    "FILTER": Mat("Pleated synthetic media, ISO 29461-1 T10", 95, "filter"),
    "GLASS": Mat("Laminated safety glass", 2500, "glass"),
    "CONCRETE": Mat("Reinforced concrete, 35 MPa", 2400, "concrete"),
    "GROUT": Mat("Epoxy grout", 2100, "concrete"),
    # fasteners
    "8.8": Mat("Property class 8.8, zinc flake", 7850, "steel", 640),
    "10.9": Mat("Property class 10.9, zinc flake", 7850, "black", 940),
    "12.9": Mat("Property class 12.9, plain", 7850, "black", 1100),
    "A193": Mat("Stud ASTM A193 B7, nuts A194 2H", 7850, "steel", 720),
    "A2-70": Mat("Stainless A2-70", 7900, "stainless", 450),
    # bought-in assemblies whose inside is not modelled
    "ASSY": Mat("Bought-in assembly", 7850, "blue"),
}


def weight(kg):
    """Weight as a person would say it."""
    return f"{kg / 1000:,.1f} t" if kg >= 2000 else f"{kg:,.0f} kg" if kg >= 20 else f"{kg:.2f} kg"


# ================================================================ registry
@dataclass
class Item:
    pn: str
    name: str
    shape: Shape
    mats: list                      # 4x4 matrices
    mat: str
    finish: str
    mass: float
    kind: str = "make"              # make, buy, std, reuse
    note: str = ""
    cover: bool = False
    explode: tuple = (0.0, 0.0, 0.0)
    tol: float | None = None
    spec: str = ""
    dirty: bool = True


class Sub:
    """One subsystem. Add parts to it, then call close()."""

    def __init__(self, key: str, prefix: str, explode=(0, 0, 0)):
        self.key, self.prefix, self.explode = key, prefix, tuple(explode)
        self.items: dict[str, Item] = {}
        self.n, self.t0, self._last = 100, time.time(), 0.0

    def say(self, text: str):
        """One plain-language line for the live screen's activity list."""
        live.say(self.key, text)
        print(f"[{self.key}] {text}", flush=True)

    def add(self, name, shape, at=None, *, mat, kind="make", mass=None, note="", cover=False, explode=None, finish=None,
            pn=None, tol=None, spec=None) -> Item:
        """Register a part. `at` is None, a Location, or a list of Locations for repeated parts.

        mass overrides the computed weight in kg each, for bought-in items with simplified insides.
        cover=True marks panels that the viewer can hide in one click.
        """
        if isinstance(shape, (list, tuple)):
            shape = Compound(children=list(shape)) if len(shape) > 1 else shape[0]
        if mat not in MAT:
            raise KeyError(f"unknown material {mat!r}")
        if pn is None:
            self.n += 1
            pn = f"{self.prefix}-{self.n}"
        if pn in self.items:
            raise ValueError(f"part number {pn} used twice")
        m = MAT[mat]
        vol = shape.volume
        if vol <= 0:
            raise ValueError(f"{pn} {name}: volume is {vol}")
        locs = [Location()] if at is None else [at] if isinstance(at, Location) else list(at)
        if not locs:
            raise ValueError(f"{pn} {name}: no placements")
        it = Item(pn, name, shape, [live.loc_matrix(q) for q in locs], mat, finish or m.finish,
                  float(mass if mass is not None else vol * m.rho * 1e-9), kind, note, cover,
                  tuple(a + b for a, b in zip(self.explode, explode or (0, 0, 0))), tol, spec or m.spec)
        self.items[pn] = it
        self._publish(it)
        return it

    def std(self, pn, name, make, locs, *, mat, explode=None, kind="std", note=""):
        """Standard hardware. Repeated calls with the same part number add placements to one design."""
        locs = [locs] if isinstance(locs, Location) else list(locs)
        if not locs:
            return None
        if pn in self.items:
            it = self.items[pn]
            it.mats += [live.loc_matrix(q) for q in locs]
            it.dirty = True
        else:
            shape = make()
            m = MAT[mat]
            it = Item(pn, name, shape, [live.loc_matrix(q) for q in locs], mat, m.finish, shape.volume * m.rho * 1e-9, kind, note,
                      False, tuple(a + b for a, b in zip(self.explode, explode or (0, 0, 0))), None, m.spec)
            self.items[pn] = it
        if time.time() - self._last > 4:
            self._flush()
        return it

    def _flush(self):
        for it in self.items.values():
            if it.dirty:
                self._publish(it)
        self._last = time.time()

    def _publish(self, it: Item):
        bb = it.shape.bounding_box()
        diag = bb.diagonal
        tol = it.tol or min(max(diag / 1500, 0.06), 2.5)
        v, n, t = live.mesh(it.shape, tol, 0.32)
        live.write_part(self.key, it.pn, dict(name=it.name, spec=it.spec, finish=it.finish, mass=round(it.mass, 5), note=it.note,
                                              cover=it.cover, explode=it.explode), v, n, t, it.mats)
        it.dirty = False

    def total_mass(self):
        return sum(i.mass * len(i.mats) for i in self.items.values())

    def cg(self):
        """Centre of gravity, mm."""
        m, s = 0.0, np.zeros(3)
        for i in self.items.values():
            c = i.shape.center()
            p = np.array([c.X, c.Y, c.Z, 1.0])
            for q in i.mats:
                s += (q @ p)[:3] * i.mass
                m += i.mass
        return s / m

    def close(self, summary: str | None = None):
        """Validate every solid, save the CAD, drop stale parts from the live screen and print a summary."""
        self._flush()
        out = BUILD / self.key
        out.mkdir(parents=True, exist_ok=True)
        bad, keep = [], set()
        for it in self.items.values():
            ok = it.shape.is_valid
            if callable(ok):
                ok = ok()
            if not ok:
                bad.append(it.pn)
            export_brep(it.shape, out / f"{it.pn}.brep")
            keep.add(it.pn)
        for folder, ext in ((out, ".brep"), (live.DATA / self.key, ".part")):
            for f in folder.glob(f"*{ext}"):
                if f.name[: -len(ext)] not in keep:
                    f.unlink(missing_ok=True)
        rows = [dict(pn=i.pn, name=i.name, mat=i.mat, spec=i.spec, kind=i.kind, mass=i.mass, qty=len(i.mats), note=i.note,
                     cover=i.cover, finish=i.finish, explode=i.explode, matrices=[m.round(12).tolist() for m in i.mats])
                for i in self.items.values()]
        cg = self.cg()
        (out / "items.json").write_text(json.dumps(dict(key=self.key, mass=self.total_mass(), cg=cg.tolist(), items=rows)), encoding="utf-8")
        n = sum(len(i.mats) for i in self.items.values())
        print(f"[{self.key}] {len(self.items)} designs, {n} pieces, {self.total_mass():.0f} kg, CG {np.round(cg).tolist()}, "
              f"{time.time()-self.t0:.0f} s. Invalid solids: {bad or 'none'}", flush=True)
        self.say(summary or f"Finished: {len(self.items)} designs, {n:,} pieces, {weight(self.total_mass())}.")
        return bad


# ================================================================ caching
def memo(fn):
    """Cache a slow shape builder on disk. The key covers the function's source and its arguments, so pass every
    input as an argument: a value read from a global will not trigger a rebuild when it changes."""
    src = inspect.getsource(fn)

    @functools.wraps(fn)
    def wrap(*args, **kw):
        key = hashlib.sha1((src + repr(args) + repr(sorted(kw.items()))).encode()).hexdigest()[:16]
        path = CACHE / f"{fn.__name__}-{key}.brep"
        if path.exists():
            s = import_brep(path)
            solids = s.solids()
            return solids[0] if len(solids) == 1 else s
        s = fn(*args, **kw)
        CACHE.mkdir(exist_ok=True)
        tmp = path.with_suffix(f".{os.getpid()}.tmp")
        export_brep(s, tmp)
        try:
            os.replace(tmp, path)
        except OSError:
            tmp.unlink(missing_ok=True)
        return s
    return wrap


# ================================================================ placement
def frame(origin, z=(0, 0, 1), x=None) -> Location:
    """Location whose local +Z points along z, with local +X as close to x as it can be."""
    z = Vector(*z).normalized()
    if x is None:
        x = (1, 0, 0) if abs(z.X) < 0.9 else (0, 1, 0)
    x = Vector(*x)
    x = x - z * x.dot(z)
    return Location(Plane(origin=origin, x_dir=x.normalized(), z_dir=z))


def circle(n, r, origin=(0, 0, 0), axis=(1, 0, 0), ref=(0, 0, 1), start=0.0, facing="axis", angles=None):
    """n placements on a circle about an axis. ref is the direction of angle zero; angles run right-handed about axis.

    facing "axis": local Z along the axis (flange bolts). "radial": local Z outward, local X along the axis (blades, studs)."""
    a = Vector(*axis).normalized()
    e1 = Vector(*ref)
    e1 = (e1 - a * e1.dot(a)).normalized()
    e2 = a.cross(e1)
    o = Vector(*origin)
    out = []
    for t in (angles if angles is not None else [start + 360.0 * i / n for i in range(n)]):
        c, s = math.cos(math.radians(t)), math.sin(math.radians(t))
        rad = e1 * c + e2 * s
        p = o + rad * r
        out.append(frame(tuple(p), tuple(a), tuple(rad)) if facing == "axis" else frame(tuple(p), tuple(rad), tuple(a)))
    return out


def grid(nx, ny, dx, dy, origin=(0, 0, 0), z=(0, 0, 1), x=(1, 0, 0)):
    """Rectangular pattern of placements centred on origin."""
    base = frame(origin, z, x)
    return [base * Location(((i - (nx - 1) / 2) * dx, (j - (ny - 1) / 2) * dy, 0)) for i in range(nx) for j in range(ny)]


def flip(loc: Location, dist=0.0) -> Location:
    """The same spot seen from the other side: moved dist along local -Z and turned over."""
    return loc * Location((0, 0, -dist), (180, 0, 0))


# ================================================================ basic solids
def polygon(pts, z=0.0) -> Face:
    return Face(Wire.make_polygon([(p[0], p[1], z) for p in pts], close=True))


def extrude_poly(pts, h) -> Solid:
    """Prism from a 2D outline in local XY, rising along +Z."""
    return Solid.extrude(polygon(pts), Vector(0, 0, h))


def rev(pts, angle=360.0, radii=None, axis="x") -> Solid:
    """Revolve an (axial, radius) outline about the X axis (or Z). radii maps corner index to a fillet radius."""
    pts = [(float(a), float(b)) for a, b in pts]
    to3 = (lambda a, r: (a, 0, r)) if axis == "x" else (lambda a, r: (r, 0, a))
    if radii:
        edges, n = [], len(pts)
        start = {}
        for i in range(n):
            p, a, b = np.array(pts[i]), np.array(pts[i - 1]), np.array(pts[(i + 1) % n])
            r = radii.get(i, 0)
            if r:
                u, v = (a - p) / np.linalg.norm(a - p), (b - p) / np.linalg.norm(b - p)
                half = math.acos(np.clip(u @ v, -1, 1)) / 2
                d = r / math.tan(half)
                mid = (u + v) / np.linalg.norm(u + v)
                c = p + mid * (r / math.sin(half))
                start[i] = (p + u * d, c - mid * r, p + v * d)
            else:
                start[i] = (p, None, p)
        for i in range(n):
            t1, m, t2 = start[i]
            if m is not None:
                edges.append(Edge.make_three_point_arc(to3(*t1), to3(*m), to3(*t2)))
            nx = start[(i + 1) % n][0]
            if np.linalg.norm(nx - t2) > 1e-7:
                edges.append(Edge.make_line(to3(*t2), to3(*nx)))
        face = Face(Wire(edges))
    else:
        face = Face(Wire.make_polygon([to3(a, b) for a, b in pts], close=True))
    return Solid.revolve(face, angle, Axis.X if axis == "x" else Axis.Z)


def tube(od, idd, length) -> Solid:
    """Hollow cylinder along +Z from z = 0."""
    f = Face(Wire.make_circle(od / 2), [Wire.make_circle(idd / 2)]) if idd > 0 else Face(Wire.make_circle(od / 2))
    return Solid.extrude(f, Vector(0, 0, length))


def rod(d, length) -> Solid:
    return tube(d, 0, length)


def box(x0, x1, y0, y1, z0, z1) -> Solid:
    """Box between corners."""
    return Solid.make_box(x1 - x0, y1 - y0, z1 - z0).moved(Location((x0, y0, z0)))


def fuse(*shapes):
    """Join solids in one operation. Returns a single Solid when the result is one piece."""
    shapes = [s for s in shapes if s is not None]
    if len(shapes) == 1:
        return shapes[0]
    r = shapes[0].fuse(*shapes[1:])
    return _single(r)


def cut(shape, *tools):
    tools = [t for t in tools if t is not None]
    return _single(shape.cut(*tools)) if tools else shape


def _single(r):
    if isinstance(r, (list, tuple)):
        r = Compound(children=list(r))
    s = r.solids()
    return s[0] if len(s) == 1 else r


def holes(shape, locs, d, depth=None, cbore=None, csk=None):
    """Drill holes along local -Z at each placement. cbore is (diameter, depth)."""
    locs = [locs] if isinstance(locs, Location) else list(locs)
    depth = depth or 4 * shape.bounding_box().diagonal
    tool = Solid.make_cylinder(d / 2, depth + 1).moved(Location((0, 0, -depth)))
    if cbore:
        tool = fuse(tool, Solid.make_cylinder(cbore[0] / 2, cbore[1] + 1).moved(Location((0, 0, -cbore[1]))))
    if csk:
        h = (csk - d) / 2
        tool = fuse(tool, Solid.make_cone(d / 2, csk / 2 + 0.5, h + 0.5).moved(Location((0, 0, -h))))
    return cut(shape, *[tool.moved(q) for q in locs])


# ================================================================ fasteners (ISO metric)
#  d: pitch, across flats, head height, nut height, washer od, washer thickness, cap screw head dia, clearance hole
ISO = {5: (0.8, 8, 3.5, 4.7, 10, 1.0, 8.5, 5.5), 6: (1.0, 10, 4.0, 5.2, 12, 1.6, 10, 6.6), 8: (1.25, 13, 5.3, 6.8, 16, 1.6, 13, 9),
       10: (1.5, 16, 6.4, 8.4, 20, 2.0, 16, 11), 12: (1.75, 18, 7.5, 10.8, 24, 2.5, 18, 13.5), 16: (2.0, 24, 10, 14.8, 30, 3, 24, 17.5),
       20: (2.5, 30, 12.5, 18, 37, 3, 30, 22), 24: (3.0, 36, 15, 21.5, 44, 4, 36, 26), 30: (3.5, 46, 18.7, 25.6, 56, 4, 45, 33),
       36: (4.0, 55, 22.5, 31, 66, 5, 54, 39), 42: (4.5, 65, 26, 34, 78, 8, 63, 45), 48: (5.0, 75, 30, 38, 92, 8, 72, 52),
       56: (5.5, 85, 35, 45, 105, 10, 84, 62), 64: (6.0, 95, 40, 51, 115, 10, 96, 70), 72: (6.0, 105, 45, 58, 125, 10, 108, 78)}
LENGTHS = [10, 12, 16, 20, 25, 30, 35, 40, 45, 50, 55, 60, 65, 70, 80, 90, 100, 110, 120, 130, 140, 150, 160, 180, 200, 220, 240, 260,
           280, 300, 320, 340, 360, 380, 400, 420, 440, 460, 480, 500, 550, 600, 650, 700, 750, 800, 900, 1000, 1200]


def clearance(d):
    return ISO[d][7]


def std_length(need):
    return next(L for L in LENGTHS if L >= need - 0.01)


def _hex(s, h):
    r = s / math.sqrt(3)
    p = extrude_poly([(r * math.cos(math.radians(60 * i)), r * math.sin(math.radians(60 * i))) for i in range(6)], h)
    c = (s * 1.155 - s * 0.95) / 2 * math.tan(math.radians(30))
    dome = rev([(0, 0), (0, s), (h - c, s * 0.5775), (h, s * 0.475), (h, 0)], axis="z")
    return _single(p.intersect(dome))


def hex_bolt(d, L):
    p, s, k, *_ = ISO[d]
    c = p * 0.6
    shank = rev([(0.01, 0), (0.01, d / 2), (-(L - c), d / 2), (-L, d / 2 - c), (-L, 0)], axis="z")
    return fuse(_hex(s, k), shank)


def hex_nut(d):
    s, m = ISO[d][1], ISO[d][3]
    return cut(_hex(s, m), Solid.make_cylinder(d / 2, m + 2).moved(Location((0, 0, -1))))


def washer(d):
    od, t = ISO[d][4], ISO[d][5]
    return tube(od, clearance(d) - 0.4 if d < 12 else d + 1, t)


def cap_screw(d, L):
    p, dk = ISO[d][0], ISO[d][6]
    c = p * 0.6
    body = rev([(d, 0), (d, dk / 2 - 0.08 * d), (d - 0.08 * d, dk / 2), (0, dk / 2), (0, d / 2), (-(L - c), d / 2), (-L, d / 2 - c), (-L, 0)], axis="z")
    r = 0.8 * d / math.sqrt(3) * 1.0
    sock = extrude_poly([(r * math.cos(math.radians(60 * i)), r * math.sin(math.radians(60 * i))) for i in range(6)], d).moved(Location((0, 0, d * 0.5)))
    return cut(body, sock)


def stud(d, L):
    c = 0.09 * d
    return rev([(0, 0), (0, d / 2 - c), (c, d / 2), (L - c, d / 2), (L, d / 2 - c), (L, 0)], axis="z")


def bolts(sub: Sub, d, locs, grip=None, *, L=None, grade="8.8", nut=True, washers=True, cap=False, explode=None):
    """Bolted joint. Placements are on the head-side seat plane, +Z pointing out of the joint.

    With nut=True, grip is the clamped thickness and length is chosen to suit. With nut=False the screw goes into a
    tapped hole: give L, or grip and it adds 1.25 d of engagement."""
    locs = [locs] if isinstance(locs, Location) else list(locs)
    p, s, k, m, wo, wt, *_ = ISO[d]
    w1 = wt if washers else 0.0
    if L is None:
        L = std_length(grip + w1 + ((w1 + m + 2 * p) if nut else 1.25 * d))
    head = [q * Location((0, 0, w1)) for q in locs]
    if cap:
        sub.std(f"SHCS-M{d}x{L}-{grade}", f"Socket head cap screw M{d} x {L}, ISO 4762", lambda: cap_screw(d, L), head, mat=grade, explode=explode)
    else:
        sub.std(f"HB-M{d}x{L}-{grade}", f"Hex bolt M{d} x {L}, ISO 4014", lambda: hex_bolt(d, L), head, mat=grade, explode=explode)
    if washers:
        sub.std(f"W-M{d}", f"Washer M{d}, ISO 7089", lambda: washer(d), locs, mat="8.8", explode=explode)
    if nut:
        back = [flip(q, grip) for q in locs]
        if washers:
            sub.std(f"W-M{d}", "", lambda: washer(d), back, mat="8.8")
        sub.std(f"N-M{d}", f"Hex nut M{d}, ISO 4032", lambda: hex_nut(d), [q * Location((0, 0, w1)) for q in back], mat="8.8", explode=explode)
    return L


def studs(sub: Sub, d, locs, stick_out, embed, *, grade="10.9", explode=None):
    """Studs in tapped holes with a washer and nut. Placements are on the nut seat plane, +Z outward."""
    locs = [locs] if isinstance(locs, Location) else list(locs)
    m, wt = ISO[d][3], ISO[d][5]
    L = round(embed + stick_out + wt + m + 2 * ISO[d][0])
    sub.std(f"ST-M{d}x{L}-{grade}", f"Stud M{d} x {L}", lambda: stud(d, L), [q * Location((0, 0, -(stick_out + embed))) for q in locs], mat=grade, explode=explode)
    sub.std(f"W-M{d}", f"Washer M{d}, ISO 7089", lambda: washer(d), locs, mat="8.8", explode=explode)
    sub.std(f"N-M{d}", f"Hex nut M{d}, ISO 4032", lambda: hex_nut(d), [q * Location((0, 0, wt)) for q in locs], mat="8.8", explode=explode)


def dowel(d, L):
    return stud(d, L)


# ================================================================ pipe and flanges (ASME B36.10, B16.5)
OD = {0.5: 21.3, 0.75: 26.7, 1: 33.4, 1.5: 48.3, 2: 60.3, 3: 88.9, 4: 114.3, 6: 168.3, 8: 219.1, 10: 273.0, 12: 323.8, 14: 355.6, 16: 406.4,
      18: 457.0, 20: 508.0, 24: 610.0}
WALL = {"10S": {0.5: 2.11, 0.75: 2.11, 1: 2.77, 1.5: 2.77, 2: 2.77, 3: 3.05, 4: 3.05, 6: 3.40, 8: 3.76, 10: 4.19, 12: 4.57, 14: 4.78, 16: 4.78,
                18: 4.78, 20: 5.54, 24: 6.35},
        "40": {0.5: 2.77, 0.75: 2.87, 1: 3.38, 1.5: 3.68, 2: 3.91, 3: 5.49, 4: 6.02, 6: 7.11, 8: 8.18, 10: 9.27, 12: 10.31, 14: 11.13, 16: 12.7,
               18: 14.27, 20: 15.09, 24: 17.48},
        "80": {0.5: 3.73, 0.75: 3.91, 1: 4.55, 1.5: 5.08, 2: 5.54, 3: 7.62, 4: 8.56, 6: 10.97, 8: 12.7, 10: 15.09, 12: 17.48}}
# class: NPS: (od, thickness, raised face, bolt circle, holes, hole dia, hub dia, length through hub)
FLANGE = {
    150: {0.5: (88.9, 11.2, 34.9, 60.3, 4, 15.9, 30.2, 47.8), 0.75: (98.4, 12.7, 42.9, 69.9, 4, 15.9, 38.1, 52.3), 1: (108, 14.2, 50.8, 79.4, 4, 15.9, 49.3, 55.6),
          1.5: (127, 17.5, 73, 98.4, 4, 15.9, 65, 62), 2: (152.4, 19.1, 92.1, 120.7, 4, 19.1, 77.7, 63.5), 3: (190.5, 23.9, 127, 152.4, 4, 19.1, 108, 69.9),
          4: (228.6, 23.9, 157.2, 190.5, 8, 19.1, 134.9, 76.2), 6: (279.4, 25.4, 215.9, 241.3, 8, 22.2, 192, 88.9), 8: (342.9, 28.4, 269.7, 298.5, 8, 22.2, 246, 101.6),
          10: (406.4, 30.2, 323.9, 362, 12, 25.4, 304.8, 101.6), 12: (482.6, 31.8, 381, 431.8, 12, 25.4, 365.3, 114.3), 14: (533.4, 35.1, 412.8, 476.3, 12, 28.6, 400, 127),
          16: (596.9, 36.6, 469.9, 539.8, 16, 28.6, 457.2, 127), 18: (635, 39.6, 533.4, 577.9, 16, 31.8, 505, 139.7), 20: (698.5, 42.9, 584.2, 635, 20, 31.8, 558.8, 144.5),
          24: (812.8, 47.8, 692.2, 749.3, 20, 34.9, 663.4, 152.4)},
    300: {0.5: (95.3, 14.2, 34.9, 66.7, 4, 15.9, 38.1, 52.3), 0.75: (117.5, 15.7, 42.9, 82.6, 4, 19.1, 47.8, 57.2), 1: (124, 17.5, 50.8, 88.9, 4, 19.1, 53.8, 62),
          1.5: (155.6, 20.6, 73, 114.3, 4, 22.2, 69.9, 68.3), 2: (165.1, 22.4, 92.1, 127, 8, 19.1, 84.1, 69.9), 3: (209.6, 28.4, 127, 168.3, 8, 22.2, 117.3, 79.2),
          4: (254, 31.8, 157.2, 200, 8, 22.2, 146.1, 85.9), 6: (317.5, 36.6, 215.9, 269.9, 12, 22.2, 206.2, 98.6), 8: (381, 41.1, 269.7, 330.2, 12, 25.4, 260.4, 111.3),
          10: (444.5, 47.8, 323.9, 387.4, 16, 28.6, 320.5, 117.3), 12: (520.7, 50.8, 381, 450.9, 16, 31.8, 374.7, 130)},
    600: {0.5: (95.3, 14.2, 34.9, 66.7, 4, 15.9, 38.1, 52.3), 0.75: (117.5, 15.7, 42.9, 82.6, 4, 19.1, 47.8, 57.2), 1: (124, 17.5, 50.8, 88.9, 4, 19.1, 53.8, 62),
          1.5: (155.6, 22.4, 73, 114.3, 4, 22.2, 69.9, 69.9), 2: (165.1, 25.4, 92.1, 127, 8, 19.1, 84.1, 73.2), 3: (209.6, 31.8, 127, 168.3, 8, 22.2, 117.3, 82.6),
          4: (273.1, 38.1, 157.2, 215.9, 8, 25.4, 152.4, 101.6), 6: (355.6, 47.8, 215.9, 292.1, 12, 28.6, 222.3, 117.3), 8: (419.1, 55.6, 269.7, 349.3, 12, 31.8, 273.1, 133.4)}}
STUD_FOR_HOLE = {15.9: 12.7, 19.1: 15.875, 22.2: 19.05, 25.4: 22.225, 28.6: 25.4, 31.8: 28.575, 34.9: 31.75}
GASKET = 3.2


def path3d(pts, r) -> Wire:
    """Polyline through 3D points with rounded corners of radius r."""
    P = [Vector(*p) for p in pts]
    edges, cur = [], P[0]
    for i in range(1, len(P) - 1):
        u, v = (P[i - 1] - P[i]), (P[i + 1] - P[i])
        lu, lv = u.length, v.length
        u, v = u.normalized(), v.normalized()
        ang = math.acos(max(-1, min(1, u.dot(v))))
        if abs(math.pi - ang) < 1e-4:
            continue
        rr = r[i - 1] if isinstance(r, (list, tuple)) else r
        d = rr / math.tan(ang / 2)
        room = min(lu * (1 if i == 1 else 0.5), lv * (1 if i == len(P) - 2 else 0.5))
        if d > room - 0.01:
            d = room - 0.01
            rr = d * math.tan(ang / 2)
        a, b = P[i] + u * d, P[i] + v * d
        bis = (u + v).normalized()
        m = P[i] + bis * (rr / math.sin(ang / 2) - rr)
        if (a - cur).length > 1e-6:
            edges.append(Edge.make_line(cur, a))
        edges.append(Edge.make_three_point_arc(a, m, b))
        cur = b
    edges.append(Edge.make_line(cur, P[-1]))
    return Wire(edges)


def sweep_tube(pts, od, idd=0.0, r=None) -> Solid:
    """Round tube or bar along a 3D polyline with bent corners."""
    path = path3d(pts, r if r is not None else 1.5 * od)
    d = (Vector(*pts[1]) - Vector(*pts[0])).normalized()
    pl = Plane(frame(pts[0], tuple(d)))
    outer = Wire.make_circle(od / 2, pl)
    if len(pts) == 2:
        return tube(od, idd, (Vector(*pts[1]) - Vector(*pts[0])).length).moved(frame(pts[0], tuple(d)))
    sec = Face(outer, [Wire.make_circle(idd / 2, pl)]) if idd else Face(outer)
    return _single(Solid.sweep(sec, path))


def pipe(pts, nps, sch="40", r=None) -> Solid:
    """Pipe along a 3D polyline. Bends default to long-radius elbows, 1.5 x NPS."""
    od = OD[nps]
    return sweep_tube(pts, od, od - 2 * WALL[sch][nps], r or 1.5 * nps * 25.4)


@functools.lru_cache(maxsize=None)
def flange(nps, cls=150, sch="40") -> Solid:
    """Weld neck flange. Mating face at local z = 0, neck toward -z, weld end at z = -length."""
    od, t, rf, bc, n, hd, hub, y = FLANGE[cls][nps]
    bore = OD[nps] - 2 * WALL[sch].get(nps, WALL["40"][nps])
    f = 1.6
    body = rev([(0, bore / 2), (0, rf / 2), (-f, rf / 2), (-f, od / 2), (-f - t, od / 2), (-f - t, hub / 2), (-y + 6, OD[nps] / 2), (-y, OD[nps] / 2), (-y, bore / 2)], axis="z")
    return holes(body, circle(n, bc / 2, axis=(0, 0, 1), ref=(1, 0, 0), start=180 / n), hd)


def flange_len(nps, cls=150):
    return FLANGE[cls][nps][7]


def flanged_joint(sub: Sub, loc: Location, nps, cls=150, sch="40", mat="A105", both=True, explode=None):
    """Flange pair with gasket, studs and nuts. loc is the first flange's face, +Z pointing into the second."""
    od, t, rf, bc, n, hd, hub, y = FLANGE[cls][nps]
    sub.std(f"FLG-{nps}-{cls}-{sch}-{mat}", f"Weld neck flange NPS {nps} Class {cls}, ASME B16.5", lambda: flange(nps, cls, sch),
            [loc] + ([flip(loc, -GASKET)] if both else []), mat=mat, explode=explode)
    sub.std(f"GKT-{nps}-{cls}", f"Gasket NPS {nps} Class {cls}", lambda: tube(rf, OD[nps] + 4, GASKET), loc, mat="SPIRAL", explode=explode)
    sd = STUD_FOR_HOLE[hd]
    grip = 2 * (t + 1.6) + GASKET
    nut_h, af = sd, sd * 1.5 + 3.2
    L = math.ceil((grip + 2 * nut_h + 6) / 5) * 5
    ring = [loc * q for q in circle(n, bc / 2, axis=(0, 0, 1), ref=(1, 0, 0), start=180 / n)]
    mid = GASKET / 2
    sub.std(f"SB-{sd:g}x{L}", f"Stud bolt {sd:.0f} x {L}, ASTM A193 B7", lambda: stud(sd, L), [q * Location((0, 0, mid - L / 2)) for q in ring], mat="A193", explode=explode)
    sub.std(f"HN-{sd:g}", f"Heavy hex nut {sd:.0f}, ASTM A194 2H", lambda: cut(_hex(af, nut_h), rod(sd, nut_h + 2).moved(Location((0, 0, -1)))),
            [q * Location((0, 0, mid + grip / 2)) for q in ring] + [q * Location((0, 0, mid - grip / 2), (180, 0, 0)) for q in ring], mat="A193", explode=explode)


# ================================================================ steel sections (AISC), mm
#  depth, flange width, flange thickness, web thickness, fillet
WSHAPE = {"W6x15": (152, 152, 6.6, 5.8, 10), "W6x25": (162, 154, 11.6, 8.1, 10), "W8x31": (203, 203, 11.0, 7.2, 13), "W8x48": (216, 206, 17.4, 10.2, 13),
          "W10x33": (247, 202, 11.0, 7.4, 13), "W10x49": (253, 254, 14.2, 8.6, 13), "W12x40": (303, 203, 13.1, 7.5, 15), "W12x65": (308, 305, 15.4, 9.9, 15),
          "W14x90": (356, 369, 18.0, 11.2, 15), "W16x57": (417, 181, 18.2, 10.9, 15), "W18x76": (463, 280, 17.3, 10.8, 15), "W21x93": (549, 214, 23.6, 14.7, 18),
          "W24x104": (611, 324, 19.1, 12.7, 18), "W24x146": (628, 328, 27.7, 16.5, 18), "W27x146": (695, 355, 24.8, 15.4, 20)}


def ibeam(name_or_dims, length) -> Solid:
    """Wide flange along +Z, web in the local YZ plane, depth along Y."""
    d, b, tf, tw, k = WSHAPE[name_or_dims] if isinstance(name_or_dims, str) else name_or_dims
    h, w, t = d / 2, b / 2, tw / 2
    c = k * 0.4
    pts = [(-w, -h), (w, -h), (w, -h + tf), (t + c, -h + tf), (t, -h + tf + c), (t, h - tf - c), (t + c, h - tf), (w, h - tf), (w, h), (-w, h),
           (-w, h - tf), (-t - c, h - tf), (-t, h - tf - c), (-t, -h + tf + c), (-t - c, -h + tf), (-w, -h + tf)]
    return extrude_poly(pts, length)


def hss(a, b, t, length) -> Solid:
    """Rectangular hollow section along +Z, a along X, b along Y."""
    o = Face(Wire.make_polygon([(-a / 2, -b / 2, 0), (a / 2, -b / 2, 0), (a / 2, b / 2, 0), (-a / 2, b / 2, 0)], close=True).fillet_2d(2 * t, Wire.make_polygon(
        [(-a / 2, -b / 2, 0), (a / 2, -b / 2, 0), (a / 2, b / 2, 0), (-a / 2, b / 2, 0)], close=True).vertices()))
    i = Wire.make_rect(a - 2 * t, b - 2 * t)
    i = i.fillet_2d(t, i.vertices())
    return Solid.extrude(Face(o.outer_wire(), [i]), Vector(0, 0, length))


def angle(a, b, t, length) -> Solid:
    return extrude_poly([(0, 0), (a, 0), (a, t), (t, t), (t, b), (0, b)], length)


def channel(d, b, tf, tw, length) -> Solid:
    """Channel along +Z, back on the local Y axis, depth along Y."""
    return extrude_poly([(0, -d / 2), (b, -d / 2), (b, -d / 2 + tf), (tw, -d / 2 + tf), (tw, d / 2 - tf), (b, d / 2 - tf), (b, d / 2), (0, d / 2)], length)


def along(p0, p1, up=(0, 0, 1)) -> tuple[Location, float]:
    """Placement and length for a member from p0 to p1 with its local Y (section depth) toward `up`."""
    a, b = Vector(*p0), Vector(*p1)
    z = (b - a)
    L = z.length
    z = z.normalized()
    u = Vector(*up)
    if abs(z.dot(u.normalized())) > 0.999:
        u = Vector(1, 0, 0)
    y = (u - z * u.dot(z)).normalized()
    return Location(Plane(origin=a, x_dir=y.cross(z), z_dir=z)), L


# ================================================================ common equipment (simplified outside shapes)
#  IEC frame: shaft height, body dia, body length, shaft dia, shaft length, foot spacing A, foot spacing B, mass
MOTOR = {112: (112, 220, 330, 28, 60, 190, 140, 45), 132: (132, 260, 400, 38, 80, 216, 178, 80), 160: (160, 315, 490, 42, 110, 254, 254, 135),
         180: (180, 355, 560, 48, 110, 279, 279, 190), 200: (200, 395, 620, 55, 110, 318, 305, 260), 225: (225, 440, 680, 60, 140, 356, 311, 330),
         250: (250, 490, 760, 65, 140, 406, 349, 430), 280: (280, 550, 850, 75, 140, 457, 419, 620), 315: (315, 620, 1000, 80, 170, 508, 457, 1000)}


def motor(frame_size) -> list:
    """Totally enclosed fan-cooled motor. Shaft along +X with its shoulder at the origin, feet below.
    Returns [(name, solid, material, mass share)]."""
    H, D, L, sd, sl, A, B, mass = MOTOR[frame_size]
    r = D * 0.44
    barrel = Solid.make_cylinder(r, L * 0.70).moved(Location((-L * 0.85, 0, 0), (0, 90, 0)))
    fins = []
    for i in range(36):
        t = i * 10
        if 225 < t < 315:
            continue
        fins.append(box(-L * 0.83, -L * 0.17, r - 2, D / 2, -1.6, 1.6).moved(Location((0, 0, 0), (t, 0, 0))))
    feet = [box(-L * 0.5 - B / 2 - 25, -L * 0.5 + B / 2 + 25, s * A / 2 - 32, s * A / 2 + 32, -H, -H + 16) for s in (-1, 1)]
    webs = [box(-L * 0.5 - B / 2 + (j * B) - 8, -L * 0.5 - B / 2 + (j * B) + 8, min(0, s * A / 2) if s < 0 else 0, max(0, s * A / 2) if s > 0 else 0, -H + 8, -r * 0.55)
            for s in (-1, 1) for j in (0, 1)]
    body = fuse(barrel, *fins, *feet, *webs)
    body = holes(body, [Location((-L * 0.5 + i * B / 2, s * A / 2, -H + 16)) for i in (-1, 1) for s in (-1, 1)], max(12, sd * 0.32))
    ends = rev([(-L * 0.15, 0), (-L * 0.15, r + 6), (-L * 0.10, r + 6), (0, sd * 1.6), (0, 0)])
    cowl = cut(rev([(-L, 0), (-L, r * 0.95), (-L * 0.98, D / 2 + 3), (-L * 0.85, D / 2 + 3), (-L * 0.85, 0)]),
               rev([(-L + 4, 0), (-L + 4, r * 0.93), (-L * 0.975, D / 2), (-L * 0.84, D / 2), (-L * 0.84, 0)]))
    shaft = Solid.make_cylinder(sd / 2, sl).moved(Location((0, 0, 0), (0, 90, 0)))
    tb = box(-L * 0.62, -L * 0.38, -D * 0.17, D * 0.17, D / 2, D / 2 + D * 0.24)
    return [("Motor frame", body, "GJL-250", 0.80), ("Motor drive end shield", ends, "GJL-250", 0.08), ("Motor fan cowl", cowl, "PANEL", 0.03),
            ("Motor shaft end", shaft, "42CrMo4", 0.06), ("Motor terminal box", tb, "A356", 0.03)]


def add_motor(sub: Sub, frame_size, locs, label="Motor", kw=""):
    """Place a motor. Local +X is the shaft direction and the shaft shoulder is at the placement origin."""
    mass = MOTOR[frame_size][7]
    for nm, s, mat, share in motor(frame_size):
        sub.add(f"{label}: {nm.lower()}", s, locs, mat=mat, kind="buy", mass=mass * share, note=f"IEC frame {frame_size} {kw}".strip(), finish="blue" if mat == "GJL-250" else None)


def valve(nps, cls=150, kind="ball", sch="40") -> list:
    """Flanged valve centred on the origin with flow along Z. Returns ([(name, solid, material)], face to face)."""
    if nps > {"ball": 20, "gate": 16}.get(kind, 24):
        raise ValueError(f"{kind} valve NPS {nps} is outside the sizes this shape is good for")
    od, t, rf, bc, n, hd, hub, y = FLANGE[cls][nps]
    ff = {"ball": 1.55, "gate": 1.45, "globe": 2.1, "check": 1.8, "butterfly": 0.45}[kind] * od ** 0.94 * 1.15 if kind != "butterfly" else max(43, 0.22 * od)
    p = OD[nps]
    if kind == "butterfly":
        body = holes(tube(rf * 1.05, p, ff).moved(Location((0, 0, -ff / 2))), [], 1) if False else tube(rf * 1.05, p, ff).moved(Location((0, 0, -ff / 2)))
        disc = rod(p * 0.97, 8).moved(Location((0, 0, -4), (0, 0, 0)))
        neck = Solid.make_cylinder(p * 0.13 + 8, od * 0.35).moved(Location((0, rf * 0.5, 0), (-90, 0, 0)))
        return [("body", fuse(body, neck), "WCB"), ("disc", disc, "316L"), ("lever", box(-10, 10, rf * 0.5 + od * 0.35, rf * 0.5 + od * 0.35 + 10, -6, p * 1.2), "A36")], ff
    fl = holes(tube(od, p - 8, t), circle(n, bc / 2, axis=(0, 0, 1), ref=(1, 0, 0), start=180 / n, origin=(0, 0, t)), hd)
    rf_t = 1.6
    raised = tube(rf, p - 8, rf_t)
    e1 = fuse(fl.moved(Location((0, 0, -ff / 2 + rf_t))), raised.moved(Location((0, 0, -ff / 2))))
    e2 = fuse(fl.moved(Location((0, 0, ff / 2 - rf_t - t))), raised.moved(Location((0, 0, ff / 2 - rf_t))))
    neck = tube(p + 14, p - 8, ff - 2 * t).moved(Location((0, 0, -ff / 2 + t)))
    ball = Solid.make_sphere(p * 0.80 + 6)
    bonnet = Solid.make_cylinder(p * 0.42 + 10, p * 0.75 + 30).moved(Location((0, p * 0.35, 0), (-90, 0, 0)))
    top = Solid.make_cylinder(p * 0.55 + 14, 14).moved(Location((0, p * 1.10 + 16, 0), (-90, 0, 0)))
    bore = rod(p - 8, ff + 2).moved(Location((0, 0, -ff / 2 - 1)))
    body = cut(fuse(neck, ball, bonnet, top, e1, e2), bore)
    y0 = p * 1.10 + 30
    stem = Solid.make_cylinder(max(6, p * 0.08), p * 0.7 + 30).moved(Location((0, y0, 0), (-90, 0, 0)))
    parts = [("body", body, "WCB"), ("stem", stem, "316L")]
    if kind in ("gate", "globe"):
        r = p * 0.75 + 35
        yc, sr = y0 + p * 0.7 + 20, max(6, p * 0.08)
        tube_r, hub_r, arm_r = 6 + p * 0.03, sr + 9, 4 + p * 0.015
        # twelve-sided ring: this CAD kernel returns a broken solid when a cylinder is fused to a true torus
        rim = rev([(tube_r * math.sin(math.radians(15 + 30 * i)), r + tube_r * math.cos(math.radians(15 + 30 * i))) for i in range(12)], axis="z")
        hub = rod(2 * hub_r, 26).moved(Location((0, 0, -13)))
        # arms start inside the hub and end inside the rim, turned off the seam of the ring so the join is clean
        arms = [Solid.make_cylinder(arm_r, r - hub_r + 4).moved(Location((0, 0, 0), (0, 0, 37 + i * 120)) * Location((hub_r - 4, 0, 0), (0, 90, 0))) for i in range(3)]
        spokes = [cut(fuse(hub, *arms, rim), rod(2 * sr, 60).moved(Location((0, 0, -30)))).moved(Location((0, yc, 0), (-90, 0, 0)))]
        wheel = None
        parts.append(("handwheel", spokes[0], "GJS-400"))
    elif kind == "ball":
        hw = max(9 + p * 0.03, max(6, p * 0.08) + 8)             # leaves metal either side of the stem hole
        parts.append(("lever", cut(box(-hw, hw, y0 + p * 0.7 + 18, y0 + p * 0.7 + 28, -14 - p * 0.09, p * 1.6 + 70), stem), "A36"))
    else:
        parts = [("body", body, "WCB")]
    return parts, ff


def add_valve(sub: Sub, nps, loc: Location, cls=150, kind="ball", tag="", mates=True):
    """Place a flanged valve at loc (centre, flow along local Z) with mating flanges, gaskets and studs at both ends.
    Returns the two pipe weld points as Locations, +Z pointing away from the valve."""
    parts, ff = valve(nps, cls, kind)
    key = f"{kind.upper()}-{nps}-{cls}"
    for nm, s, mat in parts:
        sub.std(f"{key}-{nm}", f"{kind.capitalize()} valve NPS {nps} Class {cls}: {nm}", lambda s=s: s, loc, mat=mat, kind="buy", note=tag)
    ends = [loc * Location((0, 0, ff / 2)), loc * Location((0, 0, -ff / 2), (180, 0, 0))]
    out = []
    for e in ends:
        if mates:
            flanged_joint_onto(sub, e, nps, cls)
        out.append(e * Location((0, 0, GASKET + flange_len(nps, cls))))
    return out


def flanged_joint_onto(sub: Sub, face: Location, nps, cls=150, sch="40", mat="A105", t_other=None):
    """One weld neck flange, gasket and studs bolted onto an existing flanged face. face +Z points out of the equipment."""
    od, t, rf, bc, n, hd, hub, y = FLANGE[cls][nps]
    t_other = t + 1.6 if t_other is None else t_other
    sub.std(f"FLG-{nps}-{cls}-{sch}-{mat}", f"Weld neck flange NPS {nps} Class {cls}, ASME B16.5", lambda: flange(nps, cls, sch), flip(face, -GASKET), mat=mat)
    sub.std(f"GKT-{nps}-{cls}", f"Gasket NPS {nps} Class {cls}", lambda: tube(rf, OD[nps] + 4, GASKET), face, mat="SPIRAL")
    sd = STUD_FOR_HOLE[hd]
    grip = t + 1.6 + t_other + GASKET
    nut_h, af = sd, sd * 1.5 + 3.2
    L = math.ceil((grip + 2 * nut_h + 6) / 5) * 5
    ring = [face * q for q in circle(n, bc / 2, axis=(0, 0, 1), ref=(1, 0, 0), start=180 / n)]
    top, bot = GASKET + t + 1.6, -t_other
    sub.std(f"SB-{sd:g}x{L}", f"Stud bolt {sd:.0f} x {L}, ASTM A193 B7", lambda: stud(sd, L), [q * Location((0, 0, (top + bot - L) / 2)) for q in ring], mat="A193")
    sub.std(f"HN-{sd:g}", f"Heavy hex nut {sd:.0f}, ASTM A194 2H", lambda: cut(_hex(af, nut_h), rod(sd, nut_h + 2).moved(Location((0, 0, -1)))),
            [q * Location((0, 0, top)) for q in ring] + [q * Location((0, 0, bot), (180, 0, 0)) for q in ring], mat="A193")


def transmitter() -> list:
    """Two-wire field transmitter with display head. Process connection at the origin, body rising along +Z."""
    stem = fuse(_hex(27, 22), rod(14, 60))
    head = fuse(Solid.make_cylinder(42, 96).moved(Location((-48, 0, 98), (0, 90, 0))), Solid.make_cylinder(24, 40).moved(Location((0, 0, 50))))
    win = Solid.make_cylinder(32, 4).moved(Location((48, 0, 98), (0, 90, 0)))
    return [("process fitting", stem, "316L"), ("housing", cut(head, stem), "A356"), ("display window", win, "GLASS")]


def add_transmitter(sub: Sub, locs, tag="Pressure transmitter"):
    for nm, s, mat in transmitter():
        sub.std(f"TX-{nm.split()[0]}", f"Field transmitter: {nm}", lambda s=s: s, locs, mat=mat, kind="buy", note=tag)


def thermowell(insert=100) -> Solid:
    """Temperature element. Seat at the origin, probe along -Z."""
    return fuse(_hex(27, 18), rod(10, insert + 1).moved(Location((0, 0, -insert))), rod(18, 60), Solid.make_cylinder(30, 38).moved(Location((0, 0, 58))))
