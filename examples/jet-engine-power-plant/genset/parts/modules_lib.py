"""Building blocks for the process modules: the pipe routing helper, valves, filters, supports, instruments and base frames.

Used only by parts/modules.py. Valves are drawn with the flow along local +Z and the stem along local +Y. Lengths over the
flanges follow ASME B16.10, fittings B16.9, pipe clamps DIN 3015-2 (heavy series), hydraulic flanges SAE J518 code 61.
"""
from __future__ import annotations

import functools
import hashlib
import inspect
import json
import math
import os

import numpy as np

from .. import live
from ..kit import *
from ..kit import _hex, _single

V3 = Vector


# ================================================================ caching for builders that return several solids
BUILD_NO = "2"                            # raise this to rebuild every cached component


def cached(fn):
    """Like kit.memo, for builders that return [(name, solid, material), ...]."""
    src = inspect.getsource(fn)

    @functools.lru_cache(maxsize=None)
    def wrap(*args):
        key = hashlib.sha1((BUILD_NO + src + repr(args)).encode()).hexdigest()[:16]
        man = CACHE / f"{fn.__name__}-{key}.json"
        if man.exists():
            try:
                return [(n, import_brep(CACHE / f"{fn.__name__}-{key}-{i}.brep"), m) for i, (n, m) in enumerate(json.loads(man.read_text()))]
            except Exception:
                pass
        out = fn(*args)
        CACHE.mkdir(exist_ok=True)
        for i, (n, s, m) in enumerate(out):
            tmp = CACHE / f"{fn.__name__}-{key}-{i}.{os.getpid()}.tmp"
            export_brep(s, tmp)
            os.replace(tmp, CACHE / f"{fn.__name__}-{key}-{i}.brep")
        man.write_text(json.dumps([(n, m) for n, _, m in out]))
        return out
    return wrap


# ================================================================ small geometry helpers
def cyl(r, h, axis="z", at=(0, 0, 0)) -> Solid:
    """Cylinder starting at `at` and running h along +axis."""
    rot = {"z": (0, 0, 0), "x": (0, 90, 0), "y": (-90, 0, 0)}[axis]
    return Solid.make_cylinder(r, h).moved(Location(at, rot))


def bar(p0, p1, r) -> Solid:
    """Round bar between two points."""
    a, b = V3(*p0), V3(*p1)
    return Solid.make_cylinder(r, (b - a).length).moved(frame(p0, tuple(b - a)))


PIPE_MESH: dict = {}                      # id(solid) -> (solid, points, od, id, bend radius) of every bent tube


def publish(self, it):
    """Replaces Sub._publish for this subsystem: same file, lighter mesh. Pipes and tubes are meshed from their centreline, because
    the kernel puts about a thousand triangles into every bend. The saved CAD is untouched."""
    got = PIPE_MESH.get(id(it.shape))
    if got and got[0] is it.shape and isinstance(got[1], tuple):         # several tubes in one part: a hose with its collars
        ms, base = [tube_mesh(*q) for q in got[1:]], 0
        tris = []
        for v, n, t in ms:
            tris.append(t + base)
            base += len(v)
        v, n, t = np.vstack([q[0] for q in ms]), np.vstack([q[1] for q in ms]), np.vstack(tris)
    elif got and got[0] is it.shape:
        v, n, t = tube_mesh(*got[1:])
    else:
        diag = it.shape.bounding_box().diagonal
        v, n, t = live.mesh(it.shape, it.tol or min(max(diag / 360, 0.14), 2.2), 0.62)
    live.write_part(self.key, it.pn, dict(name=it.name, spec=it.spec, finish=it.finish, mass=round(it.mass, 5), note=it.note, cover=it.cover, explode=it.explode), v, n, t, it.mats)
    it.dirty = False


def tube_mesh(pts, od, idd, r):
    """Vertices, normals and triangles of a round tube with bends."""
    P = [np.array(p, float) for p in pts]
    P = [p for i, p in enumerate(P) if i == 0 or np.linalg.norm(p - P[i - 1]) > 0.05]
    unit = lambda a: a / np.linalg.norm(a)
    n = 7 if od < 20 else 10 if od < 40 else 14 if od < 80 else 18 if od < 130 else 26
    d0 = unit(P[1] - P[0])
    e1 = unit(np.cross(d0, (0, 0, 1) if abs(d0[2]) < 0.9 else (1, 0, 0)))
    rings, F = [(P[0], e1, np.cross(d0, e1))], (e1, np.cross(d0, e1))
    for i in range(1, len(P) - 1):
        lu, lv = np.linalg.norm(P[i - 1] - P[i]), np.linalg.norm(P[i + 1] - P[i])
        u, v = unit(P[i - 1] - P[i]), unit(P[i + 1] - P[i])
        ang = math.acos(np.clip(u @ v, -1, 1))
        if math.pi - ang < 1e-4:
            continue
        room = min(lu * (1 if i == 1 else 0.5), lv * (1 if i == len(P) - 2 else 0.5)) - 0.01
        d = min(r / math.tan(ang / 2), room)
        rr = d * math.tan(ang / 2)
        c, ax = P[i] + unit(u + v) * rr / math.sin(ang / 2), unit(np.cross(-u, v))
        turn = math.pi - ang
        k = max(2, math.ceil(turn / (0.6 if od < 20 else 0.46)))
        a0 = P[i] + u * d - c
        rot = lambda w, q: w * math.cos(q) + np.cross(ax, w) * math.sin(q) + ax * (ax @ w) * (1 - math.cos(q))
        for j in range(k + 1):
            q = turn * j / k
            rings.append((c + rot(a0, q), rot(F[0], q), rot(F[1], q)))
        F = (rings[-1][1], rings[-1][2])
    rings.append((P[-1], *F))
    th = np.arange(n) * 2 * math.pi / n
    V, N, T, base = [], [], [], 0
    idx = np.arange(n)
    for rad, sg in ((od / 2, 1), (idd / 2, -1)):
        if rad <= 0:
            continue
        for c, a, b in rings:
            w = np.outer(np.cos(th), a) + np.outer(np.sin(th), b)
            V.append(c + rad * w); N.append(sg * w)
        for j in range(len(rings) - 1):
            p, q = base + j * n + idx, base + j * n + (idx + 1) % n
            quad = np.concatenate([np.stack([p, q, q + n], 1), np.stack([p, q + n, p + n], 1)])
            T.append(quad if sg > 0 else quad[:, ::-1])
        base += n * len(rings)
    for (c, a, b), sg in ((rings[0], -1), (rings[-1], 1)):
        w = np.outer(np.cos(th), a) + np.outer(np.sin(th), b)
        nv = np.tile(sg * np.cross(a, b), (n, 1))
        V += [c + od / 2 * w, c + max(idd / 2, 0.01) * w]; N += [nv, nv]
        o, i_ = base + idx, base + n + idx
        o2, i2 = base + (idx + 1) % n, base + n + (idx + 1) % n
        quad = np.concatenate([np.stack([o, o2, i2], 1), np.stack([o, i2, i_], 1)])
        T.append(quad if sg > 0 else quad[:, ::-1])
        base += 2 * n
    return np.vstack(V), np.vstack(N), np.vstack(T)


def bent(pts, od, idd, r) -> Solid:
    """Round tube along 3D corner points, and a note of its centreline for the viewer mesh."""
    solid = _bent(pts, od, idd, r)
    PIPE_MESH[id(solid)] = (solid, [tuple(p) for p in pts], od, idd, r)
    return solid


def _bent(pts, od, idd, r) -> Solid:
    """Round tube along 3D corner points, made of true cylinders and tori. Bends shrink if a leg is too short for them."""
    P = [V3(*p) for p in pts]
    P = [p for i, p in enumerate(P) if i == 0 or (p - P[i - 1]).length > 0.05]
    cur, out = P[0], []
    ring = lambda pl: Face(Wire.make_circle(od / 2, pl), [Wire.make_circle(idd / 2, pl)]) if idd else Face(Wire.make_circle(od / 2, pl))
    straight = lambda a, b: tube(od, idd, (b - a).length).moved(frame(tuple(a), tuple(b - a)))
    n = len(P)
    for i in range(1, n - 1):
        lu, lv = (P[i - 1] - P[i]).length, (P[i + 1] - P[i]).length
        u, v = (P[i - 1] - P[i]).normalized(), (P[i + 1] - P[i]).normalized()
        ang = math.acos(max(-1.0, min(1.0, u.dot(v))))
        if math.pi - ang < 1e-4:
            continue
        room = min(lu * (1 if i == 1 else 0.5), lv * (1 if i == n - 2 else 0.5)) - 0.01
        d = min(r / math.tan(ang / 2), room)
        rr = d * math.tan(ang / 2)
        if rr < 0.6 * od:
            raise ValueError(f"leg too short for a bend at {tuple(round(c, 1) for c in P[i])}: radius {rr:.1f} on {od} mm tube")
        a, b = P[i] + u * d, P[i] + v * d
        if (a - cur).length > 0.05:
            out.append(straight(cur, a))
        ctr = P[i] + (u + v).normalized() * (rr / math.sin(ang / 2))
        x = (a - ctr).normalized()
        out.append(Solid.revolve(ring(Plane(origin=tuple(a), x_dir=tuple(x), z_dir=tuple(u * -1))), 180 - math.degrees(ang), Axis(tuple(ctr), tuple(x.cross(u * -1)))))
        cur = b
    if (P[-1] - cur).length > 0.05:
        out.append(straight(cur, P[-1]))
    return fuse(*out) if len(out) > 1 else out[0]


def blk(cx, cy, cz, dx, dy, dz) -> Solid:
    """Box by centre and size."""
    return box(cx - dx / 2, cx + dx / 2, cy - dy / 2, cy + dy / 2, cz - dz / 2, cz + dz / 2)


@memo
def dished_head(od, t, depth):
    """Elliptical head, open end at z = 0, dome toward -z. depth is measured inside."""
    ro, ri = od / 2, od / 2 - t
    pl = Plane((0, 0, 0), x_dir=(1, 0, 0), z_dir=(0, -1, 0))       # local y is global z
    outer = Edge.make_ellipse(ro, depth + t, pl, 270, 360)
    inner = Edge.make_ellipse(ri, depth, pl, 270, 360)
    w = Wire([outer, Edge.make_line((ro, 0, 0), (ri, 0, 0)), inner, Edge.make_line((0, 0, -depth), (0, 0, -depth - t))])
    return Solid.revolve(Face(w), 360, Axis.Z)


def rim_ring(R, r) -> Solid:
    """Ring of rounded section about Z. Eight flats instead of a true torus, which the CAD kernel cannot fuse reliably."""
    c = 0.42 * r
    return rev([(-r, R - c), (-r, R + c), (-c, R + r), (c, R + r), (r, R + c), (r, R - c), (c, R - r), (-c, R - r)], axis="z")


def hexp(s, h) -> Solid:
    """Plain hexagon prism, for small bolting inside bought-in parts."""
    r = s / math.sqrt(3)
    return extrude_poly([(r * math.cos(math.radians(60 * i)), r * math.sin(math.radians(60 * i))) for i in range(6)], h)


def hss(a, b, t, length) -> Solid:
    """Square or rectangular tube along +Z. Same size as kit.hss, corners drawn as one flat, which keeps the many small frames light."""
    c, x, y = 1.2 * t, a / 2, b / 2
    o = Wire.make_polygon([(-x + c, -y, 0), (x - c, -y, 0), (x, -y + c, 0), (x, y - c, 0), (x - c, y, 0), (-x + c, y, 0), (-x, y - c, 0), (-x, -y + c, 0)], close=True)
    i = Wire.make_polygon([(-x + t, -y + t, 0), (x - t, -y + t, 0), (x - t, y - t, 0), (-x + t, y - t, 0)], close=True)
    return Solid.extrude(Face(o, [i]), Vector(0, 0, length))


def group(shapes) -> Compound:
    return Compound(children=list(shapes))


class At:
    """Stands in for a Sub while one module is drawn. The module has its own X coordinates; everything added is moved by dx, so its
    place on the site is one number."""

    def __init__(self, sub, dx):
        self._s, self.dx = sub, dx
        self._weld_points = []

    def __getattr__(self, k):
        return getattr(self._s, k)

    def _m(self, at):
        q = Location((self.dx, 0, 0))
        return q if at is None else q * at if isinstance(at, Location) else [q * a for a in at]

    def add(self, name, shape, at=None, **k):
        return self._s.add(name, shape, self._m(at), **k)

    def std(self, pn, name, make, locs, **k):
        return self._s.std(pn, name, make, self._m(locs), **k)


class Tag:
    """Stands in for a Sub so that shared hardware used in one removable group gets its own part numbers and moves with the group
    when the model is pulled apart."""

    def __init__(self, sub, suffix, explode):
        self.s, self.x, self.e, self.items, self.key = sub, suffix, explode, sub.items, sub.key

    def std(self, pn, name, make, locs, *, mat, explode=None, kind="std", note=""):
        return self.s.std(pn + self.x, name, make, locs, mat=mat, explode=self.e, kind=kind, note=note)

    def add(self, *a, **k):
        k["explode"] = self.e
        return self.s.add(*a, **k)


def add_parts(sub, prefix, title, parts, locs, *, note="", kind="buy", mass=None, finish=None, explode=None, cover=()):
    """Place a bought-in component made of several solids. Repeated calls with the same prefix add placements.

    mass: total weight each, kg, shared over the solids by their computed weight. explode: one direction, or {solid name: direction}.
    cover: names of the solids that hide the inside."""
    locs = [locs] if isinstance(locs, Location) else list(locs)
    raw = [s.volume * MAT[m].rho * 1e-9 for _, s, m in parts]
    k = mass / sum(raw) if mass else 1.0
    for (nm, s, m), w in zip(parts, raw):
        key = f"{prefix}-{nm.replace(' ', '-')}"
        new = key not in sub.items
        it = sub.std(key, f"{title}: {nm}", lambda s=s: s, locs, mat=m, kind=kind, note=note, explode=explode.get(nm) if isinstance(explode, dict) else explode)
        if new:
            it.mass, it.cover = w * k, nm in cover
            f = (finish or {}).get(nm)
            if f:
                it.finish = f
            it.dirty = True


# ================================================================ valves
BORE = {0.5: 13.0, 0.75: 19.0, 1: 25.0, 1.5: 38.0, 2: 51.0, 3: 76.0, 4: 102.0}
FF = {600: {0.5: 165, 0.75: 190, 1: 216, 1.5: 241, 2: 292, 3: 356}, 150: {0.5: 108, 0.75: 117, 1: 127, 1.5: 165, 2: 178, 3: 203, 4: 229}}
FF_CV = {600: {1: 210, 1.5: 251, 2: 286}, 150: {1: 184, 1.5: 222, 2: 254}}       # control valves, ISA 75.08.01


def _end_flanges(nps, cls, ff):
    """Two integral end flanges with raised faces and bolt holes, faces at z = -ff/2 and +ff/2."""
    od, t, rf, bc, n, hd, hub, y = FLANGE[cls][nps]
    f = holes(fuse(rod(od, t).moved(Location((0, 0, 1.6))), rod(rf, 1.6)), circle(n, bc / 2, origin=(0, 0, t + 1.6), axis=(0, 0, 1), ref=(1, 0, 0), start=180 / n), hd)
    return f.moved(Location((0, 0, -ff / 2))), f.moved(Location((0, 0, ff / 2), (180, 0, 0)))


@cached
def ball_valve(nps, cls, body_mat="316L"):
    """Split body floating ball valve with a locking lever."""
    b, ff = BORE[nps], FF[cls][nps]
    od, t, rf, bc, n, hd, hub, y = FLANGE[cls][nps]
    rb = 0.78 * b + 1
    w = 14 if cls == 600 else 8
    R = rb + w
    Lc = 2 * rb + 22
    rs, seat_o = max(5.0, 0.13 * b), b / 2 + max(5, 0.12 * b)
    zs = math.sqrt(rb**2 - seat_o**2)
    y1 = R + 14
    e1, e2 = _end_flanges(nps, cls, ff)
    jr = R + 16
    zj = min(Lc / 2 - 22, ff / 2 - t - STUD_FOR_HOLE[hd] - 44)          # body joint, clear of the flange nuts
    body = fuse(e1, e2, cyl(hub / 2 * 0.96, ff - 2 * t, at=(0, 0, -ff / 2 + t)), cyl(R, Lc, at=(0, 0, -Lc / 2)),
                cyl(jr, 26, at=(0, 0, zj)), cyl(0.36 * b + 11, y1, "y"), blk(0, y1 + 5, 0, 0.9 * b + 30, 10, 0.9 * b + 30))
    body = cut(body, rod(b, ff + 2).moved(Location((0, 0, -ff / 2 - 1))), Solid.make_sphere(rb + 0.6), cyl(seat_o, 2 * zs + 14, at=(0, 0, -zs - 7)),
               cyl(rs, y1 + 40, "y"))
    nb = 6 if b < 45 else 8
    jb = group([fuse(hexp(12, 7), rod(8, 3)).moved(q) for q in circle(nb, jr - 7.5, origin=(0, 0, zj + 26), axis=(0, 0, 1), ref=(1, 0, 0), start=180 / nb)])
    ball = cut(Solid.make_sphere(rb), rod(b, 3 * rb).moved(Location((0, 0, -1.5 * rb))))
    seat = cut(tube(2 * seat_o, b, 7 + rb - zs).moved(Location((0, 0, zs - (rb - zs)))), Solid.make_sphere(rb))
    seats = group([seat, seat.moved(Location((0, 0, 0), (180, 0, 0)))])
    y2 = y1 + 10
    gland = cut(fuse(cyl(rs + 9, 12, "y", (0, y2, 0)), blk(0, y2 + 9, 0, 2 * rs + 46, 6, 2 * rs + 16)), cyl(rs, 90, "y", (0, y2 - 30, 0)))
    stem = cyl(rs, y2 + 34 - rb, "y", (0, rb, 0))
    y3, Ll = y2 + 22, 90 + 2.9 * b + (60 if cls == 600 else 0)
    hw = rs + 8
    lever = fuse(box(-hw, hw, y3, y3 + 7, -hw, 40), box(-hw * 0.72, hw * 0.72, y3, y3 + 7, 30, Ll * 0.55))
    lever = cut(lever, cyl(rs, 40, "y", (0, y3 - 10, 0)))
    grip = cyl(hw * 0.9, Ll * 0.45, "z", (0, y3 + 3.5, Ll * 0.55))
    return [("body", body, body_mat), ("body bolts", jb, "A193"), ("ball", ball, "316L"), ("seats", seats, "GRAPHITE"), ("gland", gland, "316L"), ("stem", stem, "17-4PH"),
            ("lever", lever, "304L"), ("grip", grip, "RUBBER")]


@cached
def rack_actuator(nps):
    """Spring return rack and pinion actuator with a solenoid valve and switch box, for the valves above. Stem along +Y."""
    b = BORE[nps]
    y0 = 0.78 * b + 1 + 14 + 14 + 10                    # top of the ball valve mounting pad
    w, h, L_ = 72.0, 78.0, 190.0 + 1.2 * b
    ya = y0 + 34
    br = fuse(box(-35, 35, y0 + 16, y0 + 22, -26, 26), *[box(sx * 35 - 3, sx * 35 + 3, y0, ya, -26, 26) for sx in (-1, 1)], box(-38, 38, ya - 6, ya, -26, 26))
    br = cut(br, cyl(max(5.0, 0.13 * b) + 10, 80, "y", (0, y0 - 1, 0)))
    body = fuse(box(-w / 2, w / 2, ya, ya + h, -L_ / 2 + 14, L_ / 2 - 14), cyl(h * 0.36, L_ - 28, at=(-w / 2 + 8, ya + h / 2, -L_ / 2 + 14)))
    caps = group([box(-w / 2 - 5, w / 2 + 5, ya - 4, ya + h + 4, z, z + 14) for z in (-L_ / 2, L_ / 2 - 14)])
    ind = fuse(cyl(26, 34, "y", (0, ya + h, 0)), box(-34, 34, ya + h, ya + h + 6, -26, 26))
    knob = cyl(20, 10, "y", (0, ya + h + 34, 0))
    sol = fuse(box(w / 2, w / 2 + 34, ya + 14, ya + h - 14, -36, 20), cyl(15, 44, "x", (w / 2 + 34, ya + h / 2, -8)))
    return [("bracket", br, "304L"), ("actuator cylinder", body, "6061"), ("actuator end caps", caps, "6061"), ("switch box", ind, "PCB"), ("position indicator", knob, "PANEL"), ("solenoid valve", sol, "ASSY")]


def actuated_valve(nps, cls):
    """Ball valve with a spring return actuator in place of the lever."""
    return [q for q in ball_valve(nps, cls) if q[0] not in ("lever", "grip")] + rack_actuator(nps)


@cached
def turbine_meter(nps, cls, ff):
    """Turbine flow meter: hangers, rotor with eight blades, pickup head. Flow +Z, head +Y."""
    b = OD[nps] - 2 * WALL["40"][nps]
    od, t, rf, bc, n, hd, hub, y = FLANGE[cls][nps]
    e1, e2 = _end_flanges(nps, cls, ff)
    body = fuse(e1, e2, cyl(hub / 2 * 0.95, ff - 2 * t, at=(0, 0, -ff / 2 + t)), cyl(24, hub / 2 + 22, "y"))
    body = cut(body, rod(b, ff + 2).moved(Location((0, 0, -ff / 2 - 1))), cyl(11, hub, "y", (0, b / 2 + 6, 0)))
    hr = 0.24 * b
    rotor = fuse(cyl(hr, 26, at=(0, 0, -13)), *[box(hr - 2, b / 2 - 0.8, -1.2, 1.2, -13, 13).moved(Location((0, 0, 0), (0, 0, 45 * i)) * Location((0, 0, 0), (28, 0, 0))) for i in range(8)])
    rotor = cut(rotor, cyl(5, 60, at=(0, 0, -30)))
    hang = []
    for s in (-1, 1):
        cone = rev([(s * 17, 0), (s * 17, hr), (s * 46, hr), (s * 74, 4), (s * 74, 0)], axis="z")
        hang.append(fuse(cone, *[box(hr - 3, b / 2, -1.5, 1.5, min(s * 20, s * 46), max(s * 20, s * 46)).moved(Location((0, 0, 0), (0, 0, 90 * i + 22))) for i in range(4)]))
    shaft = rod(9.8, 46).moved(Location((0, 0, -23)))
    hang = [cut(h, shaft) for h in hang]
    yb = hub / 2 + 22
    head = fuse(cyl(10.8, 30, "y", (0, yb - 29, 0)), cyl(20, 26, "y", (0, yb, 0)), cyl(44, 100, "z", (0, yb + 66, -50)), cyl(12, 14, "x", (40, yb + 66, 0)))
    win = cyl(32, 4, "z", (0, yb + 66, 50))
    return [("body", body, "316L"), ("rotor", rotor, "17-4PH"), ("bearing hangers", group(hang), "316L"), ("shaft", shaft, "SI3N4"), ("pickup head", head, "A356"), ("display", win, "GLASS")]


@cached
def regulator(nps, cls):
    """Self acting back pressure regulator: globe body, diaphragm housing and spring tower. Stem along +Y."""
    b, ff = BORE[nps], FF_CV[cls][nps]
    boss = 0.66 * b + 33
    body, yb = _globe_body(nps, cls, ff, boss)
    y1 = yb + 34
    neck = fuse(cyl(boss, 14, "y", (0, yb, 0)), cyl(0.4 * b + 12, 40, "y", (0, yb, 0)))
    r = 82.0
    ring = circle(8, r - 9, origin=(0, y1 + 24, 0), axis=(0, 1, 0), ref=(1, 0, 0), start=22.5)
    low, up = holes(cyl(r, 12, "y", (0, y1, 0)), ring, 9), holes(cyl(r, 12, "y", (0, y1 + 12, 0)), ring, 9)
    tower = fuse(up, Solid.make_cone(62, 36, 50).moved(Location((0, y1 + 24, 0), (-90, 0, 0))), cyl(32, 96, "y", (0, y1 + 60, 0)))
    st = group([fuse(rod(8, 36).moved(Location((0, 0, -30))), hexp(13, 6.8)).moved(q) for q in ring] + [hexp(13, 6.8).moved(q * Location((0, 0, -24), (180, 0, 0))) for q in ring])
    scr = fuse(cyl(7, 50, "y", (0, y1 + 156, 0)), _hex(24, 10).moved(frame((0, y1 + 162, 0), (0, 1, 0))))
    plug = fuse(cyl(0.5 * b, 0.22 * b, "y", (0, 0.24 * b, 0)), cyl(4.5, yb - 0.3 * b, "y", (0, 0.3 * b, 0)))
    neck = cut(neck, cyl(4.5, 60, "y", (0, yb - 1, 0)))
    return [("body", body, "316L"), ("bonnet", cut(fuse(neck, low), cyl(4.5, 80, "y", (0, yb - 1, 0))), "316L"), ("spring housing", tower, "WCB"), ("housing bolts", st, "A193"), ("adjusting screw", scr, "304L"),
            ("plug", plug, "17-4PH")]


@cached
def coriolis_meter(nps, cls, ff):
    """Coriolis mass flow meter. Flow +Z, sensor case toward -Y, electronics on +Y."""
    od, t, rf, bc, n, hd, hub, y = FLANGE[cls][nps]
    b = BORE[nps]
    e1, e2 = _end_flanges(nps, cls, ff)
    r0 = OD[nps] / 2 + 6
    ends = fuse(e1, e2, cyl(r0, ff - 2 * t, at=(0, 0, -ff / 2 + t)), *[blk(0, 0, sz * 92, 62, 58, 54) for sz in (-1, 1)])
    ends = cut(ends, rod(b, ff / 2 - 80).moved(Location((0, 0, -ff / 2 - 1))), rod(b, ff / 2 - 80).moved(Location((0, 0, 81))))
    H, w = 236.0, 74.0
    prof = [(-116, -26), (116, -26), (116, -H + 84), (90, -H + 18), (44, -H), (-44, -H), (-90, -H + 18), (-116, -H + 84)]
    case = Solid.extrude(Face(Wire.make_polygon([(-w / 2, y_, z_) for z_, y_ in prof], close=True)), Vector(w, 0, 0))
    hollow = Solid.extrude(Face(Wire.make_polygon([(-w / 2 + 3, y_ + (3 if y_ < -30 else -3), z_ * 0.965) for z_, y_ in prof], close=True)), Vector(w - 6, 0, 0))
    case = cut(case, hollow, cyl(r0, ff, at=(0, 0, -ff / 2)), *[blk(0, 0, sz * 92, 62, 58, 54) for sz in (-1, 1)])
    tubes = []
    for sx in (-1, 1):
        pts = [(sx * 15, -29, -92), (sx * 15, -H + 40, -92), (sx * 15, -H + 40, 92), (sx * 15, -29, 92)]
        tubes.append(bent(pts, 17.0, 13.8, 52))
    yh = r0 + 40
    head = fuse(cyl(16, 46, "y", (0, r0 - 2, 0)), cyl(48, 118, "z", (0, yh + 52, -59)), cyl(12, 14, "x", (44, yh + 52, 20)))
    head = cut(head, cyl(r0, 300, at=(0, 0, -150)))
    return [("process ends", ends, "316L"), ("sensor case", case, "304L"), ("flow tubes", group(tubes), "316L"), ("electronics", head, "A356"), ("display", cyl(34, 4, "z", (0, yh + 52, 59)), "GLASS")]


@cached
def bowl_filter(nps, cls, ff, depth):
    """High pressure cartridge filter: ported head with a screwed bowl hanging toward -Y. Flow +Z."""
    e1, e2 = _end_flanges(nps, cls, ff)
    od, t, rf, bc, n, hd, hub, y = FLANGE[cls][nps]
    b = BORE[nps]
    R = 66.0
    head = fuse(e1, e2, cyl(hub / 2 * 0.95, ff - 2 * t, at=(0, 0, -ff / 2 + t)), cyl(R + 8, 96, "y", (0, -50, 0)), cyl(30, 10, "y", (0, 46, 0)))
    head = cut(head, rod(b, ff / 2 - 20).moved(Location((0, 0, -ff / 2 - 1))), rod(b, ff / 2 + 1).moved(Location((0, 0, 0))), cyl(R - 12, 38, "y", (0, -51, 0)), cyl(b / 2, 30, "y", (0, -30, 0)),
               bar((0, 0, -22), (0, -26, -44), b * 0.36))
    bowl = fuse(cyl(R, depth, "y", (0, -50 - depth, 0)), _hex(70, 20).moved(frame((0, -50 - depth, 0), (0, -1, 0))))
    bowl = cut(bowl, cyl(R - 12, depth - 14, "y", (0, -50 - depth + 14, 0)))
    el = cut(cyl(38, depth - 34, "y", (0, -50 - depth + 30, 0)), cyl(17, depth, "y", (0, -50 - depth + 20, 0)))
    core = cut(cyl(17, depth - 4, "y", (0, -50 - depth + 30, 0)), cyl(14, depth + 40, "y", (0, -50 - depth + 20, 0)))
    pop = cyl(9, 22, "y", (0, 56, 0))
    return [("head", head, "316L"), ("bowl", bowl, "316L"), ("cartridge", el, "FILTER"), ("cartridge core", core, "304L"), ("clogging indicator", pop, "PANEL")]


@cached
def duplex(nps, cls, ff, bd, up, down, mat="316L"):
    """Duplex filter: two bowls side by side along local X, one change-over valve between them. Flow +Z, covers on +Y.
    bd: bowl diameter, up and down: bowl height above and below the flow line."""
    od, t, rf, bc, n, hd, hub, y = FLANGE[cls][nps]
    b = BORE[nps]
    e1, e2 = _end_flanges(nps, cls, ff)
    xb = bd / 2 + 34
    za = min(0.62 * (ff / 2 - t - 22), 0.42 * bd)          # header arms enter the bowls off centre
    arms = [cyl(b / 2 + 7, 2 * xb, "x", (-xb, 0, sz * za)) for sz in (-1, 1)]
    bowls = [cyl(bd / 2, up + down, "y", (sx * xb, -down, 0)) for sx in (-1, 1)]
    rims = [cyl(bd / 2 + 16, 14, "y", (sx * xb, up - 14, 0)) for sx in (-1, 1)]
    mid = cyl(b / 2 + 16, up * 0.72 + b / 2 + 8, "y", (0, -b / 2 - 8, 0))
    necks = [cyl(hub / 2 * 0.95, ff / 2 - t - za + 2, at=(0, 0, z)) for z in (-ff / 2 + t, za - 2)]
    body = fuse(e1, e2, *necks, *arms, *bowls, *rims, mid)
    ring = [q for sx in (-1, 1) for q in circle(6, bd / 2 + 8, origin=(sx * xb, up + 12, 0), axis=(0, 1, 0), ref=(1, 0, 0), start=30)]
    body = cut(body, *[cyl(bd / 2 - 6, up + down, "y", (sx * xb, -down + 7, 0)) for sx in (-1, 1)], *[cyl(b / 2, 2 * xb, "x", (-xb, 0, sz * za)) for sz in (-1, 1)],
               *[rod(b, ff / 2 - za + 1).moved(Location((0, 0, z))) for z in (-ff / 2 - 1, za)], *[cyl(4, 13, "y", tuple((q * Location((0, 0, -25))).position)) for q in ring])
    cov = [holes(cyl(bd / 2 + 16, 12, "y", (sx * xb, up, 0)), [q for q in ring if q.position.X * sx > 0], 9) for sx in (-1, 1)]
    st = group([fuse(rod(8, 34).moved(Location((0, 0, -23))), hexp(13, 6.8)).moved(q) for q in ring])
    el = [cut(cyl(bd / 2 - 16, up + down - 34, "y", (sx * xb, -down + 7, 0)), cyl(bd / 2 - 16 - max(3, bd * 0.12), up + down, "y", (sx * xb, -down + 10, 0))) for sx in (-1, 1)]
    ys = up * 0.72
    stem = cyl(9, up + 48 - ys, "y", (0, ys, 0))
    lever = cut(fuse(blk(0, up + 36, 0, 40, 14, 40), box(-9, 9, up + 30, up + 42, 0, 0.62 * ff)), cyl(9, 2 * up + 100, "y", (0, 0, 0)))
    pl = group([hexp(24, 14).moved(frame((sx * xb, -down, 0), (0, -1, 0))) for sx in (-1, 1)])
    return [("body", body, mat), ("covers", group(cov), mat), ("cover studs", st, "A193"), ("elements", group(el), "FILTER"), ("change-over stem", stem, "17-4PH"), ("change-over lever", lever, "304L"), ("drain plugs", pl, mat)]


@cached
def triplex_pump(hand):
    """Triplex plunger pump with an integral gear. Crankshaft along X at the origin, feet at z = -160, plungers toward +Y (hand = 1)
    or -Y (hand = -1). The input shaft sits 110 behind the crankshaft and points to -X."""
    h = float(hand)
    def bx(x0, x1, y0, y1, z0, z1):
        return box(x0, x1, min(h * y0, h * y1), max(h * y0, h * y1), z0, z1)
    def cy(r, y0, y1, x, z):
        return cyl(r, y1 - y0, "y", (x, min(h * y0, h * y1), z))
    prof = [(-190, -142), (-190, 60), (-140, 150), (30, 150), (110, 92), (110, -142)]
    case = Solid.extrude(Face(Wire.make_polygon([(-190, h * a, b) for a, b in prof], close=True)), Vector(380, 0, 0))
    foot = [(sx * 170, sy) for sx in (-1, 1) for sy in (-205, 125)]
    case = fuse(case, bx(-205, 205, -230, 150, -160, -140), bx(-170, 170, 108, 236, -78, 84), *[bx(x - 6, x + 6, -228, -188, -142, -60) for x in (-138, 0, 138)],
                cyl(30, 26, "z", (90, h * -60, 149)))
    case = cut(case, *[cyl(8.75, 60, at=(x, h * y, -190)) for x, y in foot], *[cy(30, 120, 240, x, 0) for x in (-105, 0, 105)], bx(-140, 140, 236, 180, 40, 90))
    gear = fuse(bx(-226, -190, -178, 70, -92, 92), cyl(44, 30, "x", (-250, h * -110, 0)))
    gear = cut(gear, cyl(16, 200, "x", (-300, h * -110, 0)))
    shaft = cyl(16, 100, "x", (-301, h * -110, 0))
    side = [bx(sx * 160 - 10, sx * 160 + 10, 236, 302, -70, 76) for sx in (-1, 1)]
    fluid = fuse(bx(-190, 190, 300, 412, -112, 124), *side, cyl(OD[2] / 2, 17, "x", (189.5, h * 355, -75)), cyl(OD[1] / 2, 17, "x", (-206.5, h * 355, 85)))
    fluid = cut(fluid, cyl(26, 420, "x", (-150, h * 355, -75)), cyl(12.2, 420, "x", (-260, h * 355, 85)), *[cyl(17, 190, "z", (x, h * 355, -90)) for x in (-105, 0, 105)],
                *[cy(18.4, 290, 372, x, 0) for x in (-105, 0, 105)])
    pl = group([cy(18, 200, 330, x, 0) for x in (-105, 0, 105)])
    gl = group([cut(cy(36, 276, 299.8, x, 0), cy(18.2, 270, 310, x, 0)) for x in (-105, 0, 105)])
    caps = group([fuse(cyl(33, 16, "z", (x, h * 355, 124)), _hex(46, 20).moved(Location((x, h * 355, 140)))) for x in (-105, 0, 105)]
                 + [fuse(cy(33, 412, 424, x, -10), _hex(46, 16).moved(frame((x, h * 424, -10), (0, h, 0)))) for x in (-105, 0, 105)])
    plug = _hex(60, 24).moved(frame((-190, h * 355, -75), (-1, 0, 0)))
    damp = fuse(cyl(20, 26, "x", (190, h * 355, 85)), blk(228, h * 355, 85, 50, 50, 50), cyl(17, 24, "z", (228, h * 355, 109)), cyl(54, 190, "z", (228, h * 355, 150)), cyl(38, 18, "z", (228, h * 355, 133)),
                cyl(38, 16, "z", (228, h * 355, 340)), cyl(14, 30, "z", (228, h * 355, 354)))
    glass = cyl(20, 8, "x", (190, h * -60, -40))
    return [("crankcase", case, "GJL-250"), ("gear housing", gear, "GJL-250"), ("input shaft", shaft, "42CrMo4"), ("fluid end", fluid, "316L"), ("plungers", pl, "SI3N4"), ("packing glands", gl, "BRONZE"),
            ("valve covers", caps, "316L"), ("suction end plug", plug, "316L"), ("pulsation damper", damp, "316L"), ("oil sight glass", glass, "GLASS")]


@cached
def motor_parts(size):
    """kit.motor with the terminal box trimmed to the frame and clearance for the foot bolt heads."""
    H, D, L_, sd, sl, A, B, mass = MOTOR[size]
    ps = {n: (n2, m, w) for n, n2, m, w in motor(size)}
    body = ps["Motor frame"][0]
    d = 24 if H >= 250 else 20 if H >= 225 else 16 if H >= 200 else 12
    body = cut(body, *[cyl(ISO[d][4] / 2 + 3, 60, at=(-L_ * 0.5 + i * B / 2, sy * A / 2, -H + 16)) for i in (-1, 1) for sy in (-1, 1)])
    out = []
    for n, (sol, m, w) in ps.items():
        if n == "Motor frame":
            sol = body
        elif n == "Motor fan cowl":                      # four lugs that fix the cowl to the end of the frame
            lug = [box(-0.868 * L_, -0.835 * L_, 0.42 * D, D / 2 + 1, -14, 14).moved(Location((0, 0, 0), (a_, 0, 0))) for a_ in (45, 135, 225, 315)]
            sol = cut(fuse(sol, *lug), body)
            sol = max(sol.solids(), key=lambda q: q.volume)
        elif n == "Motor terminal box":
            sol = cut(sol, body)
            sol = max(sol.solids(), key=lambda q: q.volume)
        out.append((n.replace("Motor ", ""), sol, m))
    return out


def place_motor(sub, size, loc, label, kw, prefix):
    """Motor with its shaft along local +X, shoulder at the origin, feet at z = -shaft height."""
    share = {"frame": 0.80, "drive end shield": 0.08, "fan cowl": 0.03, "shaft end": 0.06, "terminal box": 0.03}
    for n, sol, m in motor_parts(size):
        sub.std(f"{prefix}-{n.replace(' ', '-')}", f"{label}: {n}", lambda q=sol: q, loc, mat=m, kind="buy", note=f"IEC frame {size}, {kw}, totally enclosed, fan cooled.")
        it = sub.items[f"{prefix}-{n.replace(' ', '-')}"]
        it.mass, it.dirty = MOTOR[size][7] * share[n], True
        if m == "GJL-250":
            it.finish = "blue"


@cached
def chip_detector(nps, cls, ff):
    """Magnetic chip detector housing: a small cyclone chamber with a self closing valve and a magnetic plug underneath. Flow +Z."""
    e1, e2 = _end_flanges(nps, cls, ff)
    od, t, rf, bc, n, hd, hub, y = FLANGE[cls][nps]
    b = BORE[nps]
    body = fuse(e1, e2, cyl(hub / 2 * 0.95, ff - 2 * t, at=(0, 0, -ff / 2 + t)), cyl(44, 92, "y", (0, -84, 0)), cyl(26, 24, "y", (0, -106, 0)))
    body = cut(body, rod(b, ff + 2).moved(Location((0, 0, -ff / 2 - 1))), cyl(36, 70, "y", (0, -76, 0)), cyl(13, 60, "y", (0, -108, 0)))
    plug = fuse(cyl(12.8, 40, "y", (0, -106, 0)), cyl(6, 26, "y", (0, -66, 0)), hexp(36, 14).moved(frame((0, -106, 0), (0, -1, 0))), cyl(10, 34, "y", (0, -154, 0)))
    return [("housing", body, "316L"), ("magnetic plug", plug, "17-4PH")]


@cached
def air_cooler(w, h, t, tank, fan_d, depth, motor_d, motor_l):
    """Oil to air cooler. Core in the XZ plane, centred on X, bottom at z = 0, front face at y = 0, air leaving toward -Y.
    w, h: core face; t: core thickness; tank: width of the side headers; fan ring at y = -depth."""
    core = box(-w / 2, w / 2, -t, 0, 0, h)
    n = int(h / 25)
    plates = group([box(-w / 2, w / 2, 0, 1.5, (i + 0.5) * h / n - 3, (i + 0.5) * h / n + 3) for i in range(n)])
    hd = group([cut(box(min(sx * w / 2, sx * (w / 2 + tank)), max(sx * w / 2, sx * (w / 2 + tank)), -t, 0, 0, h), box(min(sx * (w / 2 + 6), sx * (w / 2 + tank - 6)), max(sx * (w / 2 + 6), sx * (w / 2 + tank - 6)), -t + 6, -6, 6, h - 6)) for sx in (-1, 1)])
    zc = h / 2
    r = fan_d / 2
    y1, y2 = -t, -depth
    # shroud: square box closed by a plate with the fan ring
    sh = cut(box(-w / 2, w / 2, y2, y1, 0, h), box(-w / 2 + 2, w / 2 - 2, y2 + 2, y1 + 1, 2, h - 2), cyl(r + 6, 20, "y", (0, y2 - 10, zc)))
    ring = cut(cyl(r + 8, 108, "y", (0, y2 - 108, zc)), cyl(r + 6, 200, "y", (0, y2 - 150, zc)))
    hub = cyl(0.17 * fan_d, 60, "y", (0, y2 - 74, zc))
    bl = [box(-0.06 * fan_d, 0.06 * fan_d, -2, 2, 0.15 * fan_d, r - 1).moved(Location((0, y2 - 44, zc)) * Location((0, 0, 0), (0, 51.43 * i, 0)) * Location((0, 0, 0), (0, 0, 28))) for i in range(7)]
    fan = fuse(hub, *bl)
    mot = fuse(cyl(motor_d / 2, motor_l, "y", (0, y2 - 90 - motor_l, zc)), cyl(motor_d / 2 + 4, 14, "y", (0, y2 - 104, zc)), box(-motor_d * 0.3, motor_d * 0.3, y2 - 80 - motor_l * 0.7, y2 - 80 - motor_l * 0.3, zc + motor_d * 0.4, zc + motor_d * 0.78))
    shaft = cyl(12, 40, "y", (0, y2 - 92, zc))
    fan = cut(fan, shaft)
    mot = cut(mot, shaft)
    bars = [bar((sx * (r + 5), y2 - 115.2, zc + sz * 60), (sx * motor_d * 0.42, y2 - 115.2, zc + sz * 60), 7) for sx in (-1, 1) for sz in (-1, 1)]
    rings = [cut(cyl(q + 3, 4, "y", (0, y2 - 112.2, zc)), cyl(q, 10, "y", (0, y2 - 115, zc))) for q in np.linspace(motor_d / 2 + 26, r + 4, max(4, int((r - motor_d / 2) / 34)))]
    grille = cut(fuse(*rings, *bars), cyl(motor_d / 2 + 4.05, 40, "y", (0, y2 - 120, zc)))
    return [("core", core, "6061"), ("core plates", plates, "6061"), ("header tanks", hd, "6061"), ("shroud", sh, "PANEL"), ("fan ring", ring, "PANEL"), ("fan", fan, "A356"),
            ("fan shaft", shaft, "42CrMo4"), ("fan motor", mot, "GJL-250"), ("guard and motor mount", grille, "A36")]


@cached
def upright_cooler(w, h, t, tank, depth, fan_d, n):
    """Oil to air cooler, taller than wide. Core in the XZ plane with the header tanks below and above it, centred on X, bottom at
    z = 0, front face at y = 0, air leaving toward -Y through n fan openings one above the other in the back plate at y = -depth."""
    core = box(-w / 2, w / 2, -t, 0, tank, tank + h)
    m = int(w / 25)
    plates = group([box(-w / 2 + (i + 0.5) * w / m - 3, -w / 2 + (i + 0.5) * w / m + 3, 0, 1.5, tank, tank + h) for i in range(m)])
    hd = group([cut(box(-w / 2, w / 2, -t, 0, z, z + tank), box(-w / 2 + 6, w / 2 - 6, -t + 6, -6, z + 6, z + tank - 6)) for z in (0, tank + h)])
    side = group([box(min(sx * w / 2, sx * (w / 2 + 5)), max(sx * w / 2, sx * (w / 2 + 5)), -t - 30, 0, 0, h + 2 * tank) for sx in (-1, 1)])
    zf = [tank + h * (i + 0.5) / n for i in range(n)]
    sh = cut(box(-w / 2, w / 2, -depth, -t, tank, tank + h), box(-w / 2 + 2, w / 2 - 2, -depth + 2, -t + 1, tank + 2, tank + h - 2), *[cyl(fan_d / 2 + 6, 20, "y", (0, -depth - 10, z)) for z in zf])
    sh = fuse(sh, *[box(-w / 2 + 1, w / 2 - 1, -depth + 1, -t - 1, tank + h * i / n - 1, tank + h * i / n + 1) for i in range(1, n)])
    return [("core", core, "6061"), ("core plates", plates, "6061"), ("header tanks", hd, "6061"), ("side plates", side, "6061"), ("shroud", sh, "PANEL")]


@cached
def fan_unit(fan_d, motor_d, motor_l):
    """Axial fan with motor and guard. Origin in the middle of the opening it is bolted over, air leaving toward -Y."""
    r = fan_d / 2
    ring = cut(cyl(r + 8, 108, "y", (0, -108, 0)), cyl(r + 6, 200, "y", (0, -150, 0)))
    shaft = cyl(12, 40, "y", (0, -92, 0))
    bl = [box(-0.06 * fan_d, 0.06 * fan_d, -2, 2, 0.15 * fan_d, r - 1).moved(Location((0, -44, 0)) * Location((0, 0, 0), (0, 51.43 * i, 0)) * Location((0, 0, 0), (0, 0, 28))) for i in range(7)]
    fan = cut(fuse(cyl(0.17 * fan_d, 60, "y", (0, -74, 0)), *bl), shaft)
    mot = fuse(cyl(motor_d / 2, motor_l, "y", (0, -90 - motor_l, 0)), cyl(motor_d / 2 + 4, 14, "y", (0, -104, 0)), box(-motor_d * 0.3, motor_d * 0.3, -80 - motor_l * 0.7, -80 - motor_l * 0.3, motor_d * 0.4, motor_d * 0.78))
    mot = cut(mot, shaft)
    bars = [bar((sx * (r + 5), -115.2, sz * 60), (sx * motor_d * 0.42, -115.2, sz * 60), 7) for sx in (-1, 1) for sz in (-1, 1)]
    rings = [cut(cyl(q + 3, 4, "y", (0, -112.2, 0)), cyl(q, 10, "y", (0, -115, 0))) for q in np.linspace(motor_d / 2 + 26, r + 4, max(4, int((r - motor_d / 2) / 34)))]
    grille = cut(fuse(*rings, *bars), cyl(motor_d / 2 + 4.05, 40, "y", (0, -120, 0)))
    return [("fan ring", ring, "PANEL"), ("fan", fan, "A356"), ("fan shaft", shaft, "42CrMo4"), ("fan motor", mot, "GJL-250"), ("guard and motor mount", grille, "A36")]


@cached
def piston_pump():
    """Axial piston pump, shaft along +X toward the motor. Mounting face at x = 0, body toward -X. Suction port up, pressure port toward -Y."""
    body = fuse(cyl(150, 30, "x", (-30, 0, 0)), cyl(132, 230, "x", (-260, 0, 0)), box(-190, -60, -128, 128, -150, 128), cyl(118, 130, "x", (-390, 0, 0)),
                box(-352, -208, -84, 84, 90, 225), box(-352, -208, -205, -90, -62, 62), box(-300, -170, 90, 176, -50, 70))
    body = cut(body, cyl(51, 160, "z", (-280, 0, 70)), cyl(19, 160, "y", (-280, -210, 0)), *[cyl(8, 26, "z", (-280 + sx * 38.9, sy * 65.1, 200)) for sx in (-1, 1) for sy in (-1, 1)],
               *[cyl(6, 26, "y", (-280 + sx * 34.95, -206, sz * 17.85)) for sx in (-1, 1) for sz in (-1, 1)])
    ctl = cut(fuse(box(-346, -206, -52, 52, -176, -90), cyl(18, 60, "x", (-404, 0, -150))), cyl(132, 230, "x", (-260, 0, 0)), cyl(118, 130, "x", (-390, 0, 0)), box(-190, -60, -128, 128, -150, 128))
    ctl = max(ctl.solids(), key=lambda q: q.volume)
    spool = fuse(box(-290, -180, 176, 216, -30, 50), cyl(15, 40, "x", (-330, 196, 10)))
    drain = fuse(hexp(41, 14).moved(Location((-120, 0, 132.1))), cyl(14, 40, "z", (-120, 0, 144)))
    shaft = cyl(35, 120, "x", (0, 0, 0))
    return [("body", body, "GJS-400"), ("control valve", spool, "GJL-250"), ("stroke cylinder", ctl, "GJS-400"), ("case drain fitting", drain, "316L"), ("shaft", shaft, "42CrMo4")]


@cached
def aux_pump_set():
    """Direct current motor with a scavenge pump (middle at x = 100) and a pressure pump (x = 193) on one shaft along +X. Shaft height
    90 above the base. 1 inch ports at y = -55 and +55, sockets 14 deep."""
    mot = fuse(cyl(80, 200, "x", (-280, 0, 0)), cyl(87, 20, "x", (-300, 0, 0)), cyl(87, 40, "x", (-80, 0, 0)), *[box(-250, -130, min(sy * 45, sy * 88), max(sy * 45, sy * 88), -90, -52) for sy in (-1, 1)])
    shaft = cyl(12, 270, "x", (-40, 0, 0))
    mot = cut(mot, shaft)
    tb = cut(box(-245, -135, -55, 55, 70, 145), cyl(80, 200, "x", (-280, 0, 0)))
    bell = cut(fuse(cyl(80, 12, "x", (-40, 0, 0)), cyl(58, 84, "x", (-34, 0, 0)), cyl(70, 12, "x", (43, 0, 0))), cyl(46, 78, "x", (-41, 0, 0)), cyl(12, 200, "x", (-60, 0, 0)), box(-20, 25, -30, 30, 0, 100))

    def pump(x0, x1):
        xm = (x0 + x1) / 2
        b = fuse(box(x0, x1, -45, 45, -58, 58), *[cyl(26, 10, "y", (xm, y, 0)) for y in (-55, 45)], cyl(15, 26, "z", (xm, 0, 57)))
        return cut(b, cyl(12, 400, "x", (x0 - 10, 0, 0)), *[cyl(OD[1] / 2, 14.5, "y", (xm, y, 0)) for y in (-55.5, 41)], *[cyl(12, 20, "y", (xm, y, 0)) for y in (-45, 25)])
    ends = group([fuse(cyl(20, 6, "x", (233, 0, 0)), *[cyl(6, 9, "x", (233, sy * 32, sz * 44)) for sy in (-1, 1) for sz in (-1, 1)])])
    return [("motor", mot, "GJL-250"), ("shaft", shaft, "42CrMo4"), ("terminal box", tb, "A356"), ("bell housing", bell, "GJL-250"), ("scavenge pump", pump(55, 145), "GJS-400"), ("pressure pump", pump(145, 233), "GJS-400"), ("end cover", ends, "GJS-400")]


@cached
def butterfly_valve(nps, ff):
    """Lug butterfly valve between class 150 flanges, lever locked open with a position switch. Flow +Z, stem +Y."""
    od, t, rf, bc, n, hd, hub, y = FLANGE[150][nps]
    b = BORE[nps]
    ring = circle(n, bc / 2, origin=(0, 0, ff / 2), axis=(0, 0, 1), ref=(1, 0, 0), start=180 / n)
    body = fuse(cyl(rf / 2 + 4, ff, at=(0, 0, -ff / 2)), *[cyl(hd / 2 + 9, ff - 6, at=(q.position.X, q.position.Y, -ff / 2 + 3)) for q in ring], cyl(18, bc / 2 + 70, "y"), box(-34, 34, bc / 2 + 60, bc / 2 + 70, -26, 26))
    body = cut(body, rod(b, ff + 2).moved(Location((0, 0, -ff / 2 - 1))), *[cyl(hd / 2, ff + 2, at=(q.position.X, q.position.Y, -ff / 2 - 1)) for q in ring], cyl(9, bc, "y"))
    disc = fuse(box(-b * 0.0 - 4, 4, -b / 2 + 1, b / 2 - 1, -b * 0.34, b * 0.34), cyl(8.9, bc / 2 + 96, "y", (0, -b / 2 + 1, 0)))
    y0 = bc / 2 + 70
    lever = fuse(box(-14, 14, y0 + 10, y0 + 18, -14, 190), box(-22, 22, y0 + 0.5, y0 + 9, -22, 22))
    lever = cut(lever, cyl(8.9, 60, "y", (0, y0 - 10, 0)))
    sw = box(-60, -24, y0, y0 + 43, -26, 26)
    return [("body", body, "GJS-400"), ("disc", disc, "316L"), ("lever", lever, "304L"), ("position switch", sw, "PCB")]


@cached
def expansion_joint(nps, ff):
    """Rubber expansion joint with floating class 150 flanges. Along +Z, centred."""
    od, t, rf, bc, n, hd, hub, y = FLANGE[150][nps]
    b = BORE[nps]
    r, R = b / 2, b / 2 + 26
    h = ff / 2
    bel = rev([(-h, r), (-h, rf / 2), (-h + 9, rf / 2), (-h + 9, r + 14), (-24, r + 14), (-8, R), (8, R), (24, r + 14), (h - 9, r + 14), (h - 9, rf / 2), (h, rf / 2), (h, r)], axis="z")
    fl = [cut(tube(od, 2 * r + 30, 16).moved(Location((0, 0, z))), *[cyl(hd / 2, 30, at=(q.position.X, q.position.Y, z - 5)) for q in circle(n, bc / 2, axis=(0, 0, 1), ref=(1, 0, 0), start=180 / n)]) for z in (-h + 9, h - 25)]
    return [("bellows", bel, "RUBBER"), ("flanges", group(fl), "A36")]


@cached
def tank_top_filter(nps, d, depth):
    """Return filter that stands on a tank top: head with a side flange toward +Y, bowl hanging into the tank. Tank surface at z = 0."""
    od, t, rf, bc, n, hd, hub, y = FLANGE[150][nps]
    f = holes(fuse(rod(rf, 1.6), rod(od, t).moved(Location((0, 0, 1.6)))), circle(n, bc / 2, origin=(0, 0, t + 1.6), axis=(0, 0, 1), ref=(1, 0, 0), start=180 / n), hd)
    R = d / 2
    face = R + 74
    zc = 92.0
    f = f.moved(frame((0, face, zc), (0, -1, 0), (1, 0, 0)))
    head = fuse(cyl(R + 26, 14), cyl(R + 10, 190), f, cyl(OD[nps] / 2 + 4, 74, "y", (0, R, zc)), cyl(R + 24, 16, at=(0, 0, 174)))
    head = cut(head, cyl(R, 180, at=(0, 0, 14)), cyl(R - 8, 20, at=(0, 0, -1)), cyl(BORE[nps] / 2, 90, "y", (0, R - 10, zc)))
    ring = circle(6, R + 17, origin=(0, 0, 204), axis=(0, 0, 1), ref=(1, 0, 0), start=30)
    head = cut(head, *[cyl(5, 16, at=(q.position.X, q.position.Y, 176)) for q in ring])
    cov = cut(fuse(cyl(R + 24, 14, at=(0, 0, 190)), cyl(16, 26, at=(0, 0, 204))), *[cyl(5.5, 30, at=(q.position.X, q.position.Y, 180)) for q in ring])
    st = group([fuse(rod(10, 28).moved(Location((0, 0, -26))), hexp(16, 6.4)).moved(q) for q in ring])
    bowl = cut(cyl(R - 8.2, depth, at=(0, 0, -depth)), cyl(R - 12, depth, at=(0, 0, -depth + 4)))
    el = cut(cyl(R - 24, depth + 10, at=(0, 0, -depth + 4)), cyl(R - 56, depth + 40, at=(0, 0, -depth)))
    return [("head", head, "GJS-400"), ("cover", cov, "GJS-400"), ("cover bolts", st, "8.8"), ("bowl", bowl, "304L"), ("element", el, "FILTER")]


@cached
def co2_cylinder(d, h, t, pilot):
    """45 kg carbon dioxide cylinder with siphon tube, valve and discharge head. Base at z = 0, outlet toward -Y at z = h + 96.
    pilot = 1 carries an electric and manual control head, 0 is opened by pressure from the others."""
    r = d / 2
    zs = h - r * 0.86
    def prof(o, b0):
        R = r - o
        a = [(b0, 0.0), (b0, R - 22), (b0 + 7, R - 8), (b0 + 24, R)]
        n = 7
        rn = 34.0 - o
        for i in range(n + 1):                          # ogive shoulder
            q = math.pi / 2 * i / n
            a.append((zs + (h - 26 - zs - o) * math.sin(q), rn + (R - rn) * math.cos(q) ** 0.8 if i < n else rn))
        return a
    out = prof(0, 0) + [(h, 34.0), (h, 0.0)]
    inn = prof(t, 12.0) + [(h - 30, 0.0)]
    shell = cut(rev(out, axis="z"), rev(inn, axis="z"), cyl(17, 80, at=(0, 0, h - 60)))
    tubei = cut(cyl(9, h - 66, at=(0, 0, 40)), cyl(6.5, h, at=(0, 0, 30)))
    zv = h + 96
    body = fuse(cyl(17, 40, at=(0, 0, h - 26)), hexp(46, 30).moved(Location((0, 0, h + 14))), cyl(23, 78, at=(0, 0, h + 44)), cyl(17, 62, "y", (0, -62, zv - 20)), cyl(12, 40, "x", (0, 0, h + 66)))
    body = cut(body, cyl(10, 60, "y", (0, -70, zv - 20)))
    head = fuse(cyl(30, 34, at=(0, 0, h + 122)), cyl(9, 40, "x", (24, 0, h + 138)), cyl(5.5, 22, at=(0, 0, h + 156)))
    out = [("shell", shell, "42CrMo4"), ("siphon tube", tubei, "CU"), ("valve", body, "BRONZE"), ("pressure opened head", head, "BRONZE")]
    if pilot:
        ctl = fuse(cyl(27, 70, "x", (40, 0, h + 66)), box(52, 104, -30, 30, h + 84, h + 127), cyl(9, 14, "x", (103, 0, h + 106)))
        lev = fuse(cyl(7, 26, "y", (72, -52, h + 66)), box(66, 78, -58, -52, h + 20, h + 74))
        lev = cut(lev, cyl(27, 70, "x", (40, 0, h + 66)))
        out += [("electric control head", cut(ctl, cyl(12, 60, "x", (0, 0, h + 66))), "ASSY"), ("manual release lever", lev, "304L")]
    return out


@cached
def manifold_check():
    """Threaded check valve between a cylinder hose and the manifold. Along +Z from z = 0 to 74."""
    b = fuse(rod(30, 74), hexp(38, 18).moved(Location((0, 0, 8))), hexp(38, 18).moved(Location((0, 0, 48))))
    b = cut(b, rod(15, 90).moved(Location((0, 0, -5))))
    pop = cut(rod(14.6, 20).moved(Location((0, 0, 30))), rod(8, 10).moved(Location((0, 0, 42))))
    return [("body", b, "BRONZE"), ("poppet", pop, "304L")]


@memo
def grate_panel(lx, ly, pitch=30.0, bar_h=32.0, bar_t=5.0):
    """Bar grating panel, top at z = 0, bearing bars along Y, edge bars all round."""
    n = int((lx - 2 * bar_t) / pitch)
    x0 = -(n - 1) * pitch / 2
    bars = [box(x0 + i * pitch - bar_t / 2, x0 + i * pitch + bar_t / 2, -ly / 2 + bar_t, ly / 2 - bar_t, -bar_h, 0) for i in range(n)]
    m = int((ly - 60) / 100)
    rods = [box(-lx / 2 + bar_t, lx / 2 - bar_t, (j - (m - 1) / 2) * 100 - 3, (j - (m - 1) / 2) * 100 + 3, -7, 0) for j in range(m)]
    edge = cut(box(-lx / 2, lx / 2, -ly / 2, ly / 2, -bar_h, 0), box(-lx / 2 + bar_t, lx / 2 - bar_t, -ly / 2 + bar_t, ly / 2 - bar_t, -bar_h - 1, 1))
    return fuse(edge, *bars, *rods)


@cached
def coupling_set(d1, d2, od, l1, l2, gap):
    """Jaw coupling between two shafts along X. Local origin at the end of the driving shaft, driven shaft starts at x = gap."""
    h1 = cut(fuse(cyl(od / 2, 22, "x", (-22, 0, 0)), cyl(od * 0.36, l1, "x", (-l1, 0, 0))), cyl(d1 / 2, 200, "x", (-199, 0, 0)))
    h2 = cut(fuse(cyl(od / 2, 22, "x", (gap, 0, 0)), cyl(od * 0.36, l2, "x", (gap, 0, 0))), cyl(d2 / 2, 200, "x", (gap - 1, 0, 0)))
    sp = tube(od * 0.96, od * 0.4, gap).moved(Location((0, 0, 0), (0, 90, 0)))
    return [("driving hub", h1, "GJS-400"), ("driven hub", h2, "GJS-400"), ("elastomer insert", sp, "RUBBER")]


@memo
def guard(r, L_, h, t=2.0):
    """Coupling guard: sheet half round over the shaft with straight sides and feet. Along X from x = 0, axis at z = 0, feet at z = -h."""
    o = fuse(cyl(r, L_, "x"), box(0, L_, -r, r, -h, 0))
    i = fuse(cyl(r - t, L_ + 2, "x", (-1, 0, 0)), box(-1, L_ + 1, -r + t, r - t, -h - 1, 0))
    f = [box(x0, x0 + 30, sy * (r + 14) - 16, sy * (r + 14) + 16, -h, -h + 4) for x0 in (6, L_ - 36) for sy in (-1, 1)]
    return cut(fuse(cut(o, i), *f), *[cyl(4.5, 20, at=(x0 + 15, sy * (r + 17), -h - 5)) for x0 in (6, L_ - 36) for sy in (-1, 1)])


def _globe_body(nps, cls, ff, boss):
    """Globe body with an inside web and seat, so a cut shows the real flow path. Returns the solid and the bonnet joint height."""
    b = BORE[nps]
    od, t, rf, bc, n, hd, hub, y = FLANGE[cls][nps]
    w = 11 if cls == 600 else 7
    e1, e2 = _end_flanges(nps, cls, ff)
    rc = 0.66 * b
    yb = 1.25 * b + 12
    body = fuse(e1, e2, cyl(hub / 2 * 0.95, ff - 2 * t, at=(0, 0, -ff / 2 + t)), Solid.make_sphere(1.02 * b + w), cyl(rc + w, yb, "y"), cyl(boss, 15, "y", (0, yb - 15, 0)))
    ry = 0.42 * b
    z0 = ff / 2 - t
    body = cut(body, rod(b, t + 2).moved(Location((0, 0, -ff / 2 - 1))), rod(b, t + 2).moved(Location((0, 0, ff / 2 - t - 1))),
               bar((0, 0, -z0 - 0.5), (0, -ry, -0.15 * b), 0.42 * b), bar((0, 0, z0 + 0.5), (0, ry, 0.15 * b), 0.42 * b),
               cyl(rc, 0.72 * b, "y", (0, -0.86 * b, 0)), cyl(rc, yb, "y", (0, 0.14 * b, 0)), cyl(0.36 * b, b, "y", (0, -0.5 * b, 0)))
    return body, yb


@cached
def control_valve(nps, cls, body_mat="316L", act=150.0):
    """Globe metering valve with an electric ball-screw actuator that closes on a spring when power is lost."""
    b, ff = BORE[nps], FF_CV[cls][nps]
    boss = 0.66 * b + 33
    body, yb = _globe_body(nps, cls, ff, boss)
    nb = 6
    ring = circle(nb, boss - 10, origin=(0, yb + 15, 0), axis=(0, 1, 0), ref=(1, 0, 0), start=30)
    rs = max(4.5, 0.12 * b)
    bon = cut(fuse(cyl(boss, 15, "y", (0, yb, 0)), cyl(0.34 * b + 9, 62, "y", (0, yb, 0))), cyl(rs, 90, "y", (0, yb - 1, 0)))
    bon = holes(bon, ring, 11)
    body = holes(body, [flip(q, 15) * Location((0, 0, 0), (180, 0, 0)) for q in ring], 11, 16)
    st = group([fuse(rod(10, 42).moved(Location((0, 0, -27))), hexp(16, 8.4)).moved(q) for q in ring])
    y1 = yb + 62
    leg = 150.0
    yoke = fuse(cyl(0.34 * b + 20, 12, "y", (0, y1 - 12, 0)), *[box(sx * 46 - 6, sx * 46 + 6, y1 - 12, y1 + leg, -16, 16) for sx in (-1, 1)],
                box(-52, 52, y1 - 12, y1, -16, 16), cyl(68, 12, "y", (0, y1 + leg - 12, 0)))
    yoke = cut(yoke, cyl(0.34 * b + 9, 200, "y", (0, y1 - 100, 0)), cyl(rs + 6, 300, "y", (0, y1, 0)))
    ys = 0.14 * b
    plug = fuse(cyl(0.355 * b, 0.10 * b, "y", (0, ys - 0.02 * b, 0)), cyl(0.5 * b, 0.22 * b, "y", (0, ys + 0.08 * b, 0)), cyl(rs, y1 + 40 - ys, "y", (0, ys, 0)))
    ya = y1 + leg
    coup = cut(blk(0, y1 + 58, 0, 34, 36, 22), cyl(rs, 24, "y", (0, y1 + 40 - 24, 0)))
    rod2 = cyl(rs + 3, ya - (y1 + 76), "y", (0, y1 + 76, 0))
    ra = act / 2
    a = fuse(cyl(ra, 170, "y", (0, ya, 0)), cyl(ra + 7, 12, "y", (0, ya + 170, 0)), cyl(ra * 0.92, 62, "y", (0, ya + 182, 0)),
             cyl(26, ra + 34, "x", (0, ya + 100, 0)), blk(0, ya + 60, -ra - 14, 74, 84, 52))
    a = cut(a, cyl(rs + 3, 20, "y", (0, ya - 1, 0)))
    scale = blk(54, y1 + 62, 0, 4, 74, 26)
    return [("body", body, body_mat), ("bonnet", bon, body_mat), ("bonnet studs", st, "A193"), ("plug and stem", plug, "17-4PH"), ("yoke", yoke, "GJS-400"),
            ("stem coupling", coup, "304L"), ("actuator rod", rod2, "17-4PH"), ("actuator", a, "A356"), ("travel scale", scale, "304L")]


@cached
def check_valve(nps, cls, body_mat="316L"):
    """Piston lift check valve with a bolted cover. Install in a horizontal or upward line."""
    b, ff = BORE[nps], FF[cls][nps]
    boss = 0.66 * b + 33
    body, yb = _globe_body(nps, cls, ff, boss)
    ring = circle(6, boss - 10, origin=(0, yb + 14, 0), axis=(0, 1, 0), ref=(1, 0, 0), start=30)
    cov = holes(cyl(boss, 14, "y", (0, yb, 0)), ring, 11)
    body = holes(body, [q * Location((0, 0, -14)) for q in ring], 11, 16)
    st = group([fuse(rod(10, 41).moved(Location((0, 0, -27))), hexp(16, 8.4)).moved(q) for q in ring])
    ys = 0.14 * b
    piston = fuse(cyl(0.50 * b, 0.16 * b, "y", (0, ys, 0)), cyl(0.36 * b, 0.45 * b, "y", (0, ys, 0)))
    r0, y0, y1, w_ = 0.42 * b, ys + 0.16 * b, yb, 2.6
    coil = group([tube(2 * r0 + 5, 2 * r0 + 0.2, w_).moved(Location((0, y0 + w_ + i * (y1 - y0 - w_) / 5, 0), (90, 0, 0))) for i in range(6)])
    return [("body", body, body_mat), ("cover", cov, body_mat), ("cover studs", st, "A193"), ("piston", piston, "17-4PH"), ("spring", coil, "A286")]


SSOV_OD = 196.0


@cached
def shutoff_valve(nps, cls, body_mat="316L"):
    """Coaxial shutoff valve: a pressure-balanced tube slides onto its seat. Gas pressure behind the piston holds it open,
    a stack of disc springs closes it. Flow +Z."""
    ff, od, b = FF[cls][nps], SSOV_OD, BORE[nps]
    t = FLANGE[cls][nps][1]
    e1, e2 = _end_flanges(nps, cls, ff)
    z0, z1 = -ff / 2 + t + 1.6, ff / 2 - t - 1.6
    # three body sections held by tie bolts: inlet head, cylinder, seat head
    c0, c1 = z0 + 48, z1 - 56
    hub = FLANGE[cls][nps][6] / 2
    r_t, r_p = b / 2 + 6, 70.0
    tie = circle(8, od / 2 - 13, axis=(0, 0, 1), ref=(1, 0, 0), start=0)      # between the flange nuts
    body = fuse(e1, cyl(hub, 24, at=(0, 0, z0 - 2)), cyl(od / 2, c0 - z0 - 20, at=(0, 0, z0 + 20)))
    body = cut(body, rod(b, 200).moved(Location((0, 0, -ff / 2 - 1))), cyl(r_t, 34, at=(0, 0, c0 - 30)))
    mid = cut(cyl(od / 2, c1 - c0, at=(0, 0, c0)), cyl(r_p, c1 - c0 - 16, at=(0, 0, c0)), cyl(r_t, 60, at=(0, 0, c1 - 40)))
    head = fuse(e2, cyl(hub, 24, at=(0, 0, z1 - 22)), cyl(od / 2, z1 - c1 - 20, at=(0, 0, c1)))
    head = cut(head, rod(b, 60).moved(Location((0, 0, z1 - 26))), cyl(r_t + 9, z1 - c1 - 26, at=(0, 0, c1)))
    lift = 14.0                                        # drawn open: the tube stands one lift off the seat
    zs = z1 - 26.0
    tub = tube(2 * r_t - 0.4, b, zs - lift - (c0 - 24)).moved(Location((0, 0, c0 - 24)))
    pis = tube(2 * r_p - 0.5, 2 * r_t - 0.4, 16).moved(Location((0, 0, c0 + 20)))
    slider = fuse(tub, pis)
    seat = tube(2 * (r_t + 9), b, 6).moved(Location((0, 0, zs - 6)))
    zc0, zc1 = c0 + 36, c1 - 16
    n_, ri_, ro_ = 8, r_t + 2.0, r_p - 3.0              # stack of disc springs, laid alternately
    p_ = (zc1 - zc0) / n_
    disc = lambda up_: rev([(0, ri_), (0.5 * p_, ro_), (p_, ro_), (0.5 * p_, ri_)] if up_ else [(0.5 * p_, ri_), (0, ro_), (0.5 * p_, ro_), (p_, ri_)], axis="z")
    coil = group([disc(i % 2 == 0).moved(Location((0, 0, zc0 + i * p_))) for i in range(n_)])
    bolts_ = group([fuse(rod(12, c1 - c0 + 68).moved(Location((0, 0, c0 - 34))), hexp(18, 10).moved(Location((0, 0, c0 - 38)))).moved(Location(tuple(q.position))) for q in tie])
    body = holes(body, [q * Location((0, 0, c0)) for q in tie], 13, 60)
    mid = holes(mid, [q * Location((0, 0, c1)) for q in tie], 13, 400)
    head = holes(head, [q * Location((0, 0, c1 + 34)) for q in tie], 12, 36)
    # pilot block: two solenoids in series and the quick exhaust valve, on the +Y side; position switch box on -Y
    yb = od / 2
    zc = (c0 + c1) / 2
    blockp = cut(fuse(blk(0, yb + 20, zc, 84, 40, 96)), cyl(od / 2, 400, at=(0, 0, -200)))
    sol = group([fuse(blk(sx * 22, yb + 68, zc - 20, 38, 56, 44), cyl(8, 10, "y", (sx * 22, yb + 96, zc - 20))) for sx in (-1, 1)])
    qev = fuse(cyl(19, 46, "y", (0, yb + 40, zc + 28)), cyl(12, 22, "y", (0, yb + 86, zc + 28)))
    sw = cut(fuse(blk(0, -yb - 26, zc, 78, 52, 70), cyl(11, 16, "x", (39, -yb - 30, zc))), cyl(od / 2, 400, at=(0, 0, -200)))
    return [("inlet head", body, body_mat), ("cylinder", mid, body_mat), ("seat head", head, body_mat), ("sliding tube", slider, "17-4PH"), ("soft seat", seat, "GRAPHITE"),
            ("disc springs", coil, "A286"), ("tie bolts", bolts_, "A193"), ("pilot block", blockp, "316L"), ("solenoids", sol, "ASSY"), ("quick exhaust valve", qev, "BRONZE"),
            ("position switches", sw, "A356")]


@cached
def y_strainer(nps, cls, body_mat="316L"):
    """Y-strainer with the leg pointing toward -Y and downstream, a bolted cover and a blow-off plug."""
    b, ff = BORE[nps], FF[cls][nps]
    od, t, rf, bc, n, hd, hub, y = FLANGE[cls][nps]
    e1, e2 = _end_flanges(nps, cls, ff)
    w = 9
    d = V3(0, -math.sin(math.radians(45)), math.cos(math.radians(45)))
    Ln = 2.1 * b + 30
    start = V3(0, 0, -1.2 * b)
    tip = start + d * Ln
    rl = 0.62 * b
    leg = frame(tuple(start), tuple(d), (1, 0, 0))
    body = fuse(e1, e2, cyl(hub / 2 * 0.93, ff - 2 * t, at=(0, 0, -ff / 2 + t)), cyl(rl + w, Ln, at=(0, 0, 0)).moved(leg), cyl(rl + w + 22, 16, at=(0, 0, Ln - 16)).moved(leg))
    body = cut(body, rod(b, ff + 2).moved(Location((0, 0, -ff / 2 - 1))), cyl(rl, Ln, at=(0, 0, 8)).moved(leg))
    ring = [leg * q for q in circle(6, rl + w + 11, origin=(0, 0, Ln + 16), axis=(0, 0, 1), ref=(1, 0, 0), start=0)]
    cov = fuse(cyl(rl + w + 22, 16, at=(0, 0, Ln)), _hex(27, 16).moved(Location((0, 0, Ln + 16)))).moved(leg)
    cov = holes(cov, ring, 11)
    body = holes(body, [q * Location((0, 0, -16)) for q in ring], 11, 17)
    st = group([fuse(rod(10, 44).moved(Location((0, 0, -30))), hexp(16, 8.4)).moved(q) for q in ring])
    basket = tube(2 * rl - 3, 2 * rl - 6, Ln - 0.62 * b - 8).moved(Location((0, 0, 0.62 * b + 8))).moved(leg)
    return [("body", body, body_mat), ("cover", cov, body_mat), ("cover studs", st, "A193"), ("basket", basket, "316L")]


@cached
def relief_valve(n_in, c_in, n_out, body_mat="316L", h=300.0):
    """Spring loaded relief valve, angle pattern. Inlet flange face at the origin facing -Z, outlet along +X.
    Centre to face 105 inlet, 114 outlet."""
    a, c = 105.0, 114.0
    o1, t1, rf1, bc1, n1, hd1, hub1, y1 = FLANGE[c_in][n_in]
    o2, t2, rf2, bc2, n2, hd2, hub2, y2 = FLANGE[150][n_out]
    f1 = holes(fuse(rod(rf1, 1.6), rod(o1, t1).moved(Location((0, 0, 1.6)))), circle(n1, bc1 / 2, origin=(0, 0, t1 + 1.6), axis=(0, 0, 1), ref=(1, 0, 0), start=180 / n1), hd1)
    f2 = holes(fuse(rod(rf2, 1.6), rod(o2, t2).moved(Location((0, 0, 1.6)))), circle(n2, bc2 / 2, origin=(0, 0, t2 + 1.6), axis=(0, 0, 1), ref=(1, 0, 0), start=180 / n2), hd2)
    f2 = f2.moved(frame((c, 0, a), (-1, 0, 0), (0, 1, 0)))
    b1, b2 = BORE[n_in], BORE[n_out]
    r = b2 * 0.62 + 12
    body = fuse(f1, f2, cyl(b1 / 2 + 11, a, at=(0, 0, 2)), cyl(r, a * 0.95, at=(0, 0, a - b2 * 0.62)), cyl(b2 / 2 + 7, c - 4, "x", (0, 0, a)))
    zt = a - b2 * 0.62 + a * 0.95
    body = cut(body, cyl(b1 / 2 * 0.62, 90, at=(0, 0, -1)), cyl(r - 9, zt - 40, at=(0, 0, a - b2 * 0.40)), cyl(b2 / 2, c + 2, "x", (0, 0, a)))
    bon = fuse(cyl(r + 8, 14, at=(0, 0, zt)), cyl(r - 5, h * 0.36, at=(0, 0, zt)), cyl(r - 14, h * 0.50, at=(0, 0, zt)))
    cap = fuse(cyl(r - 18, 56, at=(0, 0, zt + h * 0.50)), _hex(1.4 * (r - 14), 14).moved(Location((0, 0, zt + h * 0.50))))
    lev = fuse(cyl(8, r + 6, "x", (0, 0, zt + h * 0.50 + 34)), box(r - 2, r + 6, -8, 8, zt + h * 0.2, zt + h * 0.50 + 42))
    lev = cut(lev, cyl(r - 18, 90, at=(0, 0, zt + h * 0.50)))
    return [("body", body, body_mat), ("bonnet", bon, body_mat), ("cap", cap, body_mat), ("lifting lever", lev, "304L")]


FORGED = {0.5: (79, 0.5), 0.75: (92, 0.75), 1: (111, 1)}
SOCKET = 11.0


@cached
def forged_valve(nps, mat="316L", needle=False):
    """Small forged gate valve, class 800, socket weld ends, bolted bonnet, handwheel."""
    L_, od = FORGED[nps][0], OD[nps]
    r = od / 2 + 6.5
    yb = od * 0.75 + 12
    w = od + 24
    body = fuse(cyl(r, L_, at=(0, 0, -L_ / 2)), cyl(od / 2 + 7, yb, "y"), blk(0, yb - 5, 0, w, 10, w))
    bore = BORE[nps]
    body = cut(body, rod(bore * 0.8, L_ + 2).moved(Location((0, 0, -L_ / 2 - 1))), *[rod(od, SOCKET + 1).moved(Location((0, 0, z))) for z in (-L_ / 2 - 1, L_ / 2 - SOCKET)])
    bon = fuse(blk(0, yb + 5.5, 0, w, 11, w), cyl(od / 2 + 3, 26, "y", (0, yb + 11, 0)), *[blk(s * (od / 2 + 3), yb + 40, 0, 6, 58, 12) for s in (-1, 1)],
               cyl(12, 10, "y", (0, yb + 65, 0)), blk(0, yb + 67, 0, od + 12, 6, 12))
    q = w / 2 - 6.5
    bt = group([hexp(10, 5).moved(frame((sx * q, yb + 11, sz * q), (0, 1, 0))) for sx in (-1, 1) for sz in (-1, 1)])
    stem = cyl(4.5, 58, "y", (0, yb + 37, 0))
    bon = cut(bon, cyl(4.5, 60, "y", (0, yb + 37, 0)))
    R = 32 + 0.5 * od
    yw = yb + 82
    wheel = fuse(rim_ring(R, 4.5).moved(Location((0, yw, 0), (-90, 0, 0))), cyl(10, 12, "y", (0, yw - 6, 0)),
                 *[bar((0, yw, 0), (R * math.cos(a), yw, R * math.sin(a)), 3) for a in (0.3, 0.3 + 2 * math.pi / 3, 0.3 + 4 * math.pi / 3)])
    wheel = cut(wheel, cyl(4.5, 30, "y", (0, yw - 15, 0)))
    return [("body", body, mat), ("bonnet", bon, mat), ("bonnet bolts", bt, "A193"), ("stem", stem, "17-4PH"), ("handwheel", wheel, "GJS-400")]


@cached
def pressure_gauge():
    """100 mm dial gauge. Half inch connection at the origin, stem up +Z, dial facing +X."""
    z = 82.0
    stem = fuse(_hex(22, 20), rod(12, 40))
    case = fuse(cyl(54, 40, "x", (-20, 0, z)), cyl(58, 9, "x", (14, 0, z)))
    case = cut(case, cyl(49, 30, "x", (8, 0, z)), rod(12, 40))
    dial = cut(cyl(49, 1.5, "x", (8, 0, z)))
    ptr = fuse(box(10, 11.2, -2, 2, z - 12, z + 36), cyl(5, 3, "x", (9.5, 0, z)))
    ptr = ptr.moved(Location((0, 0, z)) * Location((0, 0, 0), (35, 0, 0)) * Location((0, 0, -z)))
    glass = cyl(49, 3, "x", (17, 0, z))
    return [("connection", stem, "316L"), ("case", case, "304L"), ("dial", dial, "PANEL"), ("pointer", ptr, "PCB"), ("window", glass, "GLASS")]


@cached
def block_valve():
    """Two valve instrument manifold: tube connection in the bottom face at the origin, instrument on top at z = 59."""
    body = fuse(blk(0, 0, 28, 34, 60, 56), rod(16, 3).moved(Location((0, 0, 56))))
    t = group([fuse(cyl(7, 26, "x", (17, s * 17, z)), bar((38, s * 17 - 17, z), (38, s * 17 + 17, z), 3)) for s, z in ((-1, 16), (1, 38))])
    return [("block", body, "316L"), ("valve handles", t, "304L")]


def face_studs(sub, face, nps, cls):
    """Gasket, studs and nuts between two flanges that already exist. face is the first flange face, +Z into the second."""
    od, t, rf, bc, n, hd, hub, y = FLANGE[cls][nps]
    sub.std(f"GKT-{nps}-{cls}", f"Gasket NPS {nps} Class {cls}", lambda: tube(rf, OD[nps] + 4, GASKET), face, mat="SPIRAL")
    sd = STUD_FOR_HOLE[hd]
    grip = 2 * (t + 1.6) + GASKET
    nut_h, af = sd, sd * 1.5 + 3.2
    L_ = math.ceil((grip + 2 * nut_h + 6) / 5) * 5
    ring = [face * q for q in circle(n, bc / 2, axis=(0, 0, 1), ref=(1, 0, 0), start=180 / n)]
    mid = GASKET / 2
    sub.std(f"SB-{sd:g}x{L_}", f"Stud bolt {sd:.0f} x {L_}, ASTM A193 B7", lambda: stud(sd, L_), [q * Location((0, 0, mid - L_ / 2)) for q in ring], mat="A193")
    sub.std(f"HN-{sd:g}", f"Heavy hex nut {sd:.0f}, ASTM A194 2H", lambda: cut(_hex(af, nut_h), rod(sd, nut_h + 2).moved(Location((0, 0, -1)))),
            [q * Location((0, 0, mid + grip / 2)) for q in ring] + [q * Location((0, 0, mid - grip / 2), (180, 0, 0)) for q in ring], mat="A193")


def through_studs(sub, loc, nps, cls, a, b, note=""):
    """Studs through a stack of flanges: nut seats at z = a and z = b of loc, holes as the flange."""
    od, t, rf, bc, n, hd, hub, y = FLANGE[cls][nps]
    sd = STUD_FOR_HOLE[hd]
    nut_h, af = sd, sd * 1.5 + 3.2
    L_ = math.ceil((b - a + 2 * nut_h + 6) / 5) * 5
    ring = [loc * q for q in circle(n, bc / 2, axis=(0, 0, 1), ref=(1, 0, 0), start=180 / n)]
    sub.std(f"SB-{sd:g}x{L_}", f"Stud bolt {sd:.0f} x {L_}, ASTM A193 B7", lambda: stud(sd, L_), [q * Location((0, 0, (a + b - L_) / 2)) for q in ring], mat="A193", note=note)
    sub.std(f"HN-{sd:g}", f"Heavy hex nut {sd:.0f}, ASTM A194 2H", lambda: cut(_hex(af, nut_h), rod(sd, nut_h + 2).moved(Location((0, 0, -1)))),
            [q * Location((0, 0, b)) for q in ring] + [q * Location((0, 0, a), (180, 0, 0)) for q in ring], mat="A193")


def gasket(sub, loc, nps, cls):
    od, t, rf, bc, n, hd, hub, y = FLANGE[cls][nps]
    sub.std(f"GKT-{nps}-{cls}", f"Gasket NPS {nps} Class {cls}", lambda: tube(rf, OD[nps] + 4, GASKET), loc, mat="SPIRAL")


def weld_flange(sub, face, nps, cls, sch, mat="F316L"):
    """A weld neck flange on an equipment nozzle. face +Z points out of the equipment. Weld end is flange_len behind it."""
    sub.std(f"FLG-{nps}-{cls}-{sch}-{mat}", f"Weld neck flange NPS {nps} Class {cls}, ASME B16.5", lambda: flange(nps, cls, sch), face, mat=mat)


# ================================================================ fittings
RED_H = {(3, 2): 89.0, (2, 1.5): 76.0, (1.5, 1): 64.0, (2, 1): 76.0, (3, 1.5): 89.0, (4, 3): 102.0, (1, 0.75): 51.0, (4, 2): 102.0, (6, 4): 140.0}
TEE_C = {6: 143.0, 1: 38.0, 1.5: 57.0, 2: 64.0, 3: 86.0, 4: 105.0, 0.75: 29.0}
TEE_M = {(2, 1): 51.0, (2, 1.5): 60.0, (3, 2): 76.0, (1.5, 1): 57.0, (4, 2): 89.0, (4, 3): 98.0, (3, 1): 73.0, (1, 0.75): 38.0, (4, 1): 86.0, (6, 2): 111.0}


def wall(nps, sch):
    return WALL[sch][nps]


@memo
def reducer(a, b, sch, h):
    """Concentric reducer, large end at z = 0, small end at z = h."""
    ra, rb, ta, tb = OD[a] / 2, OD[b] / 2, WALL[sch][a], WALL[sch][b]
    return rev([(0, ra - ta), (0, ra), (0.2 * h, ra), (0.8 * h, rb), (h, rb), (h, rb - tb), (0.8 * h, rb - tb), (0.2 * h, ra - ta)], axis="z")


@memo
def tee(run, br, sch, c, m):
    """Butt weld tee, run along Z, branch along +Y."""
    r1, r2, t1, t2 = OD[run] / 2, OD[br] / 2, WALL[sch][run], WALL[sch][br]
    o = fuse(cyl(r1 + 1.0, 2 * c - 12, at=(0, 0, -c + 6)), cyl(r1, 2 * c, at=(0, 0, -c)), cyl(r2 + 1.0, m - 6, "y"), cyl(r2, m, "y"))
    return cut(o, cyl(r1 - t1, 2 * c + 2, at=(0, 0, -c - 1)), cyl(r2 - t2, m + 1, "y"))


@memo
def olet(run, br, h):
    """Socket weld branch outlet, sitting on the run pipe. Origin on the pipe axis, branch along +Y, top at y = R + h."""
    R, r = OD[run] / 2, OD[br] / 2
    o = cyl(r + 6.5, R + h, "y")
    o = fuse(o, Solid.make_cone(r + 11, r + 6.5, 13).moved(Location((0, R - 2, 0), (-90, 0, 0))))
    return cut(o, cyl(R, 200, at=(0, 0, -100)), cyl(r - 3, R + h + 1, "y"), cyl(r, 14, "y", (0, R + h - SOCKET, 0)))


@memo
def reducing_elbow(a, b, sch, A):
    """90 degree long radius reducing elbow. Size a enters at the origin along +Z, size b leaves along +X at (A, 0, A)."""
    def skin(r0, r1):
        ws = []
        for i in range(10):                             # full size at both ends, so the welds fit
            q, t = math.radians(10 * i), i / 9
            ws.append(Wire.make_circle(r0 + (r1 - r0) * t * t * (3 - 2 * t), Plane(origin=(A - A * math.cos(q), 0, A * math.sin(q)), x_dir=(0, 1, 0), z_dir=(math.sin(q), 0, math.cos(q)))))
        return Solid.make_loft(ws)
    ra, rb = OD[a] / 2, OD[b] / 2
    return cut(skin(ra, rb), skin(ra - WALL[sch][a], rb - WALL[sch][b]))


OLET_H = {0.5: 25.0, 0.75: 27.0, 1: 33.0, 2: 38.0}


@memo
def weld_cap(od):
    """The visible bead of a butt weld."""
    r = od / 2 + 0.03
    return rev([(-3.2, r), (-1.6, r + 1.3), (1.6, r + 1.3), (3.2, r)], axis="z")


# ================================================================ supports
#  largest pipe od, block across, block height, block thickness, bolt spacing, bolt, plate thickness
CLAMP = [(18.5, 55, 32, 30, 33, 10, 6.5), (30, 70, 48, 30, 45, 10, 6), (42, 85, 60, 30, 60, 10, 10), (70, 115, 90, 45, 90, 12, 10), (89.5, 152, 120, 60, 122, 16, 10), (140, 205, 170, 80, 168, 20, 15)]


def clamp_size(od):
    return next(c for c in CLAMP if od <= c[0])


def clamp_height(od):
    """Pipe axis above the steel the clamp is welded to."""
    c = clamp_size(od)
    return c[2] / 2 + c[6]


@memo
def _clamp_half(od, a, h, w, s, d):
    """Lower half of a clamp body: pipe along Z at the origin, half height below it."""
    b = box(-a / 2, a / 2, -h / 2, -0.6, -w / 2, w / 2)
    return cut(b, cyl(od / 2, w + 2, at=(0, 0, -w / 2 - 1)), *[cyl(d / 2 + 0.6, h, "y", (sx * s / 2, -h / 2 - 1, 0)) for sx in (-1, 1)])


@memo
def _clamp_plate(a, w, t, s, d):
    p = box(-a / 2 - 4, a / 2 + 4, 0, t, -w / 2, w / 2)
    return cut(p, *[cyl(d / 2, t + 2, "y", (sx * s / 2, -1, 0)) for sx in (-1, 1)])


def clamps(sub, od, locs, hot=False, explode=None):
    """Two-bolt pipe clamps. Each placement: origin on the pipe axis, pipe along local Z, steelwork toward local -Y."""
    locs = [locs] if isinstance(locs, Location) else list(locs)
    _, a, h, w, s, d, t = clamp_size(od)
    k = f"PC-{od:g}" + ("-AL" if hot else "")
    it = sub.std(f"{k}-body", f"Pipe clamp half for {od:g} mm pipe, DIN 3015-2", lambda: _clamp_half(od, a, h, w, s, d), locs + [q * Location((0, 0, 0), (0, 0, 180)) for q in locs],
                 mat="A356" if hot else "RUBBER", explode=explode, note="Steel plates, plastic body, two bolts. The lower plate is welded to the support." if not hot else "Aluminium body for the hot oil line. Bolted up half a millimetre loose so the pipe can slide as it warms.")
    if not hot:
        it.spec, it.finish, it.mass, it.dirty = "Polypropylene, DIN 3015-2 heavy series", "black", it.shape.volume * 910e-9, True
    sub.std(f"PC-{a}x{w}-plate", f"Pipe clamp plate {a} x {w}, DIN 3015-2", lambda: _clamp_plate(a, w, t, s, d),
            [q * Location((0, -h / 2 - t, 0)) for q in locs] + [q * Location((0, h / 2, 0)) for q in locs], mat="A36", explode=explode, note="The lower plate is welded to the steelwork.")
    L_ = std_length(h + 2 * t)
    seats = [q * frame((sx * s / 2, h / 2 + t, 0), (0, 1, 0)) for q in locs for sx in (-1, 1)]
    sub.std(f"HB-M{d}x{L_}-8.8", f"Hex bolt M{d} x {L_}, ISO 4014", lambda: hex_bolt(d, L_), seats, mat="8.8", explode=explode)


@memo
def anchor_stud(d, stick, embed):
    return stud(d, stick + embed).moved(Location((0, 0, -embed)))


def anchors(sub, d, locs, t_plate, embed=None):
    """Bonded anchor studs in the concrete. Placements are on top of the plate they hold down."""
    embed = embed or 10 * d
    locs = [locs] if isinstance(locs, Location) else list(locs)
    wt, m, p = ISO[d][5], ISO[d][3], ISO[d][0]
    up = wt + m + 2.5 * p
    sub.std(f"AB-M{d}x{round(embed + t_plate + up)}", f"Bonded anchor stud M{d}, {embed:g} mm deep", lambda: anchor_stud(d, up, embed + t_plate), locs, mat="A193",
            note="Set in resin in a drilled hole in the foundation after the module is levelled.")
    sub.std(f"W-M{d}", f"Washer M{d}, ISO 7089", lambda: washer(d), locs, mat="8.8")
    sub.std(f"N-M{d}", f"Hex nut M{d}, ISO 4032", lambda: hex_nut(d), [q * Location((0, 0, wt)) for q in locs], mat="8.8")


# ================================================================ routing helper
class Fit:
    """Something that sits in a pipe run. p is its centre on the pipe centreline."""
    lin = lout = 0.0

    def __init__(self, p, nps=None):
        self.p, self.nps = p, nps


class Joint(Fit):
    """Weld neck flange pair with gasket and studs."""
    k = 0.0

    def size(self, ln):
        self.lin = self.lout = flange_len(self.nps, ln.cls) + GASKET / 2

    def place(self, ln, loc):
        flanged_joint(ln.sub, loc * Location((0, 0, -GASKET / 2)), self.nps, ln.cls, ln.sch, ln.fmat)


class Inline(Fit):
    """A flanged component: valve, meter, strainer. up is the direction of its stem (local +Y)."""

    def __init__(self, p, prefix, title, parts, ff, up=(0, 0, 1), *, tag="", nps=None, mass=None, k=0.0, finish=None, reverse=False, mates=(True, True), gap=(0.0, 0.0), explode=None):
        super().__init__(p, nps)
        self.explode = explode
        self.gap = gap                                  # extra length for a gasket where the neighbour is bolted on directly
        self.prefix, self.title, self.parts, self.ff, self.up, self.tag = prefix, title, parts, ff, up, tag
        self.mass, self.k, self.finish, self.reverse, self.mates = mass, k, finish, reverse, mates

    def size(self, ln):
        f = flange_len(self.nps, ln.cls) + GASKET
        self.lin = self.ff / 2 + (f if self.mates[0] else self.gap[0])
        self.lout = self.ff / 2 + (f if self.mates[1] else self.gap[1])

    def place(self, ln, loc):
        z = loc.z_axis.direction
        q = frame(tuple(loc.position), tuple(z * (-1 if self.reverse else 1)), tuple(V3(*self.up).cross(z * (-1 if self.reverse else 1))))
        self.loc = q
        add_parts(ln.sub, self.prefix, self.title, self.parts, q, note=self.tag, mass=self.mass, finish=self.finish, explode=self.explode)
        faces = [q * Location((0, 0, -self.ff / 2), (180, 0, 0)), q * Location((0, 0, self.ff / 2))]
        if self.reverse:
            faces.reverse()
        for f, m in zip(faces, self.mates):
            if m:
                flanged_joint_onto(ln.sub, f, self.nps, ln.cls, ln.sch, ln.fmat)


class SW(Fit):
    """Small forged valve with socket weld ends."""

    def __init__(self, p, up=(0, 0, 1), *, tag="", nps=None, k=1.0):
        super().__init__(p, nps)
        self.up, self.tag, self.k = up, tag, k

    def size(self, ln):
        self.lin = self.lout = FORGED[self.nps][0] / 2 - SOCKET

    def place(self, ln, loc):
        z = loc.z_axis.direction
        q = frame(tuple(loc.position), tuple(z), tuple(V3(*self.up).cross(z)))
        forged(ln.sub, self.nps, q, ln.mat, self.tag)


def forged(sub, nps, loc, mat="316L", tag=""):
    m = "316L" if mat == "316L" else "A105"
    add_parts(sub, f"GV-{nps:g}-800-{m}", f"Forged gate valve NPS {nps:g} Class 800", forged_valve(nps, m), loc, note=tag or "Hand valve, socket welded.")


class Red(Fit):
    """Concentric reducer from the current size to another."""
    k = 0.1

    def __init__(self, p, to):
        super().__init__(p)
        self.to = to

    def size(self, ln):
        self.lin = self.lout = RED_H[(max(self.nps, self.to), min(self.nps, self.to))] / 2

    def place(self, ln, loc):
        a, b = max(self.nps, self.to), min(self.nps, self.to)
        h = 2 * self.lin
        q = loc * Location((0, 0, -self.lin)) if self.nps > self.to else loc * Location((0, 0, self.lin), (180, 0, 0))
        ln.sub.std(f"RED-{a:g}x{b:g}-{ln.sch}-{ln.mat}", f"Concentric reducer NPS {a:g} x {b:g}, ASME B16.9", lambda: reducer(a, b, ln.sch, h), q, mat=ln.mat)


class Tee(Fit):
    """Butt weld tee. d is the branch direction. After run(), .branch is the branch weld point."""
    k = 0.4

    def __init__(self, p, d, br=None):
        super().__init__(p)
        self.d, self.br = d, br

    def size(self, ln):
        self.br = self.br or self.nps
        self.lin = self.lout = TEE_C[self.nps]
        self.m = TEE_C[self.nps] if self.br == self.nps else TEE_M[(self.nps, self.br)]
        self.branch = tuple(V3(*self.p) + V3(*self.d).normalized() * self.m)

    def place(self, ln, loc):
        z = loc.z_axis.direction
        q = frame(tuple(loc.position), tuple(z), tuple(V3(*self.d).cross(z)))
        ln.sub.std(f"TEE-{self.nps:g}x{self.br:g}-{ln.sch}-{ln.mat}", f"Butt weld tee NPS {self.nps:g} x {self.br:g}, ASME B16.9",
                   lambda: tee(self.nps, self.br, ln.sch, TEE_C[self.nps], self.m), q, mat=ln.mat)


class Tap(Fit):
    """Socket weld outlet for an instrument, drain or vent. .end is the point a socketed pipe starts from."""
    k = 0.0

    def __init__(self, p, d, br=0.5):
        super().__init__(p)
        self.d, self.br = d, br

    def size(self, ln):
        u = V3(*self.d).normalized()
        self.end = tuple(V3(*self.p) + u * (OD[self.nps] / 2 + OLET_H[self.br] - SOCKET))
        self.top = tuple(V3(*self.p) + u * (OD[self.nps] / 2 + OLET_H[self.br]))

    def place(self, ln, loc):
        z = loc.z_axis.direction
        q = frame(tuple(loc.position), tuple(z), tuple(V3(*self.d).cross(z)))
        ln.sub.std(f"OL-{self.nps:g}x{self.br:g}-{ln.mat}", f"Socket weld outlet NPS {self.br:g} on NPS {self.nps:g}, MSS SP-97", lambda: olet(self.nps, self.br, OLET_H[self.br]), q, mat=ln.mat)


class Line:
    """One numbered line. run() lays the pipe between fittings along a centreline and keeps the lengths for the calculations."""
    ALL: list = []

    def __init__(self, sub, no, nps, sch, cls, mat, service, flow, design, t_design, *, mark="yellow", hot=False, weld=True, paint=None):
        self.sub, self.no, self.nps, self.sch, self.cls, self.mat = sub, no, nps, sch, cls, mat
        self.fmat = "F316L" if mat == "316L" else "A105"
        self.service, self.flow, self.design, self.t_design, self.mark, self.hot = service, flow, design, t_design, mark, hot
        self.legs, self.n, self.weld = [], 0, weld
        self.paint = paint or ("grey" if mat == "A106B" else None)
        self.label = f"Line {no}: NPS {nps:g} Sch {sch}, {service}, {flow}, design {design:g} bar g at {t_design:g} C."
        Line.ALL.append(self)

    # ------------------------------------------------ geometry of a polyline
    @staticmethod
    def _walk(pts):
        P = [V3(*p) for p in pts]
        s = [0.0]
        for a, b in zip(P, P[1:]):
            s.append(s[-1] + (b - a).length)
        return P, s

    @staticmethod
    def _where(P, s, p):
        p = V3(*p)
        best = None
        for i, (a, b) in enumerate(zip(P, P[1:])):
            d = b - a
            t = (p - a).dot(d) / d.dot(d)
            if -1e-6 <= t <= 1 + 1e-6:
                off = (a + d * t - p).length
                if best is None or off < best[0]:
                    best = (off, s[i] + t * d.length, i)
        if best is None or best[0] > 0.5:
            raise ValueError(f"fitting at {tuple(p)} is not on the centreline (off by {best and round(best[0], 2)})")
        return best[1], best[2]

    @staticmethod
    def _at(P, s, x):
        for i in range(len(P) - 1):
            if x <= s[i + 1] + 1e-6 or i == len(P) - 2:
                d = (P[i + 1] - P[i]).normalized()
                return P[i] + d * (x - s[i]), d, i

    def run(self, pts, fits=(), start="weld", end="weld", nps=None, r=None, trapped=False, explode=None, name=None):
        """See _run. With explode given, everything laid here belongs to a removable group."""
        keep = self.sub
        if explode:
            self.sub = Tag(keep, "-R", explode)
        try:
            return self._run(pts, fits, start, end, nps, r, trapped, explode, name)
        finally:
            self.sub = keep

    def _run(self, pts, fits, start, end, nps, r, trapped, explode, name):
        """pts: corner points. start and end: "weld" (butt weld end), "socket" (goes into a socket), "flange" (weld neck flange, face at the end point),
        "onto" (the same, bolted to an existing flange). Returns the fittings."""
        P, s = self._walk(pts)
        nps = nps or self.nps
        items = sorted(((self._where(P, s, f.p), f) for f in fits), key=lambda q: q[0][0])
        cur, prev, segs, bw_prev = nps, 0.0, [], start != "socket"
        if start in ("flange", "onto"):
            face = frame(tuple(P[0]), tuple(P[0] - P[1]))
            self._end_flange(face, cur, start, explode)
            prev = flange_len(cur, self.cls) + (GASKET if start == "onto" else 0.0)
        taps, prev0 = [], prev
        for (x, i), f in items:
            f.nps = f.nps or cur
            f.size(self)
            loc = frame(tuple(self._at(P, s, x)[0]), tuple((P[i + 1] - P[i]).normalized()))
            if isinstance(f, Tap):
                taps.append((x, f, loc))
            else:
                bw = not isinstance(f, SW)
                segs.append((prev, x - f.lin, cur, f"before {type(f).__name__} at {tuple(round(c) for c in f.p)}", (bw_prev, bw)))
                prev, bw_prev = x + f.lout, bw
                if isinstance(f, Red):
                    cur = f.to
            f.place(self, loc)
        x_end = s[-1]
        if end in ("flange", "onto"):
            face = frame(tuple(P[-1]), tuple(P[-1] - P[-2]))
            self._end_flange(face, cur, end, explode)
            x_end -= flange_len(cur, self.cls) + (GASKET if end == "onto" else 0.0)
        segs.append((prev, x_end, cur, "at the end", (bw_prev, end != "socket")))
        for a, b, size, where, bw in segs:
            if b - a < -0.05:
                raise ValueError(f"{self.no}: fittings overlap by {a - b:.1f} mm {where}")
            if b - a < 0.5:
                continue
            sub_pts = [self._at(P, s, a)[0]] + [P[i] for i in range(1, len(P) - 1) if a + 1e-6 < s[i] < b - 1e-6] + [self._at(P, s, b)[0]]
            nb = len(sub_pts) - 2
            rr = r or 1.5 * size * 25.4
            for j in range(1, len(sub_pts) - 1):
                u, v = (sub_pts[j - 1] - sub_pts[j]), (sub_pts[j + 1] - sub_pts[j])
                ang = math.acos(max(-1, min(1, u.normalized().dot(v.normalized()))))
                need = rr / math.tan(ang / 2)
                for leg, other in ((u, j == 1), (v, j == len(sub_pts) - 2)):
                    room = leg.length if other else leg.length / 2
                    if need > room + 0.05:
                        raise ValueError(f"{self.no}: no room for the bend at {tuple(round(c) for c in sub_pts[j])}: needs {need:.0f}, has {room:.0f} ({where})")
            solid = bent([tuple(p) for p in sub_pts], OD[size], OD[size] - 2 * WALL[self.sch][size], rr)
            for x, f, loc in taps:
                if a - 1 < x < b + 1:
                    u = V3(*f.d).normalized()
                    plain, solid = PIPE_MESH.get(id(solid)), cut(solid, Solid.make_cylinder(BORE[f.br] / 2, OD[size]).moved(frame(f.p, tuple(u))))
                    if plain:                           # the hole is hidden under the outlet, so the plain mesh will do
                        PIPE_MESH[id(solid)] = (solid, *plain[1:])
            self.n += 1
            length = b - a - sum(0.4292 * rr for _ in range(nb))
            tag = f"{self.label} This piece is {length / 1000:.2f} m long."
            self.sub.add(name or f"Pipe {self.no}, spool {self.n}", solid, mat=self.mat, note=tag, explode=explode, finish=self.paint)
            self.legs.append(dict(nps=size, length=length, bends=nb, trapped=trapped))
            if self.weld and size >= 1:
                self._welds(sub_pts, size, rr, explode, bw)
        # fittings count at their own length plus their resistance, so the total is the centreline length
        for _, f in items:
            if f.lin + f.lout > 0 or getattr(f, "k", 0):
                self.legs.append(dict(nps=f.nps, length=f.lin + f.lout, bends=0, k=getattr(f, "k", 0.0), trapped=trapped))
        for size, n_ in ((nps, prev0), (cur, s[-1] - x_end)):
            if n_ > 0:
                self.legs.append(dict(nps=size, length=n_, bends=0, k=0.0, trapped=trapped))
        return fits

    def _welds(self, pts, size, rr, explode, ends):
        """Weld beads at the butt welded ends of the piece and at both ends of every elbow."""
        q = [frame(tuple(pts[0]), tuple(pts[1] - pts[0]))] * ends[0] + [frame(tuple(pts[-1]), tuple(pts[-1] - pts[-2]))] * ends[1]
        for j in range(1, len(pts) - 1):
            u, v = (pts[j - 1] - pts[j]).normalized(), (pts[j + 1] - pts[j]).normalized()
            d = rr / math.tan(math.acos(max(-1, min(1, u.dot(v)))) / 2)
            for w in (u, v):
                q.append(frame(tuple(pts[j] + w * d), tuple(w)))
        out = []
        for loc in q:
            c = V3(*loc.position)
            if all((c - w).length > 9 for w in self._w()):
                self._w().append(c)
                out.append(loc)
        if out:
            self.sub.std(f"BW-{size:g}-{self.mat}", f"Butt weld NPS {size:g}", lambda: weld_cap(OD[size]), out, mat=self.mat, kind="make", explode=explode, note="Full penetration, ASME B31.3.")

    def _w(self):
        return self.sub.__dict__.setdefault("_weld_points", [])

    def _end_flange(self, face, nps, how, explode):
        if how == "onto":
            flanged_joint_onto(self.sub, face * Location((0, 0, 0), (180, 0, 0)), nps, self.cls, self.sch, self.fmat)
        else:
            self.sub.std(f"FLG-{nps}-{self.cls}-{self.sch}-{self.fmat}", f"Weld neck flange NPS {nps} Class {self.cls}, ASME B16.5", lambda: flange(nps, self.cls, self.sch), face, mat=self.fmat)

    # ------------------------------------------------ supports and markers
    def clamp(self, p, d, down=(0, 0, -1), nps=None, explode=None):
        """A clamp on the pipe at p. d is the pipe direction, down points to the steel. Returns the steel surface point."""
        nps = nps or self.nps
        up = V3(*down) * -1
        q = frame(p, d, tuple(up.cross(V3(*d))))
        clamps(self.sub, OD[nps], q, self.hot, explode)
        return tuple(V3(*p) - up.normalized() * clamp_height(OD[nps]))

    def markers(self, spots, nps=None, explode=None):
        """Coloured pipe markers. spots: [(point, flow direction)]. The tapered end points downstream."""
        nps = nps or self.nps
        r, w = OD[nps] / 2, 50 + 20 * min(nps, 2)
        s = rev([(-w / 2, r), (-w / 2, r + 1.2), (w / 2, r + 1.2), (w / 2, r + 5), (w / 2 + 22, r + 0.6), (w / 2 + 22, r)], axis="z")
        self.sub.add(f"Pipe marker {self.no}" + (f", NPS {nps:g}" if nps != self.nps else ""), s, [frame(p, d) for p, d in spots], mat="EPOXY", finish=self.mark, kind="buy", mass=0.03,
                     spec="Vinyl pipe marker, ASME A13.1", note=f"{self.label} The cone points in the direction of flow.", explode=explode)

    def length(self, trapped=None):
        return sum(g["length"] for g in self.legs if trapped is None or g["trapped"] == trapped)


# ================================================================ hoses
@memo
def hose_body(od, idd, length, collar_od, collar):
    """Braided hose with crimped collars at both ends, along +Z from z = 0."""
    n = max(4, int((length - 2 * collar) / 60))
    pts = [(0, idd / 2), (0, collar_od / 2), (collar, collar_od / 2), (collar, od / 2)]
    z0, z1 = collar, length - collar
    for i in range(n):                                  # shallow waves of the corrugated tube showing through the braid
        a, b = z0 + (z1 - z0) * i / n, z0 + (z1 - z0) * (i + 1) / n
        pts += [(a + (b - a) * 0.25, od / 2), (a + (b - a) * 0.5, od / 2 + 0.9), (a + (b - a) * 0.75, od / 2)]
    pts += [(z1, od / 2), (z1, collar_od / 2), (length, collar_od / 2), (length, idd / 2)]
    return rev(pts, axis="z")


def flanged_hose(ln, p0, p1, note="", explode=None, sch=None):
    """Straight hose assembly between two flange faces at p0 and p1 (faces already carry their own flange): adds the hose with
    its own weld neck flanges, gaskets and studs at both ends."""
    a, b = V3(*p0), V3(*p1)
    d = (b - a).normalized()
    f0, f1 = frame(p0, tuple(d)), frame(p1, tuple(d * -1))
    hw = Tag(ln.sub, "-R", explode) if explode else ln.sub
    for f in (f0, f1):
        flanged_joint_onto(hw, f, ln.nps, ln.cls, ln.sch, ln.fmat)
    off = GASKET + flange_len(ln.nps, ln.cls)
    L_ = (b - a).length - 2 * off
    od = OD[ln.nps]
    idd = od - 2 * WALL[ln.sch][ln.nps]
    s = hose_body(od + 8, idd, L_, od + 13, 42)
    ln.sub.add(f"Flexible hose {ln.no}", s, frame(tuple(a + d * off), tuple(d)), mat="HOSE", kind="buy", note=note or ln.label, explode=explode)
    ln.legs.append(dict(nps=ln.nps, length=(b - a).length, bends=0, k=0.3, trapped=False))
    return L_ - 84


def curved_hose(ln, p0, d0, p1, d1, r, bore, note="", explode=None):
    """Braided hose with one bend between two flanges that do not face each other. p0 and p1 are the flange faces, d0 and d1 point
    out of them into the hose; the two axes must meet. Because it is curved it takes up movement in every direction, along the
    pipe too. Returns the free length between the end collars."""
    a, b, u, v = V3(*p0), V3(*p1), V3(*d0).normalized(), V3(*d1).normalized()
    hw = Tag(ln.sub, "-R", explode) if explode else ln.sub
    for p, d in ((a, u), (b, v)):
        flanged_joint_onto(hw, frame(tuple(p), tuple(d)), ln.nps, ln.cls, ln.sch, ln.fmat)
    off = GASKET + flange_len(ln.nps, ln.cls)
    w, uv = b - a, u.dot(v)                             # corner: a + s u = b + t v
    s_ = (w.dot(u) - uv * w.dot(v)) / (1 - uv * uv)
    c = a + u * s_
    if ((c - b).cross(v)).length > 0.2:
        raise ValueError(f"hose {ln.no}: the end axes miss each other by {((c - b).cross(v)).length:.1f} mm")
    e0, e1 = a + u * off, b + v * off
    od = OD[ln.nps]
    pts = [tuple(e0), tuple(c), tuple(e1)]
    turn = math.pi - math.acos(max(-1.0, min(1.0, uv)))
    t = r * math.tan(turn / 2)
    l0, l1 = (c - e0).length - t, (e1 - c).length - t
    if min(l0, l1) < 46:
        raise ValueError(f"hose {ln.no}: straight ends {l0:.0f} and {l1:.0f} mm, the collars need 46")
    col = [([tuple(e), tuple(e + d * 42)], od + 13, bore, 1.0) for e, d in ((e0, u), (e1, v))]
    solid = fuse(_bent(pts, od + 6, bore, r), *[tube(q[1], bore, 42).moved(frame(q[0][0], tuple(d))) for q, d in zip(col, (u, v))])
    PIPE_MESH[id(solid)] = (solid, (pts, od + 6, bore, r), *col)
    ln.sub.add(f"Flexible hose {ln.no}", solid, mat="HOSE", kind="buy", note=note or ln.label, explode=explode)
    L_ = l0 + l1 + r * turn
    ln.legs.append(dict(nps=ln.nps, length=L_ + 2 * off, bends=0, k=0.3, trapped=bool(explode) and ln.no == "FG-104"))
    return L_ - 84


SLEEVE = {12: (20.5, 125.0, 60.0), 16: (25.4, 170.0, 75.0)}        # outside, length, depth of thread


def floor_sockets(fixed, moving, d, locs, grip):
    """Bolts into threaded sleeves that sit flush in the concrete, for things that have to come away: with the bolts out nothing is
    left standing on the floor. locs are on top of the bolted plate, which is `grip` thick."""
    od, L_, dep = SLEEVE[d]
    fixed.std(f"SKT-M{d}", f"Threaded anchor sleeve M{d}, flush in the concrete", lambda: cut(rod(od, L_).moved(Location((0, 0, -L_))), rod(d, dep + 1).moved(Location((0, 0, -dep)))),
              [q * Location((0, 0, -grip)) for q in locs], mat="316L", kind="buy", note="Set in resin in a drilled hole. A plastic plug closes it while the pipes are away.")
    bolts(moving, d, locs, L=5 * math.ceil((grip + 3 + 1.6 * d) / 5), nut=False)


# ================================================================ SAE J518 code 61 split flanges for the start hydraulics
#  size: head od, long bolt spacing, short bolt spacing, bolt, block length, block width, thickness
SAE = {1: (44.4, 52.4, 26.2, 10, 70, 59, 16), 1.5: (60.3, 69.9, 35.7, 12, 94, 83, 18), 2: (71.4, 77.8, 42.9, 12, 102, 97, 20), 3: (101.6, 106.4, 61.9, 16, 135, 131, 27), 4: (127.0, 130.2, 77.8, 16, 162, 152, 28)}


@memo
def _sae_half(head, a, b, d, la, lb, t, pod):
    """One half of a split flange: face at z = 0, pipe toward -z. The long side runs along X, the split along Y = 0."""
    s = box(-la / 2, la / 2, 0.4, lb / 2, -t, 0)
    s = cut(s, cyl(head / 2 + 0.3, 9.5, at=(0, 0, -8)), cyl(pod / 2 + 1.2, t + 2, at=(0, 0, -t - 1)), *[cyl(d / 2 + 0.75, t + 2, at=(sx * a / 2, b / 2, -t - 1)) for sx in (-1, 1)])
    return s


@memo
def _sae_head(head, pod, idd):
    return rev([(0, idd / 2), (0, head / 2), (-8, head / 2), (-8, pod / 2 + 1), (-20, pod / 2), (-34, pod / 2), (-34, idd / 2)], axis="z")


SAE_LEN = 34.0


def sae_end(sub, face, nps, sch, mat="A106B", tapped=True, explode=None):
    """Weld-on flange head with split flange halves and cap screws. face: +Z out of the pipe, local X the long side."""
    head, a, b, d, la, lb, t = SAE[nps]
    pod, idd = OD[nps], OD[nps] - 2 * WALL[sch][nps]
    sub.std(f"SAE-{nps:g}-head-{sch}-{mat}", f"Weld-on flange head SAE J518 size {round(nps * 16)}", lambda: _sae_head(head, pod, idd), face, mat=mat, explode=explode)
    sub.std(f"SAE-{nps:g}-half", f"Split flange half SAE J518 code 61, size {round(nps * 16)}", lambda: _sae_half(head, a, b, d, la, lb, t, pod),
            [face, face * Location((0, 0, 0), (0, 0, 180))], mat="42CrMo4", explode=explode)


def sae_joint(sub, face, nps, sch, mat="A106B", explode=None):
    """Two weld-on heads clamped together with split flanges, O-ring between. face is the first head's face, +Z into the second."""
    head, a, b, d, la, lb, t = SAE[nps]
    sae_end(sub, face, nps, sch, mat, explode=explode)
    sae_end(sub, face * Location((0, 0, 0), (180, 0, 0)), nps, sch, mat, explode=explode)
    q = [face * Location((sx * a / 2, sy * b / 2, t)) for sx in (-1, 1) for sy in (-1, 1)]
    bolts(sub, d, q, grip=2 * t, grade="10.9", explode=explode)


# ================================================================ tubing
def tubing(sub, name, pts, od=12.0, wall_=1.5, note="", r=None, mat="316L", explode=None):
    """Instrument tube with bends."""
    return sub.add(name, bent(pts, od, od - 2 * wall_, r or 3 * od), mat=mat, note=note or f"{od:g} x {wall_:g} mm tube.", explode=explode)


def cable(sub, name, pts, od=12.0, note="", r=None):
    return sub.add(name, bent(pts, od, 0, r or 4 * od), mat="CABLE", kind="buy", note=note, finish="black")


# ================================================================ base frame
Z_GROUT, Z_FRAME, Z_FLOOR = 25.0, 175.0, 180.0
CLIP, CLIP_HOLE = 56.0, 32.0              # anchor clips: reach beyond the frame, and the hole
RIM = 230.0


@memo
def _base(x0, x1, y0, y1, cross, pockets, along_x, lug, clips):
    """Welded frame: channel round the edge, cross members, fork pockets, lifting lugs and anchor clips."""
    h, zb = Z_FRAME - Z_GROUT, Z_GROUT
    zc = zb + h / 2
    ch = lambda L_: channel(h, 65, 10.5, 7.5, L_)
    parts = [ch(x1 - x0).moved(Location(Plane((x0, y0, zc), x_dir=(0, 1, 0), z_dir=(1, 0, 0)))), ch(x1 - x0).moved(Location(Plane((x1, y1, zc), x_dir=(0, -1, 0), z_dir=(-1, 0, 0)))),
             ch(y1 - y0 - 15).moved(Location(Plane((x1, y0 + 7.5, zc), x_dir=(-1, 0, 0), z_dir=(0, 1, 0)))), ch(y1 - y0 - 15).moved(Location(Plane((x0, y1 - 7.5, zc), x_dir=(1, 0, 0), z_dir=(0, -1, 0))))]
    corner = [box(x0, x0 + 65, y0, y0 + 65, zb + h - 10.5, zb + h), box(x1 - 65, x1, y0, y0 + 65, zb + h - 10.5, zb + h), box(x0, x0 + 65, y1 - 65, y1, zb + h - 10.5, zb + h),
              box(x1 - 65, x1, y1 - 65, y1, zb + h - 10.5, zb + h)]
    for x in cross:
        parts.append(ch(y1 - y0 - 15).moved(Location(Plane((x, y0 + 7.5, zc), x_dir=(1, 0, 0), z_dir=(0, 1, 0)))))
    f = fuse(*parts, *corner)
    if pockets:                                         # fork pockets 230 x 90 clear, open at front and rear
        po = [box(x - 121, x + 121, y0, y1, zc - 51, zc + 51) for x in pockets]
        f = cut(f, *po)
        f = fuse(f, *[cut(p, box(x - 115, x + 115, y0 - 1, y1 + 1, zc - 45, zc + 45)) for p, x in zip(po, pockets)])
    if lug:
        lt, lh, lo, at_ = lug
        lugs = []
        for x, y in at_:
            p = polygon([(-55, 0), (55, 0), (28, lh), (-28, lh)])
            p = Solid.extrude(p, Vector(0, 0, lt)).moved(Location(Plane((x, y + lt / 2, zb + h - 6), x_dir=(1, 0, 0), z_dir=(0, -1, 0))))
            lugs.append(cut(p, cyl(lo / 2, 200, "y", (x, y - 100, zb + h - 6 + lh - 34))))
        f = fuse(f, *lugs)
    cl = []
    for x, y, nx, ny in clips:                          # clip outside the frame: plate on the ground with two gussets
        q = Location(Plane((x, y, 0), x_dir=(nx, ny, 0), z_dir=(0, 0, 1)))
        pl = cut(box(0, CLIP, -52, 52, zb, zb + 16), cyl(11, 60, at=(CLIP_HOLE, 0, zb - 20)))
        gs = [Solid.extrude(polygon([(0, 0), (CLIP - 6, 0), (0, 90)]), Vector(0, 0, 8)).moved(Location(Plane((0, e + 4, zb + 14), x_dir=(1, 0, 0), z_dir=(0, -1, 0)))) for e in (-47, 47)]
        cl += [p.moved(q) for p in (pl, *gs)]
    return fuse(f, *cl) if cl else f


def base_frame(sub, title, x0, x1, y0, y1, *, cross, pockets=(), lugs=None, clip_y=(), clip_x=(), drains=(), bolt_down=(), rim_z=RIM, note=""):
    """Skid base with drip pan floor, grout, anchors and earth bosses. bolt_down: [(x, y, thread)] tapped pads under the floor for
    equipment feet, 25 mm of thread. rim_z: top of the drip pan rim. clip_y: anchor clips on the two ends, clip_x: on front and rear.
    Returns the anchor points."""
    lt, lh, lo = 20.0, 150.0, 34.0
    lugs = tuple(lugs or [(x, y) for x in (x0 + 75.0, x1 - 75.0) for y in (y0 + 42.0, y1 - 42.0)])
    lug = (lt, lh, lo, lugs)
    clips = [(x, y, n, 0) for x, n in ((x0, -1), (x1, 1)) for y in clip_y] + [(x, y, 0, n) for y, n in ((y0, -1), (y1, 1)) for x in clip_x]
    f = _base(x0, x1, y0, y1, tuple(cross), tuple(pockets), True, lug, tuple(clips))
    tapped = [cyl(d / 2, 60, at=(x, y, Z_FLOOR - 28)) for x, y, d in bolt_down]
    pads = [cut(box(x - 1.7 * d, x + 1.7 * d, y - 1.7 * d, y + 1.7 * d, Z_FRAME - 20, Z_FRAME), f) for x, y, d in bolt_down]
    if tapped:
        f = cut(f, *tapped)
    sub.add(f"{title} base frame", f, mat="A36", note=note or "Welded channel frame with fork pockets and four lifting lugs. The whole module lifts as one piece.")
    slots = [box(x - 57, x + 57, y - lt / 2 - 1, y + lt / 2 + 1, 100, 330) for x, y in lugs]
    pan = box(x0, x1, y0, y1, Z_FRAME, Z_FLOOR)
    rim = cut(box(x0, x1, y0, y1, Z_FRAME, rim_z), box(x0 + 6, x1 - 6, y0 + 6, y1 - 6, 0, 500))
    pan = cut(fuse(pan, rim, *pads), *slots, *[cyl(13, 60, at=(x, y, 150)) for x, y in drains], *tapped)
    sub.add(f"{title} drip pan", pan, mat="304L", note="Holds leaks and wash water. It drains through a plugged outlet.")
    if drains:
        dr = rev([(-30, 11), (-30, 17), (0, 17), (0, 13), (5, 13), (5, 11)], axis="z")
        sub.std("DPO-1", "Drip pan drain outlet, 1 inch, plugged", lambda: fuse(rev([(-40, 0), (-40, 20), (-6, 20), (-6, 12.8), (5, 12.8), (5, 0)], axis="z")), [Location((x, y, Z_FRAME)) for x, y in drains], mat="316L")
    pts = [(x + nx * CLIP_HOLE, y + ny * CLIP_HOLE) for x, y, nx, ny in clips]
    ring = cut(box(x0 - 4, x1 + 4, y0 - 4, y1 + 4, 0, Z_GROUT), box(x0 + 80, x1 - 80, y0 + 80, y1 - 80, -1, 100), *[cyl(10, 100, at=(x, y, -50)) for x, y in pts])
    pads = [cut(box(-20, CLIP + 4, -58, 58, 0, Z_GROUT).moved(Location(Plane((x, y, 0), x_dir=(nx, ny, 0), z_dir=(0, 0, 1)))), cyl(10, 100, at=(x + nx * CLIP_HOLE, y + ny * CLIP_HOLE, -50))) for x, y, nx, ny in clips]
    sub.add(f"{title} grout", fuse(ring, *pads), mat="GROUT", note="25 mm of epoxy grout under the frame, poured after levelling.")
    anchors(sub, 20, [Location((x, y, Z_GROUT + 16)) for x, y in pts], 16 + Z_GROUT, 200)
    # earth bosses at opposite corners, each with a lug and a copper tail to the ground grid
    for i, (x, y, s) in enumerate(((x0 + 260, y1, 1), (x1 - 260, y0, -1))):
        q = frame((x, y, 110), (0, s, 0), (1, 0, 0))
        sub.std("EB-1", "Earth boss, stainless, M12", lambda: cut(rod(32, 18), rod(12, 20)), q, mat="316L")
        sub.std("EB-2", "Earth cable lug, 70 mm2", lambda: cut(fuse(box(-13, 13, -40, 14, 0, 4), rod(16, 30).moved(Location((0, -40, 9), (90, 0, 0)))), rod(12.6, 20).moved(Location((0, 0, -5)))),
                q * Location((0, 0, 18)), mat="CU", kind="buy")
        bolts(sub, 12, q * Location((0, 0, 22)), L=20, nut=False, grade="A2-70")
        cable_tail(sub, q)
    return pts


def cable_tail(sub, q):
    """Green and yellow earth cable from the lug down to the concrete."""
    new = "EB-3" not in sub.items
    it = sub.std("EB-3", "Earth cable 70 mm2, to the ground grid", lambda: rod(12.5, 28).moved(Location((0, -70, 9), (90, 0, 0))), q * Location((0, 0, 18)), mat="CABLE")
    if new:
        it.finish, it.dirty = "green", True


# ================================================================ steel supports
def post(x, y, z0, z1, a=80.0, t=5.0, plate=(150.0, 12.0)):
    """Square tube post on a base plate."""
    p = [hss(a, a, t, z1 - z0 - plate[1]).moved(Location((x, y, z0 + plate[1]))), blk(x, y, z0 + plate[1] / 2, plate[0], plate[0], plate[1])]
    return p


def cap_plate(x, y, z, a=80.0, t=5.0):
    return blk(x, y, z + t / 2, a, a, t)


def arm(p0, p1, a=60.0, b=60.0, t=5.0):
    """Square tube between two points, b deep in the vertical direction."""
    loc, L_ = along(p0, p1)
    return hss(a, b, t, L_).moved(loc)


# ================================================================ electrical and instruments
@cached
def junction_box(w, h, d, glands):
    """Stainless terminal box, back face at y = 0, opening toward +Y, centred on x, bottom at z = 0."""
    shell = cut(box(-w / 2, w / 2, 0, d, 0, h), box(-w / 2 + 2, w / 2 - 2, 2, d + 1, 2, h - 2))
    door = fuse(box(-w / 2 - 4, w / 2 + 4, d, d + 3, -4, h + 4), *[cyl(10, 8, "y", (w / 2 - 22, d + 3, z)) for z in (h * 0.2, h * 0.8)])
    plate = box(-w / 2 + 20, w / 2 - 20, 14, 17, 20, h - 20)
    rail = group([box(-w / 2 + 30, w / 2 - 30, 17, 24, z - 17, z + 17) for z in (h * 0.35, h * 0.68)])
    term = group([box(-w / 2 + 34 + 12 * i, -w / 2 + 43 + 12 * i, 24, 62, z - 26, z + 26) for z in (h * 0.35, h * 0.68) for i in range(int((w - 80) / 12))])
    gl = group([fuse(hexp(24, 10).moved(Location((-w / 2 + (i + 0.5) * w / glands, d / 2, -10))), rod(16, 18).moved(Location((-w / 2 + (i + 0.5) * w / glands, d / 2, -26)))) for i in range(glands)])
    legs = group([box(sx * w / 2 - 14, sx * w / 2 + 14, -4, 0, z, z + 40) for sx in (-1, 1) for z in (0, h - 40)])
    return [("box", shell, "316L"), ("door", door, "316L"), ("mounting plate", plate, "GALV"), ("rails", rail, "GALV"), ("terminals", term, "PCB"), ("glands", gl, "BRONZE"), ("lugs", legs, "316L")]


@cached
def level_gauge(length, front=False):
    """Magnetic level gauge: float chamber with a flag scale. Connections 40 above the bottom and below the top, toward -Y.
    The scale faces +X, or +Y with front=True."""
    ch = tube(60.3, 54.8, length)
    caps = group([rod(92, 14).moved(Location((0, 0, z))) for z in (-14, length)])
    turn = Location((0, 0, 0), (0, 0, 90 if front else 0))
    fl = box(31, 45, -13, 13, 30, length - 30).moved(turn)
    scale = group([box(45, 46.5, -9, 9, 34 + 24 * i, 56 + 24 * i) for i in range(int((length - 70) / 24))]).moved(turn)
    return [("chamber", ch, "316L"), ("end flanges", caps, "316L"), ("flag column", fl, "A356"), ("flags", scale, "PANEL")]


@cached
def block_valve3():
    """Three valve manifold for a differential transmitter: tube connections in the bottom face at x = -27 and +27."""
    body = fuse(blk(0, 0, 28, 92, 60, 56), rod(16, 3).moved(Location((0, 0, 56))))
    t = group([fuse(cyl(7, 22, "y", (x, 30, 24)), bar((x - 15, 49, 24), (x + 15, 49, 24), 3)) for x in (-32, 0, 32)])
    return [("block", body, "316L"), ("valve handles", t, "304L")]


@memo
def _bracket(w, h, ports=1):
    """Instrument bracket: back plate on the rail with a shelf the manifold sits on."""
    p = fuse(box(-w / 2, w / 2, 0, 5, 0, h), box(-w / 2, w / 2, 0, 74, 0, 5))
    return cut(p, *[cyl(13.2, 20, at=(x, 42, -5)) for x in ((0,) if ports == 1 else (-27, 27))], *[cyl(3.3, 20, "y", (sx * (w / 2 - 12), -5, h - 14)) for sx in (-1, 1)])


def spots_on(yf, f, rails, items):
    """Instrument placements on rails whose front face is at yf. items: [(key, x, rail index, kind)], kind "tx" pressure
    transmitter, "dp" differential transmitter, "pg" gauge. f = 1 faces +Y, -1 faces -Y."""
    return [(k, Location((x, yf, rails[r] - 60), (0, 0, 0 if f > 0 else 180)), kind) for k, x, r, kind in items]


def rail_holes(spots):
    return [cyl(3, 14, "y", (0, 0, 0)).moved(q * Location((sx * 38, -8, 46))) for _, q, _ in spots for sx in (-1, 1)]


def instruments(sub, spots, f=1):
    """Brackets, manifolds and instruments. Returns {key: tube start point} with the tube leaving downward; a "dp" gives key+"H"
    on the -X side and key+"L" on the +X side."""
    out = {}
    for key, q, kind in spots:
        n = 2 if kind == "dp" else 1
        sub.std(f"IB-{n}", "Instrument bracket" + (", two port" if n == 2 else ""), lambda n=n: _bracket(100, 60, n), q, mat="304L", kind="make")
        bolts(sub, 6, [q * frame((sx * 38, 5, 46), (0, 1, 0)) for sx in (-1, 1)], L=12, nut=False, grade="A2-70")
        seat = q * Location((0, 42, 5))
        note = "Isolates and vents the instrument so it can be changed while running."
        if n == 2:
            add_parts(sub, "IM-2", "Instrument manifold, three valve", block_valve3(), seat, note=note)
        else:
            add_parts(sub, "IM-1", "Instrument manifold, two valve", block_valve(), seat, note=note)
        t = seat * Location((0, 0, 59), (0, 0, 90))
        if kind in ("tx", "dp"):
            add_transmitter(sub, [t], tag="Two wire transmitter with local display.")
        else:
            add_parts(sub, "PG-100", "Pressure gauge, 100 mm dial", pressure_gauge(), t, note="Stainless case, half inch connection.")
        for sfx, dx in ((("H", -27 * f), ("L", 27 * f)) if n == 2 else (("", 0),)):
            sub.std("TF-12", "Tube fitting 12 mm x 1/2 inch", tube_fitting, seat * Location((dx, 0, 0), (180, 0, 0)), mat="316L", kind="buy")
            e = (seat * Location((dx, 0, -30))).position
            out[key + sfx] = (e.X, e.Y, e.Z)
    return out


def rack(sub, title, x0, x1, y, rails, items, top=1950.0, facing=1, extra=(), hood=True):
    """Free standing instrument frame with a rain hood. Returns the tube start points, see instruments()."""
    a, f = 60.0, facing
    parts = []
    for x in (x0, x1):
        parts += post(x, y, Z_FLOOR, top, a, 4.0, (130.0, 10.0))
    for z in list(rails) + [370.0]:
        parts.append(hss(40, 40, 3, x1 - x0 - a + 2).moved(Location((x0 + a / 2 - 1, y, z - 20), (0, 90, 0))))
    spots = spots_on(y + f * 20, f, rails, items)
    sub.add(f"{title} instrument rack", cut(fuse(*parts, *extra), *rail_holes(spots)), mat="A500C", note="Gauges and transmitters stand here at reading height, away from the pipework.")
    if hood:
        prof = lambda pts, xa, xb: Solid.extrude(Face(Wire.make_polygon([(xa, y + f * p, z) for p, z in pts], close=True)), Vector(xb - xa, 0, 0))
        sheet = prof([(-150, top + 62), (195, top + 17.8), (195, top + 14.8), (-150, top + 59)], x0 - 60, x1 + 60)
        above = prof([(-400, top + 91.05), (400, top - 11.5), (400, top + 400), (-400, top + 400)], x0 - 100, x1 + 100)
        sub.add(f"{title} rack hood", sheet, mat="304L", cover=True, note="Keeps rain and sun off the instrument windows.", explode=(0, 0, 250))
        sub.add(f"{title} rack hood stub", group([cut(box(x - 20, x + 20, y - 20, y + 20, top, top + 90), above) for x in (x0, x1)]), mat="A500C")
    return instruments(sub, spots, f)


@memo
def tube_fitting():
    """Male connector: hex, body and nut. Origin at the threaded joint face, tube leaves along +Z at z = 30."""
    b = fuse(_hex(22, 10), rod(17, 16), _hex(19, 12).moved(Location((0, 0, 16))), rod(15, 30))
    return cut(b, rod(12, 16).moved(Location((0, 0, 15))), rod(8, 40).moved(Location((0, 0, -1))))


def root_valve(ln, tap, up, tag="", fitting=True, reach=45.0):
    """Nipple, isolating valve and tube fitting on an instrument tap. Returns the point where the 12 mm tube starts."""
    u = V3(*tap.d).normalized()
    a = V3(*tap.end)
    L_ = FORGED[tap.br][0]
    c = a + u * (reach + L_ / 2 - SOCKET)
    od = OD[tap.br]
    ln.sub.std(f"NIP-{tap.br:g}-{round(reach)}-{ln.mat}", f"Pipe nipple NPS {tap.br:g} x {reach:.0f}", lambda: tube(od, od - 2 * WALL["80"][tap.br], reach), frame(tuple(a), tuple(u)), mat=ln.mat, kind="buy")
    q = frame(tuple(c), tuple(u), tuple(V3(*up).cross(u)))
    forged(ln.sub, tap.br, q, ln.mat, tag or "Root valve for an instrument.")
    e = c + u * (L_ / 2 - SOCKET)
    if not fitting:
        return tuple(e)
    ln.sub.std(f"TFS-{tap.br:g}", f"Tube fitting 12 mm, socket weld NPS {tap.br:g}", lambda: _tube_socket(od), frame(tuple(e), tuple(u)), mat="316L", kind="buy")
    return tuple(e + u * 32.0)


@memo
def _tube_socket(od):
    """Socket weld end, hex and nut. The tube starts at z = 32."""
    b = fuse(rod(od, 14), _hex(24, 10).moved(Location((0, 0, 12))), _hex(19, 12).moved(Location((0, 0, 22))))
    return cut(b, rod(12, 5).moved(Location((0, 0, 30))), rod(8, 60).moved(Location((0, 0, -1))))
