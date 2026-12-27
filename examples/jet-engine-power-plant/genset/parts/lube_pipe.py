"""Pipe routing for the oil system: butt-weld fittings, valves, flexible joints, supports and a cursor that walks along a line.

A `Run` starts at a flange or a weld end and is told where to go: turn at a coordinate, fit a valve, branch, end on a nozzle.
It adds elbows, weld beads, flanges, gaskets and studs of the right length by itself, and keeps the length and fittings for the
pressure drop calculation. Dimensions: ASME B16.9 fittings, B16.10 valves, B16.5 flanges, API 609 and 594 wafer bodies.
"""
from __future__ import annotations

from collections import Counter
from functools import lru_cache

from build123d import GeomType
from OCP.BRepAdaptor import BRepAdaptor_Surface

from ..kit import *
from ..calc import lube as H

V = Vector


class OilSub(Sub):
    """Subsystem with a lighter screen mesh: 16 or more sides on a pipe, about 10 on a bolt. The saved CAD keeps its true circles.
    screen: part name -> simpler shape to show in place of the real one."""

    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        self.screen = {}

    def _publish(self, it):
        shape, name = self.screen.get(it.name, it.shape), it.name
        if it.pn[0] == "L" and it.pn[1:4].isdigit():
            outer, bore = _spool_faces(shape)
            m = [live.mesh(outer, 2.5, 0.75 if float(name.rsplit(" ", 1)[1].replace("3/4", "0.75").replace("1/2", "0.5")) < 8 else 0.55)]
            if bore:
                m.append(live.mesh(bore, 4.0, 1.05))                      # nobody looks into the pipes, but a cut must show them hollow
            v, n = (np.vstack([q[i] for q in m]) for i in (0, 1))
            t = np.vstack([m[0][2]] + [q[2] + len(m[0][0]) for q in m[1:]])
        else:
            diag = shape.bounding_box().diagonal
            tol, ang = (0.8, 1.6) if diag < 72 else (it.tol or min(max(diag / 250, 0.4), 1.5), 1.05)
            if it.pn.startswith(("BAND-", "ARROW-")):                    # thin bands on a pipe: finer than the pipe, or its corners show through
                tol, ang = 0.2, 0.34
            elif " tube" in name and it.mat == "316L":                    # instrument tubing
                tol, ang = 1.0, 1.6
            v, n, t = live.mesh(shape, tol, ang)
        live.write_part(self.key, it.pn, dict(name=name, spec=it.spec, finish=it.finish, mass=round(it.mass, 5), note=it.note, cover=it.cover, explode=it.explode), v, n, t, it.mats)
        it.dirty = False


def _spool_faces(shape):
    """Faces of a welded spool for the screen, as (outside, bore). Left out: pairs of pipe ends that lie against each other inside a weld, and the
    underside of the weld beads."""
    outer, bore, ends = [], [], {}
    for so in shape.solids():
        fs = [(f, f.geom_type) for f in so.faces()]
        kinds = sorted(str(k) for _, k in fs)
        bead = len(fs) == 3 and kinds.count(str(GeomType.CONE)) == 2
        for f, k in fs:
            if k == GeomType.PLANE and len(f.wires()) == 2:
                c = f.center()
                ends.setdefault((round(c.X), round(c.Y), round(c.Z), round(f.area / 5)), []).append(f)
            elif k in (GeomType.CYLINDER, GeomType.TORUS):
                a = BRepAdaptor_Surface(f.wrapped)
                r = a.Cylinder().Radius() if k == GeomType.CYLINDER else a.Torus().MinorRadius()
                if any(abs(r - q / 2) < 0.5 for q in OD.values()):
                    if not bead:
                        outer.append(f)
                else:
                    bore.append(f)
            else:
                outer.append(f)
    for q in ends.values():
        if len(q) != 2:
            outer += q
    return Compound(outer), Compound(bore) if bore else None


LR = {n: 38.1 * n for n in OD}                                      # long radius elbow, centre to end
LR[0.5], LR[0.75] = 38.1, 38.1
TEE = {0.75: (28.6, {0.75: 28.6}), 1: (38.1, {1: 38.1}), 1.5: (57.2, {1.5: 57.2, 1: 57.2}), 2: (63.5, {2: 63.5, 1.5: 60.3, 1: 50.8}), 3: (85.7, {3: 85.7, 2: 76.2, 1.5: 73.0}),
       4: (104.8, {4: 104.8, 3: 98.4, 2: 88.9, 1.5: 85.7}), 6: (142.9, {6: 142.9, 4: 130.2, 3: 123.8}), 8: (177.8, {8: 177.8, 6: 168.3, 4: 155.6}),
       12: (254.0, {12: 254.0, 8: 228.6, 6: 219.1})}
REDUCER = {(1.5, 1): 63.5, (2, 1.5): 76.2, (2, 1): 76.2, (3, 2): 88.9, (4, 3): 101.6, (4, 2): 101.6, (6, 4): 139.7, (8, 6): 152.4, (12, 8): 203.2, (12, 10): 203.2}
CAP = {1: 38.1, 1.5: 38.1, 2: 38.1, 3: 50.8, 4: 63.5, 6: 88.9, 8: 101.6, 12: 152.4, 16: 177.8}
WALL["10S"].setdefault(0.375, 1.65)


def unit(v):
    return v.normalized() if isinstance(v, Vector) else Vector(*v).normalized()


def wall(nps, sch):
    return WALL[sch][nps]


# ================================================================ fittings, all starting at the origin and running along +Z
@lru_cache(maxsize=None)
def _bead(nps, sch):
    """Butt weld reinforcement: a low ridge centred on z = 0."""
    r, w = OD[nps] / 2 + (0.45 if nps >= 12 else 0.0), min(5.0, 1.8 + 0.7 * wall(nps, sch))
    h = min(2.6, 0.6 + 0.28 * wall(nps, sch))
    return rev([(-w, r), (0, r + h), (w, r)], axis="z")


@lru_cache(maxsize=None)
def _elbow(nps, sch, deg, radius):
    """Elbow bending from +Z toward +X."""
    ro = OD[nps] / 2
    f = Face(Wire.make_circle(ro), [Wire.make_circle(ro - wall(nps, sch))])
    return Solid.revolve(f, deg, Axis((radius, 0, 0), (0, 1, 0)))


@lru_cache(maxsize=None)
def _tee(run, branch, sch):
    """Tee with its branch toward +X at half length."""
    c, m = TEE[run][0], TEE[run][1][branch]
    ro, rb = OD[run] / 2, OD[branch] / 2
    out = fuse(rod(2 * ro, 2 * c), rod(2 * rb, m).moved(Location((0, 0, c), (0, 90, 0))))
    t, tb = wall(run, sch), wall(branch, sch)
    return cut(out, rod(2 * (ro - t), 2 * c + 2).moved(Location((0, 0, -1))), rod(2 * (rb - tb), m + 1).moved(Location((0, 0, c), (0, 90, 0))))


@lru_cache(maxsize=None)
def _reducer(a, b, sch, ecc=0.0):
    """Reducer from size a to size b. ecc shifts the far end toward +X, so ecc = (OD_a - OD_b)/2 keeps the +X side flat."""
    big, small = max(a, b), min(a, b)
    ln = REDUCER[(big, small)]
    e, ra, rb, ta, tb = 0.12 * ln, OD[a] / 2, OD[b] / 2, wall(a, sch), wall(b, sch)
    if not ecc:
        return rev([(0, ra - ta), (0, ra), (e, ra), (ln - e, rb), (ln, rb), (ln, rb - tb), (ln - e, rb - tb), (e, ra - ta)], axis="z")
    circ = lambda r, z, x: Wire.make_circle(r, Plane((x, 0, z)))
    outer = Solid.make_loft([circ(ra, 0, 0), circ(rb, ln, ecc)], ruled=True)
    inner = Solid.make_loft([circ(ra - ta, 0, 0), circ(rb - tb, ln, ecc)], ruled=True)
    return cut(outer, inner)


@lru_cache(maxsize=None)
def _cap(nps, sch):
    """Weld cap: short skirt and a 2:1 elliptical crown."""
    r, t, e = OD[nps] / 2, wall(nps, sch), CAP[nps]
    skirt = e - r / 2
    pts = lambda ro, h: [(skirt + h * math.sin(math.radians(a)), ro * math.cos(math.radians(a))) for a in range(0, 91, 10)]
    o, i = pts(r, r / 2), pts(r - t, r / 2 - t)
    return rev([(0, r - t), (0, r)] + o[:-1] + [(o[-1][0], 0), (i[-1][0], 0)] + i[-2::-1], axis="z")


@lru_cache(maxsize=None)
def blind_flange(nps, cls=150):
    """Blind flange, face at z = 0, body toward -Z."""
    od, t, rf, bc, n, hd, *_ = FLANGE[cls][nps]
    return holes(rev([(0, 0), (0, rf / 2), (-1.6, rf / 2), (-1.6, od / 2), (-1.6 - t, od / 2), (-1.6 - t, 0)], axis="z"),
                 circle(n, bc / 2, axis=(0, 0, 1), ref=(1, 0, 0), start=180 / n), hd)


@lru_cache(maxsize=None)
def u_bolt(nps, plate=10.0):
    """U-bolt over a pipe. Pipe along Z through the origin, legs toward -Y, plate top at y = -OD/2. Returns (bolt, nut placements, size)."""
    r = OD[nps] / 2
    d = 6 if nps <= 1 else 10 if nps <= 2 else 12 if nps <= 4 else 16 if nps <= 8 else 20
    m = r + d / 2
    leg = r + plate + ISO[d][3] + 2.2 * ISO[d][0] + 2
    bow = Solid.revolve(Face(Wire.make_circle(d / 2, Plane((m, 0, 0), x_dir=(1, 0, 0), z_dir=(0, 1, 0)))), 180, Axis((0, 0, 0), (0, 0, 1)))
    legs = [Solid.make_cylinder(d / 2, leg).moved(Location((s * m, 0, 0), (90, 0, 0))) for s in (-1, 1)]
    nuts = [Location((s * m, -r - plate, 0), (90, 0, 0)) for s in (-1, 1)]
    return fuse(bow, *legs), nuts, d


@lru_cache(maxsize=None)
def _arrow(nps):
    """Flow arrow: a thin curved plate lying on the pipe's +X side, pointing along +Z."""
    r = OD[nps] / 2 + 1.4
    ln, w = max(60.0, 1.3 * r + 40), min(1.25 * r, 60.0)
    head = 0.42 * ln
    pts = [(-ln / 2, -w * 0.22), (ln / 2 - head, -w * 0.22), (ln / 2 - head, -w / 2), (ln / 2, 0), (ln / 2 - head, w / 2), (ln / 2 - head, w * 0.22), (-ln / 2, w * 0.22)]
    prism = Solid.extrude(Face(Wire.make_polygon([(0, y, z) for z, y in pts], close=True)), Vector(r + 5, 0, 0))
    return _single_solid(tube(2 * r + 2.0, 2 * r, ln + 2).moved(Location((0, 0, -ln / 2 - 1))).intersect(prism))


def _single_solid(r):
    if isinstance(r, (list, tuple)):
        r = Compound(list(r))
    s = r.solids()
    return s[0] if len(s) == 1 else r


# ================================================================ valves and in-line equipment. Flow along Z, centred on the origin, stem along +Y
def _flg(nps, cls=150, face_z=0.0, sign=1):
    """Integral flange ring whose face is at face_z and whose body goes toward -sign*Z."""
    od, t, rf, bc, n, hd, *_ = FLANGE[cls][nps]
    f = holes(fuse(rod(od, t), rod(rf, 1.6).moved(Location((0, 0, t)))), circle(n, bc / 2, origin=(0, 0, t), axis=(0, 0, 1), ref=(1, 0, 0), start=180 / n), hd, 2 * t)
    return f.moved(Location((0, 0, face_z - t - 1.6))) if sign > 0 else f.moved(Location((0, 0, face_z + t + 1.6), (180, 0, 0)))


def _up(d, h, y0=0.0, x=0.0, z=0.0):
    """Cylinder standing along +Y from y0."""
    return Solid.make_cylinder(d / 2, h).moved(Location((x, y0, z), (-90, 0, 0)))


BFV_FF = {3: 48.0, 4: 54.0, 6: 57.0, 8: 64.0}
CHK_FF = {2: 60.0, 3: 73.0, 4: 73.0, 6: 98.0}
BALL_FF = {0.75: 117.0, 1: 127.0, 1.5: 165.0, 2: 178.0, 3: 203.0, 4: 229.0}
SWING_FF = {4: 292.0, 6: 356.0}


@lru_cache(maxsize=None)
def butterfly(nps, open_deg=90):
    """Wafer butterfly valve with a lever and notch plate. Returns [(name, solid, material)]."""
    od, t, rf, bc, n, hd, *_ = FLANGE[150][nps]
    ff, d = BFV_FF[nps], OD[nps] - 14
    ro = (bc - STUD_FOR_HOLE[hd]) / 2 - 2
    top = od / 2 + 52 + 8 * nps
    ring = fuse(rod(2 * ro, ff).moved(Location((0, 0, -ff / 2))), _up(0.62 * ff + 8, top - 0.7 * ro, 0.7 * ro), _up(0.9 * ff + 34, 12, top - 12))
    body = cut(ring, rod(d + 6, ff + 2).moved(Location((0, 0, -ff / 2 - 1))), _up(20, top + 5, 0))
    seat = cut(tube(d + 6, d, ff).moved(Location((0, 0, -ff / 2))), _up(24.2, 2 * d, -d))
    disc = rod(d - 0.6, 12).moved(Location((0, 0, -6)))
    disc = fuse(disc, _up(24, d * 0.86, -d * 0.43)).moved(Location((0, 0, 0), (0, open_deg, 0)))
    stem = _up(20, top + 34 - d * 0.43, d * 0.43)
    a = 0 if open_deg else 90
    lever = fuse(_up(34, 14, top + 14), box(-9, 9, top + 18, top + 24, 10, 0.62 * od + 70)).moved(Location((0, 0, 0), (0, a, 0)))
    notch = cut(fuse(_up(0.9 * ff + 34, 6, top), box(-46, 46, top, top + 6, 0, 62)), _up(20.5, 20, top - 2))
    return [("body", body, "GJS-400"), ("seat", seat, "FKM"), ("disc and stem", _merge(disc, stem), "316L"), ("lever", cut(lever, _up(20, 40, top)), "A36"), ("notch plate", notch, "A36")]


def _merge(*s):
    return fuse(*s)


@lru_cache(maxsize=None)
def dual_check(nps):
    """Wafer dual plate check valve, spring closed. Flow toward +Z."""
    od, t, rf, bc, n, hd, *_ = FLANGE[150][nps]
    ff, d = CHK_FF[nps], OD[nps] - 12
    ro = (bc - STUD_FOR_HOLE[hd]) / 2 - 2
    body = cut(rod(2 * ro, ff).moved(Location((0, 0, -ff / 2))), rod(d, ff + 2).moved(Location((0, 0, -ff / 2 - 1))))
    seat = fuse(tube(d, d - 14, 8), box(-7, 7, -d / 2 + 3, d / 2 - 3, 0, 8)).moved(Location((0, 0, -ff / 2 + 6)))
    half = _single_solid(rod(d - 5, 7).intersect(box(2, d, -d, d, -1, 9)))
    plate = lambda s: half.moved(Location((s * 1.0, 0, -ff / 2 + 15), (0, -28 * s, 0)) * (Location() if s > 0 else Location((0, 0, 0), (0, 0, 180))))
    pin = _up(9, d + 8, -d / 2 - 4, 0, -ff / 2 + 24)
    stop = _up(9, d + 8, -d / 2 - 4, 0, ff / 2 - 12)
    return [("body", cut(body, pin, stop), "WCB"), ("seat bar", cut(seat, pin), "316L"), ("plates", Compound([cut(plate(1), pin, stop), cut(plate(-1), pin, stop)]), "316L"), ("hinge and stop pins", Compound([pin, stop]), "17-4PH")]


@lru_cache(maxsize=None)
def swing_check(nps):
    """Flanged swing check valve with a bolted cover, disc drawn part open. Flow toward +Z, cover on +Y."""
    od, t, rf, bc, n, hd, *_ = FLANGE[150][nps]
    ff, p = SWING_FF[nps], OD[nps]
    bore = p - 14
    out = fuse(_flg(nps, face_z=-ff / 2, sign=-1), _flg(nps, face_z=ff / 2), rod(p + 8, ff - 2 * t).moved(Location((0, 0, -ff / 2 + t))),
               Solid.make_sphere(p * 0.74).moved(Location((0, 0.05 * p, 0))), _up(p * 1.12, p * 0.92, 0), _up(p * 1.55, 22, p * 0.92))
    inside = fuse(rod(bore, ff + 2).moved(Location((0, 0, -ff / 2 - 1))), Solid.make_sphere(p * 0.74 - 11).moved(Location((0, 0.05 * p, 0))), _up(p * 0.94, p * 0.95 + 22, 0))
    seat = tube(bore + 10, bore - 12, 10).moved(Location((0, 0, -p * 0.34)))
    body = fuse(cut(out, inside), cut(seat, rod(1, 1)))
    ring = circle(8, p * 0.68, origin=(0, p * 0.92 + 22, 0), axis=(0, 1, 0), ref=(1, 0, 0), start=22.5)
    body = holes(body, ring, 16, 26)
    cover = holes(_up(p * 1.55, 20, p * 0.92 + 25), [q * Location((0, 0, 23)) for q in ring], 17.5)
    a = 35.0
    hinge = V(0, bore / 2 + 12, -p * 0.34 + 22)
    disc = fuse(rod(bore - 4, 12).moved(Location((0, 0, 0))), rod(30, 26), box(-14, 14, 0, bore / 2 + 12, 14, 24)).moved(Location((0, -bore / 2 - 12, -20)))
    disc = disc.moved(Location(tuple(hinge), (-a, 0, 0)))
    pin = Solid.make_cylinder(8, p * 0.62).moved(Location((-p * 0.31, hinge.Y, hinge.Z), (0, 90, 0)))
    gk = _up(p * 1.55, 3, p * 0.92 + 22)
    gk = holes(cut(gk, _up(p * 0.94, 9, p * 0.92 + 20)), [q * Location((0, 0, 3)) for q in ring], 17.5)
    return dict(parts=[("body", body, "WCB"), ("cover", cover, "WCB"), ("disc and arm", cut(disc, pin), "316L"), ("hinge pin", pin, "17-4PH"), ("cover gasket", gk, "SPIRAL")],
                ff=ff, cover=[q * Location((0, 0, 23)) for q in ring], t=t + 1.6)


@lru_cache(maxsize=None)
def ball_valve(nps, cls=150):
    """Two-piece flanged ball valve, lever along the pipe when open."""
    od, t, rf, bc, n, hd, *_ = FLANGE[cls][nps]
    ff, p = BALL_FF[nps], OD[nps]
    b = p - 2 * WALL["40"][nps]
    r = b * 0.80 + 9
    out = fuse(_flg(nps, cls, -ff / 2, -1), _flg(nps, cls, ff / 2), rod(b * 1.25 + 14, ff - 2 * t).moved(Location((0, 0, -ff / 2 + t))),
               rod(2 * r + 4, r * 1.5).moved(Location((0, 0, -r * 0.75))), rod(2 * r + 22, 14).moved(Location((0, 0, r * 0.45))), _up(b * 0.6 + 16, r + 22, 0))
    ball = cut(Solid.make_sphere(b * 0.78), rod(b, 4 * b).moved(Location((0, 0, -2 * b))))
    body = cut(out, rod(b, ff + 2).moved(Location((0, 0, -ff / 2 - 1))), Solid.make_sphere(b * 0.78 + 0.05), _up(b * 0.18 + 6, r + 40, 0))
    y = r + 22
    stem = _single_solid(_up(b * 0.18 + 6, y + 18, 0).cut(Solid.make_sphere(b * 0.78)))
    lever = cut(fuse(_up(b * 0.3 + 18, 8, y + 8), box(-8 - b * 0.03, 8 + b * 0.03, y + 8, y + 14, 0, 1.6 * p + 95)), _up(b * 0.18 + 6, 40, y))
    return [("body", body, "WCB"), ("ball", ball, "316L"), ("stem", stem, "316L"), ("lever", lever, "A36")]


@lru_cache(maxsize=None)
def hose(nps, ln, t=16.0):
    """Metal bellows hose with a braid, flanged at both ends, centred on the origin. Class 150 drilling."""
    od, _, rf, bc, n, hd, *_ = FLANGE[150][nps]
    p = OD[nps]
    ring = holes(cut(rod(od, t), rod(p + 1, t + 2).moved(Location((0, 0, -1)))), circle(n, bc / 2, origin=(0, 0, t), axis=(0, 0, 1), ref=(1, 0, 0), start=180 / n), hd, 2 * t)
    flg = Compound([ring.moved(Location((0, 0, -ln / 2 + 1.6))), ring.moved(Location((0, 0, ln / 2 - 1.6 - t)))])
    r1, lap = p / 2 + 0.5, 1.6
    sleeve = 30.0 + 1.5 * nps
    half = ln / 2
    a = half - t - lap
    prof = [(-half, rf / 2), (-half + lap, rf / 2), (-half + lap, r1), (-a, r1), (-a, p / 2 + 7), (-a + sleeve, p / 2 + 7)]
    m = max(6, int((2 * (a - sleeve)) / 14) * 2)
    for i in range(1, m):
        prof.append((-a + sleeve + 2 * (a - sleeve) * i / m, p / 2 + (8.5 if i % 2 else 6.5)))
    prof += [(-x, y) for x, y in prof[5::-1]]
    b = p / 2 - 4
    s = rev([(-half, b)] + prof + [(half, b)], axis="z")
    return [("flanges", flg, "A105"), ("braided bellows", s, "HOSE")], t + lap


@lru_cache(maxsize=None)
def bellows(nps, ln, waves=6, t=20.0, tie=False):
    """Stainless expansion joint for low pressure, floating flanges on lap ends."""
    od, _, rf, bc, n, hd, *_ = FLANGE[150][nps]
    p = OD[nps]
    ring = holes(cut(rod(od, t), rod(p + 2, t + 2).moved(Location((0, 0, -1)))), circle(n, bc / 2, origin=(0, 0, t), axis=(0, 0, 1), ref=(1, 0, 0), start=180 / n), hd, 2 * t)
    lap = 2.0
    flg = Compound([ring.moved(Location((0, 0, -ln / 2 + lap))), ring.moved(Location((0, 0, ln / 2 - lap - t)))])
    half, r = ln / 2, p / 2
    z0 = half - lap - t - 5
    nut = 0.577 * (1.5 * (hd - 3.2) + 3.2)                                # corner radius of the flange nuts, which stand over the ends of the convolutions
    hgt = min(0.10 * p + 9, (rf - p) / 2 + 3, bc / 2 - nut - 2 - r)
    prof = [(-half, rf / 2), (-half + lap, rf / 2), (-half + lap, r)]
    step = 2 * z0 / waves
    for i in range(waves):
        z = -z0 + i * step
        prof += [(z + 0.10 * step, r), (z + 0.32 * step, r + hgt), (z + 0.68 * step, r + hgt), (z + 0.90 * step, r)]
    prof += [(half - lap, r), (half - lap, rf / 2), (half, rf / 2)]
    inner = [(z, y - 1.5) for z, y in prof[3:-3]]
    s = rev(prof + [(half, r - 1.5)] + inner[::-1] + [(-half, r - 1.5)], axis="z")
    return [("flanges", flg, "304L"), ("convolutions", s, "321H")], t + lap


@lru_cache(maxsize=None)
def sight_glass(nps=3, ff=203.0):
    """Flanged sight flow indicator: cast body with a round window front and back, windows facing +Y and -Y."""
    od, t, rf, bc, n, hd, *_ = FLANGE[150][nps]
    p = OD[nps]
    w = p * 1.02
    h = p * 0.62 + 14
    out = fuse(_flg(nps, face_z=-ff / 2, sign=-1), _flg(nps, face_z=ff / 2), rod(p + 8, ff - 2 * t).moved(Location((0, 0, -ff / 2 + t))), _up(w + 26, 2 * h, -h), _up(w + 58, 16, h - 16),
               _up(w + 58, 16, -h))
    body = cut(out, rod(p - 10, ff + 2).moved(Location((0, 0, -ff / 2 - 1))), _up(w - 16, 2 * h + 2, -h - 1), _up(w + 6, 9, h - 9), _up(w + 6, 9, -h))
    ringp = circle(6, w / 2 + 19, origin=(0, h, 0), axis=(0, 1, 0), ref=(1, 0, 0), start=30)
    ringn = circle(6, w / 2 + 19, origin=(0, -h, 0), axis=(0, -1, 0), ref=(1, 0, 0), start=30)
    body = holes(body, ringp + ringn, 10, 15)
    zn = ff / 2 - t - 1.6                                                 # back of the pipe flanges: spot faced so that their nuts clear the window rims
    body = cut(body, *[rod(33, 26).moved(q * Location((0, 0, z))) for q in circle(n, bc / 2, axis=(0, 0, 1), ref=(1, 0, 0), start=180 / n) for z in (zn - 26, -zn)])
    glass = Compound([_up(w + 5, 12, h - 9), _up(w + 5, 12, -h - 3)])
    rim = lambda ring, y0, bolts_: holes(cut(_up(w + 58, 13, y0), _up(w - 14, 30, y0 - 5), _up(w + 6, 3.2, y0 - 0.1 if y0 > 0 else y0 + 9.9)), bolts_, 11, 40)
    r1 = rim(1, h, [q * Location((0, 0, 13)) for q in ringp])
    r2 = rim(-1, -h - 13, [q * Location((0, 0, 13)) for q in ringn])
    return dict(parts=[("body", body, "WCB"), ("glass", glass, "GLASS"), ("window rings", Compound([r1, r2]), "304L")], ff=ff, t=t + 1.6,
                screws=[q * Location((0, 0, 13)) for q in ringp + ringn])


@lru_cache(maxsize=None)
def orifice_plate(nps, hole):
    """Paddle orifice plate, 3 mm, between two flanges, handle toward +Y."""
    od, t, rf, bc, n, hd, *_ = FLANGE[150][nps]
    d = bc - STUD_FOR_HOLE[hd] - 3
    return cut(fuse(rod(d, 3), box(-14, 14, 0, od / 2 + 62, 0, 3)), rod(hole, 5).moved(Location((0, 0, -1))), rod(8, 5).moved(Location((0, od / 2 + 50, -1))))


# ================================================================ a numbered line and the cursor that draws it
class Line:
    """One line of the line list. Its runs collect spools; emit() registers them as parts."""

    all: dict = {}

    def __init__(self, sub: Sub, no, finish=None):
        self.sub, self.no = sub, no
        self.nps, (self.sch, self.mat, self.fmat), self.service, *_ = H.LINES[no]
        self.lpm = H.line_flow(no)
        self.finish = finish or (None if self.sch == "10S" else "green")
        self.n, self.size, self.runs, self.slope = 0, {}, [], None
        Line.all[no] = self

    @property
    def note(self):
        q = f", {self.lpm:.0f} L/min" if self.lpm else ""
        size = {0.5: "1/2", 0.75: "3/4", 1.5: "1-1/2"}.get(self.nps, str(self.nps))
        return f"Line {self.no}, NPS {size} schedule {self.sch}: {self.service}{q}."

    def emit(self, solids, nps, extra=""):
        if not solids:
            return
        self.n += 1
        size = {0.5: "1/2", 0.75: "3/4", 1.5: "1-1/2"}.get(nps, str(nps))
        self.sub.add(f"Line {self.no} spool {self.n}, NPS {size}", solids[0] if len(solids) == 1 else Compound(list(solids)), mat=self.mat, note=self.note + extra,
                     pn=f"L{self.no}-{self.n:02d}", finish=self.finish, tol=0.35 if nps >= 3 else 0.2)

    def run(self, p, d, **kw):
        return Run(self, p, d, **kw)

    def add(self, nps, ln=0.0, fitting=None):
        """Bookkeeping for the pressure drop: length and fittings by pipe size."""
        q = self.size.setdefault(nps, [0.0, Counter()])
        q[0] += ln
        if fitting:
            q[1][fitting] += 1

    def record(self):
        gaps = [q for r in self.runs for q in r.gaps()]
        return dict(sizes=[dict(nps=n, length=round(ln / 1000, 3), fittings=dict(f)) for n, (ln, f) in self.size.items()], length=round(sum(v[0] for v in self.size.values()) / 1000, 3),
                    spans=[[round(g / 1000, 2), n] for g, n in gaps], slope=self.slope, spools=self.n, nps=self.nps, service=self.service, lpm=round(self.lpm, 1))


class Run:
    """Cursor along a pipe. `p` is where it is, `d` where it is heading. Either on a bare weld end, or on a flange face (self.face)."""

    def __init__(self, line: Line, p, d, *, t_other=None, nps=None, up=(0, 0, 1), held=True, bead=True):
        self.l, self.p, self.d = line, V(*p) if not isinstance(p, Vector) else p, unit(d)
        self.nps, self.up = nps or line.nps, up
        self.face = None if t_other is None else dict(t=t_other, at=self.p, stack=0.0)
        self.spool, self.s, self.trace, self.holds = [], 0.0, [(0.0, self.p)], [0.0] if held else []
        self.beads = set() if bead else {self._key()}
        self.sizes, self.plain, self.bosses, self._pipe = [(0.0, self.nps)], [], [], None
        line.runs.append(self)

    # ------------------------------------------------ basics
    def x_ref(self):
        u = unit(self.up)
        return tuple(u) if abs(u.dot(self.d)) < 0.95 else ((1, 0, 0) if abs(self.d.X) < 0.9 else (0, 1, 0))

    def at(self, d=None):
        return frame(tuple(self.p), tuple(d or self.d), self.x_ref())

    def _adv(self, ln, fitting=None):
        self.p = self.p + self.d * ln
        self.s += ln
        self.trace.append((self.s, self.p))
        self.l.add(self.nps, ln, fitting)

    def _key(self):
        return tuple(round(v, 1) for v in self.p)

    def nps_at(self, dist):
        """Pipe size at a distance along the run."""
        return [n for s, n in self.sizes if s <= dist + 0.01][-1]

    def _weld(self):
        key = self._key()
        if key not in self.beads:
            self.beads.add(key)
            self.spool.append(_bead(self.nps, self.l.sch).moved(self.at()))

    def _finish(self, extra=""):
        self.l.emit(self.spool, self.nps, extra)
        self.spool, self._pipe = [], None

    # ------------------------------------------------ flange faces
    def _open(self):
        """Put a weld neck flange on the pipe end so something can be bolted to it."""
        if self.face is None:
            ln = flange_len(self.nps)
            self._weld()
            self._adv(ln)
            key = f"FLG-{self.nps}-150-{self.l.sch}-{self.l.fmat}"
            self._std_flange(key, self.at())
            self._finish()
            self.face = dict(t=FLANGE[150][self.nps][1] + 1.6, at=self.p, stack=0.0)

    def _std_flange(self, key, loc):
        it = self.l.sub.std(key, f"Weld neck flange NPS {self.nps} Class 150, ASME B16.5", lambda n=self.nps, s=self.l.sch: flange(n, 150, s), loc, mat=self.l.fmat)
        it.finish = self.l.finish or it.finish

    def _gasket(self):
        rf = FLANGE[150][self.nps][2]
        self.l.sub.std(f"GKT-{self.nps}-150", f"Gasket NPS {self.nps} Class 150", lambda n=self.nps: tube(rf, OD[n] + 4, GASKET), self.at(), mat="SPIRAL")
        self._adv(GASKET)

    def _studs(self, t_next):
        """Bolt everything between the last flange and the face at self.p, whose flange is t_next thick."""
        od, t, rf, bc, n, hd, *_ = FLANGE[150][self.nps]
        sd = STUD_FOR_HOLE[hd]
        gap = (self.p - self.face["at"]).length
        grip = self.face["t"] + gap + t_next
        ln = math.ceil((grip + 2 * sd + 6) / 5) * 5
        ring = [frame(tuple(self.face["at"]), tuple(self.d), self.x_ref()) * q for q in circle(n, bc / 2, axis=(0, 0, 1), ref=(1, 0, 0), start=180 / n)]
        lo, hi, af = -self.face["t"], gap + t_next, sd * 1.5 + 3.2
        sub = self.l.sub
        sub.std(f"SB-{sd:g}x{ln}", f"Stud bolt {sd:.0f} x {ln}, ASTM A193 B7", lambda: stud(sd, ln), [q * Location((0, 0, (lo + hi - ln) / 2)) for q in ring], mat="A193")
        sub.std(f"HN-{sd:g}", f"Heavy hex nut {sd:.0f}, ASTM A194 2H", lambda: heavy_nut(sd), [q * Location((0, 0, hi + 0.02)) for q in ring] + [q * Location((0, 0, lo - 0.02), (180, 0, 0)) for q in ring], mat="A193")

    def _close(self):
        """Mate a weld neck flange to the face the cursor is on, back to a weld end."""
        if self.face is not None:
            self._gasket()
            t = FLANGE[150][self.nps][1] + 1.6
            self._studs(t)
            key = f"FLG-{self.nps}-150-{self.l.sch}-{self.l.fmat}"
            self._std_flange(key, self.at(-self.d))
            self._adv(flange_len(self.nps))
            self.face = None

    def flanges(self):
        """A flanged joint, so the line can be taken apart here."""
        self._open()
        self._close()
        return self

    # ------------------------------------------------ in-line equipment
    def element(self, ff, t, place, fitting=None):
        """A flanged item of length ff with flanges t thick. place(centre location) registers its parts."""
        self._open()
        self._gasket()
        self._studs(t)
        c = self.at() * Location((0, 0, ff / 2))
        place(c)
        self._adv(ff, fitting)
        self.face = dict(t=t, at=self.p, stack=0.0)
        return self

    def wafer(self, ff, place, fitting=None):
        """An item clamped between the flanges."""
        self._open()
        self._gasket()
        place(self.at() * Location((0, 0, ff / 2)))
        self._adv(ff, fitting)
        return self

    def _orient(self, loc, stem):
        """Turn an item about the flow so its +Y points at `stem`."""
        z = unit(self.d)
        y = unit(stem) - z * unit(stem).dot(z)
        return Location(Plane(origin=loc.position, x_dir=y.normalized().cross(z), z_dir=z))

    def _put(self, key, title, parts, loc, note="", kind="buy"):
        for nm, s, mat in parts:
            self.l.sub.std(f"{key}-{nm.replace(' ', '_')}", f"{title}: {nm}", lambda s=s: s, loc, mat=mat, kind=kind, note=note)

    def butterfly(self, stem=(0, 0, 1), note="Lever along the pipe means open."):
        n = self.nps
        return self.wafer(BFV_FF[n], lambda c: self._put(f"BFV-{n}", f"Butterfly valve NPS {n}", butterfly(n), self._orient(c, stem), note), "butterfly")

    def check(self, stem=(0, 0, 1), note="Two spring-loaded half plates. Stops oil running back through a pump that is not turning."):
        n = self.nps
        return self.wafer(CHK_FF[n], lambda c: self._put(f"CHK-{n}", f"Check valve NPS {n}, dual plate", dual_check(n), self._orient(c, stem), note), "check")

    def swing(self, cover=(0, 0, 1), note=""):
        n, v = self.nps, swing_check(self.nps)

        def place(c):
            q = self._orient(c, cover)
            self._put(f"SWC-{n}", f"Swing check valve NPS {n}", v["parts"], q, note)
            bolts(self.l.sub, 16, [q * b for b in v["cover"]], nut=False, L=45, grade="8.8")
        return self.element(v["ff"], v["t"], place, "check")

    def ball(self, stem=(0, 0, 1), note=""):
        n = self.nps
        return self.element(BALL_FF[n], FLANGE[150][n][1] + 1.6, lambda c: self._put(f"BV-{n}", f"Ball valve NPS {n}", ball_valve(n), self._orient(c, stem), note), "ball")

    def hose(self, ln, note="Takes up movement and vibration so the pipe puts no load on the machine flange."):
        n = self.nps
        parts, t = hose(n, ln)
        return self.element(ln, t, lambda c: self._put(f"HOSE-{n}x{ln:.0f}", f"Flexible metal hose NPS {n} x {ln:.0f}", parts, c, note), "hose")

    def bellows(self, ln, waves=6, note="Lets the machine move on its feet without pulling on the drain pipe."):
        n = self.nps
        parts, t = bellows(n, ln, waves)
        return self.element(ln, t, lambda c: self._put(f"BLW-{n}x{ln:.0f}", f"Expansion joint NPS {n} x {ln:.0f}", parts, c, note), "hose")

    def sight(self, window=(1, 0, 0), note="Shows at a glance that oil is coming back from the bearing."):
        n, v = self.nps, sight_glass(self.nps)

        def place(c):
            q = self._orient(c, window)
            self._put(f"SG-{n}", f"Sight flow glass NPS {n}", v["parts"], q, note)
            bolts(self.l.sub, 10, [q * b for b in v["screws"]], nut=False, L=25, grade="A2-70", washers=False)
        return self.element(v["ff"], v["t"], place, "strainer")

    def orifice(self, hole, handle=(0, 0, 1), note=""):
        n = self.nps
        self.l.sub  # the plate is clamped like any wafer
        return self.wafer(3.0, lambda c: self.l.sub.std(f"RO-{n}-{hole:.0f}", f"Orifice plate NPS {n}, {hole:.1f} mm hole", lambda: orifice_plate(n, hole),
                                                        self._orient(c, handle) * Location((0, 0, -1.5)), mat="316L", note=note))

    # ------------------------------------------------ pipe and welded fittings
    def go(self, ln, stubs=()):
        """Straight pipe. stubs: (distance, direction, NPS, line[, offset]) for branches welded straight into the side; returns their runs.
        offset moves a branch sideways off the header's axis."""
        self._close()
        if ln < -0.05:
            raise ValueError(f"line {self.l.no}: needs {ln:.1f} mm of pipe at {tuple(round(v) for v in self.p)} heading {tuple(round(v, 2) for v in self.d)}")
        out = []
        if ln > 0.3:
            old = self._pipe
            joined = old is not None and (old["p"] + self.d * old["ln"] - self.p).length < 1e-6 and old["d"].dot(self.d) > 1 - 1e-9
            if not joined:                                               # a new length of pipe; otherwise the last one just gets longer
                self._weld()
                old = self._pipe = dict(p=self.p, s=self.s, d=self.d, ln=0.0, cuts=[], at=len(self.spool))
                self.spool.append(None)
                self.plain.append((self.s, self.s, self.nps))
            od, w = OD[self.nps], wall(self.nps, self.l.sch)
            for dist, to, nb, ln_b, *off in stubs:
                c, to = self.p + self.d * dist + (V(*off[0]) if off else V(0, 0, 0)), unit(to)
                old["cuts"].append(rod(OD[nb] - 2 * wall(nb, ln_b.sch), od).moved(frame(tuple(c), tuple(to))))
                out.append((c, to, nb, ln_b, self.p + self.d * dist))
            old["ln"] += ln
            body = tube(od, od - 2 * w, old["ln"]).moved(frame(tuple(old["p"]), tuple(self.d), self.x_ref()))
            self.spool[old["at"]] = cut(body, *old["cuts"])
            self._adv(ln)
            self.plain[-1] = (old["s"], self.s, self.nps)
        runs = []
        for c, to, nb, ln_b, mid in out:                             # saddle-cut branch pipe, starting on the header's axis
            r = Run(ln_b, c, to, nps=nb, up=self.up)
            r.saddle = OD[self.nps], self.d, mid
            runs.append(r)
        return runs if stubs else self

    def stub_out(self, ln):
        """First piece of a branch made with go(stubs=...): ln is measured from the header's axis."""
        od_h, axis, mid = self.saddle
        w = wall(self.nps, self.l.sch)
        s = tube(OD[self.nps], OD[self.nps] - 2 * w, ln).moved(self.at())
        head = rod(od_h, 6 * od_h).moved(frame(tuple(mid - axis * (3 * od_h)), tuple(axis)))
        s = cut(s, head)
        s = max(s.solids(), key=lambda q: q.volume)
        self.spool.append(s)
        self._adv(ln)
        return self

    def gap_to(self, x=None, y=None, z=None):
        """Distance along the heading to a coordinate."""
        for want, have, comp in ((x, self.p.X, self.d.X), (y, self.p.Y, self.d.Y), (z, self.p.Z, self.d.Z)):
            if want is not None:
                if abs(comp) < 1e-6:
                    raise ValueError(f"line {self.l.no}: not heading that way")
                return (want - have) / comp
        raise ValueError("give a coordinate")

    def to(self, **at):
        return self.go(self._pre_gap(0.0, **at))

    def _pre_gap(self, back, **at):
        """Straight pipe needed so that, after any flange still to be mated, the cursor stops `back` short of a coordinate."""
        extra = GASKET + flange_len(self.nps) if self.face is not None else 0.0
        return self.gap_to(**at) - extra - back

    def turn(self, to, radius=None, **at):
        """Run straight and turn with an elbow whose corner lies at the given coordinate (or right here if none is given)."""
        to = unit(to)
        ang = math.acos(max(-1.0, min(1.0, self.d.dot(to))))
        r = radius or LR[self.nps]
        tan = r * math.tan(ang / 2)
        if at:
            self.go(self._pre_gap(tan, **at))
        else:
            self._close()
        self._weld()
        x = to - self.d * to.dot(self.d)
        self.spool.append(_elbow(self.nps, self.l.sch, round(math.degrees(ang), 4), r).moved(frame(tuple(self.p), tuple(self.d), tuple(x.normalized()))))
        corner = self.p + self.d * tan
        self.trace.append((self.s + r * ang / 2, corner))
        self.p, self.d = corner + to * tan, to
        self.s += r * ang
        self.l.add(self.nps, r * ang, "elbow" if ang > 1.2 else "elbow45")
        self.trace.append((self.s, self.p))
        self._weld()
        return self

    def tee(self, to, nps=None, line=None, up=None, **at):
        """Welded tee centred at a coordinate (or starting right here). Returns the branch run."""
        nb = nps or self.nps
        c, m = TEE[self.nps][0], TEE[self.nps][1][nb]
        to = unit(to)
        to = (to - self.d * to.dot(self.d)).normalized()
        if at:
            self.go(self._pre_gap(c, **at))
        else:
            self._close()
        self._weld()
        self.spool.append(_tee(self.nps, nb, self.l.sch).moved(frame(tuple(self.p), tuple(self.d), tuple(to))))
        self._adv(c)
        mid = self.p
        self._adv(c, "tee_run")
        self._weld()
        ln = line or self.l
        b = Run(ln, mid + to * m, to, nps=nb, up=up or self.up)
        ln.add(nb, 0.0, "tee_branch")
        return b

    def split(self, to, line=None, **at):
        """Arrive at an equal tee through its branch: carry on toward `to`, and return the run leaving the opposite way."""
        c, m = TEE[self.nps][0], TEE[self.nps][1][self.nps]
        to = unit(to)
        if at:
            self.go(self._pre_gap(m, **at))
        else:
            self._close()
        self._weld()
        mid = self.p + self.d * m
        self.spool.append(_tee(self.nps, self.nps, self.l.sch).moved(frame(tuple(mid - to * c), tuple(to), tuple(self.d * -1.0))))
        other = Run(line or self.l, mid - to * c, to * -1.0, nps=self.nps, up=self.up)
        self.trace.append((self.s + m, mid))
        self.p, self.d = mid + to * c, to
        self.s += m + c
        self.l.add(self.nps, m + c, "tee_branch")
        self.trace.append((self.s, self.p))
        self._weld()
        return other

    def reduce(self, nps, flat=None):
        """Change size. flat: the direction whose side stays straight (eccentric)."""
        self._close()
        self._weld()
        ecc = abs(OD[self.nps] - OD[nps]) / 2 if flat is not None else 0.0
        big = max(self.nps, nps), min(self.nps, nps)
        ln = REDUCER[big]
        x = unit(flat) if flat is not None else unit(self.x_ref())
        if ecc and nps > self.nps:
            x = x * -1.0
        loc = frame(tuple(self.p), tuple(self.d), tuple(x))
        self.spool.append(_reducer(self.nps, nps, self.l.sch, round(ecc, 4)).moved(loc))
        q = loc * Location((ecc, 0, ln))
        self.p = V(*q.position)
        self.s += ln
        self.l.add(self.nps, ln, "reducer")
        self.nps = nps
        self.sizes.append((self.s, nps))
        self.trace.append((self.s, self.p))
        self._weld()
        return self

    def cap(self):
        """Close the end with a weld cap."""
        self._close()
        self._weld()
        self.spool.append(_cap(self.nps, self.l.sch).moved(self.at()))
        self._adv(CAP[self.nps])
        self._finish()
        return self

    def start_cap(self):
        """Weld cap on the end the run starts from."""
        self._weld()
        self.spool.append(_cap(self.nps, self.l.sch).moved(self.at(-self.d)))
        return self

    def saddle_on(self, axis_p, axis_d, od):
        """Run on until the pipe meets a vessel of diameter od and end it with a saddle cut, welded to the shell."""
        self._close()
        a, u = V(*axis_p), unit(axis_d)
        w = a - self.p
        perp = lambda v: v - u * v.dot(u)
        ln = perp(w).dot(perp(self.d)) / perp(self.d).dot(perp(self.d))
        o = OD[self.nps]
        self._weld()
        s = tube(o, o - 2 * wall(self.nps, self.l.sch), ln).moved(self.at())
        hit = self.p + self.d * ln
        foot = a + u * (hit - a).dot(u)
        s = cut(s, rod(od + 0.1, 8 * o).moved(frame(tuple(foot - u * (4 * o)), tuple(u))))
        self.spool.append(max(s.solids(), key=lambda q: q.volume))
        self._adv(ln - od / 2)
        self._finish()
        self.holds.append(self.s)
        return hit

    def blind(self, note="Opens the end of the line for cleaning."):
        """Close the end with a bolted blind flange."""
        self._open()
        self._gasket()
        self._studs(FLANGE[150][self.nps][1] + 1.6)
        n = self.nps
        self.l.sub.std(f"BLD-{n}-{self.l.fmat}", f"Blind flange NPS {n} Class 150", lambda: blind_flange(n), self.at(-self.d), mat=self.l.fmat, note=note)
        self.face = None
        return self

    def boss(self, back, to, size=0.5, h=22.0):
        """Threaded outlet welded on the last straight pipe, `back` mm behind the cursor. Returns its open end as a Location, +Z outward."""
        c, to = self.p - self.d * back, unit(to)
        d = OD[size] + 11
        r = OD[self.nps] / 2
        s = cut(rod(d, r + h).moved(frame(tuple(c), tuple(to))), rod(2 * r, 4 * d).moved(frame(tuple(c - self.d * (2 * d)), tuple(self.d))),
                rod(OD[size], h + r + 2).moved(frame(tuple(c), tuple(to))))
        s = max(s.solids(), key=lambda q: q.volume)
        self.bosses.append(self.s - back)
        old = self._pipe
        if old:
            old["cuts"].append(rod(15, r + 5).moved(frame(tuple(c), tuple(to))))
            self.spool[old["at"]] = cut(self.spool[old["at"]], old["cuts"][-1])
        self.spool.append(s)
        return frame(tuple(c + to * (r + h)), tuple(to))

    def into(self, face, t_other):
        """Run straight onto a machine flange whose face is at `face`, and bolt up."""
        dist = (V(*face) - self.p).dot(self.d)
        off = (V(*face) - self.p - self.d * dist).length
        if off > 0.6:
            raise ValueError(f"line {self.l.no}: misses the nozzle at {face} by {off:.1f} mm, cursor {tuple(round(v, 1) for v in self.p)}")
        if self.face is None or dist > GASKET + 0.6:
            self.go(dist - GASKET - flange_len(self.nps) - (GASKET + flange_len(self.nps) if self.face is not None else 0.0))
            self._open()
        dist = (V(*face) - self.p).dot(self.d)
        if abs(dist - GASKET) > 0.6:
            raise ValueError(f"line {self.l.no}: {dist:.1f} mm from the nozzle at {face}, should be one gasket")
        self._gasket()
        self._studs(t_other)
        self.holds.append(self.s)
        self.face = None
        return self

    def join(self, tol=0.6, at=None, bead=True):
        """End on a weld prepared by another run (a tee branch). bead=False if that run has already drawn the weld."""
        if at is not None:
            dist = (at - self.p).dot(self.d)
            off = (at - self.p - self.d * dist).length
            if off > tol:
                raise ValueError(f"line {self.l.no}: misses the branch by {off:.1f} mm at {tuple(round(v, 1) for v in self.p)} for {tuple(round(v, 1) for v in at)}")
            self.go(dist - (GASKET + flange_len(self.nps) if self.face is not None else 0.0))
        if bead:
            self._weld()
        self._finish()
        self.holds.append(self.s)
        return self

    def end(self):
        self._finish()
        return self

    # ------------------------------------------------ supports and markers
    def where(self, dist):
        """Point and heading at a distance along the run."""
        for (s0, a), (s1, b) in zip(self.trace, self.trace[1:]):
            if s1 >= dist and (b - a).length > 1e-6:
                u = (b - a).normalized()
                return a + u * min(dist - s0, (b - a).length), u
        return self.p, self.d

    def spot(self, **at):
        """Distance along the run where it passes a coordinate, on a straight stretch."""
        (k, v), = at.items()
        i = "xyz".index(k)
        for (s0, a), (s1, b) in zip(self.trace, self.trace[1:]):
            u, w = tuple(a)[i], tuple(b)[i]
            if abs(w - u) > 1 and min(u, w) - 0.01 <= v <= max(u, w) + 0.01:
                return s0 + (v - u) / (w - u) * (b - a).length
        raise ValueError(f"line {self.l.no} does not pass {at}")

    def hold(self, dist):
        self.holds.append(dist)

    def mark(self, dist, side=(0, -1, 0)):
        """Yellow band with a black arrow showing which way the oil goes, on the nearest plain stretch of pipe."""
        n = self.nps_at(dist)
        ln = max(60.0, 1.3 * (OD[n] / 2 + 1) + 40) + 24
        room = [v for a, b, k in self.plain if k == n and b - a > ln + 24 for v in np.linspace(a + ln / 2 + 12, b - ln / 2 - 12, 41)]
        room = [v for v in room if all(abs(v - h) > ln / 2 + 55 for h in self.holds) and all(abs(v - h) > ln / 2 + 25 for h in self.bosses)]
        if not room:
            raise ValueError(f"line {self.l.no}: no plain pipe long enough for a marker")
        dist = min(room, key=lambda v: abs(v - dist))
        p, u = self.where(dist)
        x = unit(side) - u * unit(side).dot(u)
        loc = frame(tuple(p), tuple(u), tuple(x.normalized()))
        self.l.sub.std(f"BAND-{n}", f"Pipe marker band NPS {n}", lambda: tube(OD[n] + 2.6, OD[n] + 0.6, ln).moved(Location((0, 0, -ln / 2))), loc, mat="PANEL", note="Yellow: flammable liquid. The arrow shows the flow.")
        self.l.sub.items[f"BAND-{n}"].finish = "yellow"
        self.l.sub.std(f"ARROW-{n}", f"Flow arrow NPS {n}", lambda: _arrow(n), [loc, loc * Location((0, 0, 0), (0, 0, 180))], mat="PANEL")
        self.l.sub.items[f"ARROW-{n}"].finish = "black"
        return self

    def gaps(self):
        """Stretches between supports as (length, smallest pipe size in it). An end that nothing holds counts double because it overhangs."""
        h = sorted(self.holds)
        if not h or self.s < 1:
            return []
        out = [(b - a, min(self.nps_at(a), self.nps_at(b))) for a, b in zip(h, h[1:])] + [(2 * h[0], self.nps_at(0)), (2 * (self.s - h[-1]), self.nps)]
        return [q for q in out if q[0] > 1]


@lru_cache(maxsize=None)
def heavy_nut(sd):
    af, h = sd * 1.5 + 3.2, sd
    r = af / math.sqrt(3)
    p = extrude_poly([(r * math.cos(math.radians(60 * i)), r * math.sin(math.radians(60 * i))) for i in range(6)], h)
    c = (af * 1.155 - af * 0.95) / 2 * math.tan(math.radians(30))
    dome = rev([(0, 0), (0, af), (h - c, af * 0.5775), (h, af * 0.475), (h, 0)], axis="z")
    return cut(_single_solid(p.intersect(dome)), rod(sd, h + 2).moved(Location((0, 0, -1))))


def motor_set(sub: Sub, size, locs, label, kw=""):
    """The kit's motor with its terminal box lifted onto the fin tips, so the two castings do not share space."""
    H0, D0, L0, _, _, A, B, mass = MOTOR[size]
    for nm, s, mat, share in motor(size):
        if nm == "Motor frame":                                          # room for the foot bolt heads beside the foot webs
            s = cut(s, *[rod(40 if size >= 160 else 32, 70).moved(Location((-L0 * 0.5 + i * B / 2, j * A / 2, -H0 + 16))) for i in (-1, 1) for j in (-1, 1)])
        if nm.endswith("terminal box"):
            s = fuse(box(-L0 * 0.62, -L0 * 0.38, -D0 * 0.17, D0 * 0.17, D0 / 2 + 0.2, D0 / 2 + D0 * 0.24), box(-L0 * 0.60, -L0 * 0.40, -D0 * 0.15, D0 * 0.15, D0 / 2 + D0 * 0.24, D0 / 2 + D0 * 0.24 + 4))
        sub.add(f"{label}: {nm.lower()}", s, locs, mat=mat, kind="buy", mass=mass * share, note=f"IEC frame {size}, {kw}.", finish="blue" if mat == "GJL-250" else None)


# ================================================================ supports
def clamp(sub: Sub, run: Run, dist, seat=(0, 0, -1), plate=10.0):
    """U-bolt over the pipe at a distance along a run. `seat` points from the pipe to the steel it sits on. Returns the seat point."""
    p, u = run.where(dist)
    n = run.nps_at(dist)
    if not any(a + 20 <= dist <= b - 20 for a, b, _ in run.plain):
        print(f"  support on line {run.l.no} at {tuple(round(v) for v in p)} is not on plain pipe")
    y = unit(seat) * -1.0
    y = (y - u * y.dot(u)).normalized()
    loc = Location(Plane(origin=tuple(p), x_dir=tuple(y.cross(u)), z_dir=tuple(u)))
    b, nuts, d = u_bolt(n, plate)
    sub.std(f"UB-{n}-{plate:.0f}", f"U-bolt M{d} for NPS {n} pipe", lambda: b, loc, mat="A2-70", note="Holds the pipe on its support and lets it slide lengthwise as it warms up.")
    locs = [loc * q for q in nuts]
    sub.std(f"W-M{d}", f"Washer M{d}, ISO 7089", lambda: washer(d), locs, mat="8.8")
    sub.std(f"N-M{d}", f"Hex nut M{d}, ISO 4032", lambda: hex_nut(d), [q * Location((0, 0, ISO[d][5])) for q in locs], mat="8.8")
    run.hold(dist)
    return p - y * (OD[n] / 2), u, y


@lru_cache(maxsize=None)
def seat_plate(nps, t=10.0, ln=90.0):
    """Plate under a U-bolt: pipe along local Z, top face at y = 0, drilled for the legs."""
    r = OD[nps] / 2
    d = u_bolt(nps, t)[2]
    m = r + d / 2
    w = 2 * (m + 1.8 * d + 6)
    return holes(box(-w / 2, w / 2, -t, 0, -ln / 2, ln / 2), [Location((s * m, 0, 0), (-90, 0, 0)) for s in (-1, 1)], d + 2, t)


def anchors(sub: Sub, d, locs, embed=110, out=None):
    """Anchor rods set in concrete, with washer and nut. Placements on top of the base plate."""
    t = 12
    ln = embed + t + ISO[d][5] + ISO[d][3] + 6
    sub.std(f"AR-M{d}x{ln:.0f}", f"Anchor rod M{d} x {ln:.0f}, set in the concrete with resin", lambda: stud(d, ln), [q * Location((0, 0, -(embed + t))) for q in locs], mat="8.8")
    sub.std(f"W-M{d}", f"Washer M{d}, ISO 7089", lambda: washer(d), locs, mat="8.8")
    sub.std(f"N-M{d}", f"Hex nut M{d}, ISO 4032", lambda: hex_nut(d), [q * Location((0, 0, ISO[d][5])) for q in locs], mat="8.8")


@lru_cache(maxsize=None)
def base_plate(a=200.0, b=200.0, t=12.0, bolt=14.0, pitch=None, drilled=True):
    p = pitch or (a - 60, b - 60)
    s = box(-a / 2, a / 2, -b / 2, b / 2, 0, t)
    return holes(s, [Location((i * p[0] / 2, j * p[1] / 2, t)) for i in (-1, 1) for j in (-1, 1)], bolt, t + 1) if drilled else s


class Posts:
    """Collects support posts, arms and pipe seats so that equal parts are listed once, then draws them."""

    def __init__(self, sub: Sub, label):
        self.sub, self.label, self.tubes, self.plates, self.seats, self.arms, self.blocks, self.shoes = sub, label, {}, {}, {}, {}, {}, []

    def post(self, x, y, z0, z1, size=80.0, t=5.0, foot="steel", a=180.0, turn=0.0):
        """Square tube from a foot plate at z0 up to z1. foot: "steel" (welded plate), "concrete" (anchored plate) or "none"."""
        ft_ = 0.0 if foot == "none" else 12.0
        self.tubes.setdefault((size, t, round(z1 - z0 - ft_, 3)), []).append(Location((x, y, z0 + ft_), (0, 0, turn)))
        if ft_:
            self.plates.setdefault((a, foot), []).append(Location((x, y, z0), (0, 0, turn)))

    def seat(self, run: Run, dist, down=(0, 0, -1), t=10.0, ln=90.0, trim=None):
        """U-bolt and plate under a pipe. trim: (local -X half width, +X half width) when something stands close by. Returns the point under the plate."""
        p, u, y = clamp(self.sub, run, dist, down, t)
        loc = Location(Plane(origin=tuple(p), x_dir=tuple(y.cross(u)), z_dir=tuple(u)))
        self.seats.setdefault((run.nps_at(dist), t, ln, trim), []).append(loc)
        return p - y * t

    def shoe(self, run: Run, dist, z0, size=80.0, foot="steel", a=160.0):
        """Post with a flat top the pipe just rests on, for spots too narrow for a U-bolt."""
        p, u = run.where(dist)
        z = p.Z - OD[run.nps_at(dist)] / 2 - 10
        self.shoes.append(Location(Plane(origin=(p.X, p.Y, z), x_dir=(-u.Y, u.X, 0), z_dir=(0, 0, 1))))
        self.post(p.X, p.Y, z0, z, size, foot=foot, a=a)
        run.hold(dist)

    def rest(self, run: Run, dist, down=(0, 0, -1), h=35.0, size=50.0):
        """Seat on a short spacer, which leaves room for the U-bolt nuts over a wide beam. Returns the point under the spacer."""
        q = self.seat(run, dist, down)
        n, u = run.nps_at(dist), run.where(dist)[1]
        w = 18.0 if n <= 1 else 30.0 if n <= 2 else size
        self.blocks.setdefault((w, size, h), []).append(Location(Plane(origin=(q.X, q.Y, q.Z - h), x_dir=(-u.Y, u.X, 0), z_dir=(0, 0, 1))))
        return V(q.X, q.Y, q.Z - h)

    def stand(self, run: Run, dist, z0, size=80.0, foot="steel", a=180.0, dx=0.0, dy=0.0, ln=90.0):
        """Plain post straight under a level pipe, moved sideways by dx, dy if the steel below is not quite under it."""
        q, u = self.seat(run, dist, ln=ln), run.where(dist)[1]
        drop = size / 2 * abs(u.Z) / max(math.hypot(u.X, u.Y), 0.1)           # under a sloping pipe the seat tips with it; the weld fills the wedge
        self.post(q.X + dx, q.Y + dy, z0, q.Z - (drop + 0.05 if drop > 0.05 else 0.0), size, foot=foot, a=a)
        return q

    def arm(self, p0, p1, b=60.0, h=60.0, t=5.0):
        """Square tube between two points on its centre line."""
        loc, ln = along(tuple(p0), tuple(p1))
        self.arms.setdefault((b, h, t, round(ln, 3)), []).append(loc)

    def bracket(self, run: Run, dist, post, half=40.0, h=60.0, past=45.0):
        """Arm from the face of an upright post at (x, y) to under a pipe, with a seat on top."""
        q = self.rest(run, dist)
        d = V(q.X - post[0], q.Y - post[1], 0)
        u = d.normalized()
        z = q.Z - h / 2
        a, b = V(post[0], post[1], z) + u * half, V(q.X, q.Y, z) + u * past
        self.arm(a, b, 60.0, h)
        return q

    def draw(self, note=""):
        s = self.sub
        for (size, t, ln), locs in self.tubes.items():
            s.add(f"Support post {size:.0f} x {size:.0f} x {t:.0f}, {ln:.0f} long, {self.label}", hss(size, size, t, ln), locs, mat="A500C", note=note)
        for (a, foot), locs in self.plates.items():
            drilled = foot == "concrete"
            s.add(f"Support foot plate {a:.0f} x {a:.0f}, {self.label}", base_plate(a, a, 12.0, 14.0, None, drilled), locs, mat="A36",
                  note="Held by four anchor rods in the concrete." if drilled else "Fillet welded to the steel below.")
            if drilled:
                anchors(s, 12, [q * Location((i * (a - 60) / 2, j * (a - 60) / 2, 12)) for q in locs for i in (-1, 1) for j in (-1, 1)])
        for (nps, t, ln, trim), locs in self.seats.items():
            p = seat_plate(nps, t, ln)
            if trim:
                p = _single_solid(p.intersect(box(-trim[0], trim[1], -t - 1, 1, -ln, ln)))
            s.add(f"Pipe seat NPS {nps}, {self.label}", p, locs, mat="A36")
        for (b, h, t, ln), locs in self.arms.items():
            s.add(f"Support arm {b:.0f} x {h:.0f} x {t:.0f}, {ln:.0f} long, {self.label}", hss(b, h, t, ln), locs, mat="A500C")
        for (w, ln, h), locs in self.blocks.items():
            s.add(f"Pipe seat spacer {w:.0f} x {ln:.0f} x {h:.0f}, {self.label}", box(-w / 2, w / 2, -ln / 2, ln / 2, 0, h), locs, mat="A36")
        if self.shoes:
            s.add(f"Pipe shoe, {self.label}", box(-50, 50, -50, 50, 0, 10), self.shoes, mat="A36", note="The pipe rests here and is free to slide.")
        self.tubes, self.plates, self.seats, self.arms, self.blocks, self.shoes = {}, {}, {}, {}, {}, []
