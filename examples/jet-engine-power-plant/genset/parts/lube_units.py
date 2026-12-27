"""Equipment of the main oil system: pump sets, strainers, duplex filter, control valves, accumulators, gauges, tank fittings.

Each function draws one item. Shapes come back in a local frame unless the name says it places them.
"""
from __future__ import annotations

from functools import lru_cache

from build123d import Transition

from ..kit import *
from ..kit import _hex
from . import lube_cooler as K
from . import lube_pipe as P
from .lube_pipe import _flg, _up, _single_solid

along_x = lambda s: s.moved(Location((0, 0, 0), (0, 90, 0)))              # local +Z to +X
along_nx = lambda s: s.moved(Location((0, 0, 0), (0, -90, 0)))
along_y = lambda s: s.moved(Location((0, 0, 0), (-90, 0, 0)))              # local +Z to +Y
along_ny = lambda s: s.moved(Location((0, 0, 0), (90, 0, 0)))


def port(nps, face, d, reach=None):
    """Flanged port whose face lies `face` from the origin along unit direction d, with its neck back to `reach` from the origin."""
    turn = {"x": along_x, "-x": along_nx, "y": along_y, "-y": along_ny, "z": lambda s: s, "-z": lambda s: s.moved(Location((0, 0, 0), (180, 0, 0)))}[d]
    t = FLANGE[150][nps][1] + 1.6
    neck = rod(OD[nps] + 12, face - t + 0.5 - (reach or 0)).moved(Location((0, 0, reach or 0)))
    return turn(fuse(_flg(nps, face_z=face), neck))


def bore_of(nps, face, d):
    turn = {"x": along_x, "-x": along_nx, "y": along_y, "-y": along_ny, "z": lambda s: s, "-z": lambda s: s.moved(Location((0, 0, 0), (180, 0, 0)))}[d]
    return turn(rod(OD[nps] - 12, face + 2))


@lru_cache(maxsize=None)
def spring(wire, dia, turns, height, sides=12):
    """Coil spring standing on z = 0, ends not ground. Each turn is drawn as short straight pieces with mitred corners, which keeps it light."""
    run, n = height - 1.3 * wire, int(round(turns * sides))
    at = lambda i: Vector(dia / 2 * math.cos(2 * math.pi * i / sides), dia / 2 * math.sin(2 * math.pi * i / sides), 0.65 * wire + run * i / n)
    pts = [at(i) for i in range(n + 1)]
    end = Face(Wire.make_circle(wire / 2, Plane(origin=pts[0], z_dir=(pts[1] - pts[0]).normalized())))
    return _single_solid(Solid.sweep(end, Wire.make_polygon(pts, close=False), transition=Transition.RIGHT))


# ================================================================ pump sets
def screw_pump(ln, dia, suction, discharge, shaft, h_foot, side=1):
    """Horizontal three-screw pump. Coupling end at x = 0, body toward +X, axis on z = 0. suction and discharge are (NPS, x, projection).
    Suction faces side * Y, discharge faces up. Feet reach h_foot below the axis."""
    r = dia / 2
    ns, xs, ps = suction
    nd, xd, pd = discharge
    body = rev([(0, 0), (0, r * 0.62), (14, r * 0.62), (14, r + 22), (34, r + 22), (34, r), (ln - 46, r), (ln - 46, r + 22), (ln - 22, r + 22), (ln - 22, r * 0.78), (ln, r * 0.70), (ln, 0)])
    ys = "y" if side > 0 else "-y"
    body = fuse(body, port(ns, ps, ys, r * 0.5).moved(Location((xs, 0, 0))), port(nd, pd, "z", r * 0.5).moved(Location((xd, 0, 0))))
    body = cut(body, bore_of(ns, ps, ys).moved(Location((xs, 0, 0))), bore_of(nd, pd, "z").moved(Location((xd, 0, 0))))
    feet = [box(x - 32, x + 32, -r - 45, r + 45, -h_foot, -h_foot + 18) for x in (60, ln - 85)]
    webs = [box(x - 9, x + 9, -r * 0.8, r * 0.8, -h_foot + 17, -r * 0.55) for x in (60, ln - 85)]
    body = fuse(body, *feet, *webs)
    spots = [Location((x, s * (r + 27), -h_foot + 18)) for x in (60, ln - 85) for s in (-1, 1)]
    body = holes(body, spots, 14, 40)
    key = along_x(rod(shaft, 80)).moved(Location((-80, 0, 0)))
    heads = [Location((ln - 22, (r + 11) * math.cos(a), (r + 11) * math.sin(a)), (0, 90, 0)) for a in np.linspace(0.35, 0.35 + 2 * math.pi, 9)[:-1]]
    body = holes(body, heads, 10, 22)
    return body, key, spots, heads


def coupling(d_shaft, od, gap):
    """Jaw coupling: two hubs with an elastomer star between them, axis X, middle at x = 0. Shaft ends stop gap/2 from the middle."""
    w = 18.0
    hub = lambda s: cut(along_x(rod(od, 46)).moved(Location((w / 2 if s > 0 else -w / 2 - 46, 0, 0))), along_x(rod(d_shaft[0 if s < 0 else 1], 200)).moved(Location((-100, 0, 0))))
    star = cut(along_x(rod(od - 6, w)).moved(Location((-w / 2, 0, 0))), along_x(rod(max(d_shaft) + 6, 60)).moved(Location((-30, 0, 0))))
    return [("Coupling hub, motor side", hub(-1), "GJL-250"), ("Coupling hub, pump side", hub(1), "GJL-250"), ("Coupling star", star, "FKM")]


def pump_set(s: Sub, tag, x_face, y, z, turn, pump, frame_size, kw, floor, deck_holes, mass, note, colour="blue"):
    """Motor, coupling, guard, pump and sub-base. x_face: coupling end of the pump. turn 0: pump to +X of the motor; 180: the other way.
    Returns the flange faces of the pump: {"suction": (point, dir), "discharge": (point, dir)}."""
    flip_ = -1 if turn else 1
    base = Location((x_face, y, z), (0, 0, turn))
    H0, D0, L0, sd, sl, A, B, _ = MOTOR[frame_size]
    gap = 4.0
    xm = -(80 + gap + sl)                                                  # motor shaft shoulder in pump coordinates
    body, shaft, spots, heads = screw_pump(**pump, side=flip_)
    s.add(f"{tag}: screw pump", body, base, mat="ASSY", kind="buy", mass=mass, note=note, finish="castiron", spec="Three-screw pump, ductile iron case, steel screws. Inside not drawn.")
    s.add(f"{tag}: pump shaft end", shaft, base, mat="42CrMo4", kind="buy")
    bolts(s, 10, [base * q for q in heads], nut=False, L=20, washers=False)
    P.motor_set(s, frame_size, base * Location((xm, 0, 0)), f"{tag} motor", kw)
    for nm, q, mat in coupling((sd, pump["shaft"]), 118 if frame_size >= 160 else 96, gap):
        s.add(f"{tag}: {nm.lower()}", q, base * Location((-80 - gap / 2, 0, 0)), mat=mat, kind="buy", note="Rubber star takes up small misalignment." if "star" in nm else "")
    # guard over the coupling
    r, g0, g1 = 88.0, xm + 12, -14.0
    z_b = -pump["h_foot"]
    pts_o = [(-r - 2, z_b + 2), (-r - 2, 0)] + [(-(r + 2) * math.cos(a), (r + 2) * math.sin(a)) for a in np.linspace(0.2, math.pi - 0.2, 13)] + [(r + 2, 0), (r + 2, z_b + 2)]
    pts_i = [(r, z_b + 2), (r, 0)] + [(r * math.cos(a), r * math.sin(a)) for a in np.linspace(0.2, math.pi - 0.2, 13)] + [(-r, 0), (-r, z_b + 2)]
    yz = lambda pts, x0, x1: Solid.extrude(Face(Wire.make_polygon([(x0, a, b) for a, b in pts], close=True)), Vector(x1 - x0, 0, 0))
    guard = fuse(yz(pts_o + pts_i, g0, g1), box(g0, g1, -r - 32, -r, z_b, z_b + 2), box(g0, g1, r, r + 32, z_b, z_b + 2))
    slots = [box(q - 6, q + 6, -r - 5, r + 5, -20, 45) for q in np.arange(g0 + 25, g1 - 20, 26)]
    gb = [Location((q, k * (r + 18), z_b + 2)) for q in (g0 + 25, g1 - 25) for k in (-1, 1)]
    s.add(f"{tag}: coupling guard", holes(cut(guard, *slots), gb, 9, 10), base, mat="PANEL", finish="yellow", cover=True, note="Nobody can touch the turning coupling. Slots let you see it.", explode=(0, 0, 250))
    # sub-base: two channels with cross plates and pads
    top = z - H0
    top_p = z - pump["h_foot"]
    x0, x1 = xm - L0 * 0.5 - B / 2 - 60, pump["ln"] - 20
    w = max(A / 2 + 45, pump["dia"] / 2 + 55, r + 40)
    h = min(top, top_p) - 10 - floor
    parts = [box(x0, x1, k * w - (50 if k > 0 else 0), k * w + (0 if k > 0 else 50), 0, 7) for k in (-1, 1)]
    parts += [box(x0, x1, k * w - (6 if k > 0 else 0), k * w + (0 if k > 0 else 6), 0, h) for k in (-1, 1)]
    plate = box(x0, x1, -w, w, h - 0.0, h + 10)
    cross = [box(q - 5, q + 5, -w + 6, w - 6, 7, h) for q in np.linspace(x0 + 5, x1 - 5, 4)]
    sub = fuse(*parts, plate, *cross)
    lift = floor - z
    pads = []
    mot = [Location((xm - L0 / 2 + i * B / 2, j * A / 2, 0)) for i in (-1, 1) for j in (-1, 1)]
    if top - 10 - floor - h > 0.5:
        pads += [box(q.position.X - 45, q.position.X + 45, q.position.Y - 40, q.position.Y + 40, h + 10, top - floor) for q in mot]
    pmp = [Location((q.position.X, q.position.Y, 0)) for q in spots]
    if top_p - 10 - floor - h > 0.5:
        pads += [box(q.position.X - 36, q.position.X + 36, q.position.Y - 30, q.position.Y + 30, h + 10, top_p - floor) for q in pmp]
    sub = fuse(sub, *pads) if pads else sub
    dm = 12 if frame_size >= 160 else 10
    sub = holes(sub, [q * Location((0, 0, top - floor)) for q in mot], dm, 45)
    sub = holes(sub, [q * Location((0, 0, top_p - floor)) for q in pmp], 12, 45)
    sub = holes(sub, [Location((q.position.X, q.position.Y, z_b + z - floor)) for q in gb], 8, 25)
    feet = [Location((q, k * (w - 28), 7)) for q in (x0 + 45, (x0 + x1) / 2, x1 - 45) for k in (-1, 1)]
    sub = holes(sub, feet, 17.5, 20)
    sub = cut(sub, *[box(q.position.X - 30, q.position.X + 30, k * w - 0.1 if k < 0 else k * w - 7, k * w + 7 if k < 0 else k * w + 0.1, 12, h - 12) for q in feet[::2] for k in (-1, 1)])
    s.add(f"{tag}: sub-base", sub, base * Location((0, 0, lift)), mat="A36", note="Motor and pump are lined up on this frame in the shop and stay lined up when it is lifted.")
    bolts(s, dm, [base * q * Location((0, 0, top - z + 16)) for q in mot], nut=False, L=45)
    bolts(s, 12, [base * q for q in spots], nut=False, L=45)
    bolts(s, 8, [base * q for q in gb], nut=False, L=16)
    bolts(s, 16, [base * q * Location((0, 0, lift)) for q in feet], grip=15)
    deck_holes += [(base * q).position for q in feet]
    fa = lambda q, d: (tuple((base * Location(q)).position), d)
    return dict(suction=fa((pump["suction"][1], flip_ * pump["suction"][2], 0), (0, 1, 0)), discharge=fa((pump["discharge"][1], 0, pump["discharge"][2]), (0, 0, 1)))


# ================================================================ suction strainer, for Run.element: flow along Z, cover on +Y
@lru_cache(maxsize=None)
def strainer(nps):
    ff, sh = {6: (470.0, 273.0), 4: (350.0, 219.1)}[nps]
    r, p = sh / 2, OD[nps]
    lo, hi = -(p / 2 + 95), p / 2 + 105
    t = FLANGE[150][nps][1] + 1.6
    od = sh + 110
    out = fuse(_flg(nps, face_z=-ff / 2, sign=-1), _flg(nps, face_z=ff / 2), rod(p, ff - 2 * t + 1).moved(Location((0, 0, -ff / 2 + t - 0.5))), _up(sh, hi - lo - 22, lo), _up(od, 22, hi - 22),
               _up(40, 24, lo - 24), _up(sh * 0.6, 10, lo - 10))
    b = OD[nps] - 2 * WALL["40"][nps]
    inside = [_up(sh - 16, hi - lo - 9, lo + 10), rod(b, ff + 2).moved(Location((0, 0, -ff / 2 - 1)))]
    body = cut(out, *inside)
    seat = cut(_up(sh - 16, 8, p / 2 + 22), _up(sh - 58, 30, p / 2 + 10))
    ring = circle(8, od / 2 - 22, origin=(0, hi, 0), axis=(0, 1, 0), ref=(1, 0, 0), start=22.5)
    body = holes(fuse(body, seat), ring, 16, 24)
    cover = holes(fuse(_up(od, 20, hi + 3), _up(26, 18, hi + 23)), [q * Location((0, 0, 23)) for q in ring], 17.5, 24)
    gk = holes(cut(_up(od, 3, hi), _up(sh - 16, 9, hi - 3)), [q * Location((0, 0, 3)) for q in ring], 17.5, 6)
    bd = sh - 62
    basket = fuse(cut(_up(bd, p / 2 + 30 - lo - 26, lo + 26), _up(bd - 4, p / 2 + 40 - lo - 26, lo + 28)), cut(_up(sh - 20, 3, p / 2 + 30), _up(bd - 4, 9, p / 2 + 28)))
    basket = cut(basket, rod(0.7 * p, bd / 2 + 4).moved(Location((0, 0, -bd / 2 - 4))))
    plug = _up(30, 16, lo - 40)
    return dict(parts=[("body", body, "WCB"), ("cover", cover, "WCB"), ("cover gasket", gk, "SPIRAL"), ("basket", basket, "304L"), ("drain plug", plug, "316L")], ff=ff, t=t,
                bolts=[q * Location((0, 0, 23)) for q in ring], bottom=lo - 40, foot=lo)


def add_strainer(run, up=(0, 0, 1)):
    n, v = run.nps, strainer(run.nps)
    got = {}

    def place(c):
        q = run._orient(c, up)
        run._put(f"STR-{n}", f"Suction strainer NPS {n}", v["parts"], q, "Perforated basket keeps rags, bolts and weld slag out of the pump. Lift the cover to clean it.")
        bolts(run.l.sub, 16, [q * b for b in v["bolts"]], nut=False, L=40)
        got["loc"] = q
    run.element(v["ff"], v["t"], place, "strainer")
    return got["loc"], v


# ================================================================ relief valve 2 x 3 inch. Inlet face at z = -130.2, outlet face at y = 123.9
RV_IN, RV_OUT = 130.2, 123.9


@lru_cache(maxsize=None)
def relief_valve():
    out = fuse(port(2, RV_IN, "-z", 20), port(3, RV_OUT, "y", 20), Solid.make_sphere(66), rod(118, 78), rod(150, 18).moved(Location((0, 0, 60))))
    inside = fuse(rod(38, 140).moved(Location((0, 0, -139))), Solid.make_sphere(54), along_y(rod(78, 140)), rod(84, 90).moved(Location((0, 0, 0))))
    body = cut(out, inside)
    noz = cut(rod(52, 60).moved(Location((0, 0, -78))), rod(34, 80).moved(Location((0, 0, -80))))
    body = _single_solid(cut(body, rod(52.1, 60).moved(Location((0, 0, -78)))))
    ring = circle(6, 66, origin=(0, 0, 78), axis=(0, 0, 1), ref=(1, 0, 0), start=30)
    body = holes(body, ring, 10, 20)
    bonnet = holes(cut(fuse(rod(150, 16).moved(Location((0, 0, 78))), rod(96, 170).moved(Location((0, 0, 90)))), rod(76, 172).moved(Location((0, 0, 77))), rod(17, 60).moved(Location((0, 0, 230)))), [q * Location((0, 0, 16)) for q in ring], 11, 20)
    cap = cut(fuse(rod(96, 12).moved(Location((0, 0, 260))), rod(54, 70).moved(Location((0, 0, 270)))), rod(16, 60).moved(Location((0, 0, 255))))
    disc = fuse(rod(50, 14).moved(Location((0, 0, -18))), rod(15.8, 325).moved(Location((0, 0, -10))), rod(70, 8).moved(Location((0, 0, 92))))
    coil = spring(9, 52, 8, 138).moved(Location((0, 0, 100)))
    guide = tube(70, 16, 10).moved(Location((0, 0, 238.4)))
    lever = box(-8, 8, -150, 12, 340, 348)
    return [("body", body, "WCB"), ("nozzle", noz, "316L"), ("bonnet", bonnet, "WCB"), ("cap", cap, "WCB"), ("disc and spindle", disc, "316L"), ("spring", coil, "17-4PH"), ("upper spring plate", guide, "316L"),
            ("test lever", lever, "A36")], [q * Location((0, 0, 16)) for q in ring]


def add_relief(s: Sub, loc, tag):
    parts, b = relief_valve()
    for nm, q, mat in parts:
        s.std(f"RV-2x3-{nm.split()[0]}", f"Relief valve 2 x 3 inch: {nm}", lambda q=q: q, loc, mat=mat, kind="buy", note=tag)
    bolts(s, 10, [loc * q for q in b], nut=False, L=30, washers=False)


# ================================================================ back pressure control valve NPS 3, for Run.element: flow along Z, actuator on +Y
@lru_cache(maxsize=None)
def control_valve():
    ff, n, p = 241.3, 3, OD[3]
    t = FLANGE[150][3][1] + 1.6
    out = fuse(_flg(3, face_z=-ff / 2, sign=-1), _flg(3, face_z=ff / 2), rod(p + 8, ff - 2 * t + 1).moved(Location((0, 0, -ff / 2 + t - 0.5))), Solid.make_sphere(p * 0.86), _up(p * 1.25, p * 0.95, 0),
               _up(p * 1.85, 18, p * 0.95))
    body = cut(out, rod(p - 14, ff / 2 - 8).moved(Location((0, 0, -ff / 2 - 1))), rod(p - 14, ff / 2 - 8).moved(Location((0, 0, 9))), _up(p * 0.72, p * 2, -p * 0.42))
    y1 = p * 0.95 + 18
    ring = circle(8, p * 0.78, origin=(0, y1, 0), axis=(0, 1, 0), ref=(1, 0, 0), start=22.5)
    body = holes(body, ring, 12, 18)
    bonnet = holes(cut(fuse(_up(p * 1.85, 16, y1), _up(58, 52, y1 + 10)), _up(16.4, 120, y1 - 5)), [q * Location((0, 0, 16)) for q in ring], 13.5, 20)
    seat = cut(_up(p * 0.72, 14, -14), _up(p * 0.46, 40, -30))
    plug = fuse(_up(p * 0.55, 34, 3), _up(16, y1 + 175, 20))
    y2 = y1 + 62
    yoke = fuse(box(-62, -44, y2, y2 + 150, -18, 18), box(44, 62, y2, y2 + 150, -18, 18), cut(fuse(_up(150, 12, y2 + 150), box(-62, 62, y2, y2 + 10, -18, 18)), _up(20, 200, y2 - 10)))
    y3 = y2 + 162
    low = cut(along_y(_dish(70, 160, 34, 4)).moved(Location((0, y3, 0))), _up(20, 60, y3 - 5))
    high = along_ny(_dish(70, 160, 34, 4)).moved(Location((0, y3 + 74, 0)))
    dia = _up(318, 6, y3 + 34)
    casing_b = circle(12, 150, origin=(0, y3 + 40, 0), axis=(0, 1, 0), ref=(1, 0, 0), start=15)
    rim = [q * Location((0, 0, 4)) for q in casing_b]
    case = Compound([holes(low, rim, 9, 50), holes(high, rim, 9, 50)])
    dia = holes(dia, rim, 9, 50)
    coil = along_ny(spring(9, 70, 4, 106)).moved(Location((0, y2 + 128, 0)))
    nut = _up(86, 10, y2 + 12)
    collar = _up(86, 10, y2 + 128)
    return dict(parts=[("body", body, "WCB"), ("bonnet", bonnet, "WCB"), ("seat ring", seat, "316L"), ("plug and stem", plug, "316L"), ("yoke", yoke, "GJS-400"), ("diaphragm case", case, "GALV"),
                       ("diaphragm", dia, "FKM"), ("spring", coil, "17-4PH"), ("spring plates", Compound([cut(nut, _up(16.4, 60, y2)), cut(collar, _up(16.4, 60, y2 + 110))]), "A36")], ff=ff, t=t,
                bonnet=[q * Location((0, 0, 16)) for q in ring], rim=rim, sense=(0, y3 + 74, 0))


def _dish(r_flat, r_out, h, t):
    """Pressed diaphragm pan: flat bottom at z = 0, rim plate at height h."""
    return rev([(0, 0), (0, r_flat), (h - t, r_out - 34), (h - t, r_out), (h, r_out), (h, r_out - 36), (t, r_flat - 1), (t, 0)], axis="z")


# ================================================================ three-way temperature valve NPS 4: B at -X, C at +X, A at -Y, cover on top
TCV_BC, TCV_A = 155.0, 146.0


@lru_cache(maxsize=None)
def temperature_valve():
    out = fuse(rod(210, 263).moved(Location((0, 0, -118))), rod(290, 20).moved(Location((0, 0, 125))))
    out = fuse(out, port(4, TCV_BC, "-x", 60), port(4, TCV_BC, "x", 60), port(4, TCV_A, "-y", 60))
    b = OD[4] - 12
    body = cut(out, rod(186, 170).moved(Location((0, 0, -4))))
    body = cut(body, rod(186, 96).moved(Location((0, 0, -108))))
    body = cut(body, along_x(rod(b, 2 * TCV_BC + 4)).moved(Location((-TCV_BC - 2, 0, 0))))
    body = cut(body, along_ny(rod(b, TCV_A + 2)))
    spots = ((-42, 34), (42, 34), (0, -44))
    body = cut(body, *[rod(46.2, 14).moved(Location((x, y, -15))) for x, y in spots])
    ring = circle(10, 125, origin=(0, 0, 145), axis=(0, 0, 1), ref=(1, 0, 0), start=18)
    body = holes(body, ring, 12, 20)
    cover = holes(fuse(rod(290, 20).moved(Location((0, 0, 148))), rod(46, 30).moved(Location((0, 0, 168)))), [q * Location((0, 0, 23)) for q in ring], 13.5, 24)
    gk = holes(tube(290, 187, 3).moved(Location((0, 0, 145))), [q * Location((0, 0, 3)) for q in ring], 13.5, 6)
    el = [fuse(rod(46, 62).moved(Location((x, y, -40))), rod(30, 40).moved(Location((x, y, 20))), rod(54, 8).moved(Location((x, y, -48)))) for x, y in spots]
    return [("body", body, "WCB"), ("cover", cover, "WCB"), ("cover gasket", gk, "SPIRAL"), ("thermostat cartridges", Compound(el), "BRONZE")], [q * Location((0, 0, 23)) for q in ring]


# ================================================================ duplex filter
FT_HALF = 114.3                                        # transfer valve, centre to the face of its common port
FT_X = 165.0                                           # and to the faces toward the housings, long enough to clear the bolts of the common port


@lru_cache(maxsize=None)
def transfer_valve():
    """Three-way ball valve NPS 4: side ports at +X and -X, common port at +Y, stem up."""
    out = fuse(port(4, FT_X, "x", 30), port(4, FT_X, "-x", 30), port(4, FT_HALF, "y", 30), Solid.make_sphere(98), rod(92, 236).moved(Location((0, 0, -118))), rod(126, 14).moved(Location((0, 0, 104))),
               rod(126, 14).moved(Location((0, 0, -118))))
    b = OD[4] - 12
    ball = cut(Solid.make_sphere(74), along_x(rod(82, 200)), along_y(rod(82, 200)))
    body = cut(out, Solid.make_sphere(74.05))
    body = cut(body, along_x(rod(b, 2 * FT_X + 4)).moved(Location((-FT_X - 2, 0, 0))))
    body = cut(body, along_y(rod(b, FT_HALF + 2)))
    body = cut(body, rod(30, 300).moved(Location((0, 0, -150))))
    return [("body", body, "WCB"), ("ball", cut(ball, rod(30, 40).moved(Location((0, 0, 60))), rod(30, 40).moved(Location((0, 0, -100)))), "316L")]


def duplex_filter(s: Sub, x, y, floor, z_in, z_out, half, deck_holes):
    """Two filter housings with linked three-way valves between them. Returns the common flange faces: {"in": .., "out": ..}, facing +Y."""
    od, w = 323.8, 9.53
    r = od / 2
    z_bot, z_top = 330.0, 1500.0                        # tangent line of the bottom head; cover joint
    z_plate = (z_in + z_out) / 2 + 12
    shell = tube(od, od - 2 * w, z_top - 40 - z_bot).moved(Location((0, 0, z_bot)))
    head = cap_down(od, w).moved(Location((0, 0, z_bot)))
    flg = tube(440, od - 2 * w, 40).moved(Location((0, 0, z_top - 40)))
    plate = tube(od - 2 * w, 120, 14).moved(Location((0, 0, z_plate)))
    ring = circle(12, 194, origin=(0, 0, z_top), axis=(0, 0, 1), ref=(1, 0, 0), start=15)
    f4 = OD[4] - 2 * WALL["40"][4]
    reach = half - FT_X - GASKET                     # housing axis to flange face
    parts = {}
    for sg, nm in ((-1, "A"), (1, "B")):
        d = "x" if sg < 0 else "-x"
        turn = along_x if sg < 0 else along_nx
        noz = [turn(tube(OD[4], f4, reach - flange_len(4) - 1)).moved(Location((0, 0, z))) for z in (z_in, z_out)]
        core = rod(od, z_top - z_bot).moved(Location((0, 0, z_bot)))
        noz = [max(cut(q, core).solids(), key=lambda v: v.volume) for q in noz]
        cutters = [turn(rod(f4, r + 20)).moved(Location((0, 0, z))) for z in (z_in, z_out)]
        body = Compound([cut(shell, *cutters), head, holes(flg, ring, 20, 60), plate] + noz)
        loc = Location((x + sg * half, y, 0))
        s.add(f"Filter housing {nm}", body, loc, mat="A106B", finish="green", note="One housing filters all the oil while the other is opened for new elements.", spec="ASTM A106 B shell, ASME VIII, design 10.3 bar")
        s.std("FLG-4-150-40-A105", "Weld neck flange NPS 4 Class 150, ASME B16.5", lambda: flange(4), [loc * frame((-sg * reach, 0, z), (-sg, 0, 0)) for z in (z_in, z_out)], mat="A105")
        parts[nm] = loc
    locs = list(parts.values())
    cover = fuse(rod(440, 36).moved(Location((0, 0, z_top + 3))), rod(60, 30).moved(Location((0, 0, z_top + 39))))
    cover = holes(cover, [q * Location((0, 0, 39)) for q in ring], 22, 44)
    s.add("Filter cover", cut(cover, rod(21.3, 90).moved(Location((0, 0, z_top)))), locs, mat="A572-50", finish="green", explode=(0, 0, 500))
    s.add("Filter cover gasket", tube(362, od - 2 * w, 3).moved(Location((0, 0, z_top))), locs, mat="FKM", explode=(0, 0, 400))
    bolts(s, 20, [q * b * Location((0, 0, 39)) for q in locs for b in ring], grip=79, grade="8.8", explode=(0, 0, 600))
    pleats = 60
    star = [((124 if i % 2 else 98) * math.cos(math.pi * i / pleats), (124 if i % 2 else 98) * math.sin(math.pi * i / pleats)) for i in range(2 * pleats)]
    f = Face(Wire.make_polygon([(a, b, 0) for a, b in star], close=True), [Wire.make_circle(62)])
    z_e, l_e = z_plate + 14, 760.0
    s.add("Filter element", Solid.extrude(f, Vector(0, 0, l_e)).moved(Location((0, 0, z_e + 12))), locs, mat="FILTER", kind="buy", mass=6.5, explode=(0, 0, 1300),
          spec="Pleated glass fibre, 10 micron absolute (beta 200)", note="Oil goes from outside to inside. Changed when the pressure drop reaches 1.5 bar.")
    s.add("Filter element end cap", fuse(tube(256, 100, 12), tube(119, 100, 26).moved(Location((0, 0, -14)))), [q * Location((0, 0, z_e)) for q in locs], mat="304L", explode=(0, 0, 1300))
    s.add("Filter element top cap", fuse(rod(256, 12), rod(24, 40).moved(Location((0, 0, 12)))), [q * Location((0, 0, z_e + 12 + l_e)) for q in locs], mat="304L", explode=(0, 0, 1300))
    s.add("Filter element spring", spring(6, 60, 5, z_top + 3 - (z_e + 24 + l_e)).moved(Location((0, 0, z_e + 24 + l_e))), locs, mat="17-4PH", explode=(0, 0, 900), note="Holds the element down on its seat.")
    # drain at the bottom, vent on the cover
    s.add("Filter drain pipe 1/2 inch", sweep_tube([(0, 0, 254), (0, 0, floor + 27), (0, -70, floor + 27)], OD[0.5], OD[0.5] - 2 * WALL["40"][0.5], r=16), locs, mat="A106B", finish="green")
    K.small_valve(s, [q * frame((0, -70, floor + 27), (0, -1, 0), (0, 0, 1)) for q in locs] + [q * Location((0, 0, z_top + 69)) for q in locs])
    # legs
    leg = fuse(angle(60, 60, 6, 420), box(-14, 62, -14, 62, -8, 0))
    for loc in locs:
        pts = [loc * Location((0, 0, floor + 8), (0, 0, 45 + 90 * i)) * Location((r - 6, 0, 0), (0, 0, -45)) for i in range(4)]
        s.std("LF-LEG", "Filter housing leg", lambda: cut(leg, rod(od, 600).moved(Location((-(r - 6) * math.cos(math.radians(45)), -(r - 6) * math.sin(math.radians(45)), 60)))), pts, mat="A36", note="Welded to the housing and to the module floor.")
    # transfer valves
    vt = [Location((x, y, z)) for z in (z_in, z_out)]
    for nm, q, mat in transfer_valve():
        s.add(f"Filter transfer valve: {nm}", q, vt, mat=mat, kind="buy", note="Three-way valve. Turning it moves the flow to the other housing without ever closing the oil off.")
    rf = tube(FLANGE[150][4][2], OD[4] + 4, GASKET)
    s.std("GKT-4-150", "Gasket NPS 4 Class 150", lambda: rf, [frame((x + sg * FT_X, y, z), (sg, 0, 0)) for sg in (-1, 1) for z in (z_in, z_out)], mat="SPIRAL")
    t4 = FLANGE[150][4][1] + 1.6
    for sg in (-1, 1):
        for z in (z_in, z_out):
            _joint_studs(s, frame((x + sg * FT_X, y, z), (sg, 0, 0), (0, 0, 1)), 4, -t4, GASKET + t4)
    s.add("Transfer valve link shaft", rod(29.9, z_in - z_out - 120).moved(Location((x, y, z_out + 60))), mat="42CrMo4",
          note="Joins the two valves so one handle moves both together.")
    s.add("Transfer valve top shaft", rod(29.9, 210).moved(Location((x, y, z_in + 60))), mat="42CrMo4")
    zh = z_in + 236
    lever = cut(fuse(rod(64, 34).moved(Location((0, 0, -17))), box(-11, 11, -150, -20, -6, 6), along_ny(rod(30, 85)).moved(Location((0, -150, 0)))), rod(30.4, 80).moved(Location((0, 0, -40))))
    s.add("Transfer valve handle", lever, Location((x, y, zh), (0, 0, 25)), mat="GJS-400", finish="yellow", note="Changes filters. A loose bar slips over the grip for leverage, so nothing sticks out into the walkway.")
    return {"in": ((x, y + FT_HALF, z_in), (0, 1, 0)), "out": ((x, y + FT_HALF, z_out), (0, 1, 0)), "cover_z": z_top + 69, "axes": [(x - half, y), (x + half, y)], "bottom": z_bot - od / 4}


def cap_down(od, w):
    """Elliptical bottom head below z = 0 with a drain hole."""
    r = od / 2
    pts = lambda ro, h: [(-h * math.sin(math.radians(a)), ro * math.cos(math.radians(a))) for a in range(0, 91, 10)]
    o, i = pts(r, r / 2), pts(r - w, r / 2 - w)
    return cut(rev(o[:-1] + [(o[-1][0], 0), (i[-1][0], 0)] + i[-2::-1], axis="z"), rod(21.3, 60).moved(Location((0, 0, -r / 2 - 20))))


def _joint_studs(s: Sub, loc, nps, z_lo, z_hi):
    """Studs and nuts of one flanged joint: nut seats at z_lo and z_hi along loc's Z."""
    od, t, rf, bc, n, hd, *_ = FLANGE[150][nps]
    sd = STUD_FOR_HOLE[hd]
    ln = math.ceil((z_hi - z_lo + 2 * sd + 6) / 5) * 5
    ring = [loc * q for q in circle(n, bc / 2, axis=(0, 0, 1), ref=(1, 0, 0), start=180 / n)]
    s.std(f"SB-{sd:g}x{ln}", f"Stud bolt {sd:.0f} x {ln}, ASTM A193 B7", lambda: stud(sd, ln), [q * Location((0, 0, (z_lo + z_hi - ln) / 2)) for q in ring], mat="A193")
    s.std(f"HN-{sd:g}", f"Heavy hex nut {sd:.0f}, ASTM A194 2H", lambda: P.heavy_nut(sd), [q * Location((0, 0, z_hi)) for q in ring] + [q * Location((0, 0, z_lo), (180, 0, 0)) for q in ring], mat="A193")


# ================================================================ accumulators
def accumulators(s: Sub, spots, z0, z_back, plate_y):
    """Bladder accumulators standing on z0 (oil port), clamped to a back plate at plate_y (behind them, toward +Y)."""
    d, ln = 229.0, 1560.0
    r, w = d / 2, 7.0
    dome = lambda q, a, b: rev([(a, 0), (a, q), (b, q), (b, 0)], radii={1: q - 0.05, 2: q - 0.05}, axis="z")
    shell = cut(dome(r, 0, ln), dome(r - w, w, ln - w), rod(60, 60).moved(Location((0, 0, -20))), rod(30, 60).moved(Location((0, 0, ln - 30))))
    locs = [Location((x, y, z0)) for x, y in spots]
    s.add("Accumulator shell", shell, locs, mat="42CrMo4", kind="buy", finish="blue", explode=(0, -500, 0), note="57 litres, filled with nitrogen above the oil. Feeds the bearings for three seconds while the standby pump starts.")
    q = r - w - 5
    bag = cut(dome(q, 300, ln - 31), dome(q - 3, 303, ln - 34))
    s.add("Accumulator bladder", bag, locs, mat="FKM", kind="buy", explode=(0, -500, 0))
    port_ = cut(fuse(rod(59.8, 70).moved(Location((0, 0, -42))), rod(92, 24).moved(Location((0, 0, -42)))), rod(36, 80).moved(Location((0, 0, -46))))
    s.add("Accumulator oil port", port_, locs, mat="42CrMo4", kind="buy", explode=(0, -500, 0))
    gas = fuse(rod(29.8, 52).moved(Location((0, 0, ln - 29))), rod(62, 60).moved(Location((0, 0, ln + 14))))
    s.add("Accumulator gas valve and cap", gas, locs, mat="A356", kind="buy", explode=(0, -500, 0))
    band = lambda: fuse(cut(rod(d + 8, 40), rod(d, 60).moved(Location((0, 0, -10))), box(-d, d, 0, d, -10, 60)), *[box(k * (r + 4) - (4 if k > 0 else 0), k * (r + 4) + (0 if k > 0 else 4), 0, plate_y - spots[0][1], 0, 40) for k in (-1, 1)])
    s.add("Accumulator clamp band", band(), [q * Location((0, 0, z)) for q in locs for z in (330, 1180)], mat="A36", note="Rubber lined strap welded to the back plate.")
    return z0 - 42


# ================================================================ gauges
def gauge_parts():
    """Dial gauge 100 mm. Dial faces +X with its middle at the origin, connection straight down to z = -95."""
    case = cut(along_x(rod(108, 44)).moved(Location((-44, 0, 0))), along_x(rod(98, 20)).moved(Location((-14, 0, 0))))
    bezel = along_x(tube(116, 96, 8))
    dial = along_x(rod(97.8, 2)).moved(Location((-13, 0, 0)))
    ticks = [box(-11, -10.4, 34, 44, -0.9, 0.9).moved(Location((0, 0, 0), (a, 0, 0))) for a in range(-45, 226, 30)]
    hand = fuse(box(-9, -8.2, -8, 38, -1.4, 1.4), along_x(rod(9, 3)).moved(Location((-11, 0, 0))))
    hand = hand.moved(Location((0, 0, 0), (120, 0, 0)))
    glass = along_x(rod(95.8, 3)).moved(Location((3, 0, 0)))
    stem = cut(fuse(rod(20, 48).moved(Location((-24, 0, -100))), _hex(22, 14).moved(Location((-24, 0, -76)))), along_x(rod(108.1, 80)).moved(Location((-60, 0, 0))))
    return [("case", case, "304L"), ("bezel", bezel, "304L"), ("dial", dial, "PANEL"), ("scale marks", Compound(ticks), "PCB"), ("hand", hand, "PCB"), ("glass", glass, "GLASS"), ("stem", stem, "316L")]


def add_gauges(s: Sub, locs, note=""):
    for nm, q, mat in gauge_parts():
        s.std(f"PI-{nm.split()[0]}", f"Dial gauge 100 mm: {nm}", lambda q=q: q, locs, mat=mat, kind="buy", note=note)


def root_valve_parts():
    """Instrument valve 1/2 inch: threaded on at z = 0, tube fitting at z = 78, handle to +X."""
    body = cut(fuse(rod(OD[0.5], 14), _hex(32, 44).moved(Location((0, 0, 14))), rod(24, 20).moved(Location((0, 0, 58)))), rod(12.0, 90).moved(Location((0, 0, -1))))
    stem = fuse(along_x(rod(12, 34)).moved(Location((13, 0, 36))), along_x(rod(8, 20)).moved(Location((44, 0, 36))), box(58, 64, -26, 26, 31, 41))
    return [("body", body, "316L"), ("stem and handle", cut(stem, _hex(32.1, 60).moved(Location((0, 0, 0)))), "316L")]


def add_root_valves(s: Sub, locs):
    for nm, q, mat in root_valve_parts():
        s.std(f"IV-{nm.split()[0]}", f"Instrument valve 1/2 inch: {nm}", lambda q=q: q, locs, mat=mat, kind="buy", note="Shuts off one instrument so it can be changed while the plant runs.")


def level_gauge(s: Sub, x, y, z0, z1, d=(-1, 0, 0), reach=90.0):
    """Magnetic level gauge beside a vessel between two side connections at z0 and z1; the flag strip faces direction d."""
    loc = Location(Plane(origin=(x, y, 0), x_dir=d, z_dir=(0, 0, 1)))
    ch = fuse(rod(60.3, z1 - z0 + 190).moved(Location((0, 0, z0 - 110))), rod(100, 16).moved(Location((0, 0, z0 - 110))), rod(100, 16).moved(Location((0, 0, z0 - 92))))
    s.add("Level gauge chamber", ch, loc, mat="316L", kind="buy", note="A float with a magnet rides inside. It turns the coloured flags outside, so nothing can leak at a glass.")
    strip = box(30.2, 46, -17, 17, z0 - 40, z1 + 40)
    s.add("Level gauge flag strip", strip, loc, mat="A356", kind="buy")
    return loc


# ================================================================ return pot
def return_pot(s: Sub, x, y, z_in, z_out):
    """Vertical pot between the drain header (z_in) and the tank return (z_out), standing on the ground. Returns the top nozzle face height."""
    od, w = OD[16], 9.53
    r = od / 2
    z_b, z_s = 330.0, 1290.0
    at = Location((x, y, 0))
    ty = lambda d, z: along_y(rod(d, r + 10)).moved(Location((0, 0, z)))
    shell = cut(tube(od, od - 2 * w, z_s - z_b).moved(Location((0, 0, z_b))), ty(OD[12] - 2 * WALL["10S"][12], z_in), ty(OD[8] - 2 * WALL["10S"][8], z_out),
                *[along_ny(rod(20.9, r + 10)).moved(Location((0, 0, z))) for z in (420.0, 860.0)])
    ring = circle(12, 236, origin=(0, 0, z_s), axis=(0, 0, 1), ref=(1, 0, 0), start=15)
    flg = holes(tube(520, od, 30).moved(Location((0, 0, z_s - 30))), ring, 22, 40)
    s.add("Return pot", Compound([shell, flg, cap_down(od, w).moved(Location((0, 0, z_b)))]), at, mat="316L",
          note="Breaks the fall of the returning oil and lets air out before it enters the tank below the oil level.")
    skirt = cut(tube(od + 16, od, 330).moved(Location((0, 0, 16))), *[along_x(rod(90, 2 * od)).moved(Location((-od, 0, 180), (0, 0, a))) if a == 0 else rod(90, 2 * od).moved(Location((0, 0, 180), (90, 0, 0)) * Location((0, 0, -od))) for a in (0, 90)])
    feet = circle(4, 250, origin=(0, 0, 16), axis=(0, 0, 1), ref=(1, 0, 0), start=45)
    base = holes(tube(570, 360, 16), feet, 18, 20)
    s.add("Return pot skirt", Compound([skirt, base]), at, mat="A36", finish="green")
    P.anchors(s, 16, [at * q * Location((0, 0, 0)) for q in feet], embed=120)
    dip = 470.0
    cover = holes(cut(rod(520, 28).moved(Location((0, 0, z_s + 3))), rod(OD[4] + 1, 60).moved(Location((0, 0, z_s - 10)))), [q * Location((0, 0, 31)) for q in ring], 22, 40)
    s.add("Return pot cover", cover, at, mat="A572-50", finish="green", explode=(0, 0, 500))
    s.add("Return pot cover gasket", tube(448, od + 2, 3).moved(Location((0, 0, z_s))), at, mat="FKM", explode=(0, 0, 400))
    bolts(s, 20, [at * q * Location((0, 0, 31)) for q in ring], grip=61, explode=(0, 0, 600))
    zt = z_s + 31 + 40
    s.add("Spill dip pipe NPS 4", tube(OD[4], OD[4] - 2 * WALL["40"][4], zt - dip).moved(Location((0, 0, dip))), at, mat="A106B", finish="green", explode=(0, 0, 500), note="Ends below the oil level so the spilled oil does not splash and foam.")
    it = s.std("FLG-4-150-40-A105", "Weld neck flange NPS 4 Class 150, ASME B16.5", lambda: flange(4), at * Location((0, 0, zt + flange_len(4))), mat="A105")
    # level gauge on the walkway side
    g = Location((x, y - r - 105, 0))
    level_gauge(s, x, y - r - 105, 420.0, 860.0, (0, -1, 0))
    conn = [cut(along_y(tube(26.7, 20.9, 105 - 26)).moved(Location((0, 27, z))), rod(60.4, 2000), rod(od, 2000).moved(Location((0, r + 105, 0)))) for z in (420.0, 860.0)]
    s.add("Level gauge connection", Compound(conn), g, mat="316L")
    return zt + flange_len(4)


def sight_port(s: Sub, locs):
    """Bull's eye window on the open end of an NPS 4 stub. locs: pipe ends, +Z outward."""
    ring = circle(8, 72, axis=(0, 0, 1), ref=(1, 0, 0), start=22.5)
    seat = holes(cut(tube(172, OD[4] - 2 * WALL["10S"][4], 24), rod(126, 14).moved(Location((0, 0, 12)))), [q * Location((0, 0, 24)) for q in ring], 10, 18)
    s.add("Sight port frame", seat, locs, mat="316L", note="Window into the drain header just after the gearbox, one to look through and one for a lamp.")
    s.add("Sight port glass", rod(125, 15).moved(Location((0, 0, 12))), locs, mat="GLASS", kind="buy", spec="Tempered borosilicate, DIN 7080")
    cover = holes(cut(tube(172, 96, 14).moved(Location((0, 0, 24.5))), rod(126.5, 4).moved(Location((0, 0, 23.5)))), [q * Location((0, 0, 38.5)) for q in ring], 11, 20)
    s.add("Sight port cover ring", cover, locs, mat="316L")
    bolts(s, 10, [p * q * Location((0, 0, 38.5)) for p in locs for q in ring], nut=False, L=30, grade="A2-70", washers=False)


def junction_box(s: Sub, loc, name, note, w=300.0, h=400.0, d=160.0):
    """Stainless box with cable glands below. loc: middle of its back, +Y into the wall or post, Z up."""
    lid = box(-w / 2 + 8, w / 2 - 8, -d - 6, -d, -h / 2 + 8, h / 2 - 8)
    s.add(name, fuse(box(-w / 2, w / 2, -d, 0, -h / 2, h / 2), lid), loc, mat="304L", kind="buy", mass=14.0, note=note)
    g = fuse(rod(26, 34).moved(Location((0, 0, -h / 2 - 34))), _hex(32, 12).moved(Location((0, 0, -h / 2 - 14))))
    s.add("Cable gland M25", g, [loc * Location((x, -d / 2, 0)) for x in np.linspace(-w / 2 + 45, w / 2 - 45, 5)], mat="A356", kind="buy")


# ================================================================ oil mist separator with its fan, standing on a flange that faces up
def mist_separator(s: Sub, face):
    """Coalescing separator and side channel blower. face: Location of the flange it stands on, +Z up. Returns the outlet face (point, direction)."""
    at = face * Location((0, 0, GASKET))
    od, w = OD[10], 6.35
    r = od / 2
    z0, z1 = 170.0, 900.0
    p4 = OD[4] - 2 * WALL["10S"][4]
    head = cap_down(od, w)
    bottom = cut(head, rod(OD[4], 200).moved(Location((0, 0, -150))))
    neck = tube(OD[4], p4, z0 - r / 2 + 9 - flange_len(4)).moved(Location((0, 0, flange_len(4))))
    ring = circle(12, 182, origin=(0, 0, z1 + 25), axis=(0, 0, 1), ref=(1, 0, 0), start=15)
    flg = holes(tube(405, od, 25).moved(Location((0, 0, z1))), ring, 18, 30)
    seat = tube(od - 2 * w, 120, 10).moved(Location((0, 0, z0 + 45)))
    s.add("Oil mist separator, body", Compound([tube(od, od - 2 * w, z1 + 25 - z0).moved(Location((0, 0, z0))), bottom.moved(Location((0, 0, z0))), neck, flg, seat]), at, mat="316L", kind="buy",
          note="Air from the tank and bearing housings leaves through here. The fibre element catches the oil mist, which runs straight back into the tank.")
    s.std("FLG-4-150-10S-F316L", "Weld neck flange NPS 4 Class 150, ASME B16.5", lambda: flange(4, 150, "10S"), at * Location((0, 0, 0), (180, 0, 0)), mat="F316L")
    el = tube(200, 110, 560).moved(Location((0, 0, z0 + 67)))
    s.add("Oil mist separator, element", el, at, mat="FILTER", kind="buy", explode=(0, 0, 700), spec="Borosilicate glass fibre coalescer")
    s.add("Oil mist separator, element caps", Compound([tube(214, 100, 12).moved(Location((0, 0, z0 + 55))), rod(214, 12).moved(Location((0, 0, z0 + 627)))]), at, mat="304L", kind="buy", explode=(0, 0, 700))
    cover = holes(cut(rod(405, 22).moved(Location((0, 0, z1 + 28))), rod(80, 60).moved(Location((0, 0, z1 + 10)))), [q * Location((0, 0, 25)) for q in ring], 18, 30)
    s.add("Oil mist separator, cover", cover, at, mat="304L", kind="buy", explode=(0, 0, 900))
    s.add("Oil mist separator, cover gasket", tube(345, od + 2, 3).moved(Location((0, 0, z1 + 25))), at, mat="FKM", kind="buy", explode=(0, 0, 850))
    bolts(s, 16, [at * q * Location((0, 0, 25)) for q in ring], grip=50, explode=(0, 0, 1000))
    # blower
    zb = z1 + 50
    house = fuse(tube(90, 72, 40).moved(Location((0, 0, zb))), rod(330, 118).moved(Location((0, 0, zb + 40))), box(0, 232 - 25, -143, -67, zb + 61, zb + 137),
                 along_x(_flg(3, face_z=232)).moved(Location((0, -105, zb + 99))))
    house = cut(house, rod(72, 100).moved(Location((0, 0, zb - 1))), along_x(rod(76, 160)).moved(Location((74, -105, zb + 99))))
    legs = [cut(rod(26, 40).moved(q * Location((0, 0, -zb - 0)) * Location((0, 0, zb))), rod(1, 1)) for q in circle(3, 125, origin=(0, 0, zb), axis=(0, 0, 1), ref=(1, 0, 0), start=20)]
    s.add("Mist fan housing", fuse(house, *legs), at, mat="A356", kind="buy", note="Pulls a slight vacuum on the tank and drains, so oil mist is drawn in at the shaft seals and never blows out.", explode=(0, 0, 1200))
    zm = zb + 158
    fins = [box(76, 90, -1.5, 1.5, zm + 24, zm + 180).moved(Location((0, 0, 0), (0, 0, i * 15))) for i in range(24)]
    mot = fuse(rod(200, 16).moved(Location((0, 0, zm))), rod(156, 190).moved(Location((0, 0, zm + 10))), *fins, box(-45, 45, 84, 140, zm + 60, zm + 150))
    s.add("Mist fan motor", mot, at, mat="A356", finish="blue", kind="buy", mass=16.0, note="1.1 kW.", explode=(0, 0, 1400))
    s.add("Mist fan motor cowl", cut(rod(184, 66).moved(Location((0, 0, zm + 184))), rod(180, 64).moved(Location((0, 0, zm + 183)))), at, mat="PANEL", kind="buy", explode=(0, 0, 1450))
    out = frame_dir(at, (232, -105, zb + 99), (1, 0, 0))
    return out[0], out[1], FLANGE[150][3][1] + 1.6


def frame_dir(loc, p, d):
    """A local point and direction seen in global axes."""
    a, b = (loc * Location(p)).position, (loc * Location(tuple(x + 100 * y for x, y in zip(p, d)))).position
    return tuple(a), tuple((b - a).normalized())


def vent_cap(s: Sub, loc):
    """Weather cap on the end of the vent, NPS 3."""
    body = fuse(cut(rev([(-40, 62), (120, 62), (120, 64), (-40, 64)], axis="z"), rod(1, 1)), rev([(120, 0), (120, 64), (128, 64), (176, 4), (176, 0)], axis="z"))
    ribs = [box(OD[3] / 2, 62, -2, 2, -36, -6).moved(Location((0, 0, 0), (0, 0, i * 90))) for i in range(4)]
    s.add("Vent weather cap", fuse(body, *ribs), loc, mat="304L", kind="buy", note="Keeps rain and birds out. Discharges above the roof and the air intake.")


# ================================================================ tank fittings
def heaters(s: Sub, faces):
    """Heaters in dry pockets, each on a flange facing -Y. faces: flange face centres."""
    locs = [frame(f, (0, -1, 0), (1, 0, 0)) for f in faces]
    P0 = [q * Location((0, 0, GASKET)) for q in locs]
    pocket_l = 2900.0
    t = FLANGE[150][3][1] + 1.6
    fl = cut(P.blind_flange(3).moved(Location((0, 0, 0), (180, 0, 0))), rod(73.0, 80).moved(Location((0, 0, -20))))
    pocket = cut(rod(73.0, pocket_l + t).moved(Location((0, 0, -pocket_l))), rod(66.9, pocket_l + t).moved(Location((0, 0, -pocket_l + 4))))
    s.add("Tank heater flange", fl, P0, mat="F316L", kind="buy")
    s.add("Tank heater pocket", pocket, P0, mat="316L", kind="buy", note="A closed tube through the oil. The heater can be changed without draining the tank.", explode=(0, -2600, 0))
    core = Compound([rod(60, 82).moved(Location((0, 0, -pocket_l + 12 + i * 86))) for i in range(20)] + [rod(14, pocket_l - 12 + t - 20 * 86).moved(Location((0, 0, -pocket_l + 12 + 20 * 86)))])
    s.add("Tank heater core", core, P0, mat="CERAMIC", kind="buy", mass=9.0, note="6 kW wire on ceramic bobbins. It bends, so it can be pulled out in the narrow walkway. Off below the lowest oil level.", explode=(0, -5200, 0), tol=1.0)
    head = fuse(rod(116, 90).moved(Location((0, 0, t))), rod(142, 14).moved(Location((0, 0, t + 90))), along_x(rod(30, 95)).moved(Location((0, 0, t + 45))))
    s.add("Tank heater terminal head", cut(head, rod(60, 70).moved(Location((0, 0, t - 1)))), P0, mat="A356", kind="buy", explode=(0, -5200, 0))
    for q in locs:
        s.std("GKT-3-150", "Gasket NPS 3 Class 150", lambda: tube(FLANGE[150][3][2], OD[3] + 4, GASKET), q, mat="SPIRAL")
        _joint_studs(s, q, 3, -t, GASKET + t)


def level_instrument(s: Sub, face):
    """Float switches and level transmitter on one NPS 3 flange. face: Location with +Z up; oil levels are global heights."""
    t = FLANGE[150][3][1] + 1.6
    at = face * Location((0, 0, GASKET))
    z0 = at.position.Z
    fl = cut(P.blind_flange(3).moved(Location((0, 0, 0), (180, 0, 0))), *[rod(12, 80).moved(Location((0, y, -20))) for y in (-20, 22)])
    s.add("Level instrument flange", fl, at, mat="F316L", kind="buy")
    rods = Compound([rod(12, z0 + t - 245.0 + 40).moved(Location((0, y, 245.0 - z0))) for y in (-20, 22)])
    s.add("Level instrument stems", rods, at, mat="316L", kind="buy", explode=(0, 0, 1200), note="One carries float switches, the other is a radar probe that gives a steady reading.")
    fz = [470.0, 520.0, 695.0]
    s.add("Level switch float", tube(28, 12.4, 38), [at * Location((0, -20, z - z0 - 19)) for z in fz], mat="316L", kind="buy", explode=(0, 0, 1200),
          note="Three floats: high level, low level alarm, and lowest level, which also cuts the heaters.")
    s.add("Level instrument head", cut(fuse(box(-45, 45, -70, 70, t + 38, t + 140), box(-49, 49, -74, 74, t + 140, t + 150)), rod(12, 60).moved(Location((0, -20, t))), rod(12, 60).moved(Location((0, 22, t)))), at, mat="A356", kind="buy", explode=(0, 0, 1300))
    s.std("GKT-3-150", "Gasket NPS 3 Class 150", lambda: tube(FLANGE[150][3][2], OD[3] + 4, GASKET), face, mat="SPIRAL")
    _joint_studs(s, face, 3, -t, GASKET + t)


def camlock(s: Sub, loc, note):
    """Quick coupling with a cap on an NPS 2 pipe end; +Z out of the pipe."""
    a = cut(fuse(rod(63, 46), rod(OD[2], 12).moved(Location((0, 0, -0.0)))), rod(48, 60).moved(Location((0, 0, -4))))
    s.add("Hose coupling 2 inch", a, loc, mat="316L", kind="buy", note=note)
    cap = cut(rod(78, 52).moved(Location((0, 0, 10))), rod(63.2, 36.2).moved(Location((0, 0, 9.8))))
    arms = [box(39, 47, -8, 8, 14, 74).moved(Location((0, 0, 0), (0, 0, k))) for k in (0, 180)]
    s.add("Hose coupling cap", fuse(cap, *arms), loc, mat="316L", kind="buy")


# ================================================================ gauge board
def gauge_board(s: Sub, x, y0, y1, z0, z1, floor, labels):
    """Upright panel facing -X with its front at x. Returns the gauge connection points (behind the panel)."""
    n = len(labels)
    spots = [(y0 + (y1 - y0) * (i + 0.5) / n, z0 + (z1 - z0) * 0.6) for i in range(n)]
    o = Wire.make_polygon([(x, y0, z0), (x, y1, z0), (x, y1, z1), (x, y0, z1)], close=True)
    sheet = Solid.extrude(Face(o, [Wire.make_circle(54.6, Plane((x, y, z), x_dir=(0, 1, 0), z_dir=(1, 0, 0))) for y, z in spots]), Vector(3, 0, 0))
    lips = [box(x + 3, x + 33, y0, y0 + 3, z0, z1), box(x + 3, x + 33, y1 - 3, y1, z0, z1), box(x + 3, x + 33, y0 + 3, y1 - 3, z0, z0 + 3), box(x + 3, x + 33, y0 + 3, y1 - 3, z1 - 3, z1)]
    sheet = cut(fuse(sheet, *lips), *[rod(14, 20).moved(Location((x + 24, y, z0 - 5))) for y, z in spots])
    s.add("Gauge board", sheet, mat="PANEL", spec="3 mm sheet steel, painted, edges folded")
    yp = (y0 + (y1 - y0) / n, y1 - (y1 - y0) / n + 7.0)
    s.add("Gauge board post 50 x 50 x 4", hss(50, 50, 4.0, z1 - 30 - floor), [Location((x + 95, y, floor)) for y in yp], mat="A500C")
    s.add("Gauge board bracket", box(33, 70, -20, 20, 0, 6), [Location((x, y, z)) for y in yp for z in (z0 + 3, z1 - 40)], mat="A36")
    s.add("Gauge board bracket lip", box(27, 33, -20, 20, 0, 40), [Location((x, y, z)) for y in yp for z in (z0 + 3, z1 - 43)], mat="A36")
    add_gauges(s, [Location((x, y, z), (0, 0, 180)) for y, z in spots], "Reads oil pressure at the point named on the label below it.")
    s.add("Gauge label", box(-1.5, 0, -42, 42, -11, 11), [Location((x, y, z - 78)) for y, z in spots], mat="PANEL", finish="white", note="; ".join(labels))
    return [(x + 24, y, z - 100) for y, z in spots]


