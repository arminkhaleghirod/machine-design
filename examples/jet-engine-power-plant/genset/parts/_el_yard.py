"""Outdoor electrical work: generator cables, auxiliary transformer, cable trays and drop racks, earthing, area lights.

Trays leave the house through the wall facing the generator and split. The west route crosses behind the exciter (high enough
to slide the generator rotor out underneath) and runs outside the oil and start modules. The east route passes the cooler and the
carbon dioxide rack, crosses aft of the exhaust stack outside the water module, and comes back past the water and fuel modules.
The two routes stop on either side of layout.ENGINE_EXIT, where the engine rolls out toward -Y. The build measures that distance.
"""
from __future__ import annotations

from .. import layout as L
from ..calc import steelwork as W
from ..kit import _hex, _single
from . import _el_cubicle as CU, _el_gear as GE, _el_house as HO, _el_rooms as RO
from ._el_common import *

W_T, R_T = 457.0, 533.0                              # tray width inside and bend radius on the centre line
ZT = HO.Z_CTRL                                       # rung tops of the main trays
Y_MAIN = 3930.0                                      # far enough out that the first joint is clear of the house wall
X_SLAB = max(W.SLAB[0][1], 11000.0)                   # aft edge of the slab, being extended for the water module
X_AFT = L.M_WATER[0][1] + 300.0                       # crossing behind the stack, just outside the water module
X_W1, X_E1 = 1500.0, L.M_FUEL[0][0] + 600.0           # where the two trays stop, either side of the engine removal path
X_R3, X_R7, X_R8 = 1275.0, L.M_WATER[0][0] + 1400.0, L.M_FUEL[0][0] + 1050.0       # drop racks: start module, water, fuel
WEST = [(HO.X_CTRL[0], RO.TRAY_Y0), (HO.X_CTRL[0], Y_MAIN), (-7250.0, Y_MAIN), (-7250.0, -4810.0), (X_W1, -4810.0)]
EAST = [(HO.X_CTRL[1], RO.TRAY_Y0), (HO.X_CTRL[1], Y_MAIN), (X_AFT, Y_MAIN), (X_AFT, -4800.0), (X_E1, -4800.0)]
LIFT = 27.0                                          # height the branch cables ride above the tray, over the ones going straight on
X_TEE, Y_BRANCH = 1650.0, 3000.0                     # branch to the baseplate between two steel columns
E_UP = (0, 0, 700)


# ================================================================ generator cables
def generator_cables(s: Sub):
    s.say("Pulling the generator cables: two per phase, laid in triangles so their magnetic fields nearly cancel.")
    d, r = C.CABLE["od"], C.CABLE["bend"]
    zb = HO.Z_MV
    zt = zb + 48.0 * math.sin(math.radians(60))
    xt, rc = GE.XC["S0"], 860.0
    yc = 3500.0 + rc
    xs = xt - rc
    paths = []
    for (p, g, x, y), (_, _, x2, y2) in zip(CU.cable_ends(), GE.cable_ends()):
        z = zt if p == 0 else zb
        rb = yc - y
        assert abs(xs + rb - x2) < 0.6, (p, g, xs + rb, x2)
        pts = [(x, y, CU.Z_LUG + 82 + 360), (x, y, z), (x2, y, z), (x2, y2, z), (x2, y2, GE.ZLUG + 82 + 360)]
        c = cable(pts, d, [r, rb, r])
        paths.append(c)
        RUNS.setdefault("Generator cable", []).append(round(c.run + 0.36, 2))
        s.add(f"Generator cable, phase {'ABC'[p]}, set {g + 1}", c, mat="MV-CABLE", kind="buy", note="750 kcmil copper, 15 kV. The bends are 560 mm radius, twelve times the cable's thickness.")
    # tray under them
    rt = zb - 24.0
    x0 = -2800.0
    cleats = lambda: [q * at(0, sg * (24 + 28 + 13), 5) for q in cq for sg in (-1, 1)]
    s1 = tray_run(xs - TAN - x0, first=60.0)
    s2 = HO.HY0 - 12 - yc - TAN
    q1, q2, q3 = at(x0, 3500, rt), at(xs - TAN, 3500, rt), at(xt, yc + TAN, rt, rz=90)
    cq = [at(x0 + 60 + 229 * k, y, rt) for k in (0, 1) for y in CU.GROUPS]
    for i in (2, 5, 8):                                                    # not over the long bracket, where the nuts would touch it
        a = math.radians(90 * (i + 0.5) / 9)
        cq += [at(xs + (yc - y) * math.sin(a), yc - (yc - y) * math.cos(a), rt, rz=math.degrees(a)) for y in CU.GROUPS]
    drill = lambda sh, q: Compound(children=[_single(p.cut(*[Solid.make_cylinder(4.5, 60).moved(q.inverse() * w * at(z=-40)) for w in cleats()])) for p in sh.solids()])
    s.add("Power cable tray, straight, 457 mm", drill(s1, q1), q1, mat="GALV", kind="buy", note="Ladder tray, 3.4 m above ground.")
    s.add("Power cable tray, bend", drill(tray_bend(W_T, rc, 90.0, 9), q2), q2, mat="GALV", kind="buy")
    s.add("Power cable tray, wall piece", tray_run(s2, first=s2 / 2), q3, mat="GALV", kind="buy")
    for q in (q2, q3):
        tray_joint(s, q)
    many(s, "EL-CLEAT-46", "Trefoil cable cleat, aluminium", lambda: trefoil_cleat(d), cq, mat="6061", kind="buy", note="Holds three cables together. In a short circuit they try to fly apart with over a tonne of force per metre.")
    bolts(s, 8, cleats(), grip=25, L=45, washers=False)
    cv = [("straight", cover_run(xs - TAN - x0), q1), ("bend", cover_bend(W_T, rc), q2), ("wall piece", cover_run(s2), q3)]
    for nm, sh, q in cv:
        s.add(f"Power tray cover, {nm}", sh, q * at(0, 0, 45), mat="GALV", kind="buy", cover=True, explode=E_UP, note="Sun shield, raised 45 mm so air can pass.")
    cover_fix(s, [*[q1 * at(x) for x in cover_spots(xs - TAN - x0)], q2 * at(35.0), q3 * at(-35.0), q3 * at(s2 / 2)], up=45.0)
    # supports: a long bracket and a pair of short ones, all on the house wall
    h = rt - 25
    ln = HO.HY0 - 3225.0
    xl = HO.LB_X
    arm = fuse(hss(102, 102, 6.4, ln - 8).moved(Location(Plane(origin=(xl, HO.HY0 - 8, h - 51), x_dir=(1, 0, 0), z_dir=(0, -1, 0)))), box(xl - 75, xl + 75, HO.HY0 - 8, HO.HY0, h - 230, h + 190),
               extrude_poly([(0, h - 102), (0, h - 222), (-12, h - 222), (-330, h - 112), (-330, h - 102)], 10.0).moved(Location(Plane(origin=(xl - 5, HO.HY0 - 8, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0)))),
               extrude_poly([(0, h), (0, h + 180), (-12, h + 180), (-240, h + 10), (-240, h)], 10.0).moved(Location(Plane(origin=(xl - 5, HO.HY0 - 8, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0)))),
               box(xl - 51, xl + 51, HO.HY0 - ln - 5, HO.HY0 - ln, h - 102, h))
    s.add("Long bracket, start of the power tray", _single(holes(arm, [frame((xl + dx, HO.HY0 - 8, h + dz), (0, -1, 0)) for dx in (-50, 50) for dz in (-200, 160)], 13.5, 9)), mat="HDG",
          note="Carried by the house wall, so the floor beside the cubicle stays free for its truck.")
    webs = []
    for x in HO.PB_X:                                                      # two triangular plates, two channels welded across
        webs.append(fuse(extrude_poly([(0, 0), (-330, 0), (-330, -50), (-60, -340), (0, -340)], 10.0).moved(Location(Plane(origin=(x - 5, HO.HY0, HO.PB_H), x_dir=(0, 1, 0), z_dir=(1, 0, 0)))),
                         holes(box(x - 50, x + 50, HO.HY0 - 8, HO.HY0, HO.PB_H - 360, HO.PB_H), [frame((x + dx, HO.HY0 - 8, HO.PB_H + dz), (0, -1, 0)) for dx in (-32, 32) for dz in (-330, -30)], 13.5, 9)))
    rails = [strut(600.0).moved(at(xt - 300, yy, h, rx=180)) for yy in (HO.HY0 - 270, HO.HY0 - 90)]
    s.add("Power tray wall bracket", _single(fuse(*webs, *rails)), mat="HDG", note="Bolted through the house wall to plates on the inside.")
    tray_clips(s, [at(xt, yy, h, rz=90) for yy in (HO.HY0 - 270, HO.HY0 - 90)])
    for sg in (-1, 1):                                                     # over the long bracket the tray is already turning
        rr = rc - sg * (W_T / 2 + 26.0)
        many(s, "EL-CLIP", "Tray hold-down clip", hold_down, at(xs, yc, h, rz=math.degrees(math.asin((-2060.0 - xs) / rr))) * at(0, -rr, 0, rz=0 if sg < 0 else 180), mat="GALV", kind="buy")
    return paths


def anchors_4(s, pts, d=16, a=105.0, seat=45.0):
    CU.anchors(s, d, [(x + i * a, y + j * a) for x, y in pts for i in (-1, 1) for j in (-1, 1)], seat)
    many(s, "EL-GROUT-280", "Post grout pad", lambda: cut(box(-150, 150, -150, 150, 0, 25), *[cyl(18, 40, "z", i * a, j * a, -5) for i in (-1, 1) for j in (-1, 1)]), [at(x, y, 0) for x, y in pts], mat="GROUT", kind="make") if seat == 45.0 else None


# ================================================================ main trays
class Route:
    """A level tray route: sections, bends, rung positions and the cables laid in it."""

    def __init__(self, corners, z):
        self.c, self.z = [np.array(p, float) for p in corners], z
        self.turn = turns(corners)
        self.runs, self.bends = [], []
        n = len(self.c)
        for i in range(n - 1):
            a, b = self.c[i], self.c[i + 1]
            ln = float(np.linalg.norm(b - a))
            u = (b - a) / ln
            s0, s1 = (R_T + TAN if i else 0.0), ln - (R_T + TAN if i < n - 2 else 0.0)
            self.runs.append((i, a, u, s0, s1))
            if i < n - 2:
                self.bends.append((b - u * (R_T + TAN), u, self.turn[i]))
        self.gaps = []                                                    # cut-outs (leg, from, to) where a tee sits

    def chain(self, x, y):
        """Distance along the tray to the point nearest (x, y), bends cut short as built."""
        best = min(((abs((np.array([x, y]) - a) @ np.array([-u[1], u[0]])), i, float((np.array([x, y]) - a) @ u)) for i, a, u, _, _ in self.runs if -1 < (np.array([x, y]) - a) @ u < np.linalg.norm(self.c[i + 1] - self.c[i]) + 1))
        _, i, d = best
        return sum(float(np.linalg.norm(self.c[k + 1] - self.c[k])) - (2 - math.pi / 2) * R_T for k in range(i)) + d

    def loc(self, i, d, off=0.0, dz=0.0):
        _, a, u, _, _ = self.runs[i]
        p = a + u * d + np.array([-u[1], u[0]]) * off
        return at(float(p[0]), float(p[1]), self.z + dz, rz=math.degrees(math.atan2(u[1], u[0])))

    def sections(self, step=3000.0):
        """(leg, start, length) of every straight piece."""
        out = []
        for i, a, u, s0, s1 in self.runs:
            cuts = [(g0, g1) for k, g0, g1 in self.gaps if k == i]
            p = s0
            for g0, g1 in [*cuts, (s1, s1)]:
                while g0 - p > 1.0:
                    ln = min(step, g0 - p)
                    if 0 < g0 - p - ln < 500:
                        ln = g0 - p if g0 - p <= step + 400 else step - 600
                    out.append((i, p, ln))
                    p += ln
                p = g1
        return out

    def rung_before(self, i, d):
        """Position of the last rung before distance d on leg i."""
        for k, p, ln in self.sections():
            if k == i and p <= d <= p + ln:
                f = min(RUNG / 2, ln / 2)
                n = math.floor((d - p - f) / RUNG)
                return p + f + max(0, n) * RUNG
        raise ValueError(f"no tray at {i}, {d}")


def lay(s: Sub, rt: Route, name, end_cap=True, joint_first=True):
    lens = {}
    for i, p, ln in rt.sections():
        lens.setdefault(round(ln, 1), []).append(rt.loc(i, p))
    for ln, q in lens.items():
        split = len(rung_xs(ln)) > 1                                      # too short a piece cannot carry a divider
        tag, dv = (name[0].upper() + "-", rt.div) if split else ("", None)
        many(s, f"EL-TRAY-{tag}{ln:.0f}", f"Ladder tray 457 x 100 mm, {ln:.0f} long", lambda ln=ln, dv=dv: tray_run(ln, div=dv), q, mat="GALV", kind="buy", note="Hot dip galvanised. A steel strip down the inside keeps motor cables away from signal cables.")
        many(s, f"EL-COVER-{ln:.0f}", f"Tray cover, {ln:.0f} long", lambda ln=ln: cover_run(ln), [w for w in q if w.position.Y < HO.HY0], mat="GALV", kind="buy", cover=True, explode=E_UP)
        if split:
            many(s, f"EL-DIV-{ln:.0f}", f"Cable divider, {ln:.0f} long", lambda ln=ln: tray_divider(ln), [w * at(0, rt.div, 0) for w in q], mat="GALV", kind="buy")
            many(s, "EL-DIV-SCREW", "Divider screw 4.8 x 13, self drilling", divider_screw, [w * at(x, rt.div - 9.5, 1.5) for w in q for x in screw_xs(ln)], mat="A2-70", kind="std")
    for p, u, t in rt.bends:
        q = at(float(p[0]), float(p[1]), rt.z, rz=math.degrees(math.atan2(u[1], u[0])))
        nm = "left" if t > 0 else "right"
        many(s, f"EL-TRAY-BEND-{nm}", f"Ladder tray bend 90 degrees, {nm} hand", lambda t=t: tray_bend(W_T, R_T) if t > 0 else mirror_y(tray_bend(W_T, R_T)), q, mat="GALV", kind="buy")
        many(s, f"EL-COVER-BEND-{nm}", f"Tray bend cover, {nm} hand", lambda t=t: cover_bend(W_T, R_T) if t > 0 else mirror_y(cover_bend(W_T, R_T)), q, mat="GALV", kind="buy", cover=True, explode=E_UP)
    cover_fix(s, [w for i, p, ln in rt.sections() if rt.loc(i, p).position.Y < HO.HY0 for w in (rt.loc(i, p + x) for x in cover_spots(ln))]
              + [w for i in range(len(rt.bends)) for w in (rt.loc(i, float(np.linalg.norm(rt.c[i + 1] - rt.c[i])) - R_T - 35.0), rt.loc(i + 1, R_T + 35.0))])
    for i, p, ln in rt.sections():                                       # splice plates at the start of each piece and after the last before a bend
        if joint_first or p > 1:
            tray_joint(s, rt.loc(i, p))
        if any(abs(p + ln - s1) < 1 for k, _, _, _, s1 in rt.runs[:-1] if k == i) or any(k == i and abs(p + ln - g0) < 1 for k, g0, _ in rt.gaps):
            tray_joint(s, rt.loc(i, p + ln))


def mirror_y(sh):
    """Right hand version of a left hand fitting."""
    return sh.mirror(Plane.XZ)


def drop_radius(od):
    return min(RUNG - 32 - od / 2 - 8, 8 * od)


def tail(rt: Route, i, r, z_jog):
    """Points and radii from the tray down to a gland: straight down between two rungs, one sideways step, into the box."""
    rd = drop_radius(r["od"])
    p = rt.loc(i, r["gap"] + 18 + rd, r["d"]).position
    gx, gy = r["gl"]
    off = math.hypot(gx - p.X, gy - p.Y)
    rj = max(4.5 * r["od"], 70.0)
    run = max(100.0, off * 0.9)
    pts, rad = [(p.X, p.Y, rt.z + r["od"] / 2)], [rd]
    if off > 2:
        pts += [(p.X, p.Y, z_jog), (gx, gy, z_jog - run)]
        rad += [rj, rj]
    pts.append((gx, gy, r["top"]))
    return pts, rad


def route_name(r):
    return "W" if r["route"] == "west" else "E"


def lay_cables(s: Sub, rt: Route, rows, ends):
    """One swept cable per schedule row. ends[to] = (leg, tail builder)."""
    FIN = {"power": "black", "control": "blue"}
    for n, r in enumerate(rows):
        leg, make = ends[r["to"]]
        od, z = r["od"], rt.z + r["od"] / 2
        pts, rad = make(r)
        lvl = [tuple(map(float, p)) for p in rt.c[: leg + 1]]
        nxt = rt.c[leg] + rt.runs[leg][2] * 1000.0
        off = offset_path([*lvl, tuple(map(float, nxt))], r["d"], z)[: leg + 1]
        rr = [R_T - t * r["d"] for t in rt.turn[:leg]]
        if r["to"] == "base":                                               # climbs onto the other cables before turning off at the tee
            xh, up = X_TEE - 1500.0, LIFT
            off = [*off[:2], (xh, off[1][1], z), (xh + 350.0, off[1][1], z + up), (off[2][0], off[2][1], z + up)]
            rr = [rr[0], 900.0, 900.0, rr[1]]
        x0 = off[0][0]
        key = (r["route"], r["n"])
        if key in RO.motor_glands():
            y0, zs, ze = RO.motor_glands()[key][1], HO.ZFL + RO.MH + 3 - 35, HO.ZFL + RO.MH + 3 + 50
        else:
            y0, zs = RO.signal_glands()[key][1], HO.ZFL + 2100.0 + 3
            ze = zs + 45
            many(s, f"EL-GLAND-{od:.0f}-T", f"Cable gland for {od:.0f} mm cable", lambda od=od: gland_top(od), at(x0, y0, zs - 3), mat="BRONZE", kind="buy")
        rs = min(max(5.0 * od, 60.0), z - ze, 175.0)
        start = [(x0, y0, zs), (x0, y0, z)]
        full = [*start, *off[1:], *pts]
        try:
            c = cable(full, od, [rs, *rr, *rad])
        except ValueError as e:
            raise ValueError(f"{r['use']} ({r['to']}): {e}") from None
        RUNS.setdefault(r["use"], []).append(round(c.run, 2))
        s.add(f"Cable, {route_name(r)} {r['n'] + 1}: {r['use'][0].lower() + r['use'][1:] if not r['use'].startswith('NOx') else r['use']}", c, mat="LV-CABLE" if r["kind"] == "power" else "SIGNAL", kind="buy", finish=FIN[r["kind"]],
              note=f"{r['make']}, {od:.0f} mm across, control house to {WHERE[r['to']]}.")


WHERE = dict(booster="the isolators of the booster fans", exciter="the generator's exciter end", lube="the main oil module", engine_oil="the engine oil and start module", cooler="the oil cooler", base="the engine and gearbox side of the baseplate",
             water="the water module", fuel="the fuel module", co2="the carbon dioxide rack", xv110="the valve beside the stack column")


# ================================================================ drop racks
FRONTS = []                                            # middle of each box front on the ground, +Y the way the door faces, and the width: for the access check


def rack(s: Sub, name, q: Location, width, items, explode=(0, 0, 0)):
    """Free-standing frame for boxes. q: foot of the frame on the slab, +X along it, +Y the side the doors face.
    items: (label, kind, x, bottom z, w, h, d). Returns {label: placement of the box}."""
    h = 1950.0
    leg = lambda x: fuse(hss(50, 50, 4, h - 12).moved(at(x, -25, 12)), box(x - 75, x + 75, -100, 50, 0, 12))
    fr = [holes(leg(x), [at(x + i * 55, -25 + j * 55, 12) for i in (-1, 1) for j in (-1, 1)], 14, 14) for x in (-width / 2, width / 2)]
    s.add(f"Drop rack frame, {name}", Compound(children=fr), q, mat="HDG")
    CU_an = [q * at(x + i * 55, -25 + j * 55, 0) for x in (-width / 2, width / 2) for i in (-1, 1) for j in (-1, 1)]
    CU.anchors(s, 12, [(w.position.X, w.position.Y) for w in CU_an], 12.0)
    zs = sorted({round(z + dz, 1) for _, _, _, z, _, hh, _ in items for dz in (60, hh - 60)})
    keep = [zs[0]]
    for z in zs[1:]:
        if z - keep[-1] > 90:
            keep.append(z)
    many(s, f"EL-STRUT-{width + 50:.0f}", f"Framing channel 41 x 41 x {width + 50:.0f}", lambda: strut(width + 50.0), [q * Location(Plane(origin=(-width / 2 - 25, 0, z), x_dir=(1, 0, 0), z_dir=(0, 1, 0))) for z in keep], mat="GALV", kind="buy")
    out = {}
    for label, kind, x, z, w, hh, d in items:
        b = q * at(x, 41.3, z)
        FRONTS.append((f"{name}, box {label}", q * at(x, 41.3 + d, 0), float(w)))
        out[label] = (b, w, hh, d)
        key = f"{w:.0f}x{hh:.0f}x{d:.0f}"
        parts = enclosure(float(w), float(hh), float(d))
        nm = {"box": "Terminal box", "iso": "Motor isolator, lockable", "dc": "Direct current motor starter", "loc": "Local starter box"}[kind]
        many(s, f"EL-BOX-{kind}-{key}", f"{nm} {w:.0f} x {hh:.0f} x {d:.0f}, stainless", lambda p=parts: p[0], b, mat="304L", kind="buy", note="Weatherproof, stainless. Field cables enter from below.")
        many(s, f"EL-BOX-{kind}-{key}-D", f"{nm} door {w:.0f} x {hh:.0f}", lambda p=parts: p[1], b, mat="304L", kind="buy", explode=explode)
        many(s, f"EL-BOX-{key}-P", f"Mounting plate for {w:.0f} x {hh:.0f} box", lambda p=parts: p[2], b, mat="GALV", kind="buy")
        if kind == "box":
            many(s, f"EL-BOX-{key}-R", f"Terminal rails, {w:.0f} x {hh:.0f} box", lambda p=parts: p[3], b, mat="GALV", kind="buy")
            many(s, f"EL-BOX-{key}-T", f"Terminals, {w:.0f} x {hh:.0f} box", lambda p=parts: p[4], b, mat="BLACKBOX", kind="buy", finish="grey")
        else:
            bw, bh = max(60, min(w - 110, 220)), max(100, min(hh - 160, 380))
            many(s, f"EL-SW-{kind}-{bw:.0f}x{bh:.0f}", {"iso": "Isolating switch", "dc": "Starter with resistor steps", "loc": "Isolating switch and contactors"}[kind], lambda bw=bw, bh=bh, d=d: box(-bw / 2, bw / 2, 18.5, min(d - 40, 120), -bh / 2, bh / 2), b * at(0, 0, hh / 2), mat="BLACKBOX", kind="buy")
            many(s, "EL-ISO-HANDLE", "Isolator handle, red on yellow", lambda: fuse(rod(64, 14), box(-8, 8, -34, 34, 14, 34)), b * frame((0, d, hh / 2 + 20), (0, 1, 0), (1, 0, 0)), mat="BLACKBOX", kind="buy", finish="red", explode=explode)
        n = max(1, int(w // 130))
        many(s, "EL-GLAND-F", "Field cable gland, plugged", lambda: fuse(_hexnut(30, 14), rod(20, 24)), [b * at((k - (n - 1) / 2) * 90, d / 2, 0, rx=180) for k in range(n)], mat="BRONZE", kind="buy")
    return out


@cached
def _hexnut(af, h):
    return _hex(af, h)


def put_gland(s, b, od, x):
    """Gland on top of a box, x along the box from its middle. Returns ((X, Y), top height)."""
    q, w, hh, d = b
    lim = w / 2 - od * 0.82 - 8
    g = q * at(max(-lim, min(lim, x)), d / 2, hh)
    many(s, f"EL-GLAND-{od:.0f}-T", f"Cable gland for {od:.0f} mm cable", lambda od=od: gland_top(od), g, mat="BRONZE", kind="buy")
    return (g.position.X, g.position.Y), g.position.Z


@cached
def gland_top(d):
    """Gland standing on a box, no thread below: the box wall is not drilled in the model."""
    s = d * 1.42
    return cut(fuse(_hex(s, 12), rod(s * 0.93, 20), _hex(s * 0.96, 16).moved(at(z=18))), rod(d + 0.3, 60).moved(at(z=-5)))


def trays(s: Sub):
    s.say("Running the cable trays round both ends of the machine, 3 m up, so people can walk under them.")
    west, east = Route(WEST, ZT), Route(EAST, ZT)
    a = W_T / 2 + 305.0 + TAN
    s_tee = X_TEE - EAST[1][0]
    east.gaps = [(1, s_tee - a, s_tee + a)]
    rw, west.div = assign("west")
    re_, east.div = assign("east")
    for rows in (rw, re_):
        for n, r in enumerate(rows):
            r["n"] = n
    lay(s, west, "west", joint_first=False)
    lay(s, east, "east", joint_first=False)
    # tee and branch to the baseplate
    many(s, "EL-TRAY-TEE", "Ladder tray tee", lambda: tray_tee(W_T, 305.0), at(X_TEE, Y_MAIN, ZT), mat="GALV", kind="buy")
    many(s, "EL-COVER-TEE", "Tray tee cover", lambda: cover_tee(W_T, 305.0), at(X_TEE, Y_MAIN, ZT), mat="GALV", kind="buy", cover=True, explode=E_UP)
    cover_fix(s, [at(X_TEE - a + 35, Y_MAIN, ZT), at(X_TEE + a - 35, Y_MAIN, ZT), at(X_TEE, Y_MAIN - a + 35, ZT, rz=-90)])
    br = Route([(X_TEE, Y_MAIN - a), (X_TEE, Y_BRANCH)], ZT)
    br.div = east.div
    lay(s, br, "branch")
    # vertical drops at two ends: the start pump cables and the baseplate branch
    q_end = west.loc(3, west.runs[3][4])
    q_br = br.loc(0, br.runs[0][4])
    many(s, "EL-TRAY-DROP", "Ladder tray vertical bend, outside", lambda: tray_drop(W_T, 305.0), [q_end, q_br], mat="GALV", kind="buy")
    for q in (q_end, q_br):
        tray_joint(s, q)
    cap = lambda: fuse(box(0, 1.5, -W_T / 2 - 2, W_T / 2 + 2, RAIL_B, RAIL_T), box(-30, 0, -W_T / 2 + 0, -W_T / 2 + 1.5, RAIL_B + 4, RAIL_T - 4), box(-30, 0, W_T / 2 - 1.5, W_T / 2, RAIL_B + 4, RAIL_T - 4))
    many(s, "EL-TRAY-END", "Tray end plate", cap, [west.loc(0, 0) * at(rz=180), east.loc(0, 0) * at(rz=180)], mat="GALV", kind="buy")
    # ---------------------------------------------------------- racks: frame faces away from the modules
    s.say("Setting drop racks beside each module: a locking isolator for every motor and a terminal box for the signals.")
    face_w = at(-7250.0 + 130.0, 2315.0, 0, rz=90)                       # exciter: doors toward -X
    R1 = rack(s, "exciter end", face_w, 1000.0, [("P", "iso", 260.0, 1000.0, 400, 500, 200), ("C", "box", -220.0, 900.0, 500, 700, 200)])       # between the feet of two stairs
    face_s = lambda x, y: at(x, y, 0, rz=180)                            # doors toward -Y
    yw, ye = -4800.0, -4670.0
    # stands clear of the changeover handle of the duplex oil filter (shaft at X -3500) and between two hold-down plates of the module
    R2 = rack(s, "main oil module", face_s(-5300.0, yw), 2100.0, [("DC", "dc", 745.0, 900.0, 500, 700, 250), *[(f"P{k + 1}", "iso", 360.0 - 230.0 * k, 1200.0, 200, 300, 160) for k in range(4)], ("C", "box", -745.0, 900.0, 500, 700, 200)])
    R3 = rack(s, "engine oil and start module", face_s(X_R3, yw), 1850.0, [("C", "box", 635.0, 900.0, 500, 700, 200), ("DC", "dc", 25.0, 1100.0, 240, 400, 200), ("P1", "loc", -225.0, 1100.0, 240, 400, 200), ("S", "iso", -605.0, 900.0, 500, 700, 250)])
    R9 = rack(s, "booster fans", at(-6800.0, -2620.0, 0, rz=90), 800.0, [(f"P{k + 1}", "iso", 240.0 * (k - 1), 1150.0, 200, 300, 160) for k in range(3)])
    face_c = lambda x: at(x, Y_MAIN + 170.0, 0, rz=180)                  # bolts clear of the joint round the foundation block
    # in the gap between the enclosure's stair landing and the carbon dioxide rack, the only place where its doors can open
    R4 = rack(s, "oil cooler", face_c(4870.0), 800.0, [("P1", "iso", 255.0, 1200.0, 200, 300, 160), ("P2", "iso", 45.0, 1200.0, 200, 300, 160), ("C", "box", -215.0, 1000.0, 290, 500, 200)])
    R5 = rack(s, "baseplate, engine side", at(X_TEE + 10.0, 2470.0, 0), 1300.0, [*[(f"P{k + 1}", "iso", 90.0 + 150.0 * k, 1250.0, 140, 220, 130) for k in range(4)], ("C", "box", -300.0, 800.0, 600, 800, 250)])
    R6 = rack(s, "carbon dioxide release", face_c(7250.0), 700.0, [("C", "box", 0.0, 1000.0, 400, 500, 200)])
    R7 = rack(s, "water module", face_s(X_R7, ye), 1150.0, [("P1", "iso", 60.0, 1200.0, 200, 300, 160), ("P2", "iso", 275.0, 1200.0, 200, 300, 160), ("H", "iso", 465.0, 1250.0, 140, 220, 130), ("C", "box", -310.0, 900.0, 500, 700, 200)])
    R8 = rack(s, "fuel module", face_s(X_R8, ye), 750.0, [("C", "box", 0.0, 900.0, 500, 700, 200)])

    # ---------------------------------------------------------- which box each cable goes to
    def drops(route, rows, plan):
        """plan: {to: [(rack box, match text), ...]}. Fills ends for lay_cables."""
        ends = {}
        for to, (leg, targets) in plan.items():
            mine = [r for r in rows if r["to"] == to]
            for r in mine:
                r["box"] = next(b for b, words in targets if any(w in r["use"] for w in words))
            for b in {id(r["box"]): r["box"] for r in mine}.values():
                grp = sorted((r for r in mine if r["box"] is b), key=lambda r: r["d"])
                q, u = b[0], route.runs[leg][2]
                xl = q * at(1, 0, 0)
                along_ = float(np.array([xl.position.X - q.position.X, xl.position.Y - q.position.Y]) @ u)          # box X with or against the tray
                mid = float((np.array([q.position.X, q.position.Y]) - route.runs[leg][1]) @ u)
                for k, r in enumerate(grp):
                    if "Hydraulic" in r["use"]:                       # these go over the end of the tray, see start_tail
                        continue
                    r["gap"] = route.rung_before(leg, mid - drop_radius(r["od"]) - 18 + RUNG / 2 + (k - (len(grp) - 1) / 2) * RUNG)
                    x = (r["gap"] + 18 + drop_radius(r["od"]) - mid) * along_
                    r["gl"], r["top"] = put_gland(s, b, r["od"], x)
            ends[to] = (leg, lambda r, leg=leg, route=route: tail(route, leg, r, 2840.0))
        return ends
    ends = drops(west, rw, {"booster": (2, [(R9[f"P{k + 1}"], (f"fan {'ABC'[k]}",)) for k in range(3)]), "exciter": (2, [(R1["P"], ("Exciter field", "space heaters")), (R1["C"], ("Generator temp",))]),
                            "lube": (3, [(R2["DC"], ("Emergency",)), (R2["P1"], ("Standby",)), (R2["P2"], ("Oil tank heaters",)), (R2["P3"], ("Oil mist",)), (R2["P4"], ("Jacking",)), (R2["C"], ("Oil system",))]),
                            "engine_oil": (3, [(R3["S"], ("Hydraulic start",)), (R3["P1"], ("Engine oil heaters",)), (R3["DC"], ("Auxiliary",)), (R3["C"], ("Start module",))])})
    basic = ends["engine_oil"][1]
    xe = west.runs[3][4]

    def start_tail(r):
        if "Hydraulic" not in r["use"]:
            return basic(r)
        r["gl"], r["top"] = put_gland(s, R3["S"], r["od"], 0.0)
        rd, z = 305.0 + r["od"] / 2, west.z + r["od"] / 2                # over the vertical bend at the end of the tray
        p = west.loc(3, xe + TAN + rd, r["d"]).position
        gx, gy = r["gl"]
        return [(p.X, p.Y, z), (p.X, p.Y, 2560.0), (gx, gy, 2230.0), (gx, gy, r["top"])], [rd, 190.0, 190.0]
    ends["engine_oil"] = (3, start_tail)
    lay_cables(s, west, rw, ends)
    ends = drops(east, re_, {"cooler": (1, [(R4["P1"], ("fan A",)), (R4["P2"], ("fan B",)), (R4["C"], ("Cooler",))]), "co2": (1, [(R6["C"], ("Fire",))]),
                             "water": (3, [(R7["P1"], ("pump A",)), (R7["P2"], ("pump B",)), (R7["H"], ("heater",)), (R7["C"], ("Water module", "Water metering"))]), "fuel": (3, [(R8["C"], ("Fuel", "Gas metering"))])})
    # the gas shut-off valve stands on its own beside the stack column: its cable leaves the end of the tray in conduit
    rx = next(r for r in re_ if r["to"] == "xv110")
    (cx, cy), (vx, vy, vz) = min(W.COL_ST), (5160.0, -1482.0, 2214.5)      # front stack column on the -Y side; top of the valve's solenoids
    qx = east.loc(3, east.runs[3][4], rx["d"], rx["od"] / 2)
    xk, yk, zk = cx + 127.0 + 38.0, qx.position.Y, qx.position.Z
    ends["xv110"] = (3, lambda r: ([(xk, yk, zk), (xk, vy, zk), (xk, vy, 2480.0), (vx, vy, 2330.0), (vx, vy, vz)], [150.0, 150.0, 60.0, 60.0]))
    s.add("Conduit to gas shut-off valve XV-110, 1 in", cable([(X_E1 - 1.5, yk, zk), (xk, yk, zk), (xk, vy, zk), (xk, vy, 2600.0)], 33.4, [150.0, 150.0], 26.6), mat="GALV", kind="buy", note="Crosses above the fuel module, held by the tray end and the stack column 2.8 m apart.")
    s.add("Conduit locknut", tube(46, 33.6, 8), Location(Plane(origin=(X_E1 - 1.5, yk, zk), x_dir=(0, 1, 0), z_dir=(-1, 0, 0))), mat="GALV", kind="buy")
    s.add("Conduit bushing", tube(38, 18, 10), at(xk, vy, 2590.0), mat="PVC", kind="buy")
    jaw = cut(fuse(cyl(46, 30, "y", 0, -15, 0), box(-58, -10, -15, 15, -14, 14)), box(-60, -37, -7.4, 7.4, -20, 20), cyl(33.6, 40, "y", 0, -20, 0))
    s.add("Conduit clamp on column", _single(jaw), at(xk, cy - 119.4, zk), mat="GALV", kind="buy", note="Grips the tip of the column flange, so nothing is drilled.")
    s.add("Tray end plate with conduit hole", cut(cap(), cyl(28, 10, "x", -5, rx["d"], rx["od"] / 2)), east.loc(3, east.runs[3][4]), mat="GALV", kind="buy")
    lay_cables(s, east, [r for r in re_ if r["to"] != "base"], ends)
    # branch cables turn off at the tee and go over the end
    base = [r for r in re_ if r["to"] == "base"]
    stub = Route([EAST[0], EAST[1], (X_TEE, Y_MAIN), (X_TEE, Y_BRANCH)], ZT)
    for lab, words in (("P1", ("fan A",)), ("P2", ("fan B",)), ("P3", ("barring",)), ("P4", ("end fan",)), ("C", ("Engine and",))):
        grp = sorted((r for r in base if any(w in r["use"] for w in words)), key=lambda r: r["d"])
        for k, r in enumerate(grp):                                       # heading -Y, left is +X and box X runs with global X
            r["gl"], r["top"] = put_gland(s, R5[lab], r["od"], (k - (len(grp) - 1) / 2) * 90.0)
            r["z1"] = 2530.0 + 30.0 * int(lab[1]) if lab[0] == "P" else 2620.0             # the one that goes furthest turns first, so they never touch

    def base_tail(r):
        rd, z = 305.0 + r["od"] / 2 + LIFT, ZT + r["od"] / 2 + LIFT
        ln = float(np.linalg.norm(stub.c[3] - stub.c[2]))
        p = stub.loc(2, ln + TAN + rd, r["d"]).position
        gx, gy = r["gl"]
        off = math.hypot(gx - p.X, gy - p.Y)
        z1 = r["z1"]
        return [(p.X, p.Y, z), (p.X, p.Y, z1), (gx, gy, z1 - max(120.0, off * 0.75)), (gx, gy, r["top"])], [rd, 110.0, 110.0]
    stub.z = ZT
    lay_cables(s, stub, base, {"base": (2, base_tail)})
    supports(s, west, east)
    return west, east


def supports(s: Sub, west, east):
    h = ZT + RAIL_B
    arm = 518.0
    pw = [at(-7570.0, y, 0, rz=-90) for y in (1730.0, -1400.0, -3100.0)]                         # west crossing, arms toward +X
    pw += [at(x, -5130.0, 0) for x in (-6440.0, -2700.0, -800.0, 1015.0)]
    pe = [at(x, Y_MAIN + 320.0, 0, rz=180) for x in (900.0, 2500.0, 5600.0, 8400.0)]
    pe += [at(X_AFT - 320.0, y, 0, rz=-90) for y in (2700.0, -300.0, -2250.0)]
    pe += [at(x, -5120.0, 0) for x in (X_AFT - 650.0, X_AFT - 2400.0, X_E1 + 950.0)]
    span = 0.0
    for rt, ps in ((west, pw), (east, pe)):
        held = [(HO.X_CTRL[0 if rt is west else 1], HO.HY0), *[(x, Y_MAIN) for x in HO.BR_X if (x < HO.X_CTRL[0]) == (rt is west)], *[(w.position.X, w.position.Y) for w in (q * at(0, 320.0, 0) for q in ps)]]
        ch = sorted(rt.chain(*p) for p in held)
        span = max(span, *[b - a for a, b in zip(ch, ch[1:])])
    RUNS["longest tray span"] = [round(span / 1000, 2)]
    s.say(f"Standing the tray posts. The longest gap between two of them is {span / 1000:.1f} m.")
    posts = pw + pe
    # the branch hangs from a long arm that reaches under the tee, so nothing stands at the foot of the enclosure's stair
    la = 1109.0
    tee = fuse(tray_post(h, la), hss(50, 50, 4, 540).moved(Location(Plane(origin=(-270, 51 + la + 4 + 25, h - 25), x_dir=(0, 1, 0), z_dir=(1, 0, 0)))))
    qt = at(X_TEE, Y_MAIN + 320.0, 0, rz=180)
    s.add("Tray post with long arm, under the tee", _single(tee), qt, mat="HDG")
    tray_clips(s, [qt * at(0, 51 + la + 4 + 25, h, rz=90)])
    posts_all = posts + [qt]
    s.add("Tray post with arm", tray_post(h, arm), posts, mat="HDG", note="Three metres clear under the arm, so people walk below.")
    pts = [(q.position.X, q.position.Y) for q in posts_all]
    CU.anchors(s, 16, [(x + i * 105, y + j * 105) for x, y in pts for i in (-1, 1) for j in (-1, 1)], 45.0)
    many(s, "EL-GROUT-280", "Post grout pad", lambda: cut(box(-150, 150, -150, 150, 0, 25), *[cyl(18, 40, "z", i * 105, j * 105, -5) for i in (-1, 1) for j in (-1, 1)]), [at(x, y, 0) for x, y in pts], mat="GROUT", kind="make")
    # brackets on the house wall
    ln = HO.HY0 - (Y_MAIN - 290.0)
    b = fuse(hss(50, 50, 4, ln - 8).moved(Location(Plane(origin=(0, -8, h - 25), x_dir=(1, 0, 0), z_dir=(0, -1, 0)))), box(-60, 60, -8, 0, h - 195, h + 115),
             extrude_poly([(-8, h - 50), (-8, h - 185), (-20, h - 185), (-430, h - 62), (-430, h - 50)], 8.0).moved(Location(Plane(origin=(-4, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0)))), box(-25, 25, -ln - 4, -ln, h - 50, h))
    s.add("Tray bracket on house wall", holes(b, [frame((x, -8, z), (0, -1, 0)) for x in (-42, 42) for z in (h - 165, h + 85)], 13.5, 10), [at(x, HO.HY0, 0) for x in HO.BR_X], mat="HDG", note="Bolted through the house wall to plates on the inside.")
    # tray hold-down clips on the post arms and brackets
    tray_clips(s, [q * at(0, 320.0, h) for q in posts_all] + [at(x, Y_MAIN, h) for x in HO.BR_X])
    # inside the house: stand-offs on the motor control centre and the cabinets
    top = HO.ZFL + RO.MH + 3
    so = [at(x, RO.MY0 + 400.0, top) for x in HO.X_CTRL]
    many(s, "EL-STANDOFF-A", "Tray stand on motor control centre", lambda: fuse(box(-275, 275, -25, 25, h - top - 4, h - top), *[box(sg * 240 - 3, sg * 240 + 3, -25, 25, 4, h - top - 4) for sg in (-1, 1)], *[box(sg * 240 - 30, sg * 240 + 30, -25, 25, 0, 4) for sg in (-1, 1)]), so, mat="GALV")
    top2 = HO.ZFL + 2100.0
    many(s, "EL-STANDOFF-B", "Tray stand on cabinets", lambda: fuse(box(-275, 275, -25, 25, h - top2 - 4, h - top2), *[box(sg * 240 - 3, sg * 240 + 3, -25, 25, 4, h - top2 - 4) for sg in (-1, 1)], *[box(sg * 240 - 30, sg * 240 + 30, -25, 25, 0, 4) for sg in (-1, 1)]), [at(x, RO.TRAY_Y0 - 28.0, top2) for x in HO.X_CTRL], mat="GALV")
    tray_clips(s, [at(x, yy, h, rz=90) for x in HO.X_CTRL for yy in (RO.MY0 + 400.0, RO.TRAY_Y0 - 28.0)])
    # where the 13.8 kV tray crosses over: a sheet steel saddle on the side rails of the tray below
    z0, z1 = ZT + RAIL_T, HO.Z_AUX + RAIL_B
    sd = fuse(box(-262, 262, -122, 122, z1 - z0 - 3, z1 - z0), *[box(-262, 262, sg * 120.5 - 1.5, sg * 120.5 + 1.5, 0, z1 - z0) for sg in (-1, 1)], *[box(*sorted((k * 230.0, k * 246.0)), *sorted((sg * 119.0, sg * 160.0)), 0, 3) for sg in (-1, 1) for k in (-1, 1)])
    many(s, "EL-SADDLE", "Tray crossing saddle, 3 mm sheet", lambda: sd, [at(x, HO.Y_AUX, z0) for x in HO.X_CTRL], mat="GALV", note="Carries the 13.8 kV tray across and puts a sheet of earthed steel between it and the control cables.")
    many(s, "EL-CLAMP-SADDLE", "Saddle clamp, hook and screw", lambda: cover_clamp(1e6, 1.8), [at(x, HO.Y_AUX + sg * 142.0, ZT, rz=90) * at(0, k * W_T / 2, 0, rz=0 if k > 0 else 180) for x in HO.X_CTRL for sg in (-1, 1) for k in (-1, 1)], mat="304L", kind="buy")
    tray_clips(s, [at(x, HO.Y_AUX, z1) for x in HO.X_CTRL], 152.0)


# ================================================================ auxiliary transformer
(BX0, BX1), (BY0, BY1), BD = C.BUND
TX0, TX1, TY0, TY1, TZ0, TZ1 = -8720.0, -8040.0, 4560.0, 5840.0, 530.0, 1680.0
XB1 = TX1 + 320.0                                      # front of the cable boxes
X_DN = -7880.0                                         # where cables come down into the boxes


def transformer(s: Sub):
    s.say("Placing the auxiliary transformer. It makes 480 volts for the pumps and fans, and sits in a basin that can hold all its oil.")
    w = 120.0
    yd = BY0 + 220.0
    bund = cut(box(BX0 - w, BX1 + w, BY0 - w, BY1 + w, 0, BD), box(BX0, BX1, BY0, BY1, -1, BD + 1), cyl(60.5, w + 40, "x", BX1 - 20, yd, 80))
    s.add("Oil containment wall", bund, mat="CONCRETE", note="Holds all 720 litres of transformer oil plus a tenth more for rain.")
    s.add("Transformer plinth", box(-100, 100, -600, 600, 0, 450), [at(x, (TY0 + TY1) / 2, 0) for x in (TX0 + 120, TX1 - 120)], mat="CONCRETE")
    s.add("Basin drain pipe and valve", fuse(cyl(60.3, 190, "x", BX1 - 10, yd, 80), cyl(96, 56, "x", BX1 + w + 24, yd, 80), cyl(18, 84, "z", BX1 + w + 52, yd, 100), box(BX1 + w + 46, BX1 + w + 190, yd - 9, yd + 9, 184, 192)), mat="WCB", kind="buy",
          note="Kept locked shut. Rainwater is checked for oil before it is let out.")
    # tank and its base
    sk = [_c((x, TY0 + 30, 490), (x, TY1 - 30, 490)) for x in (TX0 + 80, TX1 - 160)]
    s.add("Transformer base channel", Compound(children=sk), mat="A36", kind="buy")
    t = 6.0
    tank = cut(box(TX0, TX1, TY0, TY1, TZ0, TZ1), box(TX0 + t, TX1 - t, TY0 + t, TY1 - t, TZ0 + t, TZ1 + 1))
    cov = [(TX0 - 18, float(y)) for y in np.linspace(TY0 - 18, TY1 + 18, 11)] + [(float(x), y) for x in np.linspace(TX0 + 90, TX1 - 60, 5) for y in (TY0 - 18, TY1 + 18)]
    rim = cut(box(TX0 - 35, TX1, TY0 - 35, TY1 + 35, TZ1 - 10, TZ1), box(TX0 + t, TX1 - t, TY0 + t, TY1 - t, TZ1 - 20, TZ1 + 1))
    rim = holes(rim, [at(x, y, TZ1) for x, y in cov], 13.5, 11)
    yh = [Y_HV + (p - 1) * 130.0 for p in range(3)]
    yl = [HO.Y_LV + (k - 1) * 90.0 for k in range(4)]
    tank = fuse(tank, rim)
    tank = cut(tank, *[cyl(72, 30, "x", TX1 - 15, y, 1230) for y in yh], *[cyl(52, 30, "x", TX1 - 15, y, 1330) for y in yl])
    s.add("Transformer tank 500 kVA", tank, mat="A36", kind="buy", finish="green", mass=520.0, note="13,800 to 480/277 V, delta to star. Filled with natural ester, a plant oil that is far harder to set alight than mineral oil.")
    bolts(s, 12, [at(x, y, TZ1 + 11) for x, y in cov], grip=21, explode=(0, 0, 900))
    s.add("Transformer cover", holes(box(TX0 - 35, TX1, TY0 - 35, TY1 + 35, TZ1 + 3, TZ1 + 11), [at(x, y, TZ1 + 11) for x, y in cov], 13.5, 10), mat="A36", kind="buy", finish="green", explode=(0, 0, 900))
    s.add("Cover gasket", cut(box(TX0 - 32, TX1 - 1, TY0 - 32, TY1 + 32, TZ1, TZ1 + 3), box(TX0 + 8, TX1 - 8, TY0 + 8, TY1 - 8, TZ1 - 1, TZ1 + 4), *[cyl(13, 10, "z", x, y, TZ1 - 3) for x, y in cov]), mat="FKM", kind="buy", explode=(0, 0, 880))
    # core and windings, seen when the tank is cut
    ym = (TY0 + TY1) / 2
    xm = (TX0 + TX1) / 2
    core = cut(box(xm - 75, xm + 75, ym - 480, ym + 480, TZ0 + 70, TZ0 + 900), *[box(xm - 90, xm + 90, ym + sg * 200 - 115, ym + sg * 200 + 115, TZ0 + 210, TZ0 + 760) for sg in (-1, 1)])
    s.add("Transformer core", core, mat="LAM", kind="buy")
    coil = cut(rod(385, 500), box(-78, 78, -90, 90, -1, 501))
    s.add("Transformer winding", coil, [at(xm, ym + k * 397.5, TZ0 + 235) for k in (-1, 0, 1)], mat="CU", kind="buy", mass=118.0)
    s.add("Insulating oil, natural ester", box(TX0 + t, TX1 - t, TY0 + t, TY1 - t, TZ0 + t, TZ0 + t + 5), mat="EPOXY", kind="buy", mass=660.0, finish="yellow", note="720 litres. Only a thin layer is drawn so the core stays visible.")
    # radiators
    pan2 = box(-6, 6, -260, 260, 60, 960)
    rq = [at(TX0 - 95 - 46 * i, y, TZ0 + 30) for y in (ym - 320, ym + 320) for i in range(6)]
    s.add("Radiator panel", fuse(pan2, *[cyl(20, 900, "z", 0, y, 60) for y in np.linspace(-235, 235, 8)]), rq, mat="PANEL", kind="buy", finish="green", mass=9.5, note="Oil rises in the tank, cools as it sinks through these, and flows back in at the bottom. No pump.")
    slots = [box(TX0 - 95 - 46 * i - 6.1, TX0 - 95 - 46 * i + 6.1, -300, 300, -40, 40) for i in range(6)]
    hd = Compound(children=[q for q in cyl(60, 345, "x", TX0 - 345, 0, 0).cut(*slots).solids()])
    hdr = [at(0, y, TZ0 + z) for y in (ym - 320, ym + 320) for z in (68, 1014)]
    s.add("Radiator header", hd, hdr, mat="A36", kind="buy", finish="green")
    # cable boxes on the house side
    for nm, yc, zb0, hw in (("high voltage", Y_HV, 900.0, 200.0), ("low voltage", HO.Y_LV + 5.0, 900.0, 225.0)):
        bx = tray_box(TX1, XB1, yc - hw, yc + hw, zb0, 1750.0, 3.0, "x+")
        bx = cut(bx, box(TX1 - 5, TX1 + 10, yc - hw + 8, yc + hw - 8, zb0 + 20, 1660))
        gl = [(X_DN, y, 28.0) for y in yh] if nm[0] == "h" else [(X_DN, HO.Y_LV + o, 27.0) for o in LV_OFF]
        bx = cut(bx, box(X_DN - 70, X_DN + 70, yc - hw + 25, yc + hw - 25, 1740, 1760))
        s.add(f"Cable box, {nm}", bx, mat="A36", kind="buy", finish="green")
        s.add(f"Cable box gland plate, {nm}", holes(box(X_DN - 90, X_DN + 90, yc - hw + 5, yc + hw - 5, 1750, 1756), [at(x, y, 1756) for x, y, _ in gl], gland_hole(gl[0][2]), 8), mat="AL5052", kind="buy")
        s.add(f"Cable box door, {nm}", pan(2 * hw - 6, 1750 - zb0 - 6, 3.0, 20.0), Location(Plane(origin=(XB1 + 20, yc, (zb0 + 1750) / 2), x_dir=(0, 1, 0), z_dir=(1, 0, 0))), mat="A36", kind="buy", finish="green", cover=True, explode=(500, 0, 0))
        many(s, f"EL-GLAND-{gl[0][2]:.0f}-X", f"Cable gland for {gl[0][2]:.0f} mm cable, transformer box", lambda d=gl[0][2]: gland(d), [at(x, y, 1756) for x, y, _ in gl], mat="6061", kind="buy")
    # high voltage: bushings with plug-on insulated elbows
    hb = rev([(-60, 0), (-60, 22), (0, 30), (0, 55), (10, 55), (10, 36), (95, 26), (95, 0)])
    s.add("High voltage bushing", hb, [at(TX1, y, 1230) for y in yh], mat="RESIN", kind="buy", finish="composite")
    el = fuse(cut(cyl(74, 120, "x", 24, 0, 0), rev([(23, 0), (23, 35), (95, 26.2), (95, 0)])), cyl(62, 210, "z", X_DN - TX1, 0, -31), cyl(30, 40, "x", X_DN - TX1 + 28, 0, 0))
    s.add("Elbow connector 15 kV, dead front", el, [at(TX1, y, 1230) for y in yh], mat="RUBBER", kind="buy", note="Fully insulated and screened: safe to touch, and no bare 13.8 kV inside the box.")
    lb = rev([(-60, 0), (-60, 18), (0, 25), (0, 38), (8, 38), (8, 22), (40, 18), (40, 0)])
    s.add("Low voltage bushing", lb, [at(TX1, y, 1330) for y in yl], mat="PORCELAIN", kind="buy")
    xf = X_DN - 13.5 - TX1                                              # contact face of the cable lugs, from the tank wall
    sp = fuse(box(40, xf, -38, 38, -6, 6), box(xf - 10, xf, -38, 38, -98, 6))
    sp = cut(sp, *[cyl(13.5, 30, "x", xf - 20, y, z) for y in (-22.5, 22.5) for z in LUG_HOLES])
    s.add("Low voltage terminal", sp, [at(TX1, y, 1330) for y in yl], mat="CU-AG", kind="buy")
    # fittings
    s.add("Oil level gauge", fuse(cyl(90, 16, "y", 0, -16, 0), cyl(30, 10, "y", 0, -22, 0)), at(TX0 + 200, TY0, TZ1 - 220), mat="A356", kind="buy")
    s.add("Oil thermometer", fuse(cyl(105, 26, "y", 0, -26, 0), cyl(30, 10, "y", 0, -34, 0)), at(TX0 + 380, TY0, TZ1 - 220), mat="A356", kind="buy", note="Dial with a drag hand for the highest temperature reached. Contacts trip at 105 C.")
    s.add("Pressure relief valve", fuse(rod(60, 30), rod(90, 40).moved(at(z=30)), rod(30, 20).moved(at(z=70))), at(TX0 + 220, TY1 - 200, TZ1 + 11), mat="BRONZE", kind="buy")
    s.add("Drain and sampling valve", fuse(cyl(42, 90, "y", 0, -90, 0), cyl(60, 24, "y", 0, -60, 0), cyl(12, 70, "z", 0, -48, 0), cyl(60, 8, "z", 0, -48, 66)), at(TX0 + 150, TY0, TZ0 + 60), mat="BRONZE", kind="buy")
    s.add("Tap changer handle", fuse(cyl(80, 20, "y", 0, 0, 0), box(-45, 45, 20, 38, -10, 10)), at(TX0 + 260, TY1, TZ1 - 260), mat="A356", kind="buy", note="Five steps of 2.5 percent. Only turned with the transformer switched off.")
    s.add("Tank lifting hook", extrude_poly([(0, 0), (60, 0), (60, 40), (25, 40), (25, 90), (0, 90)], 16).moved(Location(Plane(origin=(0, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0)))), [at(x, TY1, TZ1 - 150) for x in (TX0 + 90, TX1 - 110)] + [at(x + 16, TY0, TZ1 - 150, rz=180) for x in (TX0 + 90, TX1 - 110)], mat="A36", kind="buy")
    s.add("Nameplate", box(-90, 90, -2, 0, -60, 60), at(TX0 + 300, TY0, TZ0 + 500), mat="304L", kind="buy")
    # ---------------- cables to the switchgear: a trefoil of three
    r, od = C.AUXC["bend"], C.AUXC["od"]
    zb = HO.Z_AUX + od / 2 + 1
    zt = zb + (od + 2) * math.sin(math.radians(60))
    ztop_s3 = 0.0
    for p, x, y in GE.aux_ends():
        yo = {0: y - od / 2 - 1, 1: y + od / 2 + 1, 2: y}[p]
        z, ra = (zt, r + zt - zb) if p == 2 else (zb, r)
        zs = GE.ZLUG_AUX + 46 + 300
        yb = yh[p]
        xd = X_DN - (zt - zb if p == 2 else 0)
        if p < 2:
            pts = [(x, y, zs), (x, y, 2888), (x, yo, 2963), (x, yo, z), (xd, yo, z), (xd, yo, 2700.0), (X_DN, yb, 2150.0), (X_DN, yb, 1409.0)]
            rr = [r, r, r, r, r, r]
        else:                                                              # comes down behind the others and passes behind B to its own bushing
            pts = [(x, y, zs), (x, y, z), (xd, y, z), (xd, y, 2710.0), (xd - 15, y + 20, 2600.0), (X_DN, yb, 2150.0), (X_DN, yb, 1409.0)]
            rr = [r, ra, r, r, r]
        s.add(f"Auxiliary transformer cable, phase {'ABC'[p]}", cable(pts, od, rr), mat="MV-CABLE", kind="buy", note="1/0 AWG copper, 15 kV. Carries only 21 A; the size is for surviving a short circuit.")
    zr = HO.Z_AUX
    xa, xb = -7640.0, GE.XC["S3"] - 560.0
    wn = 152.0
    ln = xb - xa
    s.add("Tray for auxiliary transformer cable, 152 mm", tray_run(ln, wn, first=80.0), at(xa, Y_HV, zr), mat="GALV", kind="buy")
    s.add("Cover, auxiliary cable tray", cover_run(HO.HX0 - xa, wn), at(xa, Y_HV, zr), mat="GALV", kind="buy", cover=True, explode=E_UP)
    n0 = [k for k in range(int((ln - 80) / RUNG) + 1)]
    cover_fix(s, [at(xa + x, Y_HV, zr) for x in cover_spots(HO.HX0 - xa)], wn)
    many(s, "EL-CLEAT-28", "Trefoil cable cleat for 28 mm cables", lambda: trefoil_cleat(od, 34.0), [at(xa + 80 + RUNG * k, Y_HV, zr) for k in n0 if k % 3 == 1], mat="6061", kind="buy")
    # ---------------- 480 V cables: two per phase
    zl = HO.Z_LV + 27.0 / 2
    for k, o in enumerate(LV_OFF):
        y = HO.Y_LV + o
        c = cable([(X_DN, y, 1404.0), (X_DN, y, zl), (RO.X_LVIN, y, zl), (RO.X_LVIN, y, 2832.0)], 27.0, 220.0)
        s.add(f"480 V feeder cable, phase {'ABC'[k // 2]}, {k % 2 + 1}", c, mat="LV-CABLE", kind="buy", note="500 kcmil copper. Two per phase carry the transformer's 601 A.")
    lq = [Location(Plane(origin=(TX1 + xf, HO.Y_LV + o, 1330.0), x_dir=(1, 0, 0), z_dir=(0, 0, 1))) for o in LV_OFF]
    many(s, "EL-LUG-500", "", lambda: None, lq, mat="CU-AG")
    bolts(s, 12, [frame((TX1 + xf + 8, HO.Y_LV + o, 1330.0 + z), (1, 0, 0)) for o in LV_OFF for z in LUG_HOLES], grip=18)
    s.add("Star point earth cable", cable([(TX1 + 120, HO.Y_LV + 180, 1319), (TX1 + 120, HO.Y_LV + 180, 1000), (TX1 + 25, HO.Y_LV + 180, 1000)], 13.4, 60.0), mat="CU", kind="buy", note="Earths the 480 V system at one point only, here.")
    x5, x6 = -7640.0, RO.X_LVIN - 260.0
    s.add("Tray for 480 V feeder, 305 mm", tray_run(x6 - x5, 305.0, first=80.0), at(x5, HO.Y_LV, HO.Z_LV), mat="GALV", kind="buy")
    s.add("Cover, 480 V feeder tray", cover_run(HO.HX0 - x5, 305.0), at(x5, HO.Y_LV, HO.Z_LV), mat="GALV", kind="buy", cover=True, explode=E_UP)
    cover_fix(s, [at(x5 + x, HO.Y_LV, HO.Z_LV) for x in cover_spots(HO.HX0 - x5)], 305.0)
    # post between the two trays, an arm each way
    za, zb_ = HO.Z_LV - 25, HO.Z_AUX - 25
    px, py = -7370.0, 5228.0
    post = fuse(hss(102, 102, 6.4, zb_ + 40 - 45).moved(at(0, 0, 45)), holes(box(-140, 140, -140, 140, 25, 45), [at(x, y, 45) for x in (-105, 105) for y in (-105, 105)], 22, 21),
                hss(50, 50, 4, py - 51 - (HO.Y_LV - 200)).moved(Location(Plane(origin=(0, -51, za - 25), x_dir=(1, 0, 0), z_dir=(0, -1, 0)))), hss(50, 50, 4, Y_HV + 120 - py - 51).moved(Location(Plane(origin=(0, 51, zb_ - 25), x_dir=(1, 0, 0), z_dir=(0, 1, 0)))))
    s.add("Feeder tray post", post, at(px, py, 0), mat="HDG")
    anchors_4(s, [(px, py)])
    tray_clips(s, [at(px, HO.Y_LV, za)], 305.0)
    tray_clips(s, [at(px, Y_HV, zb_)], wn)


Y_HV = HO.Y_AUX
LV_OFF = RO.LV_OFF


def _c(p0, p1):
    loc, ln = along(p0, p1)
    return channel(80, 80, 8, 6, ln).moved(loc)


# ================================================================ direct current wiring inside the house
def dc_conduit(s: Sub):
    """Battery box to charger along the end wall, charger to marshalling cabinet over the switchgear."""
    x = HO.IX1 - 40.0
    q = (RO.CABS["CHG"][0] + 120.0, RO.CABS["CHG"][0] + 200.0)
    for k in range(2):
        y0 = 4960.0 + 80 * k
        zz = 3256.0 - 66 * k
        yq = 7500.0
        s.add(f"Battery cable conduit {'+-'[k]}, 2 in", cable([(x - 60, y0, 2940), (x - 60, y0, zz), (x - 60, yq, zz), (q[k], yq, zz), (q[k], yq, 2500)], 60.3, 241.0, 52.5), mat="GALV", kind="buy", note="Short and direct: at 125 V every metre of cable costs voltage when the emergency pump starts.")
    bk = fuse(box(94, 100, -30, 30, -75, 75), *[box(30, 94, -4, 4, k * 33 - 10, k * 33 + 10) for k in (-1, 1)], *[tube(74, 60.8, 24).moved(Location(Plane(origin=(0, -12, k * 33), x_dir=(1, 0, 0), z_dir=(0, 1, 0)))) for k in (-1, 1)])
    bk = cut(bk, *[cyl(60.8, 60, "y", 0, -30, k * 33) for k in (-1, 1)])
    s.add("Conduit bracket on end wall", _single(fuse(bk, *[_hex(13, 5.3).moved(frame((94, i, k), (-1, 0, 0))) for i in (-19, 19) for k in (-62, 62)])), [at(x - 60, yy, 3223.0) for yy in (5750.0, 6700.0)], mat="GALV", kind="buy", note="Fixed with four self drilling screws into the wall panel.")
    xm = RO.CABS["GPP"][0] + 470.0
    xs = RO.CABS["CHG"][0] + 480.0
    p = [(xs, 7500, 2500), (xs, 7500, 2960), (xs, 5930, 2960), (xm, 5930, 2960), (xm, 7480, 2960), (xm, 7480, 2700)]
    s.add("Direct current feeder conduit, 2 in", cable(p, 60.3, 241.0, 52.5), mat="GALV", kind="buy", note="Feeds the control panels and the emergency oil pump starter.")
    st = fuse(box(-30, 30, -25, 25, 0, 4), box(-4, 4, -25, 25, 4, 125), cut(box(-10, 10, -45, 45, 125, 200), cyl(60.8, 30, "x", -15, 0, 160)))
    s.add("Conduit support on switchgear", st, [at(x_, 5930, GE.Z1) for x_ in (-1500.0, -2900.0, -4150.0)], mat="GALV", kind="buy")


# ================================================================ earthing
def earthing(s: Sub):
    s.say("Burying the earth ring: bare copper round the whole site, with eight rods driven three metres down.")
    XA, X, YA, YB, z, d = -9600.0, X_SLAB + 300.0, -5700.0, 8900.0, -600.0, 13.4
    ring = cable([(XA, 1600, z), (XA, YB, z), (X, YB, z), (X, YA, z), (XA, YA, z), (XA, 1590, z)], d, 200.0)
    s.add("Earth ring, 4/0 AWG bare copper", ring, mat="CU", kind="buy", tol=2.0, note="Buried 600 mm deep just outside the slab. If a fault drives current into the ground, the whole site rises in voltage together, so nobody bridges a difference.")
    s.add("Earth tie, lengthwise", rod(d, X - XA - d), [Location(Plane(origin=(XA + d / 2, y, z), x_dir=(0, 1, 0), z_dir=(1, 0, 0))) for y in (-2900.0, 3500.0)], mat="CU", kind="buy")
    s.add("Earth tie, crosswise", rod(d, YB - YA), [Location(Plane(origin=(x, YA, z + d), x_dir=(1, 0, 0), z_dir=(0, 1, 0))) for x in (-7700.0, 8500.0)], mat="CU", kind="buy", note="Pass under the slab beside the main foundation block.")
    weld = _single(box(-28, 28, -28, 28, -11, 25).cut(cyl(d + 0.1, 80, "x", -40, 0, 0), cyl(d + 0.1, 80, "y", 0, -40, d)))
    s.add("Welded cross joint", weld, [at(x, y, z) for x in (-7700.0, 8500.0) for y in (-2900.0, 3500.0)], mat="CU", kind="buy", note="Thermite weld. It cannot work loose or corrode apart underground.")
    o = 170.0
    pq = [at((X + o if sx > 0 else XA - o) if sx else 0.0, y if sx else y + sy * o, 0, rz=(180 if sx > 0 else 0) if sx else (90 if sy < 0 else -90))
          for sx, sy, y in ((-1, 0, -4200.0), (-1, 0, 2600.0), (-1, 0, 7300.0), (1, 0, -4200.0), (1, 0, 1600.0), (1, 0, 7300.0), (0, -1, YA), (0, 1, YB))]
    s.add("Earth rod 19 mm x 3 m, copper bonded steel", rev([(0, 0), (0, 9.5), (-2960, 9.5), (-3000, 0)], axis="z"), [q * at(0, 0, -130) for q in pq], mat="CU", kind="buy")
    s.add("Earth rod inspection pit", cut(box(-170, 170, -170, 170, -330, -22), box(-140, 140, -140, 140, -340, 0)), pq, mat="CONCRETE", kind="buy", note="Just outside the slab, so the slab needs no opening. Undo the rod clamp here to measure earth resistance.")
    lid = cut(box(-170, 170, -170, 170, -22, 0), *[box(sg * 110 - 25, sg * 110 + 25, -6, 6, -30, 5) for sg in (-1, 1)])
    s.add("Pit cover, cast iron", lid, pq, mat="GJS-400", kind="buy")
    s.add("Rod clamp", cut(fuse(rod(46, 40), box(0, 48, -18, 18, 0, 40)), rod(19, 60).moved(at(z=-10)), rod(d, 60).moved(at(34, 0, -10))), [q * at(0, 0, -210) for q in pq], mat="BRONZE", kind="buy")
    s.add("Earth rod tail", cable([(o - d / 2, 0, z), (34, 0, z), (34, 0, -160)], d, 90.0), pq, mat="CU", kind="buy")
    # risers to steel and equipment, drawn from the slab surface up
    slab = "Comes up through a sleeve in the slab from the buried earth grid; only the part above the concrete is drawn."
    clamp = lambda: cut(fuse(box(-26, 30, -16, 16, -25, 25), box(-62, -26, -14, 14, -18, 18)), box(-2, 40, -8.0, 8.0, -30, 30), cyl(d, 50, "x", -70, 0, 0))
    cq = []
    for x, y in [*W.COL_IN, *W.COL_ST]:                                    # the columns as the steelwork designer has them
        sx, sy = (-1 if x < 0 or (x < 1000 and y < 0) else 1), (-1 if y < 0 else 1)      # outer flange, on the side where nobody steps off a stair
        cq.append(at(x + sx * 127.0, y + sy * (126.5 - 7.1), 420, rz=0 if sx < 0 else 180))
    s.add("Earth riser to column, 4/0 AWG", cable([(-150, 0, -420), (-150, 0, 0), (-46, 0, 0)], d, 70.0), cq, mat="CU", kind="buy", note=slab)
    hq = [Location(Plane(origin=(x, HO.HY1, 396.6), x_dir=(0, -1, 0), z_dir=(1, 0, 0))) for x in (-5250.0, -900.0)]
    many(s, "EL-ECLAMP", "Earth clamp on steel flange, bronze", clamp, cq + hq, mat="BRONZE", kind="buy", note="Grips the edge of the flange, so nothing is drilled.")
    s.add("Earth riser to house base", cable([(0, HO.HY1 + 150, 0), (0, HO.HY1 + 150, 396.6), (0, HO.HY1 + 46, 396.6)], d, 70.0), [at(x, 0, 0) for x in (-5250.0, -900.0)], mat="CU", kind="buy", note=slab)
    big = lambda: lug(21.0, 82.0, 34.0, 6.0, 48.0, 13.0, 40.0)
    lugs, short = [], []
    for x, sg in ((-4250.0, -1), (-4250.0, 1), (4350.0, -1), (4350.0, 1)):
        yb = (-1088.0 if sg < 0 else 1788.0)                             # face of the earthing boss the baseplate designer welded on
        out, dx_ = (-1378.0, 172.0) if sg < 0 else (2150.0, 260.0)         # between the girder flange and the engine removal path, clear of pipe feet
        lugs.append(Location(Plane(origin=(x + 46, yb, 180), x_dir=(0, sg, 0), z_dir=(1, 0, 0))))
        bolts(s, 12, [frame((x + dx, yb + sg * 6, 180), (0, sg, 0)) for dx in (-20, 20)], L=25, nut=False)
        many(s, f"EL-ERISER-{'L' if sg < 0 else 'R'}", "Earth riser to baseplate, 4/0 AWG", lambda sg=sg, yb=yb, out=out, dx_=dx_: cable([(94, yb + sg * 10.5, 180), (dx_, yb + sg * 10.5, 180), (dx_, out, 180), (dx_, out, 0)], d, [70.0, 70.0]), at(x, 0, 0), mat="CU", kind="buy", note=slab)
    # pads welded to the cubicle base and the transformer tank
    pads = [frame((-4950.0, CU.Y1, 110), (0, 1, 0), (0, 0, -1)), frame((-3000.0, CU.Y1, 110), (0, 1, 0), (0, 0, -1)), frame((TX0 + 560, TY0, TZ0 + 120), (0, -1, 0), (0, 0, -1)), frame((TX0 + 560, TY1, TZ0 + 120), (0, 1, 0), (0, 0, -1))]
    s.add("Earth pad, stainless", holes(box(-40, 40, -22, 22, 0, 12), [at(dx, 0, 12) for dx in (-20, 20)], 12, 13), pads, mat="304L")
    for q in pads:                                                       # pad x points down, cable leaves downward
        lugs.append(q * Location(Plane(origin=(46.0, 0, 12), x_dir=(0, 0, 1), z_dir=(1, 0, 0))))
        bolts(s, 12, [q * at(dx, 0, 18) for dx in (-20, 20)], L=20, nut=False)
        p = q * at(94, 0, 22.5)
        short.append((p.position.X, p.position.Y, round(p.position.Z, 3)))
    many(s, "EL-LUG-EARTH", "Earth lug, two hole, 4/0 AWG", big, lugs, mat="CU-AG", kind="buy")
    for nm, k in (("cubicle", short[:2]), ("transformer tank", short[2:])):
        s.add(f"Earth riser to {nm}", rod(d, k[0][2]), [at(x, y, 0) for x, y, _ in k], mat="CU", kind="buy", note=slab)


# ================================================================ lights
def lights(s: Sub):
    s.say("Putting up four floodlight masts so the site can be worked at night.")
    pts = [(-7700.0, -5100.0), (X_SLAB - 300.0, -5100.0), (X_SLAB - 300.0, 8300.0), (-9000.0, 8300.0)]
    h = 6000.0
    base = holes(fuse(box(-160, 160, -160, 160, 25, 45), *[extrude_poly([(57, 45), (150, 45), (150, 60), (75, 200), (57, 200)], 8).moved(at(rz=90 * k) * Location(Plane(origin=(0, 4, 0), x_dir=(1, 0, 0), z_dir=(0, -1, 0)))) for k in range(4)]), [at(x, y, 45) for x in (-125, 125) for y in (-125, 125)], 22, 21)
    mast = fuse(tube(114.3, 102.3, h - 45).moved(at(z=45)), base, rod(114, 6).moved(at(z=h)))
    mast = cut(mast, box(40, 70, -35, 35, 700, 900))
    q = []
    for x, y in pts:
        a = math.degrees(math.atan2(1500 - y, 0 - x))
        q.append(at(x, y, 0, rz=a))
    qb = [at(x, y, 0) for x, y in pts]
    s.add("Floodlight mast, 6 m", mast, qb, mat="A106B", kind="buy", note="NPS 4 pipe, galvanised. Stands up to a 50 m/s gust.")
    door = tube(121.0, 114.5, 220).moved(at(z=690)).intersect(box(0, 80, -42, 42, 600, 1000))
    s.add("Mast access door", _single(fuse(_single(door), *[cyl(10, 5, "x", 59.5, 0, z) for z in (715, 885)])), qb, mat="GALV", kind="buy", note="Curved to the pipe, two tamper proof screws. The cable joint and fuse are behind it.")
    CU.anchors(s, 20, [(x + i, y + j) for x, y in pts for i in (-125, 125) for j in (-125, 125)], 45.0)
    s.add("Mast grout pad", cut(box(-180, 180, -180, 180, 0, 25), *[cyl(22, 40, "z", i, j, -5) for i in (-125, 125) for j in (-125, 125)]), qb, mat="GROUT")
    arm = fuse(hss(50, 50, 4, 900).moved(Location(Plane(origin=(0, -450, h + 31), x_dir=(1, 0, 0), z_dir=(0, 1, 0)))))
    s.add("Mast cross arm", arm, q, mat="HDG", kind="buy")
    fl = fuse(box(-30, 45, -190, 190, -160, 160), *[box(-75, -30, -180 + 40 * k, -176 + 40 * k, -150, 150) for k in range(10)])
    yk = fuse(box(-20, 20, -206, -200, -20, 190), box(-20, 20, 200, 206, -20, 190), box(-20, 20, -206, 206, 184, 190))
    f = [w * at(0, sg * 300, h + 31 + 25 + 190, 0, 0, sg * 22) * at(rx=180) for w in q for sg in (-1, 1)]
    tilt = [w * at(0, sg * 300, h + 31 + 25 + 190, 0, 0, sg * 22) * at(ry=38) for w in q for sg in (-1, 1)]
    s.add("Floodlight, LED 200 W", fl, tilt, mat="LED", kind="buy", mass=8.0, finish="grey")
    s.add("Floodlight glass", box(45, 49, -178, 178, -148, 148), tilt, mat="GLASS", kind="buy")
    s.add("Floodlight yoke", yk, f, mat="HDG", kind="buy")


def build(s: Sub):
    generator_cables(s)
    transformer(s)
    trays(s)
    dc_conduit(s)
    earthing(s)
    lights(s)
