"""Electric generator: 28.5 MVA, 13.8 kV, 0.85 power factor, four poles, 1800 rpm, brushless excitation, open ventilated.

Everything is drawn about the machine axis (local X along the shaft, angle 0 toward +Y, angles growing toward +Z, the way the
rotor turns) and placed on the shaft line at Y 700, Z 1950. `e` is the distance out from a core end. Exciter end "N", drive end "D".
Part numbers: 1xx core, 2xx winding, 3xx rotor (3xx and 77x to 79x turn), 4xx bearings, 5xx frame, 6xx terminals, 7xx exciter, 8xx phase connections.
"""
from __future__ import annotations

import re
from types import SimpleNamespace

from OCP.BRepClass3d import BRepClass3d_SolidClassifier
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.TopAbs import TopAbs_State
from OCP.gp import gp_Pnt

from .. import layout as L
from ..kit import *
from ..kit import _single
from ..kit import bolts as kit_bolts
from ..kit import memo as kit_memo
from . import _gen_winding as W

GEN = L.GEN
YG, ZG = L.Y_GEN, L.Z_CL
XN, XD = L.GEN_CORE_X
XM = (XN + XD) / 2
G = Location((0, YG, ZG))
ENDS = (("N", XN, -1), ("D", XD, 1))                       # name, core end face, outward direction along X


SOURCE = hashlib.sha1(Path(__file__).read_bytes()).hexdigest()[:10]


def memo(fn):
    """Disk cache whose key also covers this whole file, so changing a dimension at the top rebuilds every shape that might use it."""
    @functools.wraps(fn)
    def keyed(*a, source=None, **k):
        return fn(*a, **k)
    cached = kit_memo(keyed)
    return functools.wraps(fn)(lambda *a, **k: cached(*a, source=SOURCE, **k))


# ================================================================ lighter pictures
FINE = {"GN-301": 0.45, "GN-551": 0.3, "GN-601": 0.35, "GN-623": 0.35, "GN-626": 0.4}      # parts whose round shapes are looked at closely


class Machine(Sub):
    """Subsystem that sends a coarser picture mesh to the screen. Small holes get 8 sides in place of 20; big round surfaces stay
    smooth because the distance tolerance governs them. The CAD solids are not touched."""

    def _publish(self, it):
        real, size = it.shape, it.shape.bounding_box().diagonal
        tol = it.tol = it.tol or min(max(size / 1200, 0.3), 2.5)
        BRepMesh_IncrementalMesh(real.wrapped, 0.9 * tol, False, FINE.get(it.pn, 0.85 if it.pn.startswith("GN-") else 0.6), True)
        it.shape = SimpleNamespace(wrapped=real.wrapped, bounding_box=lambda: SimpleNamespace(diagonal=size))     # asking the real one for its size would wipe the mesh
        try:
            super()._publish(it)
        finally:
            it.shape = real


# ================================================================ bolts that move with the part they hold
class _Group:
    """Standard hardware of one direction of travel gets its own part number, so it follows its part when the model is pulled apart.
    Hardware on the rotor ends in R, RN (exciter end rings and fan) or RD (drive end rings and fan)."""
    seen: dict = {}

    def __init__(self, s, explode, cover):
        k = (tuple(float(v) for v in explode or (0, 0, 0)), cover)
        self.s, self.cover, self.explode = s, cover, k[0]
        turns = {tuple(float(v) for v in q): t for q, t in zip(ROT_MOVES, ("-R", "-RN", "-RD"))}
        self.tag = "" if k == ((0.0, 0.0, 0.0), False) else turns.get(k[0]) or self.seen.setdefault(k, f"-{chr(65 + len(self.seen) // 26)}{chr(65 + len(self.seen) % 26)}")

    def std(self, pn, name, make, locs, *, mat, explode=None, kind="std", note=""):
        it = self.s.std(pn + self.tag, name, make, locs, mat=mat, explode=self.explode, kind=kind, note=note)
        if it is not None and it.cover != self.cover:
            it.cover, it.dirty = self.cover, True
        return it


def bolts(s, d, locs, grip=None, *, explode=None, cover=False, **k):
    return kit_bolts(_Group(s, explode, cover), d, locs, grip, explode=explode, **k)


# ================================================================ placement about the machine axis
def rot(deg, x=0.0):
    """Turn about the shaft line, moved along it."""
    return Location((x, YG, ZG), (deg, 0, 0))


def at_end(side, deg=0.0):
    """Frame of a core end: local X points out of the core, local Y is the radius at angle deg."""
    x = XN if side < 0 else XD
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return Location(Plane(origin=(x, YG, ZG), x_dir=(side, 0, 0), z_dir=(0, -s * side, c * side)))


def outline(pts, radii=None):
    """Closed 2D wire through points, corners rounded where radii gives a value (one number for all, or {index: r})."""
    P = [np.array(p, float) for p in pts]
    n, e, cur = len(P), [], []
    rr = lambda i: radii if isinstance(radii, (int, float)) else (radii or {}).get(i, 0)
    for i in range(n):
        p, a, b, r = P[i], P[i - 1], P[(i + 1) % n], rr(i)
        if not r:
            cur.append((p, None, p))
            continue
        u, v = (a - p) / np.linalg.norm(a - p), (b - p) / np.linalg.norm(b - p)
        h = math.acos(np.clip(u @ v, -1, 1)) / 2
        m = (u + v) / np.linalg.norm(u + v)
        c = p + m * (r / math.sin(h))
        cur.append((p + u * r / math.tan(h), c - m * r, p + v * r / math.tan(h)))
    v3 = lambda q: Vector(float(q[0]), float(q[1]), 0)
    for i in range(n):
        s, m, t = cur[i]
        if m is not None:
            e.append(Edge.make_three_point_arc(v3(s), v3(m), v3(t)))
        nx = cur[(i + 1) % n][0]
        if np.linalg.norm(nx - t) > 1e-6:
            e.append(Edge.make_line(v3(t), v3(nx)))
    return Wire(e)


def slab(pts, h, radii=None, holes_=(), z=0.0):
    """Plate in local XY rising along +Z from z, with round holes [(x, y, d)] and pockets given as point lists."""
    inner = [Wire.make_circle(q[2] / 2, Plane((q[0], q[1], 0))) if not isinstance(q[0], (tuple, list)) else outline(q) for q in holes_]
    return Solid.extrude(Face(outline(pts, radii), inner), Vector(0, 0, h)).moved(Location((0, 0, z)))


def pol(r, deg):
    return r * math.cos(math.radians(deg)), r * math.sin(math.radians(deg))


def meridian_slab(pts, width, radii=None, off=0.0):
    """Plate standing in the plane of the axis: outline in (axial, radius), thickness `width` centred on the plane (shifted by off)."""
    f = Face(outline(pts, radii))
    return Solid.extrude(f, Vector(0, 0, width)).moved(Location((0, 0, off - width / 2)))


# ================================================================ stator core
N_PK = GEN.ducts + 1
PK = (GEN.core - GEN.ducts * GEN.duct_w) / N_PK             # packet length
PK_X = [XN + i * (PK + GEN.duct_w) for i in range(N_PK)]
R_CORE, R_SLOT = GEN.core_od / 2, GEN.bore / 2 + GEN.slot_h
KEYS, KEY_W, KEY_D, KEY_R, KEY_STUD_R = 16, 56.0, 12.0, 1040.0, 1018.0      # key bars: width, depth into the core, back radius, stud circle
KEY_ANG = [11.25 + 22.5 * i for i in range(KEYS)]
TB_R, TB_D, TB_HOLE = 975.0, 30, 37.0                       # insulated through bolts
TB_ANG = [22.5 * i for i in range(KEYS)]
FINGER, FINGER_W, CLAMP_T, CLAMP_R = 32.0, 20.0, 70.0, 1066.0
WEDGE_Z = (628.0, 638.0, 12.5)                              # wedge groove: inner and outer radius on the slot centre line, half width


@memo
def packet(bore, od, slots, w, r_slot, wedge, key_w, key_d, key_ang, tb_r, tb_hole, tb_ang, length):
    """One lamination packet, axis along +X from x = 0. Inner outline runs round the bore through every slot and wedge groove."""
    v = lambda r, t: Vector(0, r * math.cos(t), r * math.sin(t))
    e, h, step = [], w / 2, 2 * math.pi / slots
    r0, (ra, rb, hw) = bore / 2, wedge
    ub = math.sqrt(r0 * r0 - h * h)
    prof = [(ub, -h), (ra, -h), (ra + 3.5, -hw), (rb, -hw), (rb, -h), (r_slot, -h), (r_slot, h), (rb, h), (rb, hw), (ra + 3.5, hw), (ra, h), (ub, h)]
    a0 = math.asin(h / r0)
    for i in range(slots):
        c, s = math.cos(i * step), math.sin(i * step)
        q = [Vector(0, a * c - b * s, a * s + b * c) for a, b in prof]
        e += [Edge.make_line(q[j], q[j + 1]) for j in range(len(q) - 1)]
        e.append(Edge.make_three_point_arc(q[-1], v(r0, (i + 0.5) * step), v(r0, (i + 1) * step - a0)))
    inner = Wire(e)
    e, R, kh, kb = [], od / 2, key_w / 2, key_w / 2 + 4
    ks = sorted(math.radians(k) for k in key_ang)
    ak = math.asin(kh / R)
    for i, k in enumerate(ks):
        c, s = math.cos(k), math.sin(k)
        u = math.sqrt(R * R - kh * kh)
        q = [Vector(0, a * c - b * s, a * s + b * c) for a, b in ((u, -kh), (R - key_d, -kb), (R - key_d, kb), (u, kh))]
        e += [Edge.make_line(q[j], q[j + 1]) for j in range(3)]
        nx = ks[(i + 1) % len(ks)] + (2 * math.pi if i == len(ks) - 1 else 0)
        e.append(Edge.make_three_point_arc(q[3], v(R, (k + nx) / 2), v(R, nx - ak)))
    outer = Wire(e)
    hol = [Wire.make_circle(tb_hole / 2, Plane(origin=v(tb_r, math.radians(t)), x_dir=(0, 1, 0), z_dir=(1, 0, 0))) for t in tb_ang]
    return Solid.extrude(Face(outer, [inner, *hol]), Vector(length, 0, 0))


@memo
def key_bar(core, finger, clamp, key_w, key_d, r_core, r_back, r_stud, stud_d, tail):
    """Bar behind the core: a dovetail that locates every lamination, a back that is welded to the frame ribs, threaded ends."""
    h, b = key_w / 2, key_w / 2 + 4
    u = math.sqrt(r_core**2 - h * h)
    f = Face(Wire.make_polygon([Vector(-finger, y, z) for y, z in ((r_core - key_d, -b), (u, -h), (r_back, -h), (r_back, h), (u, h), (r_core - key_d, b))], close=True))
    body = Solid.extrude(f, Vector(core + 2 * finger, 0, 0))
    end = lambda x, d: rod(stud_d, clamp + tail).moved(Location((x, r_stud, 0), (0, 90 * d, 0)))
    return fuse(body, end(core + finger - 1e-6, 1), end(-finger + 1e-6, -1))


def core(s: Sub):
    s.say("Stacking the stator core: 21 packs of 0.35 mm steel sheet with 20 air gaps between them for cooling.")
    p = packet(GEN.bore, GEN.core_od, GEN.slots, GEN.slot_w, R_SLOT, WEDGE_Z, KEY_W, KEY_D, tuple(KEY_ANG), TB_R, TB_HOLE, tuple(TB_ANG), PK)
    s.add("Stator core packet", p, [rot(0, x) for x in PK_X], mat="LAM", pn="GN-101", tol=0.8, mass=p.volume * 7650e-9 * 0.95,
          note=f"{round(PK / 0.35 * 0.95)} layers of 0.35 mm sheet, each layer 12 overlapping segments, insulated so eddy currents cannot cross from sheet to sheet. "
               "96 slots for the winding, dovetails at the back for the key bars.")
    mids = [x + PK for x in PK_X[:-1]]
    pw = W.PITCH
    s.add("Duct spacer, tooth", box(0, GEN.duct_w, 632, 950, -2.5, 2.5), [rot((i + 0.5) * pw, x) for x in mids for i in range(GEN.slots)], mat="304L", pn="GN-102",
          note="Spot welded to a 0.65 mm end sheet. Holds the 8 mm cooling gap open against the core clamping force. Not magnetic, so it does not heat up.")
    s.add("Duct spacer, core back", box(0, GEN.duct_w, 768, 950, -2.5, 2.5), [rot(i * pw, x) for x in mids for i in range(GEN.slots)], mat="304L", pn="GN-103")
    s.add("Duct washer", tube(48, TB_HOLE, GEN.duct_w).moved(Location((0, TB_R, 0), (0, 90, 0))), [rot(a, x) for x in mids for a in TB_ANG], mat="304L", pn="GN-104",
          note="Carries the bolt clamping force across the cooling gap.")
    h_ = lambda r: 20 + (FINGER - 20) * min(1.0, (r - 634) / 126)
    f = fuse(meridian_slab([(0, 634), (20, 634), (h_(658), 658), (0, 658)], 14.0), meridian_slab([(0, 652), (h_(652), 652), (FINGER, 760), (FINGER, 990), (0, 990)], FINGER_W))      # ends 3 mm short of the key bars
    s.add("Tooth pressing finger", f, [at_end(sd, (i + 0.5) * pw) for _, _, sd in ENDS for i in range(GEN.slots)], mat="304L", pn="GN-105",
          note="One on every tooth. Without it the tips of the teeth would work loose, hum and wear through the winding insulation.")
    cl = rev([(FINGER, 778), (FINGER, CLAMP_R), (FINGER + CLAMP_T, CLAMP_R), (FINGER + CLAMP_T, 806), (FINGER + CLAMP_T - 6, 800), (FINGER + 8, 778)])
    ax_hole = lambda r, a, d: Solid.make_cylinder(d / 2, CLAMP_T + 4).moved(Location((FINGER - 2, *pol(r, a)), (0, 90, 0)))
    cl = cut(cl, *[ax_hole(KEY_STUD_R, a, 45) for a in KEY_ANG], *[ax_hole(TB_R, a, TB_HOLE) for a in TB_ANG])
    for _, _, sd in ENDS:
        s.add(f"Core clamping plate, {'exciter' if sd < 0 else 'drive'} end", cut(cl, *clamp_taps(sd)), at_end(sd), mat="A572-50", pn="GN-106" if sd < 0 else "GN-111",
              note="70 mm plate. Squeezes the whole stack at about 1.2 MPa through the fingers so no sheet can move.")
    kb = key_bar(GEN.core, FINGER, CLAMP_T, KEY_W, KEY_D, R_CORE, KEY_R, KEY_STUD_R, 42, 55.0)
    s.add("Core key bar", kb, [rot(a, XN) for a in KEY_ANG], mat="42CrMo4", pn="GN-107",
          note="Sixteen bars locate the sheets, carry the core weight and the short circuit torque into the frame ribs they are welded to, and clamp the stack.")
    seat = FINGER + CLAMP_T
    nuts = [at_end(sd, a) * Location((seat, KEY_STUD_R, 0), (0, 90, 0)) for _, _, sd in ENDS for a in KEY_ANG]
    s.std("W-M42", "Washer M42, ISO 7089", lambda: washer(42), nuts, mat="8.8")
    s.std("N-M42", "Hex nut M42, ISO 4032", lambda: hex_nut(42), [q * Location((0, 0, ISO[42][5])) for q in nuts], mat="8.8")
    sleeve = GEN.core + 2 * seat
    s.add("Through bolt sleeve", tube(36, TB_D + 1, sleeve).moved(Location((0, 0, 0), (0, 90, 0))), [rot(a, XN - seat) * Location((0, TB_R, 0)) for a in TB_ANG], mat="EPOXY", pn="GN-108",
          note="Insulates the bolt from the core. A bare bolt would short the sheets together and burn a hole in the core.")
    L_tb = sleeve + 2 * (6 + ISO[30][5] + ISO[30][3] + 9)
    s.add("Core through bolt M30", stud(TB_D, L_tb).moved(Location((0, 0, 0), (0, 90, 0))), [rot(a, XM - L_tb / 2) * Location((0, TB_R, 0)) for a in TB_ANG], mat="10.9", pn="GN-109",
          note="Near the back of the core, where the magnetic flux is weakest. Tightened with the core hot and checked again cold.")
    tb = [at_end(sd, a) * Location((seat, TB_R, 0), (0, 90, 0)) for _, _, sd in ENDS for a in TB_ANG]
    s.add("Insulating washer", tube(66, TB_D + 1, 6), tb, mat="EPOXY", pn="GN-110")
    s.std("W-M30", "Washer M30, ISO 7089", lambda: washer(30), [q * Location((0, 0, 6)) for q in tb], mat="8.8")
    s.std("N-M30", "Hex nut M30, ISO 4032", lambda: hex_nut(30), [q * Location((0, 0, 6 + ISO[30][5])) for q in tb], mat="8.8")


# ================================================================ end winding support positions, shared by the core plates and the winding
BRACKETS = [1.875 + 15.0 * i for i in range(24)]
BR_T, BR_S = 29.9, 52.0                                     # bracket thickness, screws each side of its plane
BR_BOLT = (832.0, 910.0)                                    # radii of the two foot screws each side


def clamp_taps(side):
    """M20 holes for the end winding brackets. Angles run the other way in the frame of the exciter end."""
    out = []
    for a in (side * q for q in BRACKETS):
        for r in BR_BOLT:
            for t in (-BR_S, BR_S):
                y, z = pol(r, a)
                c, q = math.cos(math.radians(a)), math.sin(math.radians(a))
                out.append(Solid.make_cylinder(10, 42).moved(Location((FINGER + CLAMP_T - 40, y - q * t, z + c * t), (0, 90, 0))))
    return out


# ================================================================ stator winding
PH_FIN = {"U": "red", "V": "yellow", "W": "blue"}           # phase colours on the joint caps and leads
PH_TXT = {"U": "phase U (red)", "V": "phase V (yellow)", "W": "phase W (blue)"}
CLIP_L, CLIP_T = 43.0, 4.0


def bar_end(layer, side):
    """Middle of a bar's end face for a bar whose end sits at angle 0: (e, r) and the cone directions along and out."""
    a = W.Arm(layer, side)
    p, *_ = a.at(a.length)
    e, r = abs(p[0] - (XD if side > 0 else XN)), math.hypot(p[1], p[2])
    ca, sa = math.cos(W.ALPHA), math.sin(W.ALPHA)
    return np.array([e, r]), np.array([ca, sa]), np.array([-sa, ca])


def joint_frame(side, pos):
    """Frame at a joint between a top and a bottom bar: local Z along the bars and out, local Y outward from the cone, origin
    midway between the two end faces. pos is the slot position of the joint."""
    (pt, t, _), (pb, *_) = bar_end("top", side), bar_end("bot", side)
    m = (pt + pb) / 2
    return at_end(side, W.angle_of(pos)) * Location(Plane(origin=(m[0], m[1], 0), x_dir=(0, 0, 1), z_dir=(t[0], t[1], 0)))


JOINT_D = float(np.linalg.norm(bar_end("bot", 1)[0] - bar_end("top", 1)[0]))      # distance between top and bottom bar centres at the joint


@memo
def series_clip(d, half, w, t, length):
    """Copper link brazed over both strand packs: two side plates and the block between the bars."""
    return fuse(box(-w - t, -w, -d / 2 - half, d / 2 + half, -length, 0), box(w, w + t, -d / 2 - half, d / 2 + half, -length, 0),
                box(-w, w, -d / 2 + half + 1.6, d / 2 - half - 1.6, -length, 0))


@memo
def joint_cap(d, bar_w, bar_h, bare, clip_w, clip_h, pack_w, pack_h, clip_l):
    """Moulded cap filled with mica putty, shown as one solid with the bars and link let into it."""
    c = Solid.make_box(31, d + bar_h + 12, 70).moved(Location((-15.5, -(d + bar_h + 12) / 2, -58)))
    c = c.fillet(6, c.edges().filter_by(Axis.Z))
    c = c.fillet(4, c.faces().sort_by(Axis.Z)[-1].edges())
    cuts = [box(-bar_w / 2 - 0.3, bar_w / 2 + 0.3, sg * d / 2 - bar_h / 2 - 0.3, sg * d / 2 + bar_h / 2 + 0.3, -70, 0.3 - bare) for sg in (-1, 1)]
    cuts += [box(-pack_w / 2 - 0.1, pack_w / 2 + 0.1, sg * d / 2 - pack_h / 2, sg * d / 2 + pack_h / 2, -bare - 1, 0.1) for sg in (-1, 1)]
    return cut(c, *cuts, box(-clip_w / 2 - 0.05, clip_w / 2 + 0.05, -clip_h / 2 - 0.05, clip_h / 2 + 0.05, -clip_l - 0.05, 0.05))


@memo
def spacer_block(layer, side, s0, half_l, half_h, slack, *key):
    """Glass laminate block that fills the gap between two neighbouring bars of one layer, shaped to the curve of the bars."""
    a = W.Arm(layer, side)
    g = a.spacing - W.BAR_W
    ws = []
    for q in np.linspace(s0 - half_l, s0 + half_l, 5):
        p, t, w, n = a.at(float(q))
        c, z = math.cos(math.radians(W.PITCH / 2)), math.sin(math.radians(W.PITCH / 2))
        m = np.array([[1, 0, 0], [0, c, -z], [0, z, c]])
        ws.append(W._quad(m @ p, m @ w, m @ n, g / 2 - slack, -half_h, half_h))
    return Solid.make_loft(ws)


def cone_ring(layer, side, m0, off, thick, length):
    """Hoop lying on a layer of the end winding. m0: surface length of its middle, off: distance from the bar centre surface to its
    inner face (negative: inside the layer)."""
    a = W.Arm(layer, side)
    e, r, _ = W.meridian(m0, a.r0, a.mf)
    t, n = np.array([math.cos(W.ALPHA), math.sin(W.ALPHA)]), np.array([-math.sin(W.ALPHA), math.cos(W.ALPHA)])
    p = np.array([e, r])
    q = [p + t * i * length / 2 + n * j for i, j in ((-1, off), (1, off), (1, off + thick), (-1, off + thick))]
    return rev([tuple(v) for v in q])


def arm_length_at(layer, side, m0):
    t = W.Arm(layer, side).table()[0]
    return float(np.interp(m0, t[:, 1], t[:, 0]))


RING_M = {"bot": (205.0, 372.0), "top": (228.0, 395.0)}     # surface length of the two bracing rows on each layer
RING_L, RING_T = 44.0, 26.0


def winding(s: Sub):
    s.say("Laying 192 winding bars in 96 slots. Each bar is 34 copper strands that swap places along the slot so they share the current.")
    key, owner = W.key(), W.phase_of_bar()
    slot_at = lambda i: rot(W.angle_of(i))
    for lay, base, nm in (("bot", 201, "bottom"), ("top", 205, "top")):
        ins = W.bar_insulation(lay, *key)
        for j, ph in enumerate(W.PHASES):
            s.add(f"Stator bar insulation, {nm} layer, {PH_TXT[ph]}", ins, [slot_at(i) for i in range(W.SLOTS) if owner[(i, lay)] == ph], mat="BAR", pn=f"GN-{base + j}", tol=1.5,
                  mass=ins.volume * 1.95e-6, finish="bronze", spec="Mica paper tape, epoxy impregnated under vacuum, Class F, 3.9 mm wall",
                  note="13.8 kV ground wall at 2 kV per millimetre. The end arms follow an involute, so the air gap between neighbours stays the same all the way out.")
        s.add(f"Stator bar copper in the end arms, {nm} layer", W.arm_copper(lay, *key), [slot_at(i) for i in range(W.SLOTS)], mat="CU", pn=f"GN-{base + 3}", tol=1.5,
              mass=GEN.bar_cu * (W.copper_length(lay) - GEN.core) * 8.9e-6, note="The same 34 strands as in the slot, side by side. Each column of 17 is drawn as one solid.")
    s.add("Stator bar copper in the slot, 34 strands", W.strands(*key), [rot(W.angle_of(i), XN) * Location((0, r, 0)) for r in (W.R_BOT, W.R_TOP) for i in range(W.SLOTS)], mat="CU", pn="GN-209", tol=1.5,
          mass=GEN.bar_cu * GEN.core * 8.9e-6, note="34 strands of 4.75 x 1.9 mm in two columns. Every strand passes through every position in the slot (Roebel transposition), which stops currents circulating between strands.")
    sb = GEN.core
    strip = lambda r0, r1, over, w=18.6: box(-over, sb + over, r0, r1, -w / 2, w / 2)
    every = [rot(i * W.PITCH, XN) for i in range(W.SLOTS)]
    s.add("Slot bottom filler", strip(757, 759, 30), every, mat="EPOXY", pn="GN-211")
    rtd = [i for i in range(W.SLOTS) if i % 8 == 4]         # one slot in the middle of every phase belt
    sep = strip(693, 707, 40)
    s.add("Slot separator", sep, [q for i, q in enumerate(every) if i not in rtd], mat="EPOXY", pn="GN-212",
          note="Keeps the two bars 14 mm apart. The deep slot raises the reactance to 17 %, which limits short circuit current.")
    groove = box(-41, sb * 0.5 + 126, 703.7, 707.1, -5.2, 5.2)
    s.add("Slot separator with sensor groove", cut(sep, groove), [every[i] for i in rtd], mat="EPOXY", pn="GN-213")
    s.add("Winding temperature detector", fuse(box(sb * 0.5 - 125, sb * 0.5 + 125, 703.8, 706.8, -5, 5), Solid.make_cylinder(1.4, sb * 0.5 - 124 + 60).moved(Location((-60, 705.3, 0), (0, 90, 0)))),
          [every[i] for i in rtd], mat="EPOXY", finish="red", pn="GN-214", kind="buy", spec="Pt100, 3 wire, in a 250 mm glass laminate strip",
          note="Twelve, four in each phase, buried between the bars at the middle of the core where the copper is hottest.")
    s.add("Slot top filler", strip(639.2, 643, 30), every, mat="EPOXY", pn="GN-215")
    s.add("Ripple spring", ripple(300.0, 18.6, 1.2, 0.65, 30.0), [q * Location((j * 300.0, 638.0, 0)) for q in every for j in range(6)], mat="EPOXY", finish="composite", pn="GN-216",
          spec="Corrugated carbon loaded glass laminate", note="Pressed nearly flat by the wedge. It springs back as the insulation shrinks with age, so the bars stay tight.")
    s.add("Slot wedge", stator_wedge(), [q * Location((j * 180.0 + 0.25, 0, 0)) for q in every for j in range(10)], mat="EPOXY", pn="GN-217",
          note="Driven into the dovetail groove in 180 mm lengths. Holds the bars against 120 Hz magnetic forces.")
    s.say("Brazing the bar ends together: every top bar meets the bottom bar 20 slots further round.")
    clip = series_clip(JOINT_D, 18.6, 5.65, CLIP_T, CLIP_L)
    cap = joint_cap(JOINT_D, W.BAR_W + 1.4, W.BAR_H + 1.4, W.L_BARE, 19.4, JOINT_D + 37.3, 11.2, 40.2, CLIP_L)
    where = [(sd, p, ph) for sd in (1, -1) for p, ph in W.clip_positions(sd)]
    s.add("Bar joint link", clip, [joint_frame(sd, p) for sd, p, _ in where], mat="CU", pn="GN-221", note="Brazed with silver alloy to the strands of both bars.")
    for j, ph in enumerate(W.PHASES):
        s.add(f"Joint cap, {PH_TXT[ph]}", cap, [joint_frame(sd, p) for sd, p, q in where if q == ph], mat="EPOXY", finish=PH_FIN[ph], pn=f"GN-{222 + j}", tol=0.8,
              spec="Moulded glass polyester cap filled with mica putty", note="Coloured by phase so the connection can be followed. Eight coils of one phase sit side by side under each pole.")
    s.say("Bracing the end windings against short circuit forces with glass rings, blocks and brackets.")
    n = 230
    for _, _, sd in ENDS:
        en = "exciter end" if sd < 0 else "drive end"
        for k in (0, 1):
            row = "inner" if k == 0 else "outer"
            for lay in ("bot", "top"):
                n += 1
                b = spacer_block(lay, sd, arm_length_at(lay, sd, RING_M[lay][k]), 20.0, 21.0, 0.18, *key)
                s.add(f"Bar spacer block, {'bottom' if lay == 'bot' else 'top'} layer, {row} row, {en}", b, [slot_at(i) for i in range(W.SLOTS)], mat="EPOXY", pn=f"GN-{n}", tol=1.0,
                      note="Wrapped in resin soaked felt when fitted, so it fills the gap exactly once cured.")
    for k in (0, 1):
        row = "inner" if k == 0 else "outer"
        s.add(f"Outer bracing ring, {row}", cone_ring("bot", 1, RING_M["bot"][k], W.BAR_H / 2 + 1.0, RING_T, RING_L), [at_end(sd) for _, _, sd in ENDS], mat="EPOXY", finish="ceramic", pn=f"GN-{241 + k}",
              spec="Wound glass roving and epoxy", note="Takes the outward burst force on the end turns during a short circuit.")
        s.add(f"Ring between layers, {row}", cone_ring("top", 1, RING_M["top"][k], W.BAR_H / 2 + 0.3, JOINT_D - W.BAR_H - 0.6, RING_L), [at_end(sd) for _, _, sd in ENDS], mat="EPOXY", finish="ceramic", pn=f"GN-{243 + k}",
              spec="Wound glass roving and epoxy")
    s.add("Inner bracing ring", cone_ring("top", 1, RING_M["top"][1], -W.BAR_H / 2 - 1.0 - 22, 22, 36), [at_end(sd) for _, _, sd in ENDS], mat="EPOXY", finish="ceramic", pn="GN-245",
          spec="Wound glass roving and epoxy", note="Stops the top layer being pulled in toward the rotor.")


@memo
def ripple(length, width, height, sheet, pitch):
    """Corrugated strip, crests along the width. Local X along the slot, local Y the height."""
    n = int(length / pitch) * 8
    amp, x = (height - sheet) / 2, np.linspace(0.2, length - 0.2, n + 1)
    y = height / 2 + amp * np.sin(2 * np.pi * x / pitch)
    pts = [(a, b - sheet / 2) for a, b in zip(x, y)] + [(a, b + sheet / 2) for a, b in zip(x[::-1], y[::-1])]
    return extrude_poly([(float(a), float(b)) for a, b in pts], width).moved(Location((0, 0, -width / 2)))


def stator_wedge():
    ra, rb, hw = WEDGE_Z
    h, c = GEN.slot_w / 2 - 0.2, 0.2
    sec = [(ra + c, -h), (ra + 3.5 + c, -hw + c), (rb - 0.02, -hw + c), (rb - 0.02, hw - c), (ra + 3.5 + c, hw - c), (ra + c, h)]
    f = Face(Wire.make_polygon([Vector(0, a, b) for a, b in sec], close=True))
    return Solid.extrude(f, Vector(179.5, 0, 0))


# ================================================================ phase connections at the exciter end
TRACK = {1: 934.0, 2: 966.0, 3: 998.0, 4: 1030.0}           # middle radius of the four circuit rings
RING_E = (385.0, 445.0)                                     # axial band of the ring copper, from the core end
RING_H, TAPE = 10.0, 5.0                                    # ring copper thickness, taped wall
F_E, S_E = (464.0, 476.0), (496.0, 508.0)                   # planes in which the straps from bottom bars and top bars rise
STRAP_W = 30.0
LEAD_D, LEAD_OD = 36.0, 46.0                                # round leads: copper, over the insulation
RING_OF = {("U", 0): 1, ("V", 1): 2, ("W", 1): 1, ("U", 2): 2, ("V", 0): 3, ("W", 0): 4, ("U", 1): 3, ("V", 2): 4, ("W", 2): 3}   # jumper -> track
LEAD_TRACK = {("W", "line"): 2, ("U", "neutral"): 4, ("V", "neutral"): 1, ("W", "neutral"): 2}
PALM_Y = 1036.0                                             # middle of the flattened lead ends, from the machine axis
LEAD_YZ = {("U", "line"): (PALM_Y, 590.0), ("V", "line"): (PALM_Y, 740.0), ("W", "line"): (PALM_Y, 890.0),               # where each lead runs along the frame
           ("W", "neutral"): (PALM_Y, -490.0), ("V", "neutral"): (960.0, -600.0), ("U", "neutral"): (890.0, -700.0)}
LEAD_AT = {k: (math.degrees(math.atan2(z, y)), math.hypot(y, z)) for k, (y, z) in LEAD_YZ.items()}                          # the same as angle and radius


def turned(e, r, deg):
    """Point in machine axes at the exciter end."""
    return (XN - e, *pol(r, deg))


def ring_arc(e0, e1, r0, r1, a0, a1, hollow=None):
    """Arc of rectangular section around the axis at the exciter end, from angle a0 to a1."""
    x0, x1 = XN - e1, XN - e0
    f = Face(Wire.make_polygon([(x0, 0, r0), (x1, 0, r0), (x1, 0, r1), (x0, 0, r1)], close=True),
             [Wire.make_polygon([(x0 + hollow, 0, r0 + hollow), (x1 - hollow, 0, r0 + hollow), (x1 - hollow, 0, r1 - hollow), (x0 + hollow, 0, r1 - hollow)], close=True)] if hollow else [])
    return Solid.revolve(f, a1 - a0, Axis.X).moved(Location((0, 0, 0), (a0 - 90, 0, 0)))


GAP = 0.3                                                   # drawn clearance between a conductor and its tape


def _lug(layer, r_foot, top=None, foot_to=390.0, w=STRAP_W, g=0.0):
    """Copper strap brazed to one bar end and rising to a ring foot (or to radius `top` for a lead). Outline in (e, r). g grows it all round."""
    p, t, n = bar_end(layer, -1)
    a, b = p + n * (19.4 + g), p - n * (19.4 + g)
    e0, e1 = F_E if layer == "bot" else S_E
    e0, e1, foot_to, w = e0 - g, e1 + g, foot_to - g, w + 2 * g
    if top is None:
        o = [tuple(b), (e1, b[1] + 6), (e1, r_foot + RING_H + g), (foot_to, r_foot + RING_H + g), (foot_to, r_foot - g), (e0, r_foot - g), (e0, a[1] + 8), tuple(a)]
        rd = {2: 14, 5: 4}
    else:
        o, rd = [tuple(b), (e1, b[1] + 6), (e1, top + g), (e0, top + g), (e0, a[1] + 8), tuple(a)], None
    body = meridian_slab(o, w, rd)
    grip = [box(-CLIP_L - g, 0.01, -18.6 - g, 18.6 + g, sg * 7.65 - 2 - g, sg * 7.65 + 2 + g).moved(Location(Plane(origin=(*p, 0), x_dir=(*t, 0), z_dir=(0, 0, 1)))) for sg in (-1, 1)]
    return fuse(body, *grip)


def _lug_tape(layer, r_foot, copper, top=None, extra=None):
    """Taped and filled insulation around a strap, the bar end and the ring joint. extra: (outside, inside) of a strap that carries on from it."""
    p, t, n = bar_end(layer, -1)
    fr = Location(Plane(origin=(*p, 0), x_dir=(*t, 0), z_dir=(0, 0, 1)))
    boot = box(-58, 8, -31, 31, -20, 20).moved(fr)
    e0, e1 = F_E if layer == "bot" else S_E
    b = p - n * 19.4
    lo = b[1] - 2
    if top is None:
        o = [(e0 - 5, lo), (e1 + 5, lo), (e1 + 5, r_foot + 15), (RING_E[0] - 5, r_foot + 15), (RING_E[0] - 5, r_foot - 15), (RING_E[1] + 5, r_foot - 15), (RING_E[1] + 5, r_foot - 5), (e0 - 5, r_foot - 5)]
        rd = {2: 18}
    else:
        o, rd = [(e0 - 5, lo), (e1 + 5, lo), (e1 + 5, top), (e0 - 5, top)], None
    m = fuse(meridian_slab(o, 40.0, rd), boot, *([extra[0]] if extra else []))
    bar = box(-70, -W.L_BARE, -W.BAR_H / 2 - 0.8, W.BAR_H / 2 + 0.8, -W.BAR_W / 2 - 0.8, W.BAR_W / 2 + 0.8).moved(fr)
    pack = box(-W.L_BARE - 1, 0.1, -20.0, 20.0, -5.65, 5.65).moved(fr)
    tools = [fuse(copper, *extra[1:2]) if extra else copper, bar, pack, *(extra[2:] if extra else [])]
    if top is None:
        tools.append(ring_section(r_foot))
    return cut(m, *tools)


def ring_section(r_foot, half=30.0):
    """Room for the ring copper end inside the taped joint (a little long, so it opens toward the ring)."""
    c = r_foot - RING_H / 2
    e0, e1, h = RING_E[0] - GAP, RING_E[1] + GAP, RING_H / 2 + GAP
    s = rev([(e0, c - h), (e1, c - h), (e1, c + h), (e0, c + h)], 2 * math.degrees(half / c))
    return s.moved(Location((0, 0, 0), (-90 - math.degrees(half / c), 0, 0)))


@memo
def lug(layer, track, top, part, *key):
    r = (TRACK[track] + RING_H / 2) if track else None
    return _lug(layer, r, top) if part == "copper" else _lug_tape(layer, r, _lug(layer, r, top, g=GAP), top)


@memo
def exit_strap(track, top, part, *key):
    """Strap from a ring end out to a round lead, in the plane beyond the rings."""
    r, (e0, e1) = TRACK[track] + RING_H / 2, F_E
    strap = lambda g: meridian_slab([(e1 + g, r - g), (e1 + g, top + g), (e0 - g, top + g), (e0 - g, r + RING_H + g), (390 - g, r + RING_H + g), (390 - g, r - g)], 44.0 + 2 * g, {0: 14, 3: 4})
    if part == "copper":
        return strap(0.0)
    c = strap(GAP)
    o = meridian_slab([(e1 + 5, r - 5), (e1 + 5, top + 5), (e0 - 5, top + 5), (e0 - 5, r + 15), (RING_E[0] - 5, r + 15), (RING_E[0] - 5, r - 15), (RING_E[1] + 5, r - 15), (RING_E[1] + 5, r - 5)], 54.0, {0: 18})
    return cut(o, c, ring_section(r, 40.0), Solid.make_cylinder(LEAD_D / 2 + GAP, 30).moved(Location((e0 - 30, top - 26, 0), (0, 90, 0))))


def ribbon(P, w, ext, a, b):
    """Flat strap cut from plate: outline along the points (radius, sideways) with mitred corners, thickness from a to b along the shaft."""
    P = [np.array(q, float) for q in P]
    u = [(q - p) / np.linalg.norm(q - p) for p, q in zip(P, P[1:])]
    P[0], P[-1] = P[0] - u[0] * 0.1, P[-1] + u[-1] * (26 + ext)
    n = [np.array([-q[1], q[0]]) for q in u]
    side = []
    for sg in (-1, 1):
        row = [P[0] + n[0] * sg * w / 2]
        for i in range(1, len(P) - 1):
            m = n[i - 1] + n[i]
            row.append(P[i] + m * sg * w / 2 / (1 + float(n[i - 1] @ n[i])))
        side.append(row + [P[-1] + n[-1] * sg * w / 2])
    pts = side[0] + side[1][::-1]
    return Solid.extrude(Face(Wire.make_polygon([(a, float(r), float(z)) for r, z in pts], close=True)), Vector(b - a, 0, 0))


@memo
def lead_riser(layer, pts, part, *key):
    """Riser of a line lead: up from its bar end, then sideways to its own run. pts: (radius, angle from the bar end) in the frame of the exciter end."""
    e0, e1 = F_E if layer == "bot" else S_E
    P = [(r * math.cos(math.radians(d)), r * math.sin(math.radians(d))) for r, d in pts]
    r0 = P[0][0]
    if part == "copper":
        return fuse(_lug(layer, None, r0), ribbon(P, 40.0, 0, e0, e1))
    hole = Solid.make_cylinder(LEAD_D / 2 + GAP, 30).moved(Location((e0 - 30, *P[-1]), (0, 90, 0)))
    return _lug_tape(layer, None, _lug(layer, None, r0, g=GAP), r0, (ribbon(P, 50.0, 5, e0 - 5, e1 + 5), ribbon(P, 40.0 + 2 * GAP, GAP, e0 - GAP, e1 + GAP), hole))


def lead_paths():
    """Corner points and bend radii of the six round leads in machine axes, from the strap to the middle of the terminal palm."""
    xl, zl, zn = [p[0][0] for p in L.GEN_LINE], L.GEN_LINE[0][0][2] - ZG, L.GEN_NEUTRAL[0][0][2] - ZG
    at = lambda who, e: turned(e, LEAD_AT[who][1], LEAD_AT[who][0])
    out = {}
    for ph, x in zip("UVW", xl):
        w = (ph, "line")
        out[w] = [at(w, S_E[0] if ph == "U" else F_E[0]), (x, *LEAD_YZ[w]), (x, PALM_Y, zl)], [72]
    out[("W", "neutral")] = [at(("W", "neutral"), F_E[0]), (xl[0], *LEAD_YZ[("W", "neutral")]), (xl[0], PALM_Y, zn)], [72]
    for ph, x, z in (("V", xl[1], -500.0), ("U", xl[2], -530.0)):
        w = (ph, "neutral")
        out[w] = [at(w, F_E[0]), (x, *LEAD_YZ[w]), (x, PALM_Y, z), (x, PALM_Y, zn)], [70, 80]
    return out


FLAT = 112.0                                                # length of the flattened end, palm and transition


@memo
def lead_rod(pts, radii, d, inner, trim, start, *key):
    """Round lead or its insulation along the corner points, cut short at the far end where the palm begins and by `start` at the strap."""
    pts = [tuple(p) for p in pts]
    pts[0] = tuple(Vector(*pts[0]) + (Vector(*pts[1]) - Vector(*pts[0])).normalized() * start)
    a, b = Vector(*pts[-2]), Vector(*pts[-1])
    pts[-1] = tuple(b - (b - a).normalized() * trim)
    return sweep_tube(pts, d, inner, list(radii))


@memo
def lead_palm(d, trim, *key):
    """End of a round lead forged flat, with four bolt holes. Local Z along the lead toward the terminal, local Y across the flat."""
    h, w = 6.0, 42.5
    cuts = (200, 215, 325, 340, 380, 395, 505, 520, 560)     # the circle is split so that it pairs with the eight edges of the flat section
    q = lambda a: Vector(d / 2 * math.cos(math.radians(a)), d / 2 * math.sin(math.radians(a)), -trim)
    circ = Wire([Edge.make_three_point_arc(q(a), q((a + b) / 2), q(b)) for a, b in zip(cuts, cuts[1:])])
    top = outline([(-w, -h), (w, -h), (w, h), (-w, h)], 5.5).moved(Location((0, 0, -trim + 50)))
    trans = Solid.make_loft([circ, top], True)
    plate = Solid.extrude(Face(outline([(-w, -h), (w, -h), (w, h), (-w, h)], 5.5)), Vector(0, 0, trim - 50 + 42)).moved(Location((0, 0, -trim + 50)))
    p = fuse(trans, plate)
    return cut(p, *[Solid.make_cylinder(6.75, 20).moved(Location((x, 10, z), (90, 0, 0))) for x in (-22, 22) for z in (-22, 22)])


def connections(s: Sub):
    s.say("Connecting the 96 coils into three phases. Nine jumpers link the pole groups, six leads go out to the terminals.")
    key = (*W.key(), TRACK[1], TRACK[2], TRACK[3], TRACK[4], RING_E, RING_H, TAPE, F_E, S_E, STRAP_W)
    lugs, exits = {}, {}
    arcs = []
    where = lambda tag: W.angle_of(W.end_position(tag))
    for ph in W.PHASES:
        c = W.CIRCUIT[ph]
        for j, (a, b) in enumerate(c["jumpers"]):
            tr = RING_OF[(ph, j)]
            a0, a1 = where(a), where(b)
            a1 += 360 if a1 < a0 else 0
            arcs.append((ph, tr, a0, a1, f"jumper {a} to {b}"))
            for t in (a, b):
                lugs.setdefault((t[0], tr, ph), []).append(where(t))
        for kind in ("line", "neutral"):
            tr = LEAD_TRACK.get((ph, kind))
            if tr:
                a0, a1 = where(c[kind]), LEAD_AT[(ph, kind)][0]
                a0 -= 360 if a0 - a1 > 180 else 0
                lugs.setdefault((c[kind][0], tr, ph), []).append(where(c[kind]))
                exits[(ph, kind)] = (tr, a1)
                arcs.append((ph, tr, min(a0, a1), max(a0, a1), f"{kind} lead"))
    n = 800
    for ph, tr, a0, a1, what in sorted(arcs, key=lambda q: (q[1], q[0], q[2])):
        r, d = TRACK[tr], math.degrees(STRAP_W / 2 / TRACK[tr])
        end, lead = math.degrees(24.0 / r), "lead" in what
        far = math.degrees(22 / r)                           # the end under an exit strap is a little longer than the end under a riser
        exit_low = lead and abs(a0 - LEAD_AT[(ph, what.split()[0])][0]) < 1e-6
        x0, x1 = (far if exit_low else d), (far if lead and not exit_low else d)
        t0, t1 = (math.degrees(28.0 / r) if exit_low else end), (math.degrees(28.0 / r) if lead and not exit_low else end)
        nm = f"Circuit ring {tr}, {what}, {PH_TXT[ph]}"
        n += 1
        s.add(nm, ring_arc(*RING_E, r - 5, r + 5, a0 - x0, a1 + x1), G, mat="CU", pn=f"GN-{n}", tol=1.0,
              note="60 x 10 mm copper bent to the radius. " + ("Carries the lead round to the terminal side." if lead else "Joins two pole groups of the same phase, 90 degrees apart."))
        n += 1
        s.add(f"{nm}: insulation", ring_arc(RING_E[0] - TAPE, RING_E[1] + TAPE, r - 5 - TAPE, r + 5 + TAPE, a0 + t0, a1 - t1, hollow=TAPE - GAP), G, mat="EPOXY", finish=PH_FIN[ph], pn=f"GN-{n}", tol=1.0,
              spec="Mica tape and glass armour tape, 5 mm wall, 13.8 kV")
    for (t, tr, ph), angs in sorted(lugs.items()):
        lay, nm = ("top", "top bar") if t == "S" else ("bot", "bottom bar")
        at = [at_end(-1, q) for q in angs]
        n += 1
        s.add(f"Riser, {nm} to ring {tr}, {PH_TXT[ph]}", lug(lay, tr, None, "copper", *key), at, mat="CU", pn=f"GN-{n}", tol=0.8, note="Brazed to the bar strands at one end and lapped onto the ring at the other.")
        n += 1
        s.add(f"Riser insulation, {nm} to ring {tr}, {PH_TXT[ph]}", lug(lay, tr, None, "tape", *key), at, mat="EPOXY", finish=PH_FIN[ph], pn=f"GN-{n}", tol=0.8, spec="Hand applied mica tape and putty, 13.8 kV")
    for (ph, kind), (tr, a1) in exits.items():
        r = LEAD_AT[(ph, kind)][1]
        n += 1
        s.add(f"Exit strap, ring {tr} to {kind} lead, {PH_TXT[ph]}", exit_strap(tr, r + 26, "copper", *key), at_end(-1, a1), mat="CU", pn=f"GN-{n}")
        n += 1
        s.add(f"Exit strap insulation, {kind} lead, {PH_TXT[ph]}", exit_strap(tr, r + 26, "tape", *key), at_end(-1, a1), mat="EPOXY", finish=PH_FIN[ph], pn=f"GN-{n}", spec="Hand applied mica tape and putty, 13.8 kV")
    # the U and V line leads leave straight from their bar ends
    for j, (ph, tag, lay, nm, mid) in enumerate((("U", "S0", "top", "top bar", []), ("V", "F11", "bot", "bottom bar", [(1092.0, 0.0), (1105.0, 1.0)]))):
        a0, (a1, r1) = where(tag), LEAD_AT[(ph, "line")]
        d = a0 - a1                                          # sideways is minus angle at this end
        pts = [(1040.0, 0.0)] + ([(r, d * f) for r, f in mid] or [(1060.0, 0.0)]) + [(r1, d)]
        pts = tuple((round(r, 3), round(q, 4)) for r, q in pts)
        s.add(f"Riser, {nm} to line lead, {PH_TXT[ph]}", lead_riser(lay, pts, "copper", *key), at_end(-1, a0), mat="CU", pn=f"GN-{891 + 2 * j}", note="Cut from 12 mm copper plate and brazed to the first bar of the phase.")
        s.add(f"Riser insulation, line lead, {PH_TXT[ph]}", lead_riser(lay, pts, "tape", *key), at_end(-1, a0), mat="EPOXY", finish=PH_FIN[ph], pn=f"GN-{892 + 2 * j}", spec="Hand applied mica tape and putty, 13.8 kV")
    paths = lead_paths()
    m = 0
    for ph in W.PHASES:
        for kind in ("line", "neutral"):
            pts, radii = tuple(tuple(round(float(v), 3) for v in q) for q in paths[(ph, kind)][0]), tuple(paths[(ph, kind)][1])
            m += 1
            s.add(f"{kind.capitalize()} lead, {PH_TXT[ph]}", lead_rod(pts, radii, LEAD_D, 0.0, FLAT, 0.0), G, mat="CU", pn=f"GN-{600 + m}", note="36 mm round copper, 1.2 A per square millimetre at full load.")
            s.add(f"{kind.capitalize()} lead insulation, {PH_TXT[ph]}", lead_rod(pts, radii, LEAD_OD, LEAD_D + 2 * GAP, FLAT + 2.0, TAPE), G, mat="EPOXY", finish=PH_FIN[ph], pn=f"GN-{610 + m}", spec="Mica tape and glass armour tape, 5 mm wall, 13.8 kV")
    ends = []
    for ph in W.PHASES:
        for kind in ("line", "neutral"):
            a, b = np.array(paths[(ph, kind)][0][-2]), np.array(paths[(ph, kind)][0][-1])
            u = (b - a) / np.linalg.norm(b - a)
            ends.append(G * Location(Plane(origin=tuple(b), x_dir=tuple(np.cross((0, 1, 0), u)), z_dir=tuple(u))))
    s.add("Lead palm", lead_palm(LEAD_D, FLAT), ends, mat="CU", pn="GN-607", note="The round lead is forged flat and bolted to the terminal bushing, then taped over.")


def cone_line(off):
    """Radius at axial distance e on a line parallel to the bottom layer, `off` outside its bar centres."""
    e0, r0, _ = W.meridian(300.0, W.R_BOT, W.M_FLARE["bot"])
    return lambda e: r0 + off / math.cos(W.ALPHA) + (e - e0) * math.tan(W.ALPHA)


def _ring_pocket(k):
    a = W.Arm("bot", 1)
    e, r, _ = W.meridian(RING_M["bot"][k], a.r0, a.mf)
    t, n = np.array([math.cos(W.ALPHA), math.sin(W.ALPHA)]), np.array([-math.sin(W.ALPHA), math.cos(W.ALPHA)])
    p, h = np.array([e, r]), RING_L / 2 + 0.3
    lo, hi = W.BAR_H / 2 - 6, W.BAR_H / 2 + 1.0 + RING_T + 0.2
    return [tuple(p + t * i * h + n * j) for i, j in ((-1, lo), (1, lo), (1, hi), (-1, hi))]


@memo
def bracket(rings, *key):
    """Glass laminate gusset in the plane of the shaft. rings=True adds the comb for the four circuit rings."""
    f0, f = FINGER + CLAMP_T, cone_line(W.BAR_H / 2 + 12.0)
    e_s = f0 + 52
    pts = [(f0, 808), (e_s, 808), (e_s, max(808.01, f(e_s))), (376, f(376))]
    if rings:
        pts += [(382, f(376) + 6), (382, 912), (455, 912), (455, 1062), (310, 1062), (f0 + 70, 934), (f0, 934)]
        rad = {4: 0, 8: 60, 9: 30}
    else:
        pts += [(376, 938), (f0 + 70, 934), (f0, 934)]
        rad = {4: 20}
    b = meridian_slab(pts, BR_T, rad)
    cuts = [meridian_slab(_ring_pocket(k), BR_T + 2) for k in (0, 1)]
    if rings:
        cuts += [box(RING_E[0] - TAPE - 0.4, 460, r - RING_H / 2 - TAPE - 0.3, r + RING_H / 2 + TAPE + 0.3, -20, 20) for r in TRACK.values()]
        cuts += [Solid.make_cylinder(6, 46).moved(Location((410, r, 0), (0, 90, 0))) for r in COMB_BOLT]
    cuts += [Solid.make_cylinder(8.75, BR_T + 2).moved(Location((e, r, -BR_T / 2 - 1))) for e, r in CLEAT_BOLT]
    return cut(b, *cuts)


CLEAT_BOLT = [(FINGER + CLAMP_T + 40, r) for r in (840.0, 902.0)]
COMB_BOLT = (918.0, 1050.0)


def supports(s: Sub):
    n_, d_ = [at_end(-1, a) for a in BRACKETS], [at_end(1, a) for a in BRACKETS]
    s.add("End winding bracket, exciter end", bracket(True, RING_M["bot"], RING_L, RING_T, tuple(TRACK.values()), *W.key()), n_, mat="EPOXY", pn="GN-251",
          note="Glass laminate, so there is no metal near the high voltage end turns. The comb at the end holds the four circuit rings apart.")
    s.add("End winding bracket, drive end", bracket(False, RING_M["bot"], RING_L, RING_T, tuple(TRACK.values()), *W.key()), d_, mat="EPOXY", pn="GN-252",
          note="Glass laminate. Holds the bracing rings, which hold the bars.")
    s.add("Circuit ring retaining strip", cut(box(455, 463, 910, 1062, -15, 15), *[Solid.make_cylinder(6.75, 12).moved(Location((453, r, 0), (0, 90, 0))) for r in COMB_BOLT]), n_, mat="EPOXY", pn="GN-253")
    bolts(s, 12, [q * Location((463, r, 0), (0, 90, 0)) for q in n_ for r in COMB_BOLT], L=50, nut=False, grade="A2-70")
    f0, h = FINGER + CLAMP_T, BR_T / 2 + 0.05
    cl = fuse(box(f0, f0 + 10, 810, 932, h, h + 59), box(f0, f0 + 72, 810, 932, h, h + 10))
    cl = cl.fillet(8, [e for e in cl.edges().filter_by(Axis.Y) if abs(e.center().X - f0 - 10) < 0.1 and abs(e.center().Z - h - 10) < 0.1])
    cl = cut(cl, *[Solid.make_cylinder(11, 14).moved(Location((f0 - 2, r, BR_S), (0, 90, 0))) for r in BR_BOLT],
             *[Solid.make_cylinder(8.75, 14).moved(Location((e, r, h - 2))) for e, r in CLEAT_BOLT],
             *[Solid.extrude(Face(outline([(f0 + 40, r), (f0 + 72, r + q * 28), (f0 + 80, r + q * 28), (f0 + 80, r - q * 10), (f0 + 40, r - q * 10)])), Vector(0, 0, 14)).moved(Location((0, 0, h - 2)))
               for r, q in ((810, 1), (932, -1))])             # corners off, clear of the inner bracing ring
    both = n_ + d_
    mir = [q * Location((0, 2 * 871.0, 0), (180, 0, 0)) for q in n_ + d_]       # turned over about the middle radius: the cleat is symmetric
    s.add("Bracket cleat", cl, both + mir, mat="304L", pn="GN-254", note="Angle bolted to the clamping plate. Not magnetic, because it sits in the stray field of the end winding.")
    scr = [q * Location((f0 + 10.02, r, t), (0, 90, 0)) for q in n_ + d_ for r in BR_BOLT for t in (-BR_S, BR_S)]
    bolts(s, 20, scr, L=45, nut=False, grade="A2-70")
    bolts(s, 16, [q * Location((e, r, h + 10.02)) for q in n_ + d_ for e, r in CLEAT_BOLT], grip=2 * h + 20.04, grade="A2-70")


# ================================================================ rotor
R_ROT = GEN.rotor_od / 2
SLOT_PITCH = 360.0 / 52                                     # 40 of 52 slot pitches are wound, three are left solid at each pole
POLE0 = 90.0 - 6 * SLOT_PITCH                               # puts one slot exactly at the top, so a cut through the axis shows the coil
POLES = [POLE0 + 90 * i for i in range(4)]
PSI = [(2 + k) * SLOT_PITCH for k in range(5)]              # half angle of each coil
RS_W, RS_H = GEN.rslot_w, GEN.rslot_h
R_RB = R_ROT - RS_H                                         # slot bottom
SUB_W, SUB_H = 20.0, 30.0                                   # cooling channel under the slot
R_LAND, LAND = 575.0, 50.0                                  # shrink seat of the retaining ring
RING_OD, OVER = 1210.0, 420.0                               # retaining ring outside, overhang past the body
TURNS, CU_W, CU_T, TURN_P = 11, GEN.field_w, GEN.field_t, 8.5
R_CU = [564.0 - CU_T / 2 - i * TURN_P for i in range(TURNS)]          # middle radius of each turn, top first
A_COIL = [75.0 + 54.0 * k for k in range(5)]                # axial position of each coil's end arc, from the body end
A_LEG, RHO = 30.0, 40.0                                     # end of the straight bar, corner radius of the end turns
VENTS = 12
VENT_X = [XN + LAND + (GEN.core - 2 * LAND) / VENTS * (i + 0.5) for i in range(VENTS)]
SHAFT = [(-6075.0, 120.0), (-5525.0, 170.0), (-5265.0, 240.0), (-5085.0, 300.0), (-4945.0, 370.0)]      # start of each step, radius: exciter end
SHAFT_D = [(-2305.0, 370.0), (-2165.0, 300.0), (-1985.0, 240.0), (-1725.0, 170.0), (-1385.0, 180.0)]    # end of each step, radius: drive end
FL_T, BORE = 60.0, 60.0
E_ROT = (-6200.0, 0, 0)                                     # rotor slides out toward the exciter
EXC_STUD_X = -5950.0                                        # where the bore leads come out to the rectifier


def rotor_slot_profile():
    """Half outline of a slot as (radius, half width), from the surface down."""
    return [(R_ROT, RS_W / 2), (597.0, RS_W / 2), (590.0, 23.0), (R_LAND, 23.0), (R_LAND, RS_W / 2), (R_RB, RS_W / 2), (R_RB, SUB_W / 2), (R_RB - SUB_H, SUB_W / 2)]


@memo
def rotor_forging(prof, poles, psi, r_rot, land, r_land, shaft, shaft_d, fl_t, bore, flange, x_face, xn, xd, x_bore_end, studs_at, version):
    """One piece: body with 40 milled slots and cooling channels, both shaft ends, and the coupling flange."""
    v = lambda r, w, a: Vector(xn, r * math.cos(a) - w * math.sin(a), r * math.sin(a) + w * math.cos(a))
    ang = sorted(math.radians(p + s * q) % (2 * math.pi) for p in poles for q in psi for s in (-1, 1))
    h0 = prof[0][1]
    ub = math.sqrt(r_rot**2 - h0**2)
    pf = [(ub, h0)] + list(prof[1:])
    e, n = [], len(ang)
    for i, a in enumerate(ang):
        q = [v(r, -w, a) for r, w in pf] + [v(r, w, a) for r, w in pf[::-1]]
        e += [Edge.make_line(q[j], q[j + 1]) for j in range(len(q) - 1)]
        b = ang[(i + 1) % n] + (2 * math.pi if i == n - 1 else 0)
        d = math.asin(h0 / r_rot)
        m, z = (a + b) / 2, b - d
        e.append(Edge.make_three_point_arc(q[-1], Vector(xn, r_rot * math.cos(m), r_rot * math.sin(m)), Vector(xn, r_rot * math.cos(z), r_rot * math.sin(z))))
    body = Solid.extrude(Face(Wire(e)), Vector(xd - xn, 0, 0))
    lands = [rev([(x0, r_land), (x1, r_land), (x1, r_rot + 5), (x0, r_rot + 5)]) for x0, x1 in ((xn - 1, xn + land), (xd - land, xd + 1))]
    lock = [rev([(x - 4, r_land - 2), (x + 4, r_land - 2), (x + 4, r_land + 1), (x - 4, r_land + 1)]) for x in (xn + 25, xd - 25)]
    body = cut(body, *lands, *lock)
    pts, k = [(shaft[0][0], bore / 2), (shaft[0][0], shaft[0][1] - 4), (shaft[0][0] + 4, shaft[0][1])], {}
    for (x, r), (x0, r0) in zip(shaft[1:], shaft):
        k[len(pts)] = 10 if r > 350 else 8 if r0 == 170 else 16      # fillet at the foot of every step, kept clear of the bearing shell on the journal
        pts += [(x, r0), (x, r - 3), (x + 3, r)]
    pts += [(xn, shaft[-1][1]), (xn, 0), (x_bore_end, 0), (x_bore_end, bore / 2)]
    left = rev(pts, radii=k)
    o, sp = flange["od"] / 2, flange["spigot"] / 2
    pts, k = [(xd, 0), (xd, shaft_d[0][1])], {}
    for (x, r), nx in zip(shaft_d, shaft_d[1:]):
        if nx[1] < r:
            k[len(pts) + 2] = 8 if nx[1] == 170 else 16
            pts += [(x - 3, r), (x, r - 3), (x, nx[1])]
        else:
            pts += [(x - 3, r), (x - 3, r + 7), (x, nx[1])]
    f0 = x_face - fl_t
    k[len(pts)] = 18
    pts += [(f0, shaft_d[-1][1]), (f0, o - 2), (f0 + 2, o), (x_face - 2, o), (x_face, o - 2), (x_face, sp), (x_face + 7, sp), (x_face + 8, sp - 1), (x_face + 8, 0)]
    right = rev(pts, radii=k)
    s = fuse(left, body, right)
    tools = [Solid.make_cylinder(21.5, fl_t + 4).moved(Location((f0 - 2, *pol(flange["bc"] / 2, 360 * i / flange["bolts"])), (0, 90, 0))) for i in range(flange["bolts"])]
    for x, a in studs_at:                                    # field lead studs: insulated hole into the bore, wider at the top for the gland
        tools += [Solid.make_cylinder(19, 400).moved(frame((x, 0, 0), (0, *pol(1, a)))), Solid.make_cylinder(24, 60).moved(frame((x, *pol(340, a)), (0, *pol(1, a))))]
    tools += [Solid.make_cylinder(13, 200).moved(frame((EXC_STUD_X, 0, 0), (0, *pol(1, a)))) for x, a in studs_at]
    tools += [Solid.make_cylinder(6, 36).moved(Location((shaft[0][0] - 1, *pol(85, 60 * i)), (0, 90, 0))) for i in range(6)]
    for x, d in ((shaft[-1][0], 1), (shaft_d[0][0], -1)):    # fan hub screws in the shoulder of the largest step
        tools += [Solid.make_cylinder(8, 34).moved(Location((x if d > 0 else x - 34, *pol(FAN_BC, 30 * i)), (0, 90, 0))) for i in range(12)]
    for x in (-4200.0, (xn + xd) / 2, -3050.0):               # tapped balance holes in the solid pole faces
        tools += [Solid.make_cylinder(12, 50).moved(frame((x, *pol(r_rot - 45, a)), (0, *pol(1, a)))) for a in poles]
    return cut(s, *tools)


LEAD_A = 50.0                                               # field lead studs: distance from the body end
LEAD_ANG = (POLES[0] + PSI[0], POLES[0] + PSI[0] + 180.0)    # their angles
FAN_BC = 340.0


# ---------------------------------------------------------------- field coils
class Route:
    """Path of a flat copper strip on a cylinder: corner points (axial distance from the body, angle) with rounded corners."""

    def __init__(self, pts, r, rho=RHO, ramp=None):
        self.r, self.ramp = r, ramp
        P = [np.array([a, r * math.radians(f)]) for a, f in pts]
        self.seg, cur = [], P[0]                            # each piece: length, start, heading, curvature
        for i in range(1, len(P)):
            d = P[i] - P[i - 1]
            u = d / np.linalg.norm(d)
            h = math.atan2(u[1], u[0])
            if i < len(P) - 1:
                w = P[i + 1] - P[i]
                w = w / np.linalg.norm(w)
                turn = math.atan2(u[0] * w[1] - u[1] * w[0], u @ w)
                t = rho * math.tan(abs(turn) / 2)
            else:
                turn = t = 0.0
            end = P[i] - u * t
            ln = float((end - cur) @ u)
            if ln < -1e-6:
                raise ValueError(f"no room for the corner at {pts[i]}: short by {-ln:.1f} mm")
            self.seg.append((ln, cur, h, 0.0))
            if turn:
                self.seg.append((rho * abs(turn), end, h, math.copysign(1 / rho, turn)))
                cur = P[i] + w * t
        self.length = sum(q[0] for q in self.seg)

    def at(self, s):
        for ln, p, h, k in self.seg:
            if s <= ln + 1e-9 or (ln, p, h, k) is self.seg[-1]:
                if k:
                    a = h + k * s
                    q = p + np.array([math.sin(a) - math.sin(h), math.cos(h) - math.cos(a)]) / k
                else:
                    a, q = h, p + s * np.array([math.cos(h), math.sin(h)])
                break
            s -= ln
        f = q[1] / self.r
        r = self.r
        if self.ramp:
            f0, f1, dr = self.ramp                          # radius changes by dr as the angle goes from f0 to f1 degrees
            x = min(1.0, max(0.0, (math.degrees(f) - f0) / (f1 - f0)))
            r += dr * x * x * (3 - 2 * x)
        n, et, ex = np.array([0, math.cos(f), math.sin(f)]), np.array([0, -math.sin(f), math.cos(f)]), np.array([1.0, 0, 0])
        return np.array([q[0], 0, 0]) + r * n, math.cos(a) * ex + math.sin(a) * et, -math.sin(a) * ex + math.cos(a) * et, n


def strip(route, w=CU_W, t=CU_T):
    """Solid strip along a route, built piece by piece: flat legs, fitted corners and true arcs about the shaft."""
    cuts, x = [0.0], 0.0
    for ln, p, h, k in route.seg:
        if ln < 1e-6:
            continue
        arc = not k and abs(abs(h) - math.pi / 2) < 1e-6
        if arc and route.ramp:                               # split an arc where the layer change starts and ends
            for f in route.ramp[:2]:
                q = (route.r * math.radians(f) - p[1]) * math.copysign(1, h)
                if 1 < q < ln - 1:
                    cuts.append(x + q)
        x += ln
        cuts.append(x)
    cuts = sorted(cuts)
    sec = lambda q: (lambda p, a, n: W._quad(p, a, n, w / 2, -t / 2, t / 2))(*[route.at(q)[i] for i in (0, 2, 3)])
    faces = []
    for a, b in zip(cuts, cuts[1:]):
        (p, ta, wa, na), (_, tm, *_), (_, tb, wb, nb) = route.at(a + 1e-7), route.at((a + b) / 2), route.at(b - 1e-7)
        bend = max(math.degrees(math.acos(min(1, float(ta @ tb)))), math.degrees(math.acos(min(1, float(na @ nb)))))
        r0, r1 = (math.hypot(*route.at(q)[0][1:]) for q in (a, b))
        if bend < 0.05:
            faces += W._sleeve([sec(a), sec(b)], True)
        elif abs(tm[0]) < 1e-6 and abs(r0 - r1) < 1e-6:      # arc at constant radius and axial position
            turn = math.degrees(math.atan2(float(np.cross(na, nb)[0]), float(na @ nb)))
            body = Solid.revolve(Face(sec(a)), turn, Axis.X) if turn > 0 else Solid.revolve(Face(sec(b)), -turn, Axis.X)
            ends = [Face(sec(a)).center(), Face(sec(b)).center()]
            faces += [f for f in body.faces() if min((f.center() - c).length for c in ends) > 0.5]
        else:
            m = max(4, round((b - a) / 9) + 1)
            faces += W._sleeve([sec(float(q)) for q in np.linspace(a, b, m)])
    return W._close(faces + [Face(sec(0.0)), Face(sec(route.length))])


RAMP_ODD, RAMP_EVEN = (-6.5, -1.5), (4.6, 10.5)             # where the turns step down one layer, degrees from the pole centre
CROSS = (3.6, -2.5)                                         # where a conductor crosses from one coil to the next


@memo
def end_turns(k, end, a_k, psi, r_cu, leg, rho, pitch, ramps, version):
    """End turns of coil k at one end, one solid per turn. At the drive end every turn closes on its own layer, at the exciter end it
    moves on to the next layer, which is what makes a coil out of eleven turns."""
    out = []
    odd = k % 2 == 0                                        # coils 1, 3 and 5 are wound from the bottom up
    for i in range(len(r_cu)):
        pts = [(leg, -psi), (a_k, -psi), (a_k, psi), (leg, psi)]
        if end == "D":
            out.append(strip(Route(pts, r_cu[i], rho)))
        elif i < len(r_cu) - 1:
            hi, lo = r_cu[i], r_cu[i + 1]                    # layers i and i + 1
            f0, f1 = ramps[0] if odd else ramps[1]
            r0, dr = (hi, lo - hi) if odd else (lo, hi - lo)
            out.append(strip(Route(pts, r0, rho, (f0, f1, dr))))
    return Compound(children=out)


@memo
def coil_link(pts, r, rho, version):
    return strip(Route(list(pts), r, rho))


def sector(a0, a1, r0, r1, f0, f1):
    """Piece of a ring in the frame of a rotor end: axial range, radius range, angle range about the pole centre."""
    f = Face(Wire.make_polygon([(a0, r0, 0), (a1, r0, 0), (a1, r1, 0), (a0, r1, 0)], close=True))
    return Solid.revolve(f, f1 - f0, Axis.X).moved(Location((0, 0, 0), (f0, 0, 0)))


def rotor(s: Sub):
    s.say("Forging the 18 tonne rotor shaft in one piece, then milling 40 slots for the field winding.")
    studs_at = tuple((XN - LEAD_A, q) for q in LEAD_ANG)
    fg = rotor_forging(tuple(rotor_slot_profile()), tuple(POLES), tuple(PSI), R_ROT, LAND, R_LAND, tuple(SHAFT), tuple(SHAFT_D), FL_T, BORE, L.LS_FLANGE, L.GEN_FLANGE_X, XN, XD,
                       XN - 20.0, studs_at, 13)
    s.add("Rotor forging", fg, G, mat="26NiCrMoV", pn="GN-301", tol=1.2, explode=E_ROT,
          note="One vacuum degassed forging, 4.75 m long. Four solid pole faces, ten winding slots per pole, coupling flange forged on. Bored and ultrasonically tested before machining.")
    vent = lambda w, h0, h1, ln=36.0: [box(x - ln / 2, x + ln / 2, -w / 2, w / 2, h0, h1) for x in VENT_X]
    slots = [rot(p + q * f) for p in POLES for f in PSI for q in (-1, 1)]
    up = Location((0, 0, 0), (-90, 0, 0))                    # parts drawn with the radius along +Z are turned onto angle 0
    place = [q * up for q in slots]
    x0, x1 = XN - 6, XD + 6
    lin = extrude_poly([(-16.95, 467.1), (16.95, 467.1), (16.95, 570.9), (15.1, 570.9), (15.1, 468.7), (-15.1, 468.7), (-15.1, 570.9), (-16.95, 570.9)], x1 - x0)
    lin = lin.moved(Location(Plane(origin=(x0, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0))))
    s.add("Rotor slot liner", cut(lin, *vent(8, 460, 469)), place, mat="EPOXY", pn="GN-311", explode=E_ROT, spec="Glass and aramid paper laminate, Class F", note="Insulates the coil from the forging.")
    s.add("Rotor slot bottom strip", cut(box(x0, x1, -15, 15, 468.8, 471), *vent(8, 460, 480)), place, mat="EPOXY", pn="GN-312", explode=E_ROT)
    bar = cut(box(XN - A_LEG, XD + A_LEG, -CU_W / 2, CU_W / 2, -CU_T / 2, CU_T / 2), *vent(6, -10, 10))
    s.add("Field conductor, slot length", bar, [q * Location((0, 0, r)) for q in place for r in R_CU], mat="CU", pn="GN-313", explode=E_ROT, finish="copper", spec="Hard drawn silver bearing copper 30 x 8 mm",
          note="Eleven per slot with 0.5 mm insulation between them. Air rises from the channel under the slot through the punched openings, straight against the copper.")
    s.add("Rotor slot top strip", cut(box(x0, x1, -15, 15, 564.2, 570.9), *vent(8, 560, 575)), place, mat="EPOXY", pn="GN-314", explode=E_ROT)
    s.add("Damper strip", cut(box(XN - 55, XD + 55, -16.5, 16.5, 571.05, R_LAND - 0.3), *vent(10, 565, 580), *[box(x - 4.2, x + 4.2, -20, 20, R_LAND - 2, 580) for x in (XN + 25, XD - 25)]), place, mat="CU", pn="GN-315", explode=E_ROT, spec="Copper chromium strip, silver plated ends",
          note="Full length bar under the wedges. Carries the currents that unbalanced loads and grid disturbances induce in the rotor surface, so the steel does not overheat.")
    lw = (GEN.core - 2 * LAND) / 6
    wedge = extrude_poly([(-16.85, 604.6), (-16.85, 597.1), (-22.85, 590.1), (-22.85, 575.2), (22.85, 575.2), (22.85, 590.1), (16.85, 597.1), (16.85, 604.6)], lw - 0.6)
    wedge = wedge.moved(Location(Plane(origin=(XN + LAND + 0.3, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0))))
    wedge = cut(wedge, *[Solid.make_cylinder(11, 40).moved(Location((x, 0, 570))) for x in VENT_X[:2]])
    s.add("Rotor slot wedge", wedge, [q * Location((lw * j, 0, 0)) for q in place for j in range(6)], mat="BRONZE", pn="GN-316", explode=E_ROT, spec="CuNi2Si, precipitation hardened, 450 MPa yield",
          note="Holds 11 copper turns against 2,200 times gravity. The holes let the cooling air out into the air gap.")
    s.say("Winding the four field coils: five coils of eleven turns on each pole.")
    ver = 5
    for k in range(5):
        r_ = tuple(R_CU)
        s.add(f"Field coil {k + 1} end turns, drive end", end_turns(k, "D", A_COIL[k], PSI[k], r_, A_LEG, RHO, TURN_P, (RAMP_ODD, RAMP_EVEN), ver), [at_end(1, q) for q in POLES], mat="CU", pn=f"GN-{321 + k}", tol=1.0,
              explode=E_ROT, note="Bent on edge and brazed to the straight bars outside the slots.")
        s.add(f"Field coil {k + 1} end turns, exciter end", end_turns(k, "N", A_COIL[k], PSI[k], r_, A_LEG, RHO, TURN_P, (RAMP_ODD, RAMP_EVEN), ver), [at_end(-1, q) for q in POLES], mat="CU", pn=f"GN-{326 + k}", tol=1.0,
              explode=E_ROT, note="Each turn steps down one layer here, which joins the eleven turns in series.")
    n_ = [at_end(-1, q) for q in POLES]
    link = lambda pts, r: coil_link(tuple(pts), r, RHO, ver)
    top, bot = R_CU[0], R_CU[-1]
    for j, k in ((0, 0), (1, 2)):
        s.add(f"Coil link {k + 1} to {k + 2}, top layer", link([(A_LEG, PSI[k]), (A_COIL[k], PSI[k]), (A_COIL[k], CROSS[0]), (A_COIL[k + 1], CROSS[1]), (A_COIL[k + 1], -PSI[k + 1]), (A_LEG, -PSI[k + 1])], top),
              n_, mat="CU", pn=f"GN-{331 + j}", explode=E_ROT, note="The last top turn of one coil runs on into the next coil.")
    for j, k in ((0, 1), (1, 3)):
        s.add(f"Coil {k + 1} lower tail", link([(A_LEG, PSI[k]), (A_COIL[k], PSI[k]), (A_COIL[k], PSI[k] - 8.2)], bot), n_, mat="CU", pn=f"GN-{333 + 2 * j}", explode=E_ROT)
        s.add(f"Coil {k + 2} lower tail", link([(A_LEG, -PSI[k + 1]), (A_COIL[k + 1], -PSI[k + 1]), (A_COIL[k + 1], -PSI[k + 1] + 8.2)], bot), n_, mat="CU", pn=f"GN-{334 + 2 * j}", explode=E_ROT)
        s.add(f"Coil link {k + 1} to {k + 2}, under the coils", link([(A_COIL[k], PSI[k] - 3.3), (A_COIL[k], CROSS[0]), (A_COIL[k + 1], CROSS[1]), (A_COIL[k + 1], -PSI[k + 1] + 3.3)], bot - TURN_P + 0.2), n_, mat="CU",
              pn=f"GN-{337 + j}", explode=E_ROT, note="Brazed under the lowest turns, where the ring does not press on it.")
    s.add("Pole inner tail", link([(A_LEG, -PSI[0]), (A_COIL[0], -PSI[0]), (A_COIL[0], -PSI[0] + 6.4)], bot), n_, mat="CU", pn="GN-339", explode=E_ROT)
    s.add("Pole outer tail", box(A_LEG, 330, top - CU_T / 2, top + CU_T / 2, -CU_W / 2, CU_W / 2), [q * Location((0, 0, 0), (PSI[4], 0, 0)) for q in n_], mat="CU", pn="GN-340", explode=E_ROT)
    d = math.degrees(CU_W / 2 / 540)
    s.add("Pole connector, outer", sector(318, 328, 520, top - CU_T / 2, PSI[4] - 90 - d, PSI[4] + d), [at_end(-1, POLES[i]) for i in (0, 2)], mat="CU", pn="GN-341", explode=E_ROT,
          note="Joins the coils of neighbouring poles in opposite directions, so the poles alternate north and south.")
    d = math.degrees(CU_W / 2 / 466.5)
    s.add("Pole connector, inner", sector(A_COIL[0] - 15, A_COIL[0] + 15, 462.5, 470.5, -PSI[0] - 90 - d, -PSI[0] + d), at_end(-1, POLES[1]), mat="CU", pn="GN-342", explode=E_ROT)


def leg_gap(f0, f1, a0, a1, r0=471.6, r1=563.0):
    """Block that fills the wedge shaped gap between two neighbouring coil sides outside the slots."""
    h = CU_W / 2 + 0.15
    q = lambda f, u, w: (u * math.cos(math.radians(f)) - w * math.sin(math.radians(f)), u * math.sin(math.radians(f)) + w * math.cos(math.radians(f)))
    pts = [q(f0, r0, h), q(f0, r1, h), q(f1, r1, -h), q(f1, r0, -h)]
    return Solid.extrude(Face(Wire.make_polygon([(a0, *p) for p in pts], close=True)), Vector(a1 - a0, 0, 0))


FAN_RIM, FAN_TIP, FAN_N, FAN_FOOT = 497.0, 606.0, 20, 17.0
FAN_A = 495.0                                               # middle of the fan blades, from the body end


@memo
def fan_hub(hand, version):
    h = rev([(420, 318), (420, 360), (442, 360), (446, 356), (446, 324), (479, 322), (487, 330), (487, 470), (479, 478), (452, 481), (452, 504), (538, 504), (538, 481), (509, 478), (501, 470), (501, 330),
             (509, 322), (532, 320), (532, 300), (438, 300)])
    flats = [box(440, 550, -90, 90, FAN_RIM, FAN_RIM + 20).moved(Location((0, 0, 0), (360 / FAN_N * i, 0, 0))) for i in range(FAN_N)]
    port = [Solid.make_cylinder(47, 40).moved(Location((475, *pol(405, 36 * i)), (0, 90, 0))) for i in range(10)]
    scr = [Solid.make_cylinder(8.75, 40).moved(Location((415, *pol(FAN_BC, 30 * i)), (0, 90, 0))) for i in range(12)]
    turn = [Location((0, 0, 0), (360 / FAN_N * i, 0, 0)) * Location((FAN_A + dx, dy * hand, 0)) for i in range(FAN_N) for dx, dy in FAN_SCREW]
    bl = [Solid.make_cylinder(6.75, 40).moved(q * Location((0, 0, FAN_SEAT - 5))) for q in turn]
    spot = [Solid.make_cylinder(14, 20).moved(q * Location((0, 0, FAN_SEAT - 20))) for q in turn]
    return cut(h, *flats, *port, *scr, *bl, *spot)


FAN_OUT = 74.4                                              # blade outlet angle at mid height, degrees from the shaft direction
FAN_SCREW = ((-14.0, 52.0), (14.0, -52.0))                  # blade screws: along the flow, sideways
FAN_SEAT = 479.5                                            # spot faced seat of the blade screws inside the rim


@memo
def fan_blade(hand, b_hub, b_tip, axial, r0, r1, tc, version):
    """Cast blade with its foot. Local X with the air flow, Z outward; hand flips it for the fan at the other end."""
    from ..airfoil import section
    ws = []
    for r in np.linspace(r0 + 6, r1 + 6, 5):
        f = (r - r0) / (r1 - r0)
        bi, bo = b_hub[0] + (b_tip[0] - b_hub[0]) * f, b_hub[1] + (b_tip[1] - b_hub[1]) * f
        pts, _ = section(axial * (1.06 - 0.12 * f), bi, bo, tc * (1.2 - 0.4 * f), n=16, te=2.4)
        p3 = [Vector(float(x), float(y) * hand, float(r)) for x, y in pts]
        ws.append(Wire([Edge.make_spline(p3), Edge.make_line(p3[-1], p3[0])]))
    b = Solid.make_loft(ws)
    keep = rev([(-80, r0), (-80, r1), (80, r1), (80, r0)])
    b = _single(b.intersect(keep))
    foot = slab([(-26, -68), (26, -68), (26, 68), (-26, 68)], FAN_FOOT, 10).moved(Location((0, 0, FAN_RIM)))
    foot = cut(foot, *[Solid.make_cylinder(6, 20).moved(Location((dx, dy * hand, FAN_RIM - 1))) for dx, dy in FAN_SCREW])
    return fuse(foot, b)


def rotor_ends(s: Sub):
    s.say("Fitting the retaining rings: forged non-magnetic steel sleeves that hold the end turns at full speed.")
    er = E_ROT
    ex = {-1: (er[0] - 900.0, 0, 0), 1: (er[0] + 900.0, 0, 0)}                   # rings and fans slide off the rotor ends when pulled apart
    both = [at_end(sd) for _, _, sd in ENDS]
    per = [(sd, at_end(sd, q)) for _, _, sd in ENDS for q in POLES]
    g11 = dict(mat="EPOXY", explode=er)
    ring = rev([(-LAND, R_LAND), (-LAND, RING_OD / 2 - 3), (-LAND + 3, RING_OD / 2), (OVER - 12, RING_OD / 2), (OVER, RING_OD / 2 - 12), (OVER, R_LAND), (-LAND + 29, R_LAND),
                (-LAND + 29, R_LAND + 4), (-LAND + 21, R_LAND + 4), (-LAND + 21, R_LAND)])
    cen = rev([(OVER - 60, 440), (OVER - 60, R_LAND), (OVER, R_LAND), (OVER, 440)], radii={0: 12, 3: 12})
    cen = cut(cen, *[Solid.make_cylinder(10, 34).moved(Location((OVER - 32, *pol(520, 15 * i)), (0, 90, 0))) for i in range(24)])
    sleeve = rev([(7, 564.6), (358, 564.6), (358, 574.8), (62, 574.8), (62, 566.9), (7, 566.9)], 89.6)
    damp = rev([(7, 567.1), (60, 567.1), (60, 570.95), (7, 570.95)], 89.2)
    lock = rev([(-LAND + 21.1, R_LAND - 1.9), (-LAND + 28.9, R_LAND - 1.9), (-LAND + 28.9, R_LAND + 3.9), (-LAND + 21.1, R_LAND + 3.9)], 352)
    for (_, _, sd), at in zip(ENDS, both):
        i, en = (0, "exciter end") if sd < 0 else (1, "drive end")
        s.add(f"Retaining ring, {en}", ring, at, mat="18Mn18Cr", pn=f"GN-{351 + i}", explode=ex[sd],
              note="Heated and shrunk onto the rotor body, 1.1 mm smaller than its seat, and free of the shaft at its outer end. 18Mn18Cr resists stress corrosion, which has burst rings of older steels.")
        s.add(f"Centring ring, {en}", cen, at, mat="34CrNiMo6", pn=f"GN-{353 + i}", explode=ex[sd],
              note="Keeps the outer end of the retaining ring round. Cooling air for the rotor passes inside it. The 24 tapped holes take balance weights.")
        s.add(f"Retaining ring lock, {en}", lock, at, mat="42CrMo4", pn=f"GN-{355 + i}", explode=ex[sd], note="Split ring sprung into a groove so the retaining ring cannot walk off its seat.")
    s.add("Retaining ring insulation", sleeve, [q * Location((0, 0, 0), (90 * i, 0, 0)) for q in both for i in range(4)], pn="GN-357", finish="insulation", spec="Glass epoxy with a PTFE slip face, four segments", note="Lets the copper slide as it grows with heat.", **g11)
    s.add("Damper end ring", damp, [q * Location((0, 0, 0), (90 * i, 0, 0)) for q in both for i in range(4)], mat="CU", pn="GN-358", explode=er, spec="Copper chromium, silver plated, four segments",
          note="Joins the ends of all 40 damper strips into a cage. Speed presses it against them.")
    s.say("Packing the end turns with glass blocks so nothing can shift at speed.")
    gaps = [((-7, 0, 7), 0), ((-13, -4.3, 4.3, 13), 1), ((-19, -6.5, 6.5, 19), 2), ((-26, -13, 0, 13, 26), 3)]
    fr = [q for _, q in per]
    s.add("End turn block, body side", sector(2, A_COIL[0] - 15.3, 471.6, 553, -1.9, 1.9), [q * Location((0, 0, 0), (f, 0, 0)) for q in fr for f in (-6, 0, 6)], pn="GN-361", **g11)
    s.add("End turn block, between coils", sector(A_COIL[0] + 15.3, A_COIL[1] - 15.3, 471.6, 553, -1.7, 1.7), [q * Location((54.0 * k, 0, 0), (f, 0, 0)) for q in fr for fs, k in gaps for f in fs], pn="GN-362",
          note="Spaces the coils and leaves room for cooling air between them.", **g11)
    s.add("End turn block, outer", sector(306.4, OVER - 62, 471.6, 515, -2.5, 2.5), [q * Location((0, 0, 0), (f, 0, 0)) for q in fr for f in (-30, -10, 10, 30)], pn="GN-363", **g11)
    for k in range(4):
        b = leg_gap(PSI[k], PSI[k + 1], 7, A_COIL[k] - RHO)
        s.add(f"Coil side block {k + 1}", b, [q * m for q in fr for m in (Location(), Location((0, 0, 0), (-PSI[k] - PSI[k + 1], 0, 0)))], pn=f"GN-{364 + k}", **g11)
    s.add("Coil side block between poles", leg_gap(PSI[4], 90 - PSI[4], 7, 250), fr, pn="GN-368", **g11)
    s.say("Running the field supply through the bore of the shaft, under the bearing.")
    x0, x1 = SHAFT[0][0] + 8, XN - 22.0
    tb = tube(BORE, 52.4, x1 - x0).moved(Location((x0, YG, ZG), (0, 90, 0)))
    stud_hole = [Solid.make_cylinder(19.05, 40).moved(frame((XN - LEAD_A, YG, ZG), (0, *pol(1, a)))) for a in LEAD_ANG]
    exc_hole = [Solid.make_cylinder(13.05, 40).moved(frame((EXC_STUD_X, YG, ZG), (0, *pol(1, a)))) for a in LEAD_ANG]
    s.add("Bore lead insulation", cut(tb, *stud_hole, *exc_hole), mat="EPOXY", pn="GN-371", explode=er)
    s.add("Bore lead separator", box(x0, x1, -26, 26, -2.4, 2.4), Location((0, YG, ZG), (LEAD_ANG[0] - 90, 0, 0)), mat="EPOXY", pn="GN-372", explode=er)
    f = Face(Wire([Edge.make_line(Vector(x0, -25.8, 2.6), Vector(x0, 25.8, 2.6)), Edge.make_three_point_arc(Vector(x0, 25.8, 2.6), Vector(x0, 0, 25.95), Vector(x0, -25.8, 2.6))]))
    dbar = Solid.extrude(f, Vector(x1 - x0, 0, 0))
    dbar = cut(dbar, Solid.make_cylinder(14, 40).moved(Location((XN - LEAD_A, 0, 6))), Solid.make_cylinder(8, 40).moved(Location((EXC_STUD_X, 0, 6))))
    s.add("Field lead in the shaft bore", dbar, [Location((0, YG, ZG), (a - 90, 0, 0)) for a in LEAD_ANG], mat="CU", pn="GN-373", explode=er, note="Two half round copper bars, plus and minus, 740 A at full load.")
    st = [frame((XN - LEAD_A, YG, ZG), (0, *pol(1, a)), (1, 0, 0)) for a in LEAD_ANG]
    pin = fuse(rod(28, 441).moved(Location((0, 0, 6))), rod(35, 9).moved(Location((0, 0, 331))))
    s.add("Field lead stud", pin, st, mat="CU", pn="GN-374", explode=er, note="Screwed into the lead in the bore. The collar takes the pull from rotation.")
    s.add("Stud insulation", fuse(tube(38, 28.5, 297).moved(Location((0, 0, 30)))), st, mat="EPOXY", pn="GN-375", explode=er)
    s.add("Stud insulating washers", tube(47.6, 28.5, 8).moved(Location((0, 0, 340.5))), st, mat="EPOXY", pn="GN-376", explode=er)
    s.add("Stud gland", cut(tube(48, 32, 20), Solid.make_box(60, 7, 5).moved(Location((-30, -3.5, 15)))).moved(Location((0, 0, 349))), st, mat="42CrMo4", pn="GN-377", explode=er, note="Screwed into the shaft and locked. Holds the stud in at speed.")
    c = lambda h: meridian_slab([(-15, 0), (15, 0), (15, 5), (-10, 5), (-10, h - 5), (15, h - 5), (15, h), (-15, h)], 28.0, {0: 4, 7: 4}).moved(Location((0, 0, 0), (90, 0, 0)))
    s.add("Flexible field link", c(24.0), st[0] * Location((0, 0, 447)), mat="CU", pn="GN-378", explode=er, spec="Laminated copper leaves", note="Takes up the movement between the coils and the shaft each time the machine starts.")
    d = math.degrees(16 / 450)
    s.add("Field lead arc", sector(LEAD_A - 15, LEAD_A + 15, 447.2, 455.2, -PSI[0] - d, -PSI[0] + 90 + d), at_end(-1, POLES[3]), mat="CU", pn="GN-379", explode=er, note="Carries the last pole's tail round to the second stud, opposite the first.")
    s.add("Field lead arc joint", box(LEAD_A - 13, LEAD_A + 13, 455.4, 470.8, -13, 13), at_end(-1, POLES[3]) * Location((0, 0, 0), (-PSI[0], 0, 0)), mat="CU", pn="GN-380", explode=er)
    s.say("Fitting the two cooling fans. Each blade can be changed without taking the rotor out.")
    for (_, _, sd), at in zip(ENDS, both):
        i, en = (0, "exciter end") if sd < 0 else (1, "drive end")
        hand = 1.0 if sd < 0 else -1.0
        s.add(f"Fan hub, {en}", fan_hub(hand, 5), at, mat="6061", pn=f"GN-{381 + i}", explode=ex[sd], note="Forged aluminium, shrunk on and screwed to the shaft shoulder. The ten ports let air through to the rotor winding.")
        # air enters from outside: flow runs along local -X of the end frame, so the blade is drawn with X reversed
        b = fan_blade(hand, (78.8, FAN_OUT - 2.2), (80.5, FAN_OUT + 2.2), 25.0, FAN_RIM + FAN_FOOT - 2, FAN_TIP, 0.10, 4)
        x = (XN - FAN_A) if sd < 0 else (XD + FAN_A)
        blades = [Location(Plane(origin=(x, YG, ZG), x_dir=(-sd, 0, 0), z_dir=(0, *pol(1, 90 + 360 / FAN_N * j)))) for j in range(FAN_N)]
        s.add(f"Fan blade, {en}", b, blades, mat="A356", pn=f"GN-{383 + i}", tol=0.6, explode=ex[sd], note="Cast aluminium. The two fans are left and right handed because both push air toward the middle.")
        bs = [q * Location((dx, dy * hand, FAN_SEAT), (180, 0, 0)) for q in blades for dx, dy in FAN_SCREW]
        bolts(s, 12, bs, L=35, nut=False, grade="10.9", explode=ex[sd])
        bolts(s, 16, [at * Location((446, *pol(FAN_BC, 30 * j)), (0, 90, 0)) for j in range(12)], L=60, nut=False, grade="10.9", explode=ex[sd])
    bal = rev([(620, 240), (620, 284), (623, 287), (647, 287), (650, 284), (650, 240)])
    bal = cut(bal, *[Solid.make_cylinder(10, 40).moved(Location((615, *pol(263, 15 * i)), (0, 90, 0))) for i in range(24)])
    s.add("Balance ring", bal, both, mat="42CrMo4", pn="GN-385", explode=er, note="Shrunk on. Weights can be screwed in on site through the end shield windows, without opening the machine.")
    plug = [rot(p, x) * Location((0, R_ROT - 44, 0), (-90, 0, 0)) for x in (-4200.0, XM, -3050.0) for p in POLES]
    s.add("Balance plug M24", stud(24, 40), plug, mat="42CrMo4", pn="GN-386", explode=er, note="Three planes in the solid pole faces. Plugs are swapped for heavier ones during balancing in the factory.")


# ================================================================ bearings and end shields
XB = dict(zip((-1, 1), L.GEN_BRG_X))
JR, CLR = 170.0, 0.48                                       # journal radius, diametral clearance
BR_LOBE = JR + CLR / 2 / 0.5                                # bore radius of each lobe; preload 0.5
BR_OFF = CLR / 2                                            # each lobe centre is moved this far from the middle
SH_IN, SH_T = -165.0, 45.0                                  # end shield: inner face from the bearing centre, thickness
SH_R, SH_BC, SH_OPEN = 1112.0, 1082.0, 1050.0               # outside, bolt circle, opening in the frame behind it
SH_BOLTS = [5.0 + 10.0 * i for i in range(36)]
WIN = (640.0, 980.0, 10.5)                                  # air windows: inner and outer radius, half angle
HOUSE_BC, HOUSE_R = 430.0, 352.0
BIG = 3000.0
# Jacking oil: pocket at the bottom of the bore (length, width, depth), its drilling along the shell (y, z), and where the tube goes down (axial)
JACK, JACK_AT, JACK_U, JACK_END = (120.0, 50.0, 1.0), (14.0, -194.0), 129.0, -455.0


def brg_frame(sd):
    """Bearing frame: local X points out of the machine from the bearing centre, Z up."""
    return Location(Plane(origin=(XB[sd], YG, ZG), x_dir=(sd, 0, 0), z_dir=(0, 0, 1)))


def upper(q):
    return _single(q.intersect(box(-BIG, BIG, -BIG, BIG, 0, BIG)))


def lower(q):
    return _single(q.intersect(box(-BIG, BIG, -BIG, BIG, -BIG, 0)))


def axial(u0, u1, r, a, d):
    """Hole tool along the shaft at radius r and angle a (degrees from local +Y toward +Z)."""
    return Solid.make_cylinder(d / 2, u1 - u0).moved(Location((u0, *pol(r, a)), (0, 90, 0)))


def cyl(d, p0, p1):
    v = Vector(*p1) - Vector(*p0)
    return Solid.make_cylinder(d / 2, v.length).moved(frame(p0, tuple(v)))


def rev_path(steps):
    """Revolve an outline of straight lines and arcs about the shaft. Each step is an (axial, radius) point, or a pair (via, end) for an arc."""
    v = lambda q: Vector(q[0], 0, q[1])
    cur, e = steps[0], []
    for st in list(steps[1:]) + [steps[0]]:
        if isinstance(st[0], tuple):
            e.append(Edge.make_three_point_arc(v(cur), v(st[0]), v(st[1])))
            cur = st[1]
        else:
            e.append(Edge.make_line(v(cur), v(st)))
            cur = st
    return Solid.revolve(Face(Wire(e)), 360, Axis.X)


@memo
def shell_half(top, jr, lobe, off, version):
    """Steel half shell with a ball shaped back so it can line itself up with the shaft."""
    b = lambda u: (u, math.sqrt(235.0**2 - u * u))
    g = rev_path([(-120, 150), (-120, 212), (-60, 212), b(-60), (b(-34), b(-8)), (-8, 226), (8, 226), b(8), (b(34), b(60)), (60, 212), (120, 212), (120, 150)])   # with an oil groove round the back
    g = upper(g) if top else lower(g)
    sg = -1 if top else 1
    g = cut(g, Solid.make_cylinder(lobe + 5, 260).moved(Location((-130, 0, sg * off), (0, 90, 0))))
    g = cut(g, *[box(-75, 75, *sorted((y * 168, y * 181)), -18, 18) for y in (-1, 1)], *[cyl(16, (0, y * 165, 0), (0, y * 240, 0)) for y in (-1, 1)])   # feed pockets at the joint
    scr = [Location((u, y, 0)) for u in (-92, 92) for y in (-194, 194)]
    if top:
        g = cut(g, *[Solid.make_cylinder(8.75, 120).moved(q) for q in scr], *[Solid.make_cylinder(13.5, 120).moved(q * Location((0, 0, 40))) for q in scr], cyl(12, (40, 0, 190), (40, 0, 260)), *[cyl(8.6, (PROBE_U, *pol(150, a)), (PROBE_U, *pol(240, a))) for a in PROBE_ANG])
    else:
        g = cut(g, *[Solid.make_cylinder(8, 40).moved(q * Location((0, 0, -39))) for q in scr])
        g = cut(g, *[cyl(6.2, (u, 0, -178.5), (u, 0, -260)) for u in (-40, 40)])
        y, z = JACK_AT
        g = cut(g, cyl(6, (0, y, -160), (0, y, z)), cyl(6, (-3, y, z), (125, y, z)))      # jacking oil
    return g


@memo
def lining_half(top, lobe, off, version):
    sg = -1 if top else 1
    g = tube(2 * lobe + 10, 2 * lobe, 240).moved(Location((-120, 0, sg * off), (0, 90, 0)))
    g = upper(g) if top else lower(g)
    g = cut(g, *[box(-75, 75, *sorted((y * 160, y * 181)), -18, 18) for y in (-1, 1)])
    if top:
        return cut(g, *[cyl(8.6, (PROBE_U, *pol(150, a)), (PROBE_U, *pol(200, a))) for a in PROBE_ANG])
    a, b, c = JACK
    pocket = box(-a / 2, a / 2, -b / 2, b / 2, -200, -150).intersect(Solid.make_cylinder(lobe + c, 260).moved(Location((-130, 0, sg * off), (0, 90, 0))))
    return cut(g, _single(pocket), cyl(6, (0, JACK_AT[0], -160), (0, JACK_AT[0], -190)))


@memo
def seat_half(top, version):
    b = lambda u: (u, math.sqrt(235.06**2 - u * u))
    g = rev_path([(-60, 252), (60, 252), b(60), (b(0), b(-60))])
    g = upper(g) if top else lower(g)
    if top:
        return cut(g, cyl(12.2, (40, 0, 200), (40, 0, 270)))
    return cut(g, *[cyl(16, (0, y * 100, -200), (0, y * 170, -200)) for y in (-1, 1)], *[cyl(8, (u, 0, -220), (u, 0, -260)) for u in (-40, 40)])


@memo
def bearing_housing(top, version):
    """Cast housing half. The same casting fits both ends: it has oil bosses on both sides and the spare one is plugged."""
    g = rev([(-165, 262), (-165, 354.9), (-120, 354.9), (-120, 462), (-88, 462), (-88, HOUSE_R), (140, HOUSE_R), (140, 405), (165, 405), (165, 205), (140, 205), (140, 318),
             (50, 318), (50, 252), (-50, 252), (-50, 318), (-140, 318), (-140, 262)], radii={5: 10, 6: 10, 11: 10, 12: 10, 15: 10, 16: 10})
    lug = [box(-89, 141, *sorted((y * 335, y * 408)), -36, 36) for y in (-1, 1)]
    if top:
        extra = [cyl(70, (60, 0, 345), (60, 0, 372))]
    else:
        extra = [cyl(130, (0, 0, -300), (0, 0, -375))] + [cyl(64, (0, y * 280, -200), (0, y * 340, -200)) for y in (-1, 1)]
    g = fuse(g, *lug, *extra)
    g = upper(g) if top else lower(g)
    t = [axial(-125, -80, HOUSE_BC, 11.25 + 22.5 * i, 26) for i in range(16)] + [axial(130, 170, 385, 15 + 30 * i, 16) for i in range(12)]
    t += [cyl(26, (u, y * 378, -50), (u, y * 378, 50)) for u in (-50, 26, 102) for y in (-1, 1)]
    t += [axial(-170, -139, 282, 22.5 + 45 * i, 10) for i in range(8)] + [axial(139, 170, 222, 22.5 + 45 * i, 10) for i in range(8)]
    if top:
        t += [axial(-52, 52, 287, 90, 40), cyl(12.2, (40, 0, 240), (40, 0, 360)), cyl(20, (60, 0, 340), (60, 0, 375))]
        t += [cyl(18, (PROBE_U, *pol(160, a)), (PROBE_U, *pol(420, a))) for a in PROBE_ANG]
    else:
        t += [axial(-52, 52, 287, -90 + q, 56) for q in (-10, 10)] + [cyl(80, (0, 0, -380), (0, 0, -285))]
        t += [cyl(22, (0, y * 150, -200), (0, y * 345, -200)) for y in (-1, 1)] + [cyl(8, (u, 0, -240), (u, 0, -300)) for u in (-40, 40)]
        t += [cyl(20, (JACK_U, JACK_AT[0], -300), (JACK_U, JACK_AT[0], -365))]
    return cut(g, *t)


PROBE_U, PROBE_ANG = 105.0, (45, 135)                       # vibration probes: distance from the bearing centre, angles


@memo
def oil_seal(r_shaft, u0, u1, r_body, fl, r_flange, r_bolt, version):
    """Labyrinth ring, half. Fins run 0.3 mm off the shaft."""
    lo, hi = min(u0, u1), max(u0, u1)
    c = 0.3
    n = int((hi - lo - 4) // 11)
    pts = [(lo, r_shaft + c)]
    x = lo + 3
    for _ in range(n):
        pts += [(x, r_shaft + c), (x + 1, r_shaft + 5), (x + 4, r_shaft + 5), (x + 5, r_shaft + c)]
        x += 11
    f0, f1 = min(fl), max(fl)
    pts += [(hi, r_shaft + c)] + ([(hi, r_body), (f1, r_body), (f1, r_flange), (f0, r_flange), (f0, r_body), (lo, r_body)])
    q = []
    for p in pts:
        if not q or abs(p[0] - q[-1][0]) + abs(p[1] - q[-1][1]) > 1e-6:
            q.append(p)
    g = upper(rev(q))
    return cut(g, *[axial(f0 - 1, f1 + 1, r_bolt, 22.5 + 45 * i, 11) for i in range(4)])


@memo
def end_shield(top, version):
    """Half of the end shield: 45 mm plate with six air windows, radial ribs outside, and a bolted joint across the middle."""
    x0, x1 = SH_IN, SH_IN + SH_T
    g = tube(2 * SH_R, 710.2, SH_T).moved(Location((x0, 0, 0), (0, 90, 0)))
    r0, r1, h = WIN
    w = []
    for i in range(12):
        c = 15 + 30 * i
        pts = [pol(r0, c - h), pol(r0, c + h), pol(r1, c + h * 0.98), pol(r1, c - h * 0.98)]
        mid = pol((r1 / math.cos(math.radians(h * 0.98))), c)
        pts = [pts[0], pts[1], pts[2], mid, pts[3]]
        w.append(slab(pts, SH_T + 4, {0: 30, 1: 30, 2: 40, 4: 40}).moved(Location(Plane(origin=(x0 - 2, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0)))))
    g = cut(g, *w)
    ribs = []
    for i in range(12):
        if i % 6:
            ribs.append(extrude_poly([(x1 - 1, 470), (x1 + 70, 470), (x1 + 40, 1046), (x1 - 1, 1046)], 25).moved(Location((0, 0, 0), (30 * i, 0, 0)) * Location((0, 0, -12.5))))
    bars = [box(x1 - 1, x1 + 60, *sorted((y * 470, y * 1046)), 0 if top else -JOINT_T, JOINT_T if top else 0) for y in (-1, 1)]
    g = fuse(upper(g) if top else lower(g), *[r for r in ribs if (r.center().Z > 0) == top], *bars)
    t = [axial(x0 - 2, x1 + 2, SH_BC, a, 33) for a in SH_BOLTS] + [axial(x1 - 40, x1 + 1, HOUSE_BC, 11.25 + 22.5 * i, 24) for i in range(16)]
    t += [cyl(26, (x1 + 34, y * r, -60), (x1 + 34, y * r, 60)) for y in (-1, 1) for r in SPLIT_R]
    t += [axial(x1 - 20, x1 + 1, math.hypot(x, y), 15 + 30 * i + math.degrees(math.atan2(x, y)), 8.1) for i in range(12) for x, y in SCREEN_BOLTS]
    return cut(g, *t)


SPLIT_R = (510.0, 600.0, 700.0, 800.0, 900.0, 1000.0)
JOINT_T = 26.0                                              # joint flange of each shield half, thin enough to clear the window screens


@memo
def window_screen(version):
    """Welded wire screen in a flat frame that covers one air window."""
    r0, r1, h = WIN
    pt = lambda r, d: (r * math.sin(math.radians(d)), r * math.cos(math.radians(d)))
    o = [pt(r0 - 26, -h - 2.0), pt(r1 + 26, -h - 1.35), pt((r1 + 26) / math.cos(math.radians(h)), 0), pt(r1 + 26, h + 1.35), pt(r0 - 26, h + 2.0)]
    i = [pt(r0 + 2, -h + 0.4), pt(r1 - 6, -h + 0.2), pt((r1 - 6) / math.cos(math.radians(h)), 0), pt(r1 - 6, h - 0.2), pt(r0 + 2, h - 0.4)]
    fr = Solid.extrude(Face(outline(o), [outline(i)]), Vector(0, 0, 4))
    wide = lambda y: y * math.tan(math.radians(h)) + 3
    bars = [box(x - 1.5, x + 1.5, r0, r1 + 14, 0.5, 3.5) for x in np.arange(-150, 151, 25.0)]
    bars += [box(-wide(y), wide(y), y - 1.5, y + 1.5, 0.5, 3.5) for y in np.arange(r0 + 22, r1 - 4, 25.0)]
    keep = Solid.extrude(Face(outline([pt(r0 - 4, -h - 0.6), pt(r1 + 2, -h - 0.4), pt((r1 + 2) / math.cos(math.radians(h)), 0), pt(r1 + 2, h + 0.4), pt(r0 - 4, h + 0.6)])), Vector(0, 0, 4))
    bars = [_single(b.intersect(keep)) for b in bars]
    m = fuse(fr, *bars)
    return cut(m, *[Solid.make_cylinder(4.5, 10).moved(Location((x, y, -3))) for x, y in SCREEN_BOLTS])


SCREEN_BOLTS = [(sg * r * math.sin(math.radians(WIN[2] + 1.55 * 640 / r * 0.62 + 0.25)), r * math.cos(math.radians(WIN[2] + 1.55 * 640 / r * 0.62 + 0.25))) for sg in (-1, 1) for r in (650.0, 815.0, 975.0)]


def bearings(s: Sub):
    s.say("Setting the two oil film bearings. The shaft floats on a film 65 thousandths of a millimetre thick.")
    ver = 9
    for _, _, sd in ENDS:
        en, k = ("exciter end", 400) if sd < 0 else ("drive end", 440)
        fr = brg_frame(sd)
        lo, up = (sd * 1500.0, 0, 0), (sd * 1500.0, 0, 700.0)
        cap = (sd * 1500.0, 0, 1100.0)
        s.add(f"Bearing shell, lower half, {en}", shell_half(False, JR, BR_LOBE, BR_OFF, ver), fr, mat="A105", pn=f"GN-{k + 1}", explode=lo, spec="Forged steel S355, ball seat",
              note="340 bore, 240 long. Oil enters through the pockets at the joint on both sides. The ball shaped back lets it line up with the shaft.")
        s.add(f"Bearing metal, lower half, {en}", lining_half(False, BR_LOBE, BR_OFF, ver), fr, mat="BABBITT", pn=f"GN-{k + 2}", explode=lo,
              note="Two lobe bore: 0.48 mm clearance top to bottom, 0.96 mm side to side. The flattened shape keeps a lightly loaded shaft steady.")
        s.add(f"Bearing shell, upper half, {en}", shell_half(True, JR, BR_LOBE, BR_OFF, ver), fr, mat="A105", pn=f"GN-{k + 3}", explode=up, spec="Forged steel S355, ball seat")
        s.add(f"Bearing metal, upper half, {en}", lining_half(True, BR_LOBE, BR_OFF, ver), fr, mat="BABBITT", pn=f"GN-{k + 4}", explode=up)
        bolts(s, 16, [fr * Location((u, y, 40)) for u in (-92, 92) for y in (-194, 194)], L=70, nut=False, washers=False, cap=True, grade="8.8", explode=up)
        seat = dict(mat="EPOXY", spec="Glass epoxy laminate, tested at 1000 V",
                    note="Insulating seat. Small stray voltages along the shaft would otherwise drive a current through both oil films and pit the bearing metal. One insulated bearing breaks the loop.") if sd < 0 \
            else dict(mat="42CrMo4", note="Steel seat. This end is not insulated: the shaft is earthed here through a brush.")
        s.add(f"Bearing seat ring, lower half, {en}", seat_half(False, ver), fr, pn=f"GN-{k + 5}", explode=lo, **seat)
        s.add(f"Bearing seat ring, upper half, {en}", seat_half(True, ver), fr, pn=f"GN-{k + 6}", explode=up, **seat)
        s.add(f"Shell locating pin, {en}", cyl(12, (40, 0, 212), (40, 0, 330)), fr, mat="EPOXY" if sd < 0 else "42CrMo4", pn=f"GN-{k + 7}", explode=cap, note="Stops the shell turning with the shaft.")
        s.add(f"Bearing housing, lower half, {en}", bearing_housing(False, ver), fr, mat="GJS-400", pn=f"GN-{k + 8}", tol=0.8, explode=lo,
              note="Carries the shaft weight into the end shield. Oil pipes join only this half, so the cap lifts off without breaking a pipe.")
        s.add(f"Bearing housing cap, {en}", bearing_housing(True, ver), fr, mat="GJS-400", pn=f"GN-{k + 9}", tol=0.8, explode=cap)
        jb = [fr * Location((u, y * 378, 36)) for u in (-50, 26, 102) for y in (-1, 1)]
        bolts(s, 24, jb, grip=72, explode=cap)
        half = [Location((0, 0, 0)), Location((0, 0, 0), (180, 0, 0))]
        rs = 120.0 if sd < 0 else 180.0
        si = oil_seal(240.0, -195, -146, 261.8, (-180, -165), 300, 282, ver)
        so = oil_seal(rs, 150, 195, 204.8, (165, 180), 238, 222, ver)
        for q, h, ex in zip((0, 1), half, (cap, lo)):
            w = "upper" if q == 0 else "lower"
            s.add(f"Inner oil seal, {w} half, {en}", si, fr * h, mat="BRONZE", pn=f"GN-{k + 10 + q}", explode=ex, note="Runs 0.3 mm off the shaft. Keeps oil mist out of the cooling air.")
            s.add(f"Outer oil seal, {w} half, {en}", so, fr * h, mat="BRONZE", pn=f"GN-{k + 12 + q}", explode=ex)
            bolts(s, 10, [fr * h * Location((-180, *pol(282, 22.5 + 45 * i)), (0, -90, 0)) for i in range(4)], L=35, nut=False, explode=ex)
            bolts(s, 10, [fr * h * Location((180, *pol(222, 22.5 + 45 * i)), (0, 90, 0)) for i in range(4)], L=35, nut=False, explode=ex)
        bolts(s, 24, [fr * Location((-88, *pol(HOUSE_BC, 11.25 + 22.5 * i)), (0, 90, 0)) for i in range(16)], L=65, nut=False, explode=lo)
        s.add(f"Bearing temperature detector, {en}", fuse(cyl(6, (0, 0, -179.5), (0, 0, -300)), cyl(6, (0, 0, -299), (22, 0, -312))), [fr * Location((u, 0, 0)) for u in (-40,)] + [fr * Location((40, 0, 0), (0, 0, 180))],
              mat="316L", kind="buy", pn=f"GN-{k + 14}", explode=lo, spec="Pt100, 3 wire, duplex", note="Tip sits 3 mm behind the bearing metal at the most loaded spot. Alarm at 90 C, trip at 110 C.")
        pr = fuse(rod(8, 60), rod(18, 162).moved(Location((0, 0, 48))), rod(30, 40).moved(Location((0, 0, 210)))).moved(Location((0, 0, JR + 1.5)))
        s.add(f"Shaft vibration probe, {en}", pr, [fr * frame((PROBE_U, 0, 0), (0, *pol(1, a)), (1, 0, 0)) for a in PROBE_ANG], mat="316L", kind="buy", pn=f"GN-{k + 15}", explode=cap, spec="Eddy current proximity probe, 8 mm tip",
              note="Two at right angles, through the unloaded upper half of the bearing, 1.5 mm off the journal. They draw the path of the shaft centre inside its clearance.")
        s.add(f"Oil mist vent plug, {en}", fuse(_hex_plug(36, 14), rod(20, 24).moved(Location((0, 0, -24)))), fr * Location((60, 0, 372)), mat="316L", pn=f"GN-{k + 16}", kind="buy", explode=cap)
        spare = 1 if sd > 0 else -1                          # the oil boss on the +Y side is not used
        s.add(f"Oil boss plug, {en}", fuse(_hex_plug(36, 14), rod(22, 24).moved(Location((0, 0, -24)))), fr * frame((0, spare * 340, -200), (0, spare, 0)), mat="316L", pn=f"GN-{k + 17}", kind="buy", explode=lo)
        y, z = JACK_AT
        el = cut(box(120.05, 138, y - 12, y + 12, z - 14, z + 9), cyl(6, (119, y, z), (JACK_U, y, z)), cyl(6, (JACK_U, y, z + 3), (JACK_U, y, z - 20)))
        s.add(f"Jacking oil elbow, {en}", el, fr, mat="316L", pn=f"GN-{k + 23}", explode=lo, note="Screwed to the end of the lower shell. Leads the high pressure oil into the drilling under the bore.")
        tb = tube(10, 6, z - 14.05 - JACK_END - 25).moved(Location((JACK_U, y, JACK_END + 25)))
        s.add(f"Jacking oil tube, {en}", tb, fr, mat="316L", pn=f"GN-{k + 24}", explode=lo, spec="10 x 2 mm seamless, 316L",
              note="Before the shaft is turned slowly, oil at high pressure lifts it off the bearing metal. Shut off once the machine is up to speed.")
        s.add(f"Jacking oil bush, {en}", tube(20, 10.1, 44).moved(Location((JACK_U, y, -356))), fr, mat="EPOXY", pn=f"GN-{k + 25}", explode=lo, note="Keeps the tube off the housing" + (", so it does not bridge the insulated seat of this bearing. The hose that joins here must not conduct either." if sd < 0 else "."))
        un = cut(_hex_plug(22, 25).moved(Location((JACK_U, y, JACK_END))), cyl(6, (JACK_U, y, JACK_END - 1), (JACK_U, y, JACK_END + 26)))
        s.add(f"Jacking oil check valve, {en}", un, fr, mat="316L", kind="buy", pn=f"GN-{k + 26}", explode=lo, spec="Inline check valve, 10 mm tube, 315 bar", note="Stops the running oil film from pushing its oil back out through the tube.")
        oil_pipes(s, sd, en, k, lo)
    s.say("Hanging the end shields that carry the bearings. Air comes in through their twelve screened windows.")
    for _, _, sd in ENDS:
        en, k = ("exciter end", 501) if sd < 0 else ("drive end", 506)
        fr, lo, up = brg_frame(sd), (sd * 1500.0, 0, 0), (sd * 1500.0, 0, 700.0)
        s.add(f"End shield, lower half, {en}", end_shield(False, ver), fr, mat="A572-50", pn=f"GN-{k}", explode=lo, note="Welded from 45 mm plate. Takes 116 kN of rotor weight from the bearing into the frame.")
        s.add(f"End shield, upper half, {en}", end_shield(True, ver), fr, mat="A572-50", pn=f"GN-{k + 1}", explode=up, note="Lifts off to reach the bearing and the end winding.")
        x1 = SH_IN + SH_T
        ring = lambda sel: [fr * Location((x1, *pol(SH_BC, a)), (0, 90, 0)) for a in SH_BOLTS if sel(a)]
        bolts(s, 30, ring(lambda a: a > 180), L=90, nut=False, explode=lo)
        bolts(s, 30, ring(lambda a: a < 180), L=90, nut=False, explode=up)
        bolts(s, 24, [fr * Location((x1 + 34, y * r, JOINT_T)) for y in (-1, 1) for r in SPLIT_R], grip=2 * JOINT_T, explode=up)
        sc = window_screen(4)
        wins = [fr * Location((0, 0, 0), (30 * i + 15 - 90, 0, 0)) * Location(Plane(origin=(x1, 0, 0), x_dir=(0, -1, 0), z_dir=(1, 0, 0))) for i in range(12)]
        s.add(f"Air window screen, {en}", sc, wins, mat="304L", pn=f"GN-{k + 2}", tol=1.0, explode=(sd * 1900.0, 0, 0), note="Stops anything larger than a fingertip being drawn into the fan. Comes off for access to the balance ring.")
        bolts(s, 8, [q * Location((x, y, 4)) for q in wins for x, y in SCREEN_BOLTS], L=20, nut=False, grade="A2-70", explode=(sd * 1900.0, 0, 0))


def _hex_plug(af, h):
    r = af / math.sqrt(3)
    return extrude_poly([(r * math.cos(math.radians(60 * i)), r * math.sin(math.radians(60 * i))) for i in range(6)], h)


def oil_pipes(s, sd, en, k, ex):
    """Bearing oil supply and drain from the housing to the flanges on the -Y side."""
    x = XB[sd]
    ps, pd = (L.NOZZLE[f"GEN-N{n} {t}"][0] for n, t in ((3, "exciter end bearing supply"), (4, "exciter end bearing drain"))) if sd < 0 else \
        (L.NOZZLE[f"GEN-N{n} {t}"][0] for n, t in ((1, "drive end bearing supply"), (2, "drive end bearing drain")))
    a, b = ("GEN-N3", "GEN-N4") if sd < 0 else ("GEN-N1", "GEN-N2")
    s.add(f"Bearing oil supply pipe, {en}", pipe([(x, YG - 340.05, ps[2]), (x, ps[1] + flange_len(1), ps[2])], 1), mat="316L", pn=f"GN-{k + 20}", explode=ex, spec="NPS 1 Schedule 40, ASTM A312 TP316L",
          note=f"Ends at nozzle {a}. 36 litres a minute at 1 to 1.5 bar.")
    s.add(f"Bearing oil drain pipe, {en}", pipe([(x, YG, ZG - 375.05), (x, YG, pd[2] + 24), (x, pd[1] + flange_len(3) + 40, pd[2]), (x, pd[1] + flange_len(3), pd[2])], 3), mat="316L", pn=f"GN-{k + 21}", explode=ex, spec="NPS 3 Schedule 40, ASTM A312 TP316L",
          note=f"Ends at nozzle {b}. Runs less than half full so air can travel back above the oil.")
    s.std("FLG-1-150-40-F316L", "Weld neck flange NPS 1 Class 150, ASME B16.5", lambda: flange(1), frame(tuple(ps), (0, -1, 0)), mat="F316L", explode=ex)
    s.std("FLG-3-150-40-F316L", "Weld neck flange NPS 3 Class 150, ASME B16.5", lambda: flange(3), frame(tuple(pd), (0, -1, 0)), mat="F316L", explode=ex)
    br = box(-120, 52, -4, 4, -600, -165)
    run = -pd[1] + YG - flange_len(3) - 40                   # the drain falls 24 mm over this length
    zd = ps[2] - ZG, pd[2] - ZG + 24 * (1 - 930 / run)
    br = cut(br, cyl(34.5, (0, -9, zd[0]), (0, 9, zd[0])), cyl(92.5, (0, -9, zd[1]), (0, 9, zd[1])), box(-121, -108, -9, 9, -410, -160))      # welded to the rim only, clear of the window screen
    s.add(f"Oil pipe bracket, {en}", br, brg_frame(sd) * Location((0, -930.0 * sd, 0)), mat="A572-50", pn=f"GN-{k + 22}", explode=ex)


# ================================================================ frame
FX = (-5230.0, -2020.0)                                     # outside faces of the two frame end plates
END_T, WALL = 40.0, 25.0
FY, FTOP, FBOT, FCOR = 1180.0, 1150.0, -1136.0, (-560.0, 650.0)      # outside half width, top, bottom; lower corner: height at the side, half width at the bottom
RIBS = (-4500.0, -4140.0, -3625.0, -3110.0, -2750.0)
RIB_T, BULK, BULK_T, FOOT_RIB = 25.0, (-4627.0, -2623.0), 20.0, (-4750.0, -2500.0)
VENT_D, VENT_N = 100.0, 8                                   # holes in each bulkhead for the end winding air
FEET_X = sorted({x for x, _ in L.GEN_FEET})
# Feet, and the legs of the two end plates. calc/feet.py reads these names, so the vibration model follows the drawing
FOOT_Y, FOOT_T, GUSSET_T, FOOT_PAD_X = 1060.0, 65.0, 40.0, 250.0      # foot centre line from the axis, pad, gussets, half length of a pad
END_LEGS, END_PAD_LONG, LEG_PAD_X = True, True, 150.0       # the end plates reach down as legs; each leg shares one long pad with its foot, which ends 150 past the leg
FOOT_BACK_T, FOOT_BACK_Y = 30.0, -105.0                     # plate that closes the inner side of a foot: thickness, its middle from the foot centre line
END_GUSSET_T, END_GUSSET_X = 40.0, 235.0                    # one more gusset on every end foot, this far from its centre toward the middle of the machine
HOLD, LEG_HOLD = 150.0, 80.0                                # hold-down bolts each side of a foot centre and of a leg: the tapped pattern in the sole plates
OUTLET = (1000.0, 1500.0)
BOX_X = (-4600.0, -3200.0)                                  # terminal recesses in the +Y side
BOX_Z = {"line": (210.0, 590.0), "neutral": (-490.0, -110.0)}
PLATE_Y = 1096.0                                            # inner face of the terminal plates
XLAY = Location((0, YG, ZG))


def side_line(off=0.0):
    """The sloping lower corner of the frame as a line, moved in by off: returns (point at the side wall, point at the bottom) as (y, z)."""
    a, b = np.array([FY, FCOR[0]]), np.array([FCOR[1], FBOT])
    d = (b - a) / np.linalg.norm(b - a)
    n = np.array([d[1], -d[0]])                              # inward normal
    n = n if n @ -a > 0 else -n
    p = a + n * off
    y_side, z_bot = FY - off, FBOT + off
    f = lambda y: p[1] + (y - p[0]) * d[1] / d[0]
    g = lambda z: p[0] + (z - p[1]) * d[0] / d[1]
    return (y_side, f(y_side)), (g(z_bot), z_bot)


def section_outline(off):
    """Frame cross section, moved in by off."""
    (ys, zs), (yb, zb) = side_line(off)
    t = FTOP - off
    return [(-ys, t), (-ys, zs), (-yb, zb), (yb, zb), (ys, zs), (ys, t)]


def underside(y):
    """Height of the sloping underside of the frame at y from the axis."""
    (ys, zs), (yb, zb) = side_line(0.0)
    return zs + (y - ys) * (zb - zs) / (yb - ys)


def foot_profile():
    """Outline of a foot gusset and of the legs of the end plates: outward from the foot centre line, height from the shaft axis."""
    zt, y = L.GEN_FEET_Z - ZG + FOOT_T, FOOT_Y - 240
    return [(FY - FOOT_Y, underside(FY)), (FY - FOOT_Y, zt), (-120, zt), (-240, underside(y) - 60), (-240, underside(y))]


def crosswise(pts, x, t, inner=(), radii=None):
    """Plate standing across the shaft at X = x (its middle), outline in (y, z) from the axis. inner: Wires drawn in the same plane."""
    f = Face(outline(pts, radii), list(inner))
    return Solid.extrude(f, Vector(0, 0, t)).moved(Location(Plane(origin=(x - t / 2, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0))))


def round_(d, y=0.0, z=0.0):
    return Wire.make_circle(d / 2, Plane((y, z, 0)))


def corner_window(sg, r=1100.0, m=70.0):
    """Opening in the upper corner of a rib, outside radius r and m inside the walls."""
    y1, z1 = FY - WALL - m, FTOP - WALL - m
    a0, a1 = math.degrees(math.acos(y1 / r)) if y1 < r else 0.0, math.degrees(math.asin(z1 / r)) if z1 < r else 90.0
    a0 = max(a0, 13.0)
    arc = [pol(r + 6, a) for a in np.linspace(a1, a0, 7)]
    arc[0], arc[-1] = (math.sqrt(max(0, (r + 6) ** 2 - z1**2)), z1), (y1, math.sqrt(max(0, (r + 6) ** 2 - y1**2)))
    pts = [(y1, z1)] + arc
    return outline([(sg * y, z) for y, z in pts], {0: 40})


def lead_holes(x, d=74.0):
    """Holes for the round leads where they cross a plate at X = x."""
    out = []
    for (ph, kind), (y, z) in LEAD_YZ.items():
        end = dict(zip("UVW", (0, 1, 2)))[ph]
        end = L.GEN_LINE[end][0][0] if kind == "line" else L.GEN_LINE[2 - end][0][0]
        if x < end - 60:
            out.append((kind, y, z, d))
    return out


@memo
def frame_rib(x, t, bore, leads, recess, vents, version):
    """One cross plate of the frame."""
    pts = section_outline(WALL)
    inner = [round_(bore)]
    if vents:
        inner += [round_(vd, y, z) for y, z, vd in vents] + [round_(d, y, z) for _, y, z, d in leads]
    else:
        inner += [corner_window(1), corner_window(-1)] + [round_(d, y, z) for k, y, z, d in leads if k == "neutral"]
    p = crosswise(pts, x, t, inner)
    if recess:
        p = cut(p, *[box(x - t, x + t, PLATE_Y - 12.05, FY, a - 10.05, b + 10.05) for a, b in BOX_Z.values()])
    return p


def wall_y(pts_xz, y0, y1, holes_=(), radii=None):
    """Plate standing along the shaft: outline in (x, z), from y0 to y1."""
    f = Face(outline(pts_xz, radii), [outline(h) for h in holes_])
    return Solid.extrude(f, Vector(0, 0, y1 - y0)).moved(Location(Plane(origin=(0, y1, 0), x_dir=(1, 0, 0), z_dir=(0, -1, 0))))


def flat_plate(pts_xy, z0, z1, holes_=(), radii=None):
    f = Face(outline(pts_xy, radii), [h if isinstance(h, Wire) else outline(h, 25) for h in holes_])
    return Solid.extrude(f, Vector(0, 0, z1 - z0)).moved(Location((0, 0, z0)))


def rect(a, b, c, d):
    return [(a, c), (b, c), (b, d), (a, d)]


HATCH = ((-5000.0, -4700.0), (-2550.0, -2250.0))            # covers over the end windings, X
HATCH_Y = 420.0


def around(w, h, pitch):
    """Points round a rectangle, one on every corner, no further apart than pitch. Same rule as the hot air duct above."""
    sp = lambda ln: [-ln / 2 + ln * i / max(1, math.ceil(ln / pitch - 1e-6)) for i in range(max(1, math.ceil(ln / pitch - 1e-6)) + 1)]
    return [(x, y) for y in (-h / 2, h / 2) for x in sp(w)] + [(x, y) for x in (-w / 2, w / 2) for y in sp(h)[1:-1]]


AIR_IN = [(FX[0] + 70, -900.0), (FX[1] - 70, -900.0)]       # air temperature sensors through the top panel
AIR_OUT = [(XM - 700.0, 0.0), (XM + 700.0, 0.0)]


def stator_frame(s: Sub):
    s.say("Welding the stator frame: seven ribs, two end plates, sloping lower corners and six feet. The end plates reach down to the skid as legs, so the frame does not sway at running speed.")
    ver = 5
    P = XLAY
    steel = dict(mat="A572-50")
    half = [(y + FOOT_Y, z) for y, z in foot_profile()][::-1]                             # one leg, from the frame underside round to the side wall
    leg = half[:-1] + [(FY, FTOP)]
    ends = [(-y, z) for y, z in leg[::-1]] + section_outline(0.0)[2:4] + leg
    taps = [round_(30, *pol(SH_BC, a)) for a in SH_BOLTS]
    for i, (x, en) in enumerate(((FX[0] + END_T / 2, "exciter end"), (FX[1] - END_T / 2, "drive end"))):
        s.add(f"Frame end plate, {en}", crosswise(ends, x, END_T, [round_(2 * SH_OPEN), *taps], {4: 20, 7: 20}), P, pn=f"GN-{511 + i}", tol=1.2, **steel,
              note="Machined after welding so both bearings sit on one line. The end shield bolts to it. Its lower corners carry on down to the skid as legs.")
    for i, x in enumerate(RIBS):
        ld = lead_holes(x)
        rc = x - RIB_T < BOX_X[1] and x + RIB_T > BOX_X[0]
        s.add(f"Frame rib {i + 1}", frame_rib(x, RIB_T, 2 * KEY_R, tuple(ld), rc, (), ver), P, pn=f"GN-{513 + i}", tol=1.2, **steel,
              note="The core key bars are welded to its bore. The corner openings let hot air travel along the frame to the outlet.")
    left = [(-1040.0, 640.0), (-1040.0, 830.0), (-870.0, 970.0), (-700.0, 1000.0), (-860.0, 800.0)]
    right = [(870.0, 800.0), (870.0, 980.0), (700.0, 1010.0)]
    for i, x in enumerate(BULK):                             # the same number of holes at both ends, clear of the leads at the exciter end
        v = [(y, z, VENT_D) for y, z in left + right]
        s.add(f"End winding bulkhead, {'exciter' if i == 0 else 'drive'} end", frame_rib(x, BULK_T, 2 * (CLAMP_R + 1.5), tuple(lead_holes(x)), False, tuple(v), ver), P, pn=f"GN-{518 + i}", tol=1.2, **steel,
              note="Separates the fan pressure in the end space from the hot side. Most of the air has to go through the air gap and the core; the round holes let a set share cool the end winding.")
    low = [(y, z) for y, z in section_outline(WALL)[1:5]]
    for i, x in enumerate(FOOT_RIB):
        r = 1086.0
        a0 = 8.0
        arc = [pol(r, a) for a in np.linspace(180 + a0, 360 - a0, 25)]
        out = [(-FY + WALL, arc[0][1])] + low + [(FY - WALL, arc[-1][1])] + arc[::-1]
        ld = [q for q in lead_holes(x) if q[0] == "neutral"] if i == 0 else []
        s.add(f"Foot rib, {'exciter' if i == 0 else 'drive'} end", crosswise(out, x, RIB_T, [round_(d, y, z) for _, y, z, d in ld]), P, pn=f"GN-{520 + i}", tol=1.2, **steel, note="Carries the end feet up into the frame walls.")
    x0, x1 = FX[0] + END_T, FX[1] - END_T
    (ys, zs), (yb, zb) = side_line(0.0)
    cv = dict(cover=True, mat="A572-50", finish="white")
    oh, ow = OUTLET
    top_h = [rect(XM - oh / 2, XM + oh / 2, -ow / 2, ow / 2)] + [rect(a, b, -HATCH_Y, HATCH_Y) for a, b in HATCH]
    top = flat_plate(rect(x0, x1, -FY + WALL, FY - WALL), FTOP - WALL, FTOP, top_h)
    hp = [(sum(h) / 2 + x, y) for h in HATCH for x, y in around(h[1] - h[0] + 50, 2 * HATCH_Y + 50, 180)]
    top = cut(top, *[cyl(12, (x, y, FTOP - 30), (x, y, FTOP + 5)) for x, y in hp], *[cyl(10, (x, y, FTOP - 30), (x, y, FTOP + 5)) for x, y in AIR_IN + AIR_OUT])
    s.add("Frame top panel", top, P, pn="GN-522", explode=(0, 0, 1500.0), note="Welded to the ribs. Hot air leaves through the big opening in the middle.", **cv)
    (ya, za), (yc, zc) = side_line(WALL)
    side = lambda y0, y1, h=(): wall_y([(x0, za), (x1, za), (x1, FTOP), (x0, FTOP)], y0, y1, h)
    eye = lambda y: [cyl(168.4, (x, y - 30, TRUNNION_Z), (x, y + 30, TRUNNION_Z)) for x in (RIBS[0], RIBS[-1])]
    s.add("Frame side panel, left", cut(side(-FY, -FY + WALL), *[cyl(100, (x, -FY - 5, z), (x, -FY + 30, z)) for x, z in GLAND_L], *eye(-FY + 8)), P, pn="GN-523", explode=(0, -1500.0, 0), **cv)
    rec = [rect(BOX_X[0] - 10, BOX_X[1] + 10, a - 10, b + 10) for a, b in BOX_Z.values()]
    s.add("Frame side panel, right", cut(side(FY - WALL, FY, rec), *eye(FY - 8)), P, pn="GN-524", explode=(0, 1500.0, 0), **cv)
    slope = [(ys, za), (ys, zs), (yb, zb), (yc, zc), (ya, za)]
    sl = Solid.extrude(Face(outline(slope)), Vector(0, 0, x1 - x0)).moved(Location(Plane(origin=(x0, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0))))
    s.add("Frame lower corner panel", sl, [P, P * Location((2 * XM, 0, 0), (0, 0, 180))], pn="GN-525", explode=(0, 0, -900.0), note="Sloped, so the hold-down bolts under it can be reached with a wrench.", **cv)
    s.add("Frame bottom panel", flat_plate(rect(x0, x1, -yc + 0.05, yc - 0.05), FBOT, FBOT + WALL, [[(XM + sg * 1290 + a, b) for a, b in ((-60, -60), (60, -60), (60, 60), (-60, 60))] for sg in (-1, 1)]), P, pn="GN-526", explode=(0, 0, -900.0),
          note="Two drain openings with mesh covers, one under each end winding.", **cv)
    feet(s)
    outlet_and_hatches(s, hp)
    baffles(s)
    fittings(s)


TRUNNION, TRUNNION_Z = (12.0, 50.0, 20.0), 830.0             # pad, sling seat and collar, outward from the wall; height above the shaft
GLAND_L = [(-4150.0, 230.0), (-3850.0, 230.0)]              # cable glands behind the instrument box, in the left panel


def feet(s):
    zf = L.GEN_FEET_Z - ZG
    zt = zf + FOOT_T
    leg = FEET_X[0] - (FX[0] + END_T / 2)                    # from an end foot to its leg
    outward = lambda x, sg: Location((x, YG + sg * FOOT_Y, ZG), (0, 0, 0 if sg > 0 else 180))      # local Y points away from the machine
    mids = [(outward(FEET_X[1], sg), 1) for sg in (-1, 1)]
    ends = [(outward(x, sg), sg if x < XM else -sg) for x in (FEET_X[0], FEET_X[-1]) for sg in (-1, 1)]     # second value: which way along local X the middle lies
    long_ = [Location((x, YG + sg * FOOT_Y, ZG), (0, 0, 0 if x < XM else 180)) for x in (FEET_X[0], FEET_X[-1]) for sg in (-1, 1)]
    h_mid, h_end = (-HOLD, HOLD), (-leg - LEG_HOLD, -leg + LEG_HOLD, -HOLD, HOLD)
    pad = lambda a, b, hs: holes(box(a, b, -120, 120, zf, zt), [Location((x, 0, zt)) for x in hs], 46)
    flat_ = f"{FOOT_T:.0f} mm thick, undersides of all six milled together in one plane at Z 800. Stands on the shims and sole plates of the baseplate."
    s.add("Frame foot, middle", pad(-FOOT_PAD_X, FOOT_PAD_X, h_mid), [q for q, _ in mids], mat="A572-50", pn="GN-527", note=flat_)
    s.add("Frame foot, end", pad(-leg - LEG_PAD_X, FOOT_PAD_X, h_end), long_, mat="A572-50", pn="GN-529",
          note=flat_ + " One plate for the foot and the leg of the end plate. Once the machine is lined up, two 25 mm taper pins go through each drive end foot into the sole plate, so the frame grows away from the gearbox.")
    gus = lambda t: Solid.extrude(Face(outline(foot_profile())), Vector(0, 0, t)).moved(Location(Plane(origin=(-t / 2, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0))))
    three = (-75.0, 0.0, 75.0)
    s.add("Foot gusset", gus(GUSSET_T), [q * Location((x, 0, 0)) for q, _ in mids + ends for x in three], mat="A572-50", pn="GN-528", note="Three to a foot, straight under the frame rib.")
    t = END_GUSSET_T / 2
    groove = [Solid.extrude(Face(outline([(a * t, zt - 1), (a * (t - 11), zt - 1), (a * t, zt + 10)])), Vector(0, 0, 260)).moved(Location(Plane(origin=(0, 130, 0), x_dir=(1, 0, 0), z_dir=(0, -1, 0)))) for a in (-1, 1)]
    s.add("End foot gusset", cut(gus(END_GUSSET_T), *groove), [q * Location((d * END_GUSSET_X, 0, 0)) for q, d in ends], mat="A572-50", pn="GN-530",
          note="Stands under the first core rib. Bevelled both sides at the bottom for a full depth weld, because its face reaches 5 mm past the end of the pad.")
    # closing plates between the gussets on the inner side: only the lengths differ
    y0, y1 = FOOT_BACK_Y - FOOT_BACK_T / 2, FOOT_BACK_Y + FOOT_BACK_T / 2
    spans = lambda a, b, plates: [(p, q) for p, q in zip([a] + [c + w / 2 for c, w in plates], [c - w / 2 for c, w in plates] + [b]) if q - p > 1]
    gs = [(x, GUSSET_T) for x in three]
    where = {}
    for group, a, b, plates in ((mids, -FOOT_PAD_X, FOOT_PAD_X, gs), (ends, -leg + END_T / 2, END_GUSSET_X, gs + [(END_GUSSET_X, END_GUSSET_T)])):
        for p, q in spans(a, b, plates):
            where.setdefault(round(q - p, 1), []).extend(o * Location((d * (p + q) / 2, 0, 0)) for o, d in group)
    for i, (w, at) in enumerate(sorted(where.items(), reverse=True)):
        prof = [(y0, zt), (y1, zt), (y1, underside(FOOT_Y + y1)), (y0, underside(FOOT_Y + y0))]
        bk = Solid.extrude(Face(outline(prof)), Vector(0, 0, w)).moved(Location(Plane(origin=(-w / 2, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0))))
        s.add(f"Foot closing plate, {w:.0f} mm", bk, at, mat="A572-50", pn=f"GN-{536 + i}",
              note="Closes the inner side of the foot between two gussets, which stops the frame rocking lengthwise. The foot is welded together on the bench first, while its inside can still be reached.")
    bolts(s, 42, [q * Location((x, 0, zt)) for q, _ in mids for x in h_mid] + [q * Location((x, 0, zt)) for q in long_ for x in h_end], L=120, nut=False, grade="10.9")


def outlet_and_hatches(s, hp):
    P = XLAY
    oh, ow = OUTLET
    zt = L.GEN_FRAME_TOP - ZG
    pts = around(oh + 60, ow + 60, 160)
    fl = flat_plate(rect(XM - oh / 2 - 80, XM + oh / 2 + 80, -ow / 2 - 80, ow / 2 + 80), FTOP, zt, [Wire.make_polygon([(XM + a * oh / 2, b * ow / 2, 0) for a, b in ((-1, -1), (1, -1), (1, 1), (-1, 1))], close=True)])
    fl = holes(fl, [Location((XM + x, y, zt)) for x, y in pts], 12, depth=30)
    s.add("Hot air outlet flange", fl, P, mat="A572-50", pn="GN-531", explode=(0, 0, 1500.0), finish="white", cover=True, note="1000 x 1500 opening, face at Z 3150, 34 tapped M12 holes for the duct above. 12.4 cubic metres of air a second leave here at about 8 metres a second.")
    for i, h in enumerate(HATCH):
        c = flat_plate(rect(h[0] - 50, h[1] + 50, -HATCH_Y - 50, HATCH_Y + 50), FTOP + 3, FTOP + 11, radii=15)
        mine = [(x, y) for x, y in hp if h[0] - 60 < x < h[1] + 60]
        c = holes(c, [Location((x, y, FTOP + 11)) for x, y in mine], 13.5)
        g = cut(flat_plate(rect(h[0] - 50, h[1] + 50, -HATCH_Y - 50, HATCH_Y + 50), FTOP, FTOP + 3, radii=15), box(h[0], h[1], -HATCH_Y, HATCH_Y, FTOP - 5, FTOP + 9), *[cyl(14, (x, y, FTOP - 5), (x, y, FTOP + 9)) for x, y in mine])
        en = "exciter end" if i == 0 else "drive end"
        hd = [cyl(12, (x, sg * 150, FTOP + 11), (x, sg * 150, FTOP + 50)) for x in (sum(h) / 2 - 60, sum(h) / 2 + 60) for sg in (-1, 1)]
        bar = [cyl(12, (sum(h) / 2 - 66, sg * 150, FTOP + 50), (sum(h) / 2 + 66, sg * 150, FTOP + 50)) for sg in (-1, 1)]
        s.add(f"Inspection cover, {en}", fuse(c, *[fuse(hd[2 * 0 + k], hd[2 + k], bar[k]) for k in (0, 1)]), P, mat="A36", finish="white", pn=f"GN-{532 + 2 * i}", explode=(0, 0, 1900.0), cover=True, note="Opens onto the top of the end winding.")
        s.add(f"Inspection cover gasket, {en}", g, P, mat="RUBBER", pn=f"GN-{533 + 2 * i}", explode=(0, 0, 1700.0), cover=True)
    bolts(s, 12, [P * Location((x, y, FTOP + 11)) for x, y in hp], L=30, nut=False, explode=(0, 0, 1900.0), cover=True)


SHROUD = (610.0, 618.0)
BAF_A = 560.0                                               # outer face of the air baffle, from the core end


def baffles(s):
    s.say("Fitting the air baffles. They make the fans push air through the winding instead of letting it slip back.")
    P = XLAY
    for i, (_, xc, sd) in enumerate(ENDS):
        en = "exciter end" if sd < 0 else "drive end"
        at = lambda a: xc + sd * a
        ex = (sd * 900.0, 0, 0)
        out = crosswise(section_outline(WALL), at(BAF_A - 12), 8.0, [round_(2 * 1020.0), *[round_(10, *pol(1034.0, 7.5 + 15 * k)) for k in range(24)]])
        s.add(f"Outer air baffle, {en}", out, P, mat="304L", pn=f"GN-{541 + 4 * i}", tol=1.2, note="Welded in. Stainless, because the stray field of the end winding would heat plain steel.")
        prof = [(455, SHROUD[0]), (455, SHROUD[1]), (BAF_A - 8, SHROUD[1]), (BAF_A - 8, 1048), (BAF_A, 1048), (BAF_A, SHROUD[1] + 26), (BAF_A + 8, SHROUD[1] + 18), (BAF_A + 24, SHROUD[1] + 11), (BAF_A + 28, SHROUD[1] + 4), (BAF_A + 24, SHROUD[1] + 1), (BAF_A + 8, SHROUD[0] + 3), (BAF_A - 10, SHROUD[0])]
        half = upper(rev([(p, r) for p, r in prof]))
        lug = [box(470, BAF_A, *sorted((y * (SHROUD[1] - 1), y * 645)), 0, 8) for y in (-1, 1)] + [box(BAF_A - 40, BAF_A, *sorted((y * 640, y * 1015)), 0, 8) for y in (-1, 1)]
        half = fuse(half, *lug)
        th = [axial(BAF_A - 60, BAF_A + 5, 1034.0, 7.5 + 15 * k, 11) for k in range(12)] + [cyl(11, (BAF_A - 24, y * r, -3), (BAF_A - 24, y * r, 12)) for y in (-1, 1) for r in (700.0, 850.0, 1000.0)]
        half = cut(half, *th)
        for k, (w, dz) in enumerate((("upper", 500.0), ("lower", 0.0))):
            s.add(f"Air baffle and fan shroud, {w} half, {en}", half, end_up(sd) * Location((0, 0, 0), (180 * k, 0, 0)), mat="6061", pn=f"GN-{542 + 4 * i + k}", tol=1.0, explode=(ex[0], 0, dz),
                  note="The ring stands 4 mm off the blade tips. Comes out in two halves before the rotor is drawn.")
            bolts(s, 10, [end_up(sd) * Location((0, 0, 0), (180 * k, 0, 0)) * Location((BAF_A, *pol(1034.0, 7.5 + 15 * j)), (0, 90, 0)) for j in range(12)], L=25, nut=False, grade="A2-70", explode=(ex[0], 0, dz))
        bolts(s, 10, [end_up(sd) * Location((BAF_A - 24, y * r, 8)) for y in (-1, 1) for r in (700.0, 850.0, 1000.0)], grip=16, grade="A2-70", explode=(ex[0], 0, 500.0))


def end_up(sd):
    """Frame of a core end with local X out of the core and local Z up."""
    return Location(Plane(origin=(XN if sd < 0 else XD, YG, ZG), x_dir=(sd, 0, 0), z_dir=(0, 0, 1)))


def fittings(s):
    P = XLAY
    s.say("Adding lifting trunnions, heaters and sensors.")
    a, b, c = TRUNNION
    tr = fuse(tube(168.3, 124.4, WALL + a + b + c - 0.05), rod(124.5, 10), tube(232, 124.4, c).moved(Location((0, 0, WALL + a + b - 0.05)))).moved(Location((0, 0, 0.05 - WALL)))
    pad = tube(300, 168.8, a)
    pl = [frame((x, YG + sg * FY, ZG + TRUNNION_Z), (0, sg, 0)) for x in (RIBS[0], RIBS[-1]) for sg in (-1, 1)]
    s.add("Lifting trunnion", tr, pl, mat="A106B", pn="GN-551", spec="NPS 6 Schedule 160 pipe with end collar", note="Four of them lift the whole 60 tonne machine. The pipe goes through the wall and is welded to the rib behind it. 50 mm seat for the sling, short enough to clear the enclosure wall.")
    s.add("Trunnion pad", pad, pl, mat="A572-50", pn="GN-552")
    h = sweep_tube([(-420, -45, 0), (420, -45, 0), (420, 45, 0), (-420, 45, 0)], 14, 0, 44)
    hh = [Location((x, YG, ZG - 1092.0), (0, 0, 90)) for x in (-4880.0, -2370.0)]
    s.add("Space heater", h, hh, mat="316L", kind="buy", pn="GN-553", spec="Sheathed heating element, 1 kW, 230 V", note="Switched on whenever the machine stands still, so the winding never gets cold enough to sweat.")
    cl = cut(box(-14, 14, -60, 60, FBOT + WALL + 1092.0, 10), *[cyl(14.2, (-20, y, 0), (20, y, 0)) for y in (-45, 45)])
    s.add("Heater bracket", cl, [q * Location((x, 0, 0)) for q in hh for x in (-300, 300)], mat="304L", pn="GN-554")
    g = cut(box(-90, 90, -90, 90, 0, 3), *[box(x - 7, x + 7, -55, 55, -1, 4) for x in np.arange(-48, 49, 24)], *[cyl(9, (x, y, -1), (x, y, 5)) for x in (-78, 78) for y in (-78, 78)])
    s.add("Drain opening cover", g, [P * Location((XM + sg * 1290, 0, FBOT), (180, 0, 0)) for sg in (-1, 1)], mat="304L", pn="GN-555", explode=(0, 0, -900.0), cover=True)
    # air temperature sensors: two in the inlet spaces, two in the outlet
    tw = thermowell(100)
    s.add("Air temperature sensor, inlet", tw, [P * Location((x, y, FTOP)) for x, y in AIR_IN], mat="316L", kind="buy", pn="GN-556", explode=(0, 0, 1500.0), spec="Pt100 with terminal head", mass=0.9)
    s.add("Air temperature sensor, outlet", tw, [P * Location((x, y, FTOP)) for x, y in AIR_OUT], mat="316L", kind="buy", pn="GN-557", explode=(0, 0, 1500.0), spec="Pt100 with terminal head", mass=0.9, note="The outlet normally runs 30 to 33 degrees above the inlet. A bigger rise means blocked filters or overload.")
    e = cut(rod(60, 16), rod(12, 20).moved(Location((0, 0, 4))))
    s.add("Earthing pad", e, [frame((x + 170.0, YG + sg * 1180.0, L.GEN_FEET_Z + 32.0), (0, sg, 0)) for x, sg in ((FEET_X[0], -1), (FEET_X[-1], 1))], mat="304L", pn="GN-558", note="Welded stainless boss with an M12 hole, at two opposite corners.")
    np_ = box(-150, 150, 0, 2, -100, 100)
    s.add("Rating plate", np_, P * Location((-3000.0, -FY - 2.0, 420.0)), mat="304L", finish="black", pn="GN-559", cover=True, explode=(0, -1500.0, 0),
          note="28.5 MVA, 24.3 MW, 13.8 kV, 1194 A, power factor 0.85, 60 Hz, 1800 rpm, 3 phase star, Class F insulation, winding rise 92 K above 40 C air, excitation 740 A at 84 V, open air cooled.")


# ================================================================ terminals
CT_Y = (1132.0, 1182.0)                                     # current transformer ring, from the machine axis
BUSH_Y, TONGUE = 1335.0, 100.0                              # start of the bare terminal tongue, its length
BAR_Y = 2190.0 - YG                                         # where the bus bars of the line cubicle start


def about_y(pts, x=0.0, z=0.0):
    """Revolve an outline of (y, radius) about a line along Y."""
    return rev([(a, b) for a, b in pts], axis="z").moved(Location(Plane(origin=(x, 0, z), x_dir=(1, 0, 0), z_dir=(0, 1, 0))))


def terminals(s: Sub):
    s.say("Bringing the six leads out through bushings: three line terminals above, three neutral terminals below.")
    P = XLAY
    xs = [p[0][0] for p in L.GEN_LINE]
    zs = {"line": L.GEN_LINE[0][0][2] - ZG, "neutral": L.GEN_NEUTRAL[0][0][2] - ZG}
    ex = (0, 1500.0, 0)
    at = [P * Location((x, 0, zs[k])) for k in ("line", "neutral") for x in xs]
    x0, x1 = BOX_X
    pc = [(x, z) for x in np.linspace(x0 + 25, x1 - 25, 10) for z in (-165, 165)] + [(x, z) for x in (x0 + 25, x1 - 25) for z in (-55, 55)]
    pc = [(float(x), float(z)) for x, z in pc]
    lip = PLATE_Y - 12
    pan = cut(box(x0 - 10, x1 + 10, lip, FY, -200, 200), box(x0, x1, PLATE_Y, FY + 1, -190, 190), box(x0 + 50, x1 - 50, lip - 1, PLATE_Y + 1, -140, 140), *[cyl(10, (x, lip - 1, z), (x, PLATE_Y + 1, z)) for x, z in pc])
    pl = [P * Location((0, 0, zs[k])) for k in ("line", "neutral")]
    s.add("Terminal recess", pan, pl, mat="A572-50", pn="GN-621", note="Welded into the frame side. Sets the bushings back so their live ends stay inside the bus duct.")
    tp = box(x0 + 1, x1 - 1, PLATE_Y, PLATE_Y + 12, -189, 189)
    bc = [(72.5 * math.cos(math.radians(60 * i + 30)), 72.5 * math.sin(math.radians(60 * i + 30))) for i in range(6)]
    ear = [(148.0 * math.cos(math.radians(a)), 148.0 * math.sin(math.radians(a))) for a in (45, 135, 225, 315)]
    tp = cut(tp, *[cyl(104, (x, PLATE_Y - 2, 0), (x, PLATE_Y + 14, 0)) for x in xs], *[cyl(11, (x, PLATE_Y - 2, z), (x, PLATE_Y + 14, z)) for x, z in pc],
             *[cyl(10, (x + a, PLATE_Y - 2, b), (x + a, PLATE_Y + 14, b)) for x in xs for a, b in bc + ear])
    s.add("Terminal plate", tp, pl, mat="304L", pn="GN-622", explode=ex, note="Stainless steel, because 1194 A passing through a hole in ordinary steel would make it hot.")
    out = Location(Plane(origin=(0, 0, 0), x_dir=(1, 0, 0), z_dir=(0, 1, 0)))              # local Z along +Y
    bolts(s, 10, [q * Location((x, PLATE_Y + 12, z)) * out for q in pl for x, z in pc], L=25, nut=False, grade="A2-70", explode=ex)
    y = PLATE_Y + 12
    prof = [(1054, 0), (1054, 31), (1088, 48), (y, 48), (y, 86), (y + 14, 86), (y + 14, 50), (1180, 50), (1184, 44)]
    for i in range(5):
        a = 1192 + 28 * i
        prof += [(a, 44), (a + 9, 74), (a + 12, 74), (a + 16, 44)]
    prof += [(BUSH_Y - 6, 44), (BUSH_Y, 38), (BUSH_Y, 0)]
    body = cut(about_y(prof), cyl(36, (0, 1050, 0), (0, BUSH_Y + 1, 0)), *[cyl(11, (a, y - 1, b), (a, y + 16, b)) for a, b in bc])
    s.add("Terminal bushing", body, at, mat="PORCELAIN", finish="ceramic", kind="buy", pn="GN-623", explode=ex, spec="Cast epoxy bushing, 15 kV class, 95 kV BIL, 1600 A",
          note="Carries the full voltage through the frame wall. The sheds stretch the surface path so damp and dust cannot track across it.")
    bolts(s, 10, [q * Location((a, y + 14, b)) * out for q in at for a, b in bc], L=25, nut=False, grade="A2-70", explode=ex)
    con = fuse(cyl(36, (0, 1050, 0), (0, BUSH_Y + 6, 0)), box(-42.5, 42.5, PALM_Y + 6, PALM_Y + 18, -42.5, 42.5))
    ton = box(-50, 50, BUSH_Y, BUSH_Y + TONGUE, -5, 5)
    ton = cut(fuse(cyl(60, (0, BUSH_Y, 0), (0, BUSH_Y + 8, 0)), ton), *[cyl(13.5, (a, BUSH_Y + b, -10), (a, BUSH_Y + b, 10)) for a in (-25, 25) for b in (25, 75)])
    con = cut(fuse(con, ton), *[cyl(12, (a, PALM_Y + 5, b), (a, PALM_Y + 19, b)) for a in (-22, 22) for b in (-22, 22)])
    s.add("Bushing conductor", con, at, mat="CU", pn="GN-624", explode=ex, spec="Copper, silver plated contact faces", note="Flat tongue 100 x 10 at the outside end, in line with the bus bars of the line cubicle.")
    bolts(s, 12, [q * Location((a, PALM_Y - 6, b)) * Location(Plane(origin=(0, 0, 0), x_dir=(1, 0, 0), z_dir=(0, -1, 0))) for q in at for a in (-22, 22) for b in (-22, 22)], L=25, nut=False, explode=None)
    # boot over the bolted joint; the lead comes from above on the line side, from below on the neutral side
    boot = box(-55, 55, 1016, 1086, -53, 122)
    boot = boot.fillet(10, boot.edges().filter_by(Axis.Y))
    boot = cut(boot, box(-43.3, 43.3, PALM_Y - 6.8, PALM_Y + 18.8, -43.3, 68), about_y([(1050, 0), (1050, 31.8), (1088.5, 49), (1090, 49), (1090, 0)]), Solid.make_cone(24.2, 43.8, 56).moved(Location((0, PALM_Y, 122.0), (180, 0, 0))),
               box(-43.3, 43.3, PALM_Y - 24, PALM_Y + 24, 66, 68), *[cyl(27, (a, 1012, b), (a, PALM_Y, b)) for a in (-22, 22) for b in (-22, 22)])
    turn = Location((0, 0, 0), (0, 180, 0))
    s.add("Terminal joint boot", boot, [q if i < 3 else q * turn for i, q in enumerate(at)], mat="RUBBER", pn="GN-625", spec="Moulded EPDM, 15 kV", note="Pulled over the bolted joint and filled with putty, so nothing live is bare inside the frame.")
    ct = about_y([(CT_Y[0], 56), (CT_Y[0], 126), (CT_Y[0] + 5, 131), (CT_Y[1] - 5, 131), (CT_Y[1], 126), (CT_Y[1], 56)])
    ct = fuse(ct, *[fuse(cyl(34, (a, CT_Y[0], b), (a, CT_Y[0] + 18, b)), box(-17, 17, CT_Y[0], CT_Y[0] + 18, 0, 40).moved(Location((a, 0, b), (0, -math.degrees(math.atan2(-b, -a)) + 90, 0)))) for a, b in ear])
    ct = cut(ct, *[cyl(11, (a, CT_Y[0] - 1, b), (a, CT_Y[0] + 20, b)) for a, b in ear], about_y([(CT_Y[0] - 1, 0), (CT_Y[0] - 1, 56), (CT_Y[1] + 1, 56), (CT_Y[1] + 1, 0)]))
    s.add("Current transformer", ct, at, mat="EPOXY", finish="red", kind="buy", mass=11.5, pn="GN-626", explode=ex, spec="Ring type, 1500/5 A, two cores: 5P20 protection and 0.2S metering, cast resin",
          note="The terminal itself is the primary winding. Line and neutral sets are compared to spot a fault inside the machine in a fraction of a second.")
    s.add("Current transformer spacer", tube(20, 10.6, CT_Y[0] - y).moved(Location(Plane(origin=(0, y, 0), x_dir=(1, 0, 0), z_dir=(0, 1, 0)))), [q * Location((a, 0, b)) for q in at for a, b in ear], mat="304L", pn="GN-627", explode=ex)
    bolts(s, 10, [q * Location((a, CT_Y[0] + 18, b)) * out for q in at for a, b in ear], L=55, nut=False, grade="A2-70", explode=ex)
    # collar that takes the bus duct
    xa, xb, za, zb = -4610.0, -3190.0, -510.0, 610.0
    col = cut(box(xa, xb, FY, 1245, za, zb), box(xa + 6, xb - 6, FY - 1, 1237, za + 6, zb - 6), box(xa + 40, xb - 40, 1230, 1250, za + 40, zb - 40))
    s.add("Main terminal box", col, P, mat="6061", finish="white", pn="GN-631", explode=ex, cover=True, note="Open at the front: the bus duct from the line and neutral cubicle closes it. Aluminium, so the current does not heat it.")
    s.add("Barrier between line and neutral", box(xa + 7, xb - 7, FY, 1236, 47, 53), P, mat="EPOXY", pn="GN-632", explode=ex, cover=True)
    link = [(BUSH_Y + 9, 5), (BUSH_Y + TONGUE, 5), (BUSH_Y + TONGUE + 12, 19), ((BUSH_Y + TONGUE + BAR_Y) / 2, 24), (BAR_Y - 12, 19), (BAR_Y, 5), (BAR_Y + 100, 5)]
    lk = Solid.extrude(Face(outline(link + [(a, b + 6) for a, b in link[::-1]])), Vector(0, 0, 100)).moved(Location(Plane(origin=(-50, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0))))
    hl = [(a, b) for a in (-25, 25) for b in (BUSH_Y + 25, BUSH_Y + 75, BAR_Y + 25, BAR_Y + 75)]
    lk = cut(lk, *[cyl(13.5, (a, b, 0), (a, b, 30)) for a, b in hl])
    s.add("Flexible terminal link", lk, at, mat="CU", pn="GN-633", explode=ex, spec="Laminated copper, 0.3 mm leaves, press welded ends", note="Joins the generator to the bus bars. Lets the machine shake and grow with heat without pulling on its bushings.")
    bolts(s, 12, [q * Location((a, b, 11)) for q in at for a, b in hl], grip=16, explode=ex)
    # instrument box
    s.say("Fitting the instrument terminal box for the temperature and vibration sensors.")
    y0, y1, za, zb, xa, xb = -FY - 155.0, -FY, 60.0, 460.0, -4300.0, -3700.0
    el = (0, -1500.0, 0)
    gl = [xa + 60 + 69 * i for i in range(8)]
    bx = cut(box(xa, xb, y0 + 3, y1, za, zb), box(xa + 2, xb - 2, y0 + 1, y1 - 2, za + 2, zb - 2), *[cyl(26, (x, y1 - 70, za - 5), (x, y1 - 70, za + 5)) for x in gl], *[cyl(100, (x, y1 - 5, z), (x, y1 + 5, z)) for x, z in GLAND_L])
    s.add("Instrument terminal box", bx, P, mat="304L", pn="GN-641", explode=el, note="Wiring from 12 winding, 4 bearing and 4 air temperature sensors, 4 vibration probes and the heaters ends here.")
    s.add("Instrument box door", fuse(box(xa - 8, xb + 8, y0, y0 + 3, za - 8, zb + 8), cyl(22, (xb - 30, y0 - 4, 260), (xb - 30, y0, 260))), P, mat="304L", pn="GN-642", explode=(0, -1900.0, 0), cover=True)
    s.add("Terminal rail", box(xa + 40, xb - 40, y1 - 40, y1 - 5, -8, 8), [P * Location((0, 0, z)) for z in (180.0, 300.0, 400.0)], mat="PCB", kind="buy", pn="GN-643", explode=el, finish="grey")
    s.add("Cable gland M25", fuse(rod(25, 24).moved(Location((0, 0, -8))), _hex_plug(33, 8).moved(Location((0, 0, -8))), rod(30, 22).moved(Location((0, 0, -30)))), [P * Location((x, y1 - 70, za)) for x in gl], mat="304L", kind="buy", pn="GN-644", explode=el)
    # earthing brush on the coupling side
    d = brg_frame(1)
    eb = (1500.0, 0, 700.0)
    r_s, u = 180.0, 252.0
    foot = Solid.revolve(Face(Wire.make_polygon([(165, 366, 0), (175, 366, 0), (175, 404, 0), (165, 404, 0)], close=True)), 40, Axis.X).moved(Location((0, 0, 0), (40, 0, 0)))
    foot = cut(foot, *[axial(160, 180, 385, a, 17.5) for a in (45, 75)])
    tip = Location((0, 0, 0), (60, 0, 0))
    arm = fuse(foot, box(174, 290, 366, 378, -28, 28).moved(tip), box(276, 290, 250, 378, -28, 28).moved(tip))
    s.add("Earthing brush bracket", arm, d, mat="A36", pn="GN-651", explode=eb)
    bolts(s, 16, [d * Location((175, *pol(385, a)), (0, 90, 0)) for a in (45, 75)], L=35, nut=False, explode=eb)
    hold = cut(box(u - 22, 276, r_s + 14, 300, -26, 26), box(u - 12.6, u + 12.6, r_s + 10, 310, -16.1, 16.1))
    s.add("Earthing brush holder", hold, d * tip, mat="BRONZE", pn="GN-652", kind="buy", explode=eb)
    s.add("Earthing brush", box(u - 12.5, u + 12.5, r_s + 0.05, r_s + 72, -16, 16), d * tip, mat="GRAPHITE", pn="GN-653", kind="buy", explode=eb, spec="Silver graphite brush 25 x 32", note="Rides on the shaft and keeps it at earth potential, so voltage cannot build up and spark through the bearings or the gearbox.")
    s.add("Brush spring", fuse(box(u - 3, u + 3, r_s + 72, r_s + 76, -12, 12), sweep_tube([(u, r_s + 76, 0), (u, 290, 0), (276, 320, 0)], 5, 0, 12)), d * tip, mat="A2-70", pn="GN-654", kind="buy", explode=eb)


# ================================================================ exciter
XE_ARM, XE_REC, XE_PMG = -5700.0, -5880.0, -6015.0          # middles of the exciter armature, rectifier wheel and pilot exciter
EXC_POLES, EXC_SLOTS, EXC_R, EXC_GAP, EXC_LEN = 8, 48, 200.0, 2.5, 120.0
XF = (-5560.0, -6110.0)                                     # exciter frame: bearing end, outer end
XHOOD = -6470.0
E_EXC = (-8600.0, 0, 0)


@memo
def exciter_core(r0, r1, slots, w, depth, length, version):
    e, h, st = [], w / 2, 2 * math.pi / slots
    ub, a0 = math.sqrt(r1 * r1 - 2.0**2), math.asin(2.0 / r1)
    prof = [(ub, -2.0), (r1 - 2, -2.0), (r1 - 4, -h), (r1 - depth, -h), (r1 - depth, h), (r1 - 4, h), (r1 - 2, 2.0), (ub, 2.0)]
    v = lambda r, t: Vector(0, r * math.cos(t), r * math.sin(t))
    for i in range(slots):
        c, z = math.cos(i * st), math.sin(i * st)
        q = [Vector(0, a * c - b * z, a * z + b * c) for a, b in prof]
        e += [Edge.make_line(q[j], q[j + 1]) for j in range(len(q) - 1)]
        e.append(Edge.make_three_point_arc(q[-1], v(r1, (i + 0.5) * st), v(r1, (i + 1) * st - a0)))
    return Solid.extrude(Face(Wire(e), [Wire.make_circle(r0, Plane((0, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0)))]), Vector(length, 0, 0))


@memo
def exciter_pole(r_face, r_yoke, body_w, shoe_w, length, version):
    """Laminated field pole. Local Z outward from the shaft, X along it."""
    h = shoe_w / 2
    z0 = math.sqrt(r_face**2 - h * h)
    f = Face(Wire([Edge.make_three_point_arc(Vector(0, -h, z0), Vector(0, 0, r_face), Vector(0, h, z0)), Edge.make_line(Vector(0, h, z0), Vector(0, h, z0 + 9)),
                   Edge.make_line(Vector(0, h, z0 + 9), Vector(0, body_w / 2, r_face + 16)), Edge.make_line(Vector(0, body_w / 2, r_face + 16), Vector(0, body_w / 2, r_yoke)),
                   Edge.make_line(Vector(0, body_w / 2, r_yoke), Vector(0, -body_w / 2, r_yoke)), Edge.make_line(Vector(0, -body_w / 2, r_yoke), Vector(0, -body_w / 2, r_face + 16)),
                   Edge.make_line(Vector(0, -body_w / 2, r_face + 16), Vector(0, -h, z0 + 9)), Edge.make_line(Vector(0, -h, z0 + 9), Vector(0, -h, z0))]))
    p = Solid.extrude(f, Vector(length, 0, 0)).moved(Location((-length / 2, 0, 0)))
    return holes(p, [Location((x, 0, r_yoke)) for x in (-35, 35)], 16, depth=40)


def around_x(n, x, start=0.0):
    """n placements about the shaft line: local X along the shaft, local Z outward."""
    return [Location(Plane(origin=(x, YG, ZG), x_dir=(1, 0, 0), z_dir=(0, *pol(1, start + 360.0 * i / n)))) for i in range(n)]


def exciter(s: Sub):
    s.say("Building the brushless exciter. It makes the field current on the shaft itself, so there are no brushes to wear.")
    er = dict(explode=E_ROT)
    X = lambda x: Location((x, YG, ZG))
    # ---- rotating armature
    hub = rev([(-65, 120), (-65, 145), (65, 145), (65, 120)])
    s.add("Exciter armature hub", hub, X(XE_ARM), mat="34CrNiMo6", pn="GN-771", note="Shrunk on the shaft end.", **er)
    core_ = exciter_core(145.0, EXC_R, EXC_SLOTS, 9.0, 30.0, EXC_LEN, 5)
    s.add("Exciter armature core", core_, X(XE_ARM - EXC_LEN / 2), mat="LAM", pn="GN-772", tol=0.8, note="48 slots, 8 poles, 120 Hz. The three phase winding turns with the shaft and feeds the rectifier next to it.", **er)
    coil = box(-EXC_LEN / 2 - 1, EXC_LEN / 2 + 1, -3.9, 3.9, EXC_R - 29, EXC_R - 6.5)
    s.add("Exciter armature coil side", coil, around_x(EXC_SLOTS, XE_ARM), mat="CU", pn="GN-773", **er)
    s.add("Exciter slot wedge", box(-EXC_LEN / 2, EXC_LEN / 2, -4.0, 4.0, EXC_R - 6.4, EXC_R - 4.2), around_x(EXC_SLOTS, XE_ARM), mat="EPOXY", pn="GN-774", **er)
    ew = rev([(61.2, 171), (61.2, 193.5), (74, 194), (98, 190), (104, 182), (98, 172), (74, 169)], radii={3: 4, 4: 6, 5: 4})
    s.add("Exciter coil ends", ew, [X(XE_ARM), X(XE_ARM) * Location((0, 0, 0), (0, 0, 180))], mat="CU", pn="GN-775", spec="Copper wire coils, varnish bonded", note="Drawn as one ring at each end; the real winding is 48 wound coils bonded together.", **er)
    s.add("Glass band", rev([(63, 194.2), (63, 198), (92, 196), (92, 191.4), (74, 194.3)]), [X(XE_ARM), X(XE_ARM) * Location((0, 0, 0), (0, 0, 180))], mat="EPOXY", pn="GN-776", finish="ceramic", spec="Resin bonded glass tape, wound under tension",
          note="Holds the coil ends in against centrifugal force.", **er)
    # ---- rectifier wheel
    s.say("Assembling the rotating rectifier: twelve diodes, each with its own fuse, turning at 1800 rpm.")
    wheel = rev([(-30, 120.01), (-30, 142), (-8, 146), (-8, 222), (8, 222), (8, 146), (30, 142), (30, 120.01)], radii={1: 4, 2: 6, 5: 6, 6: 4})
    # Angles in this frame start at the first lead: leads at 0 and 180, diodes at 30, 90, 150 ... (drawn along local Z), ring bolts and fuses at 15, 45, 75 ...
    REC = Location((XE_REC, YG, ZG), (LEAD_ANG[0], 0, 0))
    slot = [box(-12, 12, -17, 17, 174, 188).moved(Location((0, 0, 0), (a, 0, 0))) for a in (-90, 90)]
    wheel = cut(wheel, *[axial(-12, 12, 205, 30 * i + 15, 11) for i in range(12)], *[axial(-12, 12, 165, 30 * i + 15, 9) for i in range(12)], *slot)
    s.add("Rectifier hub", wheel, REC, mat="42CrMo4", pn="GN-777", note="Shrunk on the shaft. Carries the two insulated diode rings.", **er)
    ring = rev([(14, 186), (14, 216), (50, 216), (50, 186)])
    flats = [box(13, 51, -19, 19, 184, 188.5).moved(Location((0, 0, 0), (60 * i, 0, 0))) for i in range(6)]
    flats += [box(13, 51, -15, 15, 184, 186.5).moved(Location((0, 0, 0), (a, 0, 0))) for a in (-90, 90)]      # seats of the two leads
    dh = [Solid.make_cylinder(8.2, 40).moved(Location((0, 0, 0), (60 * i, 0, 0)) * Location((32, 0, 180))) for i in range(6)]
    fl = rev([(8.1, 186), (8.1, 216), (14, 216), (14, 186)])
    bh = [axial(5, 52, 205, 30 * i + 15, 11) for i in range(12)]
    side = [REC, REC * Location((0, 0, 0), (0, 180, 0))]
    s.add("Diode ring", cut(ring, *flats, *dh, *bh), side, mat="6061", pn="GN-778", note="One ring is the positive terminal, the other the negative. Also the heat sink for its six diodes.", **er)
    s.add("Diode ring insulation", cut(fl, *bh), side, mat="EPOXY", pn="GN-779", **er)
    bolts(s, 10, [REC * Location((50, *pol(205, 30 * i + 15)), (0, 90, 0)) for i in range(12)], grip=100, grade="10.9", explode=E_ROT)
    di = [q * Location((0, 0, 0), (60 * i, 0, 0)) * Location((32, 0, 188.5), (180, 0, 0)) for q in side for i in range(6)]
    dio = fuse(_hex_plug(32, 9), rod(26, 24), rod(9, 34), rod(15.9, 40).moved(Location((0, 0, -39))))
    s.add("Rectifier diode", dio, di, mat="CU", finish="stainless", kind="buy", pn="GN-780", spec="Silicon stud diode, 400 A, 1600 V", note="Mounted inside the ring, so rotation presses each one harder onto its seat. Two in parallel per leg: the machine keeps running at full load if one fails.", **er)
    _Group(s, E_ROT, False).std("N-M16X", "Lock nut M16", lambda: hex_nut(16), [q * Location((0, 0, 0), (60 * i, 0, 0)) * Location((32, 0, 216)) for q in side for i in range(6)], mat="8.8", explode=E_ROT)
    fu = fuse(rod(24, 34).moved(Location((0, 0, 6))), rod(28, 6), rod(28, 6).moved(Location((0, 0, 40))), rod(8.9, 14).moved(Location((0, 0, -14))), rod(8.9, 10).moved(Location((0, 0, 46))))
    fp = [REC * Location((sd * 8, *pol(165, 30 * (2 * i + (0 if sd > 0 else 1)) + 15)), (0, 90 * sd, 0)) for sd in (1, -1) for i in range(6)]
    s.add("Diode fuse", fu, fp, mat="PORCELAIN", kind="buy", pn="GN-781", spec="Semiconductor fuse, 350 A, with indicator", note="Cuts out a failed diode before it can short the winding. The indicator can be read with a strobe light through the window.", **er)
    # ---- leads from the rings to the bore
    st = [frame((EXC_STUD_X, YG, ZG), (0, *pol(1, a)), (1, 0, 0)) for a in LEAD_ANG]
    s.add("Rectifier lead stud", rod(16, 146).moved(Location((0, 0, 7))), st, mat="CU", pn="GN-782", **er)
    s.add("Rectifier lead stud insulation", fuse(tube(26, 16.4, 94).moved(Location((0, 0, 30))), tube(36, 16.4, 5).moved(Location((0, 0, 120)))), st, mat="EPOXY", pn="GN-783", **er)
    _Group(s, E_ROT, False).std("N-M16X", "Lock nut M16", lambda: hex_nut(16), [q * Location((0, 0, 129)) for q in st], mat="8.8", explode=E_ROT)
    d = XE_REC - EXC_STUD_X                                  # hub middle from the stud. Straps lap onto the bore of each diode ring, midway between two diodes
    hole = rod(16.4, 20).moved(Location((0, 0, 115)))
    foot = box(-14, 20, -14, 14, 125, 129)
    neg = fuse(foot, box(16, 20, -14, 14, 125, 186.45), box(16, d - 16, -14, 14, 182.45, 186.45))
    pos = fuse(foot, box(16, 20, -14, 14, 125, 182), box(16, d + 48, -14, 14, 178, 182), box(d + 16, d + 48, -14, 14, 181.9, 186.45))
    s.add("Rectifier lead, negative ring", cut(neg, hole), st[0], mat="CU", pn="GN-784", **er)
    s.add("Rectifier lead, positive ring", cut(pos, hole), st[1], mat="CU", pn="GN-785", note="Passes through a slot in the hub to the ring on the far side.", **er)
    # ---- pilot exciter and shaft end
    s.say("Adding the permanent magnet pilot exciter. It powers the voltage regulator, so the set can start with the grid dead.")
    s.add("Pilot exciter hub", rev([(-32, 120), (-32, 138), (32, 138), (32, 120)]), X(XE_PMG), mat="42CrMo4", pn="GN-791", **er)
    mag = Solid.revolve(Face(Wire.make_polygon([(-30, 138.05, 0), (30, 138.05, 0), (30, 157, 0), (-30, 157, 0)], close=True)), 17.0, Axis.X).moved(Location((0, 0, 0), (-8.5, 0, 0)))
    s.add("Pilot exciter magnet", mag, [X(XE_PMG) * Location((0, 0, 0), (22.5 * i, 0, 0)) for i in range(16)], mat="SI3N4", mass=mag.volume * 7.5e-6, finish="black", pn="GN-792", kind="buy", spec="Sintered neodymium iron boron, 16 poles", **er)
    s.add("Magnet sleeve", rev([(-31, 157.1), (-31, 159.5), (31, 159.5), (31, 157.1)]), X(XE_PMG), mat="304L", pn="GN-793", note="Shrunk over the magnets so none can fly off.", **er)
    sw = rev([(-14, 0), (-14, 107), (0, 107), (0, 0)])
    sw = cut(sw, *[box(-16, 2, -2.9, 2.9, 101, 112).moved(Location((0, 0, 0), (6 * i, 0, 0))) for i in range(60)], *[axial(-16, 2, 85, 60 * i, 13.5) for i in range(6)])
    s.add("Shaft end cap with speed teeth", sw, X(SHAFT[0][0]), mat="42CrMo4", pn="GN-794", note="Closes the bore. Its 60 teeth give one pulse per second for every rpm.", **er)
    bolts(s, 12, [X(SHAFT[0][0]) * Location((-14, *pol(85, 60 * i)), (0, -90, 0)) for i in range(6)], L=40, nut=False, explode=E_ROT)
    # ---- stationary parts
    ex = dict(explode=E_EXC)
    xa, xb = XF
    fr = rev([(xa, 325), (xa, 402), (xa - 20, 402), (xa - 20, 347), (xb + 20, 347), (xb + 20, 385), (xb, 385), (xb, 325)], radii={3: 5, 4: 5})
    win = [box(-5960, -5820, -75, 75, 300, 360).moved(Location((0, 0, 0), (a, 0, 0))) for a in (45, 135, 225, 315)]
    fr = cut(fr, *[Solid.make_cylinder(8.75, 40).moved(Location((xa - 30, *pol(385, 15 + 30 * i)), (0, 90, 0))) for i in range(12)], *[axial(xb - 5, xb + 25, 366, 15 + 30 * i, 12) for i in range(12)], *win,
             *[Solid.make_cylinder(9, 60).moved(q * Location((x, 0, 300))) for q in [Location((XE_ARM, 0, 0), (45 * i, 0, 0)) for i in range(8)] for x in (-35, 35)],
             *[Solid.make_cylinder(20, 60).moved(frame((x, *pol(300, 180 + TB_TURN)), (0, *pol(1, 180 + TB_TURN)))) for x in EXC_GLAND])
    s.add("Exciter frame", fr, G, mat="A572-50", pn="GN-701", tol=1.0, note="Bolts to the outer face of the exciter end bearing housing and carries the still parts of the exciter.", **ex)
    bolts(s, 16, [G * Location((xa - 20, *pol(385, 15 + 30 * i)), (0, -90, 0)) for i in range(12)], L=45, nut=False, explode=E_EXC)
    yoke = rev([(-65, 285), (-65, 324.95), (65, 324.95), (65, 285)])
    pl = around_x(EXC_POLES, XE_ARM)
    yoke = cut(yoke, *[box(-66, 66, -38, 38, 280, 288).moved(Location((0, 0, 0), (45 * i, 0, 0))) for i in range(8)], *[Solid.make_cylinder(8.75, 60).moved(Location((0, 0, 0), (45 * i, 0, 0)) * Location((x, 0, 280))) for i in range(8) for x in (-35, 35)])
    s.add("Exciter field yoke", yoke, X(XE_ARM), mat="A36", pn="GN-702", **ex)
    s.add("Exciter field pole", exciter_pole(EXC_R + EXC_GAP, 288.0, 75.0, 112.0, EXC_LEN, 5), pl, mat="LAM", pn="GN-703", note="Eight still poles. A few amps here control hundreds of amps in the main rotor.", **ex)
    co = Solid.extrude(Face(outline([(-86, -62), (86, -62), (86, 62), (-86, 62)], 16), [outline([(-61, -38.5), (61, -38.5), (61, 38.5), (-61, 38.5)], 3)]), Vector(0, 0, 55)).moved(Location((0, 0, 221)))
    s.add("Exciter field coil", co, pl, mat="CU", pn="GN-704", spec="Enamelled copper wire, resin potted", **ex)
    bolts(s, 16, [q * Location((x, 0, 347)) for q in pl for x in (-35, 35)], L=90, nut=False, explode=E_EXC)
    sup = rev([(-34, 205.1), (-34, 235), (-12, 240), (-12, 300), (-20, 324.95), (20, 324.95), (12, 300), (12, 240), (34, 235), (34, 205.1)], radii={2: 4, 7: 4})
    sup = cut(sup, *[axial(-40, 40, 270, 45 * i, 44) for i in range(8)], *[Solid.make_cylinder(5, 40).moved(Location((0, 0, 0), (90 * i + 22.5, 0, 0)) * Location((0, 0, 300))) for i in range(4)])
    s.add("Pilot exciter support ring", sup, X(XE_PMG), mat="A356", pn="GN-711", **ex)
    s.add("Pilot exciter stator core", pmg_core(5), X(XE_PMG - 30), mat="LAM", pn="GN-712", tol=0.8, **ex)
    pe = rev([(31, 166), (31, 190), (44, 188), (48, 178), (42, 167)], radii={2: 4, 3: 5})
    s.add("Pilot exciter coil ends", pe, [X(XE_PMG), X(XE_PMG) * Location((0, 0, 0), (0, 0, 180))], mat="CU", pn="GN-713", **ex)
    s.add("Pilot exciter coil side", box(-31, 31, -4.4, 4.4, 166.5, 187.5), around_x(24, XE_PMG), mat="CU", pn="GN-714", **ex)
    cover_ = cut(rev([(xb - 12, 90), (xb - 12, 385), (xb, 385), (xb, 90)]), *[axial(xb - 15, xb + 5, 366, 15 + 30 * i, 13.5) for i in range(12)], *[axial(xb - 15, xb + 5, 190, 30 * i, 70) for i in range(12)], *[axial(xb - 15, xb + 5, 340, 45 * i, 6) for i in range(8)])
    s.add("Exciter end cover", cover_, G, mat="6061", pn="GN-721", explode=(-9200.0, 0, 0), note="The twelve openings let cooling air in from the intake hood.")
    bolts(s, 12, [G * Location((xb - 12, *pol(366, 15 + 30 * i)), (0, -90, 0)) for i in range(12)], L=30, nut=False, explode=(-9200.0, 0, 0))
    hd = cut(rev([(XHOOD, 0), (XHOOD, 330), (xb - 12, 330), (xb - 12, 0)]), rev([(XHOOD + 3, 0), (XHOOD + 3, 327), (xb - 11, 327), (xb - 11, 0)]))
    hd = fuse(hd, rev([(xb - 16, 326.9), (xb - 16, 350), (xb - 12, 350), (xb - 12, 326.9)]))
    ports = [box(-6400, -6200, -70, 70, 300, 360).moved(Location((0, 0, 0), (a, 0, 0))) for a in (150, 180, 210)]
    hd = cut(hd, *ports, *[axial(xb - 20, xb - 5, 340, 45 * i, 7) for i in range(8)])
    s.add("Exciter air intake hood", hd, G, mat="PANEL", pn="GN-722", explode=(-9900.0, 0, 0), cover=True, note="Air comes in from below, so nothing can fall into the rectifier.")
    bolts(s, 6, [G * Location((xb - 16, *pol(340, 45 * i)), (0, -90, 0)) for i in range(8)], L=16, nut=False, explode=(-9900.0, 0, 0), cover=True)
    mesh_ = lambda a, b, c, z: fuse(cut(box(a - 12, b + 12, -c - 12, c + 12, z, z + 2), box(a, b, -c, c, z - 1, z + 3)), *[box(x - 1, x + 1, -c - 1, c + 1, z, z + 2) for x in np.arange(a + 14, b, 14.0)], *[box(a - 1, b + 1, y - 1, y + 1, z, z + 2) for y in np.arange(-c + 14, c, 14.0)])
    s.add("Hood screen", mesh_(-98, 98, 68, 331), [G * Location((-6300, 0, 0), (a, 0, 0)) for a in (150, 180, 210)], mat="304L", pn="GN-723", explode=(-9900.0, 0, 0), cover=True)
    a4 = [G * Location((-5890, 0, 0), (a, 0, 0)) for a in (45, 135, 225, 315)]
    s.add("Exciter outlet screen", mesh_(-66, 66, 71, 348.5), a4[1:3], mat="304L", pn="GN-724", **ex)
    s.add("Rectifier window", box(-82, 82, -87, 87, 348.5, 356.5), [a4[0], a4[3]], mat="GLASS", pn="GN-725", spec="Polycarbonate 8 mm", note="Look in here with a strobe light to see whether any diode fuse has blown.", **ex)
    s.add("Window frame", cut(box(-90, 90, -95, 95, 356.5, 361), box(-66, 66, -71, 71, 350, 365)), [a4[0], a4[3]], mat="304L", pn="GN-726", **ex)
    pk = fuse(rod(12, 90), rod(24, 20).moved(Location((0, 0, 90)))).moved(Location((0, 0, 108.5)))
    s.add("Speed pickup", pk, [G * Location(Plane(origin=(SHAFT[0][0] - 7, 0, 0), x_dir=(1, 0, 0), z_dir=(0, *pol(1, a)))) for a in (60, 120, 270)], mat="316L", kind="buy", pn="GN-727", explode=E_EXC, note="Three magnetic pickups on the speed teeth, voted two out of three by the overspeed trip.")
    # ---- terminal box on the frame, turned down so it sits between two rows of pole bolts
    T = G * Location((0, 0, 0), (TB_TURN, 0, 0))
    ye = lambda y: (E_EXC[0], y * math.cos(math.radians(TB_TURN)), y * math.sin(math.radians(TB_TURN)))
    glands = [(x, -420) for x in (-5778, -5724, -5670)]
    tb = cut(box(-5808, -5620, -480, -330, -90, 90), box(-5804, -5624, -476, -320, -86, 86), Solid.make_cylinder(347.05, 400).moved(Location((-5900, 0, 0), (0, 90, 0))),
             *[cyl(26, (x, y, -95), (x, y, -80)) for x, y in glands])
    s.add("Exciter terminal box", tb, T, mat="304L", pn="GN-731", explode=ye(-400.0), note="Leads to the voltage regulator: two for the exciter field, three from the pilot exciter.")
    s.add("Exciter terminal box lid", box(-5814, -5614, -484, -480, -96, 96), T, mat="304L", pn="GN-732", explode=ye(-700.0), cover=True)
    s.add("Exciter terminal block", fuse(box(-5790, -5638, -405, -385, -22, 22), box(-5745, -5715, -386, -347.2, -10, 10), *[cyl(8, (x, -405, 0), (x, -422, 0)) for x in (-5774, -5744, -5714, -5684, -5654)]), T, mat="PCB", kind="buy", pn="GN-733", explode=ye(-400.0))
    s.add("Cable gland M25", fuse(rod(25, 24).moved(Location((0, 0, -8))), _hex_plug(33, 8).moved(Location((0, 0, -8))), rod(30, 22).moved(Location((0, 0, -30)))), [T * Location((x, y, -90)) for x, y in glands], mat="304L", kind="buy", pn="GN-734", explode=ye(-400.0))


TB_TURN = 22.5
EXC_GLAND = (-5660.0, -5790.0)                              # holes through the frame inside the terminal box


@memo
def pmg_core(version):
    """Pilot exciter stator: 24 slots on the inside."""
    e, n, st = [], 24, 2 * math.pi / 24
    r0, w, d = 162.0, 5.0, 26.0
    ub, a0 = math.sqrt(r0 * r0 - 1.5**2), math.asin(1.5 / r0)
    prof = [(ub, -1.5), (r0 + 2, -1.5), (r0 + 4, -w), (r0 + d, -w), (r0 + d, w), (r0 + 4, w), (r0 + 2, 1.5), (ub, 1.5)]
    v = lambda r, t: Vector(0, r * math.cos(t), r * math.sin(t))
    for i in range(n):
        c, z = math.cos(i * st + math.pi / 2), math.sin(i * st + math.pi / 2)
        q = [Vector(0, a * c - b * z, a * z + b * c) for a, b in prof]
        e += [Edge.make_line(q[j], q[j + 1]) for j in range(len(q) - 1)]
        e.append(Edge.make_three_point_arc(q[-1], v(r0, (i + 0.5) * st + math.pi / 2), v(r0, (i + 1) * st + math.pi / 2 - a0)))
    return Solid.extrude(Face(Wire.make_circle(205.0, Plane((0, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0))), [Wire(e)]), Vector(60, 0, 0))


ROT_MOVES = (E_ROT, (E_ROT[0] - 900.0, 0.0, 0.0), (E_ROT[0] + 900.0, 0.0, 0.0))


def turning(it):
    """True for parts that rotate with the shaft, by the numbering plan. sweep() checks this against the geometry."""
    return it.pn.startswith("GN-3") or it.pn[3:5] in ("77", "78", "79") or it.pn.endswith(("-R", "-RN", "-RD"))


# ================================================================ what turns
def sweep(s: Sub):
    """Find what turns from the geometry.

    The numbered rotor parts sweep a round space about the shaft. A bolt, nut or washer turns when the metal just under its seat
    belongs to a rotor part. Any other part turns only if it lies wholly inside the swept space. Every still part is then measured
    against the space swept by the whole rotor, bolt heads included.

    Returns the list for the viewer, any still parts in the way, and the radial gap from each still part to the swept space."""
    X0, N = int(SHAFT[0][0]) - 200, 5200                     # 1 mm steps along the shaft
    env = np.zeros(N)                                        # largest turning radius at each step
    named = [pn for pn, it in s.items.items() if turning(it) and pn.startswith("GN-")]
    mesh_of, kept = {}, {}

    def points(it):
        if it.pn not in mesh_of:
            v, _, t = live.mesh(it.shape, 0.5, 0.35)
            mesh_of[it.pn] = v, np.unique(np.sort(np.vstack([t[:, [0, 1]], t[:, [1, 2]], t[:, [2, 0]]]), axis=1), axis=0)
        return mesh_of[it.pn]

    def polar(v, m):
        p = v @ m[:3, :3].T + m[:3, 3]
        return p[:, 0], np.hypot(p[:, 1] - YG, p[:, 2] - ZG)

    def add(it, which):
        """Let these placements of a part widen the swept space."""
        v, e = points(it)
        lines = []
        for i in which:
            x, r = polar(v, it.mats[i])
            up = x[e[:, 0]] <= x[e[:, 1]]
            a, b = np.where(up, e[:, 0], e[:, 1]), np.where(up, e[:, 1], e[:, 0])
            lines.append(np.unique(np.round(np.stack([x[a], r[a], x[b], r[b]], 1), 2), axis=0))
        for xa, ra, xb, rb in np.unique(np.vstack(lines), axis=0):
            k = np.arange(math.floor(xa) - X0, math.ceil(xb) - X0 + 1)
            f = np.clip((k + X0 - xa) / max(xb - xa, 1e-9), 0, 1)
            env[k] = np.maximum(env[k], ra + (rb - ra) * f)

    def swept(x, wide):
        """Swept radius around x: the larger of the two neighbouring steps, or the smaller when wide is False."""
        k = np.clip(np.floor(x).astype(int) - X0, 0, N - 2)
        return np.maximum(env[k], env[k + 1]) if wide else np.minimum(env[k], env[k + 1])

    for pn in named:
        add(s.items[pn], range(len(s.items[pn].mats)))
    boxes = []                                               # every placed rotor part: matrix into its own frame, corner limits
    for pn in named:
        it = s.items[pn]
        b = it.shape.bounding_box()
        lo, hi = np.array([*b.min]) - 0.01, np.array([*b.max]) + 0.01
        boxes += [(np.linalg.inv(m), lo, hi, pn) for m in it.mats]
    inv = np.array([q[0] for q in boxes])
    low, high = np.array([q[1] for q in boxes]), np.array([q[2] for q in boxes])
    rank = {pn: s.items[pn].shape.volume for pn in named}    # small parts are tried first, the forging is slow to ask
    solids = {}

    def in_metal(pn, p):
        if pn not in solids:
            solids[pn] = [BRepClass3d_SolidClassifier(b.wrapped) for b in s.items[pn].shape.solids()]
        for c in solids[pn]:
            c.Perform(gp_Pnt(*map(float, p)), 1e-4)
            if c.State() == TopAbs_State.TopAbs_IN:
                return True
        return False

    def held(m, d):
        """True when metal of a rotor part lies just under the seat of a bolt, nut or washer of size d placed at m."""
        tries = []
        for z in (-1.0, -4.0, -8.0, -13.0):
            for a in (0.4, 2.5, 4.6):
                q = m @ np.array([(d / 2 + 2.6) * math.cos(a), (d / 2 + 2.6) * math.sin(a), z, 1.0])
                if math.hypot(q[1] - YG, q[2] - ZG) <= swept(q[:1], True)[0]:
                    own = np.einsum("nij,j->ni", inv, q)[:, :3]
                    tries += [(rank[boxes[i][3]], boxes[i][3], own[i]) for i in np.flatnonzero(((own > low) & (own < high)).all(1))]
        return any(in_metal(pn, p) for _, pn, p in sorted(tries, key=lambda t: t[0]))

    near = {}
    for pn, it in s.items.items():
        b = it.shape.bounding_box()
        mid, half = np.array([*b.center()]), b.diagonal / 2
        near[pn] = [i for i, m in enumerate(it.mats) if np.hypot(*((m[:3, :3] @ mid + m[:3, 3])[1:] - (YG, ZG))) - half < 700]
    spin = {}
    for pn, it in s.items.items():
        size = re.search(r"-M(\d+)", pn)
        if pn in named:
            which = list(range(len(it.mats)))
        elif not pn.startswith("GN-") and size:
            which = [i for i in near[pn] if held(it.mats[i], float(size.group(1)))]
        else:
            which = []
            for i in near[pn]:
                x, r = polar(points(it)[0], it.mats[i])
                if (r <= swept(x, True) + 0.1).all():
                    which.append(i)
        if which:
            kept[pn] = set(which)
            spin[pn] = "all" if len(which) == len(it.mats) else which
    for pn, which in kept.items():
        if pn not in named:
            add(s.items[pn], sorted(which))
    hits, gaps = [], {}
    for pn, it in s.items.items():
        still = [i for i in near[pn] if i not in kept.get(pn, ())]
        if not still:
            continue
        v, e = points(it)
        both = np.vstack([v, (v[e[:, 0]] + v[e[:, 1]]) / 2])  # corners and the middle of every edge
        for i in still:
            p = v @ it.mats[i][:3, :3].T + it.mats[i][:3, 3] - (0, YG, ZG)
            round_shaft = (p[:, 1:].min(0) < 1).all() and (p[:, 1:].max(0) > -1).all()    # a ring or half ring: its bore is round, so only corners count
            x, r = polar(v if round_shaft else both, it.mats[i])
            gap = float((r - swept(x, False)).min())
            gaps[it.name] = min(gap, gaps.get(it.name, 1e9))
            if gap < -0.02:
                hits.append((it.name, pn, i, round(gap, 2)))
    return spin, hits, gaps


def write_spin(s: Sub, spin):
    """List for the viewer. The names are checked both ways: hardware numbered for the rotor must be found by geometry, and nothing
    that sounds like a rotor part may be left out unnoticed."""
    wrong = [pn for pn, it in s.items.items() if turning(it) != (spin.get(pn) == "all")]
    words = ("rotor", "field", "fan", "retaining", "centring", "armature", "rectifier", "diode", "fuse", "magnet", "balance", "shaft", "damper", "end turn", "coil", "rotat")
    left = sorted({it.name for pn, it in s.items.items() if pn not in spin and any(w in it.name.lower() for w in words)})
    (BUILD / s.key / "spin.json").write_text(json.dumps(dict(gen=spin), indent=1), encoding="utf-8")
    print(f"[{s.key}] {len(spin)} part numbers turn, {sum(len(s.items[p].mats) if q == 'all' else len(q) for p, q in spin.items()):,} pieces. Numbering and geometry disagree on: {wrong or 'none'}")
    print(f"[{s.key}] rotor-sounding names that stay still: {'; '.join(left)}")
    return wrong


def build(only=None):
    s = Machine("generator", "GN")
    steps = [core, winding, supports, connections, rotor, rotor_ends, bearings, stator_frame, terminals, exciter]
    for f in steps:
        if only is None or f.__name__ in only:
            f(s)
    if only is None:
        from . import _gen_checks
        import sys
        s.say("Checking the numbers: stress at overspeed, cooling, short circuit forces, bearings and weights.")
        t = time.time()
        spin, hits, gaps = sweep(s)
        print(f"[{s.key}] swept space found in {time.time() - t:.0f} s")
        out = _gen_checks.run(s, sys.modules[__name__], turning, hits, gaps)
        s.close(f"Generator finished: {sum(len(i.mats) for i in s.items.values()):,} pieces, {s.total_mass() / 1000:.0f} tonnes, {out['eff']:.1f} % efficient.")
        write_spin(s, spin)
    else:
        s.close()


if __name__ == "__main__":
    build()
