"""Electrical subsystem: line and neutral cubicle, control house with switchgear and controls, auxiliary transformer, power and
control cables, trays, earthing and area lights.

  _el_common    shapes used everywhere, and the coarser drawing mesh
  _el_cubicle   line and neutral cubicle, bus duct
  _el_gear      15 kV switchgear and the breaker truck
  _el_house     building, doors, steps, air conditioners
  _el_rooms     motor control centre, control panels, battery, supplies
  _el_yard      generator cables, auxiliary transformer, trays, racks, earthing, lights
The sizes come from calc/electrical.py. After the build the air gaps between live and earthed metal in the cubicle are measured on
the solids and handed back to it, so the check list holds what is drawn.
"""
from __future__ import annotations

from build123d import import_brep
from OCP.gp import gp_Trsf

from .. import layout as L
from .. import live
from ..kit import BUILD
from ..calc import steelwork as W
from . import _el_cubicle as CU, _el_gear as GE, _el_house as HO, _el_rooms as RO, _el_yard as YA
from ._el_common import *


def _box(shape):
    b = shape.bounding_box()
    return np.array([[b.min.X, b.min.Y, b.min.Z], [b.max.X, b.max.Y, b.max.Z]])


def _gap(a, b):
    """Shortest distance between two box outlines: a lower bound for the solids inside them."""
    return float(np.linalg.norm(np.maximum(np.maximum(a[0] - b[1], b[0] - a[1]), 0.0)))


def nearest(one, two):
    """Closest pair between two lists of (name, solid): distance and the two names."""
    pairs = sorted(((_gap(ba, bb), na, sa, nb, sb) for (na, sa), ba in zip(one, map(_box, (s for _, s in one))) for (nb, sb), bb in zip(two, map(_box, (s for _, s in two)))), key=lambda p: p[0])
    best = (1e9, "", "")
    for low, na, sa, nb, sb in pairs:
        if low >= best[0]:
            break
        d = sa.distance_to(sb)
        if d < best[0]:
            best = (d, na, nb)
    return best


def exit_gap(s):
    """Shortest distance from any solid of this subsystem to the space the engine rolls out through: millimetres and the part's name."""
    (x0, x1), (y0, y1), (z0, z1) = L.ENGINE_EXIT
    zone, zb = box(x0, x1, y0, y1, z0, z1), np.array([[x0, y0, z0], [x1, y1, z1]])
    rows = []
    for it in s.items.values():
        b = _box(it.shape)
        c = np.array([[x, y, z] for x in b[:, 0] for y in b[:, 1] for z in b[:, 2]])
        for m in it.mats:
            p = c @ m[:3, :3].T + m[:3, 3]
            rows.append((_gap(np.array([p.min(0), p.max(0)]), zb), it, m))
    rows.sort(key=lambda r: r[0])
    best = (1e9, "")
    for low, it, m in rows:
        if low >= best[0]:
            break
        t = gp_Trsf()
        t.SetValues(*[float(v) for v in np.asarray(m)[:3].ravel()])
        d = zone.distance_to(it.shape.moved(Location(t)))
        if d < best[0]:
            best = (d, it.name)
    return best


def front_room(s, reach=1500.0):
    """Free depth in front of each drop rack box, from the ground to 2 m, up to `reach`. Handles stand 60 mm proud and are left out."""
    worst = (reach, "", "")
    spots = []                                                             # every piece once, with its outline box
    for it in s.items.values():
        b = _box(it.shape)
        c = np.array([[x, y, z] for x in b[:, 0] for y in b[:, 1] for z in b[:, 2]])
        for m in it.mats:
            p = c @ m[:3, :3].T + m[:3, 3]
            spots.append((it, m, np.array([p.min(0), p.max(0)])))
    for name, q, w in YA.FRONTS:
        zone = Solid.make_box(w, reach - 70, 1900).moved(q * at(-w / 2, 70, 100))
        zb = _box(zone)
        for it, m, bb in spots:
            if _gap(bb, zb) > 0:
                continue
            path = getattr(it.shape, "tube_path", None)
            if path:                                                   # a cable: walk along its middle line, which is far quicker than cutting it
                pts, radii, od = path
                e = route(pts, radii) if len(pts) > 2 else Edge.make_line(Vector(*pts[0]), Vector(*pts[1]))
                v = np.array([[*e.position_at(i / 400)] for i in range(401)]) @ m[:3, :3].T + m[:3, 3]
                back = live.loc_matrix(q.inverse())
                u = v @ back[:3, :3].T + back[:3, 3]
                u = u[(abs(u[:, 0]) < w / 2 + od / 2) & (u[:, 1] > 70 - od / 2) & (u[:, 1] < reach) & (u[:, 2] > 100) & (u[:, 2] < 2000)]
                if len(u) and u[:, 1].min() - od / 2 < worst[0]:
                    worst = (float(u[:, 1].min() - od / 2), name, it.name)
                continue
            t = gp_Trsf()
            t.SetValues(*[float(v) for v in np.asarray(m)[:3].ravel()])
            hit = zone.intersect(it.shape.moved(Location(t)))
            if hit is None or sum(h.volume for h in (hit if isinstance(hit, (list, tuple)) else [hit])) < 1.0:
                continue
            hs = Compound(children=list(hit)) if isinstance(hit, (list, tuple)) else hit
            d = _box(hs.moved(q.inverse()))[0][1]
            if d < worst[0]:
                worst = (d, name, it.name)
    return worst


def handle_room(s):
    """Free width between electrical parts at the changeover handle of the duplex oil filter, over the 900 mm a person stands in.
    The handle is read from the oil system's finished parts. None when that subsystem is not built."""
    f = BUILD / "lube" / "items.json"
    try:
        i = next(i for i in json.loads(f.read_text(encoding="utf-8"))["items"] if i["name"] == "Transfer valve handle")
        b = _box(import_brep(f.parent / f"{i['pn']}.brep"))
    except (OSError, ValueError, StopIteration):
        return None
    c = np.array([[x, y, z] for x in b[:, 0] for y in b[:, 1] for z in b[:, 2]])
    m = np.array(i["matrices"][0])
    p = c @ m[:3, :3].T + m[:3, 3]
    lo, hi = p.min(0), p.max(0)
    left, right = -1e9, 1e9
    for it in s.items.values():
        if getattr(it.shape, "tube_path", None):                               # cables run overhead here
            continue
        b = _box(it.shape)
        c = np.array([[x, y, z] for x in b[:, 0] for y in b[:, 1] for z in b[:, 2]])
        for m in it.mats:
            q = c @ m[:3, :3].T + m[:3, 3]
            a, z = q.min(0), q.max(0)
            if a[1] < lo[1] and z[1] > lo[1] - 900 and a[2] < 2000 and z[2] > 30:
                if a[0] > hi[0]:
                    right = min(right, a[0])
                elif z[0] < lo[0]:
                    left = max(left, z[0])
                else:
                    return 0.0, lo
    return float(right - left), lo


def clearances(live, earth, s):
    """Measure the bare metal air gaps in the line and neutral cubicle."""
    pp = min((nearest(live[a], live[b]) for a, b in ("AB", "BC", "AC")), key=lambda r: r[0])
    pe = min((nearest(live[k], earth) for k in "ABC"), key=lambda r: r[0])
    ne = nearest(live["N"], earth)
    pn = min((nearest(live[k], live["N"]) for k in "ABC"), key=lambda r: r[0])
    rule = "NEC Table 495.24, 13.8 kV, 95 kV BIL, inside an enclosure"
    say = lambda r: f"Measured on the model: {r[1].lower()} to {r[2].lower()}. {rule}"
    rows = [dict(title="Air gap between phases, line cubicle", value=pp[0], limit=C.AIR_PP, basis=say(pp)), dict(title="Air gap, phase to earthed metal, line cubicle", value=pe[0], limit=C.AIR_PG, basis=say(pe)),
            dict(title="Air gap, neutral bars to earthed metal, line cubicle", value=ne[0], limit=C.AIR_PG, basis=say(ne) + "; the neutral rises to 8 kV in an earth fault"),
            dict(title="Air gap, phase to neutral bars, line cubicle", value=pn[0], limit=C.AIR_PP, basis=say(pn)),
            dict(title="Working space in front of the 15 kV switchgear", value=HO.IY1 - GE.YF, limit=1800.0, basis="NEC Table 110.34(A), condition 2, 9 to 25 kV"),
            dict(title="Aisle, motor control centre to control panels", value=RO.Y_CAB - RO.MYF, limit=1200.0, basis="NEC Table 110.26(A)(1), condition 3, 480 V"),
            dict(title="Aisle in front of the battery", value=(HO.IX1 - 516.0) - (GE.SEC["S0"][1] + 25.0), limit=900.0, basis="NEC 480 and 110.26, 125 V DC"),
            dict(title="Space behind an open cubicle door, cubicle to house wall", value=HO.HY0 - CU.Y1, limit=762.0, basis="NEC 110.33(A), equipment worked on dead only"),
            dict(title="Clear height under the cable trays", value=HO.Z_CTRL + RAIL_B - 50.0, limit=2400.0, basis="Design brief, 2.4 m walkway. Lowest steel is the arm on the posts")]
    (a0, a1), (c0, c1), _ = W.SLAB
    (b0, b1), (d0, d1), _ = W.BLOCK
    a1 = YA.X_SLAB
    edge = lambda x, y: min(x - a0, a1 - x, y - c0, c1 - y, float(np.hypot(max(b0 - x, 0, x - b1), max(d0 - y, 0, y - d1))) - W.JOINT)
    for d in sorted({d for *_, d in CU.SLAB_BOLTS}):
        near = min(((edge(x, y), x, y) for x, y, q in CU.SLAB_BOLTS if q == d))
        rows.append(dict(title=f"Edge distance of M{d} anchors in the slab", value=near[0], limit=5.0 * d, basis=f"Least at X {near[1]:.0f}, Y {near[2]:.0f}; five diameters keeps resin anchors from splitting the edge. Slab taken to X {a1:.0f}"))
    fr = front_room(s)
    rows.append(dict(title="Free depth in front of the drop rack doors", value=fr[0], limit=914.0, basis=(f"Least: {fr[1]}, to {fr[2].lower()}" if fr[1] else f"Nothing of this subsystem within {fr[0]:.0f} mm of any door") + ". NEC Table 110.26(A)(1), condition 1, 480 V"))
    rows.append(dict(title="Free space in front of the cubicle's truck doors", value=-1954.0 - (2 * CU.XM - CU.X0), limit=762.0,
                     basis="NEC 110.33(A). KNOWN SHORTFALL: the enclosure's landing rail at X -1954 cannot move without blocking a door. The door leaves, 587 mm, still open fully and the truck, 400 mm, still rolls out"))
    hr = handle_room(s)
    if hr:
        rows.append(dict(title="Free width at the changeover handle of the oil filter", value=hr[0], limit=900.0, basis=f"Between electrical parts, from the handle's end at Y {hr[1][1]:.0f} outward for 900 mm; handle read from the oil system's finished parts"))
    ex = exit_gap(s)
    rows.append(dict(title="Nearest electrical part to the engine removal path", value=ex[0], limit=10.0, basis=f"Measured on the model: {ex[1].lower()} to layout.ENGINE_EXIT, X {L.ENGINE_EXIT[0][0]:.0f} to {L.ENGINE_EXIT[0][1]:.0f}, open toward -Y"))
    C.CLEAR.write_text(json.dumps(rows, indent=1), encoding="utf-8")
    C.MEAS.write_text(json.dumps(RUNS, indent=1), encoding="utf-8")
    return rows


def build():
    RUNS.clear()
    CU.SLAB_BOLTS.clear()
    YA.FRONTS.clear()
    s = ESub("electrical", "EL")
    live, earth = CU.build(s)
    GE.build(s)
    HO.build(s)
    RO.build(s)
    YA.build(s)
    s.close()
    clearances(live, earth, s)
    C.main(show=False)


if __name__ == "__main__":
    build()
