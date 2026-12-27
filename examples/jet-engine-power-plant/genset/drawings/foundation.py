"""ST-201: foundation loading. Plan of the block with every anchor, pad and column, and the loads on each for the main cases."""
from __future__ import annotations

import hashlib

from .common import *
from .baseplate import ordinate_y
from ..calc import skid as D
from ..calc import steelwork as W


def loads():
    """Loads on the concrete from the designers' own frame models, kN, down positive: {support tag: {case: (x, y, down)}}. Kept until a model changes."""
    from ..kit import CACHE
    root = ROOT / "genset" / "calc"
    files = [root / "skid.py", root / "feet.py", root / "steelwork.py", BUILD / "basis.json", BUILD / "baseplate_halves.json", CACHE / "feet.json"]
    key = hashlib.sha1(b"".join(f.read_bytes() for f in files if f.exists()) + b"3").hexdigest()[:12]
    out = CACHE / "dwg" / f"foundation-{key}.json"
    if out.exists():
        return json.loads(out.read_text())
    q = D.loads()
    f = D.model()
    g = D.GRAV
    wt, acc = f.body(az=-g), (0, 0, -g)
    res = {"weight": [f.solve(wt, acc=acc)], "running": [f.solve(wt + D.steady(f, q), thermal=True, acc=acc), f.solve(wt + D.steady(f, q), acc=acc)]}
    fd = D.fault_response(D.model(rotor=True), q)
    m = f.machine
    res["short"] = [f.solve(wt + f.point([(m["generator"]["node"], (0, 0, 0, s * fd["peak_torque"] * max(1.0, fd["factor"]), 0, 0)), (m["gearbox"]["node"], (0, 0, 0, q["gearbox"] * q["fault_mesh"], 0, 0)),
                                         (m["engine"]["node"], (0, 0, 0, q["engine"] * q["fault_mesh"], 0, 0))]), acc=acc) for s in (1, -1)]
    res["quake"] = []
    for ax, ay in ((1, 0), (-1, 0), (0, 1), (0, -1)):
        a = (0.3 * g * ax, 0.3 * g * ay, -g)
        res["quake"].append(f.solve(f.body(*a), acc=a))
    skid = {}
    for k, rs in res.items():
        for i, s in enumerate(f.sup):
            R = np.array([r.R[i][:3] for r in rs]) / 1000
            skid.setdefault(s["tag"], {})[k] = dict(most=float(R[:, 2].max()), least=float(R[:, 2].min()), side=float(np.hypot(R[:, 0], R[:, 1]).max()), x=float(abs(R[:, 0]).max()), y=float(abs(R[:, 1]).max()))
    st, lt = W.solve_steel(), W.solve_steel(light=True)
    col = {}
    for s in (st, lt):
        for (x, y), v in s["bases"].items():
            e = col.setdefault(f"{x:.0f} {y:.0f}", dict(down=0.0, up=0.0, side=0.0, moment=0.0))
            for nm, r in v:
                e["down"], e["up"] = max(e["down"], r[2] / 1000), max(e["up"], -r[2] / 1000)
                e["side"], e["moment"] = max(e["side"], math.hypot(r[0], r[1]) / 1000), max(e["moment"], math.hypot(r[3], r[4]) / 1000)
    data = dict(skid=skid, columns=col, total=float(sum(r[2] for r in res["weight"][0].R) / 1000), fault=float(fd["peak_torque"] * max(1.0, fd["factor"]) / 1000))
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(data))
    return data


def supports():
    """Numbered supports of the skid: (number, tag in the model, X, Y, kind)."""
    out = []
    xs = [*D.ANCHOR_A, *D.ANCHOR_B]
    for row, g in (("A", 1), ("B", 4)):
        out += [(f"{row}{i}", f"anchor {g} {x:.0f}", x, D.ANCHOR_Y[g], "anchor") for i, x in enumerate(xs, 1)]
    inner = sorted([*D.INNER, *D.LEGS], key=lambda q: (q[0], q[1]))
    out += [(f"C{i}", f"inner {g} {x:.0f}", x, D.GIRDER[g][0], "pad") for i, (g, x) in enumerate(inner, 1)]
    return out


def draw():
    Q = loads()
    S = Sheet("ST-201", "Foundation loading", size="A1", material=MAT["CONCRETE"].spec, mass="See table", treatment="Epoxy grout 25 thick under every sole plate", tolerance="Anchors \u00b13, sole plates level 0.1", finish="Not applicable")
    S.ts = ts = 4.1
    n = ts * 0.86
    (x0, x1), (y0, y1), (z0, _) = W.BLOCK
    at = (24 + 14 - x0 / 50, 138)
    v = Flat([[(x0, y0), (x1, y0), (x1, y1), (x0, y1), (x0, y0)]], 1 / 50, at)
    S.view(v, w=0.6)
    S.heading(24, 27, "Plan of the foundation block", v, "Distances from the middle of the gear mesh, X 0, and the engine axis, Y 0")
    bx, by = L.BASE_X, L.BASE_Y
    f = lambda pts: "M" + "L".join("%.2f %.2f" % v.xy(*p) for p in pts) + "Z"
    S.path(f([(bx[0], by[0]), (bx[1], by[0]), (bx[1], by[1]), (bx[0], by[1])]), 0.25, dash="6 2")
    S.text(*v.xy(-3000, 850), "Outline of the baseplate", n * 0.95)
    S.centerline(v, (x0, 0), (x1, 0), 4); S.centerline(v, (x0, L.Y_GEN), (L.BASE_SPLIT_X, L.Y_GEN), 4)
    sup = supports()
    for no, tag, x, y, kind in sup:
        w, h = (190, 180) if kind == "anchor" else (150, 140) if "inner" in tag and x not in D.LEG_X else (95, 140)
        S.path(f([(x - w, y - h), (x + w, y - h), (x + w, y + h), (x - w, y + h)]), 0.3, "#fff")
        if kind == "anchor":
            S.cross(v, (x, y), size=1.8)
        up = {"A": 1, "B": -1}.get(no[0], -1 if y > 1000 else 1)
        a, b = v.xy(x, y + up * h)
        S.text(a, b + (n + 0.6 if up < 0 else -1.2), no, n * 0.95, "middle", halo=True)
    for y in D.ANCHOR_Y.values():
        S.path(f([(D.X_FIX - 150, y - 180), (D.X_FIX + 150, y - 180), (D.X_FIX + 150, y + 180), (D.X_FIX - 150, y + 180)]), 0.3, "#bbb")
    cols = sorted(Q["columns"], key=lambda k: tuple(map(float, k.split())))
    kn = {}
    for i, k in enumerate(cols, 1):
        x, y = map(float, k.split())
        kn[k] = f"K{i}"
        S.path(f([(x - 210, y - 210), (x + 210, y - 210), (x + 210, y + 210), (x - 210, y + 210)]), 0.5, "#fff")
        a, b = v.xy(x, y)
        S.path(f"M{a-2.4} {b-2.4}h4.8M{a-2.4} {b+2.4}h4.8M{a} {b-2.4}v4.8", 0.5)
        S.text(a + (5.4 if x < 7000 else -5.4), b + 1.3, kn[k], n * 0.95, "start" if x < 7000 else "end", halo=True)
    for (x, y), nm in zip(D.GUIDES, ("G1", "G2")):
        a, b = v.xy(x, y)
        S.path(f"M{a-1.6} {b-0.8}h3.2v1.6h-3.2Z", 0.3, "#111"); S.text(a + (3.5 if nm == "G2" else -3.5), b + 1.3, nm, n * 0.95, "start" if nm == "G2" else "end", halo=True)
    xs = sorted({x for _, t, x, y, k in sup if k == "anchor"})
    S.ordinate(v, [x0, *xs, x1, 0.0], v.xy(0, y0)[1] + 20, zero=0.0, start=y0, size=n, sign=True, fmt="{:.0f}")
    ordinate_y(S, v, [y0, W.YL, D.ANCHOR_Y[1], D.GIRDER[2][0], 0.0, L.Y_GEN, D.GIRDER[3][0], D.GIRDER[4][0], D.ANCHOR_Y[4], W.YR, y1], v.xy(x1, 0)[0] + 13, start={q: x1 for q in (y0, W.YL, D.ANCHOR_Y[1], D.GIRDER[2][0], 0.0, L.Y_GEN, D.GIRDER[3][0], D.GIRDER[4][0], D.ANCHOR_Y[4], W.YR, y1)}, size=n)
    section(S, n, Q)
    tables(S, n, Q, sup, kn)
    return S


def section(S, n, Q):
    """Block cut along the shaft line, with the reinforcement and one anchor."""
    (x0, x1), (y0, y1), (z0, _) = W.BLOCK
    v = Flat([[(x0, z0), (x1, z0), (x1, 0), (x0, 0), (x0, z0)]], 1 / 50, (24 + 14 - x0 / 50, 284))
    S.view(v, w=0.5)
    S.heading(24, 250, "Block from the left", v)
    it = item("structure", "Anchor bolt M42")
    b = solid("structure", "Anchor bolt M42").moved(loc(it["matrices"][0])).bounding_box()
    for x in (*D.ANCHOR_A, *D.ANCHOR_B):
        S.path("M%.2f %.2fL%.2f %.2f" % (*v.xy(x, b.min.Z), *v.xy(x, b.max.Z)), 0.35)
        S.path("M%.2f %.2fh4" % (v.xy(x, b.min.Z)[0] - 2, v.xy(x, b.min.Z)[1]), 0.6)
    for z in (z0 + 75, -75):
        S.path("M%.2f %.2fL%.2f %.2f" % (*v.xy(x0 + 75, z), *v.xy(x1 - 75, z)), 0.25)
    S.dim(v, (x0, z0), (x1, z0), 0, f"{x1 - x0:g}", size=n, level=v.xy(0, z0)[1] + 9)
    S.dim(v, (x1, z0), (x1, 0), 8, f"{-z0:g}", size=n, axis="v")
    st = check("structure", "Steel in the block, both faces")["basis"].split(";")[0]
    S.text(v.xy(x0, 0)[0], v.xy(0, z0)[1] + 20, f"Reinforcement: {st}. Anchors {it['name'].split('Anchor bolt ')[1]}, class 8.8, set {-b.min.Z:.0f} deep in sleeves, {len(D.ANCHOR_A) + len(D.ANCHOR_B)} in each row.", n)
    C = lambda t: check("structure", t)
    rows = [["Block and soil", "Result", "Limit"]]
    for t, lab, u in (("Soil pressure, weight only", "Soil pressure from weight", "kPa"), ("Soil pressure with wind", "Soil pressure with wind or earthquake", "kPa"), ("Foundation block weight against", "Block weight over machine weight", "x"), ("Offset of the total weight", "Weight off the middle of the block", "%"),
                      ("Foundation block against tipping", "Safety against tipping", "x"), ("Foundation block against sliding", "Sliding, share of friction used", ""), ("Largest vibration magnification", "Vibration magnification at 30 Hz", "x"), ("Vibration of the foundation block", "Vibration of the block", "mm/s rms"), ("Skid anchor bolt pulling a cone", "Concrete cone at one anchor", "kN")):
        try:
            r = C(t)
        except KeyError:
            continue
        rows.append([lab, f"{r['value']:.3g} {u}".strip(), f"{'min.' if r['kind'] == 'min' else 'max.'} {r['limit']:.3g}"])
    S.table(38, 350, rows, [92, 40, 34], size=n, head=True)
    rows = [["Loads used", ""], ["Skid with machines and oil, standing", f"{Q['total']:,.0f} kN"], ["Generator short circuit, torque on the frame", f"{Q['fault']:,.0f} kNm, dynamic factor included"], ["Earthquake", "0.3 g sideways in any direction, on every mass"], ["Wind on the steelwork", f"{W.WIND_V:.0f} m/s"], ["Anchor bolt tension, every bolt", f"{D.PRELOAD/1000:.0f} kN"],
            ["Unbalance", "ISO 21940-11 G2.5 on every rotor"], ["Soil", f"{check('structure', 'Soil pressure with wind')['limit']:.0f} kPa allowable, shear wave speed {W.SOIL['vs']:g} m/s, both assumed"]]
    S.table(222, 350, rows, [96, 112], size=n, head=True)
    g = {k: v for k, v in Q["skid"].items() if k.startswith(("guide", "fixed"))}
    rows = [["Sideways holds", "Running", "Short circuit", "0.3 g"]]
    for k, t in g.items():
        ax = "x" if k.startswith("fixed") else "y"
        nm = {"guide, generator end": "Guide G1, across", "guide, exhaust end": "Guide G2, across"}.get(k, f"Fixed point, {'left' if k.endswith('1') else 'right'}, lengthwise")
        rows.append([nm, *[f"{t[c][ax]:.0f} kN" for c in ("running", "short", "quake")]])
    S.table(38, 424, rows, [92, 34, 38, 34], size=n, head=True)


def tables(S, n, Q, sup, kn):
    bx, _ = S.block_box()
    Wd = S.w - 10 - bx
    q = n * 0.93
    rows = [["No.", "X", "Y", "Weight", "Running", "", "Short circuit", "", "0.3 g", "", "Side"], ["", "", "", "", "most", "least", "most", "least", "most", "least", "any"]]
    for no, tag, x, y, kind in sup:
        t = Q["skid"][tag]
        f = lambda v: f"{v:.0f}".replace("-0", "0") if abs(v) < 0.5 else f"{v:.0f}".replace("-", "\u2212")
        rows.append([no, f"{x:.0f}".replace("-", "\u2212"), f"{y:.0f}".replace("-", "\u2212"), f(t["weight"]["most"]), f(t["running"]["most"]), f(t["running"]["least"]), f(t["short"]["most"]), f(t["short"]["least"]), f(t["quake"]["most"]), f(t["quake"]["least"]), f(max(t[c]["side"] for c in ("running", "short", "quake")))])
    w = [15, 21, 21, 20, 20, 20, 21, 21, 20, 20]
    y = S.table(bx, 30, rows, [*w, Wd - sum(w)], size=q, head=True, align="crrrrrrrrrr", title="Loads on the concrete at each anchor (A, B) and pad (C), kN, down positive")
    rows = [["Column", "X", "Y", "Most down", "Most up", "Side", "Moment kNm"]]
    for k, no in kn.items():
        c = Q["columns"][k]
        x_, y_ = k.split()
        rows.append([no, x_.replace("-", "\u2212"), y_.replace("-", "\u2212"), f"{c['down']:.0f}", f"{c['up']:.0f}", f"{c['side']:.0f}", f"{c['moment']:.0f}"])
    y = S.table(bx, y + 11, rows, [22, 26, 26, 34, 34, 34, Wd - 176], size=q, head=True, align="crrrrrr", title="Steel columns, worst of all ASCE 7 strength combinations, kN")
    S.notes = ["The skid is held down by the anchors only; pads C just bear. Add the bolt tension to every anchor load. A negative figure is a pull that the bolt tension must cover.",
               "Running figures include torque, engine thrust and uneven heating of the skid. The torques cancel within the skid, so the block sees almost none.",
               "Soil data are assumed. A site investigation must confirm them before the block is built."]


if __name__ == "__main__":
    import sys
    from .build_all import single
    single("foundation", sys.argv[1:])
