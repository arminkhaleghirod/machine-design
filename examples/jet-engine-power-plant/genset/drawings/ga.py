"""GP-001: general arrangement of the whole package. Plan, side elevation and end view, weights, transport units, lifting and removal spaces."""
from __future__ import annotations

import re

import numpy as np

from .common import *
from ..drawing import _box
from ..calc import skid as D

STRUCT = ("CONCRETE", "GROUT")
WIRE = ("SIGNAL", "LV-CABLE", "MV-CABLE", "CABLE", "HOSE", "CU")
CORE = ("engine_cold", "engine_hot", "engine_ext")


def subs():
    return [p.parent.name for p in sorted(BUILD.glob("*/items.json")) if not p.parent.name.startswith("_") and p.parent.name != "setup"]


@lru_cache(maxsize=None)
def pieces():
    """Every placed piece: (subsystem, item, number, lower corner, upper corner)."""
    out = []
    for s in subs():
        for it in items(s)["items"]:
            a, b, _ = _box(s, it["pn"])
            c = np.array([[x, y, z, 1.0] for x in (a[0], b[0]) for y in (a[1], b[1]) for z in (a[2], b[2])])
            q = np.einsum("nij,cj->nci", np.array(it["matrices"], float)[:, :3], c)
            out += [(s, it, k, u, v) for k, (u, v) in enumerate(zip(q.min(1), q.max(1)))]
    return out


def choose(rule, least=250.0):
    d = {}
    for s, it, k, a, b in pieces():
        if np.linalg.norm(b - a) >= least and it["mat"] not in WIRE and rule(s, it, a, b):
            d.setdefault((s, it["pn"]), (s, it, []))[2].append(k)
    return list(d.values())


def weight(rule):
    """Weight, centre of gravity and outside corners of the pieces a rule accepts. Each piece's centre is taken from its solid's box."""
    m, c, lo, hi = 0.0, np.zeros(3), np.full(3, 1e9), np.full(3, -1e9)
    for s, it, k, a, b in pieces():
        if rule(s, it, a, b):
            m += it["mass"]; c += it["mass"] * (a + b) / 2
            lo, hi = np.minimum(lo, a), np.maximum(hi, b)
    return m, c / max(m, 1e-9), lo, hi


def inside(z, pad=80.0):
    z = np.array(z)
    return lambda a, b: all(z[k][0] - pad <= (a[k] + b[k]) / 2 <= z[k][1] + pad for k in range(3))


def body(s, it, a, b):
    """The package itself, without cables, trays and the buried earth ring."""
    return s != "electrical" or inside(L.M_EHOUSE)(a, b) or inside(L.M_LINE_CUBICLE)(a, b)


def group(sub, *names):
    return lambda s, it, a, b: s == sub and it["name"].startswith(names)


def halves():
    """The two skid halves as they travel: steel from the build, plus the machines that stay bolted on. [(name, kg, cg, lifting stations)]"""
    h = json.loads((BUILD / "baseplate_halves.json").read_text(encoding="utf-8"))
    out = []
    for key, tag, subs_, xs in (("A", "Driven half, with generator and gearbox", ("generator", "gearbox"), D.LIFT_A), ("B", "Turbine half, bare", (), D.LIFT_B)):
        m, c = h[key]["mass"], np.array(h[key]["cg"]) * h[key]["mass"]
        for s in subs_:
            m += items(s)["mass"]; c = c + np.array(items(s)["cg"]) * items(s)["mass"]
        out.append((tag, m, c / m, xs))
    return out


def sling(m, cg, xs, factor=1.35):
    """Load on each of four upright slings by simple balance of weight, kN, with the dynamic factor of the strength check."""
    y1, y4 = D.GIRDER[1][0] - 370.0, D.GIRDER[4][0] + 370.0
    fx, fy = (xs[1] - cg[0]) / (xs[1] - xs[0]), (y4 - cg[1]) / (y4 - y1)
    w = m * 9.81 / 1000 * factor
    return {(xs[0], "left"): w * fx * fy, (xs[0], "right"): w * fx * (1 - fy), (xs[1], "left"): w * (1 - fx) * fy, (xs[1], "right"): w * (1 - fx) * (1 - fy)}


BAR = ("rating", "tread")                                  # gratings and treads print as solid black at this scale


def draw():
    S = Sheet("GP-001", "General arrangement, 25 MW class generator package", size="A0", mass="See table", material="Not applicable", treatment="Outdoor installation. Z 0 is the top of the concrete", tolerance="Nominal dimensions",
              finish="Not applicable")
    S.ts = ts = 5.6
    sc = 1 / 50
    ye, yp, X0, XE = 690.0, 262.0, 262.0, 690.0
    plain = lambda it: not any(q in it["name"] for q in BAR)
    # ------------------------------------------------ elevation along the shaft line
    side = lambda s, it, a, b: plain(it) and (s in ("baseplate", "generator", "gearbox", "couplings", "inlet", "exhaust", *CORE) or (s == "structure" and a[1] < 2600 and it["name"] != "Isolation joint filler"
        and not (it["mat"] in STRUCT and "lab" in it["name"])) or (s == "enclosure" and not it["cover"] and a[1] > -1500 and a[2] < 4300 and b[0] < 5100 and a[0] > -6800))
    el = MeshView(choose(side, 300), "side", sc, at=(X0, ye), px=6)
    S.view(el, w=0.17)
    # ------------------------------------------------ plan with everything above the enclosure roof taken away
    low = lambda s, it, a, b: plain(it) and body(s, it, a, b) and b[2] < 4200 and not (s == "enclosure" and (it["cover"] or a[2] > 3400)) and not (s == "inlet" and a[2] > 3400) \
        and not (s == "structure" and it["mat"] not in STRUCT and a[2] > 200) and not (s == "electrical" and a[2] > 3300)
    pl = MeshView(choose(low, 250), "top", sc, at=(X0, yp), px=6)
    S.view(pl, w=0.17)
    # ------------------------------------------------ end view from the exhaust end
    end = lambda s, it, a, b: plain(it) and body(s, it, a, b) and it["name"] != "Isolation joint filler"
    ev = MeshView(choose(end, 400), "aft", sc, at=(XE, ye), px=6)
    S.view(ev, w=0.17)
    annotate(S, el, pl, ev)
    return S


def annotate(S, el, pl, ev):
    ts = S.ts
    box_ = lambda rule: weight(rule)[2:]
    bx, by = L.BASE_X, L.BASE_Y
    from ..calc import steelwork as W
    (kx0, kx1), (ky0, ky1), (kz0, _) = W.BLOCK
    (sx0, sx1), (sy0, sy1), _ = W.SLAB
    f_lo, f_hi = box_(lambda s, it, a, b: s == "inlet")
    st_lo, st_hi = box_(lambda s, it, a, b: s == "exhaust")
    hot_lo, hot_hi = box_(lambda s, it, a, b: s == "enclosure" and it["name"].startswith("Hot air stack"))
    eh, cu, co = L.M_EHOUSE, L.M_LINE_CUBICLE, L.M_COOLER
    # ================================================ elevation: stations below, heights at the left
    d = lambda v, a, b, off, **k: S.dim(v, a, b, off, size=ts * 0.92, **k)
    g0 = kz0
    d(el, (L.GEN_BRG_X[0], g0), (L.GEN_BRG_X[1], g0), -11)
    d(el, (L.GEN_BRG_X[1], g0), (0, g0), -11)
    d(el, (0, g0), (L.ENG_DRIVE_X, g0), -11, shift=11)
    d(el, (L.ENG_DRIVE_X, g0), (L.COLLECTOR_TOP["center"][0], g0), -11)
    d(el, (bx[0], g0), (L.BASE_SPLIT_X, g0), -23)
    d(el, (L.BASE_SPLIT_X, g0), (bx[1], g0), -23)
    d(el, (bx[0], g0), (bx[1], g0), -35)
    d(el, (kx0, g0), (kx1, g0), -47)
    x_l = -9000.0
    for z, off in ((L.BASE_TOP, -4), (L.Z_CL, -15), (f_hi[2], -26)):
        S.dim(el, (x_l, 0), (x_l, z), off, size=ts * 0.92, axis="v", side=-1, fmt="{:.0f}")
    S.dim(el, (x_l, kz0), (x_l, 0), -26, size=ts * 0.92, axis="v")
    x_r = 9350.0
    S.dim(el, (x_r, 0), (x_r, st_hi[2]), 8, size=ts * 0.92, axis="v")
    S.centerline(el, (-7200, L.Z_CL), (5000, L.Z_CL), 6)
    for x in (*L.GEN_BRG_X, 0.0, L.ENG_DRIVE_X):
        S.line(*el.xy(x, L.Z_CL - 1500), *el.xy(x, g0 - 100), 0.13, "7 1.4 1.4 1.4"); S.sg[-1] = (*S.sg[-1][:4], "centre")
    x, y = el.xy(-8300, f_hi[2] + 1500)
    S.heading(x, el.xy(0, st_hi[2])[1] + 6, "Elevation on the shaft line", el, "Enclosure panels, hot air duct and yard equipment left out")
    # ================================================ plan
    S.heading(S.w * 0 + pl.xy(sx0, 0)[0], pl.xy(0, sy1)[1] - 34, "Plan below Z 4200", pl, "Air intake, duct, stack and roof panels taken off; gratings and cables not shown")
    d(pl, (sx0, sy1), (sx1, sy1), 18)
    d(pl, (sx0, sy1), (eh[0][0], sy1), 7)
    d(pl, (eh[0][0], sy1), (eh[0][1], sy1), 7)
    d(pl, (eh[0][1], sy1), (co[0][0], sy1), 7)
    d(pl, (co[0][0], sy1), (co[0][1], sy1), 7)
    S.dim(pl, (sx0, sy0), (sx0, sy1), -34, size=ts * 0.92, axis="v")
    S.dim(pl, (sx0, by[0]), (sx0, by[1]), -23, size=ts * 0.92, axis="v")
    S.dim(pl, (sx0, 0), (sx0, L.Y_GEN), -12, size=ts * 0.92, axis="v")
    S.centerline(pl, (-1500, 0), (7600, 0), 3); S.centerline(pl, (-9000, L.Y_GEN), (900, L.Y_GEN), 3)
    S.dim(pl, (sx1, W.YL), (sx1, W.YR), 10, size=ts * 0.92, axis="v")
    S.dim(pl, (sx1, sy0), (sx1, 0), 22, size=ts * 0.92, axis="v")
    # engine removal space
    (ex0, ex1), (ey0, ey1), _ = L.ENGINE_EXIT
    (a, b), (c, e) = pl.xy(ex0, ey1), pl.xy(ex1, ey0)
    S.rect(a, b, c, e, 0.35, dash="5 2")
    S.line(a, b, c, e, 0.15, "5 2"); S.line(a, e, c, b, 0.15, "5 2")
    S.sg[-1] = (*S.sg[-1][:4], "centre"); S.sg[-2] = (*S.sg[-2][:4], "centre")
    S.dim(pl, (ex0, ey0), (ex1, ey0), -9, size=ts * 0.92)
    S.dim(pl, (ex1, ey0), (ex1, ey1), -3.6, size=ts * 0.92, axis="v")
    for i, t in enumerate(("Engine removal", "space, keep clear.", "Only bolted", "landings and", "spools here.")):
        S.text((a + c) / 2 - 3.5, pl.xy(0, ey0)[1] - 31 + i * 6.2, t, 4.8, "middle", halo=True)
    # rotor withdrawal
    fr = weight(lambda s, it, a, b: s == "generator" and it["name"].startswith("Frame end plate, exciter"))
    rt = json.loads((BUILD / "generator" / "spin.json").read_text())["gen"]
    turn = [(a, b) for s, it, k, a, b in pieces() if s == "generator" and it["pn"] in rt and (rt[it["pn"]] == "all" or k in rt[it["pn"]])]
    r0, r1 = min(a[0] for a, b in turn), max(b[0] for a, b in turn)
    face = [a[0] for s, it, k, a, b in pieces() if s == "generator" and it["name"].startswith("Frame end plate")]
    far = r0 - (r1 - min(face))
    S.info["far"] = far
    # ================================================ end view
    S.heading(ev.xy(-3400, 0)[0], el.xy(0, st_hi[2])[1] - 14, "End view from the exhaust end", ev)
    S.dim(ev, (sy0, kz0), (sy1, kz0), -19, size=ts * 0.92)
    S.dim(ev, (W.YL, kz0), (0, kz0), -8, size=ts * 0.92)
    S.dim(ev, (0, kz0), (W.YR, kz0), -8, size=ts * 0.92)
    S.dim(ev, (W.YR, kz0), (eh[1][0], kz0), -8, size=ts * 0.92)
    S.dim(ev, (eh[1][0], kz0), (eh[1][1], kz0), -8, size=ts * 0.92)
    S.dim(ev, (sy0, 0), (sy0, hot_hi[2]), -6, size=ts * 0.92, axis="v")
    S.centerline(ev, (0, 0), (0, st_hi[2]), 5)
    balloons(S, el, pl, ev)
    tables(S)


def rows_():
    """Weights by part of the package: (number, name, kg, centre of gravity)."""
    sub = lambda *k: (sum(items(s)["mass"] for s in k), sum(np.array(items(s)["cg"]) * items(s)["mass"] for s in k) / sum(items(s)["mass"] for s in k))
    eng = [k for k in CORE if (BUILD / k / "items.json").exists()]
    lm, lc = weight(lambda s, it, a, b: s == "lube" and inside(L.M_LUBE)(a, b))[:2], weight(lambda s, it, a, b: s == "lube" and inside(L.M_COOLER)(a, b))[:2]
    la, lt = weight(lambda s, it, a, b: s == "lube")[:2], sub("lube")
    zone = lambda k, z: weight(lambda s, it, a, b: s == k and inside(z)(a, b))[:2]
    md = [zone("modules", z) for z in (L.M_FUEL, L.M_WATER, L.M_ENGINE_OIL, L.M_CO2)]
    st = weight(lambda s, it, a, b: s == "structure" and it["mat"] not in STRUCT)[:2]
    cn = weight(lambda s, it, a, b: s == "structure" and it["mat"] in STRUCT)[:2]
    h, q = zone("electrical", L.M_EHOUSE), zone("electrical", L.M_LINE_CUBICLE)
    rest = (sub("lube")[0] - lm[0] - lc[0]) + (sub("modules")[0] - sum(m for m, _ in md)) + (sub("electrical")[0] - h[0] - q[0])
    return [("1", "Engine, CFM56-7B core with new front stages", *sub(*eng)), ("2", "Shaft couplings and guards", *sub("couplings")), ("3", "Reduction gearbox", *sub("gearbox")), ("4", "Generator with exciter", *sub("generator")),
            ("5", "Baseplate with oil tank, empty", *sub("baseplate")), ("6", "Enclosures and ventilation", *sub("enclosure")), ("7", "Air intake: filter house, silencer, plenum", *sub("inlet")), ("8", "Exhaust: collector, silencer, stack", *sub("exhaust")),
            ("9", "Main oil module", *lm), ("10", "Oil cooler", *lc), ("11", "Fuel gas module", *md[0]), ("12", "NOx water module", *md[1]), ("13", "Engine oil and start module", *md[2]), ("14", "CO2 cylinder rack", *md[3]),
            ("15", "Electrical and control house", *h), ("16", "Line and neutral cubicle", *q), ("", "Pipes, cables and trays between modules", rest, None), ("17", "Support steel, stairs and platforms", *st), ("18", "Foundation block and yard slab", *cn)]


def balloons(S, el, pl, ev):
    b = lambda v, p, n, dx, dy: S.balloon(v, p, n, dx, dy, r=S.ts * 0.98)
    b(el, (3500, 1950), 1, 14, 78); b(el, (1500, 1950), 2, 36, 92); b(pl, (150, 900), 3, 0, 60); b(pl, (-3600, 1500), 4, 24, 47)
    b(pl, (2600, 1950), 5, -18, 30); b(pl, (-5900, 5400), 15, 16, 14); b(pl, (-3900, 3300), 16, -30, 16)
    b(pl, (4900, 5900), 10, 48, 16); b(pl, (-4600, -4200), 9, -36, -14); b(pl, (1700, -4200), 13, -28, -34)
    b(pl, (6600, -3900), 11, 12, -44); b(pl, (9300, -3900), 12, 12, -44); b(pl, (6100, 3350), 14, 62, 6)
    b(el, (-4200, 6300), 7, 10, 46); b(el, (6000, 8800), 8, -60, 20)
    b(ev, (-2600, 8200), 6, -18, 34); b(ev, (2350, 3300), 17, 36, 60); b(el, (7500, -800), 18, 26, 4)


def tables(S):
    ts = 5.0
    rows = [["No.", "Part of the package", "t", "X", "Y", "Z"]]
    tot, mom = 0.0, np.zeros(3)
    for n, name, m, c in rows_():
        rows.append([n, name, f"{m/1000:.1f}", *([f"{v/1000:.2f}" for v in c] if c is not None else ["", "", ""])])
        if n != "18":
            tot += m
            mom += m * (np.array(c) if c is not None else mom / max(tot - m, 1))
    rows.append(["", "Total standing on the foundation", f"{tot/1000:.1f}", *[f"{v/1000:.2f}" for v in mom / tot]])
    x, y = 518.0, 34.0
    y2 = S.table(x, y, rows, [13, 118, 18, 18, 18, 18], title="Weights and centres of gravity, from the solid model (X, Y, Z in metres)", size=ts, head=True, align="clrrrr")
    # transport and lifting
    z = lambda sub, zone: weight(lambda s, it, a, b: s == sub and inside(zone, 0)(a, b))
    tr = [["Unit", "L x W x H, m", "t", "Lifted by"]]
    hv = halves()
    gen = weight(lambda s, it, a, b: s in ("generator", "gearbox"))
    size = lambda *v: " x ".join(f"{q/1000:.2f}" for q in v)
    top = gen[3][2] - L.BASE_BOT
    wy = weight(group("baseplate", "Main girder", "Trunnion outer", "Trunnion sling"))
    tr.append([hv[0][0], size(L.BASE_SPLIT_X - L.BASE_X[0], wy[3][1] - wy[2][1], top), f"{hv[0][1]/1000:.1f}", "4 trunnions"])
    tr.append([hv[1][0], size(L.BASE_X[1] - L.BASE_SPLIT_X, wy[3][1] - wy[2][1], L.BASE_TOP - L.BASE_BOT), f"{hv[1][1]/1000:.1f}", "4 trunnions"])
    named = lambda sub, *k: weight(lambda s, it, a, b: s == sub and it["name"].startswith(k))
    said = lambda sub, t, pat: re.search(pat, check(sub, t)["basis"]).group(1)          # weights the lifting checks were made with
    # electrical house: what sits on its own base frame; piers and field cables stay on site
    lo, hi = np.array(L.M_EHOUSE, float).T
    lo, hi = np.array([lo[0] - 300, lo[1] - 300, named("electrical", "House base frame")[2][2] - 1]), hi + [450, 450, 100]
    hs = weight(lambda s, it, a, b: s == "electrical" and (np.array(a) >= lo).all() and (np.array(b) <= hi).all())
    body, ac = named("electrical", "House base frame", "Standing seam roof", "Seam cap"), named("electrical", "Fan guard", "Air conditioner cabinet")
    tr.append(["Electrical and control house", size(*(body[3] - body[2])), f"{hs[0]/1000:.1f}", "4 lugs"])
    oc = named("lube", "Cooler", "Header", "Finned", "Bundle", "Fan")
    tr.append(["Oil cooler", size(*(oc[3] - oc[2])), f"{next(r[2] for r in rows_() if r[0] == '10')/1000:.1f}", "4 lugs"])
    ex = named("exhaust", "Collector")
    tr.append(["Exhaust collector", size(*(ex[3] - ex[2])), said("exhaust", "Lifting plates", r"collector, ([\d.]+) t"), "4 lifting plates"])
    mid = np.mean(L.FILTER_HOUSE[1])                                                     # the house parts along its ridge
    fh = weight(lambda s, it, a, b: s == "inlet" and it["name"].startswith(("Roof plate", "Roof rib", "End wall p", "Filter house edge", "Filter house main", "Lifting lug, filter")) and (a[1] + b[1]) / 2 < mid - 1)
    tr.append(["Filter house, each of two halves", size(*(fh[3] - fh[2])), said("inlet", "Lifting lug of a house half", r"([\d.]+) t on two"), "4 lugs"])
    en = weight(lambda s, it, a, b: s in CORE)
    tr.append(["Engine on its transport stand, stand not included", size(*(en[3] - en[2])), f"{en[0]/1000:.1f}", "Mount lugs"])
    S.info["ac"] = (ac[3][1] - body[3][1]) / 1000
    S.table(x, y2 + 16, tr, [103, 45, 18, 37], title="Main transport units", size=ts, head=True, align="llrl")
    lifting(S, hv)
    ratings_(S)


def ratings_(S):
    P = basis()["points"]
    e = lambda k: f"{P[k]['electric']/1000:.1f}"
    g = basis()["generator"]
    rows = [["Design data", ""], ["Continuous output at 15 \u00b0C, 60 % humidity", f"{e('base')} MW"], ["Peak output at 15 \u00b0C", f"{e('peak')} MW"], ["Continuous output at 40 \u00b0C", f"{e('hot')} MW"],
            ["Shaft power limit held by the control system", "25.0 MW"], ["Generator", f"{g['mva']:.1f} MVA, {g['kv']:g} kV, {g['hz']:.0f} Hz, pf {g['pf']:g}"],
            ["Turbine and generator speed", f"{basis()['speeds']['lp']:,.0f} and {basis()['speeds']['gen']:,.0f} rpm"], ["Exhaust, continuous at 15 \u00b0C", f"{P['base']['w_exh']:.0f} kg/s at {P['base']['t']['5']-273.15:.0f} \u00b0C"],
            ["Fuel gas and NOx water, peak", f"{P['peak']['fuel']:.2f} and {P['peak']['water']:.2f} kg/s"]]
    S.table(752.0, 34.0, rows, [106, 84], title="Ratings, calculated", size=5.0, head=True)


def lifting(S, hv):
    """Both skid halves on the hook, with the load in each sling."""
    from ..calc import steelwork as W
    sx0 = W.SLAB[0][0]
    S.text(752.0, 150.0, "Lifting the skid halves", S.ts * 1.3, bold=True)
    S.text(752.0, 150.0 + S.ts * 1.5, "Scale 1:100. Four upright slings on two spreader beams; loads include the 1.35 dynamic factor", 5.0)
    left = lambda s, it, a, b: s in ("generator", "gearbox") or (s == "baseplate" and b[0] <= L.BASE_SPLIT_X + 1 and a[2] > 45)
    right = lambda s, it, a, b: s == "baseplate" and a[0] >= L.BASE_SPLIT_X - 1 and a[2] > 45
    for rule, at_, (tag, m, cg, xs), hook in ((left, (828.0, 262.0), hv[0], 5600.0), (right, (950.0, 262.0), hv[1], 3000.0)):
        v = MeshView(choose(rule, 400), "side", 1 / 100, at=at_, px=8)
        S.view(v, w=0.17)
        zt = 400.0
        for x in xs:
            S.line(*v.xy(x, zt), *v.xy(x, hook), 0.35)
        S.line(*v.xy(xs[0] - 200, hook), *v.xy(xs[1] + 200, hook), 0.9)
        u, w = v.xy(cg[0], cg[2])
        S.circle(u, w, 2.2, 0.3, "#fff"); S.path(f"M{u} {w}L{u} {w-2.2}A2.2 2.2 0 0 1 {u+2.2} {w}ZM{u} {w}L{u} {w+2.2}A2.2 2.2 0 0 1 {u-2.2} {w}Z", 0, "#111")
        f = sling(m, cg, xs)
        for x, an in ((xs[0], "end"), (xs[1], "start")):
            q, r = v.xy(x, hook)
            for k, side in enumerate(("left", "right")):
                S.text(q, r - 3 - (1 - k) * 6.6, f"{side} {f[(x, side)]:.0f} kN", 5.0, "middle")
        S.dim(v, (xs[0], L.BASE_BOT), (xs[1], L.BASE_BOT), -8, size=5.0, shift=-9 if cg[0] > (xs[0] + xs[1]) / 2 else 9)
        lo = v.xy(cg[0], 0)[1]
        S.dim(v, (xs[0], L.BASE_BOT), (cg[0], L.BASE_BOT), -17, size=5.0, fmt="{:.0f}")
        S.text(v.xy((xs[0] + xs[1]) / 2, 0)[0], lo + 28, tag, 5.2, "middle", bold=True)
        S.text(v.xy((xs[0] + xs[1]) / 2, 0)[0], lo + 35, f"{m/1000:.1f} t, centre of gravity {cg[2]-L.BASE_BOT:.0f} above the skid base", 5.0, "middle")
    S.notes = ["All positions are measured from the middle of the gear mesh (X 0), the engine axis (Y 0) and the top of the concrete (Z 0). X runs aft, Y to the right looking forward, Z up.",
               f"The engine rolls out sideways to the left through the removal space. The generator rotor comes out past the skid end; it needs clear ground to X {S.info['far']:,.0f}" .replace("-", "\u2212") + (f", {sx0 - S.info['far']:,.0f} beyond the end of the yard slab." if S.info["far"] < sx0 else "."),
               f"Weights are calculated from the solids. They are design weights until the units are weighed. The filter house is measured without its weather hoods; the air conditioners stand out {S.info['ac']:.2f} m from the electrical house.",
               "Lift each half only by its four trunnions, slings upright. Drain the oil tank first.",
               "Foundation block and soil data: ST-201. Skid, splice and anchors: BP-201."]


if __name__ == "__main__":
    import sys
    from .build_all import single
    single("ga", sys.argv[1:])
