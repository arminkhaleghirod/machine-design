"""GP-002: the shaft line. Rotating parts, bearings, speeds, critical speeds, cold alignment offsets and run-out limits."""
from __future__ import annotations

import hashlib
import re

from .common import *
from .ga import CORE, pieces

E = L.ENGINE


def rotating(shaft):
    """Pieces that turn with one shaft ("gen" or "lp"), as the model's own lists say."""
    out = []
    for sub in ("generator", "couplings", "gearbox", *CORE):
        f = BUILD / sub / "spin.json"
        if not f.exists():
            continue
        d = json.loads(f.read_text()).get(shaft, {})
        for it in items(sub)["items"]:
            if it["pn"] in d:
                k = d[it["pn"]] if isinstance(d, dict) else "all"
                out.append((sub, it, list(range(len(it["matrices"]))) if k == "all" or not isinstance(k, list) else k))
    return out


def journals():
    """Where each journal runs at full load and where it lies at rest, measured from the bearing centre, mm (Y right, Z up).
    Running positions come from the same oil film solver as the design; at rest the shaft lies on the bearing metal."""
    from ..calc import bearings as br
    from ..calc import gears, ratings, train
    from ..kit import CACHE
    from ..parts import gearbox as gb
    import inspect
    key = hashlib.sha1((inspect.getsource(br) + inspect.getsource(train.generator_rotor) + inspect.getsource(train.wheel_rotor) + inspect.getsource(train.lateral) + repr(basis()["gear"]["loads"])).encode()).hexdigest()[:12]
    f = CACHE / "dwg" / f"journals-{key}.json"
    if f.exists():
        return json.loads(f.read_text())
    from scipy.optimize import fsolve

    def run(b, load, direction):
        d = math.radians(direction)
        p, cb = load * np.array([math.cos(d), math.sin(d)]), b.clearance / 2000

        def total(pos):
            t, out = b.t_in + 6, []
            for _ in range(2):
                out = []
                for pad in b.pads:
                    s = br.pad_state(b, pad, pos[0], pos[1], t_lead=b.t_in + b.carry * (t - b.t_in) * 0.6)
                    t = s["t_exit"]
                    out.append(s)
            return out
        res = lambda q: [(sum(k["fx"] for k in total(q * cb)) + p[0]) / load, (sum(k["fy"] for k in total(q * cb)) + p[1]) / load]
        for e in (0.55, 0.75, 0.35, 0.9):
            for turn in (0.0, 0.5):
                q, *_ = fsolve(res, e * np.array([math.cos(d + turn), math.sin(d + turn)]), full_output=True, epsfcn=1e-6, xtol=1e-6)
                if np.hypot(*res(q)) < 1e-3 and min(k["hmin"] for k in total(q * cb)) > 15e-6:
                    return q * b.clearance / 2
        raise RuntimeError("no running position found")
    g = gears.GearSet()
    ld = gears.loads(g, ratings.SHAFT_CAP)
    out = {}
    # pinion: the solver turns the shaft toward rising angles, the pinion turns the other way, so its result is mirrored about the load line
    a = 180 - math.degrees(math.atan2(ld["ft"], ld["fr"]))
    y, z = run(br.tilting("pinion", 220, 220, ratings.N_LP, 2 * gb.CB_P, a), math.hypot(ld["ft"], ld["fr"]) / 2, a)
    t = 2 * math.radians(a) - math.atan2(z, y)
    r = math.hypot(y, z)
    low = sorted(((p % 360) for p in gb.PIVOTS), key=lambda p: abs(p - 270))[:2]
    m, h = math.radians(sum(low) / 2), math.radians(abs(low[0] - low[1]) / 2)
    rest = gb.CB_P / math.cos(h)
    out["pinion"] = dict(run=[r * math.cos(t), r * math.sin(t)], rest=[rest * math.cos(m), rest * math.sin(m)])
    b, *_ = train.wheel_rotor()
    p = np.array([ld["fr"] / 2, -ld["ft"] / 2 - b.mass * 9.81 / 2])
    a = math.degrees(math.atan2(p[1], p[0]))
    u = np.array([math.cos(math.radians(a)), math.sin(math.radians(a))])
    c = -(gb.CP_W - gb.CB_W) * u                                                       # centre of the lower lobe
    out["wheel"] = dict(run=run(br.lemon("wheel", 280, 210, ratings.N_GEN, 2 * gb.CB_W, a), float(np.hypot(*p)), a).tolist(), rest=[float(c[0]), float(c[1] - gb.CP_W)])
    b, *_ = train.generator_rotor()
    from ..parts import generator as gn
    out["generator"] = dict(run=run(br.lemon("generator", 340, 240, ratings.N_GEN, gn.CLR, -90.0), b.mass * 9.81 / 2, -90.0).tolist(), rest=[0.0, -gn.CLR / 2])
    f.parent.mkdir(parents=True, exist_ok=True)
    f.write_text(json.dumps(out))
    return out


def turned_cold():
    """How far each machine is turned in plan when cold, mm per metre: positive moves its far end to the right, looking forward.
    It is the opposite of what heat and torque do in the skid model, and its size is checked against the baseplate notes."""
    from ..calc import skid as D
    from ..kit import CACHE
    root = ROOT / "genset" / "calc"
    files = [root / "skid.py", root / "feet.py", BUILD / "basis.json", BUILD / "baseplate_halves.json", CACHE / "feet.json"]
    f = CACHE / "dwg" / f"turn-{hashlib.sha1(b''.join(q.read_bytes() for q in files if q.exists())).hexdigest()[:12]}.json"
    if not f.exists():
        m, q = D.model(), D.loads()
        w, acc = m.body(az=-D.GRAV), (0, 0, -D.GRAV)
        c = D.coupling_shift(m, m.solve(w + D.steady(m, q), thermal=True, acc=acc), m.solve(w, acc=acc), D.depth_growth())
        f.parent.mkdir(parents=True, exist_ok=True)
        f.write_text(json.dumps({k: {a: float(b) for a, b in v.items()} for k, v in c.items()}))
    c = json.loads(f.read_text())
    out = {"low speed": c["ls"]["yaw"], "high speed": -c["hs"]["yaw"]}           # the generator reaches forward from its coupling, the engine aft
    for k, v in out.items():
        said = float(re.search(r"turned ([\d.]+) mm per metre", notes_of("baseplate", "Cold alignment", k)[0]).group(1))
        if abs(abs(v) - said) > 0.011:
            raise ValueError(f"{k}: the model turns {v:.3f}, the note says {said}")
    return out


def offsets():
    """Cold offsets of the shaft next to the gearbox at each coupling, mm: (right, up) from skid heat and torque, from the bearings, and together."""
    j = journals()
    lift = {k: np.array(v["run"]) - np.array(v["rest"]) for k, v in j.items()}
    lift["engine"] = np.zeros(2)                                                        # rolling bearings
    out = {}
    for key, who, mate in (("low speed", "generator", "wheel"), ("high speed", "engine", "pinion")):
        t = check("baseplate", f"Angle at the {key} coupling when hot")["basis"]
        z, hl, y, lr = re.search(r"set ([\d.]+) mm (high|low) and ([\d.]+) mm to the (left|right)", t).groups()
        skid = np.array([float(y) * (1 if lr == "right" else -1), float(z) * (1 if hl == "high" else -1)])
        brg = lift[mate] - lift[who]                                                    # a mate that rises more needs its neighbour set higher
        n = notes_of("baseplate", "Cold alignment", key)[0]
        ax = re.search(r"It moves ([\d.]+) mm (away from|toward)", n).groups()
        out[key] = dict(who=who, mate=mate, skid=skid, bearing=brg, total=skid + brg, axial=(float(ax[0]), ax[1]))
    return out


def draw():
    S = Sheet("GP-002", "Shaft line and alignment", size="A1", material="Not applicable", treatment="Not applicable", tolerance="As noted", finish="Not applicable", mass="Not applicable")
    S.ts = ts = 4.1
    n = ts * 0.9
    B = basis()
    x_l = min(a[0] for s, it, k, a, b in pieces() if s == "generator" and it["name"].startswith(("Rotor forging", "Exciter")))
    v = MeshView(rotating("gen") + rotating("lp"), "top", 1 / 20, at=(24 + 326, 118), px=9, jump=60)
    S.view(v, w=0.2)
    S.heading(24, 27, "Rotating parts from above", v, "Distances from the middle of the gear mesh, X 0")
    S.centerline(v, (-6500, L.Y_GEN), (900, L.Y_GEN), 3); S.centerline(v, (-950, 0), (4850, 0), 3)
    X = L.eng
    brg = [("1", L.GEN_BRG_X[0], L.Y_GEN, 170), ("2", L.GEN_BRG_X[1], L.Y_GEN, 170), ("3", L.WHEEL_BRG_X[0], L.Y_GEN, 140), ("4", L.WHEEL_BRG_X[1], L.Y_GEN, 140), ("5", L.PINION_BRG_X[0], 0.0, 110), ("6", L.PINION_BRG_X[1], 0.0, 110),
           ("7", X(E["brg1"]), 0.0, 130), ("8", X(E["brg2"]), 0.0, 100), ("9", X(E["brg5"]), 0.0, 90)]
    gx = sum(_collar()) / 2
    for k, x, y, r in brg + [("T", gx, L.Y_GEN, 200)]:
        for sg in (1, -1):                                                              # bearing blocks as crossed boxes on both sides of the shaft
            a, b = v.xy(x - (60 if k in "789T" else 105), y + sg * r)
            c, d = v.xy(x + (60 if k in "789T" else 105), y + sg * (r + 70))
            S.rect(a, b, c, d, 0.3, "#fff"); S.path(f"M{a:.2f} {b:.2f}L{c:.2f} {d:.2f}M{a:.2f} {d:.2f}L{c:.2f} {b:.2f}", 0.15)
    up, dn = v.xy(0, 1490)[1], v.xy(0, -1050)[1]
    for k, x, y, r in brg + [("T", gx, L.Y_GEN, 200)]:
        above = y > 1
        S.balloon(v, (x, y + (r + 70) * (1 if above else -1)), k, {"7": -5, "8": 5, "T": 5, "4": -3}.get(k, 0), (v.xy(x, y + (r + 70) * (1 if above else -1))[1] - up) if above else -(dn - 12 - v.xy(x, y - r - 70)[1]))
    st = [L.GEN_BRG_X[0], L.GEN_BRG_X[1], L.GEN_FLANGE_X, L.LS_FLANGE_X, L.WHEEL_BRG_X[0], 0.0, L.WHEEL_BRG_X[1], L.HS_FLANGE_X, L.ENG_DRIVE_X, X(E["brg1"]), X(E["brg2"]), X(E["brg5"])]
    S.ordinate(v, st, dn + 17, zero=0.0, start=-960, size=n, sign=True, fmt="{:.0f}")
    y2 = v.xy(0, 1500)[1]
    S.dim(v, (L.GEN_FLANGE_X, L.Y_GEN + 300), (L.LS_FLANGE_X, L.Y_GEN + 300), 0, size=n, level=y2 - 2)
    S.dim(v, (L.HS_FLANGE_X, 170), (L.ENG_DRIVE_X, 170), 0, size=n, level=v.xy(0, 420)[1])
    S.dim(v, (4950, 0), (4950, L.Y_GEN), 3, size=n, axis="v")
    sp = B["speeds"]
    for x, y, t, d in ((-3625, L.Y_GEN, [f"{sp['gen']:,.0f} rpm, clockwise seen", "from the generator end"], -1), (3950, 0.0, [f"{sp['lp']:,.0f} rpm, clockwise seen", "from the exhaust end"], 1)):
        a, b = v.xy(x, y)
        S.path(f"M{a:.2f} {b + 9*d:.2f}V{b - 9*d:.2f}", 0.5); S.arrow(a, b - 9 * d, 90 * d, 4)
        for i, s in enumerate(t):
            S.text(a, (v.xy(0, -760)[1] + 4 if d > 0 else v.xy(0, 1420)[1] - 4) + i * n * 1.35, s, n, "middle", halo=True)
    alignment(S, n)
    twist_map(S, n)
    data(S, n)
    S.info["scale"] = f"{scale_text(v.scale)}, or as noted"
    return S


def _collar():
    from ..parts import gearbox as gb
    return gb.COLLAR


def alignment(S, n):
    """Target diagrams: where the neighbouring shaft must stand when cold, seen from behind looking forward."""
    o, tn = offsets(), turned_cold()
    S.text(24, 236, "Cold alignment targets, seen from the exhaust end looking forward", S.ts * 1.3, bold=True)
    S.text(24, 236 + S.ts * 1.5, "Scale 50:1. Shafts at rest in their bearings, machines at one temperature. The cross is the gearbox shaft; the ring is where the other shaft must stand, with its \u00b10.05 tolerance", n)
    k = 50.0
    for i, (key, q) in enumerate(o.items()):
        cx, cy = 100 + i * 175, 306
        S.circle(cx, cy, 44, 0.15)
        S.path(f"M{cx-47} {cy}H{cx+47}M{cx} {cy-47}V{cy+47}", 0.2, dash="7 1.4 1.4 1.4")
        for t in range(1, 9):
            for sx, sy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                p = t * 0.1 * k
                if p < 44:
                    S.path(f"M{cx + sx*p - sy*0.8:.2f} {cy + sy*p - sx*0.8:.2f}l{sy*1.6:.2f} {sx*1.6:.2f}", 0.15)
        x, y = cx + q["total"][0] * k, cy - q["total"][1] * k
        S.path(f"M{cx} {cy}L{x:.2f} {y:.2f}", 0.35)
        S.circle(x, y, 0.05 * k, 0.5, "#fff"); S.circle(x, y, 0.5, 0, "#111")
        S.text(cx, 262 - 5, f"{key.capitalize()} coupling, {q['who']} shaft", S.ts, "middle", bold=True)
        S.text(cx + 48, cy + 1.3, "right", n * 0.9); S.text(cx - 48, cy + 1.3, "left", n * 0.9, "end"); S.text(cx + 2, cy - 45, "up", n * 0.9)
        side = lambda v: f"{abs(v):.2f} {'right' if v > 0 else 'left'}"
        hi = lambda v: f"{abs(v):.2f} {'up' if v > 0 else 'down'}"
        rows = [["", "Sideways", "Height"], ["Skid heat and torque", side(q["skid"][0]), hi(q["skid"][1])], ["Shafts lifting in their bearings", side(q["bearing"][0]), hi(q["bearing"][1])], ["Set when cold, at rest", side(q["total"][0]), hi(q["total"][1])]]
        y = S.table(cx - 76, 360, rows, [66, 42, 42], size=n * 0.94, head=True)
        S.text(cx - 76, y + 5, f"Turn the {q['who']} in plan {abs(tn[key]):.2f} mm per metre, its far end to the {'right' if tn[key] > 0 else 'left'}.", n)
    S.text(24, 404, "One division is 0.1 mm. Read the offsets between the shafts themselves, by indicator or laser, turning both together. Repeat hot after the first full load run.", n)


def twist_map(S, n):
    """Twist frequencies of the whole train against the frequencies that could drive them."""
    r = json.loads((BUILD / "couplings" / "rotors.json").read_text())
    hz = [h for h in r["twist_hz"] if h < 130]
    sp = basis()["speeds"]
    x0, y0, w, h, top = 34.0, 520.0, 545.0, 52.0, 130.0
    f = lambda v: x0 + v / top * w
    S.text(24, 436, "Twist frequencies of the shaft line against what can excite them", S.ts * 1.3, bold=True)
    S.text(24, 436 + S.ts * 1.5, "Six mass model with the drawn shafts and couplings. Grey bands are 10 % either side of each exciting frequency; no twist frequency may fall inside", n)
    ex = [(sp["gen"] / 60, "generator speed"), (60.0, "line frequency"), (sp["lp"] / 60, "engine speed"), (120.0, "twice line")]
    for v, t in ex:
        S.path(f"M{f(v*0.9):.2f} {y0-h:.2f}H{f(min(v*1.1, top)):.2f}V{y0:.2f}H{f(v*0.9):.2f}Z", 0, "#dfe3e6")
        S.path(f"M{f(v):.2f} {y0-h:.2f}V{y0:.2f}", 0.2, dash="4 1.5")
        S.text(f(v), y0 - h - 6.6, f"{v:.1f} Hz", n, "middle"); S.text(f(v), y0 - h - 2, t, n, "middle")
    S.rect(x0, y0 - h, x0 + w, y0, 0.25)
    for i, v in enumerate(hz, 1):
        S.path(f"M{f(v):.2f} {y0 - h * 0.72:.2f}V{y0:.2f}", 0.9)
        S.circle(f(v), y0 - h * 0.72, 1.6, 0, "#111")
        m = min(abs(v / e - 1) * 100 for e, _ in ex)
        S.text(f(v) + 3.5, y0 - h * 0.72 + 1.4, f"Twist {i}: {v:.1f} Hz", n, halo=True)
        S.text(f(v) + 3.5, y0 - h * 0.72 + 1.4 + n * 1.35, f"{m:.0f} % clear", n, halo=True)
    for v in range(0, 131, 10):
        S.path(f"M{f(v):.2f} {y0}V{y0+1.5}", 0.2)
        S.text(f(v), y0 + 1.8 + n, str(v), n, "middle")
    S.text(x0 + w / 2, y0 + 3 + n * 2.3, "Hz", n, "middle")


def size_of(sub, name):
    b = solid(sub, name).bounding_box()
    return b.max.X - b.min.X


def data(S, n):
    from ..parts import gearbox as gb
    from ..parts import generator as gn
    B = basis()["lateral"]
    x0, _ = S.block_box()
    W = S.w - 10 - x0
    lb = {"pinion": size_of("gearbox", "Pad babbitt lining"), "wheel": size_of("gearbox", "Wheel bearing babbitt")}
    q = {k: B[k]["bearing"] for k in B}
    mm = lambda k, d, ln, c: [f"Ø{d:g} x {ln:g}", f"{c:.2f}", f"{q[k]['unit_load'] * d * ln / 1000:.0f}", f"{q[k]['hmin']:.0f}", f"{q[k]['tmax']:.0f}"]
    lg = _gen_length()
    play = "%.2f" % float(re.search(r"wheel shaft ([\d.]+) mm", item("gearbox", "Thrust bearing shim")["note"]).group(1))
    flt = re.search(r"can move ([\d.]+) mm", notes_of("gearbox", "Axial float")[0]).group(1)
    rows = [["No.", "Bearing", "Journal", "Clear.", "kN", "Film", "°C"], ["1, 2", "Generator, two lobe sleeve", *mm("generator", 2 * gn.JR, lg, gn.CLR)], ["3, 4", "Wheel, two lobe sleeve", *mm("wheel", 2 * gb.R_W, lb["wheel"], 2 * gb.CB_W)],
            ["5, 6", "Pinion, five tilting pads", *mm("pinion", 2 * gb.R_J, lb["pinion"], 2 * gb.CB_P)], ["T", "Wheel thrust, 8 pads each side", f"Ø{2*gb.R_COL:g} collar", play, re.match(r"([\d.]+) kN", check("gearbox", "Thrust pad pressure")["basis"]).group(1), f"{check('gearbox', 'Thrust bearing oil film')['value']:.0f}", ""]]
    from ..parts._ec_lines import BRG
    b1, b2 = BRG["no1"], BRG["no2"]
    r5 = item("engine_hot", "No. 5 bearing roller")
    ball = re.search(r"([\d.]+) kN", check("package", "LP thrust bearing basic life with")["basis"]).group(1)
    rows += [["7", "Engine No. 1, thrust ball", f"{b1['n']} x Ø{b1['d']:g}", "", ball, "", ""], ["8", "Engine No. 2, roller", f"{b2['n']} x Ø{b2['d']:g}", "", "", "", ""], ["9", "Engine No. 5, roller", f"{r5['qty']} x Ø{solid('engine_hot', 'No. 5 bearing roller').bounding_box().size.X:.0f}", "", "", "", ""]]
    y = S.table(x0, 30, rows, [14, 76, 44, 20, 16, 20, W - 190], size=n * 0.94, head=True, title="Bearings at 25 MW: clearance on diameter in mm, least film in \u00b5m, hottest oil", align="cllrrrr")
    # critical speeds
    sp = basis()["speeds"]
    gc = [c for c, a in B["generator"]["critical"]]
    base = check("baseplate", "Generator rotor's critical speed on the real feet")
    hz = float(re.match(r"([\d.]+) Hz", base["basis"]).group(1))
    cp = lambda t: check("couplings", t)["value"]
    rows = [["Bending", "Critical speed", "Clear of running by"], ["Generator rotor on rigid feet", f"{max(gc):,.0f} rpm", f"{abs(1 - max(gc) / sp['gen']) * 100:.0f} %, runs above it"],
            ["Generator rotor on the real skid", f"{hz * 60:,.0f} rpm", f"{base['value']:.0f} %, runs above it"], ["Gear wheel", f"none below {1.45 * sp['gen']:,.0f}", "45 % or more"], ["Pinion", f"none below {1.45 * sp['lp']:,.0f}", "45 % or more"],
            ["High speed coupling tube", f"{cp('High speed tube whirling'):,.0f} rpm", f"{(cp('High speed tube whirling') / sp['lp'] - 1) * 100:.0f} %"], ["Low speed coupling tube", f"{cp('Low speed tube whirling'):,.0f} rpm", f"{(cp('Low speed tube whirling') / sp['gen'] - 1) * 100:.0f} %"]]
    y = S.table(x0, y + 13, rows, [84, 60, W - 144], size=n * 0.94, head=True, title="Critical speeds, bending")
    rows = [["Run-out, dial reading", "Limit"], ["Coupling flange faces, on their own journals", "0.015"], ["Coupling spigots", "0.010"], ["Vibration probe tracks, mechanical and electrical", "0.006"], ["Rims of the assembled couplings", "0.05"],
            ["Flange to flange, high speed, cold, packs flat", f"{L.ENG_DRIVE_X - L.HS_FLANGE_X:g} \u00b1 0.5"], ["Flange to flange, low speed, cold, packs flat", f"{L.LS_FLANGE_X - L.GEN_FLANGE_X:g} \u00b1 0.5"], ["Angle between the shafts, each coupling", "0.05 mm per metre"]]
    y = S.table(x0, y + 13, rows, [140, W - 140], size=n * 0.94, head=True, title="Run-out and alignment limits")
    o = offsets()
    ls, hs = o["low speed"], o["high speed"]
    gr = check("couplings", "High speed coupling: endways")
    S.notes = ["The gearbox is fixed. Align the generator and the engine to it with the shims and push screws, then recheck after the hold-down bolts are tight.",
               f"When hot the generator flange moves {ls['axial'][0]:.2f} {ls['axial'][1]} the gearbox and the engine mounts {hs['axial'][0]:.2f} {hs['axial'][1]} it. With the growth of the engine itself the high speed coupling takes up to {gr['limit']:g} either way.",
               f"The wheel thrust bearing T fixes the wheel; the pinion follows it through the teeth and can float {flt} mm each way in its bearings.",
               "Offsets rest on assumed steel temperatures and calculated oil films. Measure the real movement on the first hot run and correct them.",
               "Balance every rotor to ISO 21940-11 G2.5 at its own speed."]


def _gen_length():
    a = [i for i in items("generator")["items"] if "abbitt" in i["name"]]
    if a:
        from .common import _brep
        b = _brep("generator", a[0]["pn"]).bounding_box()
        return round(max(b.max.X - b.min.X, 0))
    return 240


if __name__ == "__main__":
    import sys
    from .build_all import single
    single("shaft_line", sys.argv[1:])
