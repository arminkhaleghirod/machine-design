"""CP-201: high speed and low speed disc couplings. Assemblies, one end of each enlarged, parts, bolting and duty."""
from __future__ import annotations

import re

from .common import *
from ..parts import couplings as C
from ..parts import gearbox as gb

TAGS = {"High speed": ("HS", L.Y_ENG, L.HS_FLANGE_X, L.ENG_DRIVE_X, C.HS, L.HS_FLANGE), "Low speed": ("LS", L.Y_GEN, L.GEN_FLANGE_X, L.LS_FLANGE_X, C.LS, L.LS_FLANGE)}
STEEL_ONE = ("bolt", "Stud", "nut", "Washer", "washer", "sleeve", "bushing")          # drawn whole in a section


def pieces_of(tag):
    """Every piece of one coupling and the two shaft flanges, moved so that the axis is X and the first flange face is X = 0: [(name, solid, whole)]."""
    _, y0, xa, xb, q, _ = TAGS[tag]
    home = Location((-xa, -y0, -L.Z_CL))
    out = []
    for it in items("couplings")["items"]:
        std = it["kind"] == "std" and it["name"].startswith(("Fitted bolt", "Stud", "Washer", "High nut", "Hex nut")) and any(f"M{d}" in it["name"] for d in ({24} if tag == "High speed" else {30, 42}))
        if not (it["name"].startswith(tag) and "guard" not in it["name"]) and not std:
            continue
        s = _brep_("couplings", it["pn"])
        for m in it["matrices"]:
            if (m[0][3] > 0) == (tag == "High speed"):
                out.append((it["name"], home * loc(m), s))
    return out


def _brep_(sub, pn):
    from .common import _brep
    return _brep(sub, pn)


def shaft_ends(tag):
    """The two shaft flanges, cut short."""
    _, y0, xa, xb, q, _ = TAGS[tag]
    big = 1200.0
    keep = lambda s, x0, x1: s.intersect(box(x0, x1, -big, big, -big, big)).solids()[0]
    if tag == "High speed":
        a = keep(pinion_plain(), L.HS_FLANGE_X - 90, L.HS_FLANGE_X + 1).moved(Location((-xa, 0, 0)))
        st = item("engine_cold", "LP front stub shaft")
        b = _brep_("engine_cold", st["pn"]).moved(Location((-xa, -y0, -L.Z_CL)) * loc(st["matrices"][0]))
        return a, keep(b, xb - xa - 1, xb - xa + 90)
    r = item("generator", "Rotor forging")
    a = _brep_("generator", r["pn"]).moved(Location((-xa, -y0, -L.Z_CL)) * loc(r["matrices"][0]))
    b = solid("gearbox", "Wheel shaft").moved(Location((-xa, 0, 0)))
    return keep(a, -120, 9), keep(b, xb - xa - 9, xb - xa + 110)


def section_parts(tag, x0=-1e4, x1=1e4):
    """Aligned section: the upper half through an adapter bolt, the lower half through a spacer bolt (turned 45 degrees into the plane)."""
    up, dn = box(-3000, 3000, -900, 900, 0, 900), box(-3000, 3000, -900, 900, -900, 0)
    turn = Location((0, 0, 0), (45, 0, 0))
    parts = []
    hatch = {"spacer": 45, "adapter": -45, "disc pack": 60, "anti-flail": 60}
    for nm, at, s in pieces_of(tag):
        whole = any(k in nm for k in STEEL_ONE)
        for half_, rot_ in ((up, None), (dn, turn)):
            loc_ = at if rot_ is None else rot_ * at
            p = s.moved(loc_)
            b = p.bounding_box()
            if b.max.X < x0 or b.min.X > x1 or (b.max.Z < 0.5 if rot_ is None else b.min.Z > -0.5):
                continue
            if whole:
                c = p.center()
                if abs(c.Y) < 1.0:
                    parts.append(dict(shape=p, cut=False))
                continue
            h = p.intersect(half_)
            ang = next((v for k, v in hatch.items() if k in nm), 45)
            for k in (h.solids() if h is not None else []):
                parts.append(dict(shape=k, hatch=ang if rot_ is None else ang, gap=1.1 if "disc pack" in nm else 2.2))
    for s, ang in zip(shaft_ends(tag), (30, 30)):
        parts.append(dict(shape=s, hatch=ang, gap=3.0))
    return parts


def stud_data(tag, size):
    """Preload and nut torque, read from the coupling checks so the sheet cannot disagree with them."""
    f = check("couplings", f"{tag} flange: friction grip")["basis"]
    n, d, gr, share, kn = re.search(r"(\d+) x M(\d+) class ([\d.]+) at (\d+) % of yield \((\d+) kN", f).groups()
    nm = re.search(r"the nut needs ([\d,]+)", check("couplings", f"{tag} studs: room round a nut")["basis"]).group(1)
    return int(n), int(d), gr, int(share), int(kn), int(nm.replace(",", ""))


def nut_torque(d, f, mu=0.12):
    """Same tightening formula as the checks: thread and nut face friction 0.12, oiled."""
    from ..kit import ISO
    p = ISO[d][0]
    d2 = d - 0.6495 * p
    return f * (0.159 * p + 0.578 * d2 * mu) / 1000 + f * mu * (0.95 * ISO[d][1] + d + 1) / 4 / 1000


def draw():
    S = Sheet("CP-201", "Shaft couplings", size="A1", material="See parts list", treatment="Oiled against rust; flange faces bare and dry", mass=None, tolerance="ISO 2768-mK")
    S.ts = ts = 4.1
    n = ts * 0.9
    num = {k: i + 1 for i, k in enumerate(("spacer", "adapter", "disc pack", "pack bushing", "pack washer", "bolt sleeve", "anti-flail ring"))}
    where = {"High speed": dict(asm=(74, 98), det=(92, 318), pack=(300, 258), y=27, y2=184), "Low speed": dict(asm=(92, 476), det=(302, 618), pack=(486, 476), y=376, y2=376)}
    for tag, w in where.items():
        key, y0, xa, xb, q, fl = TAGS[tag]
        span = xb - xa
        parts = section_parts(tag)
        v = Proj(parts, "side", 1 / 5, at=w["asm"], cut=0.0, smooth=False)
        v.vis = [l for l in v.vis if max(abs(p[1]) for p in l) > 0.1]          # the two halves meet on the axis; that line is not an edge
        S.view(v)
        S.centerline(v, (-120, 0), (span + 120, 0), 4)
        r = q["r_rim"]
        S.heading(24, w["y"], f"{tag} coupling, section", v, "Upper half through an adapter bolt, lower half through a spacer bolt")
        lv = v.xy(0, -r)[1]
        S.dim(v, (0, -fl["od"] / 2), (span, -fl["od"] / 2), 0, f"{span:g} \u00b1 0.5 cold, packs flat", size=n, level=lv + 22)
        sp = solid("couplings", f"{tag} spacer")
        b = sp.bounding_box()
        tb = turned(sp)
        S.dim(v, (b.min.X, -r), (b.max.X, -r), 0, f"{b.max.X - b.min.X:g} \u00b1 0.2", size=n, level=lv + 11)
        mid = [t for t in tb if t["x0"] < span / 2 < t["x1"]]
        od, idd = max(t["d"] for t in mid if t["outside"]), min(t["d"] for t in mid if not t["outside"])
        S.dia(v, span * (0.5 if tag == "Low speed" else 0.36), od / 2, f"Ø{od:g} h11", size=n, at=13 if tag == "Low speed" else 12)
        if tag == "High speed":
            S.dia(v, span * 0.62, idd / 2, f"Ø{idd:g} H11", size=n, at=9.5)
        else:
            S.text(v.xy(span / 2, 0)[0], v.xy(0, -od / 2)[1] + 8, f"Bore Ø{idd:g} H9", n, "middle"); S.text(v.xy(span / 2, 0)[0], v.xy(0, -od / 2)[1] + 8 + n * 1.35, "tuned wall", n, "middle")
        S.dim(v, (span - 60, r), (span - 60, -r), 0, f"Ø{2*r:g}", size=n, axis="v", level=v.xy(span + (110 if tag == "High speed" else 120), 0)[0] + 9)
        S.text(*v.xy(-60, r + 34), {"High speed": "Gearbox pinion", "Low speed": "Generator"}[tag], n, "middle"); S.text(*v.xy(span + 60, r + 34), {"High speed": "Engine", "Low speed": "Gear wheel"}[tag], n, "middle")
        # ------------------------------------------------ one end enlarged
        u1 = q["u_ring"] + q["ring"] + 32
        lo = 60 if tag == "High speed" else 214
        d = Proj(section_parts(tag, -130, u1 + 30), "side", 1 / 2, at=w["det"], cut=0.0, smooth=False)
        clip_view(d, (-125, lo, u1 + 22, r + 6))
        S.view(d)
        S.heading(d.xy(-125, 0)[0], w["y2"], f"{'Gearbox' if tag == 'High speed' else 'Generator'} end, upper half", d)
        break_line(S, *d.xy(-88, lo), *d.xy(u1 + 22, lo))
        up = d.xy(0, r)[1]
        rb = q["r_bolt"]
        spots = [("adapter", (q["u_back"] + 10, r - 14) if tag == "High speed" else (22, r - 14), -8, 18), ("pack washer", (q["u_front"] + 4, rb + q["d_wash"] / 2 - 3), 0, 26), ("disc pack", (q["u_pack"] + q["pack"] / 2, rb + q["r_lobe"] - 2), 9, 30),
                 ("spacer", (q["u_rim"] + q["rim"] / 2, r - 5), 14, 20), ("bolt sleeve", (q["u_rim"] + q["rim"] - 4, rb + q["d_sleeve"] / 2 - 2), 26, 34), ("anti-flail ring", (q["u_ring"] + q["ring"] / 2, r - 7), 30, 19), ("pack bushing", (q["u_pack"] + 3, rb - q["d_bush"] / 2 + 2), *((-24, -28) if tag == "High speed" else (4, -34)))]
        for nm, p, dx, dy in spots:
            S.balloon(d, p, num[nm], dx, dy)
        dn = d.xy(0, lo)[1]
        us = [0.0, q["u_back"], q["u_front"], q["u_pack"], q["u_pack"] + q["pack"], q["u_rim"], q["u_rim"] + q["rim"], q["u_ring"], q["u_ring"] + q["ring"]]
        S.ordinate(d, us, dn + 20, zero=0.0, start=lo, size=n, fmt="{:g}")
        S.text(d.xy(0, 0)[0], dn + 33, "From the shaft flange face", n)
        # ------------------------------------------------ disc pack seen along the shaft
        pk = solid("couplings", f"{tag} disc pack")
        e = Proj([pk], "aft", 1 / 5, at=w["pack"], smooth=False)
        S.view(e)
        S.heading(w["pack"][0] - r / 5 - 2, w["y2"], f"{tag} disc pack", e, "Seen along the shaft")
        S.pitch_circle(e, (0, 0), rb)
        for i in range(q["n"]):
            t = 2 * math.pi * i / q["n"]
            S.cross(e, (rb * math.cos(t), rb * math.sin(t)), size=2.2)
        S.centerline(e, (-r, 0), (r, 0), 3); S.centerline(e, (0, -r), (0, r), 3)
        h = pattern_any(pk)
        lam = int(round(q["pack"] / q["lam"]))
        S.leader(e, (rb * math.cos(math.radians(45)) + 10, rb * math.sin(math.radians(45)) + 10), 14, 14, [f"{h[1]} x Ø{h[0]:g} H8", f"on Ø{2*rb:g}, for the", "bushings"], n)
        S.text(w["pack"][0], w["pack"][1] + r / 5 + 9, f"{lam} sheets of {q['lam']:g} mm, link width {q['w_link']:g}", n, "middle")
        S.text(w["pack"][0], w["pack"][1] + r / 5 + 9 + n * 1.35, "Bolts alternate: adapter, spacer", n, "middle")
    tables(S, num, n)
    return S


def pattern_any(s):
    (k, c), *_ = sorted(((k, c) for k, c in holes(s).items()), key=lambda z: z[0][0])
    return k[0], c, k[1]


def tables(S, num, n):
    x0, y0 = S.block_box()
    W = S.w - 10 - x0
    ab = lambda m: MAT[m].spec.split(",")[0]
    rows = [["No.", "Part, for each coupling", "High", "Low", "Material", "kg, high", "kg, low"]]
    for nm, k in num.items():
        h, l = all_items("couplings", f"High speed {nm}"), all_items("couplings", f"Low speed {nm}")
        q = lambda a: str(sum(i["qty"] for i in a))
        rows.append([str(k), nm[0].upper() + nm[1:], q(h), q(l), "Stainless 301 strip" if nm == "disc pack" else ab(h[0]["mat"]), f"{h[0]['mass']:.2f}", f"{l[0]['mass']:.2f}"])
    rj = json.loads((BUILD / "couplings" / "rotors.json").read_text())
    rows.append(["", "Whole coupling with bolts", "", "", "", f"{rj['hs']['mass']:.0f}", f"{rj['ls']['mass']:.0f}"])
    y = S.table(x0, 24, rows, [12, 66, 14, 14, W - 146, 20, 20], size=n * 0.94, head=True, align="clcclrr", title=None)
    hs, ls = stud_data("High speed", 24), stud_data("Low speed", 42)
    B = {t: [i for i in items("couplings")["items"] if i["name"].startswith(f"Fitted bolt M{d}")] for t, d in (("High speed", 24), ("Low speed", 30))}
    by_len = notes_of("couplings", "Measure the stretch")                                # the checks say how the high speed studs are to be tightened
    grip, stress = check("couplings", "High speed flange: friction grip"), check("couplings", "High speed studs: pull and twist")
    band = (math.ceil(hs[4] * grip["limit"] / grip["value"]), math.floor(hs[4] * stress["limit"] / stress["value"])) if by_len else None      # least for the grip, most for the stud
    rows = [["Bolting", "Size and class", "Each end", "Preload", "Tightened by"]]
    for t, sd, dd in (("High speed", hs, 24), ("Low speed", ls, 30)):
        rows.append([f"{t}, flange studs", f"M{sd[1]}, {sd[2]}", str(sd[0]), f"{band[0]} to {band[1]} kN" if band and t == "High speed" else f"{sd[4]} kN, {sd[3]} % yield", "Stretch, note 2" if by_len and t == "High speed" else f"{round(sd[5], -1):,} Nm"])
        f = 0.60 * gb.PROOF["12.9"] * gb.AS_[dd]
        rows.append([f"{t}, pack bolts, fitted", f"M{dd}, 12.9", "8", f"{f/1000:.0f} kN, 60 % yield *", f"{round(nut_torque(dd, f), -1):,.0f} Nm *"])
    y = S.table(x0, y + 7, rows, [66, 38, 22, 52, W - 178], size=n * 0.94, head=True, align="llcll")
    S.text(x0, y + 5, "Torques for oiled threads and nut faces, friction 0.12.  * Coupling maker to confirm.", n * 0.9)
    ld = basis()["gear"]["loads"]
    r = basis()["speeds"]
    pk = notes_of("couplings", "Peak torque")[0]
    ls_pk, hs_pk = re.search(r"([\d.]+) kNm at the low speed", pk).group(1), re.search(r"([\d.]+) kNm at the high speed", pk).group(1)
    ck = lambda a: check("couplings", a)
    ax = lambda t: ck(f"{t} coupling: endways")["limit"]
    ang = lambda t: ck(f"{t} disc pack: fatigue")["basis"]
    deg = lambda t: re.search(r"([\d.]+) degree misalignment", ang(t)).group(1)
    rows = [["Duty", "High speed", "Low speed"], ["Speed", f"{r['lp']:,.0f} rpm", f"{r['gen']:,.0f} rpm"], ["Torque at 25 MW", f"{ld['t1']/1000:.1f} kNm", f"{ld['t2']/1000:.1f} kNm"], ["Peak in a generator short circuit", f"{hs_pk} kNm", f"{ls_pk} kNm"],
            ["Grip of the flange joint at that peak", f"{ck('High speed flange: friction')['value']:.2f} x", f"{ck('Low speed flange: friction')['value']:.2f} x"],
            ["Endways movement used in the design", f"\u00b1{ax('High speed'):g}", f"\u00b1{ax('Low speed'):g}"], ["Angle at each disc pack, running", f"{deg('High speed')}°", f"{deg('Low speed')}°"],
            ["First whirling speed of the tube", f"{ck('High speed tube whirling')['value']:,.0f} rpm", f"{ck('Low speed tube whirling')['value']:,.0f} rpm"],
            ["Twist stiffness", f"{rj['hs']['k_twist']/1e6:.2f} MNm/rad", f"{rj['ls']['k_twist']/1e6:.1f} MNm/rad"]]
    y = S.table(x0, y + 12, rows, [92, (W - 92) / 2, (W - 92) / 2], size=n * 0.94, head=True)
    sp = L.HS_FLANGE["spigot"], L.LS_FLANGE["spigot"]
    S.notes = [f"Spigots: Ø{sp[0]:g} H6/m5 at the high speed flanges, Ø{sp[1]:g} H6/m5 at the low speed flanges, so the coupling stays centred within its balance grade.",
               "Flange joints work by friction. Degrease both faces and tighten in three rounds in a cross pattern with a low profile hydraulic wrench."
               + (f" High speed studs: measure the stretch of every stud against a calibrated one. The preload must lie between {band[0]} and {band[1]} kN, closer than any torque wrench can hold." if band else ""),
               "Fitted pack bolts: Ø24 and Ø30 h6 shanks in H7 holes, reamed with adapter, bushings and spacer together. Match-mark every part.",
               "Balance the parts, then the assembly, ISO 21940-11 G2.5; keep bolts in their own holes.",
               "The low speed tube is a tuned spring. Do not change its wall: it keeps the first twist frequency away from 30 Hz.",
               "The coupling maker is to confirm strip fatigue strength, pack stiffness and pack bolt preload (API 671)."]


if __name__ == "__main__":
    import sys
    from .build_all import single
    single("couplings", sys.argv[1:])
