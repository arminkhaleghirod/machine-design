"""Check of the finished sheets against the solids.

  python -m genset.drawings.crosscheck

1. Every dimension on every sheet: the number that is printed against the distance between the two points it is drawn to.
2. A sample measured again on the saved solids with OpenCascade alone, without using any of the drawing code: faces are found by type and size in the .brep files.
Reads the logs in cache/dwg/svg that build_all leaves behind; prints every disagreement.
"""
from __future__ import annotations

import json
import math
import re
import sys

import numpy as np
from build123d import GeomType, import_brep

from ..kit import CACHE, ROOT

B = ROOT / "build"
sys.stdout.reconfigure(encoding="utf-8", errors="replace")


def sheets():
    return {f.name.split(".")[0]: json.loads(f.read_text(encoding="utf-8")) for f in sorted((CACHE / "dwg" / "svg").glob("*.dims.json"))}


def printed(t):
    """Number at the start of a printed dimension, or None for lettering without one. "7 x 4.43 = 31.0" gives 31.0."""
    t = t.replace("\u2212", "-")
    if "=" in t:
        t = t.split("=")[1]
    m = re.search(r"-?\d+(?:,\d{3})*(?:\.\d+)?", t)
    return float(m.group(0).replace(",", "")) if m else None


def text_against_points(D):
    """Part 1. Tolerance is half of the last printed digit."""
    n, bad = 0, []
    for sh, rows in D.items():
        for kind, a, b, val, t, sc in rows:
            p = printed(t)
            if p is None:
                bad.append((sh, t, "no number")); continue
            n += 1
            if "arc" in t:                                                       # length along the pitch circle; the points give its chord, and the view has its zero on top of that circle
                r = -(a[0] ** 2 + a[1] ** 2) / (2 * a[1])
                val = 2 * r * math.asin(math.dist(a, b) / 2 / r)
            num = re.search(r"\d+(?:\.(\d+))?", (t.split("=")[1] if "=" in t else t).replace(",", ""))
            half = 0.5 * 10 ** -len(num.group(1) or "") + 1e-6
            if abs(abs(p) - abs(val)) > half:
                bad.append((sh, t, round(val, 3)))
    return n, bad


# ================================================================ part 2: the solids on their own
def part(sub, name):
    for it in json.loads((B / sub / "items.json").read_text(encoding="utf-8"))["items"]:
        if it["name"].startswith(name):
            return it, import_brep(str(B / sub / f"{it['pn']}.brep"))
    raise KeyError(name)


def cylinders(s, axis=0, tol=1e-3):
    """[(diameter, from, to, outside, distance of its axis from the main axis)] of all cylinders parallel to an axis (0 X, 1 Y, 2 Z)."""
    out = []
    for f in s.faces():
        if f.geom_type == GeomType.CYLINDER:
            a = f.axis_of_rotation
            d = np.array(tuple(a.direction))
            if abs(abs(d[axis]) - 1) < tol:
                b = f.bounding_box()
                p = np.array(tuple(a.position))
                off = math.hypot(*np.delete(p, axis))
                q = f.position_at(0.5, 0.5)
                n = np.array(tuple(f.normal_at(q)))
                r = np.array(tuple(q)) - p
                r[axis] = 0
                out.append((2 * f.radius, tuple(b.min)[axis], tuple(b.max)[axis], float(n @ r) > 0, off))
    return out


def flats(s, axis=0):
    """Positions of the plane faces square to an axis, with their areas."""
    out = {}
    for f in s.faces():
        if f.geom_type == GeomType.PLANE and abs(abs(tuple(f.normal_at())[axis]) - 1) < 1e-4:
            k = round(tuple(f.center())[axis], 2)
            out[k] = out.get(k, 0) + f.area
    return out


def shaft(D, sh, sub, name, face, sign, rows, tol=0.06):
    """Diameters and stations of a turned part. face: "min" or "max", the end from which the sheet measures; sign: direction."""
    it, s = part(sub, name)
    cy = [c for c in cylinders(s) if c[4] < 0.01]
    b = s.bounding_box()
    st = sorted({round(v, 2) for c in cy for v in c[1:3]} | set(flats(s)))
    dias = {round(c[0], 2) for c in cy}
    zero = face if isinstance(face, float) else (b.min.X if face == "min" else b.max.X)
    for kind, a, b_, val, t, sc in D[sh]:
        p = printed(t)
        if kind == "diameter":
            rows.append((sh, t, min(dias, key=lambda d: abs(d - p)), p, tol))
        elif kind == "ordinate" and sc < 0.6:
            q = [abs(x - zero) for x in st]
            rows.append((sh, f"{name}, station {t}", min(q, key=lambda d: abs(d - abs(p))), abs(p), tol))
    return it, s


def pattern(s, d, axis=0):
    c = [q for q in cylinders(s, axis) if abs(q[0] - d) < 0.05 and not q[3] and q[4] > 5]
    return len({(round(q[4], 1), i) for i, q in enumerate(c)}), sorted({round(2 * q[4], 1) for q in c})


def texts(sh):
    return re.findall(r">([^<>]+)</text>", (CACHE / "dwg" / "svg" / f"{sh}.svg").read_text(encoding="utf-8"))


def main():
    D = sheets()
    n, bad = text_against_points(D)
    print(f"1. {n} printed dimensions on {sum(1 for v in D.values() if v)} sheets against their own end points: {len(bad)} disagree")
    for b in bad:
        print("   ", *b)
    R = []                                             # (sheet, what, measured on the solid, printed, tolerance)
    nums = {sh: [abs(q) for q in (printed(r[4]) for r in v) if q is not None] for sh, v in D.items()}

    def on(sh, what, m, tol=0.06):
        """A size measured on the solid must be printed on the sheet as a dimension."""
        R.append((sh, what, m, min(nums[sh], key=lambda q: abs(q - m)), tol))

    def hole_notes(sh, s, axis=0):
        """Notes such as "16 x Ø43 H12" with "on Ø480": number, size and circle of the holes in the solid."""
        t = texts(sh)
        for i, q in enumerate(t):
            m = re.match(r"(\d+) x Ø([\d.]+)", q)
            c = re.search(r"on Ø([\d.]+)", q + " " + (t[i + 1] if i + 1 < len(t) else ""))
            if m and c:
                k, bc = pattern(s, float(m.group(2)), axis)
                R.append((sh, f"holes, {q.strip(',')}, number", k, int(m.group(1)), 0))
                R.append((sh, f"holes, {q.strip(',')}, circle", bc[0] if bc else 0.0, float(c.group(1)), 0.06))

    J = lambda sub: json.loads((B / sub / "items.json").read_text(encoding="utf-8"))["items"]
    # turned parts: every diameter and every station
    if "GN-201" in D:
        it, s = part("generator", "Rotor forging")
        x = max((a, k) for k, a in flats(s).items() if k > -1400)[1]                 # flange face: the largest flat at that end
        shaft(D, "GN-201", "generator", "Rotor forging", x, -1, R)
        hole_notes("GN-201", s)
    if "EC-201" in D:
        _, s = shaft(D, "EC-201", "engine_cold", "LP front stub shaft", "min", 1, R)
        hole_notes("EC-201", s)
    for sh, start in (("GB-201", "pinion"), ("GB-202", ("wheel shaft", "gear wheel shaft"))):
        nm = [i["name"] for i in J("gearbox") if i["name"].lower().startswith(start) and i["mass"] > 300]
        if sh in D and nm:
            _, s = part("gearbox", nm[0])
            cy = {round(c[0], 2) for c in cylinders(s) if c[4] < 0.01 and c[3]} | {round(2 * max(math.hypot(v.Y, v.Z) for v in s.vertices()), 2)}      # the tooth tips are helical strips, so take the outermost point
            for kind, a, b, val, t, sc in D[sh]:
                if kind == "diameter" and float(printed(t)).is_integer():             # reference and form circles are no faces of the solid
                    R.append((sh, t, min(cy, key=lambda d: abs(d - printed(t))), printed(t), 0.06))
    if "GB-203" in D:
        _, s = part("gearbox", "Gearbox casing, lower half")
        H = [f for f in s.faces() if f.geom_type == GeomType.CYLINDER and abs(f.radius - 190) < 0.01 and abs(tuple(f.axis_of_rotation.direction)[0]) > 0.999]
        ax = sorted({(round(f.axis_of_rotation.position.Y, 3), round(f.axis_of_rotation.position.Z, 3)) for f in H})
        on("GB-203", "distance between the bore axes", ax[-1][0] - ax[0][0], 0.001)
        bb = s.bounding_box()
        on("GB-203", "shaft centre above the feet", ax[0][1] - min(k for k, a in flats(s, 2).items() if a > 80000)); on("GB-203", "length of the lower half", bb.size.X, 0.6); on("GB-203", "width of the lower half", bb.size.Y, 0.6)
        c = part("gearbox", "Bearing cap")[1]
        y = sorted({round(f.axis_of_rotation.position.Y, 2) for f in c.faces() if f.geom_type == GeomType.CYLINDER and abs(f.radius - 19.5) < 0.03})
        on("GB-203", "cap stud holes across", y[-1] - y[0]); on("GB-203", "cap width", c.bounding_box().size.Y); on("GB-203", "cap height", c.bounding_box().size.Z)
    if "CP-201" in D:
        for tag in ("High speed", "Low speed"):
            for i in [i for i in J("couplings") if i["name"].lower().startswith(tag.lower()) and "spacer" in i["name"].lower()][:1]:
                s = import_brep(str(B / "couplings" / f"{i['pn']}.brep"))
                cy = [c for c in cylinders(s) if c[4] < 0.01]
                ln = lambda c: c[2] - c[1]
                on("CP-201", f"{tag} spacer tube, outside", max((c for c in cy if c[3]), key=ln)[0]); on("CP-201", f"{tag} spacer, length", s.bounding_box().size.X)
                if tag == "High speed":
                    on("CP-201", f"{tag} spacer tube, bore", max((c for c in cy if not c[3]), key=ln)[0])
    if "EH-201" in D:
        p, h = part("engine_hot", "Balance piston")[1], part("engine_hot", "Balance piston outer seal")[1]
        d = max(c[0] for c in cylinders(p) if c[3])
        xs = sorted((c[1] + c[2]) / 2 for c in cylinders(p) if c[3] and abs(c[0] - d) < 0.01)
        on("EH-201", f"outer seal, first to last of {len(xs)} teeth", xs[-1] - xs[0])
        gap = (min(c[0] for c in cylinders(h) if not c[3]) - d) / 2
        g = [float(re.match(r"([\d.]+) to", q).group(1)) for q in texts("EH-201") if re.match(r"0\.\d+ to 0\.\d+", q)]
        R.append(("EH-201", "outer seal, least gap", gap, min(g, key=lambda q: abs(q - gap)), 0.001))
    # placed parts: skid, anchors, block, shaft line
    def boxes(sub, want):
        out = []
        for it in J(sub):
            if want(it):
                b = import_brep(str(B / sub / f"{it['pn']}.brep")).bounding_box()
                c = np.array([[x, y, z, 1] for x in (b.min.X, b.max.X) for y in (b.min.Y, b.max.Y) for z in (b.min.Z, b.max.Z)])
                for m in it["matrices"]:
                    q = (c @ np.array(m).T)[:, :3]
                    out.append((q.min(0), q.max(0)))
        return out
    bolts = boxes("structure", lambda i: i["name"].startswith("Anchor bolt M42"))
    xs = sorted({round(float(a[0] + b[0]) / 2, 1) for a, b in bolts})
    for sh in ("BP-201", "ST-201"):
        if sh in D:
            for x in xs:
                on(sh, f"skid anchor at X {x:g}", abs(x))
    blk = boxes("structure", lambda i: i["name"].lower().startswith("foundation block"))
    for sh in ("ST-201", "GP-001"):
        if blk and sh in D:
            on(sh, "length of the foundation block", float(blk[0][1][0] - blk[0][0][0]), 0.6)
    if "GP-002" in D:
        g = part("generator", "Rotor forging")
        x = max((a, k) for k, a in flats(g[1]).items() if k > -1400)[1]
        e = part("engine_cold", "LP front stub shaft")
        xe = e[1].bounding_box().min.X + np.array(e[0]["matrices"][0])[0][3]
        on("GP-002", "generator flange face", abs(x)); on("GP-002", "engine flange face", abs(float(xe)))
        for sub, name, lab in (("gearbox", "Pinion bearing carrier", "pinion bearing"), ("gearbox", "Wheel bearing babbitt", "wheel bearing")):
            q = sorted({round(float(a[0] + b[0]) / 2, 1) for a, b in boxes(sub, lambda i: i["name"].startswith(name))})
            for v in q:
                on("GP-002", f"{lab} at X {v:g}", abs(v), 0.3)
    ok = [abs(m - p) <= t + 1e-9 for _, _, m, p, t in R]
    print(f"2. {len(R)} values measured again on the solids: {ok.count(False)} disagree")
    for (sh, w, m, p, t), o in zip(R, ok):
        if not o:
            print(f"    {sh}: {w}: solid {m:.3f}, printed {p:g}")
    by = {}
    for (sh, *_), o in zip(R, ok):
        by.setdefault(sh, []).append(o)
    print("   " + ", ".join(f"{k} {sum(v)}/{len(v)}" for k, v in sorted(by.items())))
    return bad, [r for r, o in zip(R, ok) if not o]


if __name__ == "__main__":
    main()
