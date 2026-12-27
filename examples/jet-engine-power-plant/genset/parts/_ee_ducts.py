"""Two ducts that carry surplus LP compressor air from the front frame to the exhaust box, one each side.

Path: outlet flange, bellows, cone 220 to 300 mm, a bend, cone 300 to 400 mm, joint flange, second bend, bellows, straight run, nozzle on
the exhaust box. Fixed to the front tower by two struts and hung from the roof beam at X 3808, so the bellows take all engine movement.
"""
from ._ee_lib import *
from ._ee_mounts import FT, XF

DUCT = dict(face=(3181.0, 437.0, 2387.0), bore=220.0, fod=286.0, bc=262.0, n=16, hole=11.0, d1=300.0, d2=400.0, t=2.5, far=(4800.0, 305.0, 3150.0), xbend=3610.0, bell1=100.0, cone=400.0, r1=245.0, r2=310.0, vane=3.0,
            xbell=3930.0, bell2=150.0)


@memo
def bellows(bore_, t, length, h, n, cuff):
    """Bellows about local Z from z = 0: a plain cuff at each end and n convolutions between them."""
    r, p = bore_ / 2, (length - 2 * cuff) / n
    ins, outs = [(0, r), (cuff, r)], [(0, r + t), (cuff, r + t)]
    for i in range(n):
        z = cuff + i * p
        ins += [(z + 0.32 * p, r + h - t), (z + 0.68 * p, r + h - t), (z + p, r)]
        outs += [(z + 0.32 * p - 0.6 * t, r + h), (z + 0.68 * p + 0.6 * t, r + h), (z + p, r + t)]
    return rev(outs + [(length, r + t), (length, r)] + ins[::-1], axis="z")


@memo
def drilled_ring(od, bore_, t, bc, n, hole, hub_od=0.0, hub_l=0.0):
    """Flange ring about local Z with metal from z = 0 to t. First hole half a pitch from local X."""
    b = tube(od, bore_, t)
    if hub_l:
        b = fuse(b, tube(hub_od, bore_, hub_l))
    return cut(b, *[rod(hole, t + 2).moved(q * Location((0, 0, -1))) for q in circle(n, bc / 2, (0, 0, 0), (0, 0, 1), (1, 0, 0), 180.0 / n)])


def path(sd):
    """Corner points of the centre line and the pieces along it, for one side."""
    d = DUCT
    p0 = np.array((d["face"][0], sd * d["face"][1], d["face"][2]))
    n = np.array((0.0, sd * math.sqrt(0.5), math.sqrt(0.5)))
    p2, p3 = np.array((d["xbend"], sd * d["far"][1], d["far"][2])), np.array((d["far"][0], sd * d["far"][1], d["far"][2]))
    z1 = 20.0 + d["bell1"] + d["cone"]                       # where the first bend's pipe starts, measured along n
    a = z1 + 380.0
    for _ in range(30):                                      # push the corner out until the bend just fits after the cone
        p1 = p0 + n * a
        m = (p2 - p1) / np.linalg.norm(p2 - p1)
        t1 = d["r1"] * math.tan(math.acos(float(n @ m)) / 2)
        a = z1 + 30.0 + t1
    p1 = p0 + n * a
    L12 = float(np.linalg.norm(p2 - p1))
    m = (p2 - p1) / L12
    t1 = d["r1"] * math.tan(math.acos(float(n @ m)) / 2)
    t2 = d["r2"] * math.tan(math.acos(float(m[0])) / 2)
    s1 = t1 + 8.0
    l2 = L12 - s1 - t2 - 24.0
    return dict(p0=p0, n=n, p1=p1, p2=p2, p3=p3, m=m, z1=z1, s1=s1, l2=l2, turn1=math.degrees(math.acos(float(n @ m))), turn2=math.degrees(math.acos(float(m[0]))), L12=L12)


@memo
def front_section(sd, d, key):
    q = path(sd)
    t = d["t"]
    p0, n, p1, m = q["p0"], q["n"], q["p1"], q["m"]
    c1, c2 = p0 + n * q["z1"], p1 + m * q["s1"]
    cone1 = rev([(0, d["bore"] / 2), (0, d["bore"] / 2 + t), (d["cone"], d["d1"] / 2 + t), (d["cone"], d["d1"] / 2)], axis="z").moved(frame(tuple(c1 - n * d["cone"]), tuple(n)))
    bend = sweep_tube([tuple(c1), tuple(p1), tuple(c2)], d["d1"] + 2 * t, d["d1"], d["r1"])
    cone2 = rev([(0, d["d1"] / 2), (0, d["d1"] / 2 + t), (q["l2"], d["d2"] / 2 + t), (q["l2"], d["d2"] / 2)], axis="z").moved(frame(tuple(c2), tuple(m)))
    return fuse(cone1, bend, cone2)


@memo
def turning_vanes(sd, d, key):
    """Two curved plates that split the first bend into three narrower ones, which halves its loss."""
    q = path(sd)
    n, m, R = q["n"], q["m"], d["r1"]
    turn = math.radians(q["turn1"])
    t1 = R * math.tan(turn / 2)
    u = m - n * float(n @ m)
    u /= np.linalg.norm(u)
    o = q["p1"] - n * t1 + u * R
    f = Location(Plane(origin=tuple(o), x_dir=tuple(-u), z_dir=tuple(np.cross(n, u))))          # turning about local Z carries the inlet to the outlet
    ri, ro, h = R - d["d1"] / 2, R + d["d1"] / 2, d["d1"] / 2 - 0.2
    vanes = []
    for k in (1 / 3, 2 / 3):
        rv = ri * (ro / ri) ** k
        w = math.sqrt(h**2 - max(abs(rv - R), abs(rv + d["vane"] - R)) ** 2)
        sec = Face(Wire.make_polygon([Vector(a, 0, b) for a, b in ((rv, -w), (rv + d["vane"], -w), (rv + d["vane"], w), (rv, w))], close=True))
        vanes.append(Solid.revolve(sec, math.degrees(turn), Axis.Z).moved(f))
    return Compound(children=vanes)


@memo
def middle_section(sd, d, key):
    q = path(sd)
    c4 = q["p1"] + q["m"] * (q["s1"] + q["l2"] + 2.0)
    return sweep_tube([tuple(c4), tuple(q["p2"]), (d["xbell"], q["p2"][1], q["p2"][2])], d["d2"] + 2 * d["t"], d["d2"], d["r2"])


def strut(s, foot, top, n, sd, ex, name):
    """Tube strut from a foot plate welded on the tower cap to a lug on the duct ring."""
    z = np.array(unit(foot, top))
    l = float(math.dist(foot, top))
    nn = np.array(n)
    fp = box(foot[0] - 32, foot[0] + 32, foot[1] - 22, foot[1] + 22, foot[2], foot[2] + 10)
    body = tube(42.4, 34.4, l - 50).moved(frame(tuple(foot + z * 4), tuple(z)))
    body = cut(body, box(foot[0] - 80, foot[0] + 80, foot[1] - 80, foot[1] + 80, foot[2] - 60, foot[2] + 5))
    along_ = z - nn * float(z @ nn)
    pl = frame(tuple(np.array(top) - nn * 13.2), tuple(nn), tuple(along_))               # flat end behind the ring lug
    tab = cut(fuse(box(-86, 0, -20, 20, -6, 6), rod(40, 12).moved(Location((0, 0, -6)))), rod(17, 20).moved(Location((0, 0, -10)))).moved(pl)
    s.add(name, fuse(fp, body, tab), mat="A500C", explode=ex, note="Foot welded to the cap of the front tower.")
    bolts(s, 16, [frame(tuple(np.array(top) + nn * 7.0), tuple(nn))], 26.2, grade="8.8", explode=ex)


def ducts(s: Sub):
    s.say("Building two ducts that carry surplus compressor air from the front frame to the exhaust.")
    d = DUCT
    t = d["t"]
    key = repr(sorted(d.items()))
    for sd, nm in ((-1, "left"), (1, "right")):
        ex = (0, sd * 500, 620)
        q = path(sd)
        p0, n, p1, p2, p3, m = (q[k] for k in ("p0", "n", "p1", "p2", "p3", "m"))
        f = frame(tuple(p0), tuple(n), (1, 0, 0))
        s.std("EE-DF1", "Bleed duct inlet flange", lambda: drilled_ring(d["fod"], d["bore"], 12.0, d["bc"], d["n"], d["hole"], d["bore"] + 2 * t, 20.0), f, mat="304L", explode=ex,
              note="Bolts to the bleed outlet on the front frame. Undo this joint and the one at the exhaust box for an engine change.")
        bolts(s, 10, [f * Location((0, 0, -12), (180, 0, 0)) * k for k in circle(d["n"], d["bc"] / 2, (0, 0, 0), (0, 0, 1), (1, 0, 0), 180.0 / d["n"])], 24.0, L=40, grade="8.8", explode=ex)
        s.std("EE-BEL1", "Bleed duct bellows, 220 mm", lambda: bellows(d["bore"], 0.8, d["bell1"], 17.0, 6, 11.0), f * Location((0, 0, 20)), mat="321H", kind="buy", explode=ex, note="Takes up the engine's movement, so the duct never pushes on the front frame.")
        s.add(f"Bleed duct, front section, {nm}", front_section(sd, d, key), mat="304L", explode=ex, tol=1.2, note="Widens from 220 to 400 mm to slow the air down. 2.5 mm stainless sheet.")
        s.add(f"Bleed duct turning vanes, {nm}", turning_vanes(sd, d, key), mat="304L", explode=ex, tol=0.8, note="Two curved plates welded across the bend. They halve the pressure lost in it.")
        fj = frame(tuple(p1 + m * (q["s1"] + q["l2"])), tuple(m), (1, 0, 0))
        s.std("EE-DF2", "Bleed duct joint flange", lambda: drilled_ring(486.0, d["d2"] + 2 * t, 8.0, 456.0, 16, 11.0), [fj * Location((0, 0, -8.0)), fj * Location((0, 0, 2.0))], mat="304L", explode=ex)
        s.std("EE-DG2", "Bleed duct joint gasket", lambda: drilled_ring(486.0, d["d2"], 2.0, 456.0, 16, 11.0), fj, mat="FABRIC", kind="buy", explode=ex)
        bolts(s, 10, [fj * Location((0, 0, 10.0)) * k for k in circle(16, 228.0, (0, 0, 0), (0, 0, 1), (1, 0, 0), 11.25)], 18.0, grade="8.8", explode=ex)
        s.add(f"Bleed duct, middle section, {nm}", middle_section(sd, d, key), mat="304L", explode=ex, tol=1.2)
        x1 = d["xbell"] + d["bell2"]
        s.std("EE-BEL2", "Bleed duct bellows, 400 mm", lambda: bellows(d["d2"], 1.0, d["bell2"], 24.0, 6, 15.0), frame((d["xbell"], p2[1], p2[2]), (1, 0, 0)), mat="321H", kind="buy", explode=ex, note="Takes up the 3 mm the duct grows as it warms and the movement of the exhaust box.")
        s.std("EE-DR", "Bleed duct, rear section", lambda: tube(d["d2"] + 2 * t, d["d2"], d["far"][0] - x1), frame((x1, p2[1], p2[2]), (1, 0, 0)), mat="304L", explode=ex, note="Bolted to the nozzle on the exhaust box.")
        fe = frame(tuple(p3), (-1, 0, 0), (0, 0, 1))
        s.std("EE-DF3", "Bleed duct outlet flange", lambda: drilled_ring(500.0, d["d2"] + 2 * t, 12.0, 465.0, 16, 14.0), fe, mat="304L", explode=ex)
        # ---------------------------------------------------------------- hanger under the roof beam (X 3758 to 3859, underside Z 3778)
        xh = 3846.0
        ro = d["d2"] / 2 + t
        arms = [box(-25, 25, ro + 3, ro + 52, -5, 5), box(-25, 25, -ro - 52, -ro - 3, -5, 5)]
        strap = lambda: cut(fuse(tube(2 * ro + 12, 2 * ro, 50).moved(frame((-25, 0, 0), (1, 0, 0))), *arms), *[rod(17, 40).moved(Location((0, y, -20))) for y in (ro + 34, -ro - 34)])
        ys = [p2[1] + ro + 34, p2[1] - ro - 34]
        s.std("EE-DH1", "Bleed duct hanger band", strap, Location((xh, p2[1], p2[2])), mat="304L", explode=ex)
        s.std("EE-DH2", "Bleed duct hanger rod M16", lambda: rod(16, 3764.0 - p2[2] + 26), [Location((xh, y, p2[2] - 26)) for y in ys], mat="8.8", explode=ex)
        s.std("EE-DH3", "Hanger lug, welded under the roof beam", lambda: cut(box(-12, 12, -30, 30, 0, 32), rod(16, 22).moved(Location((0, 0, -4)))), [Location((xh, y, 3746.0)) for y in ys], mat="A36", explode=ex, note="Welded to the underside of the roof beam at X 3808. It stays when the duct comes off.")
        s.std("N-M16", "Hex nut M16, ISO 4032", lambda: hex_nut(16), [Location((xh, y, p2[2] + 5)) for y in ys] + [Location((xh, y, p2[2] - 5), (180, 0, 0)) for y in ys], mat="8.8", explode=ex)
        # ---------------------------------------------------------------- ring and struts to the front tower, just before the first bend
        rc = p0 + n * (q["z1"] + 20.0)
        fr = frame(tuple(rc), tuple(n), (1, 0, 0))
        od1 = d["d1"] + 2 * t
        yl = np.array(tuple((fr * Location((0, 1, 0))).position - fr.position))
        sg = 1 if yl[2] < 0 else -1                                                         # which way round the ring is down
        lug = [((od1 / 2 + 36) * math.cos(a), (od1 / 2 + 36) * math.sin(a)) for a in np.radians((sg * 28.0, sg * 152.0))]
        rg = cut(fuse(rod(od1 + 50, 14).moved(Location((0, 0, -7))), *[rod(48, 14).moved(Location((x, y, -7))) for x, y in lug]), *[rod(17, 20).moved(Location((x, y, -10))) for x, y in lug], rod(od1, 20).moved(Location((0, 0, -10))))
        s.add(f"Bleed duct support ring, {nm}", rg, fr, mat="304L", explode=ex)
        for x, y in lug:
            top = np.array(tuple((fr * Location((x, y, 0))).position))
            foot = np.array((XF + (165.0 if x > 0 else -150.0), sd * 826.0, FT["z_top"] + FT["cap"]))
            strut(s, foot, top, n, sd, ex, f"Bleed duct strut, {nm}, {'rear' if x > 0 else 'front'}")
    # the outlet joint: the nozzle's gasket and bolts are on this side
    fe = [frame((d["far"][0], sd * d["far"][1], d["far"][2]), (-1, 0, 0), (0, 0, 1)) for sd in (1, -1)]
    bolts(s, 12, [q * Location((0, 0, 12.0)) * k for q in fe for k in circle(16, 232.5, (0, 0, 0), (0, 0, 1), (1, 0, 0), 11.25)], 24.0, grade="8.8", explode=(0, 0, 620))
