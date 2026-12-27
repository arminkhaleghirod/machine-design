"""Pipework on the engine: fuel gas and water rings, the six service connections, oil, balance piston air and the ignition leads.

Every tube is drawn by _ee_lib.route, which refuses a bend that has no room, and is held by a clamp on something real.
"""
from ._ee_lib import *
from . import _ee_agb as A
from ._ee_mounts import FT, N4_Y, RAIL, web_u

EF, EW, EO, EA_ = (260, 0, 0), (120, 0, 0), (0, -260, -260), (420, 260, 0)      # pull-apart directions

# engine flange rims that carry clamp bands: x range, rim radius, band thickness, angle of the first half's middle
BANDS = dict(front=(1380.0, 1412.0, 372.0, 10.0, 0.0), mid=(1821.0, 1840.0, 512.0, 8.0, 45.0), aft=(2173.0, 2195.0, 652.0, 10.0, 45.0))
XB_ = {k: (v[0] + v[1]) / 2 for k, v in BANDS.items()}
RB_ = {k: v[2] + v[3] for k, v in BANDS.items()}

FUEL = dict(x=1612.0, r=480.0, od=38.1, wall=1.65, off=16.0, union=(7.0, 187.0), tee=137.5, tube=(9.53, 0.89))
WATER = dict(x=1440.0, r=500.0, od=19.05, wall=1.65, off=-15.0, union=(12.0, 192.0), tee=143.0, tube=(6.35, 0.89))
ARMS = (27.0, 99.0, 171.0, 207.0, 279.0, 351.0)
R_ARM = 436.0


def tangent(th):
    """Direction round the engine of increasing angle."""
    a = math.radians(th)
    return (0.0, -math.cos(a), -math.sin(a))


def clip(s, band_, p, t, od, explode=None, **kw):
    """Clip a tube to a clamp band. The bracket stands on the band directly under the tube, at the same angle."""
    r, th = polar(p)
    hang(s, p, t, (p[0], *pt(0, RB_[band_], th)[1:]), od, explode=explode, **kw)


def along_tube(pts, x):
    """Point and direction on a polyline where it crosses global X = x."""
    for a, b in zip(pts, pts[1:]):
        if min(a[0], b[0]) - 1e-6 <= x <= max(a[0], b[0]) + 1e-6 and abs(a[0] - b[0]) > 1:
            return plus(a, np.subtract(b, a), (x - a[0]) / (b[0] - a[0])), unit(a, b)
    raise ValueError(f"tube does not cross X {x}")


def radial_frame(x, r, th):
    """Placement on the engine surface: +Z outward, local X aft."""
    return frame(pt(x, r, th), out(th), (1, 0, 0))


# ================================================================ fuel and water rings
def ring_half(x, r, od, wall, a0, a1):
    """Plain tube bent round the engine from angle a0 to a1 (engine axis along X)."""
    pl = Plane((x, 0, r), x_dir=(1, 0, 0), z_dir=(0, -1, 0))
    sec = Face(Wire.make_circle(od / 2, pl), [Wire.make_circle(od / 2 - wall, pl)])
    return Solid.revolve(sec, a1 - a0, Axis.X).moved(Location((0, 0, 0), (a0, 0, 0)))


@memo
def outlet_boss(od, boss, thread, stub, bore_):
    """Outlet stub welded on a ring tube. Origin on the tube's centre line, +Z outward, the ring running along local Y."""
    b = fuse(rod(boss, od / 2 + 11), rod(thread, od / 2 + stub))
    return cut(b, rod(od + 0.3, 80).moved(frame((0, -40, 0), (0, 1, 0))), rod(bore_, od / 2 + stub + 2))


@memo
def ring_branch(od, wall, x, r, th, bo, bi, reach):
    """Inlet branch of a ring, pointing straight out to the left. Engine axis along X."""
    f = frame((x, -r * math.sin(math.radians(th)), r * math.cos(math.radians(th))), (0, -1, 0), (1, 0, 0))
    b = rev([(4, 0), (4, od * 0.46), (36, od * 0.46), (reach - 12, bo / 2), (reach, bo / 2), (reach, 0)], axis="z").moved(f)
    o = f.position
    t_ = (0, -math.cos(math.radians(th)), -math.sin(math.radians(th)))
    seg = rod(od + 1.0, 240).moved(frame((o.X, o.Y - 120 * t_[1], o.Z - 120 * t_[2]), t_, (1, 0, 0)))     # a hair of room for the weld
    return cut(b, seg, rev([(0, 0), (0, od / 2 - wall - 1.2), (36, od / 2 - wall - 1.2), (reach - 12, bi / 2), (reach + 1, bi / 2), (reach + 1, 0)], axis="z").moved(f))


def manifolds(s):
    s.say("Fitting the fuel gas ring and the water ring round the burner, with a bent tube to each of the 20 nozzles.")
    base = Location((X0, 0, ZC))
    names = dict(front="compressor rear flange", mid="turbine case flange", aft="turbine rear frame flange")
    for k, (x0, x1, r, t, turn_) in BANDS.items():
        band(s, f"Bracket band, {names[k]}", x0, x1, r, turn_, t=t, ear=22.0, explode=(300, 0, 0), note="Clamped on the rim of the flange, outside its bolts, so pipe brackets never disturb a pressure joint.")
    x0, rb = XB_["front"], RB_["front"]
    arm = fuse(box(x0 - 2, x0 + 2, -10, 10, rb, R_ARM), box(x0 - 2, FUEL["x"] + 12, -10, 10, R_ARM - 4, R_ARM))
    s.add("Ring support arm", arm, [base * Location((0, 0, 0), (a, 0, 0)) for a in ARMS], mat="321H", explode=EF, note="A springy strip. The hot case grows 3 mm outward and the cool rings do not, so the arm has to give.")
    for a in ARMS:
        for q in (FUEL, WATER):
            hang(s, pt(q["x"], q["r"], a), tangent(a), pt(q["x"], R_ARM, a), q["od"] + 0.3, explode=EF if q is FUEL else EW)
    noz = [18.0 * i for i in range(20)]
    for q, nm, stub, boss, thr, ex in ((FUEL, "Fuel gas", 21.0, 24.0, 16.0, EF), (WATER, "NOx water", 20.0, 18.0, 12.0, EW)):
        outs = sorted((a + q["off"]) % 360 for a in noz)
        u0, u1 = q["union"]
        for a0, a1, side in ((u0, u1, "left"), (u1, u0 + 360, "right")):
            g = math.degrees(1.0 / q["r"])
            s.add(f"{nm} ring, {side} half", ring_half(q["x"], q["r"], q["od"], q["wall"], a0 + g, a1 - g), base, mat="316L", explode=ex, tol=0.5,
                  note="" if side == "right" else "Shares the gas between ten nozzles on this side." if q is FUEL else "Carries one kilogram of water for each kilogram of gas, which cools the flame and cuts the NOx.")
        od = q["od"]
        s.add(f"{nm} ring outlet stub", outlet_boss(od, boss, thr, stub, 6.6 if q is FUEL else 4.2), [radial_frame(q["x"], q["r"], a) for a in outs], mat="316L", explode=ex, tol=0.12, note="Welded on, one for each nozzle.")
        s.add(f"{nm} ring inlet branch", ring_branch(od, q["wall"], q["x"], q["r"], q["tee"], *((60.3, 52.5, 78.0) if q is FUEL else (25.4, 21.2, 60.0))), base, mat="316L", explode=ex)
        un = lambda od=od: cut(fuse(hexagon(math.ceil(od * 1.42), 30).moved(Location((0, 0, -15))), rod(od + 10, 52).moved(Location((0, 0, -26)))), rod(od + 1.6, 60).moved(Location((0, 0, -30))))
        s.std(f"EE-UN-{od:g}", f"Ring union, {od:g} mm tube", un, [frame(pt(q["x"], q["r"], u), tangent(u), (1, 0, 0)) for u in q["union"]], mat="316L", kind="buy", explode=ex, note="Screwed joint. The ring comes off the engine in two halves.")
        LINES.append(dict(name=f"{nm} ring", od=od, wall=q["wall"], pts=[], r=q["r"], length=2 * math.pi * q["r"], bends=0, rmin=None, n=1, mat="316L", duty="fuel" if q is FUEL else "water", bore_l=math.pi / 4 * (od - 2 * q["wall"]) ** 2 * 2 * math.pi * q["r"] * 1e-6))
    turnp = [Location((0, 0, ZC)) * Location((0, 0, 0), (a, 0, 0)) * Location((0, 0, -ZC)) for a in noz]
    od, w = FUEL["tube"]
    o_, x1, top, e = FUEL["off"], 1498.0, 558.0, FUEL["r"] + FUEL["od"] / 2 + 21.0
    pts = [pt(x1, 500, 0), pt(x1, top, 0), pt(x1, top, o_), pt(FUEL["x"], top, o_), pt(FUEL["x"], e, o_)]
    route(s, "Fuel gas pigtail", pts, od, w, r=22.0, at=turnp, explode=EF, duty="fuel", note="The long sideways run lets the nozzle move with the hot case while the ring stays put.")
    tube_nut(s, [radial_frame(x1, 500, a) * Location((0, 0, 0), (0, 0, 30)) for a in noz], od, thread=27.0, af=34.0, explode=EF)
    tube_nut(s, [radial_frame(FUEL["x"], e, a + o_) for a in noz], od, explode=EF)
    od, w = WATER["tube"]
    o_, x1, e = WATER["off"], 1529.0, WATER["r"] + WATER["od"] / 2 + 20.0
    pts = [pt(x1, 490, 0), pt(x1, 532, 0), pt(x1, 532, o_), pt(WATER["x"], 552, o_), pt(WATER["x"], e, o_)]
    route(s, "NOx water pigtail", pts, od, w, mat="316L", r=12.0, at=turnp, explode=EW, duty="water")
    tube_nut(s, [radial_frame(x1, 490, a) * Location((0, 0, 0), (0, 0, 30)) for a in noz], od, thread=18.0, af=22.0, explode=EW)
    tube_nut(s, [radial_frame(WATER["x"], e, a + o_) for a in noz], od, explode=EW)


# ================================================================ the six service connections
@memo
def reducer(d1, w1, d2, w2, l):
    """Concentric reducer: large end at z = 0, small end at z = l."""
    a, b = 0.18 * l, 0.82 * l
    return rev([(0, d1 / 2 - w1), (0, d1 / 2), (a, d1 / 2), (b, d2 / 2), (l, d2 / 2), (l, d2 / 2 - w2), (b, d2 / 2 - w2), (a, d1 / 2 - w1)], axis="z")


def end_flange(s, tag, nps, cls, sch, mat, d2, w2, l, explode):
    """Our side of a service connection: weld neck flange, face exactly on the layout point, and a reducer. Returns the Y where the tube starts."""
    key = next(k for k in L.NOZZLE if k.startswith(tag))
    p, d, n_, c_ = L.NOZZLE[key]
    if (n_, c_) != (nps, cls):
        raise ValueError(f"{tag} is NPS {n_} Class {c_} in the layout")
    s.std(f"FLG-{nps}-{cls}-{sch}-{mat}", f"Weld neck flange NPS {nps} Class {cls}, ASME B16.5", lambda: flange(nps, cls, sch), frame(p, d, (1, 0, 0)), mat=mat, explode=explode, note=f"Connection {key}. Its gasket and studs come with the pipe on the other side.")
    y = p[1] + flange_len(nps, cls)
    od, wl = OD[nps], WALL[sch][nps]
    b1, b2 = od - 2 * wl, d2 - 2 * w2
    if l:
        s.std(f"RED-{nps}-{d2:g}", f"Reducer NPS {nps} to {d2:g} mm", lambda: reducer(od, wl, d2, w2, l), frame((p[0], y, p[2]), (0, 1, 0), (1, 0, 0)), mat="316L" if mat == "F316L" else "A106B", explode=explode)
    v = math.pi / 4 * b1**2 * flange_len(nps, cls) + math.pi / 12 * l * (b1**2 + b1 * b2 + b2**2)
    LINES.append(dict(name=f"{tag} flange and reducer", od=od, wall=wl, pts=[], r=0, length=flange_len(nps, cls) + l, bends=0, rmin=None, n=1, mat=mat, duty={"ENG-N1": "fuel", "ENG-N2": "water"}.get(tag, "other"), bore_l=v * 1e-6))
    return y + l


def rail_clamp(s, x, z, od, y=None):
    """Post on the service rail with a sliding block clamp on top."""
    yr = -RAIL["u"]
    y = yr if y is None else y
    zt, seat, w = RAIL["z"] + RAIL["a"] / 2, z - (od / 2 + 12), od / 2 + 30
    top = cut(box(x - w, x + w, min(yr - 25, y - 24), max(yr + 25, y + 24), seat - 10, seat), *[rod(9, 30).moved(Location((x + sg * (od / 2 + 13), y, seat - 20))) for sg in (1, -1)])
    s.add(f"Pipe post at X {x:.0f}", fuse(top, hss(30, 40, 4, seat - 9 - zt).moved(Location((x, yr, zt)))), mat="A500C", explode=(0, -900, 0), note="Welded to the service rail.")
    block_clamp(s, (x, y, z), (0, 1, 0), (0, 0, 1), od, 10.0, explode=(0, -900, 0))


def service(s):
    s.say("Running the gas, water, oil and starter pipes to the six flanges on the left side.")
    # ENG-N1 fuel gas
    y = end_flange(s, "ENG-N1", 3, 600, "40", "F316L", 60.3, 3.91, 88.9, EF)
    c, sn = math.cos(math.radians(FUEL["tee"])), math.sin(math.radians(FUEL["tee"]))
    xr, yr, zr = X0 + FUEL["x"], -FUEL["r"] * sn - 78.0, ZC + FUEL["r"] * c
    route(s, "Fuel gas feed pipe", [(4050, y, 1650), (4050, -700, 1650), (xr, -590, zr), (xr, yr, zr)], 60.3, 3.91, mat="316L", r=92.0, explode=EF, duty="fuel",
          note="Two inch Schedule 40. Kept short: gas left in it after a trip still burns, and would push the turbine speed up.")
    LINES.append(dict(name="Fuel gas ring branch", od=60.3, wall=3.91, pts=[], r=0, length=59.0, bends=0, rmin=None, n=1, mat="316L", duty="fuel", bore_l=59.0 * math.pi / 4 * 43.0**2 * 1e-6))
    rail_clamp(s, 4050.0, 1650.0, 60.3, y=-798.0)
    # ENG-N2 water
    y = end_flange(s, "ENG-N2", 1.5, 600, "40", "F316L", 25.4, 2.1, 60.0, EW)
    c, sn = math.cos(math.radians(WATER["tee"])), math.sin(math.radians(WATER["tee"]))
    xr, yr, zr = X0 + WATER["x"], -WATER["r"] * sn - 60.0, ZC + WATER["r"] * c
    route(s, "NOx water feed pipe", [(4250, y, 1450), (4250, -700, 1450), (xr, -600, zr), (xr, yr, zr)], 25.4, 2.1, mat="316L", r=60.0, explode=EW, duty="water")
    rail_clamp(s, 4250.0, 1450.0, 25.4)
    # ENG-N3 oil to the pump, through the sleeve in the left tower
    yp, zp = A.POS["P"]
    y = end_flange(s, "ENG-N3", 1.5, 150, "10S", "F316L", 38.1, 1.65, 40.0, EO)
    e = male(s, frame((3364.0, yp - 84, zp), (0, -1, 0), (1, 0, 0)), 38.1, explode=EO)[0]
    route(s, "Oil supply pipe to the pump", [(3300, y, 1250), (3300, -560, 1250), (3364, -470, zp), at_of(e)[0]], 38.1, 1.65, mat="316L", explode=EO, duty="oil suction",
          note="Falls all the way from the flange to the pump, so no air collects in it. Take the flange and one nut off and it draws out through the tower.")
    tube_nut(s, e, 38.1, explode=EO)
    s.add("Guide ring in the tower sleeve", cut(tube(91.6, 39.1, 20), box(-1, 1, 0, 60, -1, 21)).moved(frame((3300, -770, 1250), (0, 1, 0))), mat="RUBBER", kind="buy", explode=(0, -700, 0), note="Split rubber ring. Steadies the pipe and lets it creep.")
    # ENG-N4 used oil back to the tank
    y = end_flange(s, "ENG-N4", 2, 150, "10S", "F316L", 31.75, 1.65, 60.0, EO)
    e = male(s, frame((3470.0, yp - 84, zp), (0, -1, 0), (1, 0, 0)), 31.75, explode=EO)[0]
    route(s, "Scavenge oil pipe to the tank", [(3450, y, 1150), (3450, -560, 1150), (3470, -455, zp), at_of(e)[0]], 31.75, 1.65, mat="316L", explode=EO, duty="scavenge")
    tube_nut(s, e, 31.75, explode=EO)
    f = frame((3450.0, -N4_Y, 1150.0), (1, 0, 0), (0, 1, 0))                    # clamped straight to the end plate of the left tower
    s.std("BC-31.75", "Sliding block clamp half for 31.75 mm pipe", lambda: block_half(31.75, 36.0, 1.0), [f, f * Location((0, 0, 0), (180, 0, 0))], mat="6061", explode=(300, -700, 0), kind="buy", note="Lined with PTFE and 1 mm slack, so the pipe can creep as the engine warms up.")
    bolts(s, 8, [f * Location((0, sg * 28.875, 27.875)) for sg in (1, -1)], 55.75, L=80, nut=False, grade="8.8", explode=(300, -700, 0))
    # ENG-N5 and N6 hydraulic start
    ys, zs = A.POS["S"]
    face, eh = ys - 96.0, (0, -200, -300)
    for tag, x, z, nps, cls, dz, wall, l, nm, note in (("ENG-N5", 3600.0, 1250.0, 1, 600, 44.0, 5.08, 64.0, "Starter supply pipe", "Opens out to 1.5 inch straight after the 1 inch flange."), ("ENG-N6", 3700.0, 1150.0, 1.5, 150, -44.0, 3.68, 0.0, "Starter return pipe", "")):
        y = end_flange(s, tag, nps, cls, "40", "A105", 48.3, wall, l, eh)
        route(s, nm, [(x, y, z), (x, -330, z), (3653, -120, zs + dz), (3653, face - 27 + 13, zs + dz)], 48.3, wall, mat="A106B", r=76.0, explode=(120, -200, -300), duty="start", note=note)
        rail_clamp(s, x, z, 48.3)
    b = lambda: cut(box(-47, 47, -41, 41, 0, 27), rod(48.3, 16).moved(Location((0, 0, 14))), rod(38, 40).moved(Location((0, 0, -5))), *[rod(13.5, 40).moved(Location((sx * 34.95, sy * 17.85, -5))) for sx in (1, -1) for sy in (1, -1)])
    fl = [frame((3653.0, face, zs + dz), (0, -1, 0), (1, 0, 0)) for dz in (44.0, -44.0)]
    s.std("EE-SAE15", "Starter port flange, 1.5 inch SAE J518", b, fl, mat="A105", explode=(120, -160, -300), kind="buy", note="Four-bolt flange with an O-ring in the face. The pipe is welded into it.")
    bolts(s, 12, [q * Location((sx * 34.95, sy * 17.85, 27)) for q in fl for sx in (1, -1) for sy in (1, -1)], 27, L=45, nut=False, cap=True, washers=False, grade="10.9", explode=(120, -160, -300))


# ================================================================ oil on the engine
HD = dict(x=3400.0, z=1240.0, y=(-330.0, -62.0), od=38.1)


def oil(s):
    s.say("Running oil to the bearings front and back, and the used oil and air away again.")
    yp, zp = A.POS["P"]
    ex, h = EO, HD
    r = h["od"] / 2
    e = male(s, Location((3400.0, yp, zp + 78)), 25.4, explode=ex)[0]
    pe = at_of(e)[0]
    route(s, "Oil riser from the pump", [pe, (pe[0], pe[1], h["z"] - r + 3)], 25.4, 1.65, mat="316L", explode=ex, duty="oil supply")
    tube_nut(s, e, 25.4, explode=ex)
    l = h["y"][1] - h["y"][0]
    stubs = {"left": (-300.0, (-1, 0, 0)), "rear": (-200.0, (1, 0, 0)), "right": (-150.0, (-1, 0, 0)), "agb": (-90.0, (0, 0, -1))}
    hd = cut(rod(h["od"], l).moved(frame((h["x"], h["y"][0], h["z"]), (0, 1, 0))), rod(h["od"] - 4.0, l - 8).moved(frame((h["x"], h["y"][0] + 4, h["z"]), (0, 1, 0))), rod(25.4, 12).moved(Location((3400.0, yp, h["z"] - r - 6))),
             *[rod(9, 30).moved(frame((h["x"], y, h["z"]), d)) for y, d in stubs.values()])
    s.add("Oil supply header", hd, mat="316L", explode=ex, note="Shares the pump's oil between the front bearings, the rear bearings and the gearbox.")
    ends = {k: male(s, frame(plus((h["x"], y, h["z"]), d, r), d), 12.7, explode=ex)[0] for k, (y, d) in stubs.items()}
    for q in ends.values():
        tube_nut(s, q, 12.7, explode=ex)
    bk = fuse(box(3300, 3306, -118, -74, 1112, 1176), box(3305, 3403, -118, -110, 1140, 1176), box(3392, 3408, -118, -110, 1175, h["z"] - r + 0.2))
    bk = cut(bk, *[rod(9, 20).moved(frame((3295, *q), (1, 0, 0))) for q in A.TAPS], rod(h["od"], 60).moved(frame((h["x"], -140, h["z"]), (0, 1, 0))))
    s.add("Oil header bracket", bk, mat="321H", explode=ex)
    bolts(s, 8, [frame((3306, *q), (1, 0, 0)) for q in A.TAPS], 6, L=20, nut=False, grade="A2-70", explode=ex)
    # front bearings, left and right
    for k, sd, nm, note in (("left", -1, "Oil pipe to the front gears and bearings 2 and 3", ""), ("right", 1, "Oil pipe to No. 1 bearing", "Crosses behind the gearbox neck to the other side.")):
        th = 120.0 if sd < 0 else 240.0
        tip = pt(700, 591, th)
        via = [(3215, -300, h["z"])] if sd < 0 else [(3290, -150, h["z"]), (3290, 95, h["z"]), (3215, 190, h["z"])]
        pts = [at_of(ends[k])[0], *via, (3215, sd * 440, h["z"]), (3215, sd * 566, 1420), (3150, sd * (abs(tip[1]) + 0.866 * 62), tip[2] - 0.5 * 62), tip]
        route(s, nm, pts, 12.7, 1.24, r=25.0, explode=ex, duty="oil supply", note=note)
        tube_nut(s, frame(tip, out(th)), 12.7, thread=20.0, af=27.0, explode=ex)
        a, b = pts[-3], pts[-2]
        p = plus(a, np.subtract(b, a), 0.4)
        hang(s, p, unit(a, b), (p[0], sd * (web_u(p[2], "inner") - 1.6), p[2]), 12.7, explode=(0, sd * 300, 0))
    # gearbox spray bar
    e = male(s, frame((3312.0, *A.JET), (1, 0, 0)), 12.7, body=7.0, explode=ex)[0]
    route(s, "Oil pipe to the gearbox spray bar", [at_of(ends["agb"])[0], (3400, -90, A.JET[1] + 50), (3400, -44, A.JET[1]), (3400, 0, A.JET[1]), at_of(e)[0]], 12.7, 1.24, r=20.0, explode=ex, duty="oil supply")
    tube_nut(s, e, 12.7, explode=ex)
    # rear bearings
    tip = pt(2269.5, 660, 150)
    pts = [at_of(ends["rear"])[0], plus(at_of(ends["rear"])[0], (1, 0, 0), 45), (3800, -262, 1290), (4660, -360, 1326.4), (4719.5, -360, 1326.4), tip]
    route(s, "Oil pipe to the rear bearings", pts, 12.7, 1.24, r=25.0, explode=ex, duty="oil supply", note="Ends on the 150 degree fitting of the turbine rear frame.")
    tube_nut(s, frame(tip, out(150)), 12.7, explode=ex)
    for b_ in ("front", "mid", "aft"):
        clip(s, b_, *along_tube(pts, X0 + XB_[b_]), 12.7, explode=ex)
    # rear sump scavenge
    e = male(s, frame((3520.0, yp, zp - 24), (1, 0, 0)), 19.05, explode=ex)[0]
    tip = pt(2269.5, 660, 180)
    pts = [tip, (4719.5, 0, 1222), (4020, -62, 1200), (3820, yp, zp - 24), at_of(e)[0]]
    route(s, "Scavenge pipe from the rear sump", pts, 19.05, 1.24, r=38.0, explode=ex, duty="scavenge", note="Oil and air, about one to two. It falls all the way to the pump.")
    tube_nut(s, [frame(tip, out(180)), e], 19.05, explode=ex)
    for b_ in ("mid", "aft"):
        clip(s, b_, *along_tube(pts, X0 + XB_[b_]), 19.05, explode=ex)
    # gearbox scavenge
    sx, sy = A.SUMP["scav"]
    e1 = male(s, Location((sx, sy, A.SUMP["z"]), (180, 0, 0)), 19.05, explode=ex)[0]
    e2 = male(s, Location((3438.0, yp, zp - 78), (180, 0, 0)), 19.05, explode=ex)[0]
    p1, p2 = at_of(e1)[0], at_of(e2)[0]
    route(s, "Scavenge pipe from the gearbox sump", [p1, (p1[0], p1[1], 836), (p2[0], p2[1], 836), p2], 19.05, 1.24, r=38.0, explode=(0, -120, -620), duty="scavenge", note="Empties the bottom of the gearbox, where the front bearing oil ends up too.")
    tube_nut(s, [e1, e2], 19.05, explode=(0, -120, -620))


# ================================================================ balance piston air
@memo
def globe_part(which, od, wall, half, fl):
    """Parts of a globe control valve. Flow along local Z, stem along local Y."""
    b = od - 2 * wall
    y = lambda d, a, c: rod(d, c - a).moved(Location((0, a, 0), (-90, 0, 0)))
    if which == "body":
        q = fuse(rod(fl, 20).moved(Location((0, 0, -half))), rod(fl, 20).moved(Location((0, 0, half - 20))), rod(od + 26, 2 * half - 20).moved(Location((0, 0, -half + 10))), Solid.make_sphere(od * 0.92, angle1=-90, angle2=90, angle3=360), y(110, 20, 84), y(150, 78, 96))
        holes_ = [rod(18, 26).moved(Location(((fl / 2 - 19) * math.cos(a), (fl / 2 - 19) * math.sin(a), z0))) for a in np.radians(np.arange(22.5, 360, 45)) for z0 in (-half - 3, half - 23)]
        return cut(q, rod(b, half - 26).moved(Location((0, 0, -half - 1))), rod(b, half - 26).moved(Location((0, 0, 27))), Solid.make_sphere(od * 0.70, angle1=-90, angle2=90, angle3=360), y(70, 0, 100), *holes_)
    if which == "stem":
        return fuse(y(38, -8, 40), y(14, 39, 262))
    if which == "yoke":
        return cut(fuse(y(150, 96, 114), y(60, 112, 150), *[box(sx * 30 - 7, sx * 30 + 7, 148, 236, -14, 14) for sx in (1, -1)], y(92, 234, 246)), y(14, 90, 260))
    if which == "actuator":
        return cut(fuse(y(120, 246, 262), y(212, 261, 292), y(226, 291, 304), y(212, 303, 334), y(70, 333, 366)), y(14, 240, 263))
    return box(-52, 52, 160, 224, 38, 90)


def air(s):
    s.say("Piping compressor air to the balance piston, with a valve that lets the controls trim its push.")
    ex, od, w = EA_, OD[2], WALL["10S"][2]
    face = radial_frame(1322, 396, 245)
    s.std("EE-PF-60", "Port flange 110 mm, 60 mm pipe", lambda: round_flange(110.0, od - 2 * w, 10.0, 90.0, 6, 9.0, 30.0, od + 5, 12.0), face, mat="321H", explode=ex, note="Bolted to the fifth stage bleed port at the lower right of the core compressor.")
    bolts(s, 8, [face * q for q in circle(6, 45.0, (0, 0, 10.0), (0, 0, 1), (1, 0, 0), 30.0)], 20.0, grade="A2-70", explode=ex)
    r1, half, xv, fl = 720.0, 118.0, 1600.0, 165.0
    fx = half + 2 + 34.0                                                     # valve middle to the pipe end in the flange hub
    route(s, "Balance piston air pipe, compressor to valve", [at_of(face * Location((0, 0, 22)))[0], pt(1322, r1, 245), pt(xv - fx, r1, 245)], od, w, r=92.0, explode=ex, duty="piston")
    vl = frame(pt(xv, r1, 245), (1, 0, 0), (0, 0, 1))                        # flow aft, stem straight out to the right
    if (vl * Location((0, 1, 0))).position.Y < vl.position.Y:
        vl = vl * Location((0, 0, 0), (0, 0, 180))
    for key, nm, mat in (("body", "body", "WCB"), ("stem", "plug and stem", "17-4PH"), ("yoke", "bonnet and yoke", "GJS-400"), ("actuator", "air actuator", "A36"), ("positioner", "positioner", "A356")):
        s.add(f"Balance piston control valve: {nm}", globe_part(key, round(od, 2), w, half, fl), vl, mat=mat, kind="buy", explode=ex, pn=f"EE-PCV-{key}", finish="blue" if key == "actuator" else None,
              note="The controls trim the piston's push from the thrust measured at the No. 1 bearing. It opens if it loses its signal, so the bearing always keeps the piston's help." if key == "body" else "")
    s.std("EE-FL50", "Flange 165 mm, 60 mm pipe", lambda: round_flange(fl, od - 2 * w, 20.0, fl - 38.0, 8, 18.0, 22.5, od + 6, 14.0), [vl * Location((0, 0, half + 2)), vl * Location((0, 0, -half - 2), (180, 0, 0))], mat="321H", explode=ex)
    s.std("EE-GK50", "Gasket, control valve", lambda: tube(106, od + 2, 2.0), [vl * Location((0, 0, half)), vl * Location((0, 0, -half - 2))], mat="SPIRAL", explode=ex)
    bolts(s, 16, [vl * g * q for g in (Location((0, 0, half + 22)), Location((0, 0, -half - 22), (180, 0, 0))) for q in circle(8, fl / 2 - 19, (0, 0, 0), (0, 0, 1), (1, 0, 0), 22.5)], 42.0, grade="8.8", explode=ex)
    xh, rh, fa = 2185.0, 790.0, 250.0
    route(s, "Balance piston air pipe, valve to ring", [pt(xv + fx, r1, 245), pt(1960, r1, 245), pt(2085, rh, fa), pt(xh - 31.5, rh, fa)], od, w, r=110.0, explode=ex, duty="piston")
    hoop = lambda d, a: Solid.revolve(Face(Wire.make_circle(d / 2, Plane((xh, 0, rh), x_dir=(1, 0, 0), z_dir=(0, -1, 0)))), 2 * a, Axis.X).moved(Location((0, 0, 0), (-a, 0, 0)))
    ts = (60.0, 120.0, 240.0, 300.0)
    ax = lambda d, x0, x1, th: rod(d, x1 - x0).moved(Location((0, 0, 0), (th, 0, 0)) * frame((x0, 0, rh), (1, 0, 0)))
    here = Location((X0, 0, ZC))
    s.add("Balance piston air ring", ring_half(xh, rh, od, w, -123.0, 123.0), here, mat="321H", explode=(620, 0, 0), tol=0.8, note="Feeds four pipes, so the air reaches the piston evenly from all sides. Open at the bottom, clear of the oil pipes.")
    seg = lambda th: hoop(od + 0.1, 6.0).moved(Location((0, 0, 0), (th, 0, 0)))
    st = cut(ax(48, xh + 8, xh + 34.5, 0), seg(0), ax(36.6, xh, xh + 44, 0), ax(42.16, xh + 31.5, xh + 44, 0))
    s.add("Balance piston ring outlet socket", st, [here * Location((0, 0, 0), (th, 0, 0)) for th in ts], mat="321H", explode=(620, 0, 0))
    st = cut(ax(od + 6, xh - 44, xh - 4, fa), seg(fa), ax(od - 2 * w, xh - 46, xh, fa), ax(od, xh - 46, xh - 31.5, fa))
    s.add("Balance piston ring inlet socket", st, here, mat="321H", explode=(620, 0, 0))
    s.add("Balance piston ring end cap", tube(od, 0, 4), [frame(pt(xh, rh, a), tuple(sg * v for v in tangent(a)), (1, 0, 0)) for a, sg in ((123.0, 1), (-123.0, -1))], mat="321H", explode=(620, 0, 0))
    LINES.append(dict(name="Balance piston air ring", od=od, wall=w, pts=[], r=rh, length=math.radians(246) * rh, bends=0, rmin=None, bore_l=0, n=1, mat="321H", duty="piston"))
    turn_ = lambda a: Location((0, 0, ZC)) * Location((0, 0, 0), (a, 0, 0)) * Location((0, 0, -ZC))
    route(s, "Balance piston air branch", [pt(xh + 31.5, rh, 0), pt(2269.5, rh, 0), pt(2269.5, 630 + 14, 0)], 42.16, 2.77, r=51.0, at=[turn_(a) for a in ts], explode=(620, 0, 0), duty="piston", least=1.2)
    f4 = [radial_frame(2269.5, 630, a) for a in ts]
    scr = [(32 * math.cos(t), 32 * math.sin(t)) for t in np.radians((45, 135, 225, 315))]
    s.std("EE-PF-42", "Port flange 86 mm, 42 mm pipe", lambda: cut(fuse(rod(86, 12), rod(46.5, 24)), rod(36.6, 40).moved(Location((0, 0, -5))), rod(42.16, 30).moved(Location((0, 0, 14))), *[rod(11, 14).moved(Location((*q, -1))) for q in scr]), f4, mat="321H", explode=(700, 0, 0))
    bolts(s, 10, [f * Location((*q, 12)) for f in f4 for q in scr], 12, L=25, nut=False, cap=True, washers=False, grade="12.9", explode=(760, 0, 0))
    clip(s, "mid", pt(XB_["mid"], r1, 245), (1, 0, 0), od, explode=ex, w=30.0, th=8.0)


# ================================================================ ignition
LEAD = 14.0


def ignition(s):
    s.say("Wiring the two igniters to their spark boxes on the right front tower.")
    xt, yb, ei = 3210.0 + FT["base"][0], 812.0, (260, 300, 0)
    exc = {"upper": 1500.0, "lower": 1290.0}
    bx = lambda: cut(fuse(box(0, 104, -62, 62, -88, 88), box(0, 8, -80, 80, -70, 70), rod(26, 26).moved(frame((103, 30, 40), (1, 0, 0)))), *[rod(9, 20).moved(frame((-5, sy * 71, sz * 55), (1, 0, 0))) for sy in (1, -1) for sz in (1, -1)])
    s.std("EE-EXC", "Ignition exciter", bx, [Location((xt, yb, z)) for z in exc.values()], mat="A356", kind="buy", explode=ei, note="Sends a high energy spark to its plug about twice a second while the engine starts. There are two, so one can fail.")
    s.std("EE-WS8", "Weld stud M8 with nut", lambda: fuse(rod(8, 18).moved(Location((0, 0, -8))), hexagon(13, 6.8)), [frame((xt + 8, yb + sy * 71, z + sz * 55), (1, 0, 0)) for z in exc.values() for sy in (1, -1) for sz in (1, -1)], mat="A2-70", explode=ei)
    leads = {"upper": (243, [(xt + 129, yb + 30, 1540), (xt + 185, yb + 30, 1540), (3700, 745, 1530), (3790, 585, 1545), (3930, 520, 1640), pt(1568, 580, 243), pt(1568, 490, 243)]),
             "lower": (135, [(xt + 129, yb + 30, 1330), (3660, yb + 30, 1330), (3745, 300, 1335), (3905, -160, 1335), (3985, -430, 1455), pt(1568, 580, 135), pt(1568, 490, 135)])}
    for k, (a, p) in leads.items():
        route(s, f"Ignition lead, {k} exciter", p, LEAD, 3.0, mat="HOSE", r=42.0, explode=ei, kind="buy", duty="lead", tol=0.6, note="Screened lead with a steel braid outside.")
    s.std("EE-IGN", "Igniter lead nut", lambda: nut_shape(20.0, LEAD, 25.0, 11.4, 10.4), [frame(pt(1568, 490, a), out(a)) for a, _ in leads.values()], mat="316L", kind="buy", explode=ei)
    clip(s, "front", *along_tube(leads["lower"][1], X0 + XB_["front"]), LEAD, explode=ei)


PARTS = dict(rings=manifolds, service=service, oil=oil, air=air, ignition=ignition)
