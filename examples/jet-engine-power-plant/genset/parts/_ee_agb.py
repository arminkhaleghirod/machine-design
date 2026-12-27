"""Accessory gearbox under the front frame, with everything it drives.

The radial shaft comes straight down from the engine and drops into a spiral bevel pinion. The bevel gear sits on a shaft that lies along
the engine; from there a train of spur gears drives the pumps, the air-oil separator and the alternator. The starter drives the train
backwards. Shaft positions are (Y, Z) in mm; angles in the gear plane run from +Y toward +Z.
"""
from ._ee_lib import *
from ._ee_mounts import EAR_U, EAR_X, EAR_Z, XF

XA, ZA = X0 + L.ENGINE["igb"], 1100.0                    # bevel apex: 3205, on the axis of shaft A
N_HP = BASIS["speeds"]["hp"]
N_RDS = N_HP * 53 / 28

BV = dict(z_gear=50, z_pin=27, m=2.75, b=20.0, beta=35.0, alpha=23.96, ha=(1.57, 3.10), hf=(3.62, 2.09), shift=0.279, backlash=0.12)
#  gear: teeth, module, middle of the face (global X), face width
G_ = dict(A=(37, 3.0, 3273.0, 22.0), S=(61, 3.0, 3273.0, 20.0), I=(61, 3.0, 3273.0, 20.0), D=(31, 3.0, 3273.0, 18.0), G=(29, 3.0, 3273.0, 18.0), I2=(34, 2.5, 3243.0, 15.0), P=(55, 2.5, 3243.0, 13.0))


def step(c, a, b, deg):
    """Centre of gear b that meshes with gear a at centre c, in direction deg."""
    d = G_[a][1] * (G_[a][0] + G_[b][0]) / 2
    return (c[0] + d * math.cos(math.radians(deg)), c[1] + d * math.sin(math.radians(deg)))


POS = {"A": (0.0, ZA)}
ANG = dict(S=-15.0, I=195.0, D=20.0, G=150.0, P=200.0)
POS["S"], POS["I"] = step(POS["A"], "A", "S", ANG["S"]), step(POS["A"], "A", "I", ANG["I"])
POS["D"], POS["G"] = step(POS["S"], "S", "D", ANG["D"]), step(POS["I"], "I", "G", ANG["G"])
POS["P"] = step(POS["I"], "I2", "P", ANG["P"])

RPM = {"RDS": N_RDS, "A": N_RDS * BV["z_pin"] / BV["z_gear"]}
RPM["S"] = RPM["I"] = RPM["A"] * 37 / 61
RPM["D"], RPM["G"], RPM["P"] = RPM["S"] * 61 / 31, RPM["I"] * 61 / 29, RPM["I"] * 34 / 55

BR = dict(A="6207", S="6208", I="6206", P="6205", D="6205", G="6204")
CLEAR = 7.0
CIRC = tuple((round(POS[k][0], 3), round(POS[k][1], 3), r + CLEAR) for k, r in (("S", 94.5), ("I", 94.5), ("P", 71.25), ("D", 49.5), ("G", 46.5), ("A", 69.5)))
XC = dict(front=3128.0, fin=3138.0, split=3256.0, rin=3290.0, rear=3300.0, pad=3316.0, fpad=3118.0, seat_f=3134.5, seat_r=3288.0)
WALL_, FL_W, FL_T = 8.0, 26.0, 13.0
LUG_Y, LUG_Z, LUG_XF, LUG_XR = 385.0, 1205.0, 3152.0, 3280.0
PAD = dict(S=172.0, P=160.0, D=112.0, G=104.0)
SUMP = dict(scav=(3278.0, -64.0), drain=(3278.0, 64.0), z=926.0)
JET = (0.0, 1010.0)
TAPS = ((-96.0, 1128.0), (-96.0, 1160.0))                  # M8 for the oil header bracket, in the rear wall


def face_x(circles, grow, x):
    """The casing outline as a face square to the engine axis at x."""
    return hull(circles, grow).moved(Location(Plane(origin=(x, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0))))


def slab_x(circles, grow, x0, x1):
    return Solid.extrude(face_x(circles, grow, x0), Vector(x1 - x0, 0, 0))


def cyl_x(d, x0, x1, y, z):
    return rod(d, x1 - x0).moved(frame((x0, y, z), (1, 0, 0), (0, 1, 0)))


def flange_bolts():
    """Points on the split flange, spaced along the outline, clear of the neck and of the mounting lugs."""
    pts = []
    c = np.array(CIRC)
    grow = 17.5
    dense = []
    for a in np.arange(0, 360, 0.25):
        p, _ = hull_at(CIRC, grow, a)
        dense.append(p)
    dense = np.array(dense)
    # straight runs have no points of their own: fill them in
    full = [dense[0]]
    for q in list(dense[1:]) + [dense[0]]:
        n = max(1, int(np.linalg.norm(q - full[-1]) // 1.0))
        full += [full[-1] + (q - full[-1]) * i / n for i in range(1, n + 1)]
    full = np.array(full)
    s = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(full, axis=0), axis=1))])
    want = [np.interp(v, s, full[:, 0]) for v in np.arange(0, s[-1], 62.0)], [np.interp(v, s, full[:, 1]) for v in np.arange(0, s[-1], 62.0)]
    for y, z in zip(*want):
        if abs(y) < 76 and z > 1120:                          # behind the neck
            continue
        if abs(y) > 300 and 1118 < z < 1200:                  # under a lug
            continue
        if z < 1000 and 32 < abs(y) < 98:                     # beside the sump bosses
            continue
        if z > 1120 and 116 < abs(y) < 168:                   # beside the speed pickups
            continue
        pts.append((round(float(y), 2), round(float(z), 2)))
    pts += [(-78.0, None), (78.0, None)]
    out_ = []
    for y, z in pts:
        if z is None:
            k = np.argmin(np.abs(full[:, 0] - y) - (full[:, 1] > 1120) * 1e3)
            z = float(full[k, 1])
        if all(math.hypot(y - a, z - b) > 24 for a, b in out_):
            out_.append((y, round(z, 2)))
    return tuple(out_)


@memo
def housing(circ, xc, wall, fl_w, fl_t, bosses, pads, lug, bolts_, xa):
    """Front half: deep box with blind bearing seats in its front wall and the neck for the bevel pinion on top."""
    front, fin, split, seat_f, fpad = xc
    o = fuse(slab_x(circ, wall, front, split), slab_x(circ, fl_w, split - fl_t, split), rod(100, 88).moved(Location((xa, 0, 1172))), rod(122, 13).moved(Location((xa, 0, 1249))),
             *[cyl_x(d, fpad, front + 1, y, z) for y, z, d in pads])
    ly, lz, lx = lug
    pl = lambda s: [(s * 262, 1120), (s * 262, 1196), (s * 330, 1214), (s * 372, 1229), (s * 398, 1222), (s * 408, 1204), (s * 398, 1184), (s * 345, 1128)]
    o = fuse(o, *[prism_yz(pl(s), lx + q, lx + q + 10) for s in (1, -1) for q in (-23.5, 13.5)])
    o = cut(o, slab_x(circ, 0.0, fin, split + 1))
    o = fuse(o, *[cyl_x(D + 16, front + 2, seat_f + B + 1, y, z) for y, z, D, B, thru in bosses])
    o = fuse(o, rod(100, 14).moved(Location((xa, 0, 1172))))                       # the neck again where the cavity cut it
    c = [rod(80, 120).moved(Location((xa, 0, 1160)))]
    c += [cyl_x(D, seat_f, seat_f + 60, y, z) for y, z, D, B, thru in bosses]
    c += [cyl_x(thru, fpad - 1, seat_f + 1, y, z) for y, z, D, B, thru in bosses if thru]
    c += [cyl_x(9, split - fl_t - 1, split + 1, y, z) for y, z in bolts_]
    c += [cyl_x(20, lx - 40, lx + 40, s * ly, lz) for s in (1, -1)]
    c += [rod(6, 18).moved(Location((xa + 52 * math.cos(a), 52 * math.sin(a), 1245))) for a in np.radians(np.arange(30, 390, 60))]
    c += [cyl_x(6, fpad - 1, fpad + 13, y + (d / 2 - 9) * math.cos(a), z + (d / 2 - 9) * math.sin(a)) for y, z, d in pads for a in np.radians(np.arange(30, 390, 60))]
    return cut(o, *c)


@memo
def rear_cover(circ, xc, wall, fl_w, fl_t, bosses, pads, lug, bolts_, sump, picks, jet, taps):
    """Rear half: shallow cover with the other bearing seats, the starter and pump pads, the sump bosses and the speed pickup bosses."""
    split, rin, rear, pad, seat_r = xc
    ly, lz, lx = lug
    pl = lambda s: [(s * 262, 1120), (s * 262, 1196), (s * 330, 1214), (s * 372, 1229), (s * 398, 1222), (s * 408, 1204), (s * 398, 1184), (s * 345, 1128)]
    sx, sy, dy, sz = sump
    o = fuse(slab_x(circ, wall, split, rear), slab_x(circ, fl_w, split, split + fl_t), *[cyl_x(d, rear - 1, pad, y, z) for y, z, d in pads], *[prism_yz(pl(s), lx + q, lx + q + 10) for s in (1, -1) for q in (-23.5, 13.5)],
             *[rod(44, 44).moved(Location((sx, y, sz))) for y in (sy, dy)], *[rod(34, 1216 - 1160).moved(Location((3273.0, y, 1160))) for y in picks])
    o = cut(o, slab_x(circ, 0.0, split - 1, rin))
    o = fuse(o, *[cyl_x(D + 16, seat_r - 1.5, pad - 4 if not thru else pad, y, z) for y, z, D, B, thru in bosses], cyl_x(30, rin - 6, rear + 12, *jet), *[cyl_x(22, rin - 6, rear, *q) for q in taps])
    c = [cyl_x(D, seat_r - 40, seat_r + B + 0.5, y, z) for y, z, D, B, thru in bosses]
    c += [cyl_x(thru, seat_r, pad + 1, y, z) for y, z, D, B, thru in bosses if thru]
    c += [cyl_x(9, split - 1, split + fl_t + 1, y, z) for y, z in bolts_]
    c += [cyl_x(20, lx - 40, lx + 40, s * ly, lz) for s in (1, -1)]
    c += [cyl_x(10 if d > 150 else 8, pad - 22, pad + 1, y + (d / 2 - 11) * math.cos(a), z + (d / 2 - 11) * math.sin(a)) for y, z, d in pads for a in np.radians(np.arange(30, 390, 60))]
    c += [rod(27, 60).moved(Location((sx, sy, sz - 1))), rod(27, 60).moved(Location((sx, dy, sz - 1)))]
    c += [rod(18, 80).moved(Location((3273.0, y, 1150))) for y in picks]
    c += [cyl_x(12, rin - 8, rear + 13, *jet)] + [cyl_x(8, rin - 8, rear + 1, *q) for q in taps]
    return cut(o, *c)


@memo
def gearshaft(outline, gears, bore_, bore_from, bore_to):
    """Shaft turned from (X - 3205, radius) corner points with its gears cut on it. gears: (teeth, module, X middle, face, web, hub, phase)."""
    b = rev(list(outline), axis="z")
    for z, m, xm, face, web, hub, phase in gears:
        g = spur(z, m, face, hub - 6.0, web, hub).moved(Location((0, 0, xm - 3205.0), (0, 0, math.degrees(phase))))
        b = fuse(b, g)
    return cut(b, rod(bore_, bore_to - bore_from).moved(Location((0, 0, bore_from)))) if bore_ else b


@memo
def pinion_shaft(outline, bv):
    return fuse(rev(list(outline)), *bevel_teeth(1, *bv).solids())


@memo
def bevel_wheel(outline, bv):
    b = fuse(rev(list(outline)), *bevel_teeth(0, *bv).solids())
    return cut(b, *[rod(11, 60).moved(Location((0, 0, 0), (0, 90, 0)) * Location((41 * math.cos(a), 41 * math.sin(a), 0))) for a in np.radians(np.arange(0, 360, 45))])


@memo
def separator_rotor():
    """Bladed drum about local Z (the shaft runs along Z): oil is thrown out through the slots, clean air leaves by the hollow centre."""
    b = rev([(0, 10), (0, 17), (6, 17), (6, 52), (10, 55), (58, 55), (58, 50), (12, 48), (12, 22), (62, 20), (62, 10)], axis="z")
    vanes = [box(20, 50, -1.5, 1.5, 11, 56).moved(Location((0, 0, 0), (0, 0, a))) for a in range(0, 360, 30)]
    slots = [box(44, 60, -2.5, 2.5, 18, 48).moved(Location((0, 0, 0), (0, 0, a + 15))) for a in range(0, 360, 30)]
    return cut(fuse(b, *vanes), *slots, rod(20, 80).moved(Location((0, 0, -5))))


def link_parts(s, a, b, ex, key):
    """Adjustable link between two pins that both run along X."""
    n = math.dist(a, b)
    z = unit(a, b)
    f, g = frame(a, z, (1, 0, 0)), frame(b, tuple(-q for q in z), (1, 0, 0))
    from ._ee_mounts import rear_eye
    s.std("EE-RE20", "Gearbox link, rod end", lambda: rear_eye(35.0, 16.0, 54.0, 15.0, 24.0, 79.0, 32.0), [f, g], mat="42CrMo4", explode=ex)
    spherical(s, "EE-GE20", (20.0, 35.0, 16.0, 12.0), [frame(p, (1, 0, 0)) for p in (a, b)], [q * Location((0, 0, 0), (0, 90, 0)) for q in (f, g)], explode=ex)
    l = round(n - 2 * 58.0, 1)
    s.std(f"EE-ROD-{l:g}", "Gearbox link, rod", lambda: cut(fuse(rod(32, l), hexagon(32, 26).moved(Location((0, 0, l / 2 - 13)))), *[rod(24, 42).moved(Location((0, 0, q))) for q in (-1, l - 41)]), f * Location((0, 0, 58.0)), mat="42CrMo4", explode=ex,
          note="Right and left hand threads: turning the rod sets the height of the gearbox under the radial shaft.")
    s.std("EE-LN24", "Lock nut M24", lambda: cut(hexagon(36, 12), rod(24, 14).moved(Location((0, 0, -1)))), [f * Location((0, 0, 45.9)), g * Location((0, 0, 45.9))], mat="8.8", explode=ex)
    s.std("EE-SP20", "Spacer, link bearing", lambda: tube(30, 20, 5.3), [frame(p, (q, 0, 0)) * Location((0, 0, 8.1)) for p in (a, b) for q in (1, -1)], mat="42CrMo4", explode=ex)


# ================================================================ build
def agb(s: Sub):
    s.say("Building the accessory gearbox: it takes a drive off the core shaft at 26,900 rpm and slows it for the pumps.")
    DN = lambda x=0.0, z=-520.0, y=0.0: (x, y, z)
    bv = tuple(BV[k] for k in ("z_gear", "z_pin", "m", "b", "beta", "alpha", "ha", "hf", "shift", "backlash"))
    at = lambda k, x=XA: frame((x, *POS[k]), (1, 0, 0), (0, 1, 0))
    # ---------------------------------------------------------------- phases, so every tooth meets a gap
    ph = {"A": 0.0}
    z = lambda k: G_[k][0]
    rad = math.radians
    ph["S"] = mesh_phase(ph["A"], z("A"), z("S"), rad(ANG["S"]))
    ph["I"] = mesh_phase(ph["A"], z("A"), z("I"), rad(ANG["I"]))
    ph["D"] = mesh_phase(ph["S"], z("S"), z("D"), rad(ANG["D"]))
    ph["G"] = mesh_phase(ph["I"], z("I"), z("G"), rad(ANG["G"]))
    ph["I2"] = 0.0
    ph["P"] = mesh_phase(ph["I2"], z("I2"), z("P"), rad(ANG["P"]))
    g = lambda k, web, hub: (*G_[k], web, hub, round(ph[k] % (2 * math.pi / z(k)), 9))
    # ---------------------------------------------------------------- casing
    bb = flange_bolts()
    brg = lambda k: BRG[BR[k]]
    bos = lambda thru: tuple((round(POS[k][0], 3), round(POS[k][1], 3), brg(k)[1], brg(k)[2], thru.get(k, 0.0)) for k in ("A", "S", "I", "P", "D", "G"))
    pads = lambda ks: tuple((round(POS[k][0], 3), round(POS[k][1], 3), PAD[k]) for k in ks)
    lug = (LUG_Y, LUG_Z)
    h = housing(CIRC, tuple(XC[k] for k in ("front", "fin", "split", "seat_f", "fpad")), WALL_, FL_W, FL_T, bos(dict(D=34.0, G=30.0)), pads("DG"), (*lug, LUG_XF), bb, XA)
    s.add("Accessory gearbox housing, front half", h, mat="A356", pn="EE-AGB-1", explode=DN(-260), cover=True, note="Cast aluminium, 8 mm walls. The bearing seats of both halves are bored together. Oil from the engine's front bearing chamber drains in from above and collects at the bottom.")
    r = rear_cover(CIRC, tuple(XC[k] for k in ("split", "rin", "rear", "pad", "seat_r")), WALL_, FL_W, FL_T, bos(dict(S=54.0, P=36.0)), pads("SP"), (*lug, LUG_XR), bb, (SUMP["scav"][0], SUMP["scav"][1], SUMP["drain"][1], SUMP["z"]), (round(POS["I"][0], 3), round(POS["S"][0], 3)), JET, TAPS)
    s.add("Accessory gearbox housing, rear half", r, mat="A356", pn="EE-AGB-2", explode=DN(260), cover=True, note="Carries the starter and the oil pump on its two machined pads.")
    bolts(s, 8, [frame((XC["split"] - FL_T, y, q), (-1, 0, 0)) for y, q in bb], 2 * FL_T, grade="A2-70", explode=DN(-330))
    # ---------------------------------------------------------------- bevel pinion in its cartridge
    ax = Location(Plane(origin=(XA, 0, ZA), x_dir=(0, 0, 1), z_dir=(1, 0, 0)))                 # local X runs up from the apex, local Z toward the gear
    up = Location((XA, 0, 0))
    ce = DN(0, 60)
    cart = rev([(1176, 34), (1176, 40), (1262, 40), (1262, 60), (1271, 60), (1271, 42), (1288, 42), (1288, 32), (1256, 32), (1256, 30), (1249.2, 30), (1249.2, 34)], axis="z")
    cart = cut(cart, *[rod(6.6, 20).moved(Location((52 * math.cos(a), 52 * math.sin(a), 1258))) for a in np.radians(np.arange(30, 390, 60))])
    s.add("Bevel pinion cartridge", cart, up, mat="42CrMo4", explode=ce, note="The pinion and its bearings go in as a unit from above. Shims under the flange set the tooth contact. The engine's drive shaft housing plugs into the top.")
    bolts(s, 6, [up * Location((52 * math.cos(a), 52 * math.sin(a), 1271)) for a in np.radians(np.arange(30, 390, 60))], 9, L=20, nut=False, cap=True, washers=False, grade="A2-70", explode=(0, 0, 110))
    w = lambda q: q - ZA
    ps = [(50.4, 9), (50.4, 25.7), (69.7, 35.2), (74.0, 33.5), (76.5, 25.5), (w(1179), 25.5), (w(1179), 20), (w(1248.6), 20), (w(1248.6), 19), (w(1256), 19), (w(1256), 15), (w(1228), 15), (w(1228), 9)]
    s.add("Bevel pinion, 27 teeth", pinion_shaft(tuple(ps), bv), ax, mat="18CrNiMo7-6", explode=ce, note=f"Turns at {N_RDS:,.0f} rpm. Splined inside: the engine's radial drive shaft drops into it and is free to slide as things grow.")
    ball_bearing(s, "6008", [up * Location((0, 0, q)) for q in (1186.5, 1241.1)], explode=ce)
    s.add("Pinion bearing spacers", [tube(50, 40, 39.6).moved(Location((0, 0, 1194))), tube(68, 59.5, 39.6).moved(Location((0, 0, 1194)))], up, mat="42CrMo4", explode=ce)
    s.add("Pinion bearing retaining ring", tube(68, 59.5, 2.9).moved(Location((0, 0, 1176.1))), up, mat="A286", explode=ce)
    s.add("Pinion nut", cut(tube(52, 38, 6), *[box(23.5, 30, -2.5, 2.5, -1, 8).moved(Location((0, 0, 0), (0, 0, a))) for a in range(0, 360, 60)]), up * Location((0, 0, 1248.7)), mat="42CrMo4", explode=ce)
    # ---------------------------------------------------------------- shafts
    q = lambda x: x - XA
    sf = XC["seat_f"]
    sr = XC["seat_r"]
    def shaft(k, name, gears, body, drive=None, note="", bore_=0, b0=0, b1=0, extra=None):
        d, D, B, *_ = brg(k)
        x0, x1 = sf + 0.5, sr + B - 0.5
        o = [(q(x0), 0), (q(x0), d / 2), (q(sf + B + 0.2), d / 2), (q(sf + B + 0.2), body / 2), (q(sr - 0.2), body / 2), (q(sr - 0.2), d / 2), (q(x1), d / 2), (q(x1), 0)]
        if drive:                                                                      # runs on through the front wall
            dd, xe = drive
            o = [(q(xe), 0), (q(xe), dd / 2), (q(x0), dd / 2)] + o[1:]
        if extra:
            o = extra
        it = s.add(name, gearshaft(tuple(o), tuple(gears), bore_, b0, b1), at(k), mat="18CrNiMo7-6", explode=DN(), note=note)
        ball_bearing(s, BR[k], [at(k, sf + B / 2 + 0.0), at(k, sr + B / 2 + 0.0)], explode=DN())
        return it
    a_out = [(q(sf + 0.5), 0), (q(sf + 0.5), 17.5), (-53.3, 17.5), (-53.3, 22), (-46, 22), (-46, 18), (24, 18), (24, 20), (50, 20), (50, 29), (55, 29), (57, 40), (79, 40), (81, 24), (82.8, 24), (82.8, 17.5), (100, 17.5), (100, 0)]
    f = lambda k: f"{RPM[k]:,.0f} rpm"
    shaft("A", "Main shaft with 37 tooth gear", [(*G_["A"], 0.0, 40.0, 0.0)], 0, extra=a_out, note=f"Turns at {f('A')}, driven by the bevel gear. When starting, the power comes the other way.")
    wheel = [(24, 20), (24, 30), (28, 34), (30.2, 50.0), (40.4, 67.1), (46.5, 63.5), (41.5, 48), (40, 32), (49.8, 30), (49.8, 20)]
    s.add("Bevel gear, 50 teeth", bevel_wheel(tuple(wheel), bv), Location((XA, 0, ZA)), mat="18CrNiMo7-6", explode=DN(), note="Spiral teeth, ground. On a spline on the main shaft, held by the lock nut.")
    s.add("Bevel gear lock nut", cut(tube(56, 36, 7), *[box(25, 32, -3, 3, -1, 10).moved(Location((0, 0, 0), (0, 0, a))) for a in range(0, 360, 60)]), at("A", XA + 16.9), mat="42CrMo4", explode=DN())
    shaft("S", "Starter gearshaft, 61 teeth", [g("S", 8.0, 58.0)], 50, bore_=26.0, b0=q(3262), b1=q(3310), note=f"{f('S')} at rating. The starter's quill shaft plugs into its splined bore.")
    shaft("I", "Idler gearshaft, 61 and 34 teeth", [g("I", 8.0, 46.0), g("I2", 0.0, 40.0)], 38, note=f"{f('I')}. The large gear is driven by the main shaft; the small one slows the oil pump down.")
    shaft("P", "Oil pump gearshaft, 55 teeth", [g("P", 6.0, 40.0)], 33, bore_=15.0, b0=q(3262), b1=q(3310), note=f"{f('P')}: slow enough for the pump to fill without the oil foaming.")
    shaft("D", "Separator gearshaft, 31 teeth", [g("D", 0.0, 36.0)], 33, drive=(20.0, 3040.0), note=f"{f('D')}. Fast, because the separator works by centrifugal force.")
    shaft("G", "Alternator gearshaft, 29 teeth", [g("G", 0.0, 32.0)], 28, drive=(16.0, 3058.0), note=f"{f('G')} at rating.")
    # ---------------------------------------------------------------- oil spray bar, plugs, pickups
    bar_ = cut(rod(12, 3312 - 3150).moved(frame((3150.0, *JET), (1, 0, 0))), rod(8, 170).moved(frame((3156.0, *JET), (1, 0, 0))), *[rod(1.6, 8).moved(frame((x, JET[0], JET[1]), (0, y, zz))) for x, y, zz in ((3240, 0, 1), (3268, 0.35, 0.94), (3278, -0.35, 0.94), (3246, -0.9, 0.44))])
    s.add("Gearbox oil spray bar", bar_, mat="321H", explode=DN(), note="Four 1.6 mm jets aimed where the teeth meet.")
    pl = lambda: fuse(hexagon(36, 12), rod(27, 20).moved(Location((0, 0, -20))), rod(40, 4).moved(Location((0, 0, 0))))
    s.std("EE-CHIP", "Magnetic chip detector and drain plug", pl, Location((SUMP["drain"][0], SUMP["drain"][1], SUMP["z"]), (180, 0, 0)), mat="316L", explode=DN(260, -620), kind="buy", note="Catches steel wear particles and closes a circuit when enough collect. Also the drain for oil changes.")
    pick = fuse(rod(18, 1218 - 1157.6).moved(Location((0, 0, 1157.6))), hexagon(24, 10).moved(Location((0, 0, 1216))), rod(20, 24).moved(Location((0, 0, 1225))))
    s.std("EE-SPD", "Speed pickup", lambda: pick, [Location((3273.0, POS[k][0], 0)) for k in ("I", "S")], mat="316L", explode=DN(260, -330), kind="buy", note="Counts gear teeth passing 1 mm below its tip. Two of these give the control system the core speed; the overspeed trip has its own probes on the drive line.")
    # ---------------------------------------------------------------- hydraulic starter
    y0, z0 = POS["S"]
    es = DN(620)
    st = lambda d, a, b: cyl_x(d, a, b, y0, z0)
    s.say("Fitting the hydraulic starter, the oil pump, the air and oil separator and the control power alternator.")
    ch = fuse(st(172, 3316, 3328), st(128, 3327, 3392), st(150, 3376, 3392), *[box(3328, 3392, -3, 3, 60, 74).moved(Location((0, y0, z0), (a, 0, 0))) for a in range(30, 390, 60)])
    ch = cut(ch, st(54, 3310, 3322), st(112, 3322, 3400), *[cyl_x(11, 3310, 3330, y0 + 75 * math.cos(a), z0 + 75 * math.sin(a)) for a in np.radians(np.arange(30, 390, 60))])
    s.add("Starter clutch housing", ch, mat="A356", kind="buy", explode=es, note="Holds the one-way clutch: once the engine runs faster than the starter, the starter stops turning.")
    bolts(s, 10, [frame((3328.0, y0 + 75 * math.cos(a), z0 + 75 * math.sin(a)), (1, 0, 0)) for a in np.radians(np.arange(30, 390, 60))], 12, L=30, nut=False, grade="8.8", explode=es)
    cl = fuse(cyl_x(26, 3264, 3330, y0, z0), cyl_x(108, 3334, 3380, y0, z0), cyl_x(40, 3326, 3336, y0, z0), cyl_x(34, 3378, 3398, y0, z0))
    s.add("Starter one-way clutch and quill shaft", cl, mat="42CrMo4", kind="buy", mass=5.2, explode=es, note="Drawn as a plain drum. The quill has a thin neck that shears if the starter jams.")
    mb = fuse(st(196, 3392, 3410), st(178, 3405, 3582), st(196, 3575, 3596), box(3596, 3712, y0 - 96, y0 + 90, z0 - 94, z0 + 92), *[box(3405, 3580, -3, 3, 84, 95).moved(Location((0, y0, z0), (a, 0, 0))) for a in range(0, 360, 30) if a not in (0,)],
              cyl_x(66, 3430, 3600, y0 + 20, z0 + 118), box(3440, 3590, y0 + 4, y0 + 36, z0 + 80, z0 + 110), box(3612, 3696, y0 - 30, y0 + 40, z0 + 91, z0 + 146))
    mb = cut(mb, st(40, 3380, 3420), *[rod(36, 60).moved(frame((3653.0, y0 - 97, z0 + dz), (0, 1, 0))) for dz in (44, -44)],
             *[rod(12, 24).moved(frame((3653.0 + a, y0 - 97, z0 + dz + b), (0, 1, 0))) for dz in (44, -44) for a in (-34.95, 34.95) for b in (-17.85, 17.85)])
    s.add("Hydraulic starter motor", mb, mat="GJS-400", kind="buy", mass=58.0, finish="blue", explode=es, note="Axial piston motor, 250 cc per turn at full stroke. It shortens its stroke as the engine speeds up, so it gives steady power from the same oil flow.")
    # ---------------------------------------------------------------- oil pump
    y1, z1 = POS["P"]
    ep = DN(420)
    pu = lambda d, a, b: cyl_x(d, a, b, y1, z1)
    body = fuse(pu(160, 3316, 3328), pu(112, 3327, 3492), *[pu(120, a, a + 30) for a in (3342, 3386, 3426, 3458)],
                box(3340, 3388, y1 - 84, y1, z1 - 26, z1 + 26), box(3378, 3422, y1 - 24, y1 + 24, z1, z1 + 78), box(3418, 3458, y1 - 22, y1 + 22, z1 - 78, z1), box(3450, 3490, y1 - 84, y1, z1 - 26, z1 + 26), box(3342, 3488, y1 + 30, y1 + 104, z1 - 19, z1 + 19))
    XV = (3360.0, 3400.0, 3438.0, 3470.0)                         # one bypass valve beside each stage
    cut_ = [pu(36, 3310, 3322), rod(35, 60).moved(frame((3364.0, y1 - 85, z1), (0, 1, 0))), rod(22, 50).moved(Location((3400.0, y1, z1 + 30))), rod(22, 50).moved(Location((3438.0, y1, z1 - 79))), rod(28, 50).moved(frame((3470.0, y1 - 85, z1), (0, 1, 0)))]
    cut_ += [cyl_x(9, 3310, 3330, y1 + 69 * math.cos(a), z1 + 69 * math.sin(a)) for a in np.radians(np.arange(30, 390, 60))]
    cut_ += [pu(70, a, b) for a, b in ((3344, 3368), (3392, 3408), (3430, 3446), (3462, 3478))] + [pu(18, 3310, 3480)]
    along_y = lambda d, x, a, b: rod(d, b - a).moved(frame((x, y1 + a, z1), (0, 1, 0)))
    cut_ += [along_y(20, x, 58, 105) for x in XV] + [along_y(11, x, 20, 59) for x in XV] + [rod(9, 30).moved(Location((x, y1 + 78, z1 - 30))) for x in XV]
    s.add("Oil pump body", cut(body, *cut_), mat="A356", kind="buy", explode=ep, note="Four pump stages on one shaft: one feeds the bearings and gears at 5 bar, three draw oil and air back from the rear sump and the gearbox. Each stage has a bypass valve beside it.")
    yb = frame((0, 0, 0), (0, 1, 0))
    here = [Location((x, y1, z1)) * yb for x in XV]
    s.std("EE-BPP", "Pump bypass valve, poppet", lambda: rev([(58.2, 0), (58.2, 4), (63, 9.7), (72, 9.7), (72, 6.5), (66, 6.5), (66, 0)], axis="z"), here, mat="17-4PH", kind="buy", explode=DN(420, -520, 160), note="Lets oil from the battery driven pump flow past the stopped pump stage while the engine coasts down.")
    s.std("EE-BPS", "Pump bypass valve, spring", lambda: Compound(children=[tube(17.4, 14.2, 1.6).moved(Location((0, 0, q - 0.8))) for q in (73.0, 77.0, 81.0, 85.0, 89.0)]), here, mat="A286", kind="buy", explode=DN(420, -520, 200), note="Light spring: opens at 0.2 bar. Drawn as separate rings.")
    s.std("EE-BPC", "Pump bypass valve, cap", lambda: fuse(rod(20, 14).moved(Location((0, 0, 90))), hexagon(27, 10).moved(Location((0, 0, 104)))), here, mat="316L", kind="buy", explode=DN(420, -520, 240))
    rot = lambda t: fuse(*[rod(2 * (24 if i % 2 else 28), t).moved(Location((3.0 * math.cos(math.pi / 3 * i), 3.0 * math.sin(math.pi / 3 * i), 0))) for i in range(6)])
    def rotor_pair(x, t):
        inner = cut(fuse(rod(48, t), *[rod(16, t).moved(Location((22 * math.cos(a), 22 * math.sin(a), 0))) for a in np.radians(np.arange(0, 360, 60))]), rod(18, t + 2).moved(Location((0, 0, -1))))
        return inner.moved(frame((x, y1, z1), (1, 0, 0), (0, 1, 0)))
    s.add("Oil pump inner rotors", [rotor_pair(x, t) for x, t in ((3344.2, 23.6), (3392.2, 15.6), (3430.2, 15.6), (3462.2, 15.6))], mat="42CrMo4", kind="buy", explode=ep, note="Simplified: the lobed outer rings they turn in are not drawn.")
    s.add("Oil pump shaft", fuse(cyl_x(15, 3264, 3330, y1, z1), cyl_x(18, 3322, 3480, y1, z1)), mat="42CrMo4", kind="buy", explode=ep)
    ec = cut(fuse(pu(116, 3492, 3504), box(3500, 3520, y1 - 22, y1 + 22, z1 - 46, z1 - 2)), rod(16, 40).moved(frame((3485.0, y1, z1 - 24), (1, 0, 0))))
    s.add("Oil pump end cover", ec, mat="A356", kind="buy", explode=ep)
    bolts(s, 8, [frame((3328.0, y1 + 69 * math.cos(a), z1 + 69 * math.sin(a)), (1, 0, 0)) for a in np.radians(np.arange(30, 390, 60))], 12, L=30, nut=False, grade="8.8", explode=ep)
    # ---------------------------------------------------------------- air-oil separator
    y2, z2 = POS["D"]
    ed = DN(-560)
    se = lambda d, a, b: cyl_x(d, a, b, y2, z2)
    sh = fuse(se(112, 3108, 3118), se(146, 3032, 3109), se(150, 3022, 3034), rod(46, 90).moved(Location((3076.0, y2, z2))))
    sh = cut(sh, se(134, 3032, 3100), se(34, 3090, 3130), rod(28, 100).moved(Location((3076.0, y2, z2 + 40))), se(30, 3098, 3104), *[cyl_x(6.6, 3100, 3120, y2 + 47 * math.cos(a), z2 + 47 * math.sin(a)) for a in np.radians(np.arange(30, 390, 60))],
             *[cyl_x(11, 3098, 3108, y2 + 47 * math.cos(a), z2 + 47 * math.sin(a)) for a in np.radians(np.arange(30, 390, 60))], *[cyl_x(6, 3020, 3036, y2 + 70 * math.cos(a), z2 + 70 * math.sin(a)) for a in np.radians(np.arange(0, 360, 45))], *[cyl_x(8, 3098, 3119, y2 + 24 * math.cos(a), z2 + 24 * math.sin(a)) for a in np.radians((250, 290))])
    s.add("Air-oil separator housing", sh, mat="A356", explode=ed, note="Air from both bearing chambers comes in at the top. The oil runs back into the gearbox through two drilled holes.")
    bolts(s, 6, [frame((3108.0, y2 + 47 * math.cos(a), z2 + 47 * math.sin(a)), (-1, 0, 0)) for a in np.radians(np.arange(30, 390, 60))], 10, L=20, nut=False, cap=True, washers=False, grade="A2-70", explode=ed)
    s.add("Air-oil separator rotor", separator_rotor(), frame((3104.0, y2, z2), (-1, 0, 0), (0, 1, 0)), mat="6061", explode=ed, note="Spins the mist: oil is thrown outward, clean air leaves through the middle.")
    cv = fuse(se(150, 3012, 3022), se(60, 2988, 3014))
    cv = cut(cv, se(35, 2980, 3030), *[cyl_x(6.6, 3010, 3024, y2 + 70 * math.cos(a), z2 + 70 * math.sin(a)) for a in np.radians(np.arange(0, 360, 45))])
    s.add("Air-oil separator cover", cv, mat="A356", explode=DN(-660))
    bolts(s, 6, [frame((3012.0, y2 + 70 * math.cos(a), z2 + 70 * math.sin(a)), (-1, 0, 0)) for a in np.radians(np.arange(0, 360, 45))], 10, L=20, nut=False, cap=True, washers=False, grade="A2-70", explode=DN(-700))
    # ---------------------------------------------------------------- permanent magnet alternator
    y3, z3 = POS["G"]
    eg = DN(-560)
    pm = lambda d, a, b: cyl_x(d, a, b, y3, z3)
    ah = cut(fuse(pm(104, 3108, 3118), pm(124, 3052, 3109), *[box(3056, 3104, -1.5, 1.5, 60, 70).moved(Location((0, y3, z3), (a, 0, 0))) for a in range(0, 360, 20)]), pm(110, 3051, 3100), pm(24, 3095, 3125), *[cyl_x(6.6, 3100, 3120, y3 + 43 * math.cos(a), z3 + 43 * math.sin(a)) for a in np.radians(np.arange(30, 390, 60))],
             *[cyl_x(11, 3098, 3108, y3 + 43 * math.cos(a), z3 + 43 * math.sin(a)) for a in np.radians(np.arange(30, 390, 60))], *[cyl_x(5, 3050, 3062, y3 + 58.5 * math.cos(a), z3 + 58.5 * math.sin(a)) for a in np.radians(np.arange(10, 370, 60))])
    s.add("Control alternator housing", ah, mat="A356", kind="buy", explode=eg, note="Makes the control system's own power whenever the engine turns, so a loss of station power cannot stop the controls.")
    bolts(s, 6, [frame((3108.0, y3 + 43 * math.cos(a), z3 + 43 * math.sin(a)), (-1, 0, 0)) for a in np.radians(np.arange(30, 390, 60))], 10, L=20, nut=False, cap=True, washers=False, grade="A2-70", explode=eg)
    s.add("Control alternator stator", pm(110, 3062, 3094).cut(pm(78, 3060, 3096)), mat="LAM", kind="buy", explode=eg)
    s.add("Control alternator magnet rotor", cut(fuse(pm(76, 3063, 3093), pm(24, 3059, 3095)), pm(16, 3050, 3100)), mat="42CrMo4", kind="buy", explode=eg, note="Permanent magnets held by a steel sleeve.")
    s.add("Control alternator end cover", cut(fuse(pm(124, 3044, 3052), box(3018, 3045, y3 - 26, y3 + 26, z3 + 8, z3 + 50)), *[cyl_x(5.5, 3040, 3056, y3 + 58.5 * math.cos(a), z3 + 58.5 * math.sin(a)) for a in np.radians(np.arange(10, 370, 60))]), mat="A356", kind="buy", explode=DN(-640))
    bolts(s, 5, [frame((3044.0, y3 + 58.5 * math.cos(a), z3 + 58.5 * math.sin(a)), (-1, 0, 0)) for a in np.radians(np.arange(10, 370, 60))], 8, L=16, nut=False, cap=True, washers=False, grade="A2-70", explode=DN(-680))
    # ---------------------------------------------------------------- the four links
    s.say("Hanging the gearbox from the engine's front trunnions on four adjustable links.")
    pins = []
    for sd in (1, -1):
        for lx, sx in ((LUG_XF, -1), (LUG_XR, 1)):
            a, b = (lx, sd * LUG_Y, LUG_Z), (XF + sx * EAR_X, sd * EAR_U, EAR_Z)
            link_parts(s, a, b, (sx * 60, sd * 260, -160), "")
            pins += [frame((p[0] - 23.5, p[1], p[2]), (-1, 0, 0)) for p in (a, b)]
    bolts(s, 20, pins, 47.0, grade="10.9", explode=(-120, 0, -160))
    return dict(starter=(y0, z0), pump=(y1, z1), sep=(y2, z2), pma=(y3, z3))
