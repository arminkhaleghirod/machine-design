"""15 kV metal-clad switchgear in the control house: four sections against the wall facing the generator.

From +X to -X: S0 takes the generator cables in through its roof, S1 holds the generator breaker (drawn out on its truck),
S2 the feeder breaker to the grid (plugged in), S3 the fused switch for the auxiliary transformer and the bus voltage transformers.
Main bus behind the breakers at the top, cables behind them at the bottom, steel between the two.
"""
from __future__ import annotations

from ..kit import _hex, _single
from ._el_common import *

SEC = dict(S0=(-1797.0, -1035.0), S1=(-2711.0, -1797.0), S2=(-3625.0, -2711.0), S3=(-4285.0, -3625.0))
XC = {k: (a + b) / 2 for k, (a, b) in SEC.items()}
YR, YF, Z0, Z1 = 4685.0, 6025.0, 600.0, 2800.0      # rear, front, floor, top: 1340 deep, 2200 high
PP = 254.0                                          # pole spacing, 10 in
ZLO, ZUP = Z0 + 650.0, Z0 + 960.0                   # lower and upper breaker contacts
YP = 5385.0                                         # steel partition the contact bushings sit in
ZM, YM = (2020.0, 1815.0, 1610.0), 4880.0           # main bus: height of phases A, B, C and its middle
YC = (5562.0, 5302.0, 5042.0)                       # generator cable axes in S0, phases A, B, C
XGRP = (100.0, -100.0)                              # the two cable sets, from the middle of S0
SHX = (0.0, 24.0, -24.0)                            # trefoil offset after the tray has turned the corner
ZLUG = 2198.0                                       # top of the lug pads in S0
ZGL = Z1 + 6.0                                      # top of the cable entry plates
AUX_Y, AUX_P = YP + 190.0 - 152.0 - 6.0 - 8.5, 210.0   # auxiliary feeder: cable plane and pole spacing in S3
ZLUG_AUX = 1691.0                                   # top of its lug pads
DRAW = 870.0                                        # how far the generator breaker is drawn out
E_F = (0, 700, 0)


def cable_ends():
    """(phase, set, x, y) of the six generator cables where they come down into S0."""
    return [(p, g, XC["S0"] + XGRP[g] + SHX[p], YC[p]) for p in range(3) for g in range(2)]


def aux_ends():
    return [(p, XC["S3"] + (p - 1) * AUX_P, AUX_Y) for p in range(3)]


def floor_bolts():
    return [(x, YR + 30) for a, b in SEC.values() for x in (a + 120, b - 120)]


def yz_prism(pts, x0, x1):
    return Solid.extrude(Face(Wire.make_polygon([(x0, y, z) for y, z in pts], close=True)), Vector(x1 - x0, 0, 0))


def flat_run(path, t, z0, z1):
    """Bar standing on edge, bent flatwise in plan: path is a list of (x, y) of its middle line."""
    a, b = offset_path(path, t / 2), offset_path(path, -t / 2)
    return Solid.extrude(Face(Wire.make_polygon([(x, y, z0) for x, y in a + b[::-1]], close=True)), Vector(0, 0, z1 - z0))


def front(u, z):
    return frame((u, YF, z), (0, 1, 0), (-1, 0, 0))


@cached
def spout():
    """Contact bushing: cup toward the breaker (+Z local), partition plane at z = 0."""
    return rev([(-85, 25.5), (-85, 45), (-20, 62), (0, 62), (0, 95), (8, 95), (8, 75), (120, 75), (120, 60), (-4, 60), (-12, 40), (-12, 25.5)], axis="z")


@cached
def relay_face(w=177.0, h=190.0):
    case = box(-w / 2, w / 2, -h / 2, h / 2, 0, 14)
    scr = box(-w * 0.36, w * 0.36, h * 0.02, h * 0.36, 14, 15.5)
    keys = Compound(children=[box(-w * 0.34 + i * w * 0.24, -w * 0.34 + i * w * 0.24 + w * 0.17, y, y + 14, 14, 16.5) for i in range(3) for y in (-h * 0.36, -h * 0.18)])
    return case, scr, keys


@cached
def lamp():
    return fuse(rod(30, 5), rod(22, 14))


@cached
def switch_knob():
    return fuse(rod(48, 6), rod(34, 16), box(-6, 6, -26, 26, 14, 34))


def faces(s: Sub, q, kind):
    """Instruments on a low voltage compartment door. q is the door's middle with +Z outward."""
    case, scr, keys = relay_face()
    many(s, "EL-RELAY-A", "Protection relay, digital", lambda: case, [q * at(x, 90) for x in ((-150, 150) if kind == "two" else (0,))], mat="BLACKBOX", kind="buy", mass=5.2, explode=E_F)
    many(s, "EL-RELAY-B", "Relay display", lambda: scr, [q * at(x, 90) for x in ((-150, 150) if kind == "two" else (0,))], mat="GLASS", kind="buy", finish="blue", explode=E_F)
    many(s, "EL-RELAY-C", "Relay keys", lambda: keys, [q * at(x, 90) for x in ((-150, 150) if kind == "two" else (0,))], mat="BLACKBOX", kind="buy", finish="grey", explode=E_F)
    many(s, "EL-LAMP-R", "Red lamp, breaker closed", lamp, q * at(-90, -90), mat="BLACKBOX", kind="buy", finish="red", explode=E_F)
    many(s, "EL-LAMP-G", "Green lamp, breaker open", lamp, q * at(90, -90), mat="BLACKBOX", kind="buy", finish="green", explode=E_F)
    many(s, "EL-KNOB", "Control switch", switch_knob, q * at(0, -90), mat="BLACKBOX", kind="buy", explode=E_F)
    many(s, "EL-TESTBLOCK", "Test switch block", lambda: fuse(box(-75, 75, -28, 28, 0, 10), *[box(-66 + i * 15, -57 + i * 15, -20, 20, 10, 20) for i in range(9)]), q * at(0, -200), mat="BLACKBOX", kind="buy", explode=E_F)


# ================================================================ breaker truck
def truck(s: Sub, qs):
    """Vacuum breaker on a roll-out truck. Local frame: front plate at y = 0 facing +Y, floor at z = 0, contacts toward -Y."""
    ch = fuse(*[hss(40, 40, 3, 440).moved(Location(Plane(origin=(x, -20, 90), x_dir=(1, 0, 0), z_dir=(0, -1, 0)))) for x in (-370, 370)],
              *[hss(40, 40, 3, 700).moved(Location(Plane(origin=(-350, y, 90), x_dir=(0, 1, 0), z_dir=(1, 0, 0)))) for y in (-40, -440)], box(-390, 390, -460, -20, 110, 114))
    s.add("Breaker truck chassis", ch, qs, mat="GALV", kind="buy")
    wh = cut(rod(100, 30), rod(20, 40).moved(at(z=-1)))
    s.add("Breaker truck wheel", wh, [q * at(x - 15, y, 50, ry=90) for q in qs for x in (-335, 335) for y in (-115, -370)], mat="GJS-400", kind="buy")
    s.add("Wheel bracket and stub axle", fuse(box(16, 22, -24, 24, -22, 20), cyl(20, 40, "x", -18, 0, 0)), [q * at(x, y, 50, rz=0 if x > 0 else 180) for q in qs for x in (-335, 335) for y in (-115, -370)], mat="GALV", kind="buy")
    house = cut(box(-300, 300, -238, -24, 114, 760), box(-297, 297, -235, -27, 117, 757), box(-170, 170, -30, -20, 330, 640))
    s.add("Operating mechanism housing", house, qs, mat="GALV", kind="buy", mass=58.0, note="Charged spring drive. The motor winds the spring, the coil or button lets it go: the contacts part in about 45 ms.")
    # spring drive seen through the front window
    drum = fuse(cyl(150, 60, "y", -70, -150, 480), cyl(28, 150, "y", -70, -180, 480), box(40, 130, -170, -80, 400, 560))
    s.add("Spring drive", drum, qs, mat="GJS-400", kind="buy")
    bp = cut(box(-385, 385, -246, -240, 114, 1080), *[box(x - 50, x + 50, -250, -235, 700, 1010) for x in (-PP, 0, PP)])
    s.add("Pole mounting plate", bp, qs, mat="GALV", kind="buy")
    # one pole: resin column round a vacuum bottle, two contact arms
    col = fuse(box(-72, 72, -412, -246, 556, 1064), *[box(-80, 80, -420, -250, z, z + 12) for z in (600, 740, 800, 860, 1010)])
    col = cut(col, cyl(112, 240, "z", 0, -330, 690), cyl(56, 160, "z", 0, -330, 575), cyl(46, 100, "y", 0, -425, 650), cyl(46, 100, "y", 0, -425, 960), cyl(34, 80, "z", 0, -330, 920))
    qp = [q * at(x, 0, 0) for q in qs for x in (-PP, 0, PP)]
    s.add("Breaker pole, cast resin", col, qp, mat="RESIN", kind="buy", note="Holds one vacuum interrupter. The arc burns for less than one cycle in a sealed bottle, so there is no oil or gas to maintain.")
    vi = cut(rod(106, 200), rod(88, 180).moved(at(z=10)), rod(30.4, 220).moved(at(z=-5))).moved(at(0, -330, 712))
    s.add("Vacuum interrupter, ceramic", vi, qp, mat="PORCELAIN", kind="buy")
    lowc = fuse(cyl(60, 12, "z", 0, -330, 796), cyl(30, 170, "z", 0, -330, 630), cyl(44, 90, "y", 0, -424, 650))
    upc = fuse(cyl(60, 12, "z", 0, -330, 811), cyl(30, 165, "z", 0, -330, 820), cyl(44, 90, "y", 0, -424, 960))
    s.add("Moving contact and lower arm root", lowc, qp, mat="CU-AG", kind="buy")
    s.add("Fixed contact and upper arm root", upc, qp, mat="CU-AG", kind="buy")
    arm = cyl(44, 116, "y", 0, -540, 0)
    qa = [q * at(0, 0, z) for q in qp for z in (650, 960)]
    s.add("Contact arm", arm, qa, mat="CU-AG", kind="buy")
    s.add("Arm sleeve, insulating", cut(cyl(68, 104, "y", 0, -524, 0), cyl(44.2, 120, "y", 0, -530, 0)), qa, mat="RESIN", kind="buy", finish="composite")
    tul = cut(cyl(84, 76, "y", 0, -600, 0), cyl(50, 60, "y", 0, -601, 0), cyl(44, 40, "y", 0, -545, 0), *[box(-1.5, 1.5, -601, -548, 20, 50).moved(at(ry=30 * i)) for i in range(12)])
    s.add("Tulip contact, sprung fingers", tul, qa, mat="CU-AG", kind="buy", note="Twelve fingers held by garter springs grip the fixed stud in the switchgear.")
    s.add("Garter spring", Solid.make_torus(45.3, 3.2).moved(at(rx=90)), [q * at(0, y, 0) for q in qa for y in (-588, -560)], mat="A2-70", kind="buy")
    # front plate and its controls
    fp = cut(pan(800, 1050, 2.0, 18.0), box(-165, 165, -140, 160, -30, 5))
    qf = [q * Location(Plane(origin=(0, 0, 625), x_dir=(-1, 0, 0), z_dir=(0, 1, 0))) for q in qs]
    s.add("Breaker front plate", fp, qf, mat="PANEL", kind="buy")
    face = cut(box(-162, 162, -137, 157, -12, -9), rod(60, 20).moved(at(70, 20, -20)))
    s.add("Mechanism face plate", face, qf, mat="PANEL", kind="buy", finish="grey")
    many(s, "EL-PB-R", "Push button, open", lambda: fuse(rod(40, 4), rod(30, 14)), [q * at(-90, -40, -9) for q in qf], mat="BLACKBOX", kind="buy", finish="red")
    many(s, "EL-PB-G", "Push button, close", lambda: fuse(rod(40, 4), rod(30, 14)), [q * at(-90, 40, -9) for q in qf], mat="BLACKBOX", kind="buy", finish="green")
    many(s, "EL-FLAG", "Open and closed flag, spring flag, counter", lambda: Compound(children=[box(-30, 30, y, y + 26, 0, 3) for y in (-60, -20, 60)]), [q * at(80, -40, -9) for q in qf], mat="BLACKBOX", kind="buy", finish="yellow")
    many(s, "EL-PULL-B", "Truck pull handle", lambda: pull_handle(26.0, 220.0), [q * at(sg * 300, 250, 0) for q in qf for sg in (-1, 1)], mat="A2-70", kind="buy")
    many(s, "EL-RACK", "Racking screw socket", lambda: cut(rod(38, 16), rod(20, 20)), [q * at(0, -470, 0) for q in qf], mat="A2-70", kind="buy", note="A crank here winds the truck in and out with the door closed.")
    s.add("Racking screw", cyl(24, 430, "y", 0, -452, 55), qs, mat="42CrMo4", kind="buy")
    s.add("Earthing contact", box(-20, 20, -500, -425, 64, 70), [q * at(200, 0, 0) for q in qs], mat="CU-AG", kind="buy", note="Keeps the truck earthed all the way in and out.")
    s.add("Control plug", box(-385, -325, -200, -60, 780, 860), qs, mat="BLACKBOX", kind="buy")


# ================================================================ line-up
def build(s: Sub):
    live = {k: [] for k in ("A", "B", "C")}
    s.say("Building the 15,000 volt switchgear. The generator breaker is drawn out on its truck so you can see it.")
    ph = lambda p, xc, w=PP: xc + (p - 1) * w
    # ------------------------------------------------ steel
    win_bus, win_link = (4700.0, 5060.0, 1475.0, 2160.0), (4860.0, 5400.0, 650.0, 1400.0)
    for i, (x, a, b, w) in enumerate(((SEC["S3"][0], 0, 3, ()), (SEC["S3"][1], -1.5, 1.5, (win_bus,)), (SEC["S2"][1], -1.5, 1.5, (win_bus,)), (SEC["S1"][1], -1.5, 1.5, (win_link,)), (SEC["S0"][1], -3, 0, ()))):
        sh = box(x + a, x + b, YR + 3, YF - 28, Z0, Z1 - 3)
        for y0, y1, z0, z1 in w:
            sh = cut(sh, box(x - 9, x + 9, y0, y1, z0, z1))
        s.add(f"Switchgear side wall {i + 1}", sh, mat="GALV", note="Earthed steel between sections: a fault in one stays there.")
    # insulating plates that carry the bars through the walls
    bs = box(-3, 3, win_bus[0] - 11, win_bus[1] + 30, 1410, win_bus[3] + 4)
    bs = cut(bs, *[box(-9, 9, YM - 51, YM + 51, z - 6, z + 6) for z in ZM])
    s.add("Bus support plate, glass polyester", bs, [at(SEC["S2"][0] + 4.5, 0, 0), at(SEC["S2"][1] - 4.5, 0, 0)], mat="GPO3", note="Holds the main bars where they pass from one section to the next.")
    lv = ((790.0, 5260.0), (1020.0, 5260.0), (1250.0, 5000.0))
    bl = box(-3, 3, win_link[0] - 25, 5381, win_link[2] - 30, 1402)
    bl = cut(bl, *[box(-9, 9, y - 6, y + 6, z - 41, z + 41) for z, y in lv])
    s.add("Link support plate, glass polyester", bl, at(SEC["S1"][1] - 4.5, 0, 0), mat="GPO3")
    for k, (a, b) in SEC.items():
        s.add(f"Switchgear rear cover, {k}", box(a + 2, b - 2, YR, YR + 2.5, Z0 + 4, Z1 - 4), mat="GALV")
    ang = lambda a, b, y, up: angle(50, 50, 4, b - a).moved(Location(Plane(origin=(a, y, Z0), x_dir=(0, up, 0), z_dir=(1, 0, 0)))) if up > 0 else angle(50, 50, 4, b - a).moved(Location(Plane(origin=(b, y, Z0), x_dir=(0, -1, 0), z_dir=(-1, 0, 0))))
    for k, (a, b) in SEC.items():
        s.add(f"Base angle, {k}", holes(ang(a + 4, b - 4, YR + 3, 1), [at(x, YR + 30, Z0 + 4) for x in (a + 120, b - 120)], 13.5, 8), mat="HDG")
        bolts(s, 12, [at(x, YR + 30, Z0 + 4) for x in (a + 120, b - 120)], L=20, nut=False)
    ends = [at(SEC["S3"][0], 0, 0), at(SEC["S0"][1] + 25, 0, 0)]
    s.add("End cover", cut(box(-25, 0, YR, YF, Z0, Z1), box(-23, 1, YR + 2, YF - 2, Z0 + 2, Z1 - 2)), ends[0], mat="PANEL", explode=(-300, 0, 0))
    s.add("End cover, right", cut(box(-25, 0, YR, YF, Z0, Z1), box(-26, -2, YR + 2, YF - 2, Z0 + 2, Z1 - 2)), ends[1], mat="PANEL", explode=(300, 0, 0))
    # roofs: plain with a vent flap, or with an aluminium cable entry plate
    for k in ("S1", "S2"):
        a, b = SEC[k]
        s.add(f"Switchgear roof, {k}", cut(box(a + 1.5, b - 1.5, YR, YF, Z1 - 3, Z1), box(a + 200, b - 200, 4900, 5250, Z1 - 9, Z1 + 9)), mat="GALV")
    many(s, "EL-VENT", "Pressure relief flap", lambda: fuse(box(-290, 290, -205, 205, 0, 3), box(-265, 265, -180, 180, 3, 9)), [at(XC[k], 5075, Z1) for k in ("S1", "S2")], mat="GALV", kind="buy", note="Opens upward if a fault burns inside, away from anyone standing in front.")
    a, b = SEC["S0"]
    ge = cable_ends()
    s.add("Switchgear roof, S0", cut(box(a + 1.5, b, YR, YF, Z1 - 3, Z1), box(a + 160, b - 160, 4940, 5660, Z1 - 9, Z1 + 9)), mat="GALV")
    gp = holes(holes(box(a + 130, b - 130, 4910, 5690, Z1, ZGL), [at(x, y, ZGL) for _, _, x, y in ge], gland_hole(46.0), 9), [at(x, y, ZGL) for x in (a + 145, b - 145) for y in np.linspace(4925, 5675, 6)], 9, 8)
    s.add("Cable entry plate, S0, aluminium", gp, mat="AL5052", note="Aluminium, so a cable passing alone does not heat it.")
    a, b = SEC["S3"]
    ae = aux_ends()
    s.add("Switchgear roof, S3", cut(box(a, b - 1.5, YR, YF, Z1 - 3, Z1), box(a + 60, b - 60, AUX_Y - 70, AUX_Y + 70, Z1 - 9, Z1 + 9)), mat="GALV")
    s.add("Cable entry plate, S3, aluminium", holes(box(a + 40, b - 40, AUX_Y - 95, AUX_Y + 95, Z1, ZGL), [at(x, y, ZGL) for _, x, y in ae], gland_hole(28.0), 9), mat="AL5052")
    # inside partitions of the two breaker sections
    for k in ("S1", "S2"):
        a, b = SEC[k][0] + 1.5, SEC[k][1] - 1.5
        xc = XC[k]
        hs = [frame((ph(p, xc), YP, z), (0, 1, 0)) for p in range(3) for z in (ZLO, ZUP)]
        s.add(f"Bushing partition, {k}", holes(box(a, b, YP - 3, YP, Z0, 1999), hs, 126, 8), mat="GALV")
        s.add(f"Shelf between bus and cables, {k}", box(a, b, YR + 3, YP - 3, 1403.5, 1406.5), mat="GALV", note="Keeps the main bus shut off while someone works on the cables.")
        s.add(f"Roof of bus space, {k}", box(a, b, YR + 3, YP - 3, 2165, 2168), mat="GALV")
        s.add(f"Roof of breaker space, {k}", box(a, b, YP - 3, YF - 28, 1999, 2002), mat="GALV")
    for k in SEC:
        a, b = SEC[k][0] + 3, SEC[k][1] - 3
        y0 = 5720.0 if k == "S0" else 5650.0
        s.add(f"Low voltage compartment, {k}", tray_box(a, b, y0, YF - 24, 2003, Z1 - 5, 1.5, "y+"), mat="GALV")
        s.add(f"Relay wiring plate, {k}", box(a + 40, b - 40, y0 + 12, y0 + 14.5, 2040, Z1 - 45), mat="GALV")
        n = int((b - a - 140) / 8)
        many(s, f"EL-TERMROW-{n}", f"Terminal row, {n} way", lambda n=n: Compound(children=[box(-n * 4 + i * 8, -n * 4 + i * 8 + 6.8, 0, 46, -28, 28) for i in range(n)]), [at((a + b) / 2, y0 + 14.5, z) for z in (2120, 2240)], mat="BLACKBOX", kind="buy", finish="grey")
    # ------------------------------------------------ contact bushings, studs, ring transformers, shutters
    turn = lambda x, y, z: frame((x, y, z), (0, 1, 0))
    qs_ = [turn(ph(p, XC[k]), YP, z) for k in ("S1", "S2") for p in range(3) for z in (ZLO, ZUP)]
    s.add("Contact bushing, cast resin", spout(), qs_, mat="RESIN", kind="buy", mass=4.6)
    s.add("Fixed contact stud", cut(rod(50, 162), rod(16, 40).moved(at(z=-1))).moved(at(z=-110)), qs_, mat="CU-AG", kind="buy")
    s.add("Ring current transformer 2000:5", tube(238, 152, 55).moved(at(z=9)), [turn(ph(p, XC[k]), YP, z) for k, z in (("S1", ZLO), ("S1", ZUP), ("S2", ZLO), ("S2", ZUP)) for p in range(3)], mat="RESIN", kind="buy", finish="composite", mass=11.0,
          note="Slips over the contact bushing. The breaker's own current passes through the middle.")
    shut = box(-400, 400, 5512, 5514, -92, 92)
    s.add("Safety shutter", shut, [at(XC["S1"], 0, ZLO), at(XC["S1"], 0, ZUP), at(XC["S2"], 0, ZLO - 205), at(XC["S2"], 0, ZUP + 205)], mat="GALV", note="Drops over the live contacts as soon as the truck is pulled away.")
    s.add("Truck guide rail", angle(30, 30, 3, 560), [Location(Plane(origin=(XC[k] - 402, YP + 20, Z0), x_dir=(-1, 0, 0), z_dir=(0, 1, 0))) if sg < 0 else Location(Plane(origin=(XC[k] + 402, YP + 580, Z0), x_dir=(1, 0, 0), z_dir=(0, -1, 0))) for k in ("S1", "S2") for sg in (-1, 1)], mat="GALV")
    # ------------------------------------------------ main bus and droppers
    mb = box(SEC["S3"][0] + 55, XC["S1"] + PP + 60, YM - 50, YM + 50, -5, 5)
    s.add("Main bus bar 100 x 10, sleeved", mb, [at(0, 0, z) for z in ZM], mat="CU-AG", note="Heat shrink insulation over the whole length; tested as an assembly at 95 kV impulse.")
    for p in range(3):
        zt = ZM[p] - 5
        d = yz_prism([(YP - 120, ZUP - 48), (YP - 110, ZUP - 48), (YP - 110, zt), (YM - 50, zt), (YM - 50, zt - 10), (YP - 120, zt - 10)], -40, 40)
        d = cut(d, cyl(17, 30, "y", 0, YP - 130, ZUP))
        s.add(f"Bus riser, phase {'ABC'[p]}", d, [at(ph(p, XC[k]), 0, 0) for k in ("S1", "S2")], mat="CU-AG")
    st = lambda k, z: [frame((ph(p, XC[k]), YP - 120, z), (0, -1, 0)) for p in range(3)]
    bolts(s, 16, st("S1", ZUP) + st("S2", ZUP), L=40, nut=False)
    # ------------------------------------------------ S1 line side: links to the cable section
    x1, x0 = XC["S1"], XC["S0"]
    xe = x0 - 160
    dz = {0: (750.0, ZLO + 45), 1: (980.0, ZLO + 45), 2: (1210.0, ZLO + 45)}
    for p in range(3):
        xp = ph(p, x1)
        s.add(f"Drop bar, phase {'ABC'[p]}", cut(box(xp - 40, xp + 40, YP - 120, YP - 110, *dz[p]), cyl(17, 30, "y", xp, YP - 130, ZLO)), mat="CU-AG")
    paths = {0: [(ph(0, x1) - 40, 5260), (SEC["S0"][0] + 12, 5260), (SEC["S0"][0] + 112, 5520), (xe, 5520)], 1: [(ph(1, x1) - 40, 5260), (xe, 5260)], 2: [(ph(2, x1) - 40, 5260), (SEC["S0"][0] - 158, 5260), (SEC["S0"][0] - 58, 5000), (xe, 5000)]}
    for p in range(3):
        z = dz[p][0] + 40
        s.add(f"Link to cable section, phase {'ABC'[p]}", flat_run(paths[p], 10.0, z - 40, z + 40), mat="CU-AG", note="Formed bar, sleeved.")
        yc = YC[p]
        s.add(f"Riser in cable section, phase {'ABC'[p]}", box(x0 - 240, x0 - 160, yc - 37, yc - 27, z - 40, ZLUG + 2), mat="CU-AG")
        tb = box(x0 - 240, x0 + 155, yc - 27, yc - 17, ZLUG - 98, ZLUG + 2)
        xs = [x0 + XGRP[g] + SHX[p] for g in range(2)]
        tb = cut(tb, *[cyl(13.5, 30, "y", x, yc - 40, ZLUG + h) for x in xs for h in LUG_HOLES])
        s.add(f"Cable terminal bar, phase {'ABC'[p]}", tb, mat="CU-AG")
        lq = [Location(Plane(origin=(x, yc - 17, ZLUG), x_dir=(0, 1, 0), z_dir=(0, 0, 1))) for x in xs]
        many(s, "EL-LUG-750", "", lug, lq, mat="CU-AG")
        many(s, "EL-TERM-750", "", lambda: termination(46.0, 360.0), [q * at(17, 0, 82) for q in lq], mat="COLDSHRINK")
        bolts(s, 12, [frame((x, yc - 8, ZLUG + h), (0, 1, 0)) for x in xs for h in LUG_HOLES], grip=19)
    for z in (1700.0, 2030.0):
        bd = box(SEC["S0"][0] + 2, SEC["S0"][1] - 4, 4900, 5650, z, z + 12)
        bd = cut(bd, *[box(x0 - 241, x0 - 159, YC[p] - 38, YC[p] - 26, z - 5, z + 20) for p in range(3)])
        s.add(f"Riser support board, glass polyester, {'lower' if z < 2000 else 'upper'}", bd, mat="GPO3")
    many(s, "EL-GLAND-46", "", lambda: gland(46.0), [at(x, y, ZGL) for _, _, x, y in ge], mat="6061")
    # ------------------------------------------------ S2 line side: cables down to the duct bank
    x2 = XC["S2"]
    for p in range(3):
        xp = ph(p, x2)
        pad = cut(box(xp - 80, xp + 80, YP - 120, YP - 110, 1098, ZLO + 45), cyl(17, 30, "y", xp, YP - 130, ZLO), *[cyl(13.5, 30, "y", xp + sg * 48, YP - 130, 1110 - h) for sg in (-1, 1) for h in LUG_HOLES])
        s.add(f"Feeder cable pad, phase {'ABC'[p]}", pad, mat="CU-AG")
    lq = [Location(Plane(origin=(ph(p, x2) + sg * 48, YP - 120, 1110), x_dir=(0, -1, 0), z_dir=(0, 0, -1))) for p in range(3) for sg in (-1, 1)]
    many(s, "EL-LUG-750", "", lug, lq, mat="CU-AG")
    many(s, "EL-TERM-750", "", lambda: termination(46.0, 360.0), [q * at(17, 0, 82) for q in lq], mat="COLDSHRINK")
    bolts(s, 12, [frame((ph(p, x2) + sg * 48, YP - 129, 1110 - h), (0, -1, 0)) for p in range(3) for sg in (-1, 1) for h in LUG_HOLES], grip=19)
    s.add("Phase barrier, glass polyester", box(-3, 3, 5130, YP - 3, 640, 1395), [at(x2 + sg * PP / 2, 0, 0) for sg in (-1, 1)], mat="GPO3", note="Between the cable lugs, where air alone would be too little.")
    s.add("Phase barrier foot", box(-15, 15, 5130, YP - 3, 640 - 34, 640), [at(x2 + sg * PP / 2, 0, 0) for sg in (-1, 1)], mat="GPO3")
    yc = YP - 137
    s.add("Feeder cable, phase conductor", rod(46, 668).moved(at(z=0)), [at(ph(p, x2) + sg * 48, yc, 0) for p in range(3) for sg in (-1, 1)], mat="MV-CABLE", kind="buy", note="Runs on in the buried duct bank to the step-up transformer, supplied by others.")
    many(s, "EL-GLAND-46", "", lambda: gland(46.0), [at(ph(p, x2) + sg * 48, yc, Z0) for p in range(3) for sg in (-1, 1)], mat="6061")
    s.add("Feeder duct stub, 3 in PVC", fuse(tube(88.9, 77.3, 300), tube(95, 77.3, 30).moved(at(z=300))), [at(ph(p, x2) + sg * 48, yc, 0) for p in range(3) for sg in (-1, 1)], mat="PVC", kind="buy")
    # ------------------------------------------------ S3: fused switch and bus voltage transformers
    x3 = XC["S3"]
    yd = 5140.0
    yt = YP + 190 - 152                                              # terminal plane of the switch insulators
    pl = box(SEC["S3"][0] + 3, SEC["S3"][1] - 1.5, YP + 190, YP + 193, Z0, 2002)
    rows = (880.0, 1120.0, 1240.0, 1610.0)
    zv = 1000.0                                                      # leads to the bus voltage transformers, between the switch blades
    pl = cut(pl, *[cyl(13, 20, "y", ph(p, x3, AUX_P), YP + 180, z) for p in range(3) for z in rows], *[cyl(66, 20, "y", ph(p, x3, AUX_P), YP + 180, zv) for p in range(3)])
    s.add("Switch mounting plate, S3", pl, mat="GALV")
    many(s, "EL-INS-152", "", post_insulator, [frame((ph(p, x3, AUX_P), YP + 190, z), (0, -1, 0)) for p in range(3) for z in rows], mat="RESIN")
    bolts(s, 12, [frame((ph(p, x3, AUX_P), YP + 193, z), (0, 1, 0)) for p in range(3) for z in rows], L=25, nut=False)
    for p in range(3):
        zt = ZM[p] - 5
        d = yz_prism([(YM - 50, zt), (yd + 3, zt), (yd + 3, rows[0] + 3), (yt, rows[0] + 3), (yt, rows[0] - 3), (yd - 3, rows[0] - 3), (yd - 3, zt - 6), (YM - 50, zt - 6)], -20, 20)
        d = cut(d, cyl(12.5, 20, "y", 0, yd - 10, zv))
        s.add(f"Tap to fused switch, phase {'ABC'[p]}", d, at(ph(p, x3, AUX_P), 0, 0), mat="CU-AG")
    x = [ph(p, x3, AUX_P) for p in range(3)]
    s.add("Switch hinge block", box(-22, 22, yt - 34, yt, -26, 26), [at(v, 0, rows[0] + 32) for v in x], mat="CU-AG", kind="buy")
    s.add("Switch blade", box(-5, 5, yt - 30, yt - 6, 0, rows[1] - rows[0] + 6), [at(v + sg * 27.5, 0, rows[0] + 26) for v in x for sg in (-1, 1)], mat="CU-AG", kind="buy", note="Three pole load break switch, closed. It opens with the fuses in circuit so they can be changed dead.")
    s.add("Switch jaw and fuse link", fuse(box(-22, 22, yt - 34, yt, -26, 26), box(-22, 22, yt - 6, yt, 20, 100), box(-22, 22, yt - 60, yt, 94, 100)), [at(v, 0, rows[1]) for v in x], mat="CU-AG", kind="buy")
    s.add("Arc chute", cut(box(-46, 46, yt - 84, yt - 40, -60, 60), box(-38, 38, yt - 78, yt - 30, -70, 70)), [at(v, 0, rows[1]) for v in x], mat="BLACKBOX", kind="buy")
    zf0, zf1 = rows[1] + 100, rows[3] - 30
    s.add("Fuse 15 kV, 40E, current limiting", rod(62, zf1 - zf0 - 60).moved(at(z=30)), [at(v, yt - 60, zf0) for v in x], mat="EPOXY", kind="buy", finish="white", note="Clears a short circuit in under half a cycle, long before the current reaches its peak.")
    s.add("Fuse ferrule", rod(66, 30), [at(v, yt - 60, z) for v in x for z in (zf0, zf1 - 30)], mat="CU-AG", kind="buy")
    top = fuse(box(-22, 22, yt - 95, yt, 0, 6), box(-22, 22, yt - 6, yt, 0, 120))
    top = cut(top, *[cyl(11, 30, "y", 0, yt - 15, z) for z in (50, 85)])
    s.add("Load side terminal", top, [at(v, 0, zf1) for v in x], mat="CU-AG", kind="buy")
    lg = lambda: lug(17.0, 70.0, 32.0, 6.0, 46.0, 11.0, 35.0)
    zl = ZLUG_AUX
    assert abs(zf1 + 111.0 - zl) < 0.1
    qa = [Location(Plane(origin=(v, yt - 6, zl), x_dir=(0, -1, 0), z_dir=(0, 0, 1))) for v in x]
    many(s, "EL-LUG-10", "Compression lug, 1/0 AWG, two hole", lg, qa, mat="CU-AG", kind="buy")
    many(s, "EL-TERM-10", "Cable termination 15 kV, 1/0 AWG", lambda: termination(28.0, 300.0), [q * at(8.5, 0, 46) for q in qa], mat="COLDSHRINK", kind="buy", mass=0.7)
    s.add("Interphase barrier", box(-2.5, 2.5, yt - 150, YP + 189, 760, 1760), [at(x3 + sg * AUX_P / 2, 0, 0) for sg in (-1, 1)], mat="GPO3")
    # bus voltage transformers: one a phase, fed from the bus side of the switch, on a drawer with their fuses
    yv, zt0 = 5800.0, Z0 + 360.0                                     # middle of the transformers, top of their terminals
    pf = YP + 193.0                                                  # front of the mounting plate
    xs3 = [ph(p, x3, AUX_P) for p in range(3)]
    stud_ = fuse(_hex(24, 8).moved(frame((0, 0, 0), (0, 1, 0))), cut(cyl(28, 28, "y", 0, 8, 0), cyl(20.4, 40, "y", 0, 10, 0)), cyl(12, 18, "y", 0, -16, 0), _hex(18, 8).moved(frame((0, -6, 0), (0, -1, 0))))
    s.add("Tap connector, bus voltage transformer", _single(stud_), [at(v, yd + 3, zv) for v in xs3], mat="CU-AG", kind="buy")
    s.add("Lead to bus voltage transformer", cyl(20, pf - 150 - yd - 13, "y", 0, yd + 13, 0), [at(v, 0, zv) for v in xs3], mat="MV-CABLE", kind="buy", note="Insulated 15 kV lead from the bus side of the switch, so the bus is measured whether the switch is open or closed.")
    s.add("Wall bushing, bus voltage transformer", wall_bushing(), [frame((v, pf, zv), (0, 1, 0)) for v in xs3], mat="RESIN", kind="buy")
    s.add("Contact riser", box(-15, 15, pf + 150, pf + 156, zv - 15, zt0 + 321), [at(v, 0, 0) for v in xs3], mat="CU-AG")
    s.add("Fixed contact jaw, transformer drawer", cut(box(-18, 18, pf + 156, yv - 26, zt0 + 289, zt0 + 321), box(-20, 20, pf + 164, yv, zt0 + 300, zt0 + 310)), [at(v, 0, 0) for v in xs3], mat="CU-AG", kind="buy")
    vt, vb = voltage_transformer(270.0, 150.0, poles=1)
    qv = [at(v, yv, Z0 + 60, rz=90) for v in xs3]
    s.add("Bus voltage transformer 14,400:120 V", vt, qv, mat="RESIN", kind="buy", mass=27.0,
          note="Three, each from one phase to earth. One set of windings feeds the synchroniser. The other set is joined in a broken delta, which shows a voltage only when a phase touches earth.")
    s.add("Bus voltage transformer base", vb, qv, mat="GALV", kind="buy")
    s.add("Bus transformer fuse 15 kV, 1 A", rod(41, 248), [at(v, yv, zt0 + 26) for v in xs3], mat="EPOXY", kind="buy", finish="white")
    s.add("Bus transformer fuse cap", rod(43.5, 26), [at(v, yv, z) for v in xs3 for z in (zt0, zt0 + 274)], mat="CU-AG", kind="buy")
    s.add("Plug-in contact, transformer drawer", box(-15, 15, yv - 54, yv + 15, zt0 + 300, zt0 + 310), [at(v, 0, 0) for v in xs3], mat="CU-AG", kind="buy", note="Slides out of the fixed jaw when the drawer is pulled, so the fuses are dead before anyone can reach them.")
    s.add("Star point earth strip", box(x3 - 285, x3 + 285, yv + 135, yv + 139, Z0 + 100, Z0 + 125), mat="CU")
    s.add("Drawer phase barrier", fuse(box(-2.5, 2.5, yv - 150, yv + 130, Z0 + 60, Z0 + 820), box(-15, 15, yv - 150, yv + 130, Z0 + 60, Z0 + 65)), [at(x3 + sg * AUX_P / 2, 0, 0) for sg in (-1, 1)], mat="GPO3", note="Between the phases, where air alone would be too little.")
    a3, b3 = SEC["S3"]
    s.add("Side barrier, drawer compartment", box(0, 3, yv - 215, yv + 170, Z0 + 90, Z0 + 1100), [at(v, 0, 0) for v in (a3 + 3, b3 - 4.5)], mat="GPO3")
    s.add("Side barrier, switch compartment", box(0, 3, YM + 90, YP + 189, 760, 1960), [at(v, 0, 0) for v in (a3 + 3, b3 - 4.5)], mat="GPO3")
    s.add("Voltage transformer drawer", box(SEC["S3"][0] + 30, SEC["S3"][1] - 30, 5590, 5985, Z0 + 40, Z0 + 60), mat="GALV")
    s.add("Drawer runner", box(-15, 15, 5590, 5985, Z0, Z0 + 40), [at(v, 0, 0) for v in (SEC["S3"][0] + 50, SEC["S3"][1] - 50)], mat="GALV")
    many(s, "EL-GLAND-28", "Cable gland for 28 mm cable, aluminium", lambda: gland(28.0), [at(vx, vy, ZGL) for _, vx, vy in ae], mat="6061", kind="buy")
    # ------------------------------------------------ doors
    lowd, lvd = (Z0 + 20, 1996.0), (2004.0, Z1 - 5)
    hinges, handles = [], []
    for k, (a, b) in SEC.items():
        w = b - a - 6
        xm = (a + b) / 2
        q = front(xm, sum(lvd) / 2)
        s.add(f"Low voltage door, {k}", pan(w, lvd[1] - lvd[0], 2.0, 22.0), q, mat="PANEL", explode=E_F)
        faces(s, q, "two" if k in ("S1", "S2") else "one")
        hinges += [q * at(w / 2 - 24, y) for y in (-300, 300)]
        handles.append(q * at(-w / 2 + 34, -300))
        h = lowd[1] - lowd[0]
        if k == "S1":                                                 # open door, hinged on the side away from the cable section
            q = at(a + 6, YF + 10, 0, rz=98) * at(-a - 6, -YF - 10, 0) * front(xm, sum(lowd) / 2)
            s.add("Breaker compartment door, open", pan(w, h, 2.0, 22.0), q, mat="PANEL")
        else:
            q = front(xm, sum(lowd) / 2)
            win = [(0, 180, 260, 200)] if k in ("S2", "S3") else ()
            s.add(f"{'Breaker compartment' if k == 'S2' else 'Lower'} door, {k}", pan(w, h, 2.0, 22.0, win), q, mat="PANEL", explode=E_F)
            hinges += [q * at(w / 2 - 24, y) for y in (-560, 0, 560)]
            handles.append(q * at(-w / 2 + 34, 0))
            if win:
                many(s, "EL-WINDOW-G", "Inspection window, switchgear", lambda: box(-145, 145, -115, 115, -8, -2.2), q * at(0, 180, 0), mat="GLASS", kind="buy", explode=E_F)
    many(s, "EL-HINGE-G", "Door hinge", hinge, hinges, mat="A2-70", kind="buy", explode=E_F)
    many(s, "EL-HANDLE-G", "Latch handle", swing_handle, handles, mat="A356", kind="buy", finish="black", explode=E_F)
    s.add("Switchgear earth bar 50 x 6", Compound(children=[box(a + 6, b - 6, YR + 56, YR + 62, Z0 + 60, Z0 + 110) for a, b in SEC.values()]), mat="CU", note="Runs the length of the line-up. All frames, cable screens and the breaker trucks earth to it.")
    truck(s, [at(XC["S1"], YF - 40 + DRAW, Z0), at(XC["S2"], YF - 40, Z0)])
    return live
