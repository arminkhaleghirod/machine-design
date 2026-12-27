"""Process modules on the -Y side of the package: fuel gas, NOx water, engine oil with hydraulic start, the CO2 rack, and the
pipes from them to the engine.

  python -m genset.parts.modules            builds everything
Sizes come from calc/modules.py. Valves, fittings, supports and the routing helper are in modules_lib.py.
"""
from __future__ import annotations

import json
import math
import time
import types

import numpy as np

from .. import kit, live
from .. import layout as L
from ..calc import modules as C
from .modules_lib import *
from .modules_lib import _hex

# Each module is drawn in its own X coordinates and moved to its place on the site by one number.
DX_FUEL, DX_WATER, DX_OIL = 2100.0, 2100.0, -230.0
Y_REAR, Y_EDGE = -4430.0, -2740.0        # base frames, rear and front edges

# The engine rolls out toward -Y through layout.ENGINE_EXIT, X 2300 to 4980. Every line has a break flange on the edge of that path;
# what lies between the break flanges is bolted down in floor sockets and comes away.
X_FWD, X_AFT = L.ENGINE_EXIT[0][0] - 10.0, L.ENGINE_EXIT[0][1] + 10.0

# gas and water: overhead from the modules to the stack column, then down behind the column to the height of the engine nozzles
Z_HEAD = 2400.0                          # 2.2 m of headroom under the supports
Y_H = -1482.0                            # plane between the column and the exhaust collector, 130 mm off the enclosure wall
X_GD = X_AFT + 292.0 + GASKET + flange_len(2, 600) + 76.2         # the gas comes down here, straight into shutoff valve 2
X_WD = X_GD + 150.0                      # the water comes down here
Z_GV, Z_WB = 2010.0, 1140.0              # shutoff valve 2, water break flange
Y_GP, Y_WP = -2890.0, -2775.6            # the two overhead runs along the front of the fuel module
Y_GJ, Y_WJ = -2640.0, -2420.0            # flange joints in front of the fuel module

# engine oil and start: at floor level under the door steps
Y_JOINT = -2790.0                        # middle of the outlet flange pairs
Z_OUT = 350.0                            # height of the outlets
Y_DROP = -2625.0                         # outlet pipes drop to lane level here
Z_LANE = 195.0                           # pipe axis under the steps, high enough for drain valves
Y_RISE = -1650.0                         # risers beside the enclosure wall
MODEL: dict = {}


def line(s, no) -> Line:
    """A numbered line from the line list. The same object is returned if it already exists."""
    for ln in Line.ALL:
        if ln.no == no:
            ln.sub = s                                  # the module or the site, whichever is being drawn now
            return ln
    nps, sch, cls, mat, service, flow, pd, td, mark, hot = C.LINES[no]
    return Line(s, no, nps, sch, cls, mat, service, flow, pd, td, mark=mark, hot=hot, paint="red" if no.startswith("CD") else None)


# ================================================================ valve shorthands
DUPLEX_UP = {"covers": (0, 0, 420), "cover studs": (0, 0, 420), "elements": (0, 0, 300)}       # how filters come apart
BOWL_DOWN = {"bowl": (0, 0, -260), "cartridge": (0, 0, -160), "cartridge core": (0, 0, -160)}
def bv(p, nps, cls, up, tag, **k):
    return Inline(p, f"BV-{nps:g}-{cls}", f"Ball valve NPS {nps:g} Class {cls}", ball_valve(nps, cls), FF[cls][nps], up, tag=tag, k=0.1, **k)


def av(p, nps, cls, up, tag, **k):
    return Inline(p, f"AV-{nps:g}-{cls}", f"Actuated ball valve NPS {nps:g} Class {cls}", actuated_valve(nps, cls), FF[cls][nps], up, tag=tag, k=0.1, **k)


def ssov(p, nps, up, tag, **k):
    return Inline(p, f"SV-{nps:g}-600", f"Fast shutoff valve NPS {nps:g} Class 600", shutoff_valve(nps, 600), FF[600][nps], up, tag=tag, k=0.0, **k)


def cv(p, nps, up, tag, **k):
    return Inline(p, f"FCV-{nps:g}-600", f"Metering valve NPS {nps:g} Class 600", control_valve(nps, 600), FF_CV[600][nps], up, tag=tag, k=0.0, finish={"actuator": "blue"}, **k)


def ck(p, nps, cls, up, tag, **k):
    return Inline(p, f"CK-{nps:g}-{cls}", f"Check valve NPS {nps:g} Class {cls}", check_valve(nps, cls), FF[cls][nps], up, tag=tag, k=4.0, **k)


def vessel_tap(ln, axis_pt, axis, d, br, nps):
    """Socket outlet on a vessel or header that is not part of a pipe run."""
    t = Tap(axis_pt, d, br)
    t.nps = nps
    t.size(ln)
    t.place(ln, frame(axis_pt, axis))
    return t


def stand(s, name, x, y, z, a=80.0, note="", mats="A500C"):
    """Short post from the drip pan floor up to a clamp seat."""
    s.add(name, fuse(*post(x, y, Z_FLOOR, z - 8, a, 5.0, (a + 50, 10.0)), blk(x, y, z - 4, max(a, 124), a, 8)), mat=mats, note=note)


def elbow_leg(s, name, p, d, z0, note, od=48.3, plate=120.0):
    """Piece of pipe welded under an elbow that turns from vertical to the horizontal direction d. It stands on a plate at z0."""
    x, y, z = p
    leg = fuse(tube(od, od - 7.4, z + 20 - z0 - 12).moved(Location((x, y, z0 + 12))), blk(x, y, z0 + 6, plate, plate, 12))
    tool = bent([(x, y, z + 300), (x, y, z), (x + 250 * d[0], y + 250 * d[1], z)], OD[2], 0, 76.2)
    leg = cut(leg, tool, box(x - 60, x + 60, y - 60, y + 60, z + 30, z + 400))
    return s.add(name, max(leg.solids(), key=lambda q: q.volume), mat="A106B", note=note)


# ================================================================ fuel gas module
FX0, FX1 = 3060.0, 5540.0
VES = (3400.0, -3600.0)                  # coalescer axis
Y_RUN = -3600.0                          # both gas runs lie in this plane
Z_HI, Z_LO = 1700.0, 900.0
X_SV = 5440.0                            # down leg with shutoff valve 1
X_GAS = 4050.0                           # riser to the overhead header
MAST = (5295.0, -4300.0)
M_BOLT = [(dx, dy) for dx in (-80, 80) for dy in (-98, 98)]
ELEMENT = 762.0


@cached
def coalescer():
    """Filter vessel, local axis Z with z = 0 at grade."""
    R, t = 203.2, 12.7
    z0, z1 = 430.0, 1880.0
    shell = tube(2 * R, 2 * (R - t), z1 - z0).moved(Location((0, 0, z0)))
    head = dished_head(2 * R, t, (R - t) / 2).moved(Location((0, 0, z0)))
    r3, r1 = OD[3] / 2, OD[1] / 2
    r_n = 353.0 - flange_len(3, 600)
    necks = [cyl(r3, r_n, "y", (0, -r_n, 720)), cyl(r3, r_n, "x", (0, 0, 1700)), cyl(r1, 60, at=(0, 0, 304))]
    pads = [cut(cyl(78, 40, "y", (0, -R - 9, 720)), cyl(R, 400, at=(0, 0, 500))), cut(cyl(78, 40, "x", (R - 31, 0, 1700)), cyl(R, 400, at=(0, 0, 1500)))]
    pads = [p.intersect(cyl(R + 9, 1500, at=(0, 0, 400))) for p in pads]
    pads = [q.solids()[0] if not isinstance(q, (list, tuple)) else q[0] for q in pads]
    taps = [(75, 880, 0.5), (105, 880, 0.5), (90, 1790, 0.5), (135, 470, 0.75), (135, 690, 0.75), (45, 1010, 0.75), (270, 1810, 1)]
    dirs = lambda a: (math.cos(math.radians(a)), math.sin(math.radians(a)), 0)
    body = cut(fuse(shell, head, *necks, *pads), cyl(R - t, z1 - z0 + 2, at=(0, 0, z0 - 1)),
               cyl(r3 - 7.62, r_n + 1, "y", (0, -r_n - 1, 720)), cyl(r3 - 5.49, r_n + 1, "x", (0, 0, 1700)), cyl(r1 - 4.55, 160, at=(0, 0, 290)),
               *[Solid.make_cylinder(BORE[b] / 2, 260).moved(frame((0, 0, z), dirs(a))) for a, z, b in taps])
    legs = []
    for a in (90, 210, 330):
        c, sn = math.cos(math.radians(a)), math.sin(math.radians(a))
        x, y = c * 231, sn * 231
        legs += [hss(80, 80, 5, 500).moved(Location((x, y, 192), (0, 0, a))), box(-69, 86, -65, 65, 180, 192).moved(Location((c * 240, sn * 240, 0), (0, 0, a)))]
    leg = cut(fuse(*legs), cyl(R + 0.0, 1000, at=(0, 0, 330)), *[cyl(8.75, 60, at=(math.cos(math.radians(a)) * 304, math.sin(math.radians(a)) * 304, 150)) for a in (90, 210, 330)])
    sheet = cut(rod(2 * (R - t), 15).moved(Location((0, 0, 960))), cyl(33, 60, at=(0, 0, 940)))
    el = tube(114, 62, ELEMENT - 30).moved(Location((0, 0, 990)))
    core = tube(62, 58, ELEMENT - 30).moved(Location((0, 0, 990)))
    caps = fuse(tube(120, 66, 15).moved(Location((0, 0, 975))), rod(120, 15).moved(Location((0, 0, 975 + ELEMENT - 15))))
    rodp = rod(10, 90).moved(Location((0, 0, 975 + ELEMENT)))
    hub = rev([(1880, 190.5), (1880, 203.2), (1915, 206), (1934.5, 206), (1934.5, 222), (1959.5, 222), (1959.5, 190.5)], axis="z")
    door = rev([(1960, 0), (1960, 222), (1999.5, 222), (1999.5, 186), (2022, 90), (2026, 0)], axis="z")
    door = fuse(door, bar((-60, 0, 2055), (60, 0, 2055), 7), *[cyl(7, 40, at=(x, 0, 2018)) for x in (-60, 60)])
    clamp = rev([(1922, 209), (1922, 254), (2012, 254), (2012, 190), (2000, 190), (2000, 224), (1934, 224), (1934, 209)], axis="z")
    ears = [box(sx * 262 - 32, sx * 262 + 32, -36, 36, 1945, 1990) for sx in (-1, 1)]
    ears = [cut(e, cyl(230, 200, at=(0, 0, 1900))) for e in ears]
    clamp = cut(fuse(clamp, *ears), box(-400, 400, -5, 5, 1800, 2200), *[cyl(8.75, 200, "y", (sx * 272, -100, 1967)) for sx in (-1, 1)])
    halves = clamp.solids()
    return [("shell", body, "A106B"), ("legs", leg, "A500C"), ("tube sheet", sheet, "A36"), ("filter element", el, "FILTER"), ("element core", core, "304L"), ("element caps", caps, "304L"),
            ("element tie rod", rodp, "304L"), ("closure hub", hub, "A105"), ("closure door", door, "A105"), ("closure clamp, front half", max(halves, key=lambda q: q.center().Y), "42CrMo4"),
            ("closure clamp, rear half", min(halves, key=lambda q: q.center().Y), "42CrMo4")]


def fuel_module(s):
    s = At(s, DX_FUEL)
    s.say("Fuel gas module: laying out the steel base, filter and two gas runs.")
    legs = [(VES[0] + 304 * math.cos(math.radians(a)), VES[1] + 304 * math.sin(math.radians(a))) for a in (90, 210, 330)]
    feet = [(x, y, 16) for x, y in legs] + [(MAST[0] + dx, MAST[1] + dy, 16) for dx, dy in M_BOLT]
    base_frame(s, "Fuel gas module", FX0, FX1, Y_REAR, Y_EDGE, cross=(3300, 3500, 4150, 4400, 5000, 5295), pockets=(3820, 4700), clip_y=(-4150, -3585, -3000),
               drains=((3170, -4330),), bolt_down=feet)

    # ------------------------------------------------ coalescing filter
    vloc = Location((VES[0], VES[1], 0))
    lift = (0, 0, 1000)
    add_parts(s, "FG-F101", "Gas coalescing filter F-101", coalescer(), vloc, kind="make",
              explode={"closure door": (0, 0, 1750), "closure clamp, front half": (0, 320, 300), "closure clamp, rear half": (0, -320, 300), "filter element": lift, "element core": lift, "element caps": lift, "element tie rod": lift},
              finish={"shell": "grey", "closure hub": "grey", "closure door": "grey", "closure clamp, front half": "black", "closure clamp, rear half": "black"},
              note="16 inch vessel, one 114 x 762 mm coalescing element. Gas enters below the plate, passes outward through the element, and the drops run down to two drains.")
    bolts(s, 16, [Location((x, y, 192)) for x, y in legs], L=35, nut=False)
    bolts(s, 16, [vloc * Location((sx * 272, 36, 1967)) * frame((0, 0, 0), (0, 1, 0)) for sx in (-1, 1)], grip=72, grade="10.9")
    vf = frame((VES[0], VES[1] - 353, 720), (0, -1, 0))
    weld_flange(s, vf, 3, 600, "80", "A105")
    weld_flange(s, frame((VES[0] + 353, VES[1], Z_HI), (1, 0, 0)), 3, 600, "40", "A105")

    # ------------------------------------------------ inlet
    s.say("Gas comes in at 45 bar through a hand valve and a filter that takes out liquid drops.")
    f1 = line(s, "FG-101")
    vy = VES[1] - 353 - GASKET - 178
    f1.run([(VES[0], -4500, 720), (VES[0], vy + 178, 720)], [bv((VES[0], vy, 720), 3, 600, (0, 0, 1), "HV-101, main hand isolation. The lever locks shut for maintenance.", mates=(True, False), reverse=True)],
           start="flange", end="weld")
    face_studs(s, frame((VES[0], VES[1] - 353, 720), (0, -1, 0)), 3, 600)

    # ------------------------------------------------ metering run, 3 inch
    f2 = line(s, "FG-102")
    xm = 4660.0
    tw = Tap((5200, Y_RUN, Z_HI), (0, 0, 1), 0.75)
    f2.run([(VES[0] + 353, Y_RUN, Z_HI), (X_SV, Y_RUN, Z_HI), (X_SV, Y_RUN, 1490.7)],
           [Inline((xm, Y_RUN, Z_HI), "FM-3-600", "Turbine flow meter NPS 3 Class 600", turbine_meter(3, 600, 240), 240, (0, 0, 1),
                   tag="FT-104. It has ten pipe diameters of straight pipe upstream and five downstream so it reads true.", k=2.0),
            tw, Red((X_SV, Y_RUN, 1535.2), 2)], start="onto", end="weld")
    add_parts(s, "TW-75", "Temperature element with thermowell", [("element", thermowell(75), "316L")], frame(tw.top, (0, 0, 1)), note="TT-105, gas temperature for the mass flow calculation.")
    f2.clamp((4150, Y_RUN, Z_HI), (1, 0, 0), nps=3)
    f2.clamp((5000, Y_RUN, Z_HI), (1, 0, 0), nps=3)
    f2.markers([((3990, Y_RUN, Z_HI), (1, 0, 0))])

    # ------------------------------------------------ valve run, 2 inch
    s.say("Two fast valves can each cut the gas off in under a tenth of a second.")
    f3 = line(s, "FG-103")
    vent = Tee((5295, Y_RUN, Z_LO), (0, -1, 0), 1)
    t4 = Tap((X_SV, Y_RUN, 1006), (0, 1, 0))
    t5 = Tap((4640, Y_RUN, Z_LO), (0, 1, 0))
    t6, t7, t8 = Tap((X_GAS, Y_GP, 1300), (0, -1, 0)), Tap((X_GAS, Y_GP, 1100), (0, -1, 0)), Tap((X_GAS, -3310, Z_LO), (0, 0, 1))
    xt = X_GD - DX_FUEL                                 # the header turns toward the engine here
    ys = Inline((4367.6, Y_RUN, Z_LO), "YS-2-600", "Y-strainer NPS 2 Class 600", y_strainer(2, 600), FF[600][2], (0, 0, 1),
                tag="S-107, last screen before the engine, 0.25 mm mesh.", k=0.0)
    f3.run([(X_SV, Y_RUN, 1490.7), (X_SV, Y_RUN, Z_LO), (X_GAS, Y_RUN, Z_LO), (X_GAS, Y_GP, Z_LO), (X_GAS, Y_GP, Z_HEAD), (xt, Y_GP, Z_HEAD),
            (xt, Y_GJ - flange_len(2, 600) - GASKET / 2, Z_HEAD)],
           [ssov((X_SV, Y_RUN, 1258.3), 2, (0, 1, 0), "XV-102, safety shutoff valve 1. Held open by pilot gas, shut by springs about 65 ms after the breaker opens. It also trips on speed, on acceleration, and if the two ends of the low pressure shaft disagree."), t4, vent,
            cv((4996.6, Y_RUN, Z_LO), 2, (0, 0, 1), "FCV-106, gas metering valve. It sets engine power; Cv 28 trim, open about halfway at peak."),
            t5, ys, t6, t7, t8], end="weld")
    fj = frame((xt, Y_GJ - GASKET / 2, Z_HEAD), (0, 1, 0))
    weld_flange(s, fj, 2, 600, "40")
    face_studs(s, fj, 2, 600)
    f3.clamp((4740, Y_RUN, Z_LO), (1, 0, 0))
    f3.clamp((X_GAS, -3410, Z_LO), (0, 1, 0))
    for z in (1650, 2200):
        f3.clamp((X_GAS, Y_GP, z), (0, 0, 1), down=(1, 0, 0))
    f3.markers([((X_GAS, Y_GP, 1900), (0, 0, 1)), ((3700, Y_GP, Z_HEAD), (-1, 0, 0))])

    # ------------------------------------------------ vent and relief to the mast
    s.say("When the valves shut, the gas left between them is let out through a tall vent mast.")
    f5, f6, f7, f9 = line(s, "FG-105"), line(s, "FG-106"), line(s, "FG-107"), line(s, "FG-109")
    m5, m6 = Tap((*MAST, Z_LO), (0, 1, 0), 1), Tap((*MAST, 2043.2), (-1, 0, 0), 2)
    md = Tap((*MAST, 270), (1, 0, 0), 0.5)
    f7.run([(*MAST, 196), (*MAST, 2600)], [m5, m6, md, Red((*MAST, 2530), 4)], nps=6, start="socket")
    f7.run([(*MAST, 2600), (*MAST, C.VENT_TOP)], nps=4, end="socket")
    foot = fuse(blk(*MAST, 188, 200, 240, 16), *[Solid.extrude(polygon([(0, 0), (30, 0), (0, 90)]), Vector(0, 0, 8)).moved(
        Location(Plane((MAST[0] - sy * 4, MAST[1] + sy * 84.2, 196), x_dir=(0, sy, 0), z_dir=(sy, 0, 0)))) for sy in (-1, 1)])
    s.add("Vent mast foot", cut(foot, *[cyl(8.75, 60, at=(MAST[0] + dx, MAST[1] + dy, 150)) for dx, dy in M_BOLT]), mat="A36")
    bolts(s, 16, [Location((MAST[0] + dx, MAST[1] + dy, 196)) for dx, dy in M_BOLT], L=40, nut=False)
    root_valve(f7, md, (0, 0, 1), "Drain for rain water that gets into the mast.", fitting=False, reach=25)
    flap = fuse(rod(136, 3), box(-12, 12, 57, 80, 0, 3), cyl(4.5, 64, "x", (-32, 80, 1.5)))
    s.add("Vent mast rain flap", flap.moved(Location((*MAST, C.VENT_TOP)) * Location((0, 80, 1.5)) * Location((0, 0, 0), (-14, 0, 0)) * Location((0, -80, -1.5))), mat="304L",
          note=f"Blows open when gas is vented. The tip is {C.VENT_TOP / 1000:.1f} m up, almost 4 m above the engine room roof and 3 m clear of the stack platform.")
    top = C.VENT_TOP
    hinge = fuse(*[box(MAST[0] + sx * 27 - 3, MAST[0] + sx * 27 + 3, MAST[1] + 57.2, MAST[1] + 90, top - 50, top + 9) for sx in (-1, 1)],
                 box(MAST[0] - 30, MAST[0] + 30, MAST[1] + 57.2, MAST[1] + 62, top - 50, top - 20))
    s.add("Vent mast flap hinge", cut(hinge, box(MAST[0] - 60, MAST[0] + 60, MAST[1], MAST[1] + 71, top - 6, top + 60), cyl(4.7, 80, "x", (MAST[0] - 40, MAST[1] + 80, top + 1.5))),
          mat="304L")
    ycv = Y_RUN - 51 - 12 - 173.2
    f5.run([vent.branch, m5.end], [av((5295, ycv, Z_LO), 1, 600, (0, 0, 1), "XV-103, vent valve between the shutoff valves. Opens on a spring when power is lost.")], end="socket")
    psv_y = VES[1] - 360
    tp = vessel_tap(f9, (*VES, 1810), (0, 0, 1), (0, -1, 0), 1, 16)
    f9.run([tp.end, (VES[0], psv_y, 1810), (VES[0], psv_y, 1935)], start="socket", end="flange")
    face_studs(s, Location((VES[0], psv_y, 1935)), 1, 600)
    add_parts(s, "PSV-1-600", "Relief valve NPS 1 x 2", relief_valve(1, 600, 2), Location((VES[0], psv_y, 1935 + GASKET), (0, 0, -90)), note="PSV-101, set at 55 bar g. It protects the filter vessel in a fire.")
    zo = 1935 + GASKET + 105
    f6.run([(VES[0], psv_y - 114, zo), (VES[0], MAST[1], zo), m6.end], start="onto", end="socket")
    f6.clamp((4150, MAST[1], zo), (1, 0, 0))
    f6.markers([((4500, MAST[1], zo), (1, 0, 0))])

    # ------------------------------------------------ drains
    f8 = line(s, "FG-108")
    zd = 262.0
    dt = Tee((VES[0], -3790, zd), (1, 0, 0), 0.75)
    f8.run([(VES[0], VES[1], 304), (VES[0], VES[1], zd), (VES[0], -4500, zd)],
           [dt, SW((VES[0], -3900, zd), (1, 0, 0), tag="HV-105, drain hand valve."),
            av((VES[0], -4180, zd), 1, 600, (-1, 0, 0), "LV-104, opens for a second when the level switch sees liquid, then shuts before gas can follow.")], end="flange")
    tu = vessel_tap(f8, (*VES, 1010), (0, 0, 1), (math.cos(math.radians(45)), math.sin(math.radians(45)), 0), 0.75, 16)
    c45 = math.cos(math.radians(45))
    r2 = 400.0
    xu, yu = VES[0] + r2 * c45, VES[1] + r2 * c45
    f8.run([tu.end, (xu, yu, 1010), (xu, yu, zd), (xu, dt.branch[1], zd), dt.branch],
           [SW((xu, yu, 800), (c45, c45, 0), tag="HV-106, drain from the upper chamber.")], nps=0.75, start="socket", end="weld")

    # ------------------------------------------------ level gauge
    g = math.radians(135)
    ga = (math.cos(g), math.sin(g), 0)
    ends = [vessel_tap(f8, (*VES, z), (0, 0, 1), ga, 0.75, 16) for z in (470, 690)]
    rg = 203.2 + 27 + 58
    for e in ends:
        a_, b_ = V3(*e.end), V3(VES[0] + ga[0] * (rg - 30.15), VES[1] + ga[1] * (rg - 30.15), e.end[2])
        s.std("LG-stub", "Level gauge connection NPS 3/4", lambda n=(b_ - a_).length: tube(OD[0.75], OD[0.75] - 7.82, n), frame(tuple(a_), ga), mat="316L")
    add_parts(s, "LG-300", "Magnetic level gauge", level_gauge(300), Location((VES[0] + ga[0] * rg, VES[1] + ga[1] * rg, 430), (0, 0, 135)), finish={"flags": "red"}, note="LG-104, shows liquid in the bottom of the filter and signals the drain valve.")

    # ------------------------------------------------ supports
    zc3, zc2 = Z_HI - clamp_height(OD[3]), Z_LO - clamp_height(OD[2])
    yp = Y_RUN - 190.0
    p1 = post(4150, yp, Z_FLOOR, 2100, 80, 5.0, (160, 12)) + [arm((4150, yp + 39, zc3 - 30), (4150, Y_RUN + 80, zc3 - 30)), cap_plate(4150, yp, 2095)]
    zr = zo - clamp_height(OD[2])
    p1 += [arm((4150, yp - 39, zr - 30), (4150, MAST[1] - 70, zr - 30))]
    s.add("Gas pipe support, left post", fuse(*p1), mat="A500C")
    p2 = post(5000, yp, Z_FLOOR, 1800, 80, 5.0, (160, 12)) + [arm((5000, yp + 39, zc3 - 30), (5000, Y_RUN + 80, zc3 - 30)), cap_plate(5000, yp, 1795)]
    s.add("Gas pipe support, right post", fuse(*p2), mat="A500C")
    stand(s, "Gas pipe stand under the metering valve run", 4740, Y_RUN, zc2)
    stand(s, "Gas outlet pipe stand", X_GAS, -3410, zc2)
    elbow_leg(s, "Elbow support leg", (X_SV, Y_RUN, Z_LO), (-1, 0), Z_FLOOR, "Welded under the elbow. It carries the shutoff valve.")
    elbow_leg(s, "Riser support leg", (X_GAS, Y_GP, Z_LO), (0, -1), Z_FLOOR, "Welded under the elbow. It carries the gas riser.")
    # two posts carry the overhead gas and water pipes past the front of the module
    k2, k15 = clamp_height(OD[2]), clamp_height(OD[1.5])
    xa, ya, xb, zs = 4190.0, -2850.0, 5250.0, Z_HEAD - k15
    pa = post(xa, ya, Z_FLOOR, zs - 60, 80, 5.0, (130, 12)) + [arm((xa, ya - 40, zs - 30), (xa, Y_WP + 64, zs - 30))]
    pa += [arm((xa - 39, ya, z), (X_GAS + k2 + 6, ya, z), 60, 60) for z in (1650, 2200)] + [blk(X_GAS + k2 + 3, Y_GP + 12, z, 6, 150, 80) for z in (1650, 2200)]
    s.add("Overhead pipe post, left", fuse(*pa), mat="A500C", note="Holds the gas riser, and the water pipe that passes over the front of this module on its way to the engine.")
    pb = post(xb, Y_WP - 40, Z_FLOOR, zs - 8, 80, 5.0, (130, 12)) + [box(xb - 40, xb + 40, Y_WP - 82, Y_WP + 64, zs - 8, zs)]
    s.add("Overhead pipe post, right", fuse(*pb), mat="A500C")

    # ------------------------------------------------ instruments
    s.say("Gas gauges and transmitters go on a separate stand where they can be read.")
    q = rack(s, "Fuel gas", 3135, 3915, -2950, (1180, 1620),
             [("P1", 3220, 1, "tx"), ("D2", 3373, 1, "dp"), ("P6", 3220, 0, "tx"), ("D8", 3373, 0, "dp"), ("P7", 3482, 0, "tx")])
    add_parts(s, "JB-280", "Terminal box 280 x 480", junction_box(280, 480, 160, 7), Location((3726, -2926, 1140)), cover=("door",), note="Every signal from this module ends here. Field cables enter from below.")
    va = vessel_tap(f3, (*VES, 880), (0, 0, 1), (math.cos(math.radians(75)), math.sin(math.radians(75)), 0), 0.5, 16)
    vb = vessel_tap(f3, (*VES, 880), (0, 0, 1), (math.cos(math.radians(105)), math.sin(math.radians(105)), 0), 0.5, 16)
    vc = vessel_tap(f3, (*VES, 1790), (0, 0, 1), (0, 1, 0), 0.5, 16)
    a1, a2 = root_valve(f3, va, (0, 0, 1)), root_valve(f3, vb, (0, 0, 1))
    a3 = root_valve(f3, vc, (1, 0, 0))
    b4 = root_valve(f3, t4, (-1, 0, 0))
    b5 = root_valve(f3, t5, (0, 0, 1))
    b6, b7 = root_valve(f3, t6, (0, 0, 1)), root_valve(f3, t7, (0, 0, 1))
    g8 = root_valve(f3, t8, (1, 0, 0), "Root valve for the delivery pressure gauge.", fitting=False, reach=60)
    s.std("GA-1", "Gauge adaptor", gauge_adaptor, Location(g8), mat="316L", kind="buy")
    add_parts(s, "PG-100", "Pressure gauge, 100 mm dial", pressure_gauge(), Location((g8[0], g8[1], g8[2] + 28), (0, 0, 90)), note="Stainless case, half inch connection.")
    yb = -3012.0                                        # tubes rise behind the rack
    def up(key, start, zin, dy, via):
        e = q[key]
        tubing(s, f"Instrument tube to {key}", [start, *via, (e[0], yb - dy, via[-1][2]) if via else (e[0], yb - dy, start[2]), (e[0], yb - dy, e[2] - zin), (e[0], e[1], e[2] - zin), e])
    zin = 45.0
    # filter: inlet pressure and pressure drop, upper rail
    tubing(s, "Tube, gas supply pressure", [a1, (a1[0], -3150, 880), (3560, -3150, 880), (3560, yb - 40, 880), (3560, yb - 40, 1420), (q["P1"][0], yb - 40, 1420), (q["P1"][0], yb - 40, q["P1"][2] - zin), (q["P1"][0], q["P1"][1], q["P1"][2] - zin), q["P1"]], note="PIT-101.")
    tubing(s, "Tube, filter upstream", [a2, (a2[0], yb - 20, 880), (a2[0], yb - 20, q["D2H"][2] - zin), (q["D2H"][0], yb - 20, q["D2H"][2] - zin), (q["D2H"][0], q["D2H"][1], q["D2H"][2] - zin), q["D2H"]], note="PDT-102, high side.")
    tubing(s, "Tube, filter downstream", [a3, (a3[0], yb - 20, 1790), (a3[0], yb - 20, q["D2L"][2] - zin), (q["D2L"][0], yb - 20, q["D2L"][2] - zin), (q["D2L"][0], q["D2L"][1], q["D2L"][2] - zin), q["D2L"]], note="PDT-102, low side.")
    # valve run tubes come along the floor in a tray
    zt = 222.0
    lanes = {"P6": -3060.0, "D8H": -3080.0, "D8L": -3120.0, "P7": -3100.0}   # each new tube joins behind the others, so none cross
    drop_x = {"P6": 5440.0, "D8H": 4640.0, "D8L": 3930.0, "P7": 3985.0}
    drop_y = {"P6": -3385.0, "D8H": -3385.0, "D8L": -3240.0, "P7": -3170.0}
    names = {"P6": ("Tube, pressure between the shutoff valves", "PT-106."), "D8H": ("Tube, strainer upstream", "PDT-108, high side."), "D8L": ("Tube, strainer downstream", "PDT-108, low side."), "P7": ("Tube, gas delivery pressure", "PT-107.")}
    for k, st in (("P6", b4), ("D8H", b5), ("D8L", b6), ("P7", b7)):
        e, y, xd = q[k], lanes[k], drop_x[k]
        yd = drop_y[k]
        head = [st, (st[0], yd, st[2])] + ([(xd, yd, st[2])] if xd != st[0] else [])
        ybk = yb - {"P6": 0, "D8H": 20, "D8L": 0, "P7": 0}[k]
        tubing(s, names[k][0], head + [(xd, yd, zt), (xd, y, zt), (e[0], y, zt), (e[0], y, 300), (e[0], ybk, 340), (e[0], ybk, e[2] - zin), (e[0], e[1], e[2] - zin), e], note=names[k][1], r=30)
    tray = cut(box(3560, 5480, -3136, -3044, 200, 240), box(3500, 5600, -3133, -3047, 203, 300), *[box(x - 14, x + 14, -3140, -3130, 212, 300) for x in drop_x.values()])
    feet_ = [box(x - 20, x + 20, -3136, -3044, Z_FLOOR, 200) for x in (3620, 4500, 5380)]
    s.add("Tube tray", fuse(tray, *feet_), mat="304L", note="Protects the instrument tubes where they cross the floor.")
    s.add("Tube tray cover", box(3560, 5480, -3138, -3042, 240, 242), mat="304L", cover=True, explode=(0, 0, 150))
    signal_cables(s, "fuel gas", 3726, 280, 7, -2926 + 80, 1114, [(3373, 1620), (3220, 1620)], [(3482, 1180), (3373, 1180), (3220, 1180)], 3553)


def signal_cables(s, title, xj, wj, glands, y0, zg, upper, lower, x_up):
    """Cables from the box glands to the instrument heads on a rack. Listed nearest first, so they nest without crossing."""
    n = 0
    for row, spots in ((1, upper), (0, lower)):
        for j, (xh, z) in enumerate(spots):
            xg = xj - wj / 2 + wj / glands * (n + 0.5)
            zl, zh = zg - 60 - 13 * n, z + 103
            pts = [(xg, y0, zg), (xg, y0, zl)]
            if row:
                xv, zb_ = x_up + 9 * (1 - j), z - 150 - 13 * j
                pts += [(xv, y0, zl), (xv, y0, zb_), (xh + 55, y0, zb_), (xh + 55, y0, zh), (xh + 42.2, y0, zh)]
            else:
                pts += [(xh + 55, y0, zl), (xh + 55, y0, zh), (xh + 42.2, y0, zh)]
            n += 1
            cable(s, f"Signal cable {n}, {title}", pts, 6.0, r=11, note="Screened pair from the terminal box to the instrument.")


# ================================================================ NOx water module
WX0, WX1 = 5960.0, 8240.0
X_WAT = 6030.0                           # riser to the overhead run
Y_PAN, Z_UP, Z_DN = -2890.0, 1750.0, 1120.0   # front panel: pipe plane and the two rows
Z_PUMP = 440.0                           # pump and motor shaft height
XP, YA, YB = 6915.0, -3245.0, -3950.0    # pump centre in X, crankshaft Y of pump A (front) and B (rear)
X_MOT = 6500.0                           # motor shaft shoulder
WT = ((7640.0, 8160.0), (-4330.0, -3120.0), (760.0, 1960.0))   # break tank
WATER_LEVEL = (1000.0, 1830.0)


@cached
def water_tank(x, y, z):
    """Rectangular break tank with outside stiffeners, bolted lid and manway. Global coordinates."""
    (x0, x1), (y0, y1), (z0, z1) = x, y, z
    t = 4.0
    b = cut(box(x0, x1, y0, y1, z0, z1), box(x0 + t, x1 - t, y0 + t, y1 - t, z0 + t, z1 + 1))
    ribs = [cut(box(x0 - 30, x1 + 30, y0 - 30, y1 + 30, zc - 3, zc + 3), box(x0, x1, y0, y1, 0, 5000)) for zc in (z0 + 420, z0 + 830)]
    rim = cut(box(x0 - 30, x1 + 30, y0 - 30, y1 + 30, z1 - 6, z1), box(x0 + t, x1 - t, y0 + t, y1 - t, 0, 5000))
    holes_ = [cyl(28.0, 60, "y", (8110, y1 - 30, 850))] + [cyl(14, 60, "x", (x0 - 30, y_, 1880)) for y_ in (-3300, -3600, -3900)] + [cyl(28, 60, "x", (x0 - 30, -3750, 1880)),
              cyl(40, 60, "x", (x0 - 30, -3420, 930)), cyl(9.5, 60, "x", (x0 - 30, -3215, 900)), cyl(9.5, 60, "x", (x0 - 30, -3215, 1840)), cyl(28, 60, "y", (7900, y0 - 30, 1870)), cyl(13, 40, at=(7900, -4200, z0 - 20))]
    b = cut(fuse(b, *ribs, rim), *holes_)
    nb = [(xx, yy) for xx in np.linspace(x0 - 14, x1 + 14, 5) for yy in (y0 - 14, y1 + 14)] + [(xx, yy) for yy in np.linspace(y0 - 14, y1 + 14, 9)[1:-1] for xx in (x0 - 14, x1 + 14)]
    b = cut(b, *[cyl(4.5, 30, at=(xx, yy, z1 - 20)) for xx, yy in nb])
    lid = cut(box(x0 - 30, x1 + 30, y0 - 30, y1 + 30, z1, z1 + 4), *[cyl(4.5, 30, at=(xx, yy, z1 - 10)) for xx, yy in nb], cyl(200, 30, at=(7910, -3560, z1 - 10)), cyl(24, 30, at=(7910, -4100, z1 - 10)), cyl(24, 30, at=(7910, -3200, z1 - 10)))
    coam = tube(420, 412, 40).moved(Location((7910, -3560, z1 + 4)))
    coam = fuse(lid, coam, tube(480, 412, 6).moved(Location((7910, -3560, z1 + 38))))
    mh = [(7910 + 223 * math.cos(math.radians(a)), -3560 + 223 * math.sin(math.radians(a))) for a in range(0, 360, 45)]
    coam = cut(coam, *[cyl(4.5, 30, at=(xx, yy, z1 + 30)) for xx, yy in mh])
    cover = cut(fuse(rod(480, 6).moved(Location((7910, -3560, z1 + 44))), bar((7850, -3560, z1 + 84), (7970, -3560, z1 + 84), 6), *[cyl(6, 34, at=(xx, -3560, z1 + 50)) for xx in (7850, 7970)]),
                *[cyl(4.5, 30, at=(xx, yy, z1 + 30)) for xx, yy in mh])
    return [("shell", b, "316L"), ("lid", coam, "316L"), ("manway cover", cover, "316L")]


def tank_lid_bolts(x, y, z1):
    (x0, x1), (y0, y1) = x, y
    nb = [(xx, yy) for xx in np.linspace(x0 - 14, x1 + 14, 5) for yy in (y0 - 14, y1 + 14)] + [(xx, yy) for yy in np.linspace(y0 - 14, y1 + 14, 9)[1:-1] for xx in (x0 - 14, x1 + 14)]
    mh = [(7910 + 223 * math.cos(math.radians(a)), -3560 + 223 * math.sin(math.radians(a))) for a in range(0, 360, 45)]
    return [Location((xx, yy, z1 + 4)) for xx, yy in nb], [Location((xx, yy, z1 + 50)) for xx, yy in mh]


def water_pump(s, hand, yc, tag):
    """One motor and triplex pump on its own sub base. hand 1 has the plungers toward +Y."""
    ym = yc - hand * 110.0                              # motor and gear input shaft
    title = f"Water pump {tag}"
    zs = Z_PUMP - 160.0
    ya, yb = sorted((ym - hand * 175, yc + hand * 165))
    xa, xb, xg = 6092.0, 7135.0, X_MOT + 21
    pf = [(XP + sx * 170, yc + hand * sy) for sx in (-1, 1) for sy in (-205, 125)]
    mf = [(X_MOT - 245 + sx * 127, ym + sy * 127) for sx in (-1, 1) for sy in (-1, 1)]
    gf = [(xg + x, ym + sy * 102) for x in (21, 145) for sy in (-1, 1)]
    fr = fuse(*[channel(zs - Z_FLOOR, 50, 8, 6, xb - xa).moved(Location(Plane((xa if sy < 0 else xb, y, (zs + Z_FLOOR) / 2), x_dir=(0, -sy, 0), z_dir=(-sy, 0, 0)))) for sy, y in ((-1, ya), (1, yb))],
              *[box(x, x + 8, ya + 3, yb - 3, Z_FLOOR, zs) for x in (xa, 6600, xb - 8)], box(xa, xb, ya, yb, zs - 12, zs))
    fr = cut(fr, *[cyl(8, 60, at=(x, y, zs - 30)) for x, y in pf], *[cyl(6, 60, at=(x, y, zs - 30)) for x, y in mf], *[cyl(4, 60, at=(x, y, zs - 30)) for x, y in gf])
    s.add(f"{title} sub base", fr, mat="A36")
    add_parts(s, f"P-{tag}", title, triplex_pump(hand), Location((XP, yc, Z_PUMP)), kind="buy", mass=235, finish={"crankcase": "blue", "gear housing": "blue"},
              note="Triplex plunger pump, 82 L/min at 60 bar with a 4.45 to 1 gear in its side. One pump runs, the other stands ready.")
    bolts(s, 16, [Location((x, y, zs + 20)) for x, y in pf], L=35, nut=False)
    bolts(s, 12, [Location((x, y, zs + 16)) for x, y in mf], L=30, nut=False)
    bolts(s, 8, [Location((x, y, zs + 4)) for x, y in gf], L=16, nut=False)
    place_motor(s, 160, Location((X_MOT, ym, Z_PUMP)), "Water pump motor", "15 kW 1780 rpm", "MOT-160")
    add_parts(s, "CPL-95", "Jaw coupling 95 mm", coupling_set(42, 32, 95, 70, 46, 4), Location((X_MOT + 110, ym, Z_PUMP)))
    s.std("GRD-85", "Coupling guard", lambda: guard(85, 166, 160), Location((xg, ym, Z_PUMP)), mat="PANEL", kind="make", explode=(0, 0, 200))
    s.items["GRD-85"].finish, s.items["GRD-85"].cover = "yellow", True


def water_module(s):
    s = At(s, DX_WATER)
    s.say("Water module: this injects clean water into the flame to cut nitrogen oxides.")
    y1w = -2700.0                                       # this base reaches 40 mm further forward, under the strainer
    legs = [(7600.0, -3055.0), (8185.0, -3055.0), (7600.0, -4310.0), (8185.0, -4310.0)]
    base_frame(s, "Water module", WX0, WX1, Y_REAR, y1w, cross=(6130, 6400, 6500, 6860, 7130, 7560, 7900), pockets=(6650, 7385), clip_y=(-4150, -3585, -3000),
               drains=((6050, -4330),), lugs=[(6290.0, y1w - 42), (8165.0, y1w - 42), (6090.0, Y_REAR + 42), (8070.0, Y_REAR + 42)])
    (tx0, tx1), (ty0, ty1), (tz0, tz1) = WT

    # ------------------------------------------------ tank and its stand, which also carries the instruments
    fr = [q for x, y in legs for q in post(x, y, Z_FLOOR, 750 if y < -4000 else 2040, 60, 4.0, (90, 10.0))]
    fr += [arm((7600, y, 720), (8185, y, 720)) for y in (-3055, -4310, -3500, -3950)] + [arm((x, -4280, 720), (x, -3085, 720)) for x in (7600, 8185)] + [box(tx0, tx1, ty0, ty1, 750, 760)]
    rails = (1180.0, 1620.0)
    fr += [hss(40, 40, 3, 8185 - 7600 - 58).moved(Location((7629, -3045, z - 20), (0, 90, 0))) for z in rails]
    s.say("A small tank keeps the pumps supplied for seven minutes if the supply drops out.")
    add_parts(s, "T201", "Break tank T-201", water_tank(*WT), Location(), kind="make", note="About 520 litres between high and low level. It gives the pumps a steady head and keeps their pulses out of the supply.")
    lb, mb = tank_lid_bolts(WT[0], WT[1], tz1)
    bolts(s, 8, lb, grip=10, grade="A2-70")
    bolts(s, 8, mb, grip=12, grade="A2-70")

    # ------------------------------------------------ pumps
    s.say("Two plunger pumps, one running and one spare, lift the water to 60 bar.")
    water_pump(s, 1, YA, "A")
    water_pump(s, -1, YB, "B")
    y_a, y_b = YA + 355, YB - 355                       # fluid end ports
    zsu, zdi = Z_PUMP - 75, Z_PUMP + 85
    for y in (y_a, y_b):
        weld_flange(s, frame((XP + 270, y, zsu), (1, 0, 0)), 2, 150, "10S")
        weld_flange(s, frame((XP - 268.4, y, zdi), (-1, 0, 0)), 1, 600, "80")

    # ------------------------------------------------ suction
    n2 = line(s, "NW-202")
    xt, ff = 7515.0, 320.0
    st = Tee((xt, Y_PAN, zsu), (0, -1, 0))
    xs = xt + 64 + flange_len(2, 150) + GASKET + ff / 2
    va = XP + 270 + GASKET + FF[150][2] / 2
    n2.run([(8110, ty1, 850), (8110, Y_PAN, 850), (8110, Y_PAN, zsu), (va - 89, Y_PAN, zsu)],
           [bv((8110, Y_PAN, 607.5), 2, 150, (0, 1, 0), "HV-202, tank outlet valve."),
            Inline((xs, Y_PAN, zsu), "DS-2-150", "Duplex suction strainer NPS 2", duplex(2, 150, ff, 130, 130, 125), ff, (0, 0, 1), explode=DUPLEX_UP,
                   tag="S-202. One basket works while the other is cleaned; the lever swaps them without stopping the pump.", k=2.0),
            st, bv((va, Y_PAN, zsu), 2, 150, (0, 1, 0), "HV-203A, pump A suction valve.", mates=(True, False))], start="socket", end="weld")
    n2.run([st.branch, (xt, y_b, zsu), (va - 89, y_b, zsu)], [bv((va, y_b, zsu), 2, 150, (0, -1, 0), "HV-203B, pump B suction valve.", mates=(True, False))], end="weld")
    for y in (y_a, y_b):
        face_studs(s, frame((XP + 270, y, zsu), (1, 0, 0)), 2, 150)
    for y in (-3330, -3990):
        n2.clamp((xt, y, zsu), (0, 1, 0))
        stand(s, "Suction pipe stand", xt, y, zsu - clamp_height(OD[2]), 60)
    n2.markers([((xt, -3700, zsu), (0, -1, 0))])

    # ------------------------------------------------ discharge risers and header
    n3 = line(s, "NW-203")
    xr, xv = 6480.0, 6620.0
    ya, yb = -3080.0, -4120.0
    top = Tee((xr, ya, Z_UP), (0, 0, -1))
    rt = Tap((xr, -3340, Z_UP), (0, 0, 1))
    tr = {}
    for y0, y1, tag, sgn in ((y_a, ya, "A", 1), (y_b, yb, "B", -1)):
        tp = Tee((xr, y1, 640), (1, 0, 0))
        fits = [tp, ck((xr, y1, 861), 1, 600, (0, sgn, 0), f"CV-204{tag}, check valve. Stops the running pump from driving water back through the idle one."),
                bv((xr, y1, 1333), 1, 600, (-1, 0, 0), f"HV-204{tag}, pump discharge valve.")]
        pts = [(XP - 268.4, y0, zdi), (xr, y0, zdi), (xr, y1, zdi)]
        if tag == "A":
            n3.run(pts + [(xr, y1, Z_UP - 38)], fits, start="onto")
        else:
            n3.run(pts + [(xr, y1, Z_UP), (xr, Y_PAN - 38, Z_UP)], fits + [top, rt], start="onto")
        tr[tag] = tp
    n3.clamp((xr, ya, 1097), (0, 0, 1), down=(0, 1, 0))
    n3.clamp((xr, yb, Z_DN), (0, 0, 1), down=(0, -1, 0))
    n3.clamp((xr, -3600, Z_UP), (0, 1, 0))
    n3.markers([((xr, -3800, Z_UP), (0, 1, 0))])

    # ------------------------------------------------ front panel
    s.say("Filter, flow meter and valves sit on a front panel at a height you can reach.")
    x_c, x_red = 7710.0, 6400.0 - 105.0 - flange_len(1, 600) - GASKET - 32.0
    p1, p2, p6 = Tap((6600, Y_PAN, Z_UP), (0, -1, 0)), Tap((7095, Y_PAN, Z_UP), (0, -1, 0)), Tap((6770, Y_PAN, Z_DN), (0, -1, 0))
    dr = Tap((7283, Y_PAN, Z_DN), (0, 0, -1))
    n3.run([(xr + 38, Y_PAN, Z_UP), (x_c, Y_PAN, Z_UP), (x_c, Y_PAN, Z_DN), (x_red - 32, Y_PAN, Z_DN)],
           [p1, Inline((6855.2, Y_PAN, Z_UP), "WF-1-600", "Water filter F-204, 20 micron", bowl_filter(1, 600, 300, 330), 300, (0, 0, 1), explode=BOWL_DOWN, tag="Last filter before the fuel nozzles, 20 micron absolute.", k=8.0, finish={"clogging indicator": "red"}),
            p2, Inline((7388.2, Y_PAN, Z_UP), "WM-1-600", "Coriolis water flow meter NPS 1", coriolis_meter(1, 600, 406), 406, (0, 0, 1), tag="FT-205, measures mass flow directly and needs no straight pipe.", k=6.0),
            av((7486.8, Y_PAN, Z_DN), 1, 600, (0, 0, 1), "XV-206, water shutoff valve 1. Spring closed."), dr,
            av((7080, Y_PAN, Z_DN), 1, 600, (0, 0, 1), "XV-207, water shutoff valve 2. Spring closed."), p6,
            cv((6400, Y_PAN, Z_DN), 1, (0, 0, 1), "FCV-208, water metering valve, Cv 4. Keeps water in step with fuel."),
            Red((x_red, Y_PAN, Z_DN), 1.5)], start="weld", end="weld")
    cross = Tee((xr, Y_PAN, Z_UP), (0, -1, 0))
    cross.nps = 1
    cross.size(n3)
    cross.place(n3, frame((xr, Y_PAN, Z_UP), (1, 0, 0)))
    for x, z in ((6700, Z_DN), (6545, Z_UP)):
        n3.clamp((x, Y_PAN, z), (1, 0, 0))
    n3.clamp((x_c, Y_PAN, 1400), (0, 0, 1), down=(0, -1, 0))
    n3.markers([((6858, Y_PAN, Z_DN), (-1, 0, 0))])
    n4 = line(s, "NW-204")
    dw = Tap((6127, Y_PAN, Z_DN), (0, 0, -1))
    xj = X_WAT - 57.15 - flange_len(1.5, 600)           # flange at the top of the riser, where the module ends
    n4.run([(x_red - 32, Y_PAN, Z_DN), (X_WAT, Y_PAN, Z_DN), (X_WAT, Y_WP, Z_DN), (X_WAT, Y_WP, Z_HEAD), (xj, Y_WP, Z_HEAD)], [dw], end="flange")
    face_studs(s, frame((xj, Y_WP, Z_HEAD), (-1, 0, 0)), 1.5, 600)
    for z in (1400, 2150):
        n4.clamp((X_WAT, Y_WP, z), (0, 0, 1), down=(0, -1, 0))
    n4.markers([((X_WAT, Y_WP, 1800), (0, 0, 1))])
    drain(s, n4, dw, (0, 1, 0), "HV-211, drain at the foot of the riser, opened before a freeze.")

    # ------------------------------------------------ recirculation and relief back to the tank
    n5 = line(s, "NW-205")
    fl = flange_len(1, 600) + GASKET
    xpc = xr - 38 - 12 - fl - 105
    xe = xpc - 105 - fl
    n3.run([(xr - 38, Y_PAN, Z_UP), (xe, Y_PAN, Z_UP)],
           [Inline((xpc, Y_PAN, Z_UP), "PCV-1-600", "Back pressure regulator NPS 1 Class 600", regulator(1, 600), 210, (0, 0, 1),
                   tag="PCV-209. The pump always moves the same amount; this valve sends what the engine does not need back to the tank.", k=0.0, finish={"spring housing": "blue"})], end="weld")
    n5.run([(xe, Y_PAN, Z_UP), (6040, Y_PAN, Z_UP), (6040, -3600, Z_UP), (6040, -3600, 1880), (tx0, -3600, 1880)], [], start="weld", end="socket")
    for tag, y1, sgn in (("A", ya, -1), ("B", yb, 1)):
        zi = 750.0
        n3.run([tr[tag].branch, (xv, y1, 640), (xv, y1, zi)], [], end="flange")
        face_studs(s, Location((xv, y1, zi)), 1, 600)
        add_parts(s, "PSV-1-600W", "Relief valve NPS 1 x 1, water", relief_valve(1, 600, 1), Location((xv, y1, zi + GASKET), (0, 0, -90 if sgn < 0 else 90)), note="PSV-203, set at 75 bar g. Passes the full pump flow.")
        yo, yt = y1 + sgn * 114, (-3300.0 if tag == "A" else -3900.0)
        n5.run([(xv, yo, zi + GASKET + 105), (xv, yt, zi + GASKET + 105), (xv, yt, 1880), (tx0, yt, 1880)], [], start="onto", end="socket")
    n5.clamp((6400, -3600, 1880), (1, 0, 0))
    n5.markers([((6900, -3600, 1880), (1, 0, 0))])

    # ------------------------------------------------ supply, overflow and drain
    n1 = line(s, "NW-201")
    y1 = -4270.8
    y2 = y1 + 178 + GASKET
    xw, zw = 7440.0, 560.0                              # low enough for the site pipe to pass under the electrical drop rack
    n1.run([(xw, -4500, zw), (xw, y1 + 89, zw)], [bv((xw, y1, zw), 2, 150, (0, 0, 1), "HV-201, supply valve.", mates=(True, False), reverse=True)], start="flange", end="weld")
    face_studs(s, frame((xw, y1 + 89, zw), (0, 1, 0)), 2, 150)
    n1.run([(xw, y2 - 89, zw), (xw, -3750, zw), (xw, -3750, 1880), (tx0, -3750, 1880)],
           [av((xw, y2, zw), 2, 150, (0, 0, 1), "LV-201, fills the tank on a level signal.", mates=(False, True))], start="weld", end="socket")
    n1.clamp((xw, -3870, zw), (0, 1, 0))
    stand(s, "Supply pipe stand", xw, -3870, zw - clamp_height(OD[2]), 60)
    n1.markers([((xw, -3750, 1200), (0, 0, 1))])
    n6 = line(s, "NW-206")
    od_ = Tap((7900, -4406, 450), (0, 1, 0), 1)
    n6.run([(7900, ty0, 1870), (7900, -4406, 1870), (7900, -4406, 340), (7900, -4500, 340)], [od_], start="socket", end="socket", r=60)
    s.std("OVF-1", "Overflow screen", lambda: cut(tube(66, 60.4, 24), *[cyl(3, 80, "x", (-40, 0, z)) for z in (8, 16)]), frame((7900, -4490, 340), (0, -1, 0)), mat="316L", note="Open end over the site drain, so a full tank is seen.")
    n6.run([(7900, -4200, tz0), (7900, -4200, 450), od_.end], [SW((7900, -4200, 600), (-1, 0, 0), tag="HV-210, tank drain.")], nps=1, start="socket", end="socket")

    # ------------------------------------------------ tank fittings
    hz = 930.0
    heater = [("flange", cut(fuse(cyl(75, 14, "x", (tx0 - 74, -3420, hz)), cyl(44.45, 60, "x", (tx0 - 60, -3420, hz))), cyl(40.5, 62, "x", (tx0 - 60, -3420, hz))), "316L"),
              ("terminal head", fuse(cyl(75, 14, "x", (tx0 - 88, -3420, hz)), cyl(56, 74, "x", (tx0 - 162, -3420, hz)), cyl(12, 20, "z", (tx0 - 130, -3420, hz - 72))), "A356"),
              ("elements", group([bent([(tx0 - 60, -3420 + dy, hz + 18), (tx0 + 380, -3420 + dy, hz + 18), (tx0 + 380, -3420 + dy, hz - 18), (tx0 - 60, -3420 + dy, hz - 18)], 9, 0, 17.9) for dy in (-18, 0, 18)]), "IN625")]
    add_parts(s, "EH-201", "Tank heater 3 kW", heater, Location(), note="EH-201, keeps the tank above 5 C. All water pipe is heat traced at 15 W/m and insulated; the lagging is left off this model so the pipe can be seen.")
    xg = tx0 - 88.0
    for z in (900, 1840):
        s.std("LG-stub2", "Level gauge connection NPS 3/4", lambda: tube(OD[0.75], OD[0.75] - 7.82, 88 - 30.15), frame((xg + 30.15, -3215, z), (1, 0, 0)), mat="316L")
    add_parts(s, "LG-1020", "Magnetic level gauge", level_gauge(1020), Location((xg, -3215, 860), (0, 0, 90)), finish={"flags": "red"}, note="LG-201, tank level.")
    s.std("TNK-N2", "Tank top nozzle 2 inch", lambda: cut(fuse(tube(60.3, 48, 60), tube(110, 48, 8).moved(Location((0, 0, 52)))), rod(47.9, 70)), [Location((7910, -4100, tz1 + 4)), Location((7910, -3200, tz1 + 4))], mat="316L", kind="make")
    br = fuse(rod(110, 8), rod(50, 40), rod(120, 90).moved(Location((0, 0, 40))), Solid.make_cone(66, 20, 26).moved(Location((0, 0, 130))))
    s.add("Tank breather filter", br, Location((7910, -4100, tz1 + 64)), mat="304L", kind="buy", note="Lets air in and out as the level moves and keeps dust out.")
    lt = [("flange", rod(110, 8), "316L"), ("probe", rod(12, 1080).moved(Location((0, 0, -1080))), "316L"), ("housing", fuse(rod(40, 40).moved(Location((0, 0, 8))), cyl(46, 104, "y", (0, -52, 88))), "A356"), ("window", cyl(33, 4, "y", (0, 52, 88)), "GLASS")]
    add_parts(s, "LT-201", "Guided radar level transmitter", lt, Location((7910, -3200, tz1 + 64)), note="LT-201, runs the fill valve and stops the pumps at low level.")

    # ------------------------------------------------ supports: one welded frame for tank, panel and instruments
    pk = clamp_height(OD[1])
    yr = -3005.0                                        # panel rails stand 85 mm behind the pipes, clear of the flanges
    zu, zl = Z_UP - pk - 30, Z_DN - pk - 30
    fr += [arm((6010, yr, z), (7600, yr, z)) for z in (zl, zu)] + post(6130, yr, Z_FLOOR, 2220, 60, 4.0, (100, 10.0)) + [cap_plate(6130, yr, 2215, 60)]
    fr += [arm((x, yr + 29, z + 10), (x, Y_PAN + 45, z + 10), 40, 40, 4) for x, z in ((6190, zl), (6700, zl), (6545, zu))]
    fr += [box(xr - 50, xr + 50, ya + pk, yr - 29, zl - 30, zl + 47)]
    fr += [arm((7600, -3026, 1400), (7600, Y_PAN - pk - 6, 1400), 40, 40, 4), box(7575, x_c + 48, Y_PAN - pk - 6, Y_PAN - pk, 1370, 1430)]
    k15 = clamp_height(OD[1.5])
    fr += [arm((6110, yr + 29, z), (6110, Y_WP - k15 - 6, z), 40, 40, 4) for z in (1400, 2150)] + [box(X_WAT - 64, 6134, Y_WP - k15 - 6, Y_WP - k15, z - 40, z + 40) for z in (1400, 2150)]
    spots = spots_on(-3025.0, 1, rails, [("D4", 7788, 1, "dp"), ("P6", 7788, 0, "tx")])
    s.add("Water panel frame and tank stand", cut(fuse(*fr), *rail_holes(spots), cyl(18, 60, at=(7900, -4200, 720))), mat="A500C", note="One welded frame holds the tank, the front panel and the instruments.")
    pb = post(6390, yb - pk - 30, Z_FLOOR, 1200, 60, 4.0, (100, 10.0)) + [arm((6419, yb - pk - 30, Z_DN), (6535, yb - pk - 30, Z_DN)), cap_plate(6390, yb - pk - 30, 1195, 60)]
    s.add("Riser support, pump B", fuse(*pb), mat="A500C")
    pc = post(6400, -3600, Z_FLOOR, 1880 - pk - 6, 60, 4.0, (100, 10.0)) + [blk(6400, -3600, 1880 - pk - 3, 100, 60, 6), arm((6429, -3600, Z_UP - pk - 30), (6530, -3600, Z_UP - pk - 30))]
    s.add("Header support post", fuse(*pc), mat="A500C")

    # ------------------------------------------------ instruments
    q = instruments(s, spots)
    add_parts(s, "JB-280", "Terminal box 280 x 480", junction_box(280, 480, 160, 7), Location((7999, -3021, 1140)), cover=("door",), note="Every signal from this module ends here. Field cables enter from below.")
    a1, a2, a6 = root_valve(n3, p1, (0, 0, 1)), root_valve(n3, p2, (0, 0, 1)), root_valve(n3, p6, (0, 0, 1))
    yk, yt = a1[1] - 24, q["D4H"][1]
    tubing(s, "Tube, water filter upstream", [a1, (a1[0], yk, Z_UP), (a1[0], yk, 1492), (a1[0], yt, 1492), (q["D4H"][0], yt, 1492), q["D4H"]], note="PDT-204, high side.", r=24)
    tubing(s, "Tube, water filter downstream", [a2, (a2[0], yk, Z_UP), (a2[0], yk, 1462), (a2[0], yt, 1462), (q["D4L"][0], yt, 1462), q["D4L"]], note="PDT-204, low side.", r=24)
    tubing(s, "Tube, water delivery pressure", [a6, (a6[0], yk, Z_DN), (a6[0], yk, 985), (a6[0], yt, 985), (q["P6"][0], yt, 985), q["P6"]], note="PT-206.", r=24)
    signal_cables(s, "water", 7999, 280, 7, -3021 + 80, 1114, [(7788, 1620)], [(7788, 1180)], 7842)
    g = root_valve(n3, rt, (-1, 0, 0), "Root valve for the pump pressure gauge.", fitting=False, reach=40)
    s.std("GA-1", "Gauge adaptor", gauge_adaptor, Location(g), mat="316L", kind="buy")
    add_parts(s, "PG-100", "Pressure gauge, 100 mm dial", pressure_gauge(), Location((g[0], g[1], g[2] + 28), (0, 0, 90)), note="Stainless case, half inch connection.")
    e = root_valve(n3, dr, (0, 1, 0), "Drain between the two shutoff valves.", fitting=False, reach=25)


def drain(s, ln, tap, up, note):
    """Plugged drain valve on a low point."""
    q = frame(root_valve(ln, tap, up, note, fitting=False, reach=25), tap.d)
    s.std("PLUG-0.5", "Pipe plug NPS 1/2", lambda: fuse(rod(OD[0.5], 14), hexp(24, 12).moved(Location((0, 0, 14)))), q, mat="316L", kind="buy")


def gauge_adaptor():
    return cut(fuse(rod(OD[0.5], 12), _hex(27, 16).moved(Location((0, 0, 12)))), rod(8, 60).moved(Location((0, 0, -1))))


# ================================================================ engine oil and hydraulic start module
OX0, OX1 = -260.0, 2520.0
RIM_OIL = 292.0                          # high enough for the pan to hold a full engine oil tank
OT = ((500.0, 890.0), (-4350.0, -3200.0), (700.0, 2000.0))      # engine oil tank
ST = ((1000.0, 2490.0), (-3800.0, -3050.0), (1150.0, 1650.0))   # start oil tank, over the pump
OIL_LEVEL = (1500.0, 1852.0)             # low and normal
START_LEVEL = 1590.0
AX = (-3400.0, 540.0)                    # start pump and motor shaft line, Y and Z
X_PF, X_MF = 1350.0, 1640.0              # pump mounting face, motor shoulder
X_EXIT = {"EO-301": 2099.0, "EO-302": 2192.5, "HS-401": 2286.0, "HS-402": 2380.0}
COOL = (700.0, 1120.0, 130.0, 80.0, 340.0, 530.0, 2)            # engine oil cooler: core width, height, thickness, header, depth, fan, fans
COOL_AT = (107.0, -3760.0, 960.0)        # middle of the front face, bottom
Y_FRONT = -2940.0                        # pipes along the front of the module
AUX_AT = (100.0, -3590.0, 290.0)         # auxiliary oil pump: shaft, 60 mm before the middle of the scavenge stage
AUX_BOLTS = [(x, -3590.0 + sy * 78) for x in (-172.0, 316.0) for sy in (-1, 1)]


@cached
def box_tank(x, y, z, t, ribs, bores, lid_holes, mat):
    """Welded rectangular tank with outside ribs. bores: (centre, axis, radius) through the walls. Global coordinates."""
    (x0, x1), (y0, y1), (z0, z1) = x, y, z
    b = cut(box(x0, x1, y0, y1, z0, z1), box(x0 + t, x1 - t, y0 + t, y1 - t, z0 + t, z1 - t))
    rb = [cut(box(x0 - 30, x1 + 30, y0 - 30, y1 + 30, zc - 3, zc + 3), box(x0, x1, y0, y1, 0, 5000)) for zc in ribs]
    tools = []
    for (cx, cy_, cz), ax, r in bores:
        d = 40.0
        at_ = {"x": (cx - d, cy_, cz), "y": (cx, cy_ - d, cz), "z": (cx, cy_, cz - d)}[ax]
        tools.append(cyl(r, 2 * d, ax, at_))
    return [("shell", cut(fuse(b, *rb), *tools), mat)]


def hatch(s, x, y, z, r, title, mat="316L", axis=(0, 0, 1), note=""):
    """Bolted round cover on a tank wall."""
    q = frame((x, y, z), axis)
    n = 8 if r < 160 else 12
    ring = circle(n, r + 14, axis=(0, 0, 1), ref=(1, 0, 0), start=180 / n)
    s.add(f"{title} ring", cut(tube(2 * r + 60, 2 * r, 12), *[cyl(4, 14, at=(c.position.X, c.position.Y, -1)) for c in ring]), q, mat=mat, note="Welded to the tank.")
    s.add(f"{title} cover", cut(fuse(rod(2 * r + 60, 6), bar((-50, 0, 34), (50, 0, 34), 5), *[cyl(5, 32, at=(sx * 50, 0, 4)) for sx in (-1, 1)]), *[cyl(4.5, 14, at=(c.position.X, c.position.Y, -1)) for c in ring]), q * Location((0, 0, 12)),
          mat=mat, note=note)
    bolts(s, 8, [q * c * Location((0, 0, 18)) for c in ring], L=16, nut=False, grade="A2-70")


def oil_module(s):
    s = At(s, DX_OIL)
    s.say("Oil and start module: two separate oil systems share one base.")
    base_frame(s, "Oil and start module", OX0, OX1, Y_REAR, Y_EDGE, cross=(-60, 260, 530, 1000, 1330, 1620, 2000, 2290), pockets=(750, 1810), clip_x=(130, 1280, 2455),
               bolt_down=[(x, y, 12) for x, y in AUX_BOLTS], rim_z=RIM_OIL, drains=((-170, -4330),), lugs=[(-185.0, Y_EDGE - 42), (2440.0, Y_EDGE - 42), (-185.0, Y_REAR + 42), (2440.0, Y_REAR + 42)])
    (tx0, tx1), (ty0, ty1), (tz0, tz1) = OT
    (hx0, hx1), (hy0, hy1), (hz0, hz1) = ST
    e1, e2 = line(s, "EO-301"), line(s, "EO-302")
    h1, h2, h3 = line(s, "HS-401"), line(s, "HS-402"), line(s, "HS-403")
    yf = Y_FRONT

    # ------------------------------------------------ engine oil tank
    s.say("Engine oil: a 500 litre tank sits higher than the engine pump, so the pump never has to suck.")
    pot = (695.0, -3455.0)
    dem = (695.0, -4080.0)
    xo, zo = 690.0, 775.0
    bores = (((xo, ty1, zo), "y", 27.4), ((tx0, -3700, 760), "x", 13.0), ((845, ty1, 960), "y", 9.5), ((845, ty1, 1860), "y", 9.5), ((718, ty1, 1250), "y", 40.5), ((*pot, tz1), "z", 57.2), ((*dem, tz1), "z", 60.0), ((695, -3780, tz1), "z", 110.0),
             ((590, -4260, tz1), "z", 24.0), ((800, -4260, tz1), "z", 12.0), ((695, -4100, tz0), "z", 13.0))
    add_parts(s, "T301", "Engine oil tank T-301", box_tank(*OT, 4.0, (1130.0, 1560.0), bores, (), "316L"), Location(), kind="make",
              note="Synthetic oil, MIL-PRF-23699. Holds 500 litres at normal level, more than six minutes of flow, so air bubbles have time to rise out.")
    s.add("Engine oil tank baffle", box(tx0 + 4, tx1 - 4, -3860, -3856, tz0 + 60, 1650), mat="316L", note="Makes the returning oil go the long way round to the outlet.")
    leg = [q for x in (530.0, 860.0) for y in (-4320.0, -3230.0) for q in post(x, y, Z_FLOOR, 690, 60, 4.0, (90, 10.0))]
    ring = [arm((530, y, 660), (860, y, 660)) for y in (-4320, -3230, -3780)] + [arm((x, -4291, 660), (x, -3259, 660)) for x in (530, 860)] + [cut(box(tx0, tx1, ty0, ty1, 690, 700), cyl(18, 40, at=(695, -4100, 680)))]
    s.add("Engine oil tank stand", fuse(*leg, *ring), mat="A500C")
    hatch(s, 695, -3780, tz1, 110, "Oil tank hand hole", note="For cleaning and looking inside.")

    # de-aerator, demister and vent
    pr = 136.5
    nozzle = cyl(OD[2] / 2, 400, "x", (520, pot[1] - 95, 2200))
    body = fuse(tube(2 * pr, 2 * pr - 8, 340).moved(Location((*pot, tz1))), rod(2 * pr, 5).moved(Location((*pot, tz1 + 335))), cut(nozzle, cyl(pr - 4, 500, at=(*pot, tz1 - 50)), box(pot[0], 1200, -4000, -3000, 2000, 2500)))
    body = cut(body, cyl(27.4, 180, "x", (510, pot[1] - 95, 2200)))
    s.add("Oil de-aerator", body, mat="316L", note="Scavenge oil comes back full of air. It enters sideways and spins; the oil runs down the wall and the air leaves through the middle.")
    s.add("Oil de-aerator centre tube", tube(114.3, 108, 210).moved(Location((*pot, tz1 - 60))), mat="316L")
    s.add("Oil mist eliminator", cut(fuse(rod(219, 330).moved(Location((*dem, tz1))), rod(260, 14).moved(Location((*dem, tz1 + 330)))), rod(209, 324).moved(Location((*dem, tz1 + 3))), cyl(60, 20, at=(*dem, tz1 - 5)), cyl(27.4, 40, at=(*dem, tz1 + 310))), mat="316L",
          note="Catches oil mist before the air goes outside and lets it drip back.")
    s.add("Mist eliminator cartridge", tube(170, 90, 280).moved(Location((*dem, tz1 + 3))), mat="FILTER", kind="buy")
    e3 = line(s, "EO-303")
    zt = tz1 + 344
    e3.run([(*dem, zt), (*dem, 2470), (dem[0], -4380, 2470)], [], start="socket", end="socket")
    fa = fuse(Solid.make_cone(32, 62, 20).moved(frame((dem[0], -4380, 2470), (0, -1, 0))), cyl(62, 40, "y", (dem[0], -4440, 2470)), cyl(44, 24, "y", (dem[0], -4462, 2470)))
    s.add("Vent flame arrester", fa, mat="A356", kind="buy", note="Stops a flame outside from travelling back into the tank.")
    e4 = line(s, "EO-304")
    e4.run([(695, -4100, tz0), (695, -4100, 330), (695, -4500, 330)], [SW((695, -4260, 330), (1, 0, 0), tag="HV-304, tank drain and fill.")], start="socket", end="flange")

    # ------------------------------------------------ supply to the engine
    s.say("The oil to the engine passes a strainer with two baskets, so one can be cleaned while running.")
    bvx = xo + 140 + flange_len(2, 150) + GASKET + 89
    dsx = bvx + 89 + GASKET + 160
    xs = X_EXIT["EO-301"]
    t1, t2, tb = Tap((xo, -2960, 640), (0, -1, 0)), Tap((1500, -2960, 480), (0, -1, 0)), Tap((1870, -2960, 480), (0, 0, -1), 1)
    e1.run([(xo, ty1, zo), (xo, -2960, zo), (xo, -2960, 480), (xs, -2960, 480), (xs, Y_JOINT - flange_len(2, 150) - GASKET / 2, 480)],
           [t1, bv((bvx, -2960, 480), 2, 150, (0, 0, 1), "HV-301, tank outlet valve, locked open with a switch.", mates=(True, False), gap=(0, GASKET), reverse=True),
            Inline((dsx, -2960, 480), "DS-2-150", "Duplex suction strainer NPS 2", duplex(2, 150, 320.0, 130, 130, 125), 320, (0, 0, 1), explode=DUPLEX_UP, tag="S-301 in the oil supply, 75 micron.", k=2.0, mates=(False, True)), t2,
            ck((1526 + flange_len(2, 150) + GASKET + 89, -2960, 480), 2, 150, (0, 0, 1), "CV-303, check valve. When the auxiliary pump runs it stops the oil going back to the tank."), tb],
           start="socket", end="weld")
    face_studs(s, frame((bvx + 89, -2960, 480), (1, 0, 0)), 2, 150)
    weld_flange(s, frame((xs, Y_JOINT - GASKET / 2, 480), (0, 1, 0)), 2, 150, "10S")
    face_studs(s, frame((xs, Y_JOINT - GASKET / 2, 480), (0, 1, 0)), 2, 150)
    for x in (798, 1965):
        e1.clamp((x, -2960, 480), (1, 0, 0))
        stand(s, "Oil supply pipe stand", x, -2960, 480 - clamp_height(OD[2]), 60)

    # ------------------------------------------------ scavenge return
    s.say("Hot oil coming back is checked for metal chips, filtered, cooled and freed of air.")
    xs = X_EXIT["EO-302"]
    zj2 = 600.0
    xi, xf = 200.0, 570.0                               # cooler inlet, filter
    t3, t4, t10 = Tap((1042, yf, 1000), (0, -1, 0)), Tap((xi, -3044, 1000), (1, 0, 0)), Tap((xi, -3458, 1000), (-1, 0, 0))
    tc, td = Tap((xi, -3064, 1000), (0, 0, -1), 1), Tap((xi, -3440, 1000), (0, 0, -1), 1)
    cv_ = ck((xi, -3097 - flange_len(2, 150) - GASKET - 89, 1000), 2, 150, (0, 0, 1), "CV-304, check valve. Oil from the engine passes it freely; when the auxiliary pump draws the engine empty it stops oil coming back from the cooler.")
    ck_ = Inline((1250, yf, 1000), "CD-2-150", "Chip detector housing NPS 2", chip_detector(2, 150, 170), 170, (0, 0, 1), tag="XE-302, master chip detector. A magnet catches steel flakes from a failing bearing and raises an alarm; the plug can be drawn while running.", k=1.0)
    fl = Inline((xf, yf, 1000), "DF-2-150", "Duplex oil filter NPS 2", duplex(2, 150, 360.0, 150, 160, 330), 360, (0, 0, 1), explode=DUPLEX_UP, tag="F-302, scavenge filter, 10 micron. Two bowls, one in use.", k=6.0)
    w_, h_, t_, hd_, dep_, fan_, nf = COOL
    cx, cy_, cz = COOL_AT
    yn = cy_ + flange_len(2, 150)                       # flange faces on the header tanks
    e2.run([(xs, yf, zj2 + GASKET / 2 + flange_len(2, 150)), (xs, yf, 1000), (xi, yf, 1000), (xi, yn, 1000)], [ck_, t3, fl, t4, tc, cv_, td, t10], start="weld", end="onto")
    weld_flange(s, frame((xs, yf, zj2 + GASKET / 2), (0, 0, -1)), 2, 150, "10S")
    face_studs(s, frame((xs, yf, zj2 + GASKET / 2), (0, 0, -1)), 2, 150)
    add_parts(s, "E301", "Engine oil cooler E-301", upright_cooler(*COOL), Location(COOL_AT), finish={"core": "castiron"},
              note="Takes 100 kW out of the engine oil. Oil goes in at the bottom and leaves at the top, so the air in it moves on to the de-aerator. No cooling water is needed.")
    add_parts(s, "FAN-530", "Cooler fan 530 mm, 1.5 kW", fan_unit(fan_, 180, 230), [Location((cx, cy_ - dep_, cz + hd_ + h_ * (i + 0.5) / nf)) for i in range(nf)],
              finish={"fan": "black", "fan motor": "blue"}, explode=(0, -350, 0), note="Two fans pull air through the core from the front and blow it out at the back. Each has its own half of the shroud, so one can be changed while the other runs.")
    zt2 = cz + 1.5 * hd_ + h_                           # top header
    for x, z in ((xi, 1000), (380, zt2)):
        weld_flange(s, frame((x, yn, z), (0, 1, 0)), 2, 150, "10S")
    e2.run([(380, yn, zt2), (380, pot[1] - 95, zt2), (520, pot[1] - 95, zt2)], [], start="onto", end="weld")
    cl = [q for x in (-205.0, 425.0) for y in (-3790.0, -4070.0) for q in post(x, y, Z_FLOOR, cz - 8, 60, 4.0, (90, 10.0))]
    cl += [arm((x, -4041, cz - 38), (x, -3819, cz - 38)) for x in (-205, 425)] + [arm((-176, y, cz - 38), (396, y, cz - 38)) for y in (-3790, -4070)] + [box(-250, 463, -4104, -3758, cz - 8, cz)]
    zs2 = 1000 - clamp_height(OD[2])
    cl += [arm((xi, -3762, 882), (xi, -3483, 882), 50, 60), box(xi - 25, xi + 25, -3528, -3484, 911, zs2 - 7), blk(xi, -3506, zs2 - 4, 124, 45, 8)]     # passes under the flange
    s.add("Cooler stand", fuse(*cl), mat="A500C")
    e2.clamp((xi, -3506, 1000), (0, 1, 0))
    e2.markers([((1480, yf, 1000), (-1, 0, 0))])

    # ------------------------------------------------ auxiliary pump for the coast-down
    s.say("A small battery pump keeps the engine's bearings oiled while the shaft takes half an hour to stop.")
    e5, e6 = line(s, "EO-305"), line(s, "EO-306")
    ax, ay, az = AUX_AT
    s.add("Auxiliary pump base", cut(box(-190, 334, ay - 95, ay + 95, Z_FLOOR, az - 90), *[cyl(6.8, 60, at=(x, y, Z_FLOOR - 20)) for x, y in AUX_BOLTS]), mat="A36")
    bolts(s, 12, [Location((x, y, az - 90)) for x, y in AUX_BOLTS], L=45, nut=False)
    add_parts(s, "P303", "Auxiliary oil pump P-303", aux_pump_set(), Location(AUX_AT), mass=46, finish={"motor": "blue"},
              note="1.1 kW, 125 V battery motor with two pump stages. The engine's own pump stops with the high pressure shaft; this one starts by itself when the oil pressure falls. One stage sends 30 L/min to bearings 1, 2, 4 and 5, the other draws the oil back out.")
    x6, x5 = ax + 100, ax + 193 - 4
    e5.run([(tx0, -3700, 760), (x5, -3700, 760), (x5, -3700, az), (x5, ay - 41, az)], [SW((x5, -3700, 540), (1, 0, 0), tag="HV-303, suction valve, locked open.")], start="socket", end="socket")
    tp = Tap((450, -2860, az), (0, 0, 1))
    e5.run([(x5, ay + 41, az), (x5, -2860, az), (1870, -2860, az), (1870, -2960, az), tb.end], [tp], start="socket", end="socket")
    e6.run([tc.end, (x6, -3064, az), (x6, ay + 41, az)], [], start="socket", end="socket")
    e6.run([(x6, ay - 41, az), (x6, -3725, az), (x6, -3725, 830), (x6, -3440, 830), td.end], [], start="socket", end="socket")
    for x in (950, 1560):
        e5.clamp((x, -2860, az), (1, 0, 0))
        stand(s, "Auxiliary oil pipe stand", x, -2860, az - clamp_height(OD[1]), 60)
    e5.markers([((1100, -2860, az), (1, 0, 0))])
    g5 = root_valve(e5, tp, (0, -1, 0), "Root valve for the pressure transmitter.", fitting=False, reach=25)
    s.std("GA-1", "Gauge adaptor", gauge_adaptor, Location(g5), mat="316L", kind="buy")
    add_transmitter(s, [Location((g5[0], g5[1], g5[2] + 28))], tag="PT-305 proves that the auxiliary pump delivers. The pump starts when two of the three oil pressure signals on the engine fall below 1.5 bar, or when the turbine trips.")

    # ------------------------------------------------ tank fittings
    hx, hz = 718.0, 1250.0
    ht = [("flange", cut(fuse(cyl(75, 14, "y", (hx, ty1 + 60, hz)), cyl(44.45, 60, "y", (hx, ty1, hz))), cyl(40.5, 62, "y", (hx, ty1 - 2, hz))), "316L"),
          ("terminal head", fuse(cyl(75, 14, "y", (hx, ty1 + 74, hz)), cyl(52, 50, "y", (hx, ty1 + 88, hz))), "A356"),
          ("elements", group([bent([(hx + dx, ty1 + 60, hz + 18), (hx + dx, ty1 - 360, hz + 18), (hx + dx, ty1 - 360, hz - 18), (hx + dx, ty1 + 60, hz - 18)], 9, 0, 17.9) for dx in (-18, 0, 18)]), "IN625")]
    add_parts(s, "EH-301", "Oil heater 3 kW", ht, Location(), note="EH-301, keeps the oil above 30 C so the engine can start at once. Low surface load, so it does not cook the oil.")
    for z in (960, 1860):
        s.std("LG-stub3", "Level gauge connection NPS 3/4, short", lambda: tube(OD[0.75], OD[0.75] - 7.82, 64 - 30.15), frame((845, ty1, z), (0, 1, 0)), mat="316L")
    add_parts(s, "LG-980F", "Magnetic level gauge, front reading", level_gauge(980, True), Location((845, ty1 + 64, 920)), finish={"flags": "red"}, note="LG-301, oil level.")
    cap = lambda: fuse(tube(60.3, 48, 60), rod(76, 18).moved(Location((0, 0, 60))), rod(40, 10).moved(Location((0, 0, 78))))
    s.std("FILL-2", "Filler cap with strainer, 2 inch", cap, [Location((590, -4260, tz1))], mat="316L", kind="buy")
    s.std("TT-1", "Resistance thermometer, tank", lambda: thermowell(300), Location((800, -4260, tz1)), mat="316L", kind="buy", note="TT-301, oil temperature.")

    # ------------------------------------------------ start unit: motor, pump, tank above
    s.say("The start unit: a 90 kW motor and pump push oil at 93 bar to spin the engine up in about a minute.")
    ya, za = AX
    place_motor(s, 280, Location((X_MF, ya, za), (0, 0, 180)), "Start pump motor", "90 kW 1780 rpm, one minute starts", "MOT-280")
    s.add("Start pump motor flange", cut(rev([(0, 90), (0, 275), (18, 275), (18, 90)]).moved(Location((X_MF - 18, ya, za))), *[cyl(9, 60, "x", tuple((q * Location((0, 0, -30))).position)) for q in circle(8, 250, origin=(X_MF - 9, ya, za), axis=(1, 0, 0), start=22.5)]), mat="GJL-250", finish="blue", kind="buy")
    bell = rev([(0, 150), (0, 190), (16, 190), (16, 178), (252, 218), (252, 275), (272, 275), (272, 205), (252, 205), (16, 165), (16, 150)]).moved(Location((X_PF, ya, za)))
    bell = cut(bell, box(X_PF + 70, X_PF + 200, ya - 80, ya + 80, za + 60, za + 300), box(X_PF + 70, X_PF + 200, ya - 80, ya + 80, za - 300, za - 60), *[cyl(9, 60, "x", tuple((q * Location((0, 0, -30))).position)) for q in circle(8, 250, origin=(X_MF - 28, ya, za), axis=(1, 0, 0), start=22.5)])
    s.add("Start pump bell housing", bell, mat="GJS-400", note="Holds the pump true to the motor, so the shafts need no aligning.")
    bolts(s, 16, circle(8, 250, origin=(X_PF + 252, ya, za), axis=(-1, 0, 0), start=22.5), grip=38, grade="8.8")
    add_parts(s, "P401", "Start pump P-401", piston_pump(), Location((X_PF, ya, za)), finish={"body": "blue"}, note="Axial piston pump, 300 cc a turn, 518 L/min. It cuts its own stroke to hold 93 bar while the engine is still turning slowly.")
    cp = [("motor hub", cut(cyl(62, 100, "x", (X_PF + 160, ya, za)), cyl(37.5, 300, "x", (X_PF, ya, za))), "GJS-400"), ("pump hub", cut(cyl(62, 86, "x", (X_PF + 24, ya, za)), cyl(35, 300, "x", (X_PF, ya, za))), "GJS-400"),
          ("elastomer", tube(118, 80, 50).moved(Location((X_PF + 110, ya, za), (0, 90, 0))), "RUBBER")]
    add_parts(s, "CPL-401", "Start pump coupling", cp, Location())
    mf = [(X_MF + 425 + sx * 209.5, ya + sy * 228.5) for sx in (-1, 1) for sy in (-1, 1)]
    mb = fuse(*[box(X_MF + 170, X_MF + 680, ya + sy * 228.5 - 45, ya + sy * 228.5 + 45, 250, 260) for sy in (-1, 1)],
              *[channel(70, 50, 8, 6, 510).moved(Location(Plane((X_MF + 170 if sy < 0 else X_MF + 680, ya + sy * 268, 215), x_dir=(0, -sy, 0), z_dir=(-sy, 0, 0)))) for sy in (-1, 1)],
              *[box(x, x + 10, ya - 262, ya + 262, 180, 250) for x in (X_MF + 175, X_MF + 420, X_MF + 665)])
    s.add("Start pump motor base", cut(mb, *[cyl(12, 60, at=(x, y, 210)) for x, y in mf]), mat="A36")
    bolts(s, 24, [Location((x, y, za - 280 + 16)) for x, y in mf], L=30, nut=False)

    # overhead tank and frame
    xsu, zp = X_PF - 280, za + 225                      # suction port of the pump
    fx = X_EXIT["HS-402"]
    bores = (((xsu, ya, hz0), "z", 51.0), ((fx, -3260, hz1), "z", 78.0), ((1650, hy0, 1400), "y", 110.0), ((1330, hy0, 1230), "y", 21.0), ((2100, hy0, 1200), "y", 9.5), ((2100, hy0, 1600), "y", 9.5), ((1250, hy0, 1250), "y", 20.5), ((1690, -3335, hz1), "z", 12.0),
             ((1900, -3650, hz1), "z", 24.0), ((2050, -3650, hz1), "z", 24.0), ((1900, hy0, 1210), "y", 40.5))
    add_parts(s, "T401", "Start oil tank T-401", box_tank(*ST, 6.0, (), bores, (), "304L"), Location(), kind="make",
              note="About 470 litres of the same oil as the engine, so a leaking starter seal cannot spoil the engine oil. Sits above the pump and floods it.")
    fr = [q for x in (955.0, 2466.0) for y in (-3080.0, -3770.0) for q in post(x, y, Z_FLOOR, 1140, 60, 4.0, (90, 10.0))]
    fr += [arm((955, y, 1100), (2466, y, 1100), 60, 80) for y in (-3080, -3770)] + [arm((x, -3741, 1100), (x, -3109, 1100), 60, 80) for x in (1215, 1620, 2020, 2466)]
    fr += [cut(box(955, 2496, hy0, hy1, 1140, 1150), cyl(62, 60, at=(xsu, ya, 1120)))]
    # suction: tank, valve, expansion joint, pump
    q = frame((xsu, ya, 1066.8), (0, 0, -1), (1, 0, 0))
    s.add("Start tank outlet neck", tube(OD[4], OD[4] - 12.04, 83.2 - flange_len(4, 150)).moved(Location((xsu, ya, 1066.8 + flange_len(4, 150)))), mat="A106B", finish="grey")
    weld_flange(s, q, 4, 150, "40", "A105")
    gasket(s, q, 4, 150)
    add_parts(s, "BF-4-150", "Butterfly valve NPS 4 Class 150", butterfly_valve(4, 52), q * Location((0, 0, GASKET + 26), (0, 0, 180)), note="HV-401, locked open. A switch stops the pump from starting dry.")
    gasket(s, q * Location((0, 0, GASKET + 52)), 4, 150)
    zj = 2 * GASKET + 52
    add_parts(s, "EJ-4", "Rubber expansion joint NPS 4", expansion_joint(4, 130), q * Location((0, 0, zj + 65)), note="Keeps pump vibration and pipe strain out of the tank.")
    through_studs(s, q, 4, 150, -25.5, zj + 25)
    gasket(s, q * Location((0, 0, zj + 130)), 4, 150)
    zw = zj + 130 + GASKET
    weld_flange(s, q * Location((0, 0, zw), (180, 0, 0)), 4, 150, "40", "A105")
    through_studs(s, q, 4, 150, zj + 105, zw + 25.5)
    port = frame((xsu, ya, zp), (0, 0, -1), (0, 1, 0))
    sae_end(s, port, 4, "40", "A106B")
    bolts(s, 16, [port * Location((sx * 65.1, sy * 38.9, -28)) * Location((0, 0, 0), (180, 0, 0)) for sx in (-1, 1) for sy in (-1, 1)], L=45, nut=False, grade="10.9")
    h3.legs.append(dict(nps=4, length=380.0, bends=0, k=0.6, trapped=False))

    # ------------------------------------------------ pressure line, serviced from the rear
    yr, zr = -4120.0, 800.0
    ypf = ya - 205
    pp = frame((xsu, ypf, za), (0, 1, 0), (1, 0, 0))
    sae_end(s, pp, 1.5, "40", "A106B")
    bolts(s, 12, [pp * Location((sx * 34.95, sy * 17.85, -18)) * Location((0, 0, 0), (180, 0, 0)) for sx in (-1, 1) for sy in (-1, 1)], L=35, nut=False, grade="10.9")
    rt = Tee((1250, yr, zr), (0, 0, 1))
    t5, t6 = Tap((1380, yr, zr), (0, 1, 0)), Tap((1945, yr, zr), (0, 1, 0))
    xs = X_EXIT["HS-401"]
    yv = Y_JOINT - SAE_LEN - 57.15 - 1.6
    xt = 2165.0                                         # crosses over the motor here, clear of the terminal box door
    h1.run([(xsu, ypf - SAE_LEN, za), (xsu, yr, za), (xsu, yr, zr), (xt, yr, zr), (xt, yr, 1010), (xt, -3180, 1010), (xs, -3180, 1010), (xs, yv, 1010), (xs, yv, Z_OUT), (xs, Y_JOINT - SAE_LEN, Z_OUT)],
           [ck((xsu, -3842, za), 1.5, 600, (0, 0, 1), "CV-401, check valve. Stops the line draining back through the pump."), rt, t5,
            Inline((1660, yr, zr), "HF-1.5-600", "Start oil pressure filter NPS 1.5", bowl_filter(1.5, 600, 320, 330), 320, (0, 0, 1), explode=BOWL_DOWN, tag="F-401, 10 micron, full pump pressure.", k=6.0, finish={"clogging indicator": "red"}), t6],
           start="weld", end="weld")
    fj = frame((xs, Y_JOINT, Z_OUT), (0, 1, 0), (0, 0, 1))
    sae_end(s, fj, 1.5, "40", "A106B")
    # relief valve block
    rb = [("block", cut(fuse(blk(1250, yr, 960, 96, 96, 130)), cyl(20, 60, "z", (1250, yr, 890)), cyl(20, 60, "y", (1250, yr + 4, 960))), "GJS-400"),
          ("cartridge", fuse(hexp(60, 26).moved(Location((1250, yr, 1025))), cyl(19, 60, "z", (1250, yr, 1050)), hexp(24, 14).moved(Location((1250, yr, 1110)))), "316L"),
          ("tank port flange", blk(1250, yr + 54, 960, 78, 12, 78), "GJS-400")]
    rb[2] = ("tank port flange", cut(rb[2][1], cyl(20, 60, "y", (1250, yr + 40, 960))), "GJS-400")
    add_parts(s, "RV-401", "Start relief valve RV-401", rb, Location(), note="Set at 98 bar, just under the rating of the engine's start flange. Passes the whole pump flow back to the tank.")
    h1.run([rt.branch, (1250, yr, 895)], [], end="socket")
    h1.run([(1250, yr + 60, 960), (1250, yr + 200, 960), (1250, yr + 200, 1250), (1250, hy0, 1250)], [], start="socket", end="socket")
    h1.clamp((2030, yr, zr), (1, 0, 0))
    stand(s, "Start pressure pipe stand", 2030, yr, zr - clamp_height(OD[1.5]), 60)
    h1.markers([((xt, -3335, 1010), (0, 1, 0))])

    # ------------------------------------------------ return line to the tank top filter
    xs = X_EXIT["HS-402"]
    cd2 = Inline((xs, yf, 1330), "CD-2-150", "Chip detector housing NPS 2", chip_detector(2, 150, 170), 170, (0, -1, 0), tag="XE-402, chip detector in the return from the start motor.", k=1.0)
    h2.run([(xs, yf, zj2 + GASKET / 2 + flange_len(2, 150)), (xs, yf, hz1 + 92), (xs, -3260 + 159, hz1 + 92)], [cd2], start="weld", end="onto")
    weld_flange(s, frame((xs, yf, zj2 + GASKET / 2), (0, 0, -1)), 2, 150, "40", "A105")
    face_studs(s, frame((xs, yf, zj2 + GASKET / 2), (0, 0, -1)), 2, 150)
    add_parts(s, "RF-402", "Return filter F-402", tank_top_filter(2, 170, 380), Location((fx, -3260, hz1)), finish={"head": "blue", "cover": "blue"}, explode={"cover": (0, 0, 650), "cover bolts": (0, 0, 650), "element": (0, 0, 500)}, note="Cleans the oil on its way back into the tank. The element lifts out from above.")
    h2.clamp((xs, yf, 1100), (0, 0, 1), down=(0, -1, 0))
    h2.markers([((xs, yf, 960), (0, 0, 1))])

    # ------------------------------------------------ case drain cooler on the tank
    add_parts(s, "E402", "Start oil cooler E-402", air_cooler(360, 400, 70, 40, 320, 150, 110, 120), Location((1400, -3300, hz1 + 12)), finish={"core": "castiron", "fan": "black", "fan motor": "blue"},
              note="Cools the leakage oil from the pump case, 12 kW. Needed when the engine is cranked for ten minutes to wash it.")
    s.add("Start oil cooler feet", group([box(x - 25, x + 25, -3445, -3305, hz1, hz1 + 12) for x in (1235, 1565)]), mat="A36")
    tubing(s, "Tube, pump case drain to cooler", [(X_PF - 120, ya, za + 184), (X_PF - 120, ya, 790), (X_PF - 120, -3880, 790), (1110, -3880, 790), (1110, -3880, 1720), (1110, -3335, 1720), (1180, -3335, 1720)], 28, 2.0, "28 x 2 mm tube, about 20 L/min.", r=55)
    tubing(s, "Tube, cooler to start tank", [(1620, -3335, 1980), (1690, -3335, 1980), (1690, -3335, hz1)], 28, 2.0, r=55)

    # ------------------------------------------------ start tank fittings, rear face
    hatch(s, 1650, hy0, 1400, 110, "Start tank clean-out", "304L", (0, -1, 0))
    for z in (1200, 1600):
        s.std("LG-stub3", "Level gauge connection NPS 3/4, short", lambda: tube(OD[0.75], OD[0.75] - 7.82, 64 - 30.15), frame((2100, hy0, z), (0, -1, 0)), mat="316L")
    add_parts(s, "LG-480F", "Magnetic level gauge, short", level_gauge(480, True), Location((2100, hy0 - 64, 1160), (0, 0, 180)), finish={"flags": "red"}, note="LG-401, start oil level.")
    ht2 = [("flange", cut(fuse(cyl(75, 14, "y", (1900, hy0 - 74, 1210)), cyl(44.45, 60, "y", (1900, hy0 - 60, 1210))), cyl(40.5, 62, "y", (1900, hy0 - 60, 1210))), "316L"),
           ("terminal head", fuse(cyl(75, 14, "y", (1900, hy0 - 88, 1210)), cyl(52, 50, "y", (1900, hy0 - 138, 1210))), "A356"),
           ("elements", group([bent([(1900 + dx, hy0 - 60, 1228), (1900 + dx, hy0 + 300, 1228), (1900 + dx, hy0 + 300, 1192), (1900 + dx, hy0 - 60, 1192)], 9, 0, 17.9) for dx in (-18, 0, 18)]), "IN625")]
    add_parts(s, "EH-401", "Start oil heater 2 kW", ht2, Location(), note="EH-401, holds the start oil at 25 C or more.")
    s.std("FILL-2", "", cap, [Location((1900, -3650, hz1))], mat="316L")
    s.std("BRE-1", "Tank breather, desiccant", lambda: fuse(rod(47.5, 50), rod(90, 130).moved(Location((0, 0, 50))), rod(60, 12).moved(Location((0, 0, 180)))), Location((2050, -3650, hz1)), mat="PCB", kind="buy", note="Dries and filters the air the tank breathes.")
    e4b = SW((1330, -3920, 1230), (0, 0, 1), tag="HV-405, start tank drain.", nps=1)
    e4.run([(1330, hy0, 1230), (1330, -4010, 1230)], [e4b], start="socket", end="socket")

    # ------------------------------------------------ frame with pipe brackets and the rear instrument rail
    k2, k15 = clamp_height(OD[2]), clamp_height(OD[1.5])
    e2.clamp((955, yf, 1000), (1, 0, 0))
    fr += [arm((955, -3051, 920), (955, yf + 40, 920), 60, 50)]
    for x in (1560, 1880):
        e2.clamp((x, yf, 1000), (1, 0, 0))
        fr += [arm((x, -3080, 895), (x, -3080, 1062), 50, 50), arm((x, -3056, 920), (x, yf + 40, 920), 60, 50)]
    e2.clamp((X_EXIT["EO-302"], yf, 800), (0, 0, 1), down=(0, -1, 0))
    h1.clamp((X_EXIT["HS-401"], yv, 700), (0, 0, 1), down=(0, -1, 0))
    x2, x1, x4 = X_EXIT["EO-302"], X_EXIT["HS-401"], X_EXIT["HS-402"]
    fr += [arm((2437, -3080, 760), (x2 - 70, -3080, 760), 60, 160), box(x2 - 62, x2 + 62, -3051, yf - k2, 755, 838), box(x1 - 20, x1 + 20, -3051, yv - k15 - 6, 682, 720), box(x1 - 61, x1 + 61, yv - k15 - 6, yv - k15, 676, 726)]
    fr += [box(x4 - 40, x4 + 40, -3051, yf - k2, 1075, 1125)]
    rails = (530.0, 970.0)
    yrr = -3770 - 30 - 20
    fr += [hss(40, 40, 3, 2486 - 940).moved(Location((940, yrr, rails[1] - 20), (0, 90, 0))), hss(40, 40, 3, 2486 - 2150).moved(Location((2150, yrr, rails[0] - 20), (0, 90, 0))),
           hss(40, 40, 3, rails[1] - rails[0]).moved(Location((2170, yrr, rails[0] - 20)))]
    spots = spots_on(yrr - 20, -1, rails, [("F4", 1540, 1, "dp"), ("P4", 1760, 1, "tx")])
    s.add("Start unit frame", cut(fuse(*fr), *rail_holes(spots)), mat="A500C", note="Carries the start oil tank above the pump. The motor slides out to the rear between the posts.")
    q = instruments(s, spots, -1)
    add_parts(s, "JB-280", "Terminal box 280 x 480", junction_box(280, 480, 160, 7), Location((2350, yrr - 24, 490), (0, 0, 180)), cover=("door",), note="Every signal from this module ends here. Field cables enter from below.")
    b5, b6 = root_valve(h1, t5, (0, 0, 1)), root_valve(h1, t6, (0, 0, 1))
    zin = 40.0
    ye = q["F4H"][1]                                    # facing the rear, the high side port is on the +X side
    tubing(s, "Tube, start filter upstream", [b5, (b5[0], -3925, zr), (b5[0], -3925, 846), (q["F4L"][0], -3925, 846), (q["F4L"][0], ye, 846), q["F4L"]], note="PDT-401.", r=18)
    tubing(s, "Tube, start filter downstream", [b6, (b6[0], -3925, zr), (b6[0], -3925, 824), (q["F4H"][0], -3925, 824), (q["F4H"][0], ye, 824), q["F4H"]], note="PDT-401.", r=18)
    t9 = Tap((2085, yr, zr), (0, 1, 0))
    t9.nps = 1.5
    t9.size(h1)
    t9.place(h1, frame(t9.p, (1, 0, 0)))
    b9 = root_valve(h1, t9, (0, 0, -1))
    tubing(s, "Tube, start pressure", [b9, (b9[0], -3925, zr), (b9[0], -3925, 868), (q["P4"][0], -3925, 868), (q["P4"][0], q["P4"][1], 868), q["P4"]], note="PT-401.", r=18)

    # ------------------------------------------------ front instrument rack
    q = rack(s, "Engine oil", -188, 122, -3034, (1250, 1650), [("S1", -103, 1, "dp"), ("F2", 17, 1, "dp"), ("P3", -38, 0, "tx")],
             extra=[hss(40, 40, 3, 252).moved(Location((-159, -3034, z - 20), (0, 90, 0))) for z in (490, 850)])
    add_parts(s, "JB-220", "Terminal box 220 x 400", junction_box(220, 400, 140, 5), Location((-33, -3010, 450)), cover=("door",), note="Signals from the engine oil system.")
    a1, a2, a3, a4 = root_valve(e1, t1, (1, 0, 0)), root_valve(e1, t2, (0, 0, 1)), root_valve(e2, t3, (0, 0, -1)), root_valve(e2, t4, (0, 0, -1))
    def to(name, start, key, pre, note):
        e = q[key]
        tubing(s, name, [start, *pre, (e[0], pre[-1][1], pre[-1][2]), (e[0], pre[-1][1], e[2] - 45), (e[0], e[1], e[2] - 45), e], note=note, r=26)
    to("Tube, oil strainer upstream", a1, "S1H", [(a1[0], -3178, 640), (440, -3178, 640), (440, -3178, 1130)], "PDT-301, high side.")
    to("Tube, oil strainer downstream", a2, "S1L", [(a2[0], -3160, 480), (a2[0], -3160, 662), (415, -3160, 662), (415, -3160, 1108)], "PDT-301, low side.")
    to("Tube, oil filter upstream", a3, "F2H", [(a3[0], -3185, 1000), (462, -3185, 1000), (462, -3185, 1152)], "PDT-302, high side.")
    to("Tube, oil filter downstream", a4, "F2L", [(a4[0] + 34, -3044, 1000), (a4[0] + 34, -3120, 1000), (a4[0] + 34, -3120, 1174)], "PDT-302, low side.")
    a10 = root_valve(e2, t10, (0, 0, -1))
    e = q["P3"]
    tubing(s, "Tube, scavenge pressure", [a10, (e[0], a10[1], 1000), (e[0], a10[1], 1066), (e[0], e[1], 1066), e], note="PT-303.", r=20)


# ================================================================ carbon dioxide rack
RX = (5360.0, 6820.0)
RY = (3010.0, 3640.0)                    # cylinders are changed from the +Y side, where there is a metre of free floor
CYL_D, CYL_H, CYL_Y = 267.0, 1460.0, 3330.0
MAIN_X, EXT_X = (5570.0, 5870.0), (6210.0, 6510.0)
CO2_CLIP_Y = (3140.0, 3510.0)
CO2_FACE = {"CD-501": (4640.0, 2070.0, 3000.0), "CD-502": (4790.0, 2070.0, 3000.0)}     # flanges on the enclosure side


def co2_rack(s):
    s.say("Fire protection: four cylinders of carbon dioxide can flood the engine room in under a minute.")
    x0, x1 = RX
    y0, y1 = RY
    zf = 125.0
    up = (0, 0, 250)
    ch = lambda L_: channel(100, 50, 8, 6, L_)
    zc = Z_GROUT + 50
    base = [ch(x1 - x0).moved(Location(Plane((x0, y0, zc), x_dir=(0, 1, 0), z_dir=(1, 0, 0)))), ch(x1 - x0).moved(Location(Plane((x1, y1, zc), x_dir=(0, -1, 0), z_dir=(-1, 0, 0)))),
            ch(y1 - y0 - 12).moved(Location(Plane((x1, y0 + 6, zc), x_dir=(-1, 0, 0), z_dir=(0, 1, 0)))), ch(y1 - y0 - 12).moved(Location(Plane((x0, y1 - 6, zc), x_dir=(1, 0, 0), z_dir=(0, -1, 0))))]
    base += [ch(y1 - y0 - 12).moved(Location(Plane((x, y0 + 6, zc), x_dir=(1, 0, 0), z_dir=(0, 1, 0)))) for x in (5720, 6040, 6360)]
    clip = [(sx, x, y) for sx, x in ((-1, x0), (1, x1)) for y in CO2_CLIP_Y]
    for sx, x, y in clip:
        a, b = (x - 56, x) if sx < 0 else (x, x + 56)
        base.append(cut(box(a, b, y - 45, y + 45, Z_GROUT, Z_GROUT + 14), cyl(8, 60, at=(x + sx * 32, y, 0))))
    top = box(x0, x1, y0, y1, zf, zf + 6)
    s.add("CO2 rack base", fuse(*base, top), mat="A36", note="Welded base. The rack is lifted without cylinders.")
    s.add("CO2 rack grout", cut(box(x0 - 60, x1 + 60, y0 - 8, y1 + 8, 0, Z_GROUT), box(x0 + 60, x1 - 60, y0 + 60, y1 - 60, -1, 60), *[box(x0 - 70 if sx < 0 else x1 + 8, x0 - 8 if sx < 0 else x1 + 70, ya, yb, -1, 60)
          for sx in (-1, 1) for ya, yb in ((y0 - 20, 3080), (3200, 3450), (3570, y1 + 20))], *[cyl(8, 80, at=(x + sx * 32, y, -20)) for sx, x, y in clip]), mat="GROUT")
    anchors(s, 16, [Location((x + sx * 32, y, Z_GROUT + 14)) for sx, x, y in clip], 14 + Z_GROUT, 140)
    q = frame((x0 + 700, y0, 80), (0, -1, 0), (1, 0, 0))
    s.std("EB-1", "Earth boss, stainless, M12", lambda: cut(rod(32, 18), rod(12, 20)), q, mat="316L")
    s.std("EB-2", "Earth cable lug, 70 mm2", lambda: cut(fuse(box(-13, 13, -40, 14, 0, 4), rod(16, 30).moved(Location((0, -40, 9), (90, 0, 0)))), rod(12.6, 20).moved(Location((0, 0, -5)))), q * Location((0, 0, 18)), mat="CU", kind="buy")
    bolts(s, 12, q * Location((0, 0, 22)), L=20, nut=False, grade="A2-70")

    # ------------------------------------------------ frame: posts, cylinder rests, weigh rail, manifold brackets
    z0 = zf + 6
    yb = 3046.0                                         # rear posts
    pts = [(x, yb) for x in (5400.0, 6040.0, 6780.0)] + [(x, 3600.0) for x in (5400.0, 6780.0)]
    fr = [q for x, y in pts for q in post(x, y, z0, 2140 if y < 3300 else 2200, 60, 4.0, (90, 8.0))]
    rest_y = CYL_Y - CYL_D / 2 - 8
    fr += [arm((5371, yb, z), (6809, yb, z), 40, 50, 3) for z in (650, 1250)]
    fr += [arm((x, yb + 20, z), (x, rest_y - 6, z), 40, 40, 3) for x in (5720, 6040, 6360) for z in (650, 1250)] + [box(5400, 6680, rest_y - 6, rest_y, z - 40, z + 40) for z in (650, 1250)]
    fr += [arm((x, yb + 29, 2110), (x, 3571, 2110), 60, 60) for x in (5400, 6780)] + [arm((5429, 3600, 2170), (6751, 3600, 2170), 60, 60), arm((5371, yb, 2110), (6809, yb, 2110), 60, 60)]
    fr += [arm((5429, CYL_Y, 2110), (6751, CYL_Y, 2110), 50, 60)]
    fr += [cut(box(min(x, x + sx * 72), max(x, x + sx * 72), yy - 6, yy + 6, 2030, 2120), cyl(13, 40, "y", (x + sx * 44, yy - 20, 2084))) for sx, x in ((-1, 5371.0), (1, 6809.0)) for yy in (yb, 3600.0)]
    zm = 1900.0
    km = clamp_height(OD[1])
    kx = clamp_height(OD[0.75])
    fr += [arm((x, yb + 29, zm - km - 20), (x, 3205, zm - km - 20), 40, 40, 3) for x in (5400,)] + [box(6080, 6120, 3040, 3048, zm - kx - 8, 2082), box(6080, 6120, 3040, 3135, zm - kx - 8, zm - kx)]
    fr = cut(fuse(*fr), *[cyl(6.6, 60, "y", (x, rest_y - 40, z)) for x in (5720, 6040, 6360) for z in (650, 1250)])
    s.add("CO2 rack frame", fr, mat="A500C", note="Holds the cylinders upright and carries the weigh rail and the manifolds. Four lifting lugs at the top corners.")
    s.add("CO2 cylinder rest pads", group([cut(box(5400, 6680, rest_y, rest_y + 7.4, z - 36, z + 36), *[cyl(6.6, 60, "y", (x, rest_y - 40, z)) for x in (5720, 6040, 6360)]) for z in (650, 1250)]), mat="RUBBER")
    # front bars clamp the cylinders back against the rests
    yfr = CYL_Y + CYL_D / 2 + 7.5
    bx = [5720.0, 6040.0, 6360.0]
    for z in (650, 1250):
        s.std("CO2-BAR", "Cylinder clamp bar", lambda: cut(box(-660, 660, 0, 8, -30, 30), *[cyl(6.6, 20, "y", (x - 6040, -5, 0)) for x in bx]), Location((6040, yfr, z)), mat="A36", kind="make", explode=(0, 300, 0))
    tie = [frame((x, yfr + 8, z), (0, 1, 0)) for x in bx for z in (650, 1250)]
    s.std("CO2-TIE", "Tie rod M12", lambda: rod(12, yfr + 26 - (rest_y)).moved(Location((0, 0, -(yfr + 8 - rest_y)))), tie, mat="8.8", explode=(0, 300, 0))
    s.std("W-M12", "Washer M12, ISO 7089", lambda: washer(12), tie, mat="8.8")
    s.std("N-M12", "Hex nut M12, ISO 4032", lambda: hex_nut(12), [q * Location((0, 0, ISO[12][5])) for q in tie], mat="8.8")

    # ------------------------------------------------ cylinders, hoses, check valves
    s.say("Two cylinders empty at once, two more bleed slowly to keep the fire out while the metal cools.")
    zc0 = z0
    zout = zc0 + CYL_H + 76
    for k, xs, pil, bank in (("P", (MAIN_X[0], EXT_X[0]), 1, "first cylinder of each bank: fired by the electric head or by hand"), ("S", (MAIN_X[1], EXT_X[1]), 0, "second cylinder: opened by pressure from the first")):
        add_parts(s, f"CO2-45{k}", "CO2 cylinder 45 kg" + (", with control head" if pil else ""), co2_cylinder(CYL_D, CYL_H, 7.5, pil), [Location((x, CYL_Y, zc0)) for x in xs], mass=115.0, finish={"shell": "red"},
                  note=f"45 kg of carbon dioxide in a 67 litre cylinder, 115 kg full; {bank}. Weigh it every six months.")
    f1, f2 = line(s, "CD-501"), line(s, "CD-502")
    ym = {"CD-501": 3176.0, "CD-502": 3094.0}
    for ln, xs in ((f1, MAIN_X), (f2, EXT_X)):
        y = ym[ln.no]
        zcv = zm - OD[ln.nps] / 2 - 18 - 74
        for x in xs:
            tubing(s, f"Discharge hose {ln.no}, cylinder at X {x:.0f}", [(x, CYL_Y - 62, zout), (x, y, zout), (x, y, zcv)], 24, 3.0, "Flexible, 1/2 inch bore, tested to 400 bar.", r=60, mat="HOSE")
        add_parts(s, "CV-501", "Cylinder check valve", manifold_check(), [Location((x, y, zcv)) for x in xs], note="Keeps gas from blowing out of an open hose when a cylinder is away for weighing or refilling.")
        s.std(f"BOSS-{ln.nps:g}", f"Manifold boss on NPS {ln.nps:g}", lambda o=OD[ln.nps]: cut(cyl(17, o / 2 + 18, at=(0, 0, -(o / 2 + 18))), cyl(o / 2, 80, "x", (-40, 0, 0)), cyl(8, 60, at=(0, 0, -60))), [Location((x, y, zm)) for x in xs], mat="A105")
    pil = zc0 + CYL_H + 138
    for (a, b), nm in ((MAIN_X, "main"), (EXT_X, "extended")):
        tubing(s, f"Pilot line, {nm} bank", [(a + 64, CYL_Y, pil), (a + 110, CYL_Y, pil), (a + 110, CYL_Y + 60, pil), (b + 100, CYL_Y + 60, pil), (b + 100, CYL_Y, pil), (b + 64, CYL_Y, pil)], 8, 1.0, "Pressure from the first cylinder opens the second.", r=16, mat="CU")

    # ------------------------------------------------ manifolds and discharge lines
    xr = {"CD-501": 5300.0, "CD-502": 5300.0}
    for ln, xs, xe in ((f1, MAIN_X, 6000.0), (f2, EXT_X, 6640.0)):
        y, (fx, fy, fz) = ym[ln.no], CO2_FACE[ln.no]
        end_tap = Tap((xe - 40, y, zm), (0, 0, 1), 0.5)
        ln.run([(xe, y, zm), (xr[ln.no], y, zm), (xr[ln.no], y, fz), (fx, y, fz), (fx, fy, fz)], [end_tap], start="socket", end="onto")
        s.std(f"CAP-{ln.nps:g}", f"Pipe cap NPS {ln.nps:g}", lambda o=OD[ln.nps]: cut(rod(o + 11, 26), rod(o, 13).moved(Location((0, 0, -0.01)))), frame((xe - 13, y, zm), (1, 0, 0)), mat="A105")
        bd = [("body", fuse(rod(OD[0.5], 14), hexp(32, 24).moved(Location((0, 0, 14))), cyl(12, 26, at=(0, 0, 38))), "BRONZE"), ("switch", fuse(cyl(20, 40, at=(0, 0, 64)), cyl(8, 26, "x", (16, 0, 86))), "A356")]
        add_parts(s, "PS-501", "Manifold pressure switch with burst disc", bd, Location(end_tap.end), note="Tells the control room that gas is flowing. The disc bursts at 180 bar so trapped liquid cannot split the pipe.")
        ln.markers([((5000, y, fz), (-1, 0, 0))])
    f1.clamp((5400, ym["CD-501"], zm), (1, 0, 0))
    f2.clamp((6100, ym["CD-502"], zm), (1, 0, 0))
    # riser post: takes the kick of the discharge
    xp = 5300.0
    riser = [arm((5400, yb, 2141), (5400, yb, 2990), 60, 60)]
    for no, zz, hw in (("CD-501", (2300, 2850), 46.5), ("CD-502", (2370, 2920), 39.0)):
        k, y = clamp_height(OD[C.LINES[no][0]]), ym[no]
        for z in zz:
            line(s, no).clamp((xp, y, z), (0, 0, 1), down=(1, 0, 0))
            riser += [arm((5400, yb + 29, z), (5400, y + hw, z), 50, 44), box(xp + k, 5376, y - hw, y + hw, z - 22, z + 22)]
    s.add("Discharge riser support", fuse(*riser), mat="A500C", note="Bolted on after the rack is set. Takes the reaction when the gas is released.")

    # ------------------------------------------------ weigh scale, roof, terminal box
    sc2 = [("trolley", fuse(box(-30, 30, -31, -26, -40, 40), box(-30, 30, 26, 31, -40, 40), box(-30, 30, -31, 31, -44, -38), box(-30, 30, -31, 31, 30, 36)), "A36"), ("beam scale", fuse(box(-40, 420, -7, 7, -96, -74), cyl(9, 33, "z", (-20, 0, -78)), box(250, 290, -16, 16, -112, -58), cyl(6, 56, "z", (-20, 0, -150))), "304L"),
           ("lifting yoke", fuse(box(-70, 30, -6, 6, -162, -150), *[box(x - 5, x + 5, -6, 6, -190, -150) for x in (-65, 25)]), "A36")]
    add_parts(s, "WS-501", "Cylinder weigh scale", sc2, Location((6060, CYL_Y, 2110)), note="Slides along the rail. It lifts a cylinder a few millimetres to weigh it in place; a loss of more than 10 % means a refill.")
    prof = [(2990, 2204), (3700, 2264), (3700, 2267), (2990, 2207)]
    roof = Solid.extrude(Face(Wire.make_polygon([(5290, y, z) for y, z in prof], close=True)), Vector(1590, 0, 0))
    roof = cut(roof, box(5200, 5438, 2900, 3232, 2100, 2400))
    s.add("CO2 rack roof", roof, mat="GALV", cover=True, explode=up, note="Shade keeps the cylinders below 50 C, so they do not vent themselves in summer.")
    tool = Solid.extrude(Face(Wire.make_polygon([(5000, 2900, 2196.35), (5000, 3800, 2272.4), (5000, 3800, 2600), (5000, 2900, 2600)], close=True)), Vector(2200, 0, 0))
    pur = [cut(box(x - 25, x + 25, yy - 20, yy + 20, z, 2300), tool) for x in (5460, 6040, 6740) for yy, z in ((yb, 2140), (3600, 2200))]
    s.add("CO2 rack roof brackets", group(pur), mat="A36", explode=up)
    add_parts(s, "JB-220", "Terminal box 220 x 400", junction_box(220, 400, 140, 5), Location((6813, 3330, 1100), (0, 0, -90)), cover=("door",), note="Release signals and pressure switches.")
    s.add("CO2 terminal box plate", fuse(box(6804, 6809, 3190, 3470, 1090, 1510), arm((6780, yb + 30, 1130), (6780, 3570, 1130), 48, 40, 3), arm((6780, yb + 30, 1470), (6780, 3570, 1470), 48, 40, 3)), mat="A36")


# ================================================================ pipes from the modules to the engine
NOZ = {k.split()[0]: v for k, v in L.NOZZLE.items() if k.startswith("ENG")}
LANES = {"EO-301": ("ENG-N3", Y_RISE), "EO-302": ("ENG-N4", -1825.0), "HS-401": ("ENG-N5", -2000.0), "HS-402": ("ENG-N6", -2175.0)}
Z_BASE = {"EO-301": 420.0, "EO-302": 540.0, "HS-401": 430.0, "HS-402": 550.0}       # flange faces at the foot of each hose
K4 = clamp_height(OD[2])                 # the same for 1.5 and 2 inch pipe
ZS = Z_LANE - K4                         # top of the steel under the floor level pipes
OUT = (0, -900, 0)                       # what comes away before the engine rolls out moves this way when the model is pulled apart


def trestle(s, p0, p1, legs, spread):
    """Low beam for pipes near the floor: 50 x 50 tube on short legs with anchored feet. spread: direction of the two bolts."""
    body, hole = [arm((*p0, ZS - 25), (*p1, ZS - 25), 50, 50, 4)], []
    for x, y in legs:
        ex, ey = 48 * spread[0], 48 * spread[1]
        body += [hss(50, 50, 4, ZS - 57).moved(Location((x, y, 8))), blk(x, y, 4, 72 + 1.2 * ex, 72 + 1.2 * ey, 8)]
        hole += [(x + sg * ex, y + sg * ey) for sg in (-1, 1)]
    s.add(f"Pipe trestle at X {(p0[0] + p1[0]) / 2:.0f}", cut(fuse(*body), *[cyl(6.8, 30, at=(x, y, -5)) for x, y in hole]), mat="A500C", note="Carries the pipes low over the concrete.")
    anchors(s, 12, [Location((x, y, 8)) for x, y in hole], 8, 110)


def sae_bolts(sub, q, nps):
    head, a_, b_, d_, la, lb, t_ = SAE[nps]
    bolts(sub, d_, [q * Location((sx * a_ / 2, sy * b_ / 2, t_)) for sx in (-1, 1) for sy in (-1, 1)], grip=2 * t_, grade="10.9")


def lift_eye(x, y, z):
    return cut(box(x - 30, x + 30, y - 5, y + 5, z - 1, z + 55), cyl(11, 20, "y", (x, y - 10, z + 32)))


def band_clamp(s, xb, w=40.0):
    """Two half bands round the inlet head of shutoff valve 2, bolted to a bracket on the column side. Valve axis along X."""
    r = SSOV_OD / 2
    lug = lambda sx: box(min(sx * (r + 2), sx * (r + 36)), max(sx * (r + 2), sx * (r + 36)), -10, -2, 0, w)
    half = cut(fuse(tube(2 * r + 12, 2 * r, w), lug(1), lug(-1)), box(-300, 300, -2, 300, -10, w + 10), cyl(r, w + 20, at=(0, 0, -5)), *[cyl(6.8, 60, "y", (sx * (r + 18), -40, w / 2)) for sx in (-1, 1)])
    q = Location(Plane((xb - w / 2, Y_H, Z_GV), x_dir=(0, -1, 0), z_dir=(1, 0, 0)))
    s.std("CRD-1", "Shutoff valve band clamp half", lambda: half, [q, q * Location((0, 0, 0), (0, 0, 180))], mat="A36", kind="make")
    return r + 18


def overhead(s):
    """Gas and water from the module flanges to the break flanges on the aft edge of the engine path."""
    g3, w4 = line(s, "FG-103"), line(s, "NW-204")
    g = GASKET / 2
    s.say("The gas and water pipes now come in overhead from behind, so the path where the engine rolls out stays free.")
    xv = X_AFT + 146.0
    g3.run([(X_GD, Y_GJ + g, Z_HEAD), (X_GD, Y_H, Z_HEAD), (X_GD, Y_H, Z_GV), (X_AFT, Y_H, Z_GV)],
           [ssov((xv, Y_H, Z_GV), 2, (0, 0, 1), "XV-110, safety shutoff valve 2. It stands here and not on the module because gas trapped behind it keeps feeding the engine: from the module the engine would pass its speed limit.", mates=(True, False))],
           start="flange", end="weld")
    xj = X_WAT - 57.15 - flange_len(1.5, 600) + DX_WATER - GASKET
    d2 = Tap((5200, Y_H, Z_WB), (0, 0, -1))
    w4.run([(xj, Y_WP, Z_HEAD), (X_WD, Y_WP, Z_HEAD), (X_WD, Y_H, Z_HEAD), (X_WD, Y_H, Z_WB), (X_AFT, Y_H, Z_WB)], [Joint((X_WD, Y_WJ, Z_HEAD)), d2], start="flange", end="flange")
    drain(s, w4, d2, (0, -1, 0), "HV-212, lowest point of the water line. Drains it and the hose before the flange next to it is opened.")
    xa, xb = 4190.0 + DX_FUEL, 5250.0 + DX_FUEL         # posts on the fuel module
    for x in (xa, xb):
        w4.clamp((x, Y_WP, Z_HEAD), (1, 0, 0))
    w4.markers([((xb - 500, Y_WP, Z_HEAD), (-1, 0, 0)), ((X_WD, -2050, Z_HEAD), (0, 1, 0))])
    g3.markers([((X_GD, -2050, Z_HEAD), (0, 1, 0))])

    # one post behind the stack column holds both drops, the valve and the break flanges
    xc, yc, k = X_GD, -1640.0, K4
    yk = Y_H - k                                        # face the clamps sit on
    foot = box(5325, 5480, -1725, -1555, 0, 12)
    an = [(x, y) for x in (5350, 5450) for y in (-1702, -1578)]
    zt = Z_HEAD - k
    p = [hss(80, 80, 5, zt - 60 - 12).moved(Location((xc, yc, 12))), foot, arm((X_GD - 66, yc, zt - 30), (X_WD + 66, yc, zt - 30))]
    p += [arm((xc, yc + 39, 2205), (xc, yk - 5, 2205)), blk(xc, yk - 3, 2205, 128, 6, 80)]                                  # gas riser
    zl = Z_GV - 75.0
    p += [arm((xc, yc + 39, zl - 30), (xc, Y_H + 46, zl - 30))]                                                             # leg under the elbow
    xband = xv + 77.0
    yl = Y_H - band_clamp(s, xband)
    zp = Z_GV - 10.0
    p += [arm((xc - 39, yl - 5, zp - 30), (xband + 24, yl - 5, zp - 30), 40, 40, 4), box(xband - 20, xc - 100, yl - 18, yl + 10, zp - 10, zp)]     # valve band
    p += [box(xc - 20, xc + 20, yc + 39, yk - 45, 1730, 1770), arm((xc - 20, yk - 26, 1750), (X_WD + 64, yk - 26, 1750), 40, 40, 4), blk(X_WD, yk - 3, 1750, 128, 6, 80)]     # water drop
    p += [arm((xc, yc + 39, Z_WB), (xc, yk - 5, Z_WB)), blk(xc, yk - 3, Z_WB, 80, 6, 128)]                                  # water, last clamp
    s.add("Header post at the stack column", cut(fuse(*p), *[cyl(6.8, 40, at=(x, y, -10)) for x, y in an], cyl(6.8, 40, at=(xband, yl, zp - 25))), mat="A500C",
          note="Stands behind the stack column, clear of the engine path. It carries shutoff valve 2, both pipe drops and the fixed side of the two break flanges.")
    anchors(s, 12, [Location((x, y, 12)) for x, y in an], 12, 110)
    bolts(s, 12, [Location((xband, yl, Z_GV + 10))], grip=30)
    bolts(s, 12, [Location((xband, 2 * Y_H - yl, Z_GV + 10))], grip=20)
    elbow_leg(s, "Valve support leg", (X_GD, Y_H, Z_GV), (-1, 0), zl, "Welded under the elbow next to shutoff valve 2.", plate=80.0)
    g3.clamp((X_GD, yc, Z_HEAD), (0, 1, 0))
    w4.clamp((X_WD, yc, Z_HEAD), (0, 1, 0))
    g3.clamp((X_GD, Y_H, 2205), (0, 0, 1), down=(0, -1, 0))
    w4.clamp((X_WD, Y_H, 1750), (0, 0, 1), down=(0, -1, 0))
    w4.clamp((xc, Y_H, Z_WB), (1, 0, 0), down=(0, -1, 0))


def under_steps(s):
    """The four oil lines from the module flanges to the break flanges on the forward edge of the engine path."""
    g = GASKET / 2
    ln = {k: line(s, k) for k in LANES}
    X = {k: v + DX_OIL for k, v in X_EXIT.items()}
    dr = {k: Tap((X[k], -2515, Z_LANE), (0, 0, -1)) for k in LANES}
    tail = lambda k: [(X[k], Y_DROP, Z_LANE), (X[k], LANES[k][1], Z_LANE), (X_FWD, LANES[k][1], Z_LANE)]
    ln["EO-301"].run([(X["EO-301"], Y_JOINT + g, 480), (X["EO-301"], Y_DROP, 480), *tail("EO-301")], [dr["EO-301"]], start="flange", end="flange")
    x = X["HS-401"]
    fj = frame((x, Y_JOINT, Z_OUT), (0, 1, 0), (0, 0, 1))
    sae_end(s, fj * Location((0, 0, 0), (180, 0, 0)), 1.5, "40", "A106B")
    sae_bolts(s, fj, 1.5)
    ln["HS-401"].run([(x, Y_JOINT + SAE_LEN, Z_OUT), (x, Y_DROP, Z_OUT), *tail("HS-401")], [dr["HS-401"]], start="weld", end="flange")
    for k in ("EO-302", "HS-402"):
        ln[k].run([(X[k], Y_FRONT, 600 - g), (X[k], Y_FRONT, Z_OUT), (X[k], Y_DROP, Z_OUT), *tail(k)], [dr[k]], start="flange", end="flange")
    for k, no in zip(LANES, ("HV-305", "HV-306", "HV-406", "HV-407")):
        drain(s, ln[k], dr[k], (0, -1 if k in ("EO-301", "HS-401") else 1, 0), f"{no}, low point drain. Empties the line before its break flange is opened.")
    trestle(s, (2165, -1588), (2165, -2062), [(2165, -1612), (2165, -1912)], (1, 0))
    for k in ("EO-301", "EO-302", "HS-401"):
        ln[k].clamp((2165, LANES[k][1], Z_LANE), (1, 0, 0))
    for y, pair in ((-2360, ("EO-301", "HS-401")), (-2285, ("EO-302", "HS-402"))):
        a, b = X[pair[0]], X[pair[1]]
        trestle(s, (a - 62, y), (b + 62, y), [(a - 10, y), (b + 10, y)], (1, 0))
        for k in pair:
            ln[k].clamp((X[k], y, Z_LANE), (0, 1, 0))
    for k, d in (("EO-301", 1), ("EO-302", -1), ("HS-401", 1)):
        ln[k].markers([((X[k], -2150, Z_LANE), (0, d, 0))])


def gas_water_set(s, rm):
    """Removable: two short spools with curved hoses between the aft break flanges and ENG-N1 and ENG-N2, and the post under them."""
    s.say("What crosses the path comes away: short pipes with flexible hoses, held by floor bolts.")
    g4, w4 = line(s, "FG-104"), line(s, "NW-204")
    hz, c = {}, math.sqrt(0.5)
    # gas: 3 inch through the wall, reducing elbow turned 45 degrees up, hose curving over to the valve
    (xg, yg, zg), *_ = NOZ["ENG-N1"]
    A, rh = 114.3, 300.0
    p0, u = V3(xg, Y_H, zg), V3(c, 0, c)
    sf = (Z_GV - zg) / c - rh * math.tan(math.pi / 8) - 52 - GASKET - flange_len(2, 600)       # flange face, measured from the corner of the elbow
    g4.run([(xg, yg, zg), (xg, Y_H + A, zg)], [], start="onto", end="weld", nps=3, explode=OUT, trapped=True)
    rm.std("REL-3x2-40-316L", "Reducing elbow NPS 3 x 2, ASME B16.9", lambda: reducing_elbow(3, 2, "40", A), frame((xg, Y_H + A, zg), (0, -1, 0), tuple(u)), mat="316L")
    g4.legs.append(dict(nps=2, length=math.pi / 2 * A, bends=1, k=0.0, trapped=True))
    g4.run([tuple(p0 + u * A), tuple(p0 + u * sf)], [], start="weld", end="flange", nps=2, explode=OUT, trapped=True)
    hz["FG-104"] = curved_hose(g4, tuple(p0 + u * sf), tuple(u), (X_AFT, Y_H, Z_GV), (-1, 0, 0), rh, 50.8,
                               g4.label + " Stainless braided metal hose, fire tested. It is curved so it can follow the engine in every direction as the engine warms.", OUT)
    # water: the elbow is turned 45 degrees down
    (xw, yw, zw), *_ = NOZ["ENG-N2"]
    p1, v = V3(xw, Y_H, zw), V3(c, 0, -c)
    sw = (zw - Z_WB) / c - 250.0 * math.tan(math.pi / 8) - 52 - GASKET - flange_len(1.5, 600)
    w4.run([(xw, yw, zw), (xw, Y_H, zw), tuple(p1 + v * sw)], [], start="onto", end="flange", explode=OUT)
    hz["NW-204"] = curved_hose(w4, tuple(p1 + v * sw), tuple(v), (X_AFT, Y_H, Z_WB), (-1, 0, 0), 250.0, 38.1, w4.label + " Stainless braided metal hose.", OUT)

    # shoes under both spools, sliding on PTFE
    post_, slide, bz = [], [], []
    for p, d, dn, dist, zb, xm in ((p0, u, V3(c, 0, -c), (A + sf - flange_len(2, 600)) / 2, 1630.0, 4202.0), (p1, v, V3(-c, 0, -c), (57.15 + sw - flange_len(1.5, 600)) / 2, 1265.0, 4255.0)):
        q = p + d * dist
        nps = 2 if zb > 1500 else 1.5
        up = dn * -1
        clamps(rm, OD[nps], frame(tuple(q), tuple(d), tuple(up.cross(d))))
        b = q + dn * K4
        e0, e1 = b - d * 22, b + d * 22
        right = dn.X > 0
        poly = [(e0.X, e0.Z), (e1.X, e1.Z), (e1.X + 22 if right else e1.X, zb + 7), (e0.X if right else e0.X - 22, zb + 7)]
        web = Solid.extrude(Face(Wire.make_polygon([(x, Y_H - 5, z) for x, z in poly], close=True)), Vector(0, 10, 0))
        hole = [(xm + sx * 41, Y_H + sx * 36) for sx in (-1, 1)]
        base = cut(blk(xm, Y_H, zb + 4, 112, 106, 8), *[blk(x, y, zb + 4, 24, 11, 20) for x, y in hole])
        rm.add(f"Pipe shoe {'FG-104' if right else 'NW-204'}", fuse(base, web), mat="304L", note="Carries the weight of the spool. The slotted holes and the PTFE pad let it move a few millimetres with the engine.")
        slide.append(Location((xm, Y_H, zb - 3)))
        bz += [Location((x, y, zb + 8)) for x, y in hole]
        post_ += [cut(blk(xm, Y_H, zb - 9, 130, 124, 12), *[cyl(5.5, 40, at=(x, y, zb - 30)) for x, y in hole]), arm((xm, -1551, zb - 45), (xm, Y_H + 20, zb - 45), 40, 60, 5)]
    rm.std("PTFE-2", "PTFE slide pad, 112 x 106", lambda: cut(box(-56, 56, -53, 53, 0, 3), *[blk(sx * 41, sx * 36, 1, 26, 13, 12) for sx in (-1, 1)]), slide, mat="FABRIC", kind="buy")
    s.items["PTFE-2-R"].spec = "PTFE sheet, 3 mm"
    bolts(rm, 10, bz, grip=23)
    so = [(x, y) for x in (4135, 4345) for y in (-1635, -1575)]
    post_ += [hss(120, 80, 5, 1630 - 15 - 12).moved(Location((4240, -1590, 12))), blk(4240, -1590, 1617, 120, 80, 4), box(4108, 4372, -1660, -1548, 0, 12)]
    rm.add("Gas and water spool post", cut(fuse(*post_), *[cyl(6.8, 40, at=(x, y, -10)) for x, y in so]), mat="A500C", note="Four bolts into floor sockets. It is taken out after the two spools.")
    floor_sockets(s, rm, 12, [Location((x, y, 12)) for x, y in so], 12)
    # gas left behind the closed valve: seat to outlet face, hose, spool
    ar = lambda n: math.pi / 4 * (OD[n] - 2 * WALL["40"][n]) ** 2
    a2, a3 = ar(2), ar(3)
    MODEL["trapped_l"] = (53 * math.pi / 4 * 51**2 * 1.4 + (hz["FG-104"] + 84) * math.pi / 4 * 50.8**2 + 2 * (GASKET + flange_len(2, 600)) * a2 + (sf - A) * a2
                          + math.pi / 2 * A * (a2 + a3 + math.sqrt(a2 * a3)) / 3 + (yg - Y_H - A) * a3) * 1e-6
    return hz


def oil_set(s, rm):
    """Removable: the four oil lines from the forward break flanges to ENG-N3 to N6, with hoses, on one frame."""
    ln = {k: line(s, k) for k in LANES}
    hz = {}
    for k, (nz, yl) in LANES.items():
        (xn, yn, zn), _, nps, cls = NOZ[nz]
        q = ln[k]
        oil = k[0] == "E"
        q.run([(X_FWD, yl, Z_LANE), (xn, yl, Z_LANE)] + ([(xn, Y_RISE, Z_LANE)] if yl != Y_RISE else []) + [(xn, Y_RISE, Z_BASE[k] - (0 if oil else SAE_LEN))], [],
              start="onto", end="flange" if oil else "weld", explode=OUT)
        red = {"EO-301": -1440.0, "EO-302": None, "HS-401": -1430.0, "HS-402": -1440.0}[k]
        zj = {"EO-301": 1095.0, "EO-302": 1000.0, "HS-401": 1130.0, "HS-402": 1030.0}[k]
        q.run([(xn, yn, zn), (xn, Y_RISE, zn), (xn, Y_RISE, zj + (0 if oil else SAE_LEN))], [Red((xn, red, zn), q.nps)] if red else [], start="onto", end="flange" if oil else "weld", nps=nps, explode=OUT)
        if oil:
            hz[k] = flanged_hose(q, (xn, Y_RISE, Z_BASE[k]), (xn, Y_RISE, zj), "", OUT)
            continue
        for z in (zj, Z_BASE[k]):                       # hydraulic hoses have SAE split flanges
            sae_joint(rm, frame((xn, Y_RISE, z), (0, 0, -1 if z == zj else 1), (0, 1, 0)), q.nps, q.sch, "A106B")
        z0, z1, od = Z_BASE[k] + SAE_LEN, zj - SAE_LEN, OD[q.nps]
        s.add(f"Flexible hose {k}", hose_body(od + 9, od - 2 * WALL[q.sch][q.nps], z1 - z0, od + 15, 42), Location((xn, Y_RISE, z0)), mat="RUBBER", kind="buy", explode=OUT, note=q.label + " Four spiral wire hose, SAE 100R12.",
              spec="Wire reinforced rubber hose, SAE 100R12")
        q.legs.append(dict(nps=q.nps, length=z1 - z0, bends=0, k=0.3, trapped=False))
        hz[k] = z1 - z0 - 84

    # ladder on the floor, two posts and a beam under the spools
    zc, beam, yb = ZS - 25, 1080.0, -1515.0
    cx, px = (2440.0, 2830.0, 3130.0), (3230.0, 3780.0)      # lane supports, posts. The posts stand clear of the guard rail of the door landing.
    m = lambda a, b: arm((*a, zc), (*b, zc), 50, 50, 4)
    fr = [m((x, -2251), (x, -1589)) for x in cx] + [m((x, -2251), (x, yb - 39)) for x in px] + [m((2415, -2275), (3805, -2275)), m((2415, -1565), (px[0] - 39, -1565)), m((px[0] + 39, -1565), (px[1] - 39, -1565))]
    fr += [m((3538, -1800), (px[1] - 24, -1800)), m((3638, -1900), (px[1] - 24, -1900))]
    so = []
    for x, y in ((2440, -1590), (2440, -2275), (px[0], -2275), (px[1], -2275)):
        fr += [hss(50, 50, 4, ZS - 57).moved(Location((x, y, 8))), blk(x, y, 4, 150, 70, 8)]
        so += [(x - 55, y, 8), (x + 55, y, 8)]
    for x in px:
        fr += [hss(80, 80, 5, beam - 80 - 12 + 1).moved(Location((x, yb, 12))), box(x - 78, x + 78, -1562, -1470, 0, 12)]
        so += [(x - 58, -1500, 12), (x + 58, -1500, 12)]
    fr += [arm((3180, yb, beam - 40), (3840, yb, beam - 40), 100, 80), lift_eye(3212, yb, beam), lift_eye(3802, yb, beam), lift_eye(2440, -2275, ZS), lift_eye(3780, -2275, ZS)]
    slide, keep = [], []
    for k, (x, y, z, n) in {"EO-301": (3300, -1528, 1250, 2), "EO-302": (3450, -1500, 1150, 2), "HS-401": (3600, -1491, 1250, 1.5), "HS-402": (3700, -1547, 1150, 2)}.items():
        zt = z - K4 - 3                                 # underside of the sliding clamp plate less the PTFE sheet
        if zt - beam > 20:
            fr.append(hss(60, 60, 4, zt - 12 - beam).moved(Location((x, y, beam))))
        fr.append(blk(x, y, zt - 6, 150, 62, 12))
        slide.append(Location((x, y, zt)))
        clamps(rm, OD[n], Location(Plane((x, y, z), x_dir=(-1, 0, 0), z_dir=(0, 1, 0))), ln[k].hot)
        keep += [blk(x + sx * 72.5, y, zt + 9, 5, 50, 18) for sx in (-1, 1)]
    s.add("Oil pipe frame, removable", cut(fuse(*fr, *keep), *[cyl(6.8, 40, at=(x, y, -10)) for x, y, _ in so]), mat="A500C", explode=OUT,
          note="Holds the four oil lines, their hoses and spools as one piece. Unbolted from the floor sockets it is lifted out by its four eyes, once the door landing is away.")
    for t in (8, 12):
        floor_sockets(s, rm, 12, [Location((x, y, t)) for x, y, h in so if h == t], t)
    s.std("PTFE-1", "PTFE slide pad", lambda: box(-62, 62, -26, 26, 0, 3), slide, mat="FABRIC", kind="buy", explode=OUT, note="The pipe slides on this as the engine warms and grows, so no force goes into the engine flange.")
    s.items["PTFE-1"].spec = "PTFE sheet, 3 mm"
    for k, q in ln.items():
        for x in cx:
            clamps(rm, OD[q.nps], frame((x, LANES[k][1], Z_LANE), (1, 0, 0), (0, 1, 0)), q.hot)
    clamps(rm, OD[1.5], frame((3600, -1800, Z_LANE), (0, 1, 0), (-1, 0, 0)))
    clamps(rm, OD[2], frame((3700, -1900, Z_LANE), (0, 1, 0), (-1, 0, 0)))
    for k, d in (("EO-301", 1), ("EO-302", -1), ("HS-401", 1), ("HS-402", -1)):
        ln[k].markers([((2640, LANES[k][1], Z_LANE), (d, 0, 0))], explode=OUT)
    return hz


def interconnect(s):
    overhead(s)
    under_steps(s)
    rm = Tag(s, "-R", OUT)
    MODEL["hoses"] = {**gas_water_set(s, rm), **oil_set(s, rm)}
    joints = [(v[2], v[3]) for v in NOZ.values()] + [(C.LINES[k][0], C.LINES[k][2]) for k in ("FG-104", "NW-204", *LANES)]
    MODEL.update(exit_joints=len(joints), exit_studs=sum(FLANGE[c][n][4] for n, c in joints), exit_floor_bolts=sum(len(i.mats) for k, i in s.items.items() if k.startswith("SKT-")))


def exit_clearance(s):
    """Distance from the nearest part that stays to layout.ENGINE_EXIT, mm, and its name. Negative: it stands in the path."""
    lo, hi = np.array(L.ENGINE_EXIT).T
    best = (1e9, "")
    for it in s.items.values():
        if tuple(it.explode) == OUT:
            continue
        b = it.shape.bounding_box()
        c = np.array(np.meshgrid((b.min.X, b.max.X), (b.min.Y, b.max.Y), (b.min.Z, b.max.Z))).reshape(3, -1)
        for m in it.mats:
            p = m[:3, :3] @ c + m[:3, 3:4]
            a, z = p.min(1), p.max(1)
            if z[2] > 0.5:                              # the floor sockets are flush
                best = min(best, (float(np.maximum(lo - z, a - hi).max()), it.name))
    return best


# ================================================================ assembly
def say_once(self, text):
    """Milestone lines go to the customer's screen once, not again on every rebuild."""
    feed = live.DATA / "_feed" / f"{self.key}.jsonl"
    old = feed.read_text(encoding="utf-8") if feed.exists() else ""
    if json.dumps(text) not in old:
        live.say(self.key, text)
    print(f"[{self.key}] {text}", flush=True)


def model_data(s, kg):
    """What the calculations need to know about the parts as drawn."""
    vol = lambda t, wall_, lo, hi: (t[0][1] - t[0][0] - 2 * wall_) * (t[1][1] - t[1][0] - 2 * wall_) * (hi - lo) * 1e-6
    area2 = math.pi / 4 * (OD[2] - 2 * WALL["40"][2]) ** 2
    MODEL["exit_gap"], MODEL["exit_nearest"] = exit_clearance(s)
    MODEL.update(
        lines={ln.no: dict(legs=ln.legs, sch=ln.sch) for ln in Line.ALL}, slider_kg=s.items["SV-2-600-sliding-tube"].mass,
        module_l=sum(g["length"] for g in line(s, "FG-103").legs) * area2 * 1e-6, element_len=ELEMENT, vessel_area=math.pi * 0.4064 * 1.45 + 0.35, mast_step=2600.0,
        water_min_z=WATER_LEVEL[0], pump_z=Z_PUMP - 75, suction_m=(8110 - XP) / 1000 + (850 - 365) / 1000 + (-2890 - YB + 355) / 1000, water_tank_l=vol(WT, 4, *WATER_LEVEL),
        oil_tank_l=vol(OT, 4, OT[2][0] + 4, OIL_LEVEL[1]), oil_min_z=OIL_LEVEL[0], core_area=COOL[0] * COOL[1] * 1e-6, core_t=COOL[2], start_tank_l=vol(ST, 6, ST[2][0] + 6, START_LEVEL),
        co2_main=len(MAIN_X), co2_ext=len(EXT_X), module_kg=kg, span_m=(135 + 210 + 940 + 120 + 298 + 310) / 1000,
        oil_pan_l=(OX1 - OX0 - 12) * (Y_EDGE - Y_REAR - 12) * (RIM_OIL - Z_FLOOR) * 1e-6)
    (kit.BUILD / "modules").mkdir(parents=True, exist_ok=True)
    (kit.BUILD / "modules" / "model.json").write_text(json.dumps(MODEL, indent=1, default=float), encoding="utf-8")
    rows = []
    for ln in Line.ALL:
        nps, sch, cls, mat, service, flow, pd, td, *_ = C.LINES[ln.no]
        rows.append(dict(line=ln.no, nps=nps, schedule=sch, rating=cls, material=mat, service=service, flow=flow, design_bar_g=pd, design_c=td, length_m=round(ln.length() / 1000, 2)))
    rows.sort(key=lambda r: r["line"])
    (kit.BUILD / "modules" / "line_list.json").write_text(json.dumps(rows, indent=1), encoding="utf-8")
    return rows


def build(only=None):
    s = Sub("modules", "MD", explode=(0, 0, 0))
    s.say, s._publish = types.MethodType(say_once, s), types.MethodType(publish, s)
    PIPE_MESH.clear()
    Line.ALL.clear()
    MODEL.clear()
    todo = {"fuel": fuel_module, "water": water_module, "oil": oil_module, "co2": co2_rack, "pipes": interconnect}
    kg = {}
    for k, fn in todo.items():
        if only is None or k in only:
            t, m0 = time.time(), s.total_mass()
            fn(s)
            kg[k] = s.total_mass() - m0
            print(f"    {k}: {time.time() - t:.1f} s, {kg[k]:.0f} kg, {len(s.items)} designs so far", flush=True)
    s.close()
    if only is None:
        model_data(s, {k: v for k, v in kg.items() if k in ("fuel", "water", "oil", "co2")})
        C.run(MODEL)
    return s


if __name__ == "__main__":
    build()
