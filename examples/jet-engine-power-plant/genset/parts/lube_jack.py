"""Jacking oil set of the main oil system: lifts the generator shaft on oil before the barring gear turns it.

One motor, one high pressure pump, a manifold with a relief valve, and for each bearing a flow control valve, a shut-off valve, a
check valve and a pressure transmitter. Sizes and pressures come from JACK in calc/lube.py.
"""
from __future__ import annotations

from ..kit import *
from ..kit import _hex
from ..calc import lube as H
from . import lube_pipe as P

J = H.JACK
FRAME, FLOOR, DECK = 132, 195.0, 248.0                                    # motor size, module floor, top of the set's own base
X0, YM, ZM = -5250.0, -4420.0, DECK + MOTOR[132][0]                       # motor shaft shoulder; shaft runs toward +X
YV, XV = -4165.0, dict(exciter=-5430.0, drive=-5310.0)                    # valve stacks
AXIS = 17.0                                                               # tube centre above the surface its clamp stands on
OFF = "Stops the barring gear motor: it may start, and keep turning, only while both bearings report jacking pressure."


def tube(pts, od, wall, r=20.0):
    return sweep_tube(pts, od, od - 2 * wall, r=r)


def clamps(s, od, locs):
    """Two-bolt tube clamps. locs: on the steel, +Z away from it, +X along the tube."""
    across = [Location((0, k * 13.5, 0)) for k in (-1, 1)]
    base = holes(box(-14, 14, -20, 20, 0, 6), [q * Location((0, 0, 6)) for q in across], 6.3, 7)
    block = box(-14, 14, -20, 20, 6, 28)
    block = cut(holes(block, [q * Location((0, 0, 28)) for q in across], 6.6, 23), rod(od + 0.1, 40).moved(Location((-20, 0, AXIS), (0, 90, 0))))
    s.std("TC-base", "Tube clamp weld plate", lambda: base, locs, mat="A36", kind="buy")
    s.std(f"TC-{od:.0f}", f"Tube clamp, {od:.0f} mm tube", lambda: block, locs, mat="EPOXY", kind="buy", note="Plastic jaws, so the tube is not worn where it is held.")
    bolts(s, 6, [q * a * Location((0, 0, 28)) for q in locs for a in across], nut=False, L=25, washers=False)


def pump_unit(s):
    h, d, ln, sd, sl, a, b, _ = MOTOR[FRAME]
    m = Location((X0, YM, ZM))
    x0, x1, y0, y1 = -5665.0, -5015.0, -4575.0, -4090.0
    feet = [Location((X0 - ln / 2 + i * b / 2, YM + k * a / 2, DECK + 16)) for i in (-1, 1) for k in (-1, 1)]
    base = fuse(box(x0, x1, y0, y1, DECK - 8, DECK), box(x0, x1, y0, y0 + 6, FLOOR, DECK - 8), box(x0, x1, y1 - 6, y1, FLOOR, DECK - 8), box(x0, x0 + 6, y0 + 6, y1 - 6, FLOOR, DECK - 8), box(x1 - 6, x1, y0 + 6, y1 - 6, FLOOR, DECK - 8))
    base = cut(base, rod(2 * h + 12, 100).moved(Location((x0 - 5, YM, ZM), (0, 90, 0))))      # room for the fan cowl
    s.add("Jacking pump base", holes(base, [Location((q.position.X, q.position.Y, DECK)) for q in feet], 11, 10), mat="A36", note="Folded plate, welded to the module floor.")
    P.motor_set(s, FRAME, m, "Jacking pump motor", f"{J['motor']} kW, 4 pole")
    bolts(s, 10, feet, grip=24)
    lie = lambda q, x: q.moved(Location((X0 + x, YM, ZM), (0, 90, 0)))
    tb = lambda od, idd, l: cut(rod(od, l), rod(idd, l + 2).moved(Location((0, 0, -1))))
    foot = box(X0 + 116, X0 + 126, YM - 80, YM + 80, DECK, ZM)
    foot = fuse(cut(foot, lie(rod(100.4, 40), 100)), box(X0 + 126, X0 + 176, YM - 80, YM + 80, DECK, DECK + 8))
    s.add("Jacking pump bracket", foot, mat="A36", note="Welded to the base. Carries the pump in line with the motor.")
    s.add("Jacking pump coupling", fuse(lie(tb(66, sd + 0.2, 78), 6), lie(tb(66, 22.2, 28), 84)), mat="GJL-250", kind="buy", note="Runs under the yellow guard.")
    s.add("Jacking pump coupling guard", fuse(lie(tb(110, 104, 104), 9), box(X0 + 40, X0 + 80, YM - 3, YM + 3, DECK, ZM - 53)), mat="PANEL", finish="yellow")
    pump = fuse(lie(rod(22, 32), 84), lie(rod(130, 12), 128), lie(rod(100, 108), 116))
    pump = cut(pump, lie(rod(16.1, 16), 209), rod(12.1, 14).moved(Location((X0 + 180, YM + 51, ZM), (90, 0, 0))))
    s.add("Jacking pump", pump, mat="GJS-400", kind="buy", mass=11.0, note=f"Axial piston pump, {J['pump']:.0f} L/min, takes oil that has already been through the 10 micron filters. It must not run unless the oil system is up to pressure. {OFF}")
    # manifold on its stand
    zb = (ZM - 30, ZM + 30)
    xa, xb = -5480.0, -5260.0
    s.add("Jacking oil manifold stand", box(xa + 30, xb - 30, YV - 20, YV + 20, DECK, zb[0]), mat="A36")
    block = box(xa, xb, YV - 35, YV + 35, *zb)
    y_ret = YV + 35
    block = cut(block, rod(12.1, 14).moved(Location((xb - 14, YV, ZM), (0, 90, 0))), rod(12.1, 14).moved(Location((-5355.0, y_ret - 14, ZM), (-90, 0, 0))),
                rod(8, 190).moved(Location((xa + 20, YV, ZM), (0, 90, 0))))
    s.add("Jacking oil manifold", block, mat="316L", note="Shares the pump's oil between the two bearings.")
    rv = fuse(rod(40, 40), _hex(36, 22).moved(Location((0, 0, 40))), rod(20, 24).moved(Location((0, 0, 62))))
    s.add("Jacking oil relief valve", rv, frame((xa, YV, ZM), (-1, 0, 0)), mat="316L", kind="buy", note=f"Opens at {J['relief']:.0f} bar and sends the oil back to the tank.")
    s.add("Jacking oil tube, pump to manifold", tube([(X0 + 180, YM + 38, ZM), (X0 + 180, YV, ZM), (xb - 13, YV, ZM)], 12.0, 2.0, 25.0), mat="316L", spec="12 x 2 mm seamless 316L")
    # one stack for each bearing
    z = zb[1]
    st = [Location((x, YV, z)) for x in XV.values()]
    s.add("Jacking oil flow control valve", fuse(box(-20, 20, -20, 20, 0, 55), rod(26, 30).moved(Location((0, -20, 30), (90, 0, 0)))), st, mat="316L", kind="buy", note=f"Holds {J['pump'] / 2:.1f} L/min to each bearing whatever the load, so the lighter bearing cannot take all the oil.")
    s.add("Jacking oil shut-off valve", fuse(box(-19, 19, -19, 19, 55, 105), rod(10, 14).moved(Location((0, -19, 80), (90, 0, 0))), box(-6, 6, -36, -33, 74, 150)), st, mat="316L", kind="buy", note="Locked open in service.")
    s.add("Jacking oil check valve", _hex(27, 45).moved(Location((0, 0, 105))), st, mat="316L", kind="buy", note="Keeps the bearing's own running pressure out of the pump.")
    s.add("Jacking oil outlet block", cut(box(-20, 20, -20, 20, 150, 190), rod(10.1, 15).moved(Location((0, 0, 176)))), st, mat="316L")
    add_transmitter(s, [q * frame((0, 20, 170), (0, 1, 0), (1, 0, 0)) for q in st], f"Jacking oil pressure at one generator bearing. {OFF}")
    return z + 177.0, (-5355.0, y_ret, ZM)


def build(s, R, spot):
    """R: runs drawn by parts/lube.py; spot: its finder for points on a run."""
    ports = H.JACK["ports"]
    z0, ret = pump_unit(s)
    stands = []
    k12 = lambda t: s.add(t[0], tube(t[1], 12.0, 1.5), mat="316L", spec="12 x 1.5 mm seamless 316L", note=t[2])
    # filtered suction from the riser of line 111
    v = R["jack_in"]
    valve = fuse(_hex(36, 30), rod(30, 40).moved(Location((0, 0, 30))), box(-5, 5, 18, 22, 20, 100), rod(10, 6).moved(Location((0, 13, 45), (-90, 0, 0))))
    s.add("Jacking pump suction valve", cut(valve, rod(16.1, 15).moved(Location((0, 0, 56))), rod(12, 60).moved(Location((0, 0, -1)))), v, mat="316L", kind="buy")
    a, b = ((v * Location((0, 0, d))).position for d in (57.0, 125.0))
    s.add("Jacking pump suction tube", tube([tuple(a), tuple(b), (b.X, b.Y, ZM), (-4950.0, b.Y, ZM), (-4950.0, YM, ZM), (X0 + 210, YM, ZM)], 16.0, 1.5, 32.0), mat="316L", spec="16 x 1.5 mm seamless 316L",
          note=f"Line 117: filtered oil at 2.3 bar, {J['pump']:.0f} L/min.")
    stands += [(16, (x, b.Y), ZM, (1, 0, 0)) for x in (-4210.0, -4850.0)]
    # relief return to the spill line
    e, zr = R["jack_ret"].position, 262.0
    k12(("Jacking oil relief return tube", [(ret[0], ret[1] - 13, ret[2]), (ret[0], -4045.0, ret[2]), (ret[0], -4045.0, zr), (-5090.0, -4045.0, zr), (-5090.0, e.Y, zr), (e.X, e.Y, zr), (e.X, e.Y, e.Z - 14)], "Line 118: back to the tank through the spill line."))
    s.add("Relief return fitting", cut(rod(21.3, 15).moved(Location((0, 0, -15))), rod(12.1, 17).moved(Location((0, 0, -16)))), Location(tuple(e)), mat="316L", kind="buy")
    stands += [(12, (-5090.0, -3750.0), zr, (0, 1, 0)), (12, (-5090.0, e.Y - 100), zr, (0, 1, 0)), (12, (e.X - 100, e.Y), zr, (1, 0, 0))]
    # pressure tubes: along the gauge tube carrier, up, beside line 111 through the wall, along a rail on the pipe rack, over the drain header, up to the ports
    yc = -3914.6 - AXIS
    top = 2200.0 - OD[4] / 2 - 10 - 35 + AXIS                             # tubes lie on the pipe support arm across the module
    zc, xr, xw = dict(exciter=1138.0, drive=1082.0), dict(exciter=-4262.0, drive=-4190.0), dict(exciter=-4075.0, drive=-3885.0)
    zj = dict(exciter=top, drive=top - 50.0)
    y_rail, z_rail, y_drop, z_low = -1160.0 + 4 + AXIS + 1, 1500.0, -380.0, 1060.0
    held = []
    for n, (key, (xp, yp, zp)) in enumerate(ports.items()):
        x = XV[key]
        pts = [(x, YV, z0), (x, YV, zc[key]), (x, yc, zc[key]), (xr[key], yc, zc[key]), (xr[key], yc, zj[key]), (xw[key], yc, zj[key])]
        if zj[key] < top:
            pts.append((xw[key], yc, top))
        pts += [(xw[key], y_rail, top), (xw[key], y_rail, z_rail), (xp, y_rail, z_rail), (xp, y_drop, z_rail), (xp, y_drop, z_low), (xp, yp, z_low), (xp, yp, zp - 365.0)]
        s.add(f"Jacking oil pressure tube, {key} end", tube(pts, J["od"], J["wall"]), mat="316L", spec=f"{J['od']:.0f} x {J['wall']} mm seamless 316L",
              note=f"Line {119 + n * 6}: {J['need']} L/min at 70 bar while turning, up to {J['lift']:.0f} bar to break the shaft loose.")
        held += [frame((q, yc + AXIS, zc[key]), (0, -1, 0), (1, 0, 0)) for q in (-5200.0, -4640.0, -4420.0)]
        held.append(frame((xr[key], yc - AXIS, 1650.0), (0, 1, 0), (0, 0, 1)))
        held += [frame((xw[key], q, top + AXIS), (0, 0, -1), (0, 1, 0)) for q in HANG]
        held.append(frame((xw[key], -2596.0, top - AXIS), (0, 0, 1), (0, 1, 0)))
        span = sorted((xw[key], xp))
        m = max(2, math.ceil((span[1] - span[0] - 180) / 750))
        held += [frame((span[0] + 85 + (span[1] - span[0] - 190) * i / m, y_rail - AXIS, z_rail), (0, 1, 0), (1, 0, 0)) for i in range(m + 1)]
        held += [frame((xp - AXIS, y_drop, q), (1, 0, 0), (0, 0, 1)) for q in (1430.0, 1130.0)]
        held += [frame((xp, q, z_low - AXIS), (0, 0, 1), (0, 1, 0)) for q in (150.0, 600.0)]
    clamps(s, J["od"], held)
    hose = fuse(rod(17, 281).moved(Location((0, 0, 42))), _hex(22, 42), _hex(22, 42).moved(Location((0, 0, 323))))
    s.add("Jacking oil hose, non-conducting", hose, [Location((x, y, z - 365.0)) for x, y, z in ports.values()], mat="EPOXY", kind="buy", spec="SAE 100R8, aramid braid without wire, 345 bar",
          note="No metal in the hose wall, so shaft current cannot pass from the insulated exciter end bearing to the pipework. The drive end uses the same hose.")
    s.add("Jacking tube union", cut(_hex(22, 46), rod(J["od"] + 0.1, 48).moved(Location((0, 0, -1)))), [frame((x, -2440.0, top), (0, 1, 0)) for x in xw.values()], mat="316L", kind="buy",
          note="The tubes part here when the module is lifted away.")
    # steel
    s.add("Riser clamp bar", box(-4290, -4150, yc - AXIS - 10, yc - AXIS, 1630, 1670), mat="A36", note="Welded to the frame post.")
    r4 = OD[4] / 2
    plate = holes(box(-125, 125, -20, 20, -11, 0), [Location((k * (r4 + 6), 0, 0)) for k in (-1, 1)], 14, 12)
    s.add("Jacking tube hanger", plate, [Location((-3980.0, y, 2200.0 - r4)) for y in HANG], mat="A36", note="Hung under the oil supply pipe. Carries both pressure tubes.")
    for y in HANG:
        P.clamp(s, R["111"], spot(R["111"], "y", y, 2200.0), (0, 0, -1), 11.0)
    xs = sorted(p[0] for p in ports.values())
    rail = fuse(box(xs[0] - 10, xs[1] + 10, -1160, -1155, z_rail - 28, z_rail + 22), box(xs[0] - 10, xs[1] + 10, -1155, -1110, z_rail - 28, z_rail - 23))
    s.add("Jacking tube rail 50 x 50 x 5", rail, mat="A36", note="Welded to the pipe rack posts.")
    post = lambda h: hss(40, 40, 4.0, h - 8)
    tall = [Location((x - AXIS - 20, y_drop, 758)) for x, _, _ in ports.values()]
    low = [Location((x, y, 758)) for x, _, _ in ports.values() for y in (150.0, 600.0)]
    s.add("Jacking tube post, tall", post(770.0), tall, mat="A500C")
    s.add("Jacking tube post, low", post(z_low - AXIS - 750), low, mat="A500C")
    s.add("Jacking tube post foot", box(-45, 45, -45, 45, 0, 8), [q * Location((0, 0, -8)) for q in tall + low], mat="A36", note="Fillet welded to the steel below.")
    heights = {}
    for od, (x, y), z, d in stands:
        clamps(s, float(od), [frame((x, y, z - AXIS), (0, 0, 1), d)])
        heights.setdefault(z - AXIS - FLOOR, []).append(Location((x, y, FLOOR)))
    for h, locs in heights.items():
        s.add(f"Tube stand, {h:.0f} high", hss(40, 40, 4.0, h), locs, mat="A500C", note="Welded to the module floor.")
    return [dict(line=119 + 6 * n, wall="driven room, left wall", at=[xw[k], round(top, 1)], pipe_od=J["od"], opening=J["od"] + 1.0) for n, k in enumerate(ports)]


HANG = (-3800.0, -3300.0, -1900.0)                                        # where both tubes hang from line 111
