"""Air cooled oil cooler: two upright finned tube bundles on the sides of a walk-in plenum, two fans on a raised hood.

Hot oil enters the inner tube row and works its way outward against the air, so the coldest oil meets the coldest air.
Sizes come from COOLER in calc/lube.py, where the heat transfer is worked out.
"""
from __future__ import annotations

from ..kit import *
from ..calc import lube as H
from . import lube_pipe as P

C = H.COOLER
YC = 5900.0                                             # middle of the unit
ROWS, HIGH, PT, PR = C["rows"], C["high"], C["pitch"], C["row_pitch"]
TS_F, TS_R = 1955.0, 6335.0                             # bundle side faces of the tube sheets, front (pipe end) and rear
T_SH, DEEP = 20.0, 100.0                                # tube and plug sheet thickness, inside depth of the header boxes
FRAME, PACK = 250, 36.0                                 # fan motors; gap behind their plate for the foot nuts
PLUG_D = 27.0                                           # hole for a header plug
ROW1 = 4755.0                                           # outermost tube row, -Y bundle
Z_TUBE = 540.0                                          # lowest tube
Z_BED, Z_BOX, Z_TOP = 480.0, 2802.0, 2840.0             # bundle seat, top of the header boxes, top of the bundles
Z_DECK, RING_H = 3200.0, 320.0                          # fan deck. It stands on a hood so that air can spread from the plenum to the wider fans
X_END = TS_R + 2 * T_SH + DEEP                          # the hood reaches over the far header boxes
XF = [TS_F + (X_END - TS_F) * k / 4 for k in (1, 3)]
X_MID = (XF[0] + XF[1]) / 2                             # wall between the two fans
R_RING = C["fan_d"] * 500.0
XH = TS_F - T_SH - DEEP / 2                             # middle of the front header boxes
POST_X = (2000.0, X_MID - 41.5, 6290.0)
STUB = 390.0                                            # hot nozzles end above the deck, clear of its edge
RAIL_Y = 799.0                                          # posts and top rails, either side of the middle
WIDE = 62.0                                             # extra width of the end compartments that take the nozzles
NOZ_IN = (ROW1 + (ROWS - 1) * PR + (WIDE + 26 - 22) / 2)
NOZ_OUT = (ROW1 - (WIDE + 26 - 22) / 2)
mirror = lambda y: 2 * YC - y


def row_y(k):
    return ROW1 + k * PR


def tube_spots():
    """(row, y, z) of every tube in the -Y bundle; every other row is shifted half a pitch."""
    return [(k, row_y(k), Z_TUBE + j * PT + (PT / 2 if k % 2 else 0)) for k in range(ROWS) for j in range(HIGH)]


@memo
def finned_tube(length, bare, od, wall, fin):
    ro, ri, rf = od / 2, od / 2 - wall, fin / 2
    return rev([(0, ri), (0, ro), (bare, ro), (bare, rf), (length - bare, rf), (length - bare, ro), (length, ro), (length, ri)])


@memo
def drilled_sheet(t, y0, y1, z0, z1, d, spots, sides=0):
    """Upright plate in the YZ plane, thickness along +X from 0, with one hole per tube. sides: draw the holes as polygons, for the screen."""
    outer = Wire.make_polygon([(0, y0, z0), (0, y1, z0), (0, y1, z1), (0, y0, z1)], close=True)
    if sides:
        c = [(d / 2 * math.cos(2 * math.pi * i / sides), d / 2 * math.sin(2 * math.pi * i / sides)) for i in range(sides)]
        cuts = [Wire.make_polygon([(0, y + a, z + b) for a, b in c], close=True) for y, z in spots]
    else:
        cuts = [Wire.make_circle(d / 2, Plane((0, y, z), x_dir=(0, 1, 0), z_dir=(1, 0, 0))) for y, z in spots]
    return Solid.extrude(Face(outer, cuts), Vector(t, 0, 0))


def header_box(s, end, x0, y0, y1, splits, spots, out, nozzles=False):
    """Header boxes of both bundles at one end, plate by plate. x0: side of the box facing the tubes; out: -1 for the pipe end, +1 for the far end;
    y0, y1: inside width at the -Y bundle. The +Y bundle uses the same plates turned round, so every plate is one design."""
    TP, TE = 16.0, 20.0                                    # side plates; top and bottom plates
    x = lambda a, b: tuple(sorted((x0 + out * a, x0 + out * b)))
    turn = lambda a, b: [Location(), Location((a + b, 2 * YC, 0), (0, 0, 180))]
    for nm, a, d, note, ex in ((f"Header tube sheet, {end}", 0.0, C["tube"] + 0.2, "The tubes are rolled into these holes. " + ("Free to slide on its seat as the tubes warm up." if out > 0 else ""), 0),
                               (f"Header plug sheet, {end}", T_SH + DEEP, PLUG_D, "One threaded hole opposite each tube.", 600 * out)):
        q = x(a, a + T_SH)
        at = Location((q[0], 0, 0))
        s.screen[nm] = drilled_sheet(T_SH, y0 - TP, y1 + TP, Z_BED, Z_BOX, d, spots, sides=6).moved(at)
        s.add(nm, drilled_sheet(T_SH, y0 - TP, y1 + TP, Z_BED, Z_BOX, d, spots).moved(at), turn(*q), mat="A572-50", finish="green", note=note.strip(), explode=(ex, 0, 0))
    xa, xb = x(T_SH, T_SH + DEEP)
    both = [q * Location((xa, 0, 0)) for q in turn(xa, xb)]
    s.add(f"Header side plate, {end}", box(0, DEEP, 0, TP, Z_BED, Z_BOX), [q * Location((0, y, 0)) for q in both for y in (y0 - TP, y1)], mat="A572-50", finish="green")
    yc, w = (y0 + y1) / 2, y1 - y0
    lid = box(0, DEEP, -w / 2, w / 2, 0, TE)
    if nozzles:
        lid = cut(lid, rod(OD[3] - 2 * WALL["40"][3], 60).moved(Location((DEEP / 2, NOZ_IN - yc, -20))))
    ends = [Location((0, yc, Z_BOX - TE)), Location((0, yc, Z_BED + TE), (180, 0, 0))]
    s.add(f"Header top and bottom plate, {end}", lid, [q * e for q in both for e in ends], mat="A572-50", finish="green",
          note="Hot oil enters through the top plate, cooled oil leaves through the bottom one." if nozzles else "")
    s.add(f"Header pass plate, {end}", box(0, DEEP, -5, 5, Z_BED + TE, Z_BOX - TE), [q * Location((0, y, 0)) for q in both for y in splits], mat="A572-50", finish="green",
          note="Sends the oil through one row of tubes at a time, six passes in all.")


@memo
def fan_blade(r0, r1, c0, c1, a0, a1, t=0.12):
    """One adjustable blade: three flat-bottomed sections lofted from root to tip. Span along +X, axis of rotation Z."""
    w = []
    for f in (0.0, 0.5, 1.0):
        r, c, a = r0 + f * (r1 - r0), c0 + f * (c1 - c0), math.radians(a0 + f * (a1 - a0))
        top = [(-0.5, 0.0), (-0.42, 0.055), (-0.25, 0.10), (0.0, 0.115), (0.25, 0.07), (0.5, 0.006)]
        bot = [(0.5, -0.004), (0.0, -0.006), (-0.42, -0.022)]
        pts = [(c * u, c * v) for u, v in top + bot]
        w.append(Wire.make_polygon([(r, u * math.cos(a) - v * math.sin(a), u * math.sin(a) + v * math.cos(a)) for u, v in pts], close=True))
    return Solid.make_loft(w, ruled=True)


def guard(r, wire=5.0, light=False):
    """Finger guard over a fan: concentric rings on radial bars. light: square wire, for the screen."""
    h = wire / 2
    rings = [rev([(-h, q), (0, q + h), (h, q), (0, q - h)], axis="z") if light else Solid.make_torus(q, h) for q in np.linspace(130, r, 15)]
    bar = box(0, r - 120, -3.5, 3.5, -3.5, 3.5) if light else Solid.make_cylinder(4, r - 120).moved(Location((0, 0, 0), (0, 90, 0)))
    bars = [bar.moved(Location((0, 0, -wire / 2 - 3.4), (0, 0, i * 30)) * Location((120, 0, 0))) for i in range(12)]
    disc = tube(270, 60, 3).moved(Location((0, 0, -wire / 2 - 10)))
    return Compound(rings + bars + [disc])


def small_valve_parts():
    """Half inch threaded ball valve with a plug, standing on a boss: seat at z = 0."""
    body = cut(fuse(rod(26, 62), rod(40, 30).moved(Location((0, 0, 16)))), rod(12, 70).moved(Location((0, 0, -1))))
    lever = fuse(P._up(10, 34, 0, 0, 31), box(-7, 7, 30, 34, 20, 110))
    plug = fuse(kit_hex(22, 9).moved(Location((0, 0, 62))), rod(11.9, 14).moved(Location((0, 0, 48))))
    return [("body", body, "316L"), ("lever", cut(lever, rod(40, 31).moved(Location((0, 0, 16)))), "A36"), ("plug", plug, "316L")]


def kit_hex(s, h):
    r = s / math.sqrt(3)
    return extrude_poly([(r * math.cos(math.radians(60 * i)), r * math.sin(math.radians(60 * i))) for i in range(6)], h)


def small_valve(sub, locs, note="Vent or drain, plugged when not in use."):
    for nm, s, mat in small_valve_parts():
        sub.std(f"VD-{nm}", f"Vent and drain valve 1/2 inch: {nm}", lambda s=s: s, locs, mat=mat, kind="buy", note=note)


def build(s: Sub):
    """Everything on the cooler up to its two connection points. Returns {"hot": (point, dir), "cold": (point, dir)} weld ends."""
    spots = tube_spots()
    flip_y = lambda y, k: y if k == 0 else mirror(y)
    # ---------------------------------------------------------------- tubes
    ln = (TS_R + T_SH + 3) - (TS_F - T_SH - 3)
    x0 = TS_F - T_SH - 3
    bare = (ln - C["finned"] * 1000) / 2
    kg = (math.pi / 4 * ((C["tube"] ** 2 - (C["tube"] - 2 * C["wall"]) ** 2)) * ln * 7.85e-6
          + C["fins_m"] * C["finned"] * math.pi / 4 * (C["fin"] ** 2 - C["tube"] ** 2) * C["fin_t"] * 2.70e-6)
    s.add("Finned cooler tube", finned_tube(round(ln, 2), round(bare, 2), C["tube"], C["wall"], C["fin"]),
          [Location((x0, flip_y(y, k), z)) for k in (0, 1) for _, y, z in spots], mat="6061", kind="buy", mass=kg, tol=1.2,
          spec="Steel tube 25.4 x 2.11, ASTM A179, with 57 mm aluminium fins, 10 per inch",
          note="The fins are drawn as a plain sleeve. A twisted strip inside each tube stirs the slow oil and triples the heat transfer.", explode=(0, 0, 0))
    # ---------------------------------------------------------------- header boxes
    yf0, yf1 = ROW1 - 22 - WIDE - 2, row_y(ROWS - 1) + 22 + WIDE + 2
    yr0, yr1 = ROW1 - 30, row_y(ROWS - 1) + 30
    flat = [(y, z) for _, y, z in spots]
    split_f = [(row_y(0) + row_y(1)) / 2, (row_y(2) + row_y(3)) / 2, (row_y(4) + row_y(5)) / 2]
    split_r = [(row_y(1) + row_y(2)) / 2, (row_y(3) + row_y(4)) / 2]
    pts = tuple((round(y, 3), round(z, 3)) for y, z in flat)
    header_box(s, "pipe end", TS_F, yf0, yf1, split_f, pts, -1, nozzles=True)
    header_box(s, "far end", TS_R, yr0, yr1, split_r, pts, 1)
    plug = fuse(kit_hex(36, 14).moved(Location((0, 0, 3))), rod(40, 3), rod(PLUG_D, 22).moved(Location((0, 0, -22))))
    for end, x, out in (("pipe end", TS_F - 2 * T_SH - DEEP, -1), ("far end", TS_R + 2 * T_SH + DEEP, 1)):
        s.add(f"Header plug, {end}", plug, [frame((x, flip_y(y, k), z), (out, 0, 0)) for k in (0, 1) for y, z in flat], mat="A105", kind="buy", tol=1.0, explode=(900 * out, 0, 0),
              note="One opposite each tube end, so any tube can be cleaned, rolled or plugged without cutting the box open.")
    # nozzles on the header boxes: short pipe and flange
    stub = lambda h: tube(OD[3], OD[3] - 2 * WALL["40"][3], h)
    up = [frame((XH, flip_y(NOZ_IN, k), Z_BOX), (0, 0, 1)) for k in (0, 1)]
    dn = [frame((XH, flip_y(NOZ_OUT, k), Z_BED), (0, 0, -1)) for k in (0, 1)]
    s.add("Cooler nozzle NPS 3, hot", stub(STUB), up, mat="A106B", finish="green")
    s.add("Cooler nozzle NPS 3, cold", stub(34), dn, mat="A106B", finish="green")
    hi, fl = STUB + flange_len(3), 34 + flange_len(3)
    s.std("FLG-3-150-40-A105", "Weld neck flange NPS 3 Class 150, ASME B16.5", lambda: flange(3, 150, "40"), [q * Location((0, 0, hi)) for q in up] + [q * Location((0, 0, fl)) for q in dn], mat="A105")
    # ---------------------------------------------------------------- frame
    yb = (ROW1 + row_y(ROWS - 1)) / 2
    xb0, xb1 = TS_F - 2 * T_SH - DEEP, TS_R + 2 * T_SH + DEEP
    beam = hss(100, 200, 6.0, xb1 - xb0)
    lie_x = lambda y, z: Location(Plane(origin=(xb0, y, z), x_dir=(0, 1, 0), z_dir=(1, 0, 0)))
    s.add("Cooler bed beam 200 x 100 x 6", beam, [lie_x(flip_y(yb, k), Z_BED - 100) for k in (0, 1)], mat="A500C")
    s.add("Bed beam end plate", box(-5, 0, -50, 50, -100, 100), [Location((x, flip_y(yb, k), Z_BED - 100)) for x in (xb0, xb1 + 5) for k in (0, 1)], mat="A36")
    legs = [(x, flip_y(yb, k)) for x in (POST_X[0], (TS_F + TS_R) / 2, POST_X[-1]) for k in (0, 1)]
    s.add("Cooler leg 100 x 100 x 6", hss(100, 100, 6.0, Z_BED - 200 - 16), [Location((x, y, 16)) for x, y in legs], mat="A500C")
    s.add("Cooler foot plate", P.base_plate(250.0, 250.0, 16.0, 18.0), [Location((x, y, 0)) for x, y in legs], mat="A36")
    s.std("AR-M16x160", "Anchor rod M16 x 160, set in the concrete with resin", lambda: stud(16, 160), [Location((x + i * 95, y + j * 95, -114)) for x, y in legs for i in (-1, 1) for j in (-1, 1)], mat="8.8")
    top = [Location((x + i * 95, y + j * 95, 16)) for x, y in legs for i in (-1, 1) for j in (-1, 1)]
    s.std("W-M16", "Washer M16, ISO 7089", lambda: washer(16), top, mat="8.8")
    s.std("N-M16", "Hex nut M16, ISO 4032", lambda: hex_nut(16), [q * Location((0, 0, 3)) for q in top], mat="8.8")
    y_in = yb + 50
    lie_y = lambda x, y, z: Location(Plane(origin=(x, y, z), x_dir=(1, 0, 0), z_dir=(0, 1, 0)))
    s.add("Cooler floor beam 100 x 100 x 5", hss(100, 100, 5.0, 2 * (YC - y_in)), [lie_y(x, y_in, Z_BED - 50) for x in POST_X], mat="A500C")
    s.add("Cooler floor plate", box(TS_F, TS_R, -(YC - (row_y(ROWS - 1) + 62)), YC - (row_y(ROWS - 1) + 62), 0, 5), Location((0, YC, Z_BED)), mat="GALV", spec="5 mm checker plate, galvanised",
          note="Closes the bottom of the plenum and gives a floor to stand on when working on the motors.")
    posts = [(x, YC + sg * RAIL_Y) for x in POST_X for sg in (-1, 1)]
    s.add("Cooler post 80 x 80 x 5", hss(80, 80, 5.0, Z_DECK - 100 - Z_BED - 5), [Location((x, y, Z_BED + 5)) for x, y in posts], mat="A500C")
    rail = hss(80, 100, 5.0, X_END - TS_F - 6)
    s.add("Cooler top rail 100 x 80 x 5", rail, [Location(Plane(origin=(TS_F + 3, YC + sg * RAIL_Y, Z_DECK - 50), x_dir=(0, 1, 0), z_dir=(1, 0, 0))) for sg in (-1, 1)], mat="A500C")
    # bundle trays, bottom and top
    w = row_y(ROWS - 1) - ROW1 + 82
    tray = fuse(box(TS_F, TS_R, -w / 2, w / 2, 0, 5), box(TS_F, TS_R, -w / 2, -w / 2 + 5, 5, 28), box(TS_F, TS_R, w / 2 - 5, w / 2, 5, 28))
    s.add("Bundle bottom tray", tray, [Location((0, flip_y(yb, k), Z_BED)) for k in (0, 1)], mat="GALV", spec="5 mm galvanised plate", note="Stops air slipping round the tubes.")
    s.add("Bundle top channel", box(TS_F, TS_R, -w / 2, w / 2, 0, 40), [Location((0, flip_y(yb, k), Z_TOP - 45)) for k in (0, 1)], mat="GALV", mass=48.0, spec="5 mm galvanised channel, folded")
    keep = box(-6, 6, -3, 3, 0, Z_TOP - 45 - Z_BED - 5)
    out_y, in_y = ROW1 - C["fin"] / 2 - 3.2, row_y(ROWS - 1) + C["fin"] / 2 + 3.2
    s.add("Tube keeper bar", keep, [Location((x, flip_y(y, k), Z_BED + 5)) for x in (2683.0, 3414.0, 4145.0, 4876.0, 5607.0) for y in (out_y, in_y) for k in (0, 1)], mat="304L",
          note="Holds the fins off each other between the headers so the tubes cannot sag or rattle.")
    seal = box(0, 36, -1.5, 1.5, 0, Z_TOP - 45 - Z_BED - 5)
    s.add("Bundle end seal", seal, [Location((x, flip_y(ROW1 - 33.5, k), Z_BED + 5)) for x in (TS_F, TS_R - 36) for k in (0, 1)], mat="GALV", spec="3 mm galvanised strip",
          note="Closes the gap between the tube sheet and the first fins, so no air slips past the tubes.")
    # deck, rings, fans
    hw = YC - ROW1 + 41
    deck = box(TS_F, X_END, -hw, hw, 0, 5)
    deck = cut(deck, *[rod(2 * R_RING, 20).moved(Location((x, 0, -5))) for x in XF])
    s.add("Fan deck", deck, Location((0, YC, Z_DECK)), mat="GALV", spec="5 mm galvanised plate", explode=(0, 0, 700))
    ring = fuse(tube(2 * R_RING + 8, 2 * R_RING, RING_H), rev([(RING_H - 12, R_RING + 4), (RING_H, R_RING + 4), (RING_H, R_RING + 5.4), (RING_H - 12, R_RING + 5.4)], axis="z"))
    s.add("Fan ring", ring, [Location((x, YC, Z_DECK + 5)) for x in XF], mat="GALV", spec="4 mm rolled galvanised plate", note="Runs 10 mm clear of the blade tips. Welded to the deck.", explode=(0, 0, 900))
    zf = Z_DECK + 210
    hub_r = C["hub"] * 500
    hubs = [Location((x, YC, zf)) for x in XF]
    hub = fuse(rod(2 * hub_r, 14).moved(Location((0, 0, -46))), rod(130, 92).moved(Location((0, 0, -46))), tube(2 * hub_r, 2 * hub_r - 16, 92).moved(Location((0, 0, -46))))
    hub = cut(hub, rod(MOTOR[FRAME][3], 200).moved(Location((0, 0, -100))), *[rod(32, 40).moved(Location((0, 0, 0), (0, 0, i * 60)) * Location((hub_r - 20, 0, 0), (0, 90, 0))) for i in range(6)])
    s.add("Fan hub", hub, hubs, mat="A356", explode=(0, 0, 1300))
    blade = fan_blade(hub_r + 22, R_RING - 10, 330.0, 210.0, 36.0, 17.0)
    root = rod(32, 46).moved(Location((hub_r - 20, 0, 0), (0, 90, 0)))
    s.add("Fan blade", fuse(blade, root), [q * Location((0, 0, 0), (0, 0, i * 60)) for q in hubs for i in range(6)], mat="A356", explode=(0, 0, 1300),
          note=f"Clamped in the hub so the pitch can be set on site. Tip speed {H.tip_speed():.0f} m/s at {C['rpm']} rpm.")
    s.screen["Fan guard"] = guard(R_RING - 4, light=True)
    s.add("Fan guard", guard(R_RING - 4), [Location((x, YC, Z_DECK + 5 + RING_H + 14)) for x in XF], mat="GALV", tol=3.5, spec="Welded wire guard, galvanised", explode=(0, 0, 1700))
    clip = fuse(box(R_RING - 14, R_RING + 26, -14, 14, 16.6, 19.6), box(R_RING + 4, R_RING + 7, -14, 14, -34, 16.6))
    s.add("Guard clip", cut(clip, rod(2 * R_RING + 10.9, 13).moved(Location((0, 0, -12.5)))), [Location((x, YC, Z_DECK + 5 + RING_H), (0, 0, 15 + i * 30)) for x in XF for i in range(12)], mat="GALV", explode=(0, 0, 1700))
    # motors: feet on an upright plate carried by a beam between the top rails
    zs = zf - 46 - 6
    m = [Location(Plane(origin=(x, YC, zs), x_dir=(0, 0, 1), z_dir=(-1, 0, 0))) for x in XF]
    P.motor_set(s, FRAME, m, "Cooler fan motor", f"{C['motor']:.0f} kW, 14 pole, {C['rpm']} rpm, shaft up")
    H0, D0, L0, sd, sl, A, B, _ = MOTOR[FRAME]
    zc = zs - L0 / 2
    feet = [Location(Plane(origin=(x + H0 - 16, YC + i * A / 2, zc + j * B / 2), x_dir=(0, 1, 0), z_dir=(-1, 0, 0))) for x in XF for i in (-1, 1) for j in (-1, 1)]
    plate = holes(box(H0, H0 + 16, -A / 2 - 57, A / 2 + 57, zc - B / 2 - 45, zc + B / 2 + 45), [Location(Plane(origin=(H0, i * A / 2, zc + j * B / 2), x_dir=(0, 1, 0), z_dir=(-1, 0, 0))) for i in (-1, 1) for j in (-1, 1)], 22, 40)
    s.add("Motor mounting plate", plate, [Location((x, YC, 0)) for x in XF], mat="A36")
    bolts(s, 20, feet, grip=32, grade="8.8")
    zb = Z_DECK - 100
    s.add("Motor support beam 200 x 100 x 6", hss(100, 200, 6.0, 2 * RAIL_Y - 80), [Location(Plane(origin=(x + H0 + 16 + 50 + PACK, YC - RAIL_Y + 40, zb), x_dir=(1, 0, 0), z_dir=(0, 1, 0))) for x in XF], mat="A500C",
          note="Spans the plenum just under the deck. The motor hangs from its side.")
    pack = box(H0 + 16, H0 + 16 + PACK, -60, 60, zb - 100, zb + 100)
    s.add("Motor support packer", pack, [Location((x, YC + q, 0)) for x in XF for q in (-110, 110)], mat="A36", note="Welded between beam and plate; leaves room for the foot nuts.")
    # end walls and door
    def panel(y0, y1, z0, z1, door=None):
        o = Wire.make_polygon([(0, y0, z0), (0, y1, z0), (0, y1, z1), (0, y0, z1)], close=True)
        i = [Wire.make_polygon([(0, a, b) for a, b in ((door[0], door[2]), (door[1], door[2]), (door[1], door[3]), (door[0], door[3]))], close=True)] if door else []
        return Solid.extrude(Face(o, i), Vector(3, 0, 0))
    yp = RAIL_Y + 40

    def tee_wall(top, cuts=()):                                          # narrow between the bundles, full width above them
        pts = [(-yp, Z_BED + 5), (yp, Z_BED + 5), (yp, Z_TOP - 5), (top, Z_TOP - 5), (top, Z_DECK), (-top, Z_DECK), (-top, Z_TOP - 5), (-yp, Z_TOP - 5)]
        w = Solid.extrude(Face(Wire.make_polygon([(0, y, z) for y, z in pts], close=True)), Vector(3, 0, 0))
        return cut(w, *cuts) if cuts else w
    s.add("Plenum end wall, pipe end", tee_wall(hw), Location((TS_F, YC, 0)), mat="GALV", cover=True, explode=(-900, 0, 0), note="Closes the plenum and the front of the fan hood.")
    # hood between the bundles and the fan deck
    side = Compound([box(TS_F + 3, TS_R, 0, 3, Z_TOP - 5, Z_DECK), box(TS_R, X_END - 3, 0, 3, Z_BOX, Z_DECK)])
    side = fuse(*side.solids())
    s.add("Fan hood side", side, [Location((0, YC - hw, 0)), Location((0, YC + hw - 3, 0))], mat="GALV", cover=True, explode=(0, 0, 350), note="Lifts the fans above the tubes, so the air can spread out to the full width of the fans.")
    s.add("Fan hood end", box(X_END - 3, X_END, -hw, hw, Z_BOX, Z_DECK), Location((0, YC, 0)), mat="GALV", cover=True, explode=(900, 0, 350))
    ys = YC - (yr1 + 16)
    s.add("Fan hood floor strip", box(TS_R - 3, X_END - 3, -ys, ys, Z_BOX, Z_BOX + 3), Location((0, YC, 0)), mat="GALV", explode=(900, 0, 0), note="Closes the hood between the two far header boxes.")
    dr = (-380.0, 380.0, 560.0, 2360.0)
    s.add("Plenum end wall, far end", panel(-yp, yp, Z_BED + 5, Z_BOX, dr), Location((TS_R - 3, YC, 0)), mat="GALV", cover=True, explode=(900, 0, 0))
    door = fuse(box(0, 3, dr[0] - 25, dr[1] + 25, dr[2] - 25, dr[3] + 25), *[box(-28, 0, a, b, c, d) for a, b, c, d in ((dr[0] + 2, dr[0] + 5, dr[2] + 2, dr[3] - 2), (dr[1] - 5, dr[1] - 2, dr[2] + 2, dr[3] - 2))])
    way = box(-1, 4, dr[0], dr[1], dr[2], dr[3])
    slots = [box(-1, 4, *sorted((sg * (RAIL_Y - 41), sg * (RAIL_Y + 41))), Z_DECK - 101, Z_DECK + 1) for sg in (-1, 1)]
    s.add("Plenum partition", tee_wall(hw - 4, [way, *slots]), Location((X_MID - 1.5, YC, 0)), mat="GALV",
          note="Splits the plenum between the two fans. If one fan stops, the other cannot pull its air back through the idle one.")
    doors = [TS_R, X_MID + 1.5]
    s.add("Plenum door", door, [Location((x, YC, 0)) for x in doors], mat="GALV", cover=True, explode=(1300, 0, 0), note="Way in to the fan motors. Locked while the fans can start.")
    hinge = fuse(rod(16, 110).moved(Location((9, 0, -55))), box(0, 6, 0, 60, -45, 45))
    s.add("Door hinge", hinge, [Location((x + 3, YC + dr[0] - 34, z)) for x in doors for z in (760, 1460, 2160)], mat="304L", cover=True, explode=(1300, 0, 0))
    handle = fuse(rod(30, 26).moved(Location((0, 0, 0), (0, 90, 0))), box(20, 30, -8, 8, -140, 8))
    s.add("Door handle", handle, [Location((x + 3, YC + dr[1] - 30, 1460)) for x in doors], mat="304L", cover=True, explode=(1300, 0, 0))
    # lifting lugs over the corner posts
    lug = cut(fuse(box(-10, 10, -60, 60, 0, 70), Solid.make_cylinder(60, 20).moved(Location((-10, 0, 70), (0, 90, 0)))), Solid.make_cylinder(22, 40).moved(Location((-20, 0, 78), (0, 90, 0))))
    s.add("Cooler lifting lug", lug, [Location((x, YC + sg * RAIL_Y, Z_DECK + 5)) for x in (POST_X[0], POST_X[-1]) for sg in (-1, 1)], mat="A572-50", finish="yellow", note="Welded through the deck onto the corner posts. The unit lifts in one piece.")
    # junction box on the pipe end wall
    s.add("Cooler junction box", fuse(box(-160, 0, -200, 200, -250, 250), box(-166, -160, -190, 190, -240, 240)), Location((TS_F, YC + 420, 1500)), mat="304L", mass=24.0, kind="buy", note="Fan motor cables and vibration switches end here.")
    vib = fuse(box(0, 40, -30, 30, -45, 45), rod(18, 16).moved(Location((20, 0, -61))))
    s.add("Vibration switch", vib, [Location((x + H0 + 16, YC, zc - 135)) for x in XF], mat="A356", kind="buy", note="Trips the fan if a blade is damaged or loose.")
    return dict(hot=[(q * Location((0, 0, hi))) for q in up], cold=[(q * Location((0, 0, fl))) for q in dn])
