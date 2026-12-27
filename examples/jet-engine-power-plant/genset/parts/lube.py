"""Main lubricating oil system: ISO VG 32 oil for the gearbox and generator bearings.

Tank in the baseplate -> pumps -> cooler and temperature valve -> duplex filter -> bearings -> gravity drains -> return pot -> tank.
Flows, sizes and line numbers come from calc/lube.py. Pipes are drawn by the cursor in lube_pipe.py, equipment is in lube_units.py,
the air cooler in lube_cooler.py. After a build the pipe lengths, fittings and support gaps go to build/lube/lines.json for the
pressure drop calculation, and the wall openings the pipes need go to build/lube/penetrations.json.
"""
from __future__ import annotations

from .. import layout as L
from ..calc import lube as H
from ..calc import skid as D
from ..kit import *
from . import lube_cooler as K
from . import lube_jack as JK
from . import lube_pipe as P
from . import lube_units as U
from .lube_pipe import LR, TEE, Line, V

G = GASKET
WN = flange_len
ft = lambda nps: FLANGE[150][nps][1] + 1.6                                # flange thickness with its raised face
NZ = {k.split(" ")[0]: v for k, v in L.NOZZLE.items()}
TN = {k.split(" ")[0]: v for k, v in D.TANK_NOZZLES.items()}

# ================================================================ module layout, mm (global axes)
BASE = ((-5850.0, -2350.0), (-4650.0, -2550.0))                           # module frame outside edges
FLOOR = 195.0                                                             # top of the module floor plate
Y_SUC = -2760.0                                                           # suction header
RISE45 = 2 * LR[8] * math.tan(math.radians(22.5)) * math.sin(math.radians(45))
Z_P = TN["T-N1"][0][2] + RISE45                                           # suction header and pump shafts
X_AC, X_DC = -4150.0, -3100.0                                             # suction branches of the standby and emergency pumps
AC = dict(ln=540, dia=190, suction=(6, 120, 186), discharge=(4, 420, 180), shaft=48, h_foot=180)
DC = dict(ln=360, dia=150, suction=(4, 100, 150), discharge=(3, 270, 150), shaft=38, h_foot=140)
Y_AC = Y_SUC - TEE[8][1][6] - WN(6) - 3 * G - 57.0 - 470.0 - AC["suction"][2]
Y_DC = Y_SUC - TEE[8][1][4] - WN(4) - 3 * G - 54.0 - 350.0 - DC["suction"][2]
X_ACD, X_DCD = X_AC + 300.0, X_DC - 170.0                                 # discharge risers
X_MP = -4360.0                                                            # riser of the shaft-driven pump's line
Z_H = 1830.0                                                              # pump discharge header
X_HOT, X_TCV = -3300.0, -2900.0
Z_TEE = Z_P + AC["discharge"][2] + 2 * G + 250.0 + WN(4) + 60.0 + TEE[4][0]   # relief branches, same height on all three risers
Z_REL = Z_TEE + LR[2] + WN(2) + G + U.RV_IN                               # relief header
Y_REL = -3190.0
Z_IN, Z_OUT = 800.0, 450.0                                                # filter inlet and outlet
Y_110 = Y_AC - U.TCV_A - G - WN(4) - LR[4]
Y_FT = Y_110 - LR[4] - WN(4) - G - U.FT_HALF
X_FT, X_111 = -3500.0, -3980.0
Z_SUP = 2200.0                                                            # supply line through the driven room
Z_MP = NZ["GB-P2"][0][2] + 2 * G + 140.0 + WN(4) + LR[4] + 5.0            # shaft-driven pump's line, low enough to pass under the wall frame
Z_PR = 2375.0                                                             # priming line, between the two
Z_8, Z_9, Y_BANK = 2350.0, 2620.0, -2075.0                                # cooler lines outside, one above the other
Y_R = -1060.0                                                             # supply and pump lines inside the driven room
X_L8, X_L9, Z_LOW = -785.0, -960.0, 895.0                                 # cooler lines under the drain header, side by side
X_YARD = 1115.0                                                           # cooler lines in the yard, between two cable tray posts
Z_R8, Z_R9 = 1010.0, 1280.0                                               # and past the tank fittings, stacked again
Y_DR, SLOPE = -985.0, 1 / 24                                              # drain header
X_POT = TN["T-N2"][0][0]
Y_POT = TN["T-N2"][0][1] - G - WN(8) - 30.0 - OD[16] / 2
RACK_X = (-5150.0, -4476.0, -3390.0, -2304.0, -1217.0, -95.0, 412.0, 600.0)     # pipe rack posts in the driven room, behind the wall posts
RACK_Y = -1200.0
FRAME_X = (-4110.0, -3666.0)                                               # pipe frames across the module
PENETRATIONS = []                                                         # filled while drawing: openings the pipes need in walls and roof.
#                                                                           parts/enclosure.py is cut to match, so do not move these crossings alone


def through(line, wall, pos, od):
    PENETRATIONS.append(dict(line=line, wall=wall, at=[round(v, 1) for v in pos], pipe_od=od, opening=round(od + 60)))


def vent(R, r, back, to):
    """Small plugged valve on a boss, for letting air or oil out of a line."""
    R.setdefault("vents", []).append(r.boss(back, to))


along_x_rod = lambda d, ln: rod(d, ln).moved(Location((0, 0, 0), (0, 90, 0)))


# ================================================================ module base
def module_base(s: Sub, deck_holes):
    (x0, x1), (y0, y1) = BASE
    zb = FLOOR - 8 - 162
    lie_x = lambda y: Location(Plane(origin=(x0, y, zb + 81), x_dir=(0, 1, 0), z_dir=(1, 0, 0)))
    lie_y = lambda x: Location(Plane(origin=(x, y0 + 81, zb + 81), x_dir=(1, 0, 0), z_dir=(0, 1, 0)))
    xd, yd = x0 + 200, y1 - 200
    s.add("Module frame beam W6x25, front", ibeam("W6x25", x1 - x0), lie_x(y0 + 77), mat="A992")
    s.add("Module frame beam W6x25, back", cut(ibeam("W6x25", x1 - x0), rod(64, 400).moved(Location((-200, 101 - zb - 81, xd - x0), (0, 90, 0)))), lie_x(y1 - 77), mat="A992", note="Holed for the drip pan drain.")
    xs = [x0 + 77, -5250.0, -4620.0, -4130.0, -3520.0, -3100.0, -2700.0, x1 - 77]
    ln = y1 - y0 - 162
    cross = fuse(ibeam("W6x25", ln - 154).moved(Location((0, 0, 77))), box(-4.05, 4.05, -69.2, 69.2, 0, ln))      # flanges coped back to clear the long beams
    s.add("Module frame beam W6x25, cross", cross, [lie_y(x) for x in xs], mat="A992", note="Coped at both ends and welded between the long beams.")
    plate = box(x0, x1, y0, y1, FLOOR - 8, FLOOR)
    plate = holes(plate, [Location((p.X, p.Y, FLOOR)) for p in deck_holes if x0 < p.X < x1 and y0 < p.Y < y1], 17.5, 10)
    plate = cut(plate, rod(48.3, 30).moved(Location((xd, yd, FLOOR - 20))))
    s.add("Module floor plate", plate, mat="A36", note="Seal welded all round, so the whole module floor is the drip pan.")
    rim = [box(x0, x1, y0, y0 + 6, FLOOR, FLOOR + 60), box(x0, x1, y1 - 6, y1, FLOOR, FLOOR + 60), box(x0, x0 + 6, y0 + 6, y1 - 6, FLOOR, FLOOR + 60), box(x1 - 6, x1, y0 + 6, y1 - 6, FLOOR, FLOOR + 60)]
    s.add("Drip pan rim", Compound(rim), mat="A36", note="60 mm upstand. Holds about 400 litres before oil could reach the ground.")
    s.add("Drip pan drain pipe NPS 1-1/2", sweep_tube([(xd, yd, FLOOR), (xd, yd, 101), (xd, y1 + 60, 101)], 48.3, 48.3 - 2 * 3.68, r=57), mat="A106B", finish="green")
    vd = frame((xd, y1 + 60, 101), (0, 1, 0), (0, 0, 1))
    s.add("Drip pan drain valve", cut(K.kit_hex(70, 90), rod(38, 100).moved(Location((0, 0, -2)))), vd, mat="WCB", kind="buy", note="Kept shut. Rainwater or oil is let out by hand after someone has looked at it.")
    s.add("Drip pan drain cap", fuse(K.kit_hex(60, 16), rod(37.8, 20).moved(Location((0, 0, -20)))), vd * Location((0, 0, 90)), mat="WCB", kind="buy")
    s.add("Drip pan drain valve lever", fuse(along_x_rod(12, 30).moved(Location((35.0, 0, 45))), box(60, 66, -9, 9, 35, 150)), vd * Location((0, 0, 0), (0, 0, 90)), mat="A36")
    # lifting lugs, hold-down plates, earthing
    lug = cut(fuse(box(-70, 70, 0, 25, -60, 40), Solid.make_cylinder(48, 25).moved(Location((0, 0, 40), (-90, 0, 0)))), Solid.make_cylinder(20, 60).moved(Location((0, -10, 44), (-90, 0, 0))))
    web = box(-60, 60, -72.0, 0, -8, 8)
    spots = [Location((x, y1, zb + 81)) for x in (-5250.0, -2850.0)] + [Location((x, y0, zb + 81), (0, 0, 180)) for x in (-5250.0, -2850.0)]
    s.add("Module lifting lug", fuse(lug, web), spots, mat="A572-50", finish="yellow", note="Four lugs, lifted with a spreader beam. Any two can carry the whole module.")
    cl = [Location((x, y1, 0)) for x in (x0 + 480, -4100.0, x1 - 260)] + [Location((x, y0, 0), (0, 0, 180)) for x in (x0 + 260, -4100.0, x1 - 260)]
    s.add("Module hold-down plate", holes(box(-75, 75, -110, 110, 0, 25), [Location((0, 65, 25))], 22, 27), cl, mat="A36", note="Packs the frame up to level and takes one anchor.")
    P.anchors(s, 20, [q * Location((0, 65, 25)) for q in cl], embed=150)
    s.add("Module nameplate", box(-90, 90, -2, 0, -25, 25), Location((x0 + 1150, y0, FLOOR + 30)), mat="304L",
          note=f"Oil module: {H.flow():.0f} L/min at {H.P_BEARING} bar and {H.T_SUPPLY:.0f} °C to the bearings, filtered to 10 microns. Design pressure {H.P_DESIGN} bar.")
    s.add("Earthing boss", cut(rod(40, 30), rod(12, 25).moved(Location((0, 0, 6)))), [frame((x1 - 120, y0, zb + 81), (0, -1, 0)), frame((x0 + 700, y1, zb + 81), (0, 1, 0))], mat="304L")


# ================================================================ pumps, header, relief and spill
def suction(s: Sub, R):
    l101, l102, l103, l104 = (Line(s, n) for n in (101, 102, 103, 104))
    p, d, nps, _ = TN["T-N1"]
    r = l101.run(p, d, t_other=ft(8))
    b = r.tee((1, 0, 0), 6, line=l102)
    r.turn((-1, 0, 0), y=Y_SUC)
    r.go(120.0)
    vent(R, r, 60, (0, 0, -1))
    r.turn((-1, 0, 1), x=-1980.0)
    r.turn((-1, 0, 0))
    b4 = r.tee((0, -1, 0), 4, line=l104, x=X_DC)
    b3 = r.tee((0, -1, 0), 6, line=l103, x=X_AC)
    r.cap()
    R["101"], R["102"], R["103"], R["104"] = r, b, b3, b4
    for q, pump in ((b3, "ac"), (b4, "dc")):
        q.butterfly(stem=(0, 0, 1), note="Locked open. Shut only to clean the strainer or take the pump out.")
        R[pump + "_str"] = U.add_strainer(q)


def discharge(s: Sub, R):
    l105, l106, l107, l108, l130, l131, l112 = R["l105"], Line(s, 106), Line(s, 107), R["l108"], Line(s, 130), Line(s, 131), R["l112"]
    # standby pump riser
    a = l106.run((X_ACD, Y_AC, Z_P + AC["discharge"][2]), (0, 0, 1), t_other=ft(4), up=(1, 0, 0))
    a.hose(250.0)
    a.go(60.0)
    R["tap106"] = a.boss(30, (-1, 0, 0))
    ra = a.tee((0, 1, 0), 2, line=l131, up=(0, 0, 1))
    a.check(stem=(1, 0, 0))
    a._close()
    a.butterfly(stem=(0, -1, 0), note="Lever along the pipe means open.")
    # shaft-driven pump arrives from above and goes up the same kind of riser
    m = R["105"]
    m.turn((0, 0, -1), y=-2950.0)
    zb = Z_TEE - TEE[4][0] - 60.0 - LR[4]
    m.up = (1, 0, 0)
    m.turn((0, -1, 0), z=zb)
    m.up = (0, 0, 1)
    m.turn((0, 0, 1), y=Y_AC)
    m.up = (1, 0, 0)
    m.go(60.0)
    R["tap105"] = m.boss(30, (-1, 0, 0))
    rm = m.tee((0, 1, 0), 2, line=l131, up=(0, 0, 1))
    m.check(stem=(1, 0, 0))
    m._close()
    m.butterfly(stem=(0, -1, 0), note="Lever along the pipe means open.")
    # emergency pump riser, straight to the bearings
    e = l112.run((X_DCD, Y_DC, Z_P + DC["discharge"][2]), (0, 0, 1), t_other=ft(3), up=(1, 0, 0))
    e.hose(200.0)
    e.go(Z_TEE - TEE[3][0] - e.p.Z - G - WN(3))
    R["tap112"] = e.boss(40, (1, 0, 0))
    re_ = e.tee((-1, 0, 0), 2, line=l131, up=(0, 0, 1))
    e.check(stem=(0, 1, 0))
    e.go(30.0)
    e.butterfly(stem=(0, 1, 0), note="Locked open.")
    R["112"] = e
    # discharge header
    xl = X_MP - TEE[4][0]
    h = l107.run((xl, Y_AC, Z_H), (1, 0, 0))
    b_m = h.tee((0, 0, -1), 4, line=l105)
    b_a = h.tee((0, 0, -1), 4, line=l106, x=X_ACD)
    h.go(180.0)
    vent(R, h, 25, (0, 0, 1))
    b_h = h.tee((0, 0, 1), 4, line=l108, x=X_HOT)
    h.into((X_TCV - U.TCV_BC, Y_AC, Z_H), ft(4))
    m.join(at=b_m.p)
    a.join(at=b_a.p)
    R["106"], R["107"], R["108"] = a, h, b_h
    # spill valve on the left end of the header
    q = l130.run((xl, Y_AC, Z_H), (-1, 0, 0), bead=False)
    q.reduce(3)
    v = U.control_valve()

    def place(c):
        o = q._orient(c, (0, 0, 1))
        R["pcv"] = o
        q._put("PCV", "Back pressure control valve NPS 3", v["parts"], o, "Spills spare oil to the tank. It feels the pressure after the filters, so a dirty filter does not starve the bearings.")
        bolts(s, 12, [o * z for z in v["bonnet"]], nut=False, L=35)
        bolts(s, 8, [o * z for z in v["rim"]], grip=14, washers=False)
    q.element(v["ff"], v["t"], place, "globe")
    q._close()
    q.reduce(4)
    q.turn((0, 0, -1))
    q.turn((0, 1, 0), z=Z_REL)
    # relief valves and their common header
    text = "One on each pump, ahead of any shut-off valve. The two main pumps' valves open at 7 bar, the emergency pump's at 4 bar."
    pos = []
    for rr in (rm, ra, re_):
        rr.go(60.0)                                                      # keeps the valve body clear of the riser flanges
        rr.turn((0, 0, 1))
        rr._open()
        c = Location((rr.p.X, rr.p.Y, Z_REL))
        rr.into((rr.p.X, rr.p.Y, Z_REL - U.RV_IN), ft(2))
        U.add_relief(s, c, text)
        pos.append(c.position)
    t = l130.run((pos[2].X + TEE[4][0], Y_REL, Z_REL), (-1, 0, 0))
    t.start_cap()
    for c in (pos[2], pos[1], pos[0]):
        b = t.tee((0, -1, 0), 3, line=l131, x=c.X)
        o = l131.run((c.X, c.Y + U.RV_OUT, Z_REL), (0, 1, 0), t_other=ft(3))
        o.join(at=b.p)
    t.go(400.0)
    R["jack_ret"] = t.boss(100, (0, 0, -1))
    # both meet at the left end, then up and over the walkway to the return pot
    b = q.tee((1, 0, 0), 4, y=Y_REL)
    t.join(at=b.p)
    q.turn((0, 0, 1), y=-2925.0)
    q.up = (1, 0, 0)
    q.go(200.0)
    q.flanges()
    q.turn((0, 1, 0), z=Z_SUP)
    q.up = (0, 0, 1)
    R["130"], R["130h"] = q, t


def temperature(s: Sub, R):
    parts, b = U.temperature_valve()
    c = Location((X_TCV, Y_AC, Z_H))
    for nm, q, mat in parts:
        s.add(f"Temperature control valve NPS 4: {nm}", q, c, mat=mat, kind="buy", note="Wax elements mix warm oil from the pumps with cooled oil to hold 50 C at the bearings. Needs no power.")
    bolts(s, 12, [c * q for q in b], nut=False, L=45)
    r = Line(s, 110).run((X_TCV, Y_AC - U.TCV_A, Z_H), (0, -1, 0), t_other=ft(4))
    r.turn((0, 0, -1))
    r.up = (1, 0, 0)
    r.go(300.0)
    R["tt"] = [r.boss(150, (0, -1, 0))]
    r.flanges()
    r.turn((-1, 0, 0), z=Z_IN)
    r.up = (0, 0, 1)
    r.go(230.0)
    R["tap110"], R["dp_in"] = r.boss(180, (0, 0, 1)), r.boss(60, (0, 0, 1))
    R["110"] = r
    r.turn((0, -1, 0), x=X_FT)
    r.into((X_FT, Y_FT + U.FT_HALF, Z_IN), ft(4))


def supply(s: Sub, R):
    """Filtered oil: filter outlet, up, across to the driven room, along to the machines."""
    l111, l112, l113, l114, l115, l116 = R["l111"], R["l112"], Line(s, 113), Line(s, 114), Line(s, 115), Line(s, 116)
    r = l111.run((X_FT, Y_FT + U.FT_HALF, Z_OUT), (0, 1, 0), t_other=ft(4))
    r.turn((-1, 0, 0))
    r.go(120.0)
    R["dp_out"] = r.boss(90, (0, 0, 1))
    r.turn((0, 0, 1), x=X_111)
    r.up = (1, 0, 0)
    acc = r.tee((-1, 0, 0), 2, line=l116, z=Z_OUT + 330.0)
    r.go(280.0)
    R["tap111"] = r.boss(60, (-1, 0, 0))
    R["jack_in"] = r.boss(125, (-1, -1, 0), 0.75)
    R["tt"].append(r.boss(190, (0, -1, 0)))
    r.flanges()
    r.go(260.0)
    R["sense"] = r.boss(110, (-1, 0, 0))
    r.turn((0, 1, 0), z=Z_SUP)
    r.up = (0, 0, 1)
    b = r.tee((1, 0, 0), 3, line=l112, y=Y_DC)
    e = R["112"]
    e.turn((-1, 0, 0), z=Z_SUP)
    e.join(at=b.p)
    r.go(500.0)
    r.flanges()
    through(111, "driven room, left wall", (X_111, Z_SUP), OD[4])
    left = r.split((1, 0, 0), line=l114, y=Y_R)
    R["111"], R["116"] = r, acc
    # generator exciter end
    left.reduce(2)
    left.go(60.0)
    left.flanges()
    nx = NZ["GEN-N3"][0]
    left.go(left._pre_gap(LR[1] + P.REDUCER[(2, 1)], x=nx[0]))
    left.reduce(1)
    _bearing_feed(s, left, nx, "GEN-NDE")
    R["114"] = left
    # drive end branch, gearbox, priming line
    n1 = NZ["GEN-N1"][0]
    r.go(560.0)
    r.flanges()
    st, pr = r.go(r.gap_to(x=-330.0), stubs=[(r.gap_to(x=n1[0]), (0, 0, -1), 1, l113), (r.gap_to(x=-520.0), (0, 0, 1), 0.75, l115)])
    st.stub_out(OD[4] / 2 + 60.0)
    _bearing_feed(s, st, n1, "GEN-DE")
    R["113"] = st
    gb = NZ["GB-N1"][0]
    R["trip"] = [r.boss(q, (0, 0, -1)) for q in (670.0, 550.0, 430.0)]
    vent(R, r, 60, (0, 0, 1))
    r.turn((0, 0, -1), x=gb[0])
    r.up = (1, 0, 0)
    r.turn((0, 1, 0), z=gb[2])
    r.up = (0, 0, 1)
    dp = H.P_HEADER - H.circuit()["supply_pipe"] - H.P_BEARING
    lh = 300.0
    r.go(r.gap_to(y=gb[1]) - WN(4) - 3 * G - 3.0 - lh)
    r.orifice(round(H.orifice(H.flow("GB"), dp), 1), handle=(0, 0, 1), note="Trims the oil to 1.8 bar at the gearbox. The gearbox's own jets and bearing orifices share it out from there.")
    r.hose(lh)
    r.into(gb, ft(4))
    # priming line: up, along under the pump line and down to the pump suction
    pr.stub_out(OD[4] / 2 + 70.0)
    pr.turn((1, 0, 0), z=Z_PR)
    px = NZ["GB-P1"][0]
    pr.turn((0, 1, 0), x=px[0] - 20.0)
    pr.turn((0, 0, -1), y=px[1] - 280.0)
    zp = px[2] - 2 * G - 300.0 - WN(6) - 38.0
    pr.go(500.0)
    _small_check(s, pr)
    pr.turn((0, 1, 0), z=zp)
    pr.saddle_on((px[0], px[1], zp), (0, 0, 1), OD[6])
    R["115"] = pr


def _bearing_feed(s: Sub, r, noz, key):
    """Down and across to a generator bearing: orifice plate and hose at the machine flange."""
    if abs(r.d.Z) < 0.5:
        r.turn((0, 0, -1), x=noz[0])
    r.up = (1, 0, 0)
    r.turn((0, 1, 0), z=noz[2])
    r.up = (0, 0, 1)
    k = H.circuit()
    dp = H.P_HEADER - (k["supply_pipe"] if key == "GEN-DE" else k["far_bearing"]) - H.P_BEARING
    lh = 300.0
    r.go(r.gap_to(y=noz[1]) - WN(1) - 3 * G - 3.0 - lh)
    r.orifice(round(H.orifice(H.flow(key), dp), 1), handle=(0, 0, 1), note="Lets through 36 L/min at 1.8 bar.")
    r.hose(lh)
    r.into(noz, ft(1))


def _small_check(s: Sub, r):
    """Threaded check valve with a small bleed orifice in the priming line."""
    c = r.at()
    body = cut(fuse(K.kit_hex(46, 24), rod(44, 70).moved(Location((0, 0, 20))), K.kit_hex(46, 24).moved(Location((0, 0, 86)))), rod(OD[0.75] - 2 * 2.11, 120).moved(Location((0, 0, -4))))
    s.add("Priming check valve 3/4 inch with 6 mm orifice", body, c, mat="316L", kind="buy", note="Keeps the shaft-driven pump's suction pipe full of oil, so it picks up at once when the set starts.")
    r._finish()
    r._adv(110.0, "check")
    r.beads = {r._key()}


# ================================================================ shaft-driven pump
def main_pump_suction(s: Sub, R):
    r = R["102"]
    r.butterfly(stem=(0, 0, 1), note="Locked open.")
    r.swing(cover=(0, 0, 1), note="Foot valve. It sits below the oil level just outside the tank, holds the riser full while the set stands still, and can be serviced without opening the tank.")
    r.go(100.0)
    r.s_after_valves = r.s - 50.0
    r.turn((1, 1, 0))
    r.turn((1, 0, 0), y=-1500.0)
    xo, xw, px = 250.0, 795.0, NZ["GB-P1"][0]
    r.turn((0, 0, 1), x=xo)
    r.up = (1, 0, 0)
    r.go(25.0)
    r.flanges()
    r.turn((0, 1, 0), z=1000.0)
    r.up = (0, 0, 1)
    through(102, "driven room, left wall", (xo, 1000.0), OD[6])
    r.turn((1, 0, 0), y=Y_DR)
    r.turn((0, 1, 0), x=xw)
    r.to(y=-195.0)                                                       # past the narrow gap between gearbox plinth and wall
    r.flanges()
    a = math.radians(30)
    r.turn((math.sin(a), math.cos(a), 0), y=60.0)
    r.turn((0, 1, 0), x=px[0])
    r.turn((0, 0, 1), y=px[1])
    r.up = (1, 0, 0)
    r.go(r.gap_to(z=px[2]) - WN(6) - 2 * G - 300.0)
    r.hose(300.0)
    r.into(px, ft(6))


def main_pump_discharge(s: Sub, R):
    r = R["l105"].run(*NZ["GB-P2"][:2], t_other=ft(4), up=(1, 0, 0))
    r.bellows(140.0, 5, note="Short, because the pipe has to turn below the wall frame. Keeps the pipe's weight and movement off the pump.")
    r.turn((0, -1, 0), z=Z_MP)
    r.up = (0, 0, 1)
    a = math.radians(30)
    r.turn((-math.sin(a), -math.cos(a), 0), y=420.0)
    r.turn((0, -1, 0), x=820.0)
    r.go(150.0)
    r.flanges()
    r.turn((-1, 0, 0), y=Y_R)
    r.go(500.0)
    r.flanges()
    r.to(x=-2700.0)
    r.flanges()
    r.go(300.0)
    vent(R, r, 150, (0, 0, 1))
    r.turn((0, -1, 0), x=X_MP)
    through(105, "driven room, left wall", (X_MP, Z_MP), OD[4])
    r.go(1000.0)
    r.flanges()
    R["105"] = r


# ================================================================ cooler lines
def cooler_lines(s: Sub, R, C):
    """Two lines, one above the other: over the walkway, under the drain header and low speed coupling, up and along to the cooler."""
    xr = 1612.0
    y_hot, y_cold = K.YC, K.YC - 300.0
    a = R["108"]                                                          # warm, the lower one
    a.turn((0, 1, 0), z=Z_8)
    a.go(200.0)
    a.flanges()
    a.turn((1, 0, 0), y=Y_BANK)
    a.go(700.0)
    a.flanges()
    a.turn((0, 1, 0), x=X_L8)
    a.turn((0, 0, -1), y=-1750.0)
    a.up = (1, 0, 0)
    a.turn((0, 1, 0), z=Z_LOW)
    a.up = (0, 0, 1)
    through(108, "driven room, left wall", (X_L8, Z_LOW), OD[4])
    a.turn((0, 1, 1), y=-560.0)
    a.turn((0, 1, 0), z=Z_R8)
    a.go(400.0)
    a.flanges()
    through(108, "driven room, right wall", (X_L8, Z_R8), OD[4])
    a.turn((0, 0, 1), y=2450.0)
    a.up = (1, 0, 0)
    a.go(400.0)
    a.flanges()
    a.turn((0, 1, 0), z=Z_8)
    a.up = (0, 0, 1)
    a.turn((1, 0, 0), y=2760.0)
    a.turn((0, 1, 0), x=X_YARD)
    a.go(900.0)
    a.flanges()
    a.turn((1, 0, 0), y=y_hot)
    a.turn((0, 0, 1), x=xr)
    a.up = (1, 0, 0)
    a.turn((1, 0, 0), z=3470.0)
    a.up = (0, 0, 1)
    # manifold on top of the hot headers
    left = a.split((0, -1, 0), x=K.XH)
    for r, face in ((left, C["hot"][1]), (a, C["hot"][0])):
        r.reduce(3)
        r.go(200.0)
        vent(R, r, 100, (-1, 0, 1))
        r.turn((0, 0, -1), y=face.position.Y)
        r.up = (1, 0, 0)
        r.into(tuple(face.position), ft(3))
    R["108m"] = left
    # cold manifold under the cooler, back along the upper line
    l109 = Line(s, 109)
    b1 = l109.run(tuple(C["cold"][0].position), (0, 0, -1), t_other=ft(3), up=(1, 0, 0), nps=3)
    b1.turn((0, 1, 0))
    b1.up = (0, 0, 1)
    b2 = l109.run(tuple(C["cold"][1].position), (0, 0, -1), t_other=ft(3), up=(1, 0, 0), nps=3)
    b2.turn((0, -1, 0))
    b2.up = (0, 0, 1)
    b1.go(b1.gap_to(y=y_cold - TEE[4][0]) - P.REDUCER[(4, 3)])
    vent(R, b1, 200, (-1, 0, 0))
    b1.reduce(4)
    c = b1.tee((-1, 0, 0), 4)
    b2.go(b2.gap_to(y=y_cold + TEE[4][0]) - P.REDUCER[(4, 3)])
    b2.beads.add(b1._key())
    b2.reduce(4)
    b2.join(at=b1.p, bead=False)
    b1._finish()
    c.turn((0, 0, 1), x=xr)
    c.up = (1, 0, 0)
    c.go(900.0)
    R["tt"].append(c.boss(300, (-1, 0, 0)))
    c.flanges()
    c.turn((-1, 0, 0), z=Z_9)
    c.up = (0, 0, 1)
    c.turn((0, -1, 0), x=X_YARD)
    c.go(500.0)
    c.flanges()
    c.turn((-1, 0, 0), y=2760.0)
    c.turn((0, -1, 0), x=X_L8)
    c.turn((0, 0, -1), y=2250.0)
    c.up = (1, 0, 0)
    c.go(500.0)
    c.flanges()
    c.turn((0, -1, 0), z=Z_R9)
    c.up = (0, 0, 1)
    through(109, "driven room, right wall", (X_L8, Z_R9), OD[4])
    c.to(y=430.0)
    c.flanges()
    c.turn((-1, -1, 0), y=-25.0)
    c.turn((0, -1, 0), x=X_L9)
    c.turn((0, -1, -1), y=-330.0)
    c.turn((0, -1, 0), z=Z_LOW)
    through(109, "driven room, left wall", (X_L9, Z_LOW), OD[4])
    c.go(700.0)
    vent(R, c, 40, (0, 0, -1))
    c.turn((0, 0, 1), y=-1750.0)
    c.up = (1, 0, 0)
    c.turn((0, -1, 0), z=Z_9)
    c.up = (0, 0, 1)
    c.turn((-1, 0, 0), y=Y_BANK)
    c.go(720.0)
    c.flanges()
    c.turn((0, -1, 0), x=X_TCV + U.TCV_BC + G + WN(4) + LR[4])
    c.turn((0, 0, -1), y=Y_AC)
    c.up = (1, 0, 0)
    c.turn((-1, 0, 0), z=Z_H)
    c.up = (0, 0, 1)
    c.into((X_TCV + U.TCV_BC, Y_AC, Z_H), ft(4))
    R["109"], R["109a"], R["109b"] = c, b1, b2


# ================================================================ drains
def drains(s: Sub, R):
    l120, l121, l122, l123, l124, l141 = (Line(s, n) for n in (120, 121, 122, 123, 124, 141))
    g2, n2, n4 = NZ["GB-N2"][0], NZ["GEN-N2"][0], NZ["GEN-N4"][0]
    x0 = g2[0] + 190.0
    zc = lambda x: g2[2] - 50.0 - (g2[0] - x) * SLOPE
    dn = V(-1, 0, -SLOPE).normalized()
    h = l120.run((x0, Y_DR, zc(x0)), dn, held=False)
    h.start_cap()
    k = 1 / abs(dn.X)
    along_ = lambda x: (x0 - x) * k - h.s
    x_bal, x_lat = TN["T-N4"][0][0], n2[0] - 660.0
    b8, ba, *eyes = h.go(1100.0, stubs=[(along_(g2[0]), (0, 1, 0), 8, l121, (0, 0, 50.0)), (along_(x_bal), (0, 1, 1), 3, l141),
                                        *[(along_(x), (0, 1, 1), 4, l120) for x in (-538.0, -760.0)]])
    for e in eyes:
        e.stub_out(OD[12] / 2 + 45.0)
        e.end()
    U.sight_port(s, [e.at() for e in eyes])
    R["te"] = [h.boss((h.p - V(-500.0, 0, 0)).X * -k, (0, 0.4, -0.917))]
    h.flanges()
    l3, = h.go(1350.0, stubs=[(along_(x_lat), (1, 0, 1), 3, l122)])
    h.flanges()
    v4, = h.go(h.gap_to(x=X_POT + TEE[12][0]), stubs=[(along_(n4[0]), (0, 0, 1), 3, l123)])
    out = h.tee((0, -1, -1 / 25), 12)
    out.d = V(0, -1, -1 / 25).normalized()                               # square to the wall in plan; the weld takes up a tenth of a degree
    out.p = V(X_POT, out.p.Y, out.p.Z) + out.d * 0.35
    h.go(60.0)
    h.cap()
    l120.slope = SLOPE
    # out through the wall to the pot
    through(120, "driven room, left wall", (X_POT, out.p.Z - 4.0), OD[12])
    out.to(y=Y_POT + OD[16] / 2 + 60.0)
    R["pot_z"] = out.saddle_on((X_POT, Y_POT, 0), (0, 0, 1), OD[16]).Z
    # gearbox: bellows at the flange, straight into the header above its oil level
    b8.stub_out(g2[1] - Y_DR - 2 * G - 180.0 - WN(8))
    b8.bellows(180.0, 6)
    b8.into(g2, ft(8))
    R["120"], R["120o"], R["121"], R["141"] = h, out, b8, ba
    # drive end bearing: bellows, sight glass, then along the header and into it with the flow
    lb = n2[1] - Y_DR - 3 * G - 203.0 - WN(3) - LR[3]
    a = l122.run(n2, (0, -1, 0), t_other=ft(3))
    a.bellows(lb, 4)
    a.sight(window=(0, 0, 1))
    a.turn((-1, 0, -0.05))
    a.go(180.0)
    R["te"].append(a.boss(90, (0, -1, 0)))
    ax, u, o = V(x_lat, Y_DR, zc(x_lat)), P.unit((1, 0, 1)), a.p
    t_ = ((ax - o).cross(u).Y) / (a.d.cross(u).Y)
    a.turn(tuple(u * -1.0), x=(o + a.d * t_).X)
    a.saddle_on(tuple(ax), tuple(dn), OD[12])
    l122.slope = 0.05
    # exciter end bearing: straight down into the top of the header
    b = l123.run(n4, (0, -1, 0), t_other=ft(3))
    b.bellows(lb, 4)
    b.sight(window=(0, 0, 1))
    b.turn((0, 0, -1))
    b.saddle_on((n4[0], Y_DR, zc(n4[0])), tuple(dn), OD[12])
    l123.slope = 1.0
    R["122"], R["123"] = a, b
    # pot to tank
    t = l124.run(TN["T-N2"][0], (0, -1, 0), t_other=ft(8))
    t.saddle_on((X_POT, Y_POT, 0), (0, 0, 1), OD[16])
    top = U.return_pot(s, X_POT, Y_POT, R["pot_z"], TN["T-N2"][0][2])
    q = R["130"]
    q.go(300.0)
    q.flanges()
    q.turn((-1, 0, 0), y=Y_POT)
    q.turn((0, 0, -1), x=X_POT)
    q.up = (1, 0, 0)
    q.into((X_POT, Y_POT, top), ft(4))


# ================================================================ tank fittings
def tank_fittings(s: Sub, R):
    U.heaters(s, [TN["T-N6A"][0], TN["T-N6B"][0]])
    U.level_instrument(s, Location(TN["T-N5"][0]))
    # drain valve, blanked off
    r = Line(s, 144).run(TN["T-N3"][0], (0, -1, 0), t_other=ft(2))
    r.ball(stem=(0, 0, 1), note="Kept locked. The tank drain is also blanked off.")
    r.blind(note="Taken off only to connect a hose.")
    # filling point beside the right hand door
    f = Line(s, 143).run(TN["T-N7"][0], (0, 0, 1), t_other=ft(2), up=(1, 0, 0))
    f.ball(stem=(0, 1, 0), note="Shut except when in use.")
    f.go(20.0)
    f.turn((0, 1, 1))
    f.go(30.0)
    U.camlock(s, f.at(), "Oil is pumped in here through a filter cart, never poured in from a drum.")
    f.end()
    # breather, mist separator and vent
    p4 = TN["T-N4"][0]
    b = Line(s, 140).run(p4, (0, 0, 1), t_other=ft(4), up=(1, 0, 0))
    ba = R["141"]
    ba.stub_out(OD[12] / 2 + 60.0)
    ba.turn((0, 1, 0.02))
    ba.go(500.0)
    ba.flanges()
    end_y = p4[1] - TEE[4][1][3]
    side = ba.p + ba.d * ((end_y - ba.p.Y) / ba.d.Y)
    b.tee((0, -1, 0), 3, line=Line.all[141], z=side.Z)
    ba.join(at=side - ba.d * 1.0, tol=4.0)
    b.go(290.0)
    b._open()
    b.holds.append(b.s)
    at = b.p
    b._gasket()
    b._studs(ft(4))
    b.face = None
    pt, dr, t3 = U.mist_separator(s, Location((at.X, at.Y, at.Z), (0, 0, 90)))
    v = Line(s, 142).run(pt, dr, t_other=t3)
    xv, yv = pt[0], 1868.0
    v.turn((0, 0, 1), y=yv)
    v.up = (1, 0, 0)
    v.to(z=3795.0)
    v.flanges()
    through(142, "driven room, roof", (xv, yv), OD[3])
    v.to(z=6000.0)
    v.flanges()
    v.to(z=7900.0)
    v.end()
    U.vent_cap(s, Location((xv, yv, 7900.0)))
    # the separator is steadied from the post beside it
    zc, (xp, yp) = at.Z + 700.0, (X_L8 - 140.0, 1830.0)
    u = P.unit((xp - at.X, yp - at.Y, 0))
    big, small = max(abs(u.X), abs(u.Y)), min(abs(u.X), abs(u.Y))
    clear = (30.0 + 20.0 * small) / big + 0.5                            # square end of the brace just meets the face of the 60 mm post
    s.add("Separator clamp ring", fuse(tube(OD[10] + 12, OD[10], 50), *[box(OD[10] / 2 + 4, OD[10] / 2 + 34, k * 9 - 4, k * 9 + 4, 0, 50).moved(Location((0, 0, 0), (0, 0, 215))) for k in (-1, 1)]), Location((at.X, at.Y, zc - 25)), mat="304L")
    loc, ln = along((at.X + u.X * (OD[10] / 2 + 6.2), at.Y + u.Y * (OD[10] / 2 + 6.2), zc), (xp - u.X * clear, yp - u.Y * clear, zc))
    s.add("Separator brace", hss(40, 40, 4.0, ln), loc, mat="A500C", note="Holds the separator upright so its breather pipe carries no bending.")
    R["sep_z"] = zc
    R["140"], R["142"] = b, v


# ================================================================ accumulators, gauges, instruments
def accumulators(s: Sub, R):
    a = R["116"]
    y_a, z_m, xs = -4400.0, 290.0, (-4610.0, -4330.0)
    a.ball(stem=(0, 0, 1), note="Shuts the accumulators off for service.")
    a.turn((0, 0, -1), x=-4760.0)
    a.up = (1, 0, 0)
    a.turn((0, -1, 0), z=z_m)
    a.up = (0, 0, 1)
    a.turn((1, 0, 0), y=y_a)
    b = a.tee((0, 0, 1), 2, x=xs[0])
    a.turn((0, 0, 1), x=xs[1])
    zf = a.p.Z + WN(2) + G
    for r in (b, a):
        r.up = (1, 0, 0)
        r.into((r.p.X, r.p.Y, zf), ft(2))
    z0 = zf + WN(2) + 42.0
    s.std("FLG-2-150-10S-F316L", "Weld neck flange NPS 2 Class 150, ASME B16.5", lambda: flange(2, 150, "10S"), [Location((x, y_a, zf), (180, 0, 0)) for x in xs], mat="F316L")
    yb, xm = y_a + 150.0, sum(xs) / 2
    U.accumulators(s, [(x, y_a) for x in xs], z0, None, yb)
    s.add("Accumulator back bar", box(-270, 270, 0, 10, -10, 50), [Location((xm, yb, z0 + z)) for z in (330, 1180)], mat="A36")
    s.add("Accumulator post 80 x 80 x 5", hss(80, 80, 5.0, z0 + 1260 - FLOOR - 16), Location((xm, yb + 50, FLOOR + 16)), mat="A500C")
    s.add("Accumulator post foot", box(-125, 125, -80, 80, 0, 16), Location((xm, yb + 50, FLOOR)), mat="A36", note="Welded to the module floor.")


def instruments(s: Sub, R):
    """Gauge board with its tubing, transmitters and temperature elements."""
    names = ["Shaft-driven pump", "Standby pump", "Emergency pump", "Before the filters", "After the filters"]
    taps = [R[k] for k in ("tap105", "tap106", "tap112", "tap110", "tap111")]
    ends = U.gauge_board(s, -5800.0, -4560.0, -3700.0, 1330.0, 1690.0, FLOOR, names)
    U.add_root_valves(s, taps + [R["dp_in"], R["dp_out"], R["sense"]] + R["trip"])
    y_t = -3905.0
    order = sorted(range(5), key=lambda i: -abs(ends[i][1] - y_t))
    level = {i: 1062.0 + 24.0 * n for n, i in enumerate(order)}
    out = lambda q, d: tuple((q * Location((0, 0, d))).position)
    run = lambda nm, pts, r=30.0: s.add(nm, sweep_tube(_clean(pts), 12.0, 9.0, r=r), mat="316L", tol=0.25, note="12 mm stainless tube.")
    slots = []
    for i, q in enumerate(taps):
        a, b = out(q, 78.0), out(q, 78.0 + 45.0 + 9.0 * i)
        z, g = level[i], ends[i]
        if b[1] < y_t:
            slots.append(box(b[0] - 28, b[0] + 12, -5, 5, z - 10, z + 10))
        run(f"Gauge tube, {names[i].lower()}", [a, b, (b[0], b[1], z), (b[0], y_t, z), (g[0], y_t, z), (g[0], g[1], z), g])
    s.add("Tube carrier plate", cut(box(-5730.0, -3060.0, -3, 0, 1048, 1172), *slots), Location((0, y_t - 6.6, 0)), mat="GALV", spec="3 mm galvanised plate", note="Carries the gauge tubes along the front of the pumps.")
    s.add("Tube clamp", box(-15, 15, 0, 13, 1050, 1170), [Location((x, y_t + 6.2, 0)) for x in (-5600.0, -4950.0, -4250.0)], mat="6061", kind="buy", note="Holds all the gauge tubes against the carrier.")
    # sensing line of the spill valve, from after the filters to the top of its diaphragm
    a, top = out(R["sense"], 78.0), (R["pcv"] * Location(U.control_valve()["sense"])).position
    x_s, z_s = a[0] - 40.0, 2300.0
    run("Spill valve sensing tube", [a, (x_s, a[1], a[2]), (x_s, a[1], z_s), (x_s, top.Y, z_s), (top.X, top.Y, z_s), (top.X, top.Y, top.Z)])
    s.add("Sensing tube bracket", box(x_s + 6.5, FRAME_X[0] - 40, -3995, -3975, 1600, 2312), mat="A36", note="Welded to the frame post, with a clip for the tube.")
    # filter differential transmitter on the front frame post
    c = Location((FRAME_X[1], -4045.0, 1290.0))
    s.add("Differential transmitter manifold", box(-45, 45, -62, 0, -70, 0), c, mat="316L", kind="buy", note="Compares the pressure before and after the filters and calls for a filter change at 1.5 bar.")
    s.add("Transmitter bracket", box(-60, 60, 0, 20, -110, 0), c, mat="A36")
    tx = [c * Location((0, -31, 0))]
    a, yc = out(R["dp_in"], 78.0), c.position.Y - 31
    run("Filter differential tube, dirty side", [a, (a[0], a[1], 1255.0), (a[0], yc, 1255.0), (c.position.X + 45, yc, 1255.0)], r=16.0)
    a = out(R["dp_out"], 78.0)                                             # rises straight into the underside of the manifold
    run("Filter differential tube, clean side", [a, (a[0], a[1], 1150.0), (a[0], yc, 1150.0), (a[0], yc, 1220.0)], r=16.0)
    # three bearing pressure transmitters for the trip, on a shelf at the pipe rack
    z_s = 1600.0
    for q in R["trip"]:
        a = out(q, 78.0)
        run(f"Trip transmitter tube at X {a[0]:.0f}", [a, (a[0], a[1], z_s - 90), (a[0], a[1] + 110, z_s - 90), (a[0], a[1] + 110, z_s)])
        tx.append(Location((a[0], a[1] + 110, z_s), (0, 0, 90)))
    xa = [out(q, 0)[0] for q in R["trip"]]
    shelf = holes(box(-1230.0, max(xa) + 70, Y_R + 60, Y_R + 160, z_s - 10, z_s), [Location((x, Y_R + 110, z_s)) for x in xa], 14, 12)
    s.add("Transmitter shelf", shelf, mat="A36", note="Two out of three must agree before the set is tripped on low oil pressure.")
    s.add("Transmitter shelf arm", box(-1247.0, -1187.0, RACK_Y + 40, Y_R + 160, z_s - 50, z_s - 10), mat="A36")
    add_transmitter(s, tx, "Sends the oil pressure to the control system.")
    s.std("TE-well", "Temperature element in a thermowell", lambda: thermowell(100), R["tt"], mat="316L", kind="buy", note="Oil temperature after the control valve, at the bearing supply and at the cooler outlet.")
    s.std("TE-short", "Temperature element, short", lambda: thermowell(60), R["te"], mat="316L", kind="buy", note="Temperature of the oil leaving the gearbox and the generator bearing. The first sign of trouble.")
    K.small_valve(s, R["vents"])
    U.junction_box(s, Location((-5400.0, -2636.0, 1500.0)), "Oil module junction box", "Cables of the module's instruments end here, ready to be connected on site.")


def _clean(pts):
    """Drop repeated points and points on a straight line."""
    q = [V(*pts[0])]
    for p in pts[1:]:
        p = V(*p)
        if (p - q[-1]).length > 0.5:
            q.append(p)
    i = 1
    while i < len(q) - 1:
        a, b = (q[i] - q[i - 1]).normalized(), (q[i + 1] - q[i]).normalized()
        if a.dot(b) > 0.99999:
            q.pop(i)
        else:
            i += 1
    return [tuple(p) for p in q]


# ================================================================ supports
def supports_module(s: Sub, R):
    q = P.Posts(s, "oil module")
    sz = 70.0
    for x in (-2560.0, -3420.0):
        q.stand(R["101"], R["101"].spot(x=x), FLOOR, sz, a=140.0)
    for k, n, ln in (("ac_str", 6, "103"), ("dc_str", 4, "104")):
        loc, v = R[k]
        p = (loc * Location((0, v["foot"] - 10, 0))).position
        s.add(f"Strainer stool NPS {n}", fuse(tube(120, 108, p.Z - FLOOR - 8), box(-80, 80, -80, 80, -8, 0)), Location((p.X, p.Y, FLOOR + 8)), mat="A36")
        R[ln].hold(300.0)
    # two frames across the module: discharge header on top, relief header below
    zt, zr, zl = (z - OD[4] / 2 - 45 for z in (Z_H, Z_REL, Z_SUP))
    yf, yb, fx = -3985.0, -2596.0, FRAME_X
    for x in fx:
        q.post(x, yf, FLOOR, zt, 80.0, foot="none")
        q.arm((x, yf + 40, zt - 30), (x, yb - 40, zt - 30))
        q.arm((x, yf + 40, zr - 30), (x, yb - 40, zr - 30))
        q.rest(R["107"], R["107"].spot(x=x))
        q.rest(R["130h"], R["130h"].spot(x=x))
    for x in (-5400.0, *fx, -2430.0):
        q.post(x, yb, FLOOR, zl - 60, 80.0, foot="none")
    q.arm((-5440.0, yb, zl - 30), (-2390.0, yb, zl - 30))
    # lines leaving over the back beam
    for key in ("130", "111", "105", "108", "109"):
        r = R[key]
        p = q.rest(r, _spot_near(r, "y", yb, {"130": Z_SUP, "111": Z_SUP, "105": Z_MP, "108": Z_8, "109": Z_9}[key]))
        if p.Z - zl > 20:
            q.post(p.X, p.Y, zl, p.Z, 60.0, foot="none")
    # low runs
    q.stand(R["105"], R["105"].spot(y=-3480.0), FLOOR, sz, a=140.0)
    q.stand(R["130"], R["130"].spot(y=-3500.0), FLOOR, sz, a=140.0)
    q.stand(R["110"], R["110"].spot(x=-3170.0), FLOOR, sz, a=140.0)
    q.stand(R["111"], R["111"].spot(x=-3775.0), FLOOR, 60.0, a=110.0)
    q.stand(R["116"], R["116"].spot(y=-4256.0), FLOOR, 40.0, a=90.0)
    # temperature valve stands on its own post
    zc = Z_H - 118.0
    q.post(X_TCV, Y_AC - 22.0, FLOOR, zc - 12, 80.0, foot="none")
    s.add("Temperature valve seat", box(-90, 90, -90, 90, -12, 0), Location((X_TCV, Y_AC, zc)), mat="A36")
    q.draw()


def supports_outside(s: Sub, R):
    q = P.Posts(s, "outside")
    r = R["101"]
    q.stand(r, r.spot(y=-2320.0), 0.0, foot="concrete")
    q.stand(r, r.spot(x=-1770.0), 0.0, foot="concrete")
    q.stand(R["102"], R["102"].s_after_valves, 0.0, foot="concrete")
    # bank over the walkway: posts on the outer side with one arm for each line
    top = Z_9 - OD[4] / 2 - 45
    for x in (-2050.0, -1560.0):
        py = Y_BANK - 150.0
        q.post(x, py, 0.0, top, 80.0, foot="concrete", a=220.0)
        for key in ("108", "109"):
            q.bracket(R[key], R[key].spot(x=x), (x, py))
    # yard side. The first two stand on the foundation block, where the anchors have to miss its reinforcing bars
    for (x, y), ax, off in (((215.0, 2760.0), "x", (0, -150.0)), ((X_YARD, 3580.0), "y", (-180.0, 0)), ((X_YARD, 5100.0), "y", (-150.0, 0))):
        px, py = x + off[0], y + off[1]
        q.post(px, py, 0.0, top, 100.0, foot="concrete", a=240.0)
        for key, z in (("108", Z_8), ("109", Z_9)):
            q.bracket(R[key], _spot_near(R[key], ax, x if ax == "x" else y, z), (px, py), half=50.0)
    # cold manifold under the cooler
    for key, y in (("109a", 5150.0), ("109b", 6500.0)):
        q.stand(R[key], R[key].spot(y=y), 0.0, 60.0, foot="concrete", a=160.0)
    q.draw()


def _spot_near(run, axis, value, z):
    """Distance along a run to a coordinate on the level stretch at height z."""
    i = "xyz".index(axis)
    for (s0, a), (s1, b) in zip(run.trace, run.trace[1:]):
        u, w = tuple(a)[i], tuple(b)[i]
        if abs(w - u) > 1 and min(u, w) - 0.01 <= value <= max(u, w) + 0.01 and abs(a.Z - z) < 2 and abs(b.Z - z) < 2:
            return s0 + (value - u) / (w - u) * (b - a).length
    raise ValueError(f"line {run.l.no}: no stretch at {axis} = {value}, Z = {z}")


def supports_room(s: Sub, R):
    """Pipe rack along the left wall of the driven room, saddles under the drain header, and the crossing by the gearbox."""
    q = P.Posts(s, "driven room")
    z0 = L.BASE_TOP
    for x in RACK_X:
        pump_line, sup, gen = X_MP + 200 < x < 660, X_111 + 150 < x < -200, x < X_111 - 300
        q.post(x, RACK_Y, z0, Z_MP - OD[4] / 2 - 45 if pump_line else Z_SUP - OD[2] / 2 - 45, 80.0, a=120.0)
        if pump_line:
            q.bracket(R["105"], _spot_near(R["105"], "x", x, Z_MP), (x, RACK_Y))
        if sup:
            q.bracket(R["111"], _spot_near(R["111"], "x", x, Z_SUP), (x, RACK_Y))
        if gen:
            q.bracket(R["114"], _spot_near(R["114"], "x", x, Z_SUP), (x, RACK_Y))
        if x > -200:
            q.bracket(R["115"], _spot_near(R["115"], "x", x, Z_PR), (x, RACK_Y))
    # the priming line hangs from the pump line where there is nothing to stand on
    a, b = R["105"], R["115"]
    top = q.seat(a, _spot_near(a, "y", 165.0, Z_MP))
    low = q.seat(b, _spot_near(b, "y", 165.0, Z_PR), down=(0, 0, 1))
    s.add("Priming line hanger", box(-15, 15, 22, 44, 0, top.Z - low.Z), Location((low.X, low.Y, low.Z)), mat="A36")
    # drain header
    for x in (-640.0, -2740.0, -4100.0, -5600.0):
        q.stand(R["120"], R["120"].spot(x=x), z0, 100.0, a=200.0)
    # shaft-driven pump suction
    r = R["102"]
    q.stand(r, _spot_near(r, "x", 522.0, 1000.0), z0, a=160.0, ln=60.0)
    q.shoe(r, _spot_near(r, "y", -360.0, 1000.0), z0)
    s.add("Pump suction support beam 80 x 80 x 5", hss(80, 80, 5.0, 1400.0), Location(Plane(origin=(860.0, -270.0, z0 + 40), x_dir=(1, 0, 0), z_dir=(0, 1, 0))), mat="A500C",
          note="Lies on the two gearbox girders over the grating and carries the elbow under the pump. Lifts out in one piece.")
    p = q.seat(r, _spot_near(r, "y", 400.0, 1000.0))
    q.post(860.0, p.Y, z0 + 80, p.Z, 60.0, foot="none")
    # cooler lines: under the drain header, then past the tank fittings
    a, c = R["108"], R["109"]
    for rr, y in ((a, -1205.0), (c, -1105.0)):
        q.stand(rr, _spot_near(rr, "y", y, Z_LOW), z0, 60.0, a=90.0)
    q.stand(a, _spot_near(a, "y", -150.0, Z_R8), z0, 60.0, a=110.0)
    for y in (1010.0, 1830.0):
        px = X_L8 - 140.0
        q.post(px, y, z0, Z_R9 - OD[4] / 2 - 45 if y < 1500 else R["sep_z"] + 40.0, 60.0, a=110.0)
        for rr, z in ((a, Z_R8), (c, Z_R9)):
            q.bracket(rr, _spot_near(rr, "y", y, z), (px, y), half=30.0)
    q.draw()


def supports_vent(s: Sub, R):
    """The vent is held twice at the roof steel and twice at the filter house wall, so the top is free to stand in the wind."""
    q = P.Posts(s, "vent")
    v = R["142"]
    xv, yv = v.p.X, v.p.Y
    y_edge, z_b, z_t, tf = 2350.0 - 127.0, 4044.0, 4350.0, 14.6              # inner flange edge, underside, top and flange thickness of the W12x53 beam
    y0 = yv + OD[3] / 2 + 10
    arm = cut(hss(40, 40, 4.0, 2300.0 - y0), rod(13.5, 100).moved(Location((0, 50, y_edge - 18 - y0), (90, 0, 0))))
    lie = lambda z: Location(Plane(origin=(xv, y0, z), x_dir=(1, 0, 0), z_dir=(0, 1, 0)))
    for z in (z_b - 20, z_t + 20):
        q.seat(v, v.spot(z=z), down=(0, 1, 0))
    s.add("Vent bracket arm 40 x 40 x 4", arm, [lie(z_b - 20), lie(z_t + 20)], mat="A500C", note="Clamped to the roof beam flange, no drilling or welding on the main steel.")
    s.add("Vent bracket packer", holes(box(-30, 30, y_edge - 34, y_edge, 0, tf), [Location((0, y_edge - 18, tf))], 13.5, tf + 1), [Location((xv, 0, z_b)), Location((xv, 0, z_t - tf))], mat="A36")
    s.add("Vent bracket clip", holes(box(-30, 30, y_edge - 34, y_edge + 45, 0, 10), [Location((0, y_edge - 18, 10))], 13.5, 11), [Location((xv, 0, z_b + tf)), Location((xv, 0, z_t - tf - 10))], mat="A36")
    bolts(s, 12, [Location((xv, y_edge - 18, z)) for z in (z_b + tf + 10, z_t + 40)], grip=50 + tf)
    # braces to the wall rails of the filter house
    x_f, y_f = -1425.0, 1908.0
    zs = (5400.0, 6240.0)
    a, b = (xv - OD[3] / 2 - 10, yv + 2.0, 0), (x_f + 8, y_f, 0)
    loc, ln = along(a, b)
    for z in zs:
        q.seat(v, v.spot(z=z), down=(-1, 0, 0))
    s.add("Vent brace 30 x 30 x 3", _between(hss(30, 30, 3.0, ln + 40).moved(Location((0, 0, -20))).moved(loc), x_f + 8, a[0]), [Location((0, 0, z)) for z in zs], mat="A500C")
    pads = [frame((x_f + 8, y_f + k * 30, 0), (1, 0, 0)) for k in (-1, 1)]
    s.add("Vent brace end plate", holes(box(x_f, x_f + 8, y_f - 44, y_f + 44, -24, 24), pads, 9, 10), [Location((0, 0, z)) for z in zs], mat="A36", note="Screwed to a wall rail of the air filter house.")
    bolts(s, 8, [Location((0, 0, z)) * p for z in zs for p in pads], nut=False, L=16)
    q.draw()


def _between(shape, x0, x1):
    """Trim a shape to a range of X."""
    b = shape.bounding_box()
    return P._single_solid(shape.intersect(box(x0, x1, b.min.Y - 1, b.max.Y + 1, b.min.Z - 1, b.max.Z + 1)))


def markers(R):
    """Yellow bands with flow arrows on the long runs."""
    for k, ax, v, z, side in (
            ("101", "y", -2100.0, None, (1, 0, 0)), ("101", "x", -3400.0, None, (0, 1, 0)), ("102", "y", -150.0, 1000.0, (0, 0, 1)), ("105", "x", -1700.0, Z_MP, (0, 1, 0)), ("105", "x", -3000.0, Z_MP, (0, 1, 0)),
            ("107", "x", -4000.0, None, (0, -1, 0)), ("111", "x", -900.0, Z_SUP, (0, 1, 0)), ("111", "x", -2700.0, Z_SUP, (0, 1, 0)), ("114", "x", -4900.0, Z_SUP, (0, 1, 0)), ("120", "x", -4800.0, None, (0, 1, 0)),
            ("120", "x", -1400.0, None, (0, 1, 0)), ("130h", "x", -3700.0, None, (0, -1, 0)), ("130", "y", -2300.0, Z_SUP, (1, 0, 0)), ("108", "x", -1500.0, Z_8, (0, -1, 0)), ("109", "x", -1500.0, Z_9, (0, -1, 0)),
            ("108", "y", 1250.0, Z_R8, (0, 0, 1)), ("109", "y", 1250.0, Z_R9, (0, 0, 1)), ("108", "y", 4200.0, Z_8, (1, 0, 0)), ("109", "y", 4200.0, Z_9, (1, 0, 0)), ("115", "x", 100.0, Z_PR, (0, 1, 0))):
        r = R[k]
        r.mark(r.spot(**{ax: v}) if z is None else _spot_near(r, ax, v, z), side)
    R["111"].mark(R["111"].spot(z=1650.0), (0, -1, 0))
    R["110"].mark(R["110"].spot(z=1100.0), (0, -1, 0))
    R["142"].mark(R["142"].spot(z=4800.0), (0, 1, 0))


# ================================================================ build
def build():
    s = P.OilSub("lube", "LO")
    Line.all.clear()
    PENETRATIONS.clear()
    R, deck = {}, []
    R["l105"], R["l108"], R["l111"], R["l112"] = Line(s, 105), Line(s, 108), Line(s, 111), Line(s, 112)
    q, hk = H.flow(), H.heat()
    s.say(f"Bearings and gear teeth put {hk:.0f} kW into the oil. Carrying that away takes {q:.0f} litres a minute.")
    s.say("Setting two pumps on a steel frame beside the package: one electric standby, one on batteries for blackouts.")
    U.pump_set(s, "Standby pump", X_AC - AC["suction"][1], Y_AC, Z_P, 0, AC, 180, "18.5 kW, 4 pole", FLOOR, deck, 95.0,
               "Full flow, 850 L/min. Runs before start-up and during shut-down, and starts by itself if the oil pressure falls.")
    U.pump_set(s, "Emergency pump", X_DC + DC["suction"][1], Y_DC, Z_P, 180, DC, 132, "4 kW, 125 V direct current", FLOOR, deck, 48.0,
               "Runs from the station battery if all power is lost, so the bearings keep their oil while 80 MJ of spinning weight comes to rest.")
    suction(s, R)
    R["103"].into((X_AC, Y_AC + AC["suction"][2], Z_P), ft(6))
    R["104"].into((X_DC, Y_DC + DC["suction"][2], Z_P), ft(4))
    s.say("Running the suction pipe to the pump on the end of the gearbox, with a foot valve so it never runs dry.")
    main_pump_suction(s, R)
    main_pump_discharge(s, R)
    s.say("Joining the pumps to one header, each with its own relief valve and check valve.")
    discharge(s, R)
    temperature(s, R)
    s.say("Adding twin filters, 10 microns. One can be opened for cleaning while the other keeps working.")
    U.duplex_filter(s, X_FT, Y_FT, FLOOR, Z_IN, Z_OUT, 415.0, deck)
    supply(s, R)
    accumulators(s, R)
    s.say(f"Building the oil cooler: {H.COOLER['rows'] * H.COOLER['high'] * 2} finned tubes and two large fans, sized for a 45 °C day.")
    C = K.build(s)
    cooler_lines(s, R, C)
    s.say("Laying the return pipes. Oil runs back by gravity, so every one of them slopes.")
    drains(s, R)
    s.say("Fitting the tank heaters, level switches, and a separator that keeps oil mist out of the air.")
    tank_fittings(s, R)
    instruments(s, R)
    s.say("Standing every pipe on its own supports.")
    module_base(s, deck)
    supports_module(s, R)
    supports_outside(s, R)
    supports_room(s, R)
    supports_vent(s, R)
    s.say("Adding a small high pressure pump that floats the generator shaft on oil before it is turned slowly.")
    PENETRATIONS.extend(JK.build(s, R, _spot_near))
    markers(R)
    for ln in Line.all.values():
        for r in ln.runs:
            r._finish()
    out = BUILD / "lube"
    out.mkdir(parents=True, exist_ok=True)
    (out / "lines.json").write_text(json.dumps({n: ln.record() for n, ln in sorted(Line.all.items())}, indent=1), encoding="utf-8")
    (out / "penetrations.json").write_text(json.dumps(PENETRATIONS, indent=1), encoding="utf-8")
    s.close()


if __name__ == "__main__":
    build()
