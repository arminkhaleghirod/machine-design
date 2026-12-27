"""Everything low voltage inside the control house: motor control centre, control and protection panels, battery, charger, supply.

Facing the generator wall, left to right from the west door: motor control centre, 15 kV switchgear (_el_gear), battery at the
far end. Facing the other long wall: marshalling, protection and excitation, turbine control, then the clear wall opposite the
15 kV switchgear, then uninterruptible supply and battery charger.
"""
from __future__ import annotations

from ._el_common import *
from ._el_house import HX0, HX1, HY0, HY1, IX0, IX1, IY0, IY1, X_CTRL, Y_LV, ZFL
from ._el_gear import lamp, relay_face, switch_knob

# ---------------------------------------------------------------- motor control centre
MX0, MW, MD, MH = -6390.0, 508.0, 508.0, 2286.0
MY0, MYF = IY0 + 10.0, IY0 + 10.0 + 508.0
HALF = 152.4                                                    # one half space, 6 in
Z_UNIT = ZFL + 75.0 + 150.0
#  (what the door says, half spaces, kind)
UNITS = [
    [("Main breaker 800 A", 6, "main"), ("Meter and surge protector", 2, "meter"), ("Feeders, air conditioners 1 and 2 and small power panel", 2, "feeder"), ("Drive, booster fan A 7.5 kW", 2, "drive")],
    [("Soft starter, hydraulic start pump 90 kW", 6, "soft"), ("Contactor, oil tank heaters 12 kW", 2, "starter"), ("Feeder, engine oil heaters and cooler fans 8.4 kW", 2, "feeder"),
     ("Contactors, generator heaters 2 kW and water module heaters 3.6 kW", 2, "starter")],
    [("Starter, standby oil pump 18.5 kW", 2, "starter"), ("Starter, NOx water pump A 15 kW", 2, "starter"), ("Starter, NOx water pump B 15 kW", 2, "starter"),
     ("Starter, enclosure extract fan A 5.5 kW", 2, "starter"), ("Starter, enclosure extract fan B 5.5 kW", 2, "starter"), ("Starter, gearbox barring motor 7.5 kW", 2, "starter")],
    [("Starter, oil cooler fan A 15 kW", 2, "starter"), ("Starter, oil cooler fan B 15 kW", 2, "starter"), ("Starters, oil mist fan 1.1 kW and gearbox end fan 0.55 kW", 2, "starter"),
     ("Drive, booster fan B 7.5 kW", 2, "drive"), ("Drive, booster fan C 7.5 kW", 2, "drive"), ("Starter, jacking oil pump 5.5 kW", 2, "starter")],
]
X_LVIN = MX0 + 254.0                                            # the 480 V feeder drops into the middle of the first section
LV_OFF = tuple(-112.5 + 45.0 * k for k in range(6))             # its six cables, side by side, from Y_LV


@cached
def disconnect_handle():
    return fuse(box(-32, 32, -70, 70, 0, 8), rod(52, 18).moved(at(z=8)), box(-9, 9, -6, 62, 18, 34)), box(-32, 32, 50, 68, 8, 9.5)


TRAY_Y0 = 7560.0                                               # where the trays start over the cabinets
RUNGS = [TRAY_Y0 - RUNG / 2 - RUNG * k for k in range(13)]     # rung positions of the first tray section


def gland_places(items, ys):
    """Put glands in staggered rows. items: (key, x, diameter). A cable turning into the tray must miss the rungs, and glands must miss each other."""
    out = {}
    for key, x, d in items:
        rr = min(max(5.0 * d, 60.0), 175.0)
        a = np.radians(np.linspace(0, 90, 46))
        py, pz = -rr + rr * np.cos(a), d / 2 - rr + rr * np.sin(a)          # middle line of the bend, from the gland column, heights from the rung tops

        def clear(y):
            for g in RUNGS:
                dy = np.maximum(np.abs(y + py - g) - 16.0, 0.0)
                dz = np.maximum(np.maximum(pz, -20.0 - pz), 0.0)
                if np.hypot(dy, dz).min() < d / 2 - 0.01 and not (np.hypot(dy, dz)[pz >= d / 2 - 0.02].min(initial=99) < d / 2 and np.hypot(dy, dz)[pz < d / 2 - 0.5].min(initial=99) >= d / 2 + 1.5):
                    return False
            return True
        for y in ys:
            if not clear(y):
                continue
            if all(math.hypot(x - a, y - b) > 0.5 * 1.18 * 1.42 * (d + e) + 2 for a, b, e in out.values()):
                out[key] = (x, y, d)
                break
        else:
            raise ValueError(f"no room for a gland: {key}, {d} mm at x {x:.0f}")
    return out


@cached
def motor_glands():
    """Motor cables leaving the top of the motor control centre: {(route, number): (x, y, diameter)}, each straight under its place in the tray."""
    out = {}
    for route, xc in zip(("west", "east"), X_CTRL):
        rows, _ = assign(route)
        items = [((route, n), xc + r["d"], r["od"]) for n, r in enumerate(rows) if r["kind"] == "power" and "DC" not in r["use"] and "field" not in r["use"]]
        out.update(gland_places(items, [MY0 + 95.0 + 6 * k for k in range(48)]))
    return out


@cached
def signal_glands():
    """Signal cables leaving the top of the cabinets under the start of each tray."""
    out = {}
    for route, xc in zip(("west", "east"), X_CTRL):
        rows, _ = assign(route)
        items = [((route, n), xc + r["d"], r["od"]) for n, r in enumerate(rows) if (route, n) not in motor_glands()]
        out.update(gland_places(items, [7330.0 + 6 * k for k in range(30)]))
    return out


def mcc(s: Sub):
    s.say("Fitting the motor control centre: one drawer for every pump, fan and heater on the site.")
    E = (0, 600, 0)
    n = len(UNITS)
    xs = [MX0 + MW * (i + 0.5) for i in range(n)]
    s.add("Motor control centre base", cut(box(MX0, MX0 + n * MW, MY0, MYF - 25, ZFL, ZFL + 75), box(MX0 + 5, MX0 + n * MW - 5, MY0 + 5, MYF - 30, ZFL - 1, ZFL + 76)), mat="HDG")
    body = tray_box(-MW / 2 + 0.5, MW / 2 - 0.5, MY0, MYF - 24, ZFL + 75, ZFL + MH, 2.0, "y+")
    hx = [at(x, 0, 0) for x in xs]
    zb = Z_UNIT + 12 * HALF + 65
    body = cut(body, box(-190, 190, MY0 + 60, MY0 + 420, ZFL + MH - 9, ZFL + MH + 9), box(-300, 300, MY0 + 45, MY0 + 150, zb - 45, zb + 45), box(-300, 300, MY0 + 190, MY0 + 216, ZFL + 82, ZFL + 138))
    s.add("Motor control centre section, housing", body, hx, mat="PANEL", note="508 mm wide and deep, braced for 42 kA.")
    s.add("Section wireway partition", box(142, 144, MY0 + 160, MYF - 30, Z_UNIT, Z_UNIT + 12 * HALF), hx, mat="GALV")
    s.add("Unit back panel", box(-MW / 2 + 4, 140, MY0 + 158, MY0 + 160, Z_UNIT, Z_UNIT + 12 * HALF), hx, mat="GPO3", note="Glass polyester barrier in front of the vertical bus. The drawers plug through it.")
    top, bot = ZFL + MH - Z_UNIT - 12 * HALF, 150.0
    face = lambda x, z: frame((x, MYF, z), (0, 1, 0), (-1, 0, 0))
    s.add("Top wireway cover", pan(MW - 4, top - 4, 1.8, 20.0), [face(x, Z_UNIT + 12 * HALF + top / 2) for x in xs], mat="PANEL", explode=E)
    s.add("Bottom wireway cover", pan(MW - 4, bot - 4, 1.8, 20.0), [face(x, ZFL + 75 + bot / 2) for x in xs], mat="PANEL", explode=E)
    s.add("Vertical wireway door", pan(104, 12 * HALF - 4, 1.8, 20.0), [face(x + 199, Z_UNIT + 6 * HALF) for x in xs], mat="PANEL", explode=E)
    # bus
    hb = [box(MX0 + 12, MX0 + n * MW - 12, MY0 + 60 + 34 * i, MY0 + 66 + 34 * i, Z_UNIT + 12 * HALF + 40, Z_UNIT + 12 * HALF + 90) for i in range(3)]
    s.add("Horizontal bus, 800 A", hb[0], [at(0, 34 * i, 0) for i in range(3)], mat="CU-AG")
    s.add("Vertical bus, 300 A", box(-12, 12, 0, 5, Z_UNIT + 20, Z_UNIT + 12 * HALF + 90), [at(x + 70 * (i - 1) - 50, MY0 + 55 + 34 * i, 0) for x in xs for i in range(3)], mat="CU-AG")
    s.add("Bus support", cut(box(-190, 110, MY0 + 6, MY0 + 150, -20, 20), *[box(70 * (i - 1) - 50 - 13, 70 * (i - 1) - 50 + 13, MY0 + 54 + 34 * i, MY0 + 61 + 34 * i, -30, 30) for i in range(3)]), [at(x, 0, z) for x in xs for z in (Z_UNIT + 200, Z_UNIT + 900, Z_UNIT + 1600)], mat="GPO3")
    s.add("Earth bar, motor control centre", box(MX0 + 10, MX0 + n * MW - 10, MY0 + 200, MY0 + 206, ZFL + 90, ZFL + 130), mat="CU")
    gl = list(motor_glands().values())
    for i, x in enumerate(xs):
        used = [(X_LVIN, Y_LV + o, 27.0) for o in LV_OFF] if i == 0 else [g for g in gl if abs(g[0] - x) < MW / 2]
        pl = box(x - 215, x + 215, MY0 + 40, MY0 + 440, ZFL + MH, ZFL + MH + 3)
        for cx, cy, od in used:
            pl = holes(pl, at(cx, cy, ZFL + MH + 3), gland_hole(od), 6)
            many(s, f"EL-GLAND-{od:.0f}-P", f"Cable gland for {od:.0f} mm cable, plate mounted", lambda od=od: gland(od, 3.0), at(cx, cy, ZFL + MH + 3), mat="6061" if i == 0 else "BRONZE", kind="buy")
        s.add(f"Top cable plate, section {i + 1}", pl, mat="GALV" if i else "AL5052", note="" if i else "Aluminium: single core cables pass through it.")
    lq = [Location(Plane(origin=(X_LVIN - 13.5, Y_LV + o, 2758.0), x_dir=(1, 0, 0), z_dir=(0, 0, 1))) for o in LV_OFF]
    lv_lug = lambda: lug(27.0, 95.0, 38.0, 8.0, 74.0, 13.5)
    many(s, "EL-LUG-500", "Compression lug, 500 kcmil, two hole", lv_lug, lq, mat="CU-AG", kind="buy")
    pad = cut(box(-10, 0, -43, 43, -98, 12), *[cyl(13.5, 20, "x", -15, y, z) for y in (-22.5, 22.5) for z in LUG_HOLES])
    s.add("Incoming terminal, 480 V", pad, [at(X_LVIN - 13.5, Y_LV + (k - 1) * 90.0, 2758.0) for k in range(3)], mat="CU-AG")
    bolts(s, 12, [frame((X_LVIN - 5.5, Y_LV + o, 2758.0 + z), (1, 0, 0)) for o in LV_OFF for z in LUG_HOLES], grip=18)
    hnd, tag = disconnect_handle()
    hq, lamps, knobs, hin = [], {"R": [], "G": [], "Y": []}, [], []
    for i, col in enumerate(UNITS):
        z = Z_UNIT + 12 * HALF
        for name, k, kind in col:
            h = k * HALF
            z -= h
            zc = z + h / 2
            q = face(xs[i] - 53, zc)
            s.add(f"{name}", pan(398, h - 3, 1.8, 20.0), q, mat="PANEL", kind="buy", explode=E, note="Door cannot be opened with the switch on." if kind in ("starter", "main", "soft", "drive") else "")
            if kind != "spare":
                hq.append(q * at(-155, h / 2 - (76 if h < 400 else 150), 0))
            if kind in ("starter", "soft", "drive"):
                for c, dx in (("R", 60), ("G", 10)):
                    lamps[c].append(q * at(dx, h / 2 - 76, 0))
                knobs.append(q * at(120, h / 2 - 76, 0))
            if kind in ("soft", "drive", "meter", "main"):
                case, scr, _ = relay_face(120.0, 120.0)
                many(s, "EL-HMI-S", "Display unit", lambda: fuse(case), q * at(0, 0 if kind in ("meter",) else -40, 0), mat="BLACKBOX", kind="buy", explode=E)
                many(s, "EL-HMI-SG", "Display screen", lambda: scr, q * at(0, 0 if kind in ("meter",) else -40, 0), mat="GLASS", kind="buy", finish="blue", explode=E)
            # what is inside the drawer
            yb = MY0 + 160
            if kind != "spare":
                gear = [box(-180, 120, 60, 62, -h / 2 + 12, h / 2 - 12)]
                many(s, f"EL-UNIT-PAN-{k}", f"Drawer pan, {k * 6} in", lambda gear=gear: fuse(gear[0], *[box(a, a + 2, 0, 230, -h / 2 + 12, h / 2 - 12) for a in (-182, 120)]), at(xs[i] - 50 + 30, yb + 4, zc), mat="GALV", kind="buy")
                big = kind in ("main", "soft")
                bw, bh, bd = (210, 400, 150) if kind == "main" else (105, 160, 86)
                many(s, f"EL-MCCB-{'M' if kind == 'main' else 'S'}", "Moulded case breaker" if kind != "main" else "Main breaker 800 A", lambda bw=bw, bh=bh, bd=bd: fuse(box(-bw / 2, bw / 2, 0, bd, -bh / 2, bh / 2), box(-14, 14, bd, bd + 22, -18, 18)),
                     at(xs[i] - 50 + (70 if not big else 0), yb + 66, zc + (h / 2 - 100 if kind != "main" else 0)), mat="BLACKBOX", kind="buy")
                if kind in ("starter", "drive", "soft"):
                    many(s, "EL-CONTACTOR", "Contactor and overload relay", lambda: fuse(box(-42, 42, 0, 100, -45, 45), box(-38, 38, 0, 80, -95, -48)), at(xs[i] - 110, yb + 66, zc + (0 if h < 400 else 150)), mat="BLACKBOX", kind="buy", finish="grey")
                if kind == "soft":
                    many(s, "EL-SOFTSTART", "Soft starter, 180 A", lambda: fuse(box(-150, 100, 0, 210, -230, 180), *[box(-140 + 22 * j, -136 + 22 * j, 210, 226, -220, 170) for j in range(11)]), at(xs[i] - 45, yb + 66, zc - 170), mat="BLACKBOX", kind="buy", finish="grey", mass=24.0,
                         note="Raises the voltage gradually, so the 90 kW motor draws three times its running current instead of six.")
    many(s, "EL-MCC-HANDLE", "Switch handle, can be padlocked off", lambda: hnd, hq, mat="BLACKBOX", kind="buy", explode=E)
    many(s, "EL-MCC-TAG", "On and off label", lambda: tag, hq, mat="BLACKBOX", kind="buy", finish="red", explode=E)
    for c, fin in (("R", "red"), ("G", "green")):
        many(s, f"EL-LAMP-{c}", "", lamp, lamps[c], mat="BLACKBOX", kind="buy", explode=E)
    many(s, "EL-KNOB", "", switch_knob, knobs, mat="BLACKBOX", kind="buy", explode=E)
    s.add("Insulating mat", box(MX0, MX0 + n * MW, MYF + 60, MYF + 960, ZFL, ZFL + 6), mat="RUBBER", note="ASTM D178, class 2. For anyone standing at the open drawers.")


# ---------------------------------------------------------------- cabinets against the +Y wall
D_CAB, Y_CAB = 600.0, IY1 - 600.0                               # depth and front plane
CABS = dict(MSH=(-6375.0, 600.0), GPP=(-5775.0, 600.0), TCP=(-5175.0, 800.0), UPS=(-985.0, 600.0), CHG=(-385.0, 600.0))      # left edge in X, width


def cab(s: Sub, key, name, h=2100.0, note="", door_holes=(), mass=None):
    """Cabinet with plinth, body, door, back plate. Returns placements: body (local +Y out of the front) and door face."""
    x0, w = CABS[key]
    q = at(x0 + w / 2, Y_CAB, ZFL, rz=180)
    E = (0, -500, 0)
    s.add(f"{name}: plinth", cut(box(-w / 2 + 1, w / 2 - 1, -D_CAB + 1, -2, 0, 100), box(-w / 2 + 4, w / 2 - 4, -D_CAB + 4, -5, -1, 101)), q, mat="PANEL", kind="buy", finish="black")
    s.add(f"{name}: body", tray_box(-w / 2 + 0.5, w / 2 - 0.5, -D_CAB + 1, -24, 100, h, 2.0, "y+"), q, mat="PANEL", kind="buy", mass=mass, note=note)
    qd = q * frame((0, 0, (100 + h) / 2), (0, 1, 0), (-1, 0, 0))
    s.add(f"{name}: door", pan(w - 4, h - 104, 2.0, 22.0, door_holes), qd, mat="PANEL", kind="buy", explode=E)
    many(s, "EL-HINGE-C", "Door hinge", hinge, [qd * at(w / 2 - 24, y) for y in (-(h - 360) / 2, 0, (h - 360) / 2)], mat="A2-70", kind="buy", explode=E)
    many(s, "EL-HANDLE-C", "Latch handle", swing_handle, qd * at(-w / 2 + 34, -60), mat="A356", kind="buy", finish="black", explode=E)
    s.add(f"{name}: mounting plate", box(-w / 2 + 45, w / 2 - 45, -D_CAB + 30, -D_CAB + 32.5, 160, h - 60), q, mat="GALV", kind="buy")
    many(s, "EL-EYE-12", "Lifting eye M12", lambda: fuse(rod(28, 7), Solid.make_torus(15, 5).moved(at(z=24, rx=90)), rod(12, 12)), [q * at(sx * (w / 2 - 45), y, h) for sx in (-1, 1) for y in (-70, -D_CAB + 70)], mat="A105", kind="buy")
    return q, qd


def ducts_and_terms(s: Sub, q, w, h, rows, n, y=-D_CAB + 32.5, first=300.0):
    """Wiring duct and terminal rows on a mounting plate."""
    pitch = (h - 160 - first) / rows
    many(s, f"EL-DUCT-{w - 100:.0f}", "Wiring duct, slotted", lambda: box(-(w - 100) / 2, (w - 100) / 2, 0, 60, -25, 25), [q * at(0, y, first + pitch * i) for i in range(rows + 1)], mat="PVC", kind="buy")
    many(s, f"EL-TERMROW-{n}", f"Terminal row, {n} way", lambda: Compound(children=[box(-n * 4 + i * 8, -n * 4 + i * 8 + 6.8, 0, 46, -28, 28) for i in range(n)]), [q * at(0, y, first + pitch * (i + 0.5)) for i in range(rows)], mat="BLACKBOX", kind="buy", finish="grey")


@cached
def meter96():
    return fuse(box(-48, 48, -48, 48, 0, 8), rod(84, 11)), rod(76, 1.2).moved(at(z=11))


def panels(s: Sub):
    s.say("Fitting the control panels: turbine control, generator protection with synchronising, and the marshalling cabinet.")
    E = (0, -500, 0)
    case, scr, keys = relay_face()
    # ---- generator protection, excitation and synchronising
    q, qd = cab(s, "GPP", "Generator protection and excitation panel", note="Two independent protection relays, a two channel voltage regulator, the synchroniser, and the 125 V DC breakers in its foot.")
    rl = [qd * at(x, 560) for x in (-120, 120)] + [qd * at(0, 40)]
    many(s, "EL-RELAY-A", "", lambda: case, rl, mat="BLACKBOX", explode=E)
    many(s, "EL-RELAY-B", "", lambda: scr, rl, mat="GLASS", explode=E)
    many(s, "EL-RELAY-C", "", lambda: keys, rl, mat="BLACKBOX", explode=E)
    mb, mg = meter96()
    mq = [qd * at(x, 310) for x in (-150, 0, 150)]
    many(s, "EL-METER", "Panel meter 96 mm: grid volts, synchroscope, generator volts", lambda: mb, mq, mat="BLACKBOX", kind="buy", explode=E)
    many(s, "EL-METER-G", "Meter glass", lambda: mg, mq, mat="GLASS", kind="buy", finish="white", explode=E)
    many(s, "EL-LAMP-W", "Synchronising lamp", lamp, [qd * at(x, 225) for x in (-75, 75)], mat="BLACKBOX", kind="buy", finish="white", explode=E, note="Both dark means the generator is in step with the grid.")
    many(s, "EL-KNOB", "", switch_knob, [qd * at(x, -130) for x in (-150, 0)], mat="BLACKBOX", explode=E)
    many(s, "EL-86G", "Lockout relay 86G, hand reset", lambda: fuse(rod(80, 10), rod(46, 30), box(-9, 9, -62, 62, 22, 48)), qd * at(150, -130), mat="BLACKBOX", kind="buy", finish="red", explode=E, note="One trip from any serious fault throws this. It opens the breaker, kills the field and shuts the fuel, and stays thrown until someone resets it by hand.")
    many(s, "EL-TESTBLOCK", "", lambda: box(0, 1, 0, 1, 0, 1), [qd * at(x, -290) for x in (-130, 130)], mat="BLACKBOX", explode=E)
    ducts_and_terms(s, q, 600.0, 2100.0, 4, 56)
    s.add("Voltage regulator, two channels", fuse(*[box(-200 + 210 * i, -10 + 210 * i, -D_CAB + 94, -D_CAB + 270, 1360, 1660) for i in range(2)]), q, mat="BLACKBOX", kind="buy", finish="grey", mass=16.0, note="Feeds the exciter's stationary field with 0 to 25 A DC and holds generator voltage within half a percent.")
    # ---- marshalling
    q, qd = cab(s, "MSH", "Marshalling cabinet", note="Every field cable ends here first. Internal wiring then sorts the signals to the right panel.")
    for sx in (-1, 1):
        for i in range(5):
            many(s, "EL-TERMROW-28", "Terminal row, 28 way", lambda: Compound(children=[box(-112 + k * 8, -112 + k * 8 + 6.8, 0, 46, -28, 28) for k in range(28)]), q * at(sx * 122, -D_CAB + 32.5, 420 + 300 * i), mat="BLACKBOX", kind="buy", finish="grey")
    many(s, "EL-DUCT-V", "Wiring duct, vertical", lambda: box(-10, 10, 0, 60, 0, 1640), q * at(0, -D_CAB + 32.5, 260), mat="PVC", kind="buy")
    many(s, "EL-LOUVRE-CAB", "Ventilation grille", lambda: louvre(240.0, 160.0, 6), [qd * at(0, y) for y in (-860, 860)], mat="PANEL", kind="buy", explode=E)
    # ---- turbine control
    q, qd = cab(s, "TCP", "Turbine control panel", note="Runs the start sequence, holds speed and load, and watches every temperature, pressure and vibration. Three processors vote on the overspeed trip. Two 24 V, 80 A converters in its foot feed the metering and solenoid valves from the battery.")
    s.add("Operator screen, 19 in touch", box(-225, 225, 330, 670, 0, 12), qd, mat="BLACKBOX", kind="buy", explode=E, mass=7.0)
    s.add("Operator screen glass", box(-205, 205, 352, 655, 12, 13), qd, mat="GLASS", kind="buy", finish="blue", explode=E)
    s.add("Emergency stop", fuse(box(-45, 45, -45, 45, 0, 4), rod(34, 20), rod(62, 18).moved(at(z=20))), qd * at(270, 200), mat="BLACKBOX", kind="buy", finish="red", explode=E, note="Wired straight to the fuel valves and breaker, not through the computer.")
    s.add("Emergency stop collar", tube(96, 74, 26), qd * at(270, 200, 4), mat="BLACKBOX", kind="buy", finish="yellow", explode=E)
    many(s, "EL-KNOB", "", switch_knob, [qd * at(x, 200) for x in (-120, 20)], mat="BLACKBOX", explode=E)
    many(s, "EL-LAMP-R", "", lamp, qd * at(-250, 200), mat="BLACKBOX", explode=E)
    many(s, "EL-LAMP-G", "", lamp, qd * at(-200, 200), mat="BLACKBOX", explode=E)
    s.add("Fold-down keyboard shelf", box(-240, 240, 20, 36, 0, 210), qd, mat="PANEL", kind="buy", explode=E)
    ducts_and_terms(s, q, 800.0, 2100.0, 3, 80, first=300.0)
    rk = Compound(children=[box(-330, 330, 0, 8, -80, 80)] + [box(-326 + 50 * i, -279 + 50 * i, 8, 128, -76, 76) for i in range(13)])
    many(s, "EL-PLC", "Controller rack with input and output cards", lambda: rk, [q * at(0, -D_CAB + 93, z) for z in (1790, 1010)], mat="BLACKBOX", kind="buy", mass=9.5)
    many(s, "EL-PSU", "24 V power supply", lambda: box(-60, 60, 0, 125, -62, 62), [q * at(x, -D_CAB + 93, 575) for x in (-220, -80)], mat="BLACKBOX", kind="buy", finish="grey", mass=1.4)


def supplies(s: Sub):
    s.say("Adding the battery. It runs the emergency oil pump while the shafts coast down, and keeps the controls alive.")
    E = (0, -500, 0)
    _, scr, _ = relay_face(120.0, 120.0)
    case, _, _ = relay_face(120.0, 120.0)
    # uninterruptible supply
    q, qd = cab(s, "UPS", "Uninterruptible supply 5 kVA", h=1900.0, note="Makes clean 120 V AC from the station battery for the control computers, network and fire panel.")
    many(s, "EL-HMI-S", "", lambda: case, qd * at(0, 560), mat="BLACKBOX", explode=E)
    many(s, "EL-HMI-SG", "", lambda: scr, qd * at(0, 560), mat="GLASS", explode=E)
    many(s, "EL-LOUVRE-CAB", "", lambda: louvre(240.0, 160.0, 6), [qd * at(x, y) for x in (-125, 125) for y in (-740, 740)], mat="PANEL", explode=E)
    many(s, "EL-KNOB", "", switch_knob, qd * at(0, 390), mat="BLACKBOX", explode=E)
    s.add("Inverter and static switch modules", Compound(children=[box(-230, 230, -D_CAB + 40, -120, z, z + 210) for z in (300, 560, 820, 1080)]), q, mat="BLACKBOX", kind="buy", finish="grey", mass=96.0)
    # charger
    q, qd = cab(s, "CHG", "Battery charger 125 V, 75 A", h=1900.0, note="Two rectifiers share the load. Either one alone keeps the battery full.")
    mb, mg = meter96()
    mq = [qd * at(x, 620) for x in (-90, 90)]
    many(s, "EL-METER", "", lambda: mb, mq, mat="BLACKBOX", explode=E)
    many(s, "EL-METER-G", "", lambda: mg, mq, mat="GLASS", explode=E)
    many(s, "EL-LAMP-G", "", lamp, [qd * at(x, 520) for x in (-60, 0, 60)], mat="BLACKBOX", explode=E)
    many(s, "EL-LOUVRE-CAB", "", lambda: louvre(240.0, 160.0, 6), [qd * at(x, y) for x in (-125, 125) for y in (-740, 800)], mat="PANEL", explode=E)
    s.add("Rectifier modules", Compound(children=[box(-230, 230, -D_CAB + 40, -140, z, z + 330) for z in (760, 1140)]), q, mat="BLACKBOX", kind="buy", finish="grey", mass=48.0)
    core = cut(box(-190, 190, -470, -250, 190, 560), box(-110, -30, -480, -240, 250, 500), box(30, 110, -480, -240, 250, 500))
    s.add("Charger transformer", fuse(core, box(-28, 28, -500, -220, 252, 498)), q, mat="LAM", kind="buy")
    # ---- battery: 60 gel cells on a three tier rack along the east wall
    y0, y1, xb, xf = IY0 + 15.0, IY0 + 1605.0, IX1 - 6.0, IX1 - 516.0
    tiers = (740.0, 1285.0, 1830.0)
    rows = (xb - 148.0, xb - 362.0)
    px, py = (xf + 20, xb - 20), (y0 + 21, (y0 + y1) / 2, y1 - 21)
    posts = [hss(40, 40, 3, tiers[-1] + 255 - ZFL - 12).moved(at(x, y, ZFL + 12)) for x in px for y in py]
    feet = [box(max(x - 60, xf), min(x + 60, xb), max(y - 60, y0), min(y + 60, y1), ZFL, ZFL + 12) for x in px for y in py]
    cross = [hss(40, 50, 4, xb - xf - 80).moved(Location(Plane(origin=(xf + 40, y, z - 45), x_dir=(0, 1, 0), z_dir=(1, 0, 0)))) for z in tiers for y in py]
    s.add("Battery rack frame, seismic", fuse(*posts, *feet, *cross), mat="A500C", finish="blue", note="Rated for earthquake shaking: every cell is boxed in by rails so none can walk off.")
    s.add("Cell support rail with plastic cover", box(-20, 20, y0 + 2, y1 - 2, -20, 0), [at(r + dx, 0, z) for z in tiers for r in rows for dx in (-62, 62)], mat="GALV", finish="grey")
    s.add("Side retaining rail", box(-1.5, 1.5, y0 + 2, y1 - 2, 0, 50), [at(x, 0, z + 210) for z in tiers for x in (rows[0] + 106, rows[1] - 106)] + [at((rows[0] + rows[1]) / 2, 0, z + 210) for z in tiers], mat="A36", finish="blue")
    ys = [y0 + 20 + 77.5 + 155 * i for i in range(10)]
    ql = [(x, y, z, k, i, j) for j, z in enumerate(tiers) for k, x in enumerate(rows) for i, y in enumerate(ys)]
    cell = box(-103, 103, -72.5, 72.5, 0, 340)
    s.add("Battery cell, 2 V 300 Ah, gel", cell, [at(x, y, z) for x, y, z, *_ in ql], mat="CELL", kind="buy", mass=27.0, note="60 in series make 125 V. Gel cells need no water and give off almost no gas.")
    s.add("Cell lid", fuse(box(-103, 103, -72.5, 72.5, 340, 355), rod(26, 10).moved(at(0, 0, 355))), [at(x, y, z) for x, y, z, *_ in ql], mat="CELL", kind="buy", finish="grey", mass=0.6)
    s.add("Cell terminal", fuse(rod(30, 12), rod(18, 26)), [at(x, y + d, z + 355) for x, y, z, *_ in ql for d in (-44, 44)], mat="BABBITT", kind="buy")
    st = holes(box(-14, 14, -46, 46, 0, 4), [at(0, d, 4) for d in (-33.5, 33.5)], 18.2, 6)
    s.add("Cell connector, plated copper", st, [at(x, y + 77.5, z + 367) for x, y, z, k, i, j in ql if i < 9], mat="CU-AG", kind="buy")
    ye, yn = ys[-1] + 44, ys[0] - 44                                       # the string runs out along one row, back along the other
    for j, z in enumerate(tiers):
        zt = z + 381
        s.add(f"Row to row cable, tier {j + 1}", cable([(rows[1], ye, zt), (rows[1], ye, zt + 55), (rows[0], ye, zt + 55), (rows[0], ye, zt)], 17.0, 50.0), mat="LV-CABLE", kind="buy")
    for j, (r, up_) in enumerate(((rows[1], 45.0), (rows[0], 74.0))):
        z0, z1, xo = tiers[j] + 381, tiers[j + 1] + 381, xf - 14
        s.add(f"Tier to tier cable {j + 1}", cable([(r, yn, z0), (r, yn, z0 + up_), (xo, yn, z0 + up_), (xo, yn, z1 + up_), (r, yn, z1 + up_), (r, yn, z1)], 17.0, 40.0), mat="LV-CABLE", kind="buy")
    # battery switch and small power panel on the walls
    q = Location(Plane(origin=(IX1, 5000, 2420), x_dir=(0, 1, 0), z_dir=(0, 0, 1)))
    for nm, sh, m in zip(("body", "door", "mounting plate", "rails", "terminals"), enclosure(400.0, 520.0, 200.0), ("PANEL", "PANEL", "GALV", "GALV", "BLACKBOX")):
        s.add(f"Battery switch and fuse box: {nm}", sh, q, mat=m, kind="buy")
    q = Location(Plane(origin=(IX0, 5650, 1150), x_dir=(0, -1, 0), z_dir=(0, 0, 1)))
    for nm, sh, m in zip(("body", "door", "mounting plate", "rails", "breakers"), enclosure(500.0, 1000.0, 160.0), ("PANEL", "PANEL", "GALV", "GALV", "BLACKBOX")):
        s.add(f"Small power panel: {nm}", sh, q, mat=m, kind="buy", note="Lighting, sockets, charger, uninterruptible supply and heat tracing." if nm == "body" else "")
    tr = cut(box(-230, 230, 0, 330, 0, 420), box(-227, 227, 3, 327, -1, 417))
    q = Location(Plane(origin=(IX0, 5650, 2560), x_dir=(0, -1, 0), z_dir=(0, 0, 1)))
    s.add("Lighting transformer 15 kVA, 480 to 208/120 V", tr, q, mat="PANEL", kind="buy", finish="grey", mass=88.0, note="Dry type, on wall brackets above the small power panel.")
    s.add("Lighting transformer core", box(-170, 170, 60, 270, 60, 340), q, mat="LAM", kind="buy", mass=1.0)
    s.add("Wall bracket", extrude_poly([(0, 0), (330, 0), (330, -8), (12, -230), (0, -230)], 8).moved(Location(Plane(origin=(-4, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0)))), [q * at(x, 0, 0) for x in (-180, 180)], mat="HDG")
    # house earth bar, by the west door
    eb = holes(box(-300, 300, -25, 25, 0, 6), [at(-260 + 65 * i, 0, 6) for i in range(9)], 11, 8)
    q = Location(Plane(origin=(IX0 + 40, 5650, ZFL + 330), x_dir=(0, -1, 0), z_dir=(1, 0, 0)))
    s.add("House earth bar 50 x 6", eb, q, mat="CU", note="Panels, battery rack and cable screens join here. Two cables tie it to the buried ring.")
    many(s, "EL-INS-38", "Earth bar standoff", lambda: rod(32, 40), [q * at(x, 0, -40) for x in (-228, 228)], mat="RESIN", kind="buy")


def build(s: Sub):
    mcc(s)
    panels(s)
    supplies(s)
