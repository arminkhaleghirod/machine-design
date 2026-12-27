"""Engineering checks for engine_ext. Loads come from build/basis.json and from the weights of the parts as drawn."""
from ..checks import Checks
from ._ee_lib import *
from . import _ee_agb as A, _ee_ducts as D, _ee_mounts as M, _ee_pipes as P

E, G = 2.05e5, 7.9e4
G0 = 9.81
FIXED = ("EE-FT", "EE-SHIM", "EE-DF2", "EE-DF3", "EE-DG", "EE-DR", "EE-BEL2", "EE-DH", "HB-M30", "W-M30", "HB-M16x40", "BC-", "EE-EXC", "EE-WS8")          # stands on the skid, not on the engine
FIXED_NAMES = ("Rear engine tower", "Service pipe rail", "Bleed duct", "Pipe post", "Guide ring")


def dressed(s):
    """Weight and centre of gravity of the engine as drawn and of what these parts add to it (towers and ducts left out)."""
    m, c = 0.0, np.zeros(3)
    bare = 0.0
    for sub in ("engine_cold", "engine_hot"):
        d = json.loads((BUILD / sub / "items.json").read_text(encoding="utf-8"))
        bare += d["mass"]
        m += d["mass"]
        c += np.array(d["cg"]) * d["mass"]
    add = 0.0
    for it in s.items.values():
        if it.pn.startswith(FIXED) or it.name.startswith(FIXED_NAMES):
            continue
        p = it.shape.center()
        for q in it.mats:
            add += it.mass
            c += (q @ np.array([p.X, p.Y, p.Z, 1.0]))[:3] * it.mass
    return bare, add, c / (bare + add)


def tower_stiffness():
    """Front tower as a tapering box: bending, shear, twist because the pin sits beside the tower, base joint and head. N/mm along and across."""
    f = M.FT
    b, bt = f["base"]
    et, wt, z0, z1, zt = f["end_t"], f["web_t"], f["z0"], f["z_top"], ZC
    N = 400
    zz = np.linspace(z0, z1, N + 1)
    dz = zz[1] - zz[0]
    k, ko = (f["inner"][1] - f["inner"][0]) / (z1 - z0), (f["outer"][1] - f["outer"][0]) / (z1 - z0)
    dx = dy = dt = 0.0
    sec = []
    for z in (zz[1:] + zz[:-1]) / 2:
        h = z - z0
        ui, uo = f["inner"][0] + k * h, f["outer"][0] + ko * h
        lo = np.interp(h, [0, 22, 210, z1 - z0], [700, 700, f["inner"][0] + k * 210 - 6, f["inner"][1] - 6])
        hi = np.interp(h, [0, 22, 270, z1 - z0], [1100, 1100, f["outer"][0] + ko * 270 + 6, f["outer"][1] + 6])
        w, lw, W, c = hi - lo, 2 * (b - et), uo - ui, (ui + uo) / 2
        iy = 2 * (w * et * (b - et / 2) ** 2 + w * et**3 / 12) + 2 * wt * lw**3 / 12
        ix = 2 * et * w**3 / 12 + 2 * lw * wt * ((W - wt) / 2) ** 2
        a = (W - wt) * (2 * b - et)
        J = 4 * a * a / (2 * (W - wt) / et + 2 * (2 * b - et) / wt)
        e = c - f["u_brg"]
        dx += (zt - z) ** 2 / (E * iy) * dz + dz / (G * 2 * wt * lw / 1.05)
        dy += (zt - z) ** 2 / (E * ix) * dz + dz / (G * 2 * w * et / 1.2)
        dt += e * e / (G * J) * dz
        sec.append((z, iy, ix, J, a, 2 * w * et + 2 * lw * wt, w, uo, ui, e))
    kb = E * math.pi / 4 * ((56 + 0.6 * bt) ** 2 - 33**2) / bt
    dj = (zt - (z0 - bt)) ** 2 / (4 * kb * 150.0**2)
    hh, hw, ht = zt - z1 - f["cap"], 184.0, f["head"][1] - f["head"][0]
    dh = hh**3 / (3 * E * ht * hw**3 / 12) + hh / (G * ht * hw / 1.2)
    dp = (f["u_brg"] - 560.0) ** 3 / (3 * E * math.pi / 64 * 85.0**4)                      # trunnion pin between the frame and the bearing
    return 1 / (dx + dt + dj + dh), 1 / (dy + dj), 1 / (dx + dt + dj + dh + dp), sec


def orifice_drop(q_lpm, d, rho=960.0, cd=0.7):
    """Pressure drop in bar of oil through a round passage."""
    return (q_lpm / 60000 / (cd * math.pi / 4 * (d / 1000) ** 2)) ** 2 * rho / 2 / 1e5


def checks(s):
    b = BASIS
    c = Checks("engine_ext")
    # ================================================================ mounts
    bare, add, cg = dressed(s)
    W = bare + add
    xf, xr = M.XF, M.XR
    share = (xr - cg[0]) / (xr - xf)
    pk = b["points"]["peak"]
    w_x, a_x = pk["w_exh"], math.pi * (0.6**2 - 0.36**2)
    rho = pk["p"]["5"] * 1000 / 287 / (pk["t"]["5"] * 0.98)
    v_x = w_x / rho / a_x
    thrust = w_x * v_x + (pk["p"]["5"] - 101.3) * 1000 * a_x + 1000 * math.pi * 0.74**2                      # N, forward
    t_run = b["gear"]["loads"]["t1"]                                                                            # Nm at 25 MW
    t_sc = b["faults"]["three-phase"]["hs"] * t_run
    j_lp, w_lp = 15.0 + 38.6, b["speeds"]["lp"] * math.pi / 30
    t_jam = b["mid_shaft"]["torque"] + j_lp * w_lp / 0.5
    kx, ky, kxp, sec = tower_stiffness()
    c.add("Front engine tower stiffness lengthwise at trunnion height, each", kx / 1000, 160.0, "kN/mm", "min",
          f"Tapering welded box as a beam: bending, shear, twist from the {sec[0][9]:.0f} to {sec[-1][9]:.0f} mm between box and pin, base joint and bearing head. {kxp/1000:.0f} with the trunnion pin added. The skid's vibration check rests on this")
    arm = 2 * M.FT["u_brg"] / 1000
    def pin(torque, side_g=0.0, vert_g=1.0, gas=thrust):
        """Largest load on one front trunnion bearing, N: vertical, lengthwise, sideways."""
        v = W * G0 * vert_g * share / 2 + torque / arm
        return v, gas / 2, W * G0 * side_g
    cases = {"rated": pin(t_run), "short circuit": pin(t_sc), "jammed shaft": pin(t_jam), "0.5 g sideways": pin(0.0, 0.5, 1.0, 0.0)}
    f_ = {k: math.hypot(v, x) for k, (v, x, y) in cases.items()}
    lever = M.FT["u_brg"] - 560.0
    mises = lambda f, y=0.0: math.hypot(f * lever * 32 / (math.pi * 85.0**3) + y * 4 / math.pi / 70.0**2, math.sqrt(3) * f * 4 / 3 / (math.pi / 4 * 70.0**2))
    c.add("Trunnion pin stress in normal running", mises(f_["rated"]), 1000 / 3, "MPa", basis=f"{f_['rated']/1000:.0f} kN: {W/1000:.2f} t engine, {t_run/1000:.1f} kNm torque reaction shared by the two pins, {thrust/1000:.0f} kN gas load. Bending at the frame and shear; 17-4PH yield / 3 for endless life")
    c.add("Trunnion pin stress with a jammed shaft", mises(f_["jammed shaft"]), 1000 / 1.5, "MPa", basis=f"{f_['jammed shaft']/1000:.0f} kN: LP rotor of {j_lp:.0f} kg m2 stopped in half a second plus full gas torque, {t_jam/1000:.0f} kNm on the front pins alone; yield / 1.5", source="assumed")
    c.add("Trunnion pin bearing pressure, jammed shaft", f_["jammed shaft"] / (70.0 * 49.0), 100.0, "MPa", basis="Projected area 70 x 49 mm; PTFE fabric lined spherical bearing, static limit")
    ten = 4 * f_["jammed shaft"] * lever / (8 * 108.0)
    c.add("Trunnion bolt tension, jammed shaft", ten / 84.3, 0.7 * 1100, "MPa", basis="Eight M12 class 12.9 on 108 mm; the spigot's help is ignored; 70 % of yield")
    # tower stress
    worst = 0.0
    for v, x, y in cases.values():
        for z, iy, ix, J, a, ar, w, uo, ui, e in sec:
            h = ZC - z
            mx = v * e + y * h
            s_ = x * h * M.FT["base"][0] / iy + mx * w / 2 / ix + v / ar
            worst = max(worst, math.hypot(s_, math.sqrt(3) * (x * e / (2 * a * M.FT["web_t"]) + (abs(x) + abs(y)) / (ar / 2))))
    c.add("Front tower stress, worst of four load cases", worst, 0.6 * 345, "MPa", basis="Rated load, short circuit, jammed shaft and 0.5 g sideways in transport on one tower; 0.6 of yield, A572 Grade 50")
    v, x, y = cases["0.5 g sideways"]
    up = (y * (ZC - 750.0) - W * G0 * share / 2 * (900.0 - M.FT["u_brg"]) * 0) / (2 * 300.0)
    c.add("Front tower base bolt tension, 0.5 g sideways", up / 561.0, 0.45 * 800 * 0.75, "MPa", basis="Whole engine on the right tower, two of four M30 class 8.8 pull, weight ignored")
    # rear links
    rear = W * G0 * (1 - share) / 2
    ca, sa = math.cos(math.radians(M.LINK_A)), math.sin(math.radians(M.LINK_A))
    t_r = 0.2                                                                                                  # share of the torque that goes to the rear, stiffness of case and links
    fl = max(rear / ca + W * G0 * 0.5 * (1 - share) / (2 * sa), (rear + t_r * t_jam / 1.28) / ca)
    arm_a, arm_w = 2 * 2 * M.FORK_NECK * 15.0, 15.0 * (2 * M.FORK_NECK) ** 2 / 6                                  # both arms; section modulus of one
    c.add("Rear link fork, stress in the waist of its arms, worst case", fl / arm_a + fl / 2 * 3.0 / arm_w, 0.4 * 600, "MPa",
          basis=f"{fl/1000:.0f} kN pull shared by two arms {2 * M.FORK_NECK:.0f} x 15 mm, applied 3 mm off centre; 0.4 of A286 yield at 450 C, about 600 MPa")
    c.add("Rear link pin shear, worst case", fl / (2 * math.pi / 4 * 30.0**2), 0.4 * 1034, "MPa", basis=f"{fl/1000:.0f} kN in one link: 0.5 g sideways, or a jammed shaft with a fifth of its torque at the back; 30 mm Inconel 718 pin in double shear, 0.4 of yield")
    hot = 9.0
    lean = math.degrees(math.asin((hot - 4.5) / M.LINK_L))
    c.add("Lean of the rear links with the engine hot", lean, 6.0, "deg", basis=f"The rear mount moves {hot:.0f} mm aft; the lower pin is set 4.5 mm aft, so the link leans 4.5 mm each way. Limit is the tilt of the spherical bearings")
    push = 2 * rear * math.tan(math.radians(lean)) + 2 * 0.1 * rear * 30 / M.LINK_L
    c.add("Push on the engine from the leaning links", push, 1000.0, "N", basis="Weight on two leaning links plus friction in their bearings; allowed 1 kN, 6 % of the gas load", source="assumed")
    lift = 640 * 14.4e-6 * 480 * math.tan(math.radians(M.LINK_A))
    c.note(f"Rear mount set-up: the rear frame grows about 4 mm in radius, which lifts the back of the engine {lift:.1f} mm through the splayed links. Set the back {lift:.1f} mm low when cold with the turnbuckles, and load both links equally.")
    grow = 2 * M.FT["u_brg"] * 11e-6 * 90
    c.add("Sideways growth of the front frame at the free trunnion", grow, 8.5, "mm", basis="1,260 mm between bearings, 90 K warmer than the towers; limit is the play at the left pin")
    m_sway = W
    k_rear = 2 * 300e3 * sa**2
    hz = math.sqrt((ky + k_rear) * 1000 / m_sway) / 2 / math.pi
    c.note(f"Sideways: right front tower {ky/1000:.0f} kN/mm and the two splayed rear links {k_rear/1000:.0f} kN/mm, about {hz:.0f} Hz with the engine moving as a block. The skid designer should put these numbers in the whole-skid vibration model.")
    c.note(f"Dressed engine weight: {bare/1000:.2f} t as drawn by the two engine sections plus {add/1000:.2f} t of gearbox, pipes and links hung on it here, {W/1000:.2f} t in all, centre of gravity at X {cg[0]:.0f}. With oil, wiring, insulation and items not drawn allow 3.3 t.")
    # ================================================================ accessory gearbox
    t_hp = 300.0                                                                                               # Nm at the core shaft: the start calculation's limit
    r_ = A.RPM
    t_a = t_hp * b["speeds"]["hp"] / r_["A"]
    zA, m, _, bw = A.G_["A"]
    bS = A.G_["S"][3]
    ft = t_a / (zA * m / 2000)
    c.add("Starter gear tooth bending at full start torque", ft / (bS * m) * 2.45 * 1.6, 500.0, "MPa", basis=f"{t_hp:.0f} Nm at the core shaft, {ft/1000:.1f} kN on 37 teeth of module 3, 20 mm face; ISO 6336 form with tip factor 2.45 and load factors 1.6; carburised steel, allowable for 10,000 starts")
    u = A.G_["S"][0] / zA
    sh = 189.8 * 2.5 * 0.88 * math.sqrt(ft * 1.6 / (zA * m * bS) * (u + 1) / u)
    c.add("Starter gear contact stress at full start torque", sh, 1500.0, "MPa", basis="ISO 6336, elasticity factor 190, zone factor 2.5, contact ratio factor 0.88")
    z1, z2, mb, bb = A.BV["z_pin"], A.BV["z_gear"], A.BV["m"], A.BV["b"]
    re = mb / 2 * math.hypot(z1, z2)
    ftb = t_hp * 28 / 53 / ((re - bb / 2) * math.sin(math.atan(z1 / z2)) / 1000)
    c.add("Bevel gear tooth bending at full start torque", ftb / (bb * mb * (re - bb / 2) / re) * 1.5 / 0.28, 600.0, "MPa", basis=f"{ftb/1000:.1f} kN on 27 teeth of module 2.75; geometry factor 0.28 and load factors 1.5, as for the bevel pair inside the engine")
    c.add("Bevel gear pitch line speed", math.pi * z1 * mb / 1000 * r_["RDS"] / 60, 125.0, "m/s", basis=f"27 teeth at {r_['RDS']:,.0f} rpm; usual ceiling for ground aircraft gears with jet oil")
    p_oil = 5.0e5 * 75 / 60000 / 0.6 + 3e5 * 3 * 75 * 2 / 3 / 60000 / 0.6
    t_p = p_oil / (r_["P"] * math.pi / 30)
    ft2 = t_p / (55 * 2.5 / 2000)
    c.add("Oil pump gear tooth bending", ft2 * 3 / (13 * 2.5) * 2.4 * 1.5, 250.0, "MPa", basis=f"{p_oil/1000:.1f} kW, trebled for a cold start with thick oil; endless life")
    c.add("Oil pump speed at rating", r_["P"], 6000.0, "rpm", basis="14,200 x 53/28 x 27/50 x 37/61 x 34/55; limit for small rotor pumps to fill at tank head")
    n_st = 0.5 * 14460 * 53 / 28 * 27 / 50 * 37 / 61
    c.add("Starter speed when it lets go", n_st, 5000.0, "rpm", basis="Core at 7,230 rpm. The one-way clutch then lets the gears run ahead", source="assumed")
    fw = 9.81 * 62 * 0.2 / 0.15
    c.add("Starter flange bolt stress from its own weight at 5 g", 5 * fw / 3 / 58.0, 0.5 * 640, "MPa", basis="62 kg, centre of gravity 200 mm from the flange, six M10; 5 g covers engine vibration")
    # ================================================================ fuel gas and water rings
    fuel = [q for q in P.LINES if q["duty"] == "fuel"]
    vol = sum(q["bore_l"] * q["n"] for q in fuel)
    c.add("Gas held between ENG-N1 and the 20 fuel nozzles", vol, 5.9, "L", basis="Bores as drawn: " + ", ".join(f"{q['name'].lower()} {q['bore_l']*q['n']:.2f}" for q in fuel) + ". Limit keeps the rotor under its speed limit after a trip; the overspeed sums assume 4 L")
    w_f = 1.23
    rho_g = 38.2e5 * 0.01604 / (8.314 * 293 * 0.92)
    fr = P.FUEL
    v_ring = w_f / 2 / rho_g / (math.pi / 4 * ((fr["od"] - 2 * fr["wall"]) / 1000) ** 2)
    c.add("Gas velocity in the ring beside the inlet", v_ring, 30.0, "m/s", basis=f"1.23 kg/s split both ways at 38.2 bar and 20 C, {rho_g:.0f} kg/m3; the same limit as the fuel module's pipes")
    v_in = w_f / rho_g / (math.pi / 4 * 0.05248**2)
    c.add("Gas velocity in the feed pipe", v_in, 30.0, "m/s", basis="2 inch Schedule 40")
    c.add("Uneven gas between nozzles from pressure along the ring", 100 * 0.5 * (rho_g * v_ring**2 / 2 * 1.6) / (0.25 * pk["p"]["3"] * 1000), 2.0, "%", basis="1.6 speed heads along the half ring against the 25 % pressure drop of the nozzles; half of it shows as flow")
    vp = w_f / 20 / rho_g / (math.pi / 4 * ((fr["tube"][0] - 2 * fr["tube"][1]) / 1000) ** 2)
    lp = next(q for q in P.LINES if q["name"] == "Fuel gas pigtail")["length"] / (fr["tube"][0] - 2 * fr["tube"][1])
    c.add("Pressure lost in a gas pigtail", (0.02 * lp + 2.7) * rho_g * vp**2 / 2 / 1e5, 2.25, "bar", basis=f"{vp:.0f} m/s at peak flow, friction, four bends, entry and exit. Limit is what the fuel module has to spare: 4.25 bar at its metering valve against the 2 bar it needs")
    S = 115.0
    hoop = lambda p, od, t: p * 0.1 * (od - 2 * t * 0.875) / (2 * t * 0.875)
    c.add("Gas ring hoop stress at design pressure", hoop(55.0, fr["od"], fr["wall"]), S, "MPa", basis="55 bar g, 12.5 % off the wall; 316L, ASME B31.3")
    wr = P.WATER
    c.add("Water ring hoop stress at design pressure", hoop(80.0, wr["od"], wr["wall"]), S, "MPa", basis="80 bar g, same method")
    pf = next(q for q in P.LINES if q["name"] == "Fuel gas pigtail")
    pw = next(q for q in P.LINES if q["name"] == "NOx water pigtail")
    dr = 440 * 14.2e-6 * 530 - 0.4
    sf, ff = flex(pf["pts"], pf["od"], pf["od"] - 2 * pf["wall"], (0.8, 0, -dr), r=pf["r"])
    sw, fw_ = flex(pw["pts"], pw["od"], pw["od"] - 2 * pw["wall"], (0.8, 0, -dr), r=pw["r"])
    c.add("Pigtail stress when the case grows", max(sf, sw), 1.25 * 138 + 0.25 * 120, "MPa", basis=f"Frame model of the bent tubes with both ends fixed: nozzle moves {dr:.1f} mm outward and 0.8 mm aft of the ring. Gas {sf:.0f}, water {sw:.0f}; ASME B31.3 displacement stress range")
    c.add("Water velocity in the ring", 1.23 / 2 / 1000 / (math.pi / 4 * ((wr["od"] - 2 * wr["wall"]) / 1000) ** 2), 4.6, "m/s", basis="1.23 kg/s split both ways")
    # ================================================================ tubes
    elbow = next(q for q in P.LINES if q["name"] == "Balance piston air branch")
    bent = [q for q in P.LINES if q["rmin"] and q is not elbow]
    tight = min(bent, key=lambda q: q["rmin"] / q["od"])
    c.add("Tightest bend in any bent tube, radius over diameter", tight["rmin"] / tight["od"], 1.5, "x", "min", f"{tight['name']}: R{tight['rmin']:.0f} on {tight['od']:g} mm; {len(bent)} bent tubes and pipes")
    c.add("Welded elbows of the balance piston branches, radius over diameter", elbow["rmin"] / elbow["od"], 1.0, "x", "min", "Short radius butt weld elbow, ASME B16.9")
    rho_o, q75 = 960.0, 75 / 60000
    v = lambda q, d: q / (math.pi / 4 * (d / 1000) ** 2)
    c.add("Oil velocity in the pump suction pipe", v(q75, 34.8), 1.5, "m/s", basis="75 L/min in 38.1 x 1.65 mm tube; keeps the pump filled at tank head")
    c.add("Oil velocity in the supply riser", v(q75, 22.1), 4.6, "m/s", basis="75 L/min in 25.4 x 1.65 mm tube")
    c.add("Oil and air velocity in the scavenge pipe to the tank", v(2 * q75, 28.45), 6.0, "m/s", basis="75 L/min of oil with as much air")
    c.add("Start oil velocity in our 1.5 inch supply pipe", v(518 / 60000, 38.1), 7.6, "m/s", basis="518 L/min in 48.3 x 5.08 mm pipe; the 1 inch flange itself sees 15.5 m/s")
    # ================================================================ pump bypass
    dbv = orifice_drop(30.0, 11.0) + 0.2
    c.add("Pressure lost in the pump's bypass valve on the auxiliary pump", dbv, 0.8, "bar", basis="30 L/min through 11 mm passages plus 0.2 bar of spring; the fuel and oil module allows 0.8 bar for filter, passages and this valve")
    dsc = orifice_drop(66.0 / 3, 11.0) + 0.2
    c.add("Pressure lost in a scavenge stage bypass on the auxiliary pump", dsc, 0.6, "bar", basis="A third of 66 L/min of oil and air through each; must stay well under the suction the auxiliary pump can pull", source="assumed")
    # ================================================================ balance piston air
    p5, t5 = 1254.8e3, 634.4
    w_a, d_p, t_a_ = 0.47, (OD[2] - 2 * WALL["10S"][2]) / 1000, 625.0
    def drop(p, length, k, w=w_a, d=d_p):
        r = p / 287 / t_a_
        vel = w / r / (math.pi / 4 * d * d)
        return (0.018 * length / d + k) * r * vel**2 / 2, vel
    L_ = {q["name"]: q["length"] / 1000 for q in P.LINES if q["duty"] == "piston"}
    d1, v1 = drop(p5, L_["Balance piston air pipe, compressor to valve"], 0.5 + 0.3)
    p_need = 537.7e3
    d2, v2 = drop(600e3, L_["Balance piston air pipe, valve to ring"], 0.3 + 0.3 + 1.0)
    d3, v3 = drop(590e3, L_["Balance piston air ring"] / 4, 1.0, w=w_a / 2)
    d4, v4 = drop(580e3, L_["Balance piston air branch"], 1.0 + 0.3 + 1.0, w=w_a / 4, d=0.0366)
    c.add("Pressure lost in the balance piston pipes", (d1 + d2 + d3 + d4) / 1000, 60.0, "kPa", basis=f"0.47 kg/s: before the valve {d1/1000:.0f}, after it {d2/1000:.0f}, ring {d3/1000:.0f}, branches {d4/1000:.0f} kPa; fastest {max(v1, v2, v3, v4):.0f} m/s. Limit is a tenth of the 600 kPa asked for at the inlets")
    c.add("Pressure left for the balance piston control valve", (p5 - d1 - 600e3 - d2 - d3 - d4) / 1000, 200.0, "kPa", "min", "Fifth stage bleed at 1,255 kPa abs less pipes and 600 kPa at the piston inlets. The valve needs a third of the total drop to hold control")
    c.note("Balance piston control valve: 2 inch, positioner on the control system, opens on loss of signal. The pressure transmitter and its small tube, asked for by the review, are not drawn; the tapping belongs on the pipe just after the valve.")
    # ================================================================ bleed ducts
    d = D.DUCT
    q_ = {k: D.path(-1)[k] for k in ("turn1", "turn2", "l2")}
    loss, parts, v220, v300, v400 = duct_loss(d, q_)
    p_out = 101.325 + 9.0 + loss / 1000
    c.add("Pressure at the engine's bleed outlet flanges, 10 kg/s in each duct", p_out, 117.0, "kPa abs", basis=f"Open air, 9 kPa for the exhaust box, its flap and nozzle at 20 kg/s, and {loss/1000:.1f} kPa in the duct (" + ", ".join(f"{k} {x/1000:.1f}" for k, x in parts.items()) + "). The speed head at the outlet is not credited, so the static pressure there is lower still")
    c.add("Pressure lost in one bleed duct at 10 kg/s", loss / 1000, 6.5, "kPa", basis=f"Crane 410 for the cones, Idelchik for bends with two vanes; {v220:.0f} m/s at the 220 mm outlet, {v300:.0f} in the first bend, {v400:.0f} at the exhaust")
    c.add("Bleed duct velocity at the exhaust nozzle", v400, 100.0, "m/s", basis="10 kg/s at 115 C in 400 mm. Flows only near no load and while starting", source="assumed")
    m_r = (math.pi * 0.4025 * 0.0025 * (d["far"][0] - d["xbell"] - d["bell2"]) / 1000 * 7900) + 9.0
    lag = math.pi * 0.445 * 0.04 * (d["far"][0] - d["xbell"] - d["bell2"]) / 1000 * 128 + 6
    arm_ = (d["far"][0] - d["xbell"] - d["bell2"]) / 2000
    k_bel = 250.0                                                                                               # N/mm, 400 mm bellows, one mm wall, six convolutions
    c.add("Moment on the exhaust nozzle from the duct", ((m_r + lag) * G0 * arm_ + 60 * 0.72) / 1000, 0.5, "kNm", basis=f"{m_r:.0f} kg of duct and {lag:.0f} kg of lagging between the bellows and the nozzle, plus the side force of the bellows at 1 mm")
    dt_ = 1.62 * 17e-6 * 95 * 1000
    c.add("Push on the exhaust nozzle from the duct", (k_bel * (dt_ + 1.5) + math.pi / 4 * (0.448**2 - 0.40**2) * 9000) / 1000, 1.5, "kN", basis=f"Bellows squeezed {dt_ + 1.5:.1f} mm by the duct warming and the exhaust box moving, {k_bel:.0f} N/mm, plus 9 kPa on its convolutions; stiffness to be confirmed by the bellows maker", source="assumed")
    c.note("Bleed duct flange at the exhaust box reaches about 140 C at full load. Lag it together with the duct: 40 mm of mineral wool in stainless foil, not drawn.")
    # ================================================================ notes
    c.note("The aft pair of tapped holes in each rear tower pad (X 4890) lies under the enclosure's rear floor rail and wall, so each rear tower is held by its two front M30 bolts and by the weight on it. Baseplate or enclosure should free the holes or add two at X 4830.")
    c.note("Hydraulic starter: 250 cc per turn, needs the 1.5 inch flange it has. ENG-N5 should be NPS 1.5 Class 600 (6.6 m/s instead of 15.5); drawn at 1 inch as in the layout.")
    c.note("Engine change, to the left: open ENG-N1 to N6, the left bleed duct at the engine flange and at the exhaust box, and the right one at the engine flange; pull the oil supply spool out through the tower; hang the engine from the hoist; pull the upper pins of both rear links; take the retaining plates off both trunnions; undo four M30 at the left front tower and two at the left rear tower and lift both out with the pipe rail. The right trunnion then slides out of its bearing as the engine moves left.")
    c.note("Not drawn, left out to save time: case cooling air pipes, seal air to the rear sump, bearing chamber vents to the separator, start bleed valve, drains, exhaust temperature harness, vibration pickups, junction box, hydraulic lines to the vane and bleed door actuators, pressure transmitters, lagging. Their connections on the engine and gearbox are free.")
    c.note("Gears, bearings, starter, pump, separator, alternator, control valve, bellows and spherical bearings are bought items: their makers must rate them. Gear figures here are hand calculations at start torque.")
    c.save()
    return dict(bare=bare, add=add, cg=cg.tolist(), kx=kx, kxp=kxp, ky=ky, gas_l=vol)


def duct_loss(d, q, w=10.0, t0=388.0):
    """Total pressure lost in one duct, Pa. Gradual widening from Crane TP-410, bends from Idelchik with a factor of a half for two vanes."""
    area = lambda dia: math.pi / 4 * (dia / 1000) ** 2
    def head(dia, p):
        v = 0.0
        for _ in range(80):
            v = w * 287 * (t0 - v * v / 2010) / (p * area(dia))
        return 0.5 * w / area(dia) * v, v
    q1, v1 = head(d["bore"], 117e3)
    q2, v2 = head(d["d1"], 112e3)
    q3, v3 = head(d["d2"], 108e3)
    cone = lambda a, b, l: 2.6 * math.sin(math.atan((b - a) / 2 / l)) * (1 - (a / b) ** 2) ** 2
    turn = lambda rd, t: 0.21 * rd**-0.5 * ((t / 90) ** 0.6 if t < 90 else 0.7 + 0.35 * t / 90)
    f = 0.014
    l1, l3 = math.radians(q["turn1"]) * d["r1"] + 38, math.radians(q["turn2"]) * d["r2"] + d["far"][0] - d["xbend"] - d["r2"] * math.tan(math.radians(q["turn2"]) / 2)
    parts = {"first cone": cone(d["bore"], d["d1"], d["cone"]) * q1, "first bend": turn(d["r1"] / d["d1"], q["turn1"]) * 0.5 * q2, "second cone": cone(d["d1"], d["d2"], q["l2"]) * q2, "second bend": turn(d["r2"] / d["d2"], q["turn2"]) * q3,
             "friction and bellows": f * (0.15 / 0.22 * q1 + d["cone"] / 260 * (q1 + q2) / 2 + l1 / d["d1"] * q2 + q["l2"] / 350 * (q2 + q3) / 2 + l3 / d["d2"] * q3) + 2 * f * (0.1 / 0.22 * q1 + 0.15 / 0.4 * q3)}
    return sum(parts.values()), parts, v1, v2, v3
