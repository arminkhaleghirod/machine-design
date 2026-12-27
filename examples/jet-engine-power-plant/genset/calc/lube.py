"""Main lubricating oil system: flows, pressures, pumps, filter, cooler, tank and coast-down.

ISO VG 32 mineral oil for the gearbox and generator bearings. The line list below is the single source for sizes and
flows; parts/lube.py draws from it and writes back the pipe lengths, elbows and valves it used, so the pressure drops
here are worked out on the pipe as drawn. Pressures are gauge, lengths in mm in the data, SI units inside.
"""
from __future__ import annotations

import json
import math
from functools import lru_cache
from pathlib import Path

from .. import kit
from .. import layout as L
from ..checks import Checks
from ..kit import OD, WALL
from . import skid
from .bearings import CP, RHO, viscosity

G0 = 9.81
BASIS = json.loads((Path(__file__).resolve().parents[2] / "build" / "basis.json").read_text(encoding="utf-8"))

# ================================================================ design choices
T_SUPPLY, RISE = 50.0, 15.0             # C at the bearings, K through them
P_BEARING = 1.8                         # bar at the machine flanges
P_HEADER = 2.3                          # bar held at the filter outlet by the back pressure valve
SPRAY = 360.0                           # L/min on the gear teeth, the figure the gear losses in basis.json were worked out with
PUMP_GB = 850.0                         # L/min, shaft-driven gear pump at 1800 rpm as drawn in parts/gearbox.py (508 cm3 a turn)
ETA_PUMP = 0.75                         # pumps, shaft to oil
PUMP = 850.0                            # L/min, standby pump
THRUST = (11.0, 35.0)                   # kW and L/min of the wheel thrust bearing, from the gearbox checks
PUMP_DC = 480.0                         # L/min, battery-driven pump
P_RELIEF, P_RELIEF_DC = 7.0, 4.0        # bar, relief valve settings
P_DESIGN = 10.3                         # bar, design pressure of everything downstream of a pump (150 psi)
AMBIENT = 45.0
MOTOR_AC, MOTOR_DC = 18.5, 4.0          # kW, IEC frames 180 and 132
FILTER_CLEAN, FILTER_DIRTY = 0.35, 1.5  # bar: most allowed with new elements, and the change-over alarm
PUMP_NPSHR = 5.0                        # m, three-screw pump at 1800 rpm

# jacking oil for the generator bearings: ports and needs from the generator design; pump L/min, bar, kW, tube mm
JACK = dict(ports=dict(exciter=(-5524.0, 686.0, 1495.0), drive=(-1726.0, 714.0, 1495.0)), need=3.6, turning=70.0, lift=193.0, pump=9.0, relief=215.0, motor=5.5, od=10.0, wall=1.5)

CS, SS = ("40", "A106B", "A105"), ("10S", "316L", "F316L")
#  number: (NPS, material class, service, flow L/min, first estimate of length m)
LINES = {
    101: (8, CS, "tank to the pump suction header", PUMP_GB, 4.5),
    102: (6, CS, "tank to the shaft-driven pump", PUMP_GB, 7.5),
    103: (6, CS, "suction to the standby pump", PUMP, 0.8),
    104: (4, CS, "suction to the emergency pump", PUMP_DC, 0.8),
    105: (4, CS, "shaft-driven pump to the discharge header", PUMP_GB, 12.0),
    106: (4, CS, "standby pump to the discharge header", PUMP, 1.1),
    107: (4, CS, "pump discharge header", None, 1.8),
    108: (4, CS, "warm oil to the cooler", None, 19.0),
    109: (4, CS, "cooled oil back to the temperature valve", None, 19.0),
    110: (4, CS, "temperature valve to the filter", None, 2.6),
    111: (4, SS, "filtered oil supply to the gearbox", None, 9.5),
    112: (3, SS, "emergency pump to the supply header", PUMP_DC, 3.0),
    113: (1, SS, "supply to the generator drive end bearing", None, 1.2),
    114: (2, SS, "supply to the generator exciter end bearing", None, 2.4),
    115: (0.75, SS, "priming oil to the shaft-driven pump", 8.0, 3.8),
    116: (2, SS, "accumulator connection", 0.0, 1.5),
    120: (12, SS, "gravity drain header", None, 6.6),
    121: (8, SS, "gearbox drain", None, 0.4),
    122: (3, SS, "generator drive end bearing drain", None, 1.0),
    123: (3, SS, "generator exciter end bearing drain", None, 0.6),
    124: (8, SS, "return pot to the tank", None, 0.3),
    130: (4, CS, "spill and relief return to the return pot", None, 6.0),
    131: (3, CS, "relief valve inlets and outlets, no flow in normal running", 0.0, 0.3),
    140: (4, SS, "tank breather to the oil mist separator", None, 2.6),
    141: (3, SS, "air balance, drain header to breather", None, 3.0),
    142: (3, CS, "clean air vent to above the roof line", None, 7.0),
    143: (2, SS, "oil fill", 60.0, 1.2),
    144: (2, CS, "tank drain", None, 0.4),
}


# ================================================================ oil and pipe basics
def nu(t):
    """Kinematic viscosity, m2/s."""
    return float(viscosity(t)) / RHO


def bore(nps, sch):
    """Inside diameter, m."""
    return (OD[nps] - 2 * WALL[sch][nps]) / 1000


def area(nps, sch):
    return math.pi / 4 * bore(nps, sch) ** 2


def speed(lpm, nps, sch):
    return lpm / 60000 / area(nps, sch)


def friction(re, d, rough=4.5e-5):
    """Darcy friction factor, Churchill 1977: laminar, transition and turbulent in one formula."""
    re = max(re, 1.0)
    a = (2.457 * math.log(1 / ((7 / re) ** 0.9 + 0.27 * rough / d))) ** 16
    b = (37530 / re) ** 16
    return 8 * ((8 / re) ** 12 + 1 / (a + b) ** 1.5) ** (1 / 12)


# Hooper two-K factors: K = K1/Re + Kinf (1 + 25.4/ID)
TWO_K = {"elbow": (800, 0.20), "elbow45": (500, 0.15), "tee_run": (150, 0.05), "tee_branch": (800, 0.80), "ball": (300, 0.10), "gate": (300, 0.10),
         "butterfly": (800, 0.25), "check": (2000, 2.0), "strainer": (1000, 2.5), "entry": (160, 0.50), "exit": (0, 1.0), "hose": (400, 0.40),
         "reducer": (200, 0.15), "globe": (1500, 4.0)}


def drop(lpm, nps, sch, length, fittings=(), t=50.0):
    """Pressure loss in bar for a run of pipe, length in m, fittings as {name: count}."""
    if not lpm:
        return 0.0
    d, v = bore(nps, sch), speed(lpm, nps, sch)
    re = v * d / nu(t)
    k = sum(n * (TWO_K[f][0] / re + TWO_K[f][1] * (1 + 0.0254 / d)) for f, n in dict(fittings).items() if f in TWO_K)
    return (friction(re, d) * length / d + k) * RHO * v**2 / 2 / 1e5


# ================================================================ flow budget
def oil_for(kw, rise=RISE):
    """Oil needed to carry a heat loss away, L/min."""
    return kw * 1000 / (RHO * CP * rise) * 60000


@lru_cache(maxsize=None)
def budget():
    """[(user, heat kW, oil L/min, machine nozzle)] at full load."""
    lat = {k: v["bearing"]["loss"] for k, v in BASIS["lateral"].items()}
    mesh = sum(BASIS["gear"]["losses"].values())
    th, q_th = THRUST
    return (
        ("Pinion bearings, two", 2 * lat["pinion"], 2 * oil_for(lat["pinion"]), "GB"),
        ("Wheel bearings, two", 2 * lat["wheel"], 2 * oil_for(lat["wheel"]), "GB"),
        ("Wheel thrust bearing", th, q_th, "GB"),
        ("Gear mesh spray", mesh, max(SPRAY, oil_for(mesh)), "GB"),
        ("Generator drive end bearing", lat["generator"], oil_for(lat["generator"]), "GEN-DE"),
        ("Generator exciter end bearing", lat["generator"], oil_for(lat["generator"]), "GEN-NDE"),
    )


def flow(where=None):
    return sum(q for _, _, q, w in budget() if where is None or w == where)


def heat():
    return sum(h for _, h, _, _ in budget())


def line_flow(no):
    """Design flow in a line, L/min. Zero means no steady flow."""
    q = LINES[no][3]
    if q is not None:
        return q
    return {107: flow(), 130: PUMP_GB - flow(), 108: flow(), 109: flow(), 110: flow(), 111: flow(), 113: flow("GEN-DE"), 114: flow("GEN-NDE"), 120: flow(), 121: flow("GB"),
            122: flow("GEN-DE"), 123: flow("GEN-NDE"), 124: PUMP_GB}.get(no, 0.0)


@lru_cache(maxsize=None)
def drawn():
    """What parts/lube.py actually used on each line: length m, fittings, slope, longest span between supports."""
    f = kit.BUILD / "lube" / "lines.json"
    if f.exists():
        return {int(k): v for k, v in json.loads(f.read_text(encoding="utf-8")).items()}
    return {}


def line_drop(no, lpm=None, t=50.0):
    nps, (sch, *_), _, _, est = LINES[no]
    q = line_flow(no) if lpm is None else lpm
    d = drawn().get(no)
    if d:
        return sum(drop(q, z["nps"], sch, z["length"], z["fittings"], t) for z in d["sizes"])
    return drop(q, nps, sch, est, {"elbow": 4}, t)


# ================================================================ gravity drains
def part_full(lpm, d, slope, t):
    """Steady depth (share of bore) and speed of oil running down a sloped pipe under gravity."""
    q = lpm / 60000

    def rate(y):
        th = 2 * math.acos(1 - 2 * y)
        a, p = d**2 / 8 * (th - math.sin(th)), d * th / 2
        rh = a / p
        v = 0.5
        for _ in range(60):
            v = 0.5 * v + 0.5 * math.sqrt(8 * G0 * rh * slope / friction(4 * rh * v / nu(t), 4 * rh))
        return a * v, v
    lo, hi = 1e-3, 0.93
    for _ in range(60):
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if rate(mid)[0] < q else (lo, mid)
    return hi, rate(hi)[1]


def outfall_depth(lpm, d):
    """Critical depth, share of bore: how deep the oil stands where a level pipe spills freely."""
    q = lpm / 60000
    lo, hi = 1e-3, 0.999
    for _ in range(60):
        y = (lo + hi) / 2
        th = 2 * math.acos(1 - 2 * y)
        a, top = d**2 / 8 * (th - math.sin(th)), d * math.sin(th / 2)
        lo, hi = (y, hi) if a**3 * G0 / top < q**2 else (lo, y)
    return hi


# ================================================================ cooler
#  Two upright bundles, one each side of a walk-in plenum, fans on top pulling air in through both sides.
COOLER = dict(rows=6, high=37, passes=6, bundles=2, finned=4.32, tube=25.4, wall=2.11, fin=57.2, fin_t=0.4, fins_m=394.0, pitch=60.3, row_pitch=52.2,
              tape=3.0, tape_t=0.6, fans=2, fan_d=2.244, hub=0.56, rpm=500, motor=15.0, face_v=3.2, k_fin=220.0, k_oil=0.131, fouling=1.8e-4)


def tip_speed():
    """Fan blade tips run 10 mm inside the ring."""
    return math.pi * (COOLER["fan_d"] - 0.02) * COOLER["rpm"] / 60


def pump_heat():
    """All the work of the shaft-driven pump ends up in the oil as heat, spilled oil included, kW."""
    return PUMP_GB / 60000 * circuit()["pump"] * 100 / ETA_PUMP


def cooler(kw, t_air=AMBIENT, lpm=None, c=COOLER, running=None):
    """Finned tube oil cooler. Air side: Briggs and Young 1963, Robinson and Briggs 1966. Oil side: Manglik and Bergles 1993
    for slow flow in tubes with twisted tape. Returns oil temperatures that carry the heat away.
    running: fans in service. Each fan has its own part of the plenum, and the part of a stopped fan is counted as doing nothing."""
    share = (running or c["fans"]) / c["fans"]
    lpm = lpm or flow()
    do, di = c["tube"] / 1000, (c["tube"] - 2 * c["wall"]) / 1000
    df, tf, pt = c["fin"] / 1000, c["fin_t"] / 1000, c["pitch"] / 1000
    n = c["rows"] * c["high"] * c["bundles"]
    bare = n * math.pi * do * c["finned"] * share
    face = c["bundles"] * c["high"] * pt * c["finned"] * share
    # air
    rho = 101325 / (287.05 * (t_air + 273.15))
    mu, k, pr = 1.95e-5, 0.0279, 0.705
    gap, tall = 1 / c["fins_m"] - tf, (df - do) / 2
    free = 1 - (do + (df - do) * tf * c["fins_m"]) / pt
    g = rho * c["face_v"] / free
    re = g * do / mu
    h = 0.134 * re**0.681 * pr ** (1 / 3) * (gap / tall) ** 0.2 * (gap / tf) ** 0.1134 * k / do
    m = math.sqrt(2 * h / (c["k_fin"] * tf)) * tall * (1 + 0.35 * math.log(df / do))
    a_fin = c["fins_m"] * (math.pi / 2 * (df**2 - do**2) + math.pi * df * tf)
    a_root = math.pi * do * (1 - tf * c["fins_m"])
    h_out = h * (a_root + math.tanh(m) / m * a_fin) / (math.pi * do)
    dp_air = 18.93 * re**-0.316 * (pt / do) ** -0.927 * c["rows"] * g**2 / rho
    m_air = rho * c["face_v"] * face
    # oil
    t = T_SUPPLY + RISE / 2
    q = lpm / 60000 / (n / c["passes"])
    dl, y = c["tape_t"] / 1000 / di, c["tape"]
    va = q / (math.pi / 4 * di**2 * (1 - 4 * dl / math.pi))
    vs = va * math.sqrt(1 + (math.pi / 2 / y) ** 2)
    re_s = vs * di / nu(t)
    sw, pr_o = re_s / math.sqrt(y), nu(t) * RHO * CP / c["k_oil"]
    gz = RHO * q * CP / (c["k_oil"] * c["finned"])
    nus = 4.612 * ((1 + 0.0951 * gz**0.894) ** 2.5 + 6.413e-9 * (sw * pr_o**0.391) ** 3.835) ** 0.2 * 0.95
    h_in = nus * c["k_oil"] / di
    f = 15.767 / re_s * ((math.pi + 2 - 2 * dl) / (math.pi - 4 * dl)) ** 2 * (1 + 1e-6 * sw**2.55) ** (1 / 6)
    dp_oil = c["passes"] * (4 * f * c["finned"] * math.sqrt(1 + (math.pi / 2 / y) ** 2) / di + 2.5) * RHO * vs**2 / 2 / 1e5
    # together
    u = 1 / (1 / h_out + c["fouling"] + do / di / h_in)
    c_air, c_oil = m_air * 1007, lpm / 60000 * RHO * CP
    lo, hi = min(c_air, c_oil), max(c_air, c_oil)
    ntu, r = u * bare / lo, lo / hi
    eff = 0.985 * (1 - math.exp(-ntu * (1 - r))) / (1 - r * math.exp(-ntu * (1 - r)))       # six passes against the air, nearly counterflow
    t_in = t_air + kw * 1000 / (eff * lo)
    t_out = t_in - kw * 1000 / c_oil
    air_rise = kw * 1000 / c_air
    lmtd = ((t_in - t_air - air_rise) - (t_out - t_air)) / math.log((t_in - t_air - air_rise) / (t_out - t_air))
    ring = c["fans"] * share * math.pi / 4 * (c["fan_d"] ** 2 - c["hub"] ** 2)
    vol = c["face_v"] * face
    ps = dp_air + 0.5 * rho * (vol / ring) ** 2 + 30
    return dict(tubes=n, bare=bare, finned=n * c["finned"] * (a_fin + a_root), face=face, u=u, h_in=h_in, h_out=h_out, oil_in=t_in, oil_out=t_out, lmtd=lmtd,
                air=vol, air_rise=air_rise, dp_air=dp_air, fan_pa=ps, fan_kw=vol * ps / 0.62 / 1000 / (c["fans"] * share), dp_oil=dp_oil, v_oil=q / (math.pi / 4 * di**2), re=re_s,
                eff=eff, coverage=c["fans"] * share * math.pi / 4 * (c["fan_d"] - 0.02) ** 2)


def hot_day_heat():
    """Heat at 45 C air. The engine gives less power on a hot day, and tooth friction falls with it; everything else is left at full load."""
    p = BASIS["points"]
    slope = (p["hot"]["power"] - p["base"]["power"]) / 25.0
    kw = p["hot"]["power"] + slope * (AMBIENT - 40.0)
    mesh = BASIS["gear"]["losses"]["mesh"]
    return heat() - mesh * (1 - (kw / 25000.0) ** 1.2), kw


# ================================================================ pressures round the circuit
TCV_KV, FILTER_GRAD = 150.0, 0.16       # m3/h at 1 bar for the DN 100 temperature valve; mbar per L/min at 30 cSt for one filter element


def kv_drop(lpm, kv):
    return (lpm * 0.06 / kv) ** 2 * RHO / 1000


def filter_drop(lpm, t=T_SUPPLY):
    """New elements in one housing, plus the housing and transfer valve."""
    return FILTER_GRAD / 1000 * lpm * nu(t) * 1e6 / 30 + kv_drop(lpm, 230) * 2


def circuit(dirty=False, cold=False):
    """Pressures from the bearing back to the pump, bar."""
    t = 25.0 if cold else T_SUPPLY
    q = flow()
    down = line_drop(111, flow(), t)
    far = down + line_drop(114, flow("GEN-NDE"), t) + line_drop(113, flow("GEN-NDE"), t)
    steps = dict(supply_pipe=down, far_bearing=far, filter=FILTER_DIRTY if dirty else filter_drop(q, t), line110=line_drop(110, q, t), valve=kv_drop(q, TCV_KV),
                 cool_return=line_drop(109, q, t), cooler=0.0 if cold else cooler(heat())["dp_oil"], to_cooler=line_drop(108, q, T_SUPPLY + RISE),
                 header=line_drop(107, q, T_SUPPLY + RISE), main_pump=line_drop(105, PUMP_GB, T_SUPPLY + RISE))
    steps["pump"] = P_HEADER + sum(steps[k] for k in ("filter", "line110", "valve", "cool_return", "cooler", "to_cooler", "header", "main_pump"))
    return steps


def suction():
    """Lift, friction and net positive suction head at the shaft-driven pump."""
    z_pump = L.NOZZLE["GB-P1 shaft driven pump suction"][0][2]
    lift = (z_pump + 250 - skid.OIL_MIN) / 1000                        # pump centre is 250 above its suction flange
    out = {}
    for name, t in (("hot", T_SUPPLY + RISE), ("cold", 20.0)):
        dp = line_drop(101, PUMP_GB, t) * 0.35 + line_drop(102, PUMP_GB, t)
        out[name] = dict(friction=dp, npsh=(100330 - 700) / (RHO * G0) - lift - dp * 1e5 / (RHO * G0), vacuum=(lift * RHO * G0 / 1e5 + dp))
    return lift, out


# ================================================================ coast-down
def coast_down(engine_drag=0.0):
    """Speed against time after a trip with the breaker open. Air friction goes with speed cubed, bearing oil shear with speed to the 1.7.
    Leaving out the drag of the engine's own compressor gives the longest, safest answer."""
    J = sum(BASIS["torsion"]["J"])
    g, gen = BASIS["gear"]["losses"], BASIS["generator"]["loss"]
    cube = (g["windage"] + gen["windage"] + gen["fans"] + engine_drag) * 1000
    shear = (sum(h for n, h, _, _ in budget() if "earing" in n) + 0.05 * g["mesh"]) * 1000
    fling = g["oil"] * 0.45 * 1000                                     # the emergency pump gives the teeth less oil
    w0 = BASIS["speeds"]["gen"] * math.pi / 30
    w, t, dt, hist = w0, 0.0, 0.5, []
    while w > 0.02 * w0 and t < 7200:
        x = w / w0
        w -= (cube * x**3 + shear * x**1.7 + fling * x**2) / (J * w) * dt
        t += dt
        hist.append((t, x))
    return t, hist, J


# ================================================================ accumulators
ACC_N, ACC_V = 2, 57.0                  # bladder accumulators, litres each


def accumulator(p_low=1.0):
    """Seconds of full flow the accumulators cover while the supply falls from normal to the low-pressure trip."""
    pc, p1, p2 = 0.9 * (p_low + 1.013), p_low + 1.013, P_HEADER + 1.013
    use = ACC_N * ACC_V * 0.95 * ((pc / p1) ** (1 / 1.4) - (pc / p2) ** (1 / 1.4))
    mean = flow() * (1 + math.sqrt(p_low / P_HEADER)) / 2 / 60
    return use, use / mean


def orifice(lpm, dp_bar, cd=0.62):
    """Bore of a plate that passes a flow at a pressure drop, mm."""
    return math.sqrt(4 / math.pi * lpm / 60000 / cd / math.sqrt(2 * dp_bar * 1e5 / RHO)) * 1000


def relief_area(lpm, p_set):
    """API 520 Part 1, liquid service, certified valve, mm2."""
    return 11.78 * lpm / 0.65 * math.sqrt(RHO / 1000 / (p_set * 110.0 - 50.0))


def rundown():
    """Oil that drains back to the tank when the pumps stop, m3."""
    d = drawn()
    vol = lambda no, share=1.0: area(LINES[no][0], LINES[no][1][0]) * d.get(no, {}).get("length", LINES[no][4]) * share
    y, _ = part_full(flow(), bore(12, "10S"), 1 / 25, 65.0)
    parts = dict(drain_header=vol(120, 0.25), supply=vol(111) + vol(112, 0.6) + vol(113) + vol(114), cooler_lines=(vol(108) + vol(109)) * 0.5,
                 cooler_top=0.25 * COOLER["rows"] * COOLER["high"] * 2 * COOLER["finned"] * math.pi / 4 * 0.0212**2, machines=0.12, spill=vol(130, 0.3))
    return sum(parts.values()), parts


def tank_levels():
    """Oil in the tank while running, its level, the full charge at rest, and what runs back when the pumps stop."""
    rd, parts = rundown()
    full = skid.oil_volume(skid.OIL_MAX)
    lo, hi = 200.0, skid.OIL_MAX
    for _ in range(40):
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if skid.oil_volume(mid) < full - rd else (lo, mid)
    return full - rd, hi, full, rd, parts


def main():
    c = Checks("lube")
    q, hk = flow(), heat()
    print("flow budget, L/min and kW")
    for n, h, f, w in budget():
        print(f"  {n:32s}{h:8.1f} kW {f:7.0f} L/min  {w}")
    print(f"  total {hk:.0f} kW, {q:.0f} L/min; back at {T_SUPPLY + hk*1000/(q/60000*RHO*CP):.1f} C")
    lat = BASIS["lateral"]["pinion"]["bearing"]["loss"]
    mesh = sum(BASIS["gear"]["losses"].values())
    # ---------------- flow budget
    c.add("Oil temperature rise, pinion bearing", lat * 1000 / (RHO * CP * oil_for(lat) / 60000), RISE + 0.01, "K", basis="Oil film losses in basis.json, 865 kg/m3, 1.95 kJ/kg K")
    c.add("Gear mesh spray against its heat", SPRAY, oil_for(mesh), "L/min", "min", f"{mesh:.0f} kW of tooth friction, windage and oil fling at 15 K rise")
    c.add("Standby pump flow against normal demand plus 20 %", PUMP, 1.2 * q, "L/min", "min", f"Demand {q:.0f} L/min; positive displacement pump margin as in API 614")
    c.add("Shaft-driven pump flow against normal demand plus 20 %", PUMP_GB, 1.2 * q, "L/min", "min", f"Gear pump on the gearbox, 508 cm3 a turn; the spare {PUMP_GB - q:.0f} L/min goes back through the spill valve")
    kv = (PUMP_GB + PUMP - q) * 0.06 * math.sqrt(RHO / 1000 / 3.5)
    c.add("Spill valve size with both pumps running", 85.0, 1.2 * kv, "m3/h at 1 bar", "min", f"{PUMP_GB + PUMP - q:.0f} L/min at 3.5 bar needs Kv {kv:.0f}; NPS 3 globe valve about 85", "assumed")
    # ---------------- tank
    v, z_run, full, rd, parts = tank_levels()
    print("  run-back when the pumps stop, L:", {k: round(x * 1000) for k, x in parts.items()}, f"-> level {z_run:.0f} running, {skid.OIL_MAX:.0f} at rest")
    c.add("Time the oil rests in the tank", v / PUMP_GB * 1000, 5.0, "min", "min", f"{v:.2f} m3 while running, whole pump flow of {PUMP_GB:.0f} L/min; five minutes lets air and dirt separate")
    c.add("Oil level while running, above the low level alarm", z_run, 520.0 + 50.0, "mm", "min",
          f"Tank filled to {skid.OIL_MAX:.0f} at rest; {rd*1000:.0f} L then stands in the pipes, filters and cooler and runs back when the pumps stop")
    c.add("Room above the oil at rest for warming and froth", (skid.oil_volume(L.BASE_TOP - 10.0) - full) * 1000, full * 1000 * 7e-4 * 45 * 1.5, "L", "min", "Expansion from 20 to 65 C at 0.07 % per K, plus half as much again for froth")
    # ---------------- suction
    lift, s = suction()
    c.add("Suction speed, main pump line NPS 6", speed(PUMP_GB, 6, "40"), 1.2, "m/s", basis=f"{PUMP_GB:.0f} L/min; common limit for pump suction 0.9 to 1.5 m/s")
    c.add("Suction speed, header NPS 8 with two pumps on test", speed(PUMP + PUMP_GB, 8, "40"), 1.2, "m/s", basis="Shaft-driven and standby pumps together")
    c.add("Suction head available at the shaft-driven pump", s["hot"]["npsh"], PUMP_NPSHR + 1.0, "m", "min",
          f"Lift {lift:.2f} m from the lowest oil level, 65 C; needs {PUMP_NPSHR} m plus 1 m margin, pump maker to confirm", "assumed")
    c.add("Suction vacuum at the shaft-driven pump, 20 C oil", s["cold"]["vacuum"], 0.30, "bar", basis="Above about 0.3 bar dissolved air starts to leave mineral oil")
    # ---------------- pressures
    k, kd = circuit(), circuit(dirty=True)
    print("  pressure steps, bar:", {a: round(b, 3) for a, b in k.items()})
    p_far = P_HEADER - k["far_bearing"] + RHO * G0 * 0.3e-5
    c.add("Oil pressure offered at the farthest bearing", p_far, 2.0, "bar", "min", "Header 2.3 bar less pipe loss to the exciter end; an orifice plate then trims it to 1.8 bar")
    c.add("Pressure loss, pump to farthest bearing, clean filter", k["pump"] - p_far, 3.0, "bar", basis="Churchill friction and Hooper two-K fittings on the pipe as drawn")
    c.add("Speed in the pressure pipes NPS 4", speed(PUMP_GB, 4, "40"), 3.0, "m/s", basis=f"Largest flow, {PUMP_GB:.0f} L/min; common limit 1.5 to 3 m/s for oil feed lines")
    c.add("Speed in the supply header NPS 4 stainless", speed(q, 4, "10S"), 3.0, "m/s", basis=f"{q:.0f} L/min")
    c.add("Filter pressure drop, new elements", filter_drop(q), FILTER_CLEAN, "bar", basis="Gradient 0.16 mbar per L/min at 30 cSt for one 10 micron glass fibre element, plus housing", source="assumed")
    c.add("Pump pressure with the filter due for change", kd["pump"], P_RELIEF * 0.9, "bar", basis="All losses with 1.5 bar across the filter; must stay 10 % below the relief setting")
    a = relief_area(PUMP_GB, P_RELIEF)
    c.add("Relief valve throat, full pump flow", 830.0, a, "mm2", "min", f"API 520 liquid sizing at {P_RELIEF} bar set, 10 % over; API 526 size J, 2 x 3 inch")
    # ---------------- pump power
    eta = ETA_PUMP
    kw = PUMP / 60000 * P_RELIEF * 1.1e5 / eta / 1000
    c.add("Standby pump power at the relief setting", kw, MOTOR_AC, "kW", basis=f"850 L/min, {P_RELIEF * 1.1:.1f} bar, pump efficiency {eta}; 18.5 kW motor, frame 180", source="assumed")
    c.add("Emergency pump power", PUMP_DC / 60000 * 2.6e5 / 0.68 / 1000, MOTOR_DC, "kW", basis="480 L/min at 2.6 bar, efficiency 0.68; 4 kW direct current motor", source="assumed")
    # ---------------- cooler
    hot, p_hot = hot_day_heat()
    circ = pump_heat()
    hot, hkc = hot + circ, hk + circ
    print(f"  pump work into the oil {circ:.1f} kW")
    e, full = cooler(hot), cooler(hkc)
    print("  cooler:", {a: round(b, 2) for a, b in e.items()})
    c.add("Oil leaving the cooler on a 45 C day", e["oil_out"], T_SUPPLY, "C", basis=f"{hot:.0f} kW with {circ:.0f} kW of pump work (engine makes {p_hot/1000:.1f} MW at 45 C), {e['bare']:.0f} m2 tube, {e['finned']:.0f} m2 fin, U {e['u']:.0f} W/m2K, "
          f"mean difference {e['lmtd']:.1f} K")
    c.add("Cooler heat capacity at 65 C oil and 45 C air", e["eff"] * min(q / 60000 * RHO * CP, 1e9) * 20 / 1000, hot, "kW", "min", "Effectiveness method, six passes against the air flow")
    c.add("Oil temperature if full load were possible at 45 C", full["oil_out"], 55.0, "C", basis=f"{hkc:.0f} kW; bearings and gear are rated with margin at 55 C oil in")
    c.add("Cooler oil side pressure drop", e["dp_oil"], 1.0, "bar", basis="Twisted tape friction, Manglik and Bergles 1993; API 614 style limit")
    c.add("Cooler fan motor power, each of two", e["fan_kw"], COOLER["motor"], "kW", basis=f"{e['air']:.0f} m3/s through {e['fan_pa']:.0f} Pa, 62 % fan and drive efficiency")
    c.add("Fan area against tube bundle face", e["coverage"] / e["face"] * 100, 40.0, "%", "min", f"API 661; two fans of {COOLER['fan_d'] - 0.02:.2f} m over {e['face']:.1f} m2 of tubes")
    c.add("Fan blade tip speed", tip_speed(), 61.0, "m/s", basis=f"{COOLER['rpm']} rpm; API 661 limit of 12,000 ft/min, keeps the noise down")
    # ---------------- emergency run-down
    t_stop, _, J = coast_down()
    c.add("Time to coast to a stop, no engine drag", t_stop / 60, 60.0, "min", basis=f"{J:.0f} kg m2 at 1800 rpm, {0.5*J*(BASIS['speeds']['gen']*math.pi/30)**2/1e6:.0f} MJ; limit is the battery's one hour on the emergency pump")
    p_dc = P_BEARING * (PUMP_DC / q) ** 2
    c.add("Bearing oil pressure on the emergency pump", p_dc, 0.7, "bar", "min", "480 L/min through the same orifices")
    brg = sum(h for n, h, _, _ in budget() if "earing" in n)
    qb = sum(f for n, _, f, _ in budget() if "earing" in n) * PUMP_DC / q
    c.add("Bearing oil temperature rise at the moment of a trip", brg * 1000 / (RHO * CP * qb / 60000), 30.0, "K", basis="Emergency pump alone at full speed; it falls as the train slows")
    use, sec = accumulator()
    c.add("Time the accumulators hold bearing pressure", sec, 3.0, "s", "min", f"{use:.0f} L from two 57 L bladders, 2.3 down to 1.0 bar; the standby pump is up to speed in about 2 s")
    # ---------------- drains
    d = drawn()
    slope = d.get(120, {}).get("slope", 1 / 24)
    c.add("Slope of the drain header", slope * 100, 4.0, "%", "min", "As drawn, 1 in 25 or steeper")
    c.add("Slope of the generator drain branches", min(d.get(n, {}).get("slope", 0.05) for n in (122, 123)) * 100, 4.0, "%", "min", "As drawn; the flanged pieces at the machine are level")
    y, vv = part_full(q, bore(12, "10S"), slope, T_SUPPLY + RISE)
    c.add("Oil depth in the drain header", y * 100, 50.0, "% of bore", basis=f"Open channel flow at the drawn slope, runs at {vv:.1f} m/s")
    c.add("Drain header speed if half full", q / 60000 / (area(12, "10S") / 2), 0.305, "m/s", basis="API 614 sizing rule: 1 ft/s with the pipe half full")
    c.add("Generator drain speed if half full, NPS 3", flow("GEN-DE") / 60000 / (area(3, "10S") / 2), 0.305, "m/s", basis="Same rule")
    c.add("Oil depth at the gearbox drain nozzle NPS 8", outfall_depth(flow("GB"), bore(8, "10S")) * 100, 50.0, "% of bore", basis="Critical depth where the level nozzle spills into the larger header")
    # ---------------- pipe wall
    for nps, (sch, *_), s_all, mill, corr in ((4, CS, 138.0, 0.875, 1.6), (3, CS, 138.0, 0.875, 1.6), (4, SS, 115.0, 0.875, 0.0), (1, SS, 115.0, 0.875, 0.0)):
        need_t = P_DESIGN / 10 * OD[nps] / (2 * (s_all + 0.4 * P_DESIGN / 10)) + corr
        c.add(f"Pipe wall NPS {nps} schedule {sch}", WALL[sch][nps] * mill, need_t, "mm", "min", f"ASME B31.3 at {P_DESIGN} bar, {s_all:.0f} MPa, {corr} mm corrosion allowance, less 12.5 % mill tolerance")
    # ---------------- heaters
    kwh, sheath = 6.0, math.pi * 73.0 * 1750 / 100
    vol = skid.oil_volume(skid.OIL_MAX)
    tank_loss = 33.0 * 2.5 * 45 / 1000
    hrs = vol * 880 * 1850 * 45 / ((2 * kwh - tank_loss / 2) * 1000) / 3600
    c.add("Tank warm-up from -20 to 25 C with both heaters", hrs, 12.0, "h", basis=f"{vol:.1f} m3, two 6 kW heaters, half the final heat loss of {tank_loss:.1f} kW")
    c.add("Heater surface loading", kwh * 1000 / sheath, 1.55, "W/cm2", basis="10 W/in2 for still oil, so it does not crack on the sheath")
    # ---------------- jacking oil
    j = JACK
    c.add("Jacking oil flow to each generator bearing", j["pump"] / 2, 1.2 * j["need"], "L/min", "min", f"{j['pump']:.0f} L/min pump shared by two flow control valves; {j['need']} L/min needed plus 20 %")
    qj, idj, lj = j["pump"] / 2 / 60000, (j["od"] - 2 * j["wall"]) / 1000, 12.0
    vj = qj / (math.pi / 4 * idj**2)
    dpj = friction(vj * idj / nu(25.0), idj) * lj / idj * RHO * vj**2 / 2 / 1e5
    c.add("Jacking oil relief setting against the lift-off pressure", j["relief"], 1.05 * j["lift"] + dpj, "bar", "min", f"{j['lift']:.0f} bar to break the shaft loose plus 5 %, and {dpj:.1f} bar lost in 12 m of tube with oil at 25 C")
    pj, tj = 1.1 * j["relief"] / 10, 0.9 * j["wall"]
    c.add("Jacking oil tube wall stress", pj * (j["od"] - 0.8 * tj) / (2 * tj), 115.0, "MPa", basis=f"ASME B31.3, relief valve blowing at {pj * 10:.0f} bar, wall less 10 % tolerance, 316L")
    c.add("Jacking pump power with the relief valve blowing", j["pump"] / 60000 * pj * 1e6 / 0.85 / 1000, j["motor"], "kW", basis="Pump efficiency 0.85; frame 132", source="assumed")
    c.note("Interlock: the barring gear motor may start, and keep running, only while both generator bearings show jacking pressure above 50 bar. At 10 rpm the oil film alone is under 7 microns. The jacking pump itself starts only with the filtered oil supply above 1 bar.")
    # ---------------- supports
    span = {1: 2.1, 1.5: 2.7, 2: 3.0, 3: 3.7, 4: 4.3, 6: 5.2, 8: 5.8, 12: 7.0, 0.75: 1.8}
    worst = max(((g / span[z], n, g, z) for n, v in d.items() for g, z in v["spans"]), default=None)
    if worst:
        c.add(f"Longest gap between pipe supports, line {worst[1]} NPS {worst[3]}", worst[2], span[worst[3]], "m", basis="ASME B31.1 table 121.5 for pipe full of liquid, worst of all lines")
    c.note("Bearing and gear losses come from the package calculation, the thrust bearing loss and the shaft-driven pump from the gearbox design.")
    c.note("Pump suction need, pump efficiency, filter element gradient and temperature valve capacity are typical catalogue values. The suppliers must confirm them.")
    c.note(f"Drain nozzle GB-N2 is NPS 8. By the half-full 1 ft/s rule {flow('GB'):.0f} L/min asks for NPS 12, so the pipe opens into an NPS 12 header 0.35 m from the gearbox.")
    one = cooler(hot, running=1)
    warm = max(ta for ta in range(-20, 46) if cooler(hkc, t_air=ta, running=1)["oil_out"] <= T_SUPPLY)
    left = one["eff"] / e["eff"] * 100
    print(f"  one fan stopped: {left:.0f} % of the cooling left, oil at {one['oil_out']:.1f} C on the 45 C day, 50 C held at full load up to {warm} C air")
    c.note(f"With one of the two cooler fans stopped, {left:.0f} % of the cooling is left. The oil still reaches the bearings at 50 C at full load up to {warm} C air; on a 45 C day it would be {one['oil_out']:.0f} C, so load has to come down.")
    c.note("The cooler runs its last pass within 5 C of the air on a 45 C day, which is why it is large. If 55 C oil were accepted it could shrink by about half.")
    bad = c.save()
    return bad


if __name__ == "__main__":
    main()
