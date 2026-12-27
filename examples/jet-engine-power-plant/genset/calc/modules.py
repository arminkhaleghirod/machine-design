"""Sizing of the process modules: fuel gas, NOx water, engine oil, hydraulic start, CO2, and the pipes between them.

The first part holds the design data and the line list; parts/modules.py draws from it. `run(model)` takes what was actually
drawn (pipe lengths, bends, valves, volumes, weights) and records the checks, so the numbers belong to the model.

  python -m genset.calc.modules        repeats the checks from the last build
"""
from __future__ import annotations

import json
import math

import numpy as np

from ..checks import Checks
from .. import kit
from ..kit import OD, ROOT, WALL

G = 9.80665
RG = 8.314462618
BAR = 1e5
ATM = 101325.0


def basis():
    return json.loads((ROOT / "build" / "basis.json").read_text(encoding="utf-8"))


# ================================================================ design data
W_FUEL = 1.23                    # kg/s, peak rating rounded up
W_WATER = 1.23                   # kg/s, one kg of water per kg of gas
P_GAS = 45.0                     # bar g at the battery limit
P_GAS_MIN = 43.0                 # lowest supply pressure the package accepts at full load
NOZZLE_DP = 0.25                 # fuel nozzle pressure drop at peak as a share of compressor delivery pressure
D_GAS, T_GAS = 55.0, 80.0        # design pressure bar g and temperature C
D_WATER, T_WATER = 80.0, 50.0
P_PUMP, P_WPSV = 60.0, 75.0      # water pump discharge and relief setting, bar g
WATER_NOZZLE_DP = 12.0           # bar, atomising
OIL_LPM = 75.0                   # engine oil circulation, L/min
OIL_HEAT = 100.0                 # kW into the oil from bearings, gears and seals
TANK_L = 500.0                   # engine oil, litres at normal level
T_SCAV, T_SUPPLY = 120.0, 80.0   # C
P_START, P_SPSV = 93.0, 98.0     # start pump pressure setting and relief setting, bar g
PUMP_CC, PUMP_RPM = 300.0, 1780.0   # start pump displacement per turn, speed
START_KW = 90.0
J_HP = 12.0                      # kg m2, HP rotor measured on the finished solids: compressor part 4.9, turbine part 7.1
V_EXHAUST, PURGE = 150.0, 3.3    # m3 of duct and stack; volume changes swept before light-off (codes ask for at least three)
N_PURGE = 0.28                   # HP speed held for the purge and for light-off
A_TRIP, N_TRIP = 0.08, 1.035     # trips without the breaker signal: acceleration, share of running speed per second; and speed
AUX_LPM, AUX_BAR = 30.0, 3.0     # auxiliary engine oil pump, pressure stage
AUX_SCAV, AUX_SCAV_BAR = 66.0, 2.5     # its scavenge stage, oil with air
AUX_KW, COAST_MIN = 1.1, 34.0    # its motor; longest coast-down of the LP shaft with the generator
GALLERY = 5.0                    # bar, engine oil gallery at full flow (engine oil pump rating)
DRAG_25 = 28.0                   # kW, unfired cranking power at 25 % speed
VENT_TOP = 8000.0                # mm, gas vent tip

A106, TP316L = 138.0, 115.0      # allowable stress, MPa, ASME B31.3 Table A-1 up to 150 C

#  number: (NPS, schedule, class, material, service, flow text, design bar g, design C, marker colour, hot)
LINES = {
    "FG-101": (3, "80", 600, "A106B", "natural gas from the battery limit", "1.23 kg/s at 45 bar g", D_GAS, T_GAS, "yellow", False),
    "FG-102": (3, "40", 600, "316L", "filtered natural gas", "1.23 kg/s at 44 bar g", D_GAS, T_GAS, "yellow", False),
    "FG-103": (2, "40", 600, "316L", "natural gas to the engine", "1.23 kg/s at 38 to 44 bar g", D_GAS, T_GAS, "yellow", False),
    "FG-104": (2, "40", 600, "316L", "natural gas, removable spool", "1.23 kg/s at 38 bar g", D_GAS, T_GAS, "yellow", False),
    "FG-105": (1, "80", 600, "316L", "gas vent between the shutoff valves", "flows only after a trip", D_GAS, T_GAS, "yellow", False),
    "FG-106": (2, "40", 150, "316L", "filter relief discharge", "0.5 kg/s in a fire", 10.0, 120.0, "yellow", False),
    "FG-107": (4, "40", 150, "A106B", "gas vent mast", "open to the air", 3.5, 120.0, "yellow", False),
    "FG-108": (1, "80", 600, "A106B", "filter condensate drain", "a few litres a week", D_GAS, T_GAS, "yellow", False),
    "FG-109": (1, "80", 600, "A106B", "relief valve inlet", "closed", D_GAS, T_GAS, "yellow", False),
    "NW-201": (2, "10S", 150, "316L", "demineralised water supply", "1.4 kg/s at 3 bar g", 10.0, T_WATER, "green", False),
    "NW-202": (2, "10S", 150, "316L", "water pump suction", "1.37 kg/s, tank head", 5.0, T_WATER, "green", False),
    "NW-203": (1, "80", 600, "316L", "high pressure water", "1.37 kg/s at 60 bar g", D_WATER, T_WATER, "green", False),
    "NW-204": (1.5, "40", 600, "316L", "NOx water to the engine", "1.23 kg/s at 45 bar g", D_WATER, T_WATER, "green", False),
    "NW-205": (1, "10S", 150, "316L", "recirculation and relief return to the tank", "up to 1.37 kg/s", 10.0, T_WATER, "green", False),
    "NW-206": (2, "10S", 150, "316L", "tank overflow and drain", "gravity", 5.0, T_WATER, "green", False),
    "EO-301": (2, "10S", 150, "316L", "engine oil supply", "75 L/min, tank head", 7.0, 100.0, "blue", False),
    "EO-302": (2, "10S", 150, "316L", "engine oil scavenge return", "75 L/min with air, up to 4 bar g", 10.0, 150.0, "blue", True),
    "EO-303": (2, "10S", 150, "316L", "oil tank vent", "air from the de-aerator", 3.5, 150.0, "blue", True),
    "EO-304": (1, "10S", 150, "316L", "oil tank drain and fill", "maintenance only", 7.0, 100.0, "blue", False),
    "EO-305": (1, "10S", 150, "316L", "auxiliary oil for the LP shaft bearings", "30 L/min at 3 bar g while the shaft coasts", 7.0, 100.0, "blue", False),
    "EO-306": (1, "10S", 150, "316L", "auxiliary scavenge", "66 L/min with air while the shaft coasts", 10.0, 150.0, "blue", True),
    "HS-401": (1.5, "40", 600, "A106B", "hydraulic start supply", "518 L/min at 93 bar g", P_SPSV, 60.0, "red", False),
    "HS-402": (2, "40", 150, "A106B", "hydraulic start return", "518 L/min at 4 bar g", 12.0, 80.0, "red", False),
    "HS-403": (4, "40", 150, "A106B", "start pump suction", "518 L/min, tank head", 3.5, 80.0, "red", False),
    "CD-501": (1, "80", 600, "A106B", "CO2, main discharge", "90 kg in under a minute", 100.0, 50.0, "white", False),
    "CD-502": (0.75, "80", 600, "A106B", "CO2, extended discharge", "90 kg over 20 minutes", 100.0, 50.0, "white", False),
}


# ---------------------------------------------------------------- electrical loads, kW: (tag, what, rated, running, count, note)
LOADS = [
    ("P-A/B", "NOx water pump motors", 15.0, 9.3, 2, "one runs, one spare; 460 V 60 Hz, 1780 rpm, frame 160L"),
    ("P-401", "Hydraulic start pump motor", 90.0, 89.0, 1, "a start takes about six minutes with the exhaust purge: 58 kW while purging, 89 kW while accelerating; 10 min for a wash crank; frame 280M"),
    ("P-303", "Auxiliary engine oil pump, pressure and scavenge stage", 1.1, 0.8, 1, "125 V dc from the station battery, 11 A, 22 A for the first second; starts by itself and runs until the LP shaft stops, up to 34 min"),
    ("E-301", "Engine oil cooler fans", 1.5, 1.2, 2, "both run with the engine"),
    ("E-402", "Start oil cooler fan", 0.37, 0.3, 1, "wash crank only"),
    ("EH-301", "Engine oil heater", 3.0, 3.0, 1, "standstill only"),
    ("EH-401", "Start oil heater", 2.0, 2.0, 1, "standstill, winter"),
    ("EH-201", "Break tank heater", 3.0, 3.0, 1, "winter"),
    ("HT-200", "Heat tracing on water pipe, 15 W/m", 0.6, 0.6, 1, "below 5 C"),
    ("FCV-106", "Gas metering valve actuator", 0.6, 0.1, 1, "24 V dc, from the battery"),
    ("FCV-208", "Water metering valve actuator", 0.6, 0.1, 1, "24 V dc, from the battery"),
    ("XV, LV", "Solenoid valves: XV-102, 103, 110, 206, 207, LV-104, 201", 0.03, 0.03, 7, "24 V dc, fail safe, from the trip system"),
    ("CO2", "Release heads, 2 off", 0.05, 0.05, 2, "24 V dc, from the fire panel"),
]
ASSUMED = [
    "Fuel nozzle pressure drop 25 % of compressor delivery pressure at peak, and 4.9 L of gas volume in the engine's own gas pipe and manifold as drawn in engine_ext: the engine maker must confirm both.",
    "Coaxial shutoff valves: 14 mm lift, 4.5 kN spring, solenoid release in 18 ms. The valve maker must prove the closing time on test.",
    "Fuel gas arrives clean, dry, at least 28 K above its dew point, between 43 and 50 bar g. A site pressure regulator and a slam-shut valve upstream are by others.",
    "28 kW cranking drag at 25 % speed is an estimate, and so is the purge airflow worked out from it. The purge timer must be set from a measured airflow at commissioning.",
    "The 90 s allowed between light-off and self-sustaining speed is typical for engines of this class. The engine maker must confirm it.",
    "Auxiliary oil pump: when the engine's own pump stands still its stages block the flow. The engine needs a spring loaded check valve as a bypass round the pressure stage and round each scavenge stage.",
    "Engine oil flow 75 L/min and 100 kW heat into the oil are estimates for this engine without its fan gearing.",
    "Leak area of the closed engine room taken as 0.045 m2. A door fan test must confirm it before the CO2 quantity is final.",
    "Air side performance of both oil coolers to be confirmed by the maker.",
]


# ================================================================ fluids
def z_methane(p, t):
    """Compressibility of methane, Soave-Redlich-Kwong."""
    tc, pc, om = 190.56, 45.99e5, 0.0115
    m = 0.480 + 1.574 * om - 0.176 * om**2
    a = 0.42748 * (RG * tc) ** 2 / pc * (1 + m * (1 - math.sqrt(t / tc))) ** 2
    b = 0.08664 * RG * tc / pc
    A, B = a * p / (RG * t) ** 2, b * p / (RG * t)
    r = np.roots([1, -1, A - B - B * B, -A * B])
    return float(r[abs(r.imag) < 1e-9].real.max())


R_CH4, GAMMA = RG / 0.016043, 1.31


def rho_gas(p, t=293.15):
    return p / (z_methane(p, t) * R_CH4 * t)


def nu_oil(t_c):
    """MIL-PRF-23699 5 cSt oil, mm2/s: Walther equation through 25 mm2/s at 40 C and 5.0 at 100 C."""
    y = lambda v: math.log10(math.log10(v + 0.7))
    x = lambda t: math.log10(t + 273.15)
    k = (y(5.0) - y(25.0)) / (x(100) - x(40))
    return 10 ** (10 ** (y(25.0) + k * (x(t_c) - x(40)))) - 0.7


def rho_oil(t_c):
    return 1000.0 - 0.74 * (t_c - 15.0)


FT = {0.5: 0.027, 0.75: 0.025, 1: 0.022, 1.5: 0.020, 2: 0.019, 3: 0.017, 4: 0.016}


def bore(nps, sch):
    return (OD[nps] - 2 * WALL[sch][nps]) / 1000


def friction(re, d, eps=0.046e-3):
    if re < 2300:
        return 64 / max(re, 1)
    return 0.25 / math.log10(eps / 3.7 / d + 5.74 / re**0.9) ** 2


def drop(legs, sch, q, rho, nu, nps=None):
    """Pressure drop in Pa along drawn legs, Darcy with Crane resistance coefficients, and the velocity in m/s: the highest one,
    or the one in the given size."""
    dp, vmax = 0.0, 0.0
    for g in legs:
        d = bore(g["nps"], sch)
        v = q / (math.pi / 4 * d * d)
        f = friction(v * d / nu, d)
        k = g.get("k", 0.0) + 14 * FT[g["nps"]] * g["bends"]
        dp += (f * g["length"] / 1000 / d + k) * rho * v * v / 2
        vmax = max(vmax, v)
    if nps:
        vmax = q / (math.pi / 4 * bore(nps, sch) ** 2)
    return dp, vmax


# ================================================================ pipe wall, ASME B31.3
def wall_needed(nps, p_barg, mat, corrosion=None):
    s = A106 if mat == "A106B" else TP316L
    c = corrosion if corrosion is not None else (1.0 if mat == "A106B" else 0.0)
    p = p_barg / 10
    return (p * OD[nps] / (2 * (s + 0.4 * p)) + c) / 0.875


RATING = {  # bar g at 38, 50, 100, 150 C, ASME B16.5 tables 2-1.1 and 2-2.2
    ("A105", 150): (19.6, 19.2, 17.7, 15.8), ("A105", 600): (102.1, 100.2, 93.2, 90.2),
    ("F316L", 150): (19.0, 18.4, 16.2, 14.8), ("F316L", 600): (99.3, 96.2, 84.4, 77.0)}


def rating(mat, cls, t):
    return float(np.interp(t, (38, 50, 100, 150), RATING[("A105" if mat == "A106B" else "F316L", cls)]))


# ================================================================ fuel gas
def cv_gas(w, p1, dp, t=293.15, xt=0.70):
    """IEC 60534-2-1, w kg/s, pressures Pa absolute."""
    x = dp / p1
    fk = GAMMA / 1.4
    y = max(1 - x / (3 * fk * xt), 0.667)
    return w * 3600 / (2.73 * y * math.sqrt(min(x, fk * xt) * p1 / 1000 * rho_gas(p1, t)))


def dp_cv_gas(w, p1, cv):
    lo, hi = 0.0, 0.5 * p1
    for _ in range(60):
        m = (lo + hi) / 2
        lo, hi = (m, hi) if cv_gas(w, p1, max(m, 1)) > cv else (lo, m)
    return hi


def shutoff(slider_kg=4.6, lift=0.014, f_open=4500.0, f_shut=3300.0, fric=500.0, p_pilot=7.0e5, d_p=0.1395, d_t=0.0626, dead=90e-6, cv_exhaust=5.0, dt=2e-5):
    """Closing time of the coaxial valve once its solenoids have dropped out: the pilot gas leaves through the quick exhaust
    valve and the spring pushes the tube home. Returns (start of motion, closed), s."""
    area = math.pi / 4 * (d_p**2 - d_t**2)
    a_eff = cv_exhaust * 17e-6
    c = math.sqrt(GAMMA * R_CH4 * 293) * (2 / (GAMMA + 1)) ** ((GAMMA + 1) / (2 * (GAMMA - 1)))
    p, x, v, t, t0 = p_pilot + ATM, 0.0, 0.0, 0.0, None
    while x < lift and t < 1:
        vol = dead + area * (lift - x)
        flow = min(1.0, math.sqrt(max(1 - ((ATM / p - 0.54) / 0.46) ** 2, 0)) if p < ATM / 0.54 else 1.0)
        p += (-a_eff * c * p * flow + p * area * v) / vol * dt
        p = max(p, ATM)
        spring = f_open - (f_open - f_shut) * x / lift
        f = spring - (p - ATM) * area
        f = f - fric if (v > 0 or f > fric) else 0.0
        v = max(v + f / slider_kg * dt, 0.0)
        x += v * dt
        t += dt
        if t0 is None and x > 1e-5:
            t0 = t
    return t0, t


def overspeed(b, cut, trapped, tau=0.28):
    """Same energy balance as calc/train.py, plus the gas left in the pipe after the last valve: it keeps flowing through the
    fuel nozzles as the pressure falls, and all of it is taken to make power at the full load efficiency."""
    J, w0, P0 = sum(b["torsion"]["J"]), b["speeds"]["gen"] * math.pi / 30, 25000e3
    p3 = b["points"]["peak"]["p"]["3"] * 1000
    pm0 = p3 * (1 + NOZZLE_DP)
    wf0 = b["points"]["peak"]["fuel"]
    r0 = rho_gas(pm0)
    k = wf0 / math.sqrt(r0 * (pm0 - p3))
    m = m0 = r0 * trapped
    dt, w, t, p, pc, top = 5e-4, w0, 0.0, P0, p3, 1.0
    while t < 3:
        f = 1.0
        if t >= cut:
            pm = pm0 * m / m0 if m0 else 0.0
            wf = k * math.sqrt(max(pm / pm0 * r0 * (pm - pc), 0.0)) if m0 else 0.0
            wf = min(wf, wf0)
            m = max(m - wf * dt, 0.0)
            f = wf / wf0
            p += (P0 * f - p) / tau * dt
            pc += (p3 * (0.12 + 0.88 * p / P0) - pc) / 0.6 * dt
        w += (p - 0.012 * P0 * (w / w0) ** 3) / (J * w) * dt
        t += dt
        top = max(top, w / w0)
    return top


def grid_loss(b, chain, trapped, share=1.0, accel=True, tau=0.28, blind=0.0):
    """Peak speed when `share` of full load disappears somewhere in the grid and the breaker says nothing. Speed is averaged over
    one turn of the LP shaft (12 ms). The trip comes from the difference of two such averages held above A_TRIP for 10 ms, or from
    N_TRIP, plus a 5 ms scan; chain is the time from there to the closed valve. The governor is ignored. blind: time at the
    start during which the acceleration trip is held back because the voltage is down. Returns (peak, trip time)."""
    J, w0, P0 = sum(b["torsion"]["J"]), b["speeds"]["gen"] * math.pi / 30, 25000e3
    p3 = b["points"]["peak"]["p"]["3"] * 1000
    pm0, wf0 = p3 * (1 + NOZZLE_DP), b["points"]["peak"]["fuel"]
    r0 = rho_gas(pm0)
    k, m0 = wf0 / math.sqrt(r0 * (pm0 - p3)), r0 * trapped
    dt, n = 5e-4, 24
    w, t, p, pc, m, top, held, trip = w0, 0.0, P0, p3, m0, 1.0, 0.0, None
    past, new, old = [w0] * (2 * n), w0 * n, w0 * n         # running sums of the two averaging windows
    while t < 4:
        if trip is not None and t >= trip + chain:
            pm = pm0 * m / m0
            wf = min(k * math.sqrt(max(pm / pm0 * r0 * (pm - pc), 0.0)), wf0)
            m = max(m - wf * dt, 0.0)
            p += (P0 * wf / wf0 - p) / tau * dt
            pc += (p3 * (0.12 + 0.88 * p / P0) - pc) / 0.6 * dt
        w += (p - P0 * (1 - share) - 0.012 * P0 * (w / w0) ** 3) / (J * w) * dt
        t += dt
        new, old = new + w - past[-n], old + past[-n] - past[-2 * n]
        past.append(w)
        if trip is None:
            held = held + dt if accel and t > blind and (new - old) / n / (n * dt) / w0 > A_TRIP else 0.0
            if held >= 0.010 or new / n / w0 > N_TRIP:
                trip = t + 0.005
        top = max(top, w / w0)
    return top, trip


def allowed_gas(b, cut, limit):
    lo, hi = 0.0, 0.06
    for _ in range(30):
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if overspeed(b, cut, mid) < limit else (lo, mid)
    return lo


# ================================================================ relief valves, API 520
def psv_liquid(lpm, g, p_set, over=0.10, back=1.0, kd=0.65):
    """Orifice area, mm2, certified valve on liquid."""
    return 11.78 * lpm / kd * math.sqrt(g / ((p_set * (1 + over) - back) * 100))


def psv_fire_gas(area_m2, p_set):
    """Gas filled vessel in a fire, API 521 with the default factor 0.045. mm2."""
    p1 = (p_set * 1.21 + 1.013) * 14.504
    return 0.045 * area_m2 * 10.764 / math.sqrt(p1) * 645.16


ORIFICE = {"D": 71.0, "E": 126.0, "F": 198.0}


# ================================================================ hydraulic start
def crank_air(b, kw):
    """Air the cold engine moves while it is cranked with kw at the rotor, kg/s. The turbine is the restriction (ellipse law from the
    design point); the compressor makes the pressure for it at 50 % efficiency, 10 % of the power goes into friction."""
    pk = b["points"]["peak"]
    k = pk["w_exh"] * math.sqrt(pk["t"]["4"]) / pk["p"]["4"]

    def flow(pr):
        p4 = 101.3 * (1 + 0.9 * (pr - 1))
        return k * p4 / math.sqrt(300) * math.sqrt(1 - (101.3 / p4) ** 2)
    lo, hi = 1.0001, 2.0
    for _ in range(50):
        m = (lo + hi) / 2
        lo, hi = (m, hi) if flow(m) * 1.005 * 288 * (m**0.2857 - 1) / 0.5 < 0.9 * kw else (lo, m)
    return flow(lo)


W100 = 14460 * math.pi / 30


def drag_nm(w, drag=DRAG_25, friction_nm=15.0):
    """Unfired cranking torque of the HP rotor: friction plus a square law."""
    return friction_nm + drag * 1000 / (0.25 * W100) ** 3 * w * w


def start_sequence(kw, pump_kw, t_purge, t_max=300.0, light=2.0, idle_kw=6.0):
    """Rest, purge speed, purge, light-off, self-sustaining speed at 50 %. The starter gives constant power above its corner speed and
    just holds the speed during the purge. After light-off the turbine takes over the drag, all of it by 50 %. The pump works at
    constant pressure and strokes back, so its power follows the starter's. Heat is everything that does not reach the rotor."""
    wp, w50 = N_PURGE * W100, 0.5 * W100
    w, t, dt, at, lit, p2, heat, hist = 0.0, 0.0, 0.01, None, None, 0.0, 0.0, []
    while w < w50 and t < 1500:
        if at is None and w >= wp:
            at, lit = t, t + t_purge
        hold = at is not None and t < lit + light
        ts = drag_nm(w) if hold else min(t_max, kw * 1000 / max(w, 1e-3))
        fired = drag_nm(w50) * max(0.0, (w - 0.98 * wp) / (w50 - 0.98 * wp)) if at is not None and not hold else 0.0
        a = 0.0 if hold else (ts - drag_nm(w) + fired) / J_HP
        if a < 0:
            return dict(t_purge_speed=at, light=lit, t50=float("inf"), rms=0.0, heat=heat, hist=hist)
        rotor = ts * w / 1000
        pump = idle_kw + (pump_kw - idle_kw) * rotor / kw
        p2, heat = p2 + pump**2 * dt, heat + (pump - rotor) * dt
        w, t = w + a * dt, t + dt
        hist.append((round(t, 2), 100 * w / W100, pump))
    return dict(t_purge_speed=at, light=lit, t50=t, rms=math.sqrt(p2 / t), heat=heat, hist=hist)


# ================================================================ CO2, NFPA 12
def co2(volume=30.0, t_max=150.0, leak=0.045, height=3.3):
    """Main: volume factor for this size of space at 34 %, scaled to 37 % for natural gas and for a hot compartment.
    Extended: make up what leaks out while 30 % is held for 20 minutes."""
    flood = 1.01                                       # kg/m3 for 14 to 45 m3, NFPA 12 table 5.3.3
    material = math.log(1 / (1 - 0.37)) / math.log(1 / (1 - 0.34))
    hot = 1 + 0.01 * max(t_max - 93.0, 0) / 2.8
    main = max(flood * volume, 15.1) * material * hot
    c = 0.30
    r_air, r_co2 = 1.18, 1.80
    mix = c * r_co2 + (1 - c) * r_air
    v = math.sqrt(2 * G * (mix - r_air) * height / mix)
    rate = c * r_co2 * leak / 2 * v
    return dict(main=main, material=material, hot=hot, rate=rate, extended=rate * 1200)


# ================================================================ checks on the drawn model
def run(m: dict):
    """m: lines {no: {"legs": [...], "sch": ...}}, plus drawn dimensions and weights. See parts/modules.py."""
    b = basis()
    c = Checks("modules")
    legs = lambda no: m["lines"][no]["legs"]
    sch = lambda no: LINES[no][1]
    pk = b["points"]["peak"]
    p3 = max(p["p"]["3"] for p in b["points"].values()) * 1000
    fuel = max(p["fuel"] for p in b["points"].values())
    out = {}

    # ---------------------------------------------------------------- fuel gas
    c.add("Fuel gas design flow against the highest demand", W_FUEL, fuel, "kg/s", "min", "Largest fuel flow over all rating points in basis.json")
    p_man = p3 * (1 + NOZZLE_DP)
    p = P_GAS_MIN * BAR + ATM
    mu = 1.25e-5
    budget = []
    for no in ("FG-101", "FG-102", "FG-103"):
        r = rho_gas(p)
        dp, v = drop(legs(no), sch(no), W_FUEL / r, r, mu / r)
        budget.append((no, dp / BAR, v))
        p -= dp
        if no == "FG-101":
            p -= 0.70 * BAR                             # coalescer at its change-out pressure drop
            budget.append(("coalescing filter, dirty", 0.70, 0))
        if no == "FG-102":
            dm = 0.04 * BAR
            p -= dm
            d1 = dp_cv_gas(W_FUEL, p, 90)
            p -= d1
            budget += [("flow meter", 0.04, 0), ("shutoff valve 1", d1 / BAR, 0)]
    d2 = dp_cv_gas(W_FUEL, p, 90)
    p_after = p - d2 - 0.35 * BAR                      # second shutoff valve and a part-blocked strainer
    r = rho_gas(p_man)
    dp4, v4 = drop(legs("FG-104"), sch("FG-104"), W_FUEL / r, r, mu / r)
    dp_cv = p_after - dp4 - p_man
    budget += [("shutoff valve 2", d2 / BAR, 0), ("strainer", 0.35, 0), ("FG-104", dp4 / BAR, v4), ("left for the metering valve", dp_cv / BAR, 0)]
    out["fuel_budget"] = budget
    for no, dp, v in budget:
        if no.startswith("FG-"):
            c.add(f"Gas velocity in {no}", v, 30.0, "m/s", basis=f"1.23 kg/s at the lowest supply pressure in {bore(LINES[no][0], sch(no)) * 1000:.1f} mm bore; limit for clean dry gas, drop {dp * 100:.1f} kPa")
    c.add("Pressure left for the gas metering valve at the lowest supply pressure", dp_cv / BAR, 2.0, "bar", "min",
          f"{P_GAS_MIN:g} bar g supply less pipe, dirty filter, valves and strainer, down to {p_man / BAR:.1f} bar a at the manifold ({NOZZLE_DP * 100:.0f} % nozzle drop)", "assumed")
    cv_low = cv_gas(W_FUEL, p_after - dp4 + 0.0, dp_cv)
    dp_n = dp_cv + (P_GAS - P_GAS_MIN) * BAR
    cv_n = cv_gas(W_FUEL, p_after - dp4 + (P_GAS - P_GAS_MIN) * BAR, dp_n)
    c.add("Gas metering valve opening at peak flow, lowest supply pressure", cv_low / 28 * 100, 80.0, "% of Cv 28", basis=f"IEC 60534: Cv {cv_low:.1f} needed at 43 bar g, {cv_n:.1f} at 45 bar g; 1.5 inch valve, full Cv 28")
    out["cv_gas"] = (cv_low, cv_n)
    t0, t1 = shutoff(slider_kg=m["slider_kg"])
    chain = dict(detect=0.015, logic=0.012, solenoid=0.018, exhaust=t0, stroke=t1 - t0)
    cut = sum(chain.values())
    out["shutoff"] = {k: round(v * 1000, 1) for k, v in chain.items()}
    c.add("Fuel cut, from breaker opening or overspeed signal to valve shut", cut * 1000, 120.0, "ms",
          basis=f"15 speed relay + 12 trip logic + 18 solenoid release + {t0 * 1000:.0f} pilot gas exhaust + {(t1 - t0) * 1000:.0f} spring stroke of 14 mm (integrated)", source="assumed")
    v_mine = m["trapped_l"] / 1000
    limit = b["overspeed"]["limit"]
    top = overspeed(b, cut, v_mine + 0.0049)
    room = allowed_gas(b, cut, limit)
    out.update(trapped_l=v_mine * 1000, allowed_l=room * 1000, peak=top, peak_no_gas=overspeed(b, cut, 0.0), cut=cut)
    c.add("Peak speed after full load loss, with the gas trapped after the last valve", top * 100, limit * 100, "% of running",
          basis=f"Energy balance as calc/train.py plus {v_mine * 1000:.1f} L of drawn pipe after shutoff valve 2 and 4.9 L in the engine's gas pipes as drawn, fuel cut in {cut * 1000:.0f} ms", source="assumed")
    c.add("Gas volume after the last shutoff valve, pipe plus engine manifold", v_mine * 1000 + 4.9, room * 1000, "L", basis="Volume at which the same energy balance just reaches the certified speed limit")
    # the grid goes away and the breaker stays closed: only the speed pickups know
    after = cut - chain["detect"]
    cases = {x / 20: grid_loss(b, after, v_mine + 0.0049, x / 20) for x in range(5, 21)}
    worst = max(cases, key=lambda q: cases[q][0])
    slow = grid_loss(b, after, v_mine + 0.0049, 1.0, accel=False)[0]
    J = sum(b["torsion"]["J"])
    out["grid_loss"] = dict(peak=cases[worst][0], share=worst, trip_ms=cases[worst][1] * 1000, full_trip_ms=cases[1.0][1] * 1000, speed_trip_only=slow)
    c.add("Peak speed after a distant loss of the grid, no breaker signal", cases[worst][0] * 100, limit * 100, "% of running",
          basis=f"Trip on acceleration above {A_TRIP * 100:.0f} %/s held 10 ms, or {N_TRIP * 100:.1f} % speed. Full load on {J:,.0f} kg m2 gives {25000e3 / J / (b['speeds']['gen'] * math.pi / 30) ** 2 * 100:.1f} %/s and trips after {cases[1.0][1] * 1000:.0f} ms, gas shut {after * 1000:.0f} ms later. Worst case is {worst * 100:.0f} % of the load lost. On speed alone it would reach {slow * 100:.1f} %", source="assumed")
    dip, t_dip = grid_loss(b, after, v_mine + 0.0049, 1.0, blind=0.150)
    out["grid_loss"].update(after_fault=dip, after_fault_trip_ms=t_dip * 1000)
    c.add("Peak speed when a nearby short circuit ends in loss of the grid", dip * 100, limit * 100, "% of running",
          basis=f"No power leaves the generator for 150 ms and the acceleration trip is held back while the voltage is down, so that ordinary grid faults do not trip the set; it trips {t_dip * 1000:.0f} ms after the start. The transient limit has to be agreed with the engine maker, or the set must trip on every close fault", source="assumed")
    c.note("Trip logic. Shutoff valves XV-102 and XV-110 close and vent XV-103 opens on any of these: generator breaker open; two of three pickups above 103.5 % speed at either end of the LP shaft; two of three above 8 %/s acceleration for 10 ms; "
           "or the exciter end and the turbine end of the shaft differing by more than 1 % for 10 ms, which means the shaft has failed. The acceleration trip is held back while the generator voltage is below 80 %, so a short circuit in the grid does not trip the set.")
    v_mod = m["module_l"] / 1000
    out["peak_if_in_module"] = overspeed(b, cut, v_mod + v_mine + 0.0049)
    # coalescer
    q = W_FUEL / rho_gas(P_GAS_MIN * BAR + ATM)
    area_el = math.pi * 0.114 * m["element_len"] / 1000
    c.add("Coalescer element face velocity", q / area_el, 0.15, "m/s", basis=f"{q * 3600:.0f} m3/h through one 114 x {m['element_len']:.0f} mm element", source="published")
    di = (406.4 - 2 * 12.7) / 1000
    v_ann = q / (math.pi / 4 * (di**2 - 0.114**2))
    r = rho_gas(P_GAS_MIN * BAR + ATM)
    c.add("Coalescer upflow velocity as a droplet settling factor", v_ann / math.sqrt((750 - r) / r), 0.107, "m/s", basis=f"Souders-Brown on the {v_ann:.2f} m/s annulus, 16 inch shell")
    t_v = D_GAS / 10 * (di * 1000 / 2 + 1.5) / (118 - 0.6 * D_GAS / 10) + 1.5
    c.add("Coalescer shell thickness", 12.7 * 0.875, t_v, "mm", "min", "ASME VIII-1 UG-27, SA-106 B at 118 MPa, full radiography, 1.5 mm corrosion, less 12.5 % mill tolerance")
    a_fire = psv_fire_gas(m["vessel_area"], D_GAS)
    c.add("Filter relief valve orifice, fire case", ORIFICE["D"], a_fire, "mm2", "min", "API 521 gas filled vessel, D orifice, set at 55 bar g")
    v_line = m["module_l"] / 1000
    tau = v_line / (250e-6 * math.sqrt(GAMMA * R_CH4 * 293) * 0.585)
    c.add("Time to vent the pipe between the two shutoff valves to 2 bar", tau * math.log((P_GAS + 1) / 3), 5.0, "s", basis=f"Choked flow through the 1 inch vent, {v_line * 1000:.0f} L, {rho_gas(44e5) * v_line:.2f} kg to the mast")
    q_w = 1500 * 1.2 * OD[4] / 1000                    # N/m on the mast at 1.5 kPa
    h1 = (VENT_TOP - m["mast_step"]) / 1000
    sm = q_w * h1**2 / 2 / (math.pi / 32 * (OD[4]**4 - (OD[4] - 2 * 6.02) ** 4) / OD[4]) * 1000
    c.add("Vent mast bending stress in a storm", sm, 0.66 * 240, "MPa", basis=f"1.5 kPa wind, shape factor 1.2, {h1:.1f} m of 4 inch pipe above the 6 inch lower section")

    # ---------------------------------------------------------------- water
    rho, nu = 998.0, 1.0e-6
    q_rated = math.pi / 4 * 0.036**2 * 0.070 * 3 * 400 / 60 * 0.96
    q_use = W_WATER / rho
    out["water_pump_lpm"] = q_rated * 60000
    c.add("Water pump delivery against the highest demand", q_rated * rho, W_WATER * 1.05, "kg/s", "min", "Triplex, 36 mm plungers, 70 mm stroke, 400 rpm, 96 % volumetric")
    c.add("Water pump plunger speed", 2 * 0.070 * 400 / 60, 0.955, "m/s", basis="API 674 limit for this stroke")
    kw = q_rated * P_PUMP * BAR / 0.88 / 1000
    kw_max = q_rated * P_WPSV * BAR / 0.88 / 1000
    out["water_kw"] = kw
    c.add("Water pump shaft power at the relief setting", kw_max, 15.0, "kW", basis=f"{q_rated * 60000:.0f} L/min, 88 % with the gear; {kw:.1f} kW at 60 bar g; 15 kW motor")
    dps, vs = drop(legs("NW-202"), sch("NW-202"), q_rated, rho, nu, 2)
    c.add("Water pump suction velocity", vs, 0.9, "m/s", basis=f"NPS 2 Sch 10S at pump capacity, {dps / 1000:.1f} kPa drop")
    L_s = m["suction_m"]                               # tank to the farther pump
    h_acc = L_s * vs * 400 * 0.066 / (1.4 * G)
    npsh = (ATM - 7400) / (rho * G) + (m["water_min_z"] - m["pump_z"]) / 1000 - dps / (rho * G) - 0.6 - h_acc
    out["npsh"] = npsh
    c.add("Water pump suction head available", npsh, 3.5 + 0.9, "m", "min",
          f"Tank at low level {m['water_min_z'] - m['pump_z']:.0f} mm above the pump, water at 40 C, strainer 0.6 m, acceleration head {h_acc:.1f} m (Hydraulic Institute); pump needs 3.5 m plus 0.9 m margin", "assumed")
    p_eng = (p3 - ATM) / BAR + WATER_NOZZLE_DP
    dpw = drop(legs("NW-203"), sch("NW-203"), q_use, rho, nu)[0] + drop(legs("NW-204"), sch("NW-204"), q_use, rho, nu)[0]
    left = P_PUMP - p_eng - dpw / BAR - 1.0 - 0.4
    cvw = 1.156 * q_use * 3600 / math.sqrt(left)
    out["water_budget"] = dict(engine=p_eng, pipe=dpw / BAR, filter=1.0, meter=0.4, valve=left, cv=cvw)
    c.add("Pressure left for the water metering valve", left, 5.0, "bar", "min", f"60 bar g less {p_eng:.1f} at the engine, {dpw / BAR:.1f} pipe, 1.0 filter, 0.4 meter")
    c.add("Water metering valve opening at peak flow", cvw / 4.0 * 100, 80.0, "% of Cv 4", basis=f"IEC 60534: Cv {cvw:.2f}, no flashing (outlet far above vapour pressure)")
    a = psv_liquid(q_rated * 60000, 1.0, P_WPSV)
    c.add("Water relief valve orifice", ORIFICE["D"], a, "mm2", "min", "API 520 liquid, full pump flow at 75 bar g plus 10 %, D orifice")
    c.add("Break tank hold-up at full flow", m["water_tank_l"] / (W_WATER * 60), 5.0, "min", "min", f"{m['water_tank_l']:.0f} L between normal and low level")
    qloss = 2 * math.pi * 0.040 * 25 / math.log((48.3 / 2 + 25) / (48.3 / 2))
    c.add("Heat tracing on outdoor water pipe", 15.0, qloss * 1.2, "W/m", "min", "25 mm mineral wool, 5 C kept inside at -20 C, 20 % margin")

    # ---------------------------------------------------------------- engine oil
    q = OIL_LPM / 60000
    c.add("Oil tank retention", m["oil_tank_l"] / OIL_LPM, 5.0, "min", "min", f"{m['oil_tank_l']:.0f} L at normal level, {OIL_LPM:.0f} L/min")
    c.add("Drip pan under the oil module against the largest tank", m["oil_pan_l"], m["oil_tank_l"], "L", "min", "Pan floor area times rim height")
    for t, nm in ((T_SUPPLY, "running"), (20.0, "cold start at 20 C")):
        r, n = rho_oil(t), nu_oil(t) * 1e-6
        dp, v = drop(legs("EO-301"), sch("EO-301"), q, r, n, 2)
        strain = 3000 * max(1.0, (nu_oil(t) / 25) ** 0.8)
        p_in = ATM + r * G * (m["oil_min_z"] - 1250) / 1000 - dp - strain
        out[f"oil_inlet_{t:.0f}"] = p_in / 1000
        c.add(f"Pressure at the engine oil pump inlet, {nm}", p_in / 1000, 80.0, "kPa abs", "min",
              f"Low oil level {m['oil_min_z'] - 1250:.0f} mm above the nozzle, {dp / 1000:.1f} kPa in the pipe at {v:.2f} m/s, {strain / 1000:.1f} kPa duplex strainer, {nu_oil(t):.0f} mm2/s", "assumed")
    r = rho_oil(100)
    dt = OIL_HEAT * 1000 / (q * r * 2150)
    out["oil_dt"] = dt
    m_air = 3.4 * 1.06                                 # m3/s times density at 45 C
    c_o, c_a = q * r * 2.15, m_air * 1.007
    need = OIL_HEAT / (min(c_o, c_a) * (T_SCAV - 40))
    cr = min(c_o, c_a) / max(c_o, c_a)
    ua = m["core_area"] * 3.3 * m["core_t"] / 110        # 3.3 kW/K per m2 of face for a 110 mm bar and plate core at this air speed
    ntu = ua / min(c_o, c_a)
    eff = 1 - math.exp((math.exp(-cr * ntu**0.78) - 1) * ntu**0.22 / cr)
    out["cooler_kw"] = eff * min(c_o, c_a) * (T_SCAV - 40)
    c.add("Scavenge oil cooler capacity at 40 C ambient", out["cooler_kw"], OIL_HEAT * 1.1, "kW", "min",
          f"Crossflow NTU {ntu:.2f}, {m_air:.1f} kg/s air, {m['core_area']:.2f} m2 face, oil {T_SCAV:.0f} C in; effectiveness needed {need:.2f}, has {eff:.2f}", "assumed")
    dpsc, vsc = drop(legs("EO-302"), sch("EO-302"), 2.0 * q, r, nu_oil(100) * 1e-6, 2)
    c.add("Scavenge line pressure drop", dpsc / BAR + 0.8, 4.0, "bar", basis=f"Oil with an equal volume of air, {vsc:.1f} m/s, plus 0.8 bar for filter and cooler; engine scavenge pumps make 4 bar", source="assumed")

    # ---------------------------------------------------------------- auxiliary pump for the coast-down
    pj = GALLERY * (AUX_LPM / OIL_LPM) ** 2
    c.add("Oil pressure at the bearing jets on the auxiliary pump", pj, 0.7, "bar", "min", f"{AUX_LPM:.0f} L/min through the engine's own jets, which pass {OIL_LPM:.0f} L/min at {GALLERY:.0f} bar. Feeds bearings 1, 2, 4 and 5; the gear and generator have their own battery pump")
    dpa = drop(legs("EO-305"), sch("EO-305"), AUX_LPM / 60000, rho_oil(60), nu_oil(60) * 1e-6)[0] / BAR
    c.add("Auxiliary pump pressure needed", pj + dpa + 0.8, AUX_BAR, "bar", basis=f"Jets, {dpa:.2f} bar in its own pipe, 0.8 bar for the engine's oil filter, passages and the bypass check valve", source="assumed")
    c.add("Auxiliary scavenge flow against oil flow", AUX_SCAV / AUX_LPM, 2.0, "times", "min", "It must draw out the oil and as much air again, or the bearing chambers flood: without it 34 minutes would move twice the tank")
    kw_a = (AUX_LPM * AUX_BAR + AUX_SCAV * AUX_SCAV_BAR) / 600 / 0.55
    amps = AUX_KW * 1000 / 0.80 / 125
    out["aux"] = dict(kw=kw_a, amps=amps, ah=amps * COAST_MIN / 60, jet_bar=pj)
    c.add("Auxiliary oil pump shaft power", kw_a, AUX_KW, "kW", basis=f"{AUX_LPM:.0f} L/min at {AUX_BAR:.0f} bar and {AUX_SCAV:.0f} L/min at {AUX_SCAV_BAR:.1f} bar, 55 % efficiency; {amps:.0f} A at 125 V dc for up to {COAST_MIN:.0f} min")

    # ---------------------------------------------------------------- hydraulic start
    q = PUMP_CC * 1e-6 * PUMP_RPM / 60 * 0.97
    out["start_lpm"] = q * 60000
    r, n = rho_oil(40), 25e-6
    dps, vs = drop(legs("HS-401"), sch("HS-401"), q, r, n, 1.5)
    dpr, vr = drop(legs("HS-402"), sch("HS-402"), q, r, n, 2)
    v1_40 = q / (math.pi / 4 * bore(1, "40") ** 2)
    dps += 1.2 * BAR                                   # pressure filter
    dpr += 0.6 * BAR + 0.5 * BAR                       # return filter and cooler
    v15 = q / (math.pi / 4 * bore(1.5, "40") ** 2)
    dp_m = P_START * BAR - dps - dpr
    kw_h = dp_m * q / 1000
    kw_s = kw_h * 0.90 * 0.97
    kw_e = P_START * BAR * q / 0.905 / 1000
    out["start_motor_kw"] = kw_e
    kw_p = drag_nm(N_PURGE * W100) * N_PURGE * W100 / 1000
    air = crank_air(b, kw_p)
    t_purge = PURGE * V_EXHAUST / (air / 1.2)
    s = start_sequence(kw_s, kw_e, t_purge)
    out.update(start=dict(lpm=q * 60000, supply_drop=dps / BAR, return_drop=dpr / BAR, motor_dp=dp_m / BAR, hydraulic_kw=kw_h, rotor_kw=kw_s, purge_kw=kw_p, purge_air=air, t_purge=t_purge, t_purge_speed=s["t_purge_speed"], t_light=s["light"], t50=s["t50"],
                          rms_kw=s["rms"], heat_kj=s["heat"], v_line=vs, v_return=vr, v_nozzle=v1_40, v_return_nozzle=v15, hist=s["hist"][::50]))
    c.add("Exhaust swept before light-off", t_purge * air / 1.2 / V_EXHAUST, 3.0, "volume changes", "min", f"{V_EXHAUST:.0f} m3 of duct and stack, {air:.1f} kg/s of air while cranking at {N_PURGE * 100:.0f} % with {kw_p:.0f} kW, held for {t_purge:.0f} s", "assumed")
    c.add("Light-off to self-sustaining speed (7,230 rpm), time in the hot range", s["t50"] - s["light"], 90.0, "s",
          basis=f"Rotor integration with the measured {J_HP:.0f} kg m2 and {kw_s:.0f} kW at the rotor. Too slow a run through this range overheats the turbine. This replaces the 60 s from rest, which was only our own target", source="assumed")
    c.add("Whole start without a break: spin up, purge, light, accelerate", s["t50"] / 60, 10.0, "min", basis=f"{s['t_purge_speed']:.0f} s to purge speed, {t_purge:.0f} s purge, {s['t50'] - s['light']:.0f} s from light-off. The pump, motor and starter are specified for a ten minute wash crank")
    c.add("Start pump motor, effective load over a start", s["rms"], START_KW, "kW", basis="Root mean square of the pump power. The motor is rated for continuous duty, so starts may follow each other")
    c.add("Start pump shaft power", kw_e, START_KW, "kW", basis=f"{q * 60000:.0f} L/min at {P_START:.0f} bar g, 90.5 % pump efficiency, 90 kW motor; reached while accelerating")
    c.add("Start oil temperature rise, three starts in a row without the cooler", 3 * s["heat"] / (m["start_tank_l"] / 1000 * r * 1.95), 25.0, "K", basis=f"{s['heat'] / 1000:.1f} MJ of losses in each start into {m['start_tank_l']:.0f} L")
    c.add("Hydraulic start pressure against the Class 600 nozzle rating", P_SPSV, rating("A106B", 600, 60), "bar g", basis="Relief setting against ASME B16.5 group 1.1 at 60 C")
    c.add("Start supply velocity in the 1.5 inch line", vs, 7.6, "m/s", basis=f"{dps / BAR:.1f} bar with filter; the 1 inch nozzle ENG-N5 itself sees {v1_40:.1f} m/s")
    c.add("Start return velocity in the 2 inch line", vr, 4.6, "m/s", basis=f"{dpr / BAR:.1f} bar with filter and cooler; the 1.5 inch nozzle ENG-N6 sees {v15:.1f} m/s")
    a = psv_liquid(q * 60000, r / 1000, P_SPSV, over=0.10, back=5)
    c.add("Start relief valve flow area", 250.0, a, "mm2", "min", "API 520 liquid, full pump flow; size 25 cartridge relief valve")
    crank = 25.0
    heat = (P_START * BAR * (crank / 50) * q / 0.905 - crank * 1000) / 1000
    c.add("Start oil temperature rise in a 10 minute wash crank", heat * 600 / (m["start_tank_l"] / 1000 * r * 1.95) - 12 * 600 / (m["start_tank_l"] / 1000 * r * 1.95), 25.0, "K",
          basis=f"{heat:.0f} kW lost at half flow, 12 kW cooler, {m['start_tank_l']:.0f} L of oil")
    c.add("Start pump suction velocity", q / (math.pi / 4 * bore(4, "40") ** 2), 1.2, "m/s", basis="NPS 4 from the overhead tank, flooded")

    # ---------------------------------------------------------------- CO2
    g = co2()
    out["co2"] = g
    c.add("CO2 main bank", m["co2_main"] * 45.0, g["main"], "kg", "min", f"NFPA 12: 1.01 kg/m3 x 30 m3 at 34 %, x {g['material']:.2f} for natural gas (37 %), x {g['hot']:.2f} for a 150 C compartment", "assumed")
    c.add("CO2 extended bank", m["co2_ext"] * 45.0, g["extended"], "kg", "min", f"Holds 30 % for 20 minutes against {g['rate'] * 60:.1f} kg/min leaking through 0.045 m2 of gaps (NFPA 12 annex E method)", "assumed")

    # ---------------------------------------------------------------- pipe walls and flanges, every line
    worst, rows = None, []
    for no, (nps, sc, cls, mat, service, flow, pd, td, *_r) in LINES.items():
        t = WALL[sc].get(nps, WALL["40"].get(nps))
        need = wall_needed(nps, pd, mat)
        rate = rating(mat, cls, td)
        rows.append((no, nps, sc, t, need, pd, rate))
        c.add(f"Wall thickness, {no}", t, need, "mm", "min", f"ASME B31.3 304.1.2, NPS {nps:g} Sch {sc} {mat}, {pd:g} bar g at {td:g} C, with 12.5 % mill tolerance{' and 1 mm corrosion' if mat == 'A106B' else ''}")
    out["walls"] = rows
    c.add("Highest design pressure as a share of the flange rating", max(100 * r[5] / r[6] for r in rows if not r[0].startswith("CD")), 100.0, "%", basis="ASME B16.5 class rating at design temperature, all flanged lines")

    # ---------------------------------------------------------------- velocity and pressure drop, every flowing line
    g38, g44 = rho_gas(39e5), rho_gas(45e5)
    q_oil, q_st, q_w1 = OIL_LPM / 60000, PUMP_CC * 1e-6 * PUMP_RPM / 60 * 0.97, W_WATER / rho
    duty = {"FG-101": (W_FUEL / g44, g44, mu / g44), "FG-102": (W_FUEL / g44, g44, mu / g44), "FG-103": (W_FUEL / g38, g38, mu / g38), "FG-104": (W_FUEL / g38, g38, mu / g38),
            "NW-201": (1.4e-3, rho, nu), "NW-202": (q_rated, rho, nu), "NW-203": (q_w1, rho, nu), "NW-204": (q_w1, rho, nu), "NW-205": (q_rated, rho, nu),
            "EO-301": (q_oil, rho_oil(80), nu_oil(80) * 1e-6), "EO-302": (2 * q_oil, rho_oil(100), nu_oil(100) * 1e-6), "HS-401": (q_st, rho_oil(40), 25e-6), "HS-402": (q_st, rho_oil(40), 25e-6),
            "HS-403": (q_st, rho_oil(40), 25e-6), "EO-305": (AUX_LPM / 60000, rho_oil(60), nu_oil(60) * 1e-6)}
    out["line_drops"] = {}
    for no, (qv, r, n) in duty.items():
        dp, v = drop(legs(no), sch(no), qv, r, n, LINES[no][0])
        out["line_drops"][no] = dict(velocity=round(v, 2), drop_kpa=round(dp / 1000, 1), length_m=round(sum(g["length"] for g in legs(no)) / 1000, 1))
    small = {k: v for k, v in out["line_drops"].items() if k.startswith(("NW", "EO"))}
    k = max(small, key=lambda q: small[q]["velocity"])
    c.add("Highest velocity in a water or engine oil pipe", small[k]["velocity"], 4.6, "m/s", basis=f"{k}; every flowing line is listed with its drop in build/modules/sizing.json")
    c.add("Longest pipe run between supports, 1.5 inch", m["span_m"], 2.7, "m", basis="MSS SP-58 table 4, liquid filled; HS-401 over the start motor")

    # ---------------------------------------------------------------- engine removal
    c.add("Nearest part that stays, to the engine removal path", m["exit_gap"], 5.0, "mm", "min", f"Measured on the model: {m['exit_nearest'].lower()} to layout.ENGINE_EXIT")
    c.note(f"To clear the path for an engine change: open {m['exit_joints']} flange joints ({m['exit_studs']} stud bolts), six at the engine and six at the edge of the path, and take out {m['exit_floor_bolts']} floor bolts.")

    # ---------------------------------------------------------------- hoses and lifting
    live = min(m["hoses"].values())
    travel = 0.010
    need = math.sqrt(6 * 0.36 * travel + travel**2) * 1000
    c.add("Shortest hose, free length", live, need, "mm", "min", "10 mm sideways engine movement, 360 mm flexing radius, L2 = 6RT + T2", "published")
    for k, w in m["module_kg"].items():
        per = w * G * 2.0 / 2 / math.cos(math.radians(30))     # two of four slings carry it, dynamic factor 2
        tear = per / (2 * 20 * 34)
        c.add(f"Lifting lug tear-out, {k}", tear, 0.4 * 250, "MPa", basis=f"{w:.0f} kg, factor 2, two of four slings at 30 degrees, 20 mm plate")
        # seismic or wind sliding and uplift on the anchors
        h = 0.5 * w * G
        ex = 6
        c.add(f"Anchor shear, {k}", h / ex / 245, 0.4 * 720 * 0.75, "MPa", basis="0.5 g sideways, six M20 studs, friction ignored")
    for t in ASSUMED:
        c.note(t)
    c.save()
    (kit.BUILD / "modules").mkdir(parents=True, exist_ok=True)
    (kit.BUILD / "modules" / "sizing.json").write_text(json.dumps(out, indent=1, default=float), encoding="utf-8")
    keys = ("tag", "what", "rated_kw", "running_kw", "count", "note")
    (kit.BUILD / "modules" / "loads.json").write_text(json.dumps([dict(zip(keys, q)) for q in LOADS], indent=1), encoding="utf-8")
    return out


if __name__ == "__main__":
    print(json.dumps(run(json.loads((kit.BUILD / "modules" / "model.json").read_text(encoding="utf-8"))), indent=1, default=float)[:6000])
