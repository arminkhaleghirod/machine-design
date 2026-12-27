"""Electrical design: currents, faults, bus and cable ratings, neutral earthing, surge protection, auxiliary loads and battery.

  python -m genset.calc.electrical        prints the design and records every check in build/checks/electrical.json

Sizes the parts modules draw from are the constants below. Everything else is worked out from build/basis.json.
"""
from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np

from ..checks import Checks

ROOT = Path(__file__).resolve().parents[2]
B = json.loads((ROOT / "build" / "basis.json").read_text(encoding="utf-8"))
G = B["generator"]
MEAS = ROOT / "cache" / "electrical_lengths.json"          # cable lengths and longest tray span measured in the CAD model by parts/electrical.py
CLEAR = ROOT / "cache" / "electrical_clearances.json"      # distances measured in the CAD model by parts/electrical.py

HZ, W = 60.0, 2 * math.pi * 60
KV = G["kv"]
VLL, VLN = KV * 1000, KV * 1000 / math.sqrt(3)

# ---------------------------------------------------------------- chosen equipment (single source for calc, model and drawing)
BAR = dict(w=100.0, t=10.0, pitch=450.0)                    # line and neutral bus in the cubicle, one bar per phase
BUS_A = 2000.0                                              # rating of switchgear, breaker and bus
KA = 31.5                                                   # short circuit rating, symmetrical kA
CABLE = dict(size="750 kcmil", area=380.0, dc=24.6, ins=5.59, od=46.0, n=2, bend=560.0, length=9.6)   # per phase, single core 15 kV
AUXC = dict(size="1/0 AWG", area=53.5, dc=9.4, ins=5.59, od=28.0, n=1, bend=340.0, length=7.5)
NGT = dict(kva=50.0, v2=240.0, amps=10.0, seconds=60.0)
SURGE = dict(uf=0.25, rating=18.0, mcov=15.3, discharge=43.0)
XFMR = dict(kva=500.0, z=5.75, xr=5.0, oil_l=720.0, fuse=40)
AIR_PP, AIR_PG = 195.0, 130.0                               # mm, NEC Table 495.24 (490.24 before 2023): 13.8 kV, 95 kV BIL, inside an enclosure
CELLS, AH = 60, 300.0
# Machine data the generator maker has not confirmed yet
XD1, X2, TD2, TD1, TA = 0.25, 0.18, 0.035, 0.70, 0.20
XDPP_MIN = 0.16                                             # specified minimum, gives the highest fault current
GRID = dict(mva=30.0, z=0.09, tol=0.075, fault_mva=5000.0, xr=25.0)      # step-up transformer and utility, by others

# ---------------------------------------------------------------- 480 V loads: tag, name, kW each, how many, kind, where, states
#  states: share of the load that is on when (running, starting, standing by hot)
#  Motor sizes as drawn by the oil system, enclosure, gearbox and generator designers; fuel, water, oil and start modules from build/modules/loads.json.
LOADS = [
    ("P-102", "Standby oil pump", 18.5, 1, "motor", "Oil module", (0, 1, 1)),
    ("P-401", "Hydraulic start pump", 90.0, 1, "soft", "Start module", (0, 1, 0)),
    ("P-A/B", "NOx water pump", 15.0, 2, "motor", "Water module", (0.5, 0, 0)),
    ("K-301", "Oil cooler fan", 15.0, 2, "motor", "Oil cooler", (1, 0.5, 0)),
    ("K-401", "Enclosure extract fan", 5.5, 2, "motor", "Enclosure", (0.5, 0.5, 0.5)),
    ("K-403", "Booster fan", 7.5, 3, "drive", "Driven room roof", (1, 1, 0)),
    ("K-402", "Gearbox end fan", 0.55, 1, "motor", "Enclosure", (1, 1, 1)),
    ("M-601", "Gearbox barring motor", 7.5, 1, "motor", "Gearbox", (0, 0, 1)),
    ("P-105", "Jacking oil pump", 5.5, 1, "motor", "Oil module", (0, 0, 1)),
    ("K-101", "Oil mist fan", 1.1, 1, "motor", "Oil tank", (1, 1, 1)),
    ("H-101", "Oil tank heaters", 12.0, 1, "heater", "Oil tank", (0, 0, 1)),
    ("EH-301", "Engine oil heaters and cooler fans", 8.4, 1, "heater", "Start module", (0.29, 0.29, 0.60)),        # heaters 3 and 2, fans 2 x 1.5 and 0.37
    ("EH-201", "Water tank heater and tracing", 3.6, 1, "heater", "Water module", (0, 0, 1)),
    ("H-601", "Generator space heaters", 2.0, 1, "heater", "Generator", (0, 0, 1)),
    ("AC-1/2", "House air conditioners", 6.0, 2, "feeder", "Control house", (1, 1, 1)),
    ("LT-1", "Lighting and small power", 5.0, 1, "feeder", "Site", (1, 1, 1)),
    ("BC-1", "Battery charger", 9.5, 1, "feeder", "Control house", (1, 1, 1)),
    ("UPS-1", "Uninterruptible supply", 4.0, 1, "feeder", "Control house", (1, 1, 1)),
]
WIRE = {"P-102": "3/C 8 AWG", "P-401": "3/C 2/0", "P-A/B": "3/C 8", "K-301": "3/C 8", "K-401": "3/C 12", "K-403": "3/C 12", "K-402": "3/C 12", "M-601": "3/C 10", "P-105": "3/C 12", "K-101": "3/C 12", "H-101": "3/C 10", "EH-301": "3/C 12",
        "EH-201": "3/C 12", "H-601": "3/C 12", "AC-1/2": "3/C 10", "LT-1": "3/C 8", "BC-1": "3/C 8", "UPS-1": "3/C 10"}
#  First estimates from the design brief. Kept because transformer, main bus and incoming cables were chosen on them.
FIRST = [
    ("P-102", "Standby oil pump", 22.0, 1, "motor", "", (0, 1, 1)), ("K-301", "Oil cooler fan", 11.0, 3, "motor", "", (1, 0.34, 0)), ("K-401", "Enclosure fan", 18.0, 2, "motor", "", (1, 1, 0.5)),
    ("P-201", "NOx water pump", 15.0, 1, "motor", "", (1, 0, 0)), ("P-401", "Hydraulic start pump", 160.0, 1, "soft", "", (0, 1, 0)), ("H-301", "Engine oil heater", 6.0, 1, "heater", "", (0, 0, 1)),
    ("H-101", "Oil tank heaters", 18.0, 1, "heater", "", (0, 0, 1)), ("K-101", "Oil mist fan", 2.0, 1, "motor", "", (1, 1, 1)), ("H-601", "Generator space heaters", 3.0, 1, "heater", "", (0, 0, 1)),
    *LOADS[-4:]]
EFF = {"drive": 0.87, "motor": 0.915, "soft": 0.95, "heater": 1.0, "feeder": 1.0}
PF = {"drive": 0.95, "motor": 0.84, "soft": 0.88, "heater": 1.0, "feeder": 0.90}

# cable schedule for the trays: route, tray, service, make-up, outside diameter mm
TRAY_CABLES = [
    ("west", "power", "Hydraulic start pump", "3/C 2/0 AWG", 36.0, "engine_oil"),
    ("west", "power", "Emergency oil pump, 125 V DC", "2/C 1/0 AWG", 31.0, "lube"), ("west", "power", "Standby oil pump", "3/C 8 AWG", 18.0, "lube"),
    ("west", "power", "Oil tank heaters", "3/C 10 AWG", 15.0, "lube"), ("west", "power", "Exciter field", "2/C 4 AWG", 20.0, "exciter"),
    ("west", "power", "Generator space heaters", "3/C 12 AWG", 12.5, "exciter"), ("west", "power", "Oil mist fan", "3/C 12 AWG", 12.5, "lube"),
    ("west", "power", "Jacking oil pump", "3/C 12 AWG", 12.5, "lube"),
    ("west", "power", "Engine oil heaters and cooler fans", "3/C 12 AWG", 12.5, "engine_oil"),
    ("west", "power", "Auxiliary engine oil pump P-303, 125 V DC", "2/C 8 AWG", 16.0, "engine_oil"),
    ("west", "power", "Booster fan A, screened for its drive", "3/C 12 AWG", 15.0, "booster"), ("west", "power", "Booster fan B, screened for its drive", "3/C 12 AWG", 15.0, "booster"),
    ("west", "power", "Booster fan C, screened for its drive", "3/C 12 AWG", 15.0, "booster"),
    ("west", "control", "Generator temperatures and vibration", "16 pair 18 AWG", 24.0, "exciter"), ("west", "control", "Generator temperatures and vibration", "16 pair 18 AWG", 24.0, "exciter"),
    ("west", "control", "Oil system instruments", "16 pair 18 AWG", 24.0, "lube"), ("west", "control", "Oil system valves", "19/C 14 AWG", 21.0, "lube"),
    ("west", "control", "Start module instruments", "16 pair 18 AWG", 24.0, "engine_oil"), ("west", "control", "Start module valves", "19/C 14 AWG", 21.0, "engine_oil"),
    ("east", "power", "Oil cooler fan A", "3/C 8 AWG", 18.0, "cooler"), ("east", "power", "Oil cooler fan B", "3/C 8 AWG", 18.0, "cooler"),
    ("east", "power", "Enclosure extract fan A", "3/C 12 AWG", 12.5, "base"),
    ("east", "power", "Enclosure extract fan B", "3/C 12 AWG", 12.5, "base"), ("east", "power", "Gearbox barring motor", "3/C 10 AWG", 15.0, "base"),
    ("east", "power", "Gearbox end fan", "3/C 12 AWG", 12.5, "base"), ("east", "power", "NOx water pump A", "3/C 8 AWG", 18.0, "water"),
    ("east", "power", "NOx water pump B", "3/C 8 AWG", 18.0, "water"), ("east", "power", "Water tank heater and tracing", "3/C 12 AWG", 12.5, "water"),
    ("east", "power", "Gas metering valve FCV-106, 24 V DC", "2/C 4 AWG", 20.0, "fuel"), ("east", "power", "Water metering valve FCV-208, 24 V DC", "2/C 4 AWG", 20.0, "water"),
    ("east", "control", "Engine and gearbox instruments", "24 pair 18 AWG", 28.0, "base"), ("east", "control", "Engine and gearbox instruments", "24 pair 18 AWG", 28.0, "base"),
    ("east", "control", "Cooler instruments", "8 pair 18 AWG", 18.0, "cooler"), ("east", "control", "Fire and gas, CO2 release", "12/C 14 AWG fire rated", 20.0, "co2"),
    ("east", "control", "Water module instruments", "16 pair 18 AWG", 24.0, "water"), ("east", "control", "Fuel module instruments", "16 pair 18 AWG", 24.0, "fuel"),
    ("east", "control", "Fuel valves", "19/C 14 AWG", 21.0, "fuel"), ("east", "control", "Gas shut-off valve XV-110", "7/C 14 AWG", 14.0, "xv110"),
]

PROTECTION = [
    ("87G", "Generator differential", "Line and neutral side current transformers"), ("64G", "Stator earth fault, 95 %", "Voltage across the neutral resistor (59N)"),
    ("27TN", "Stator earth fault, last 5 % at the neutral", "Third harmonic voltage at the neutral resistor"), ("64F", "Rotor earth fault", "Slip ring free telemetry on the exciter"),
    ("51V", "Voltage restrained overcurrent, backs up the grid protection", "Neutral side current transformers"), ("46", "Unbalanced load, negative sequence", "Same"),
    ("40", "Loss of field", "Line side current and voltage"), ("32", "Reverse power, stops the grid driving the turbine", "Line side current and voltage"),
    ("24", "Overfluxing, volts per hertz", "Line side voltage"), ("27 / 59", "Under and over voltage", "Line side voltage"), ("81", "Under and over frequency", "Line side voltage"),
    ("49", "Stator temperature", "Resistance thermometers in the slots"), ("50/27", "Accidental energising at standstill", "Current with no voltage"),
    ("50BF", "Breaker failure", "Current after a trip order"), ("60", "Voltage transformer fuse failure", "Compares two windings"),
    ("25 / 25A", "Synchronism check and automatic synchroniser", "Voltage either side of breaker 52G"), ("86G", "Lockout, trips 52G, field and fuel together", "Hand reset"),
    ("50 / 51", "Feeder overcurrent, breaker 52F", "Feeder current transformers"), ("59N", "Earth fault on the 13.8 kV bus", "Bus voltage transformers"),
    ("27 / 59 / 81", "Separation from a disturbed grid", "Bus voltage transformers"), ("26, 63, 71", "Auxiliary transformer oil temperature, pressure and level", "On the tank"),
]


# ================================================================ generator and faults
def currents():
    rated = G["amps"]
    return dict(rated=rated, top=rated / 0.95, sets=G["mva"])


def generator_fault(xdpp=XDPP_MIN):
    """Terminal short circuit from rated load, as a function of time. IEEE C37.013 / IEC 62271-37-013 method."""
    i = complex(G["pf"], -math.sqrt(1 - G["pf"] ** 2))
    e = abs(1 + 1j * xdpp * i)                                      # voltage behind the subtransient reactance at rated load
    base = G["amps"]
    ac = lambda t: base * e * ((1 / xdpp - 1 / XD1) * math.exp(-t / TD2) + (1 / XD1 - 1 / G["xd"]) * math.exp(-t / TD1) + 1 / G["xd"])
    dc = lambda t: math.sqrt(2) * base * e / xdpp * math.exp(-t / TA)
    t_part = 0.5 / HZ + 0.045                                       # half a cycle of relay plus opening time
    peak = max(math.sqrt(2) * ac(t) * -math.cos(W * t) + dc(t) for t in np.linspace(0.004, 0.012, 200))
    return dict(e=e, sym=ac(0), peak=peak, t_part=t_part, ac=ac(t_part), dc=dc(t_part), asym=dc(t_part) / (math.sqrt(2) * ac(t_part)))


def grid_fault():
    ib = GRID["mva"] * 1e6 / (math.sqrt(3) * VLL)
    x = GRID["z"] * (1 - GRID["tol"]) + GRID["mva"] / GRID["fault_mva"]
    sym = 1.05 * ib / x
    tau = GRID["xr"] / W
    t = 0.5 / HZ + 0.045
    return dict(sym=sym, peak=math.sqrt(2) * sym * (1 + math.exp(-math.pi / GRID["xr"])), dc_pct=100 * math.exp(-t / tau), asym=sym * math.sqrt(1 + 2 * math.exp(-2 * t / tau)))


# ================================================================ bus bars
def bar_temperature(amps, w=BAR["w"], t=BAR["t"], air=55.0, emiss=0.30, k_ac=1.12):
    """Steady temperature of a flat horizontal copper bar: losses against natural convection and radiation."""
    a = w * t * 1e-6
    hot = air + 20
    for _ in range(80):
        r = 1.7241e-8 * (1 + 0.00393 * (hot - 20)) / a * k_ac
        film, dT = (hot + air) / 2 + 273.15, max(hot - air, 0.1)
        nu, k = 1.6e-5 * (film / 300) ** 1.75, 0.0263 * (film / 300) ** 0.82
        L = w / 1000 / 2
        ra = 9.81 / film * dT * L**3 / nu**2 * 0.71
        h = k / L * ra**0.25
        conv = (0.54 * h + 0.27 * h) * w / 1000 + 2 * 1.42 * (dT / (t / 1000)) ** 0.25 * t / 1000
        rad = emiss * 5.67e-8 * ((hot + 273.15) ** 4 - (air + 273.15) ** 4) / dT * 2 * (w + t) / 1000
        hot = 0.5 * hot + 0.5 * (air + amps**2 * r / (conv + rad))
    return hot


def bar_forces(peak, spacing=BAR["pitch"], span=720.0):
    """Middle bar in a three phase fault, IEC 60865-1: load per metre, bar bending stress and load on each support."""
    f = 2e-7 * math.sqrt(3) / 2 * peak**2 / (spacing / 1000)         # N/m
    m = f * (span / 1000) ** 2 / 8
    z = BAR["t"] * BAR["w"] ** 2 / 6                                 # bends about its strong axis: bars lie flat, phases side by side
    return dict(per_m=f, stress=m * 1000 / z, support=f * span / 1000 * 1.1)


# ================================================================ cables, IEC 60287 in free air
def cable_ampacity(c=CABLE, air=40.0, hot=90.0):
    """Three touching single core cables in trefoil on a ladder tray in free air, screens bonded at one end."""
    dc, od, ins = c["dc"], c["od"], c["ins"] + 0.76 + 1.02            # insulation with its two semiconducting layers
    r0 = 1.02 * 1.7241e-8 * (1 + 0.00393 * (hot - 20)) / (c["area"] * 1e-6)
    x4 = (8 * math.pi * HZ * 1e-7 / r0) ** 2
    f = x4 / (192 + 0.8 * x4)
    yp = f * (dc / od) ** 2 * (0.312 * (dc / od) ** 2 + 1.18 / (f + 0.27))
    r = r0 * (1 + f + yp)
    cap = 2 * math.pi * 8.854e-12 * 3.0 / math.log((dc / 2 + 0.76 + c["ins"]) / (dc / 2 + 0.76))
    wd = W * cap * VLN**2 * 0.02
    t1 = 5.0 / (2 * math.pi) * math.log(1 + 2 * ins / dc)
    screen = dc + 2 * ins + 0.5
    t3 = 5.0 / (2 * math.pi) * math.log(od / screen)
    h = 0.96 / (od / 1000) ** 0.20 + 1.25                             # IEC 60287-2-1, three cables in trefoil
    ds = 35.0
    for _ in range(60):
        t4 = 1 / (math.pi * od / 1000 * h * ds**0.25)
        i = math.sqrt((hot - air - wd * (0.5 * t1 + t3 + t4)) / (r * (t1 + t3 + t4)))
        ds = (i * i * r + wd) * t4
    x = W * 2e-7 * (math.log(2 * od / dc) + 0.25)
    return dict(amps=i, r=r, x=x, cap=cap, screen_v=W * 2e-7 * math.log(2 * od / screen))


def volt_drop(i, cab, length, n, pf=0.85):
    s = math.sqrt(1 - pf**2)
    return 100 * i / n * (cab["r"] * pf + cab["x"] * s) * length / VLN


# ================================================================ neutral earthing and surge protection
def stator_capacitance():
    """One phase to earth. Bars fill the slots, so it is a flat capacitor: slot wall area over the main insulation."""
    wall, eps = 3.2, 4.2                                             # mm of epoxy mica for 13.8 kV, permittivity
    bar_h = (G["slot_h"] - 10 - 6) / 2
    contact = 4 * bar_h + G["slot_w"]
    return 8.854e-12 * eps * G["core"] / 1000 * contact / wall * G["slots"] / 3


def earthing(cab):
    c = dict(stator=stator_capacitance(), surge=SURGE["uf"] * 1e-6, cables=CABLE["n"] * CABLE["length"] * cab["cap"] + AUXC["length"] * cab["cap"] * 0.55, transformer=12e-9)
    total = sum(c.values())
    ic = 3 * W * total * VLN
    ratio = VLL / NGT["v2"]
    r1 = VLN / NGT["amps"]
    v2 = VLN / ratio
    i2 = NGT["amps"] * ratio
    kw = v2 * i2 / 1000
    j = 2.0 * kw / NGT["kva"]                                        # A/mm2 during the fault for a winding that runs at 2 A/mm2
    heat = 2.2e-8 * (j * 1e6) ** 2 / (385 * 8900) * NGT["seconds"]
    return dict(parts=c, c=total, i_cap=ic, r_primary=r1, r_secondary=r1 / ratio**2, v2=v2, i2=i2, kw=kw, total=math.hypot(NGT["amps"], ic), winding_rise=heat,
                energy=kw * NGT["seconds"] / 1000, grid_kg=kw * 1000 * NGT["seconds"] / (500 * 600))


def surge():
    """IEEE C62.21 / C57.65: withstand of a multi-turn machine winding against what the arrester lets through."""
    withstand = 1.25 * math.sqrt(2) * (2 * KV + 1)
    return dict(withstand=withstand, margin=100 * (withstand / SURGE["discharge"] - 1), kvar=W * SURGE["uf"] * 1e-6 * VLN**2 / 1000)


# ================================================================ 480 V system
def load_table(loads=None):
    rows = []
    for tag, name, kw, n, kind, where, st in loads or LOADS:
        pin = kw / EFF[kind]
        rows.append(dict(tag=tag, name=name, kw=kw, n=n, kind=kind, where=where, input=pin, kva=pin / PF[kind], amps=pin / PF[kind] / (math.sqrt(3) * 0.48), states=st))
    return rows


def demand(loads=None):
    """kW and kVA in each state: running at full output, the start minute, and standing by hot."""
    out = {}
    for k, state in enumerate(("running", "starting", "standby")):
        p = sum(r["input"] * r["n"] * r["states"][k] for r in load_table(loads))
        q = sum(r["input"] * r["n"] * r["states"][k] * math.tan(math.acos(PF[r["kind"]])) for r in load_table(loads))
        out[state] = dict(kw=p, kva=math.hypot(p, q))
    return out


def lv(loads=None):
    d = demand(loads)
    fla = XFMR["kva"] / (math.sqrt(3) * 0.48)
    z = XFMR["z"] / 100
    r = z / math.sqrt(1 + XFMR["xr"] ** 2)
    x = r * XFMR["xr"]
    big = next(l for l in load_table(loads) if l["kind"] == "soft")
    base = d["starting"]["kva"] - big["kva"]
    i_start, pf = 3.0 * big["amps"], 0.35
    rest = base / (math.sqrt(3) * 0.48)
    ir = (i_start * pf + rest * 0.88) / fla
    ix = (i_start * math.sin(math.acos(pf)) + rest * 0.475) / fla
    dip = 100 * (ir * r + ix * x)
    motors = sum(l["amps"] * l["n"] for l in load_table(loads) if l["kind"] in ("motor", "soft"))
    return dict(fla=fla, dip=dip, isc=fla / z + 4 * motors, i_start=i_start, hv_amps=XFMR["kva"] / (math.sqrt(3) * KV), fuse_ratio=XFMR["fuse"] / (XFMR["kva"] / (math.sqrt(3) * KV)))


# ================================================================ motor circuits
LV_Z = {"12": (6.50, 0.223), "10": (4.07, 0.207), "8": (2.55, 0.213), "6": (1.61, 0.210), "2/0": (0.317, 0.177), "1/0": (0.400, 0.180)}      # ohm/km at 75 C, NEC chapter 9 tables 8 and 9
FIELD = 8.0                                                 # metres from the drop rack on to the motor, allowed for


def measured():
    return json.loads(MEAS.read_text(encoding="utf-8")) if MEAS.exists() else {}


def circuits():
    """Length and voltage drop of each 480 V circuit in the trays: at full load, and while its motor starts."""
    runs, out = measured(), []
    for route, kind, use, make, od, to in TRAY_CABLES:
        load = next((l for l in load_table() if use.startswith(l["name"])), None)
        if kind != "power" or use not in runs or load is None:
            continue
        (r, x), m = LV_Z[make.split()[1]], max(runs[use]) + FIELD
        drop = lambda amps, pf: 100 * math.sqrt(3) * amps * m / 1000 * (r * pf + x * math.sqrt(1 - pf * pf)) / 480
        times, pf0 = {"motor": (6.5, 0.40), "soft": (3.0, 0.35), "drive": (1.1, 0.95), "heater": (1.0, 1.0)}[load["kind"]]
        out.append(dict(name=use, to=to, make=make, m=m, run=drop(load["amps"], PF[load["kind"]]), start=drop(times * load["amps"], pf0)))
    return out


# ================================================================ coast-down and battery
def coast_down(stop=0.01):
    """Time for the shaft line to stop after a trip, from the stored energy and the losses at speed."""
    e0 = B["overspeed"]["energy"] * 1e6
    lat, gl, gg = B["lateral"], B["gear"]["losses"], G["loss"]
    brg = 2 * sum(lat[k]["bearing"]["loss"] for k in ("generator", "pinion", "wheel")) + gl["oil"]
    wind = gg["windage"] + gg["fans"] + gl["windage"] + 0.012 * 25000 * 0.5     # engine rotor pumping air, half the load rejection allowance
    w, t, dt = 1.0, 0.0, 0.5
    w0 = 2 * e0                                                      # J at unit speed squared
    while w > stop and t < 7200:
        p = (brg * w**1.6 + wind * w**3) * 1000
        w -= p / (w0 * w) * dt
        t += dt
    flow = 2 * sum(lat[k]["bearing"]["oil_lpm"] for k in ("generator", "pinion", "wheel"))
    return dict(minutes=t / 60, bearing_kw=brg, windage_kw=wind, oil_lpm=flow)


DC_PUMP = dict(motor=4.0, minutes=60.0)
DC_LOADS = [  # name, amps, from minute, to minute
    ("Emergency oil pump starting, twice running current", 2 * 4000 / 0.85 / 125, 0, 1), ("Emergency oil pump", 4000 / 0.85 / 125, 1, 60),
    ("Breaker trips and lockout relays", 30.0, 0, 1), ("Auxiliary engine oil pump P-303 starting", 22.0, 0, 1), ("Auxiliary engine oil pump P-303", 11.0, 1, 34), ("Both metering valves at full stroke, solenoids and release heads, through the 24 V converters", (2 * 600 + 7 * 30 + 2 * 50) / 0.90 / 125, 0, 1), ("Turbine control, valves and protection relays", 14.0, 0, 120),
    ("Uninterruptible supply inverter", 18.0, 0, 120), ("Fire and gas panel, emergency lights", 6.0, 0, 480)]


def k_factor(minutes):
    """Rated ampere-hours needed per ampere for a discharge of this length to 1.75 V a cell, tubular gel cell at 25 C."""
    t = [1, 30, 60, 180, 300, 480, 600]
    f = [0.0175, 0.36, 0.52, 0.76, 0.86, 0.96, 1.0]                  # share of the ten hour capacity delivered
    return minutes / 60 / float(np.interp(minutes, t, f))


def battery():
    """IEEE 485: worst section of the duty cycle, then temperature, design margin and ageing."""
    marks = sorted({0, *[m for _, _, a, b in DC_LOADS for m in (a, b)]})
    amps = [sum(i for _, i, a, b in DC_LOADS if a <= s < b) for s in marks[:-1]]
    need = []
    for n in range(1, len(amps) + 1):
        end = marks[n]
        need.append(sum((amps[k] - (amps[k - 1] if k else 0)) * k_factor(end - marks[k]) for k in range(n)))
    raw = max(need)
    used = sum(a * (marks[k + 1] - marks[k]) / 60 for k, a in enumerate(amps))
    return dict(marks=marks, amps=amps, raw=raw, need=raw * 1.11 * 1.10 * 1.25, used=used, charger=1.1 * used / 10 + 38.0)


# ================================================================ trays, supports, house, bund
def tray_split(route, w=457.0):
    """Width of the 457 mm tray given to power and to control cables, so that every cable has the same gap beside it.
    12 mm of the power side and 30 mm of the control side go to the rails, the divider and its foot."""
    od = [[c[4] for c in TRAY_CABLES if c[0] == route and c[1] == kind] for kind in ("power", "control")]
    gap = (w - 42.0 - sum(map(sum, od))) / (len(od[0]) + len(od[1]) + 2)
    if gap < 2.0:
        raise ValueError(f"{route} tray is full: {gap:.1f} mm between cables")
    return 12.0 + sum(od[0]) + gap * (len(od[0]) + 1), 30.0 + sum(od[1]) + gap * (len(od[1]) + 1)


def tray_fill():
    """NEC 392.22(A) for one 18 in ladder tray with a divider: each side gets its share by width.
    Power: 21 in2 for the whole width, column 1 of Table 392.22(A). Control: half of the inside section, 75 mm deep."""
    out = {}
    for route in ("west", "east"):
        for kind, wide in zip(("power", "control"), tray_split(route)):
            od = [c[4] for c in TRAY_CABLES if c[0] == route and c[1] == kind]
            area = sum(math.pi / 4 * d * d for d in od)
            allowed = 13548.0 * wide / 457.0 if kind == "power" else 0.5 * wide * 75.0
            out[route, kind] = dict(n=len(od), area=area, allowed=allowed, pct=100 * area / allowed, wide=wide, kg_m=sum(3.0e-3 * math.pi / 4 * d * d for d in od))
    return out


def tray_support(span=None, arm=320.0, far=548.0, height=3135.0, wind=1.6):
    """The longest tray span and one post: cables, tray and cover (13 kg/m), a 90 kg person on the outer rail by mistake, and wind on tray and post."""
    span = span or measured().get("longest tray span", [3.6])[0]
    f = tray_fill()
    kg = max(f[r, "power"]["kg_m"] + f[r, "control"]["kg_m"] for r in ("west", "east")) + 13.0
    dead, man = kg * span * 9.81, 90 * 9.81
    side, post = 0.125 * span * wind * 1000 * 1.2, 0.102 * 3.0 * wind * 1000 * 1.3
    m = dead * arm / 1000 + man * far / 1000 + side * height / 1000 + post * 1.5
    z = 63.9e3                                                       # mm3, HSS 4 x 4 x 1/4, AISC
    i_rail = 2 * (2 * 100**3 / 12 + 2 * 16 * 2 * 49**2)               # two side rails 100 x 18 x 2
    m_tray = kg * 9.81 * span**2 / 8 + man * span / 4
    return dict(moment=m, stress=m * 1000 / z, kg_m=kg, tray=m_tray * 1000 / (i_rail / 50), sag=5 * kg * 9.81 * span**4 / (384 * 200e9 * i_rail * 1e-12) * 1000, anchor=m / 0.21 / 2 / 1000, span=span)


def mast(height=6.0, od=114.3, wall=6.02, sail=0.30, wind=1.6):
    m = sail * wind * 1000 * 1.2 * height + od / 1000 * height * 0.7 * wind * 1000 * height / 2
    z = math.pi / 32 * (od**4 - (od - 2 * wall) ** 4) / od
    return m * 1000 / z


def earth_conductor(ka, seconds=0.5):
    """IEEE 80 for hard drawn copper with welded joints: area in mm2 needed."""
    return ka * 7.06 * math.sqrt(seconds) * 0.5067


def house_heat():
    """Heat to remove at 45 C outside: equipment losses plus walls and roof, kW."""
    gear = 3 * (1257**2) * 45e-6 * 2 / 1000 + 0.4                    # two breakers and bus, space heaters off
    kit = 1.2 + 0.7 + 0.5 + 0.9                                      # motor control centre, control panels, uninterruptible supply, charger
    area = 2 * (7.0 + 3.3) * 3.3 + 2 * 7.0 * 3.3
    return gear + kit + area * 0.55 * (45 - 25) / 1000 + 7.0 * 3.3 * 0.55 * 25 / 1000


BUND = ((-9140.0, -7640.0), (4350.0, 6050.0), 400.0)                 # inside X, inside Y, depth


def bund_volume():
    (x0, x1), (y0, y1), d = BUND
    return ((x1 - x0) * (y1 - y0) - 2 * 200 * 1200) * d / 1e6                # litres, less the two transformer plinths


# ================================================================ record
def main(show=True):
    c = Checks("electrical")
    cur, gf, uf = currents(), generator_fault(), grid_fault()
    CABLE["length"] = max(measured().get("Generator cable", [CABLE["length"]]))
    cab, aux = cable_ampacity(), cable_ampacity(AUXC)
    er, sg, dm, l4, bat, cd, fill = earthing(cab), surge(), demand(), lv(), battery(), coast_down(), tray_fill()
    dm0, l40 = demand(FIRST), lv(FIRST)
    bus_sym, bus_peak = (gf["sym"] + uf["sym"]) / 1000, (gf["peak"] + uf["peak"]) / 1000
    top = cur["top"]
    c.add("Breaker and bus current rating used at full load, 95 % voltage", top, BUS_A, "A", basis=f"{G['mva']:.1f} MVA at 13.8 kV is {cur['rated']:.0f} A; IEEE C50.13 lets voltage fall 5 % at full MVA. Next size down, 1200 A, is too small")
    c.add("13.8 kV bus short circuit, first cycle, generator plus grid", bus_sym, KA, "kA", basis=f"Generator {gf['sym']/1000:.1f} kA from X''d {XDPP_MIN} at rated load; grid {uf['sym']/1000:.1f} kA through a 30 MVA, 9 % step-up transformer on 5000 MVA", source="assumed")
    c.add("13.8 kV bus peak current, making and bracing", bus_peak, 2.6 * KA, "kA peak", basis="Fully offset first peaks added; IEEE C37.04 rates closing at 2.6 x symmetrical at 60 Hz", source="assumed")
    c.add("Generator breaker, fault fed by the grid", uf["asym"] / 1000, KA * math.sqrt(1 + 2 * 0.75**2), "kA with offset", basis=f"{uf['sym']/1000:.1f} kA with {uf['dc_pct']:.0f} % DC at contact parting, {gf['t_part']*1000:.0f} ms", source="assumed")
    c.add("Generator breaker, fault fed by the generator, DC offset", gf["asym"] * 100, 130, "% of AC peak", basis=f"{gf['ac']/1000:.1f} kA AC and {gf['dc']/1000:.1f} kA DC at contact parting. Over 100 % the current misses its zeros, so the breaker must be class G2 to IEC/IEEE 62271-37-013", source="assumed")
    hot = bar_temperature(top)
    c.add("Line bus bar temperature at full load", hot, 105, "C", basis="100 x 10 copper bar lying flat, 40 C outside plus 15 K in the cubicle; convection and radiation balance. Limit IEEE C37.23 for silver plated joints")
    s_need = (gf["sym"] + uf["sym"]) * math.sqrt(1.0) / 143 / (math.sqrt(math.log((234.5 + 200) / (234.5 + 90)) / math.log((234.5 + 250) / (234.5 + 90))))
    c.add("Bus bar section needed for a one second fault", s_need, BAR["w"] * BAR["t"], "mm2", basis="Adiabatic heating of copper from 90 to 200 C")
    bf = bar_forces(bus_peak * 1000)
    c.add("Bus bar bending stress in a short circuit", bf["stress"], 120, "MPa", basis=f"IEC 60865-1, {bf['per_m']:.0f} N/m at 450 mm spacing, 720 mm span; hard copper yields at 250 MPa")
    c.add("Side load on each bus support insulator", bf["support"] / 1000, 6.7, "kN", basis="230 mm cast resin post insulator, 110 kV BIL, 1500 lbf cantilever strength", source="published")
    amp = CABLE["n"] * cab["amps"] * 0.95
    c.add("Generator cables, current against capacity", top, amp, "A", basis=f"Two 750 kcmil copper EPR cables a phase in trefoil: {cab['amps']:.0f} A each at 90 C in 40 C air (IEC 60287), 5 % off for the tray cover (NEC 392.80)")
    c.add("Generator cables, 115 % of nameplate", 1.15 * cur["rated"], amp, "A", basis="NEC 445.13")
    c.add("Generator cable voltage drop", volt_drop(top, cab, CABLE["length"], CABLE["n"]), 1.0, "%", basis=f"{CABLE['length']:.0f} m run, {cab['r']*1e6:.0f} + j{cab['x']*1e6:.0f} microohm/m")
    c.add("Generator cable section needed for a half second fault", (gf["sym"] + uf["sym"]) * math.sqrt(0.5) / 143, CABLE["area"], "mm2", basis="One cable carrying all of it, 90 to 250 C")
    c.add("Voltage on the open end of the cable screens", top / CABLE["n"] * cab["screen_v"] * CABLE["length"], 25, "V", basis="Trefoil, screens earthed at the switchgear end only so no current circulates in them")
    c.add("Auxiliary transformer cable current", l4["hv_amps"], aux["amps"] * 0.95, "A", basis="1/0 AWG 15 kV; the size is set by fault heating, not by load")
    c.add("Resistor current against stator, cable and surge capacitor current", NGT["amps"], er["i_cap"], "A", "min", f"High resistance earthing only stops arcing overvoltage if the resistor carries more than the capacitance: {er['c']*1e6:.2f} microfarad a phase, of which stator {er['parts']['stator']*1e6:.2f} from the slot geometry")
    c.add("Total current in a stator earth fault", er["total"], 15, "A", basis="Above about 15 A the core laminations weld; the 64G relay trips in under a second", source="published")
    c.add("Earthing transformer winding heating in one minute", er["winding_rise"], 100, "K", basis=f"{er['kw']:.0f} kW through a {NGT['kva']:.0f} kVA cast resin transformer; adiabatic")
    c.add("Arrester continuous voltage rating", SURGE["mcov"], KV * 1.05, "kV", "min", "An earth fault lifts the healthy phases to full line voltage, so the arrester must carry 13.8 kV plus 5 % without limit")
    c.add("Protective margin of the arresters over the stator winding", sg["margin"], 15, "%", "min", f"Machine withstand 1.25 x 1.414 x (2E + 1) = {sg['withstand']:.0f} kV (IEEE C62.21); 18 kV station arrester {SURGE['discharge']:.0f} kV at 10 kA", source="published")
    c.add("Auxiliary transformer load, starting", dm["starting"]["kva"], XFMR["kva"], "kVA", basis=f"Motors as drawn. Running {dm['running']['kva']:.0f} kVA, standing by hot {dm['standby']['kva']:.0f} kVA")
    c.add("Auxiliary transformer load, starting, first estimates of the brief", dm0["starting"]["kva"], XFMR["kva"], "kVA", basis="160 kW start pump, 18 kW enclosure fans, 11 kW cooler fans. The transformer was chosen on these", source="assumed")
    c.add("Voltage dip when the start pump starts", l4["dip"], 10, "%", basis=f"Soft starter held to three times full load current, everything else for the start already on. With the 160 kW pump of the brief {l40['dip']:.1f} %")
    run = circuits()
    if run:
        a, b = max(run, key=lambda r: r["run"]), max(run, key=lambda r: r["start"])
        tell = lambda r: f"{r['name']}, {r['m']:.0f} m of {r['make']}"
        c.add("Voltage drop in the motor cables, worst circuit running", a["run"], 3.0, "%", basis=f"{tell(a)}. Lengths measured on the model plus {FIELD:.0f} m from the drop rack to the motor; NEC 210.19 advises 3 %")
        c.add("Voltage drop in the motor cables while a motor starts, worst circuit", b["start"], 10.0, "%", basis=f"{tell(b)}, 6.5 times full load current at 0.40 power factor (soft starter: 3 times)")
        w = max((r for r in run if r["to"] == "water"), key=lambda r: r["run"])
        c.add("Voltage drop to the water module, the farthest motors, running", w["run"], 3.0, "%", basis=f"{tell(w)}; {w['start']:.1f} % while it starts")
        m3 = max(measured()["Auxiliary engine oil pump P-303, 125 V DC"]) + FIELD
        c.add("Voltage at the auxiliary engine oil pump P-303, battery at its lowest", CELLS * 1.75 - 2 * 11 * LV_Z["8"][0] * m3 / 1000, 100.0, "V", "min", f"{m3:.0f} m of 8 AWG out and back at 11 A; a 125 V motor runs down to 80 %")
        far = max(max(v) for n, v in measured().items() if n.endswith("24 V DC")) + FIELD
        c.add("Voltage at the farther metering valve at full stroke, 24 V supply", 24 - 2 * 25.0 * 1.053 * far / 1000, 20.4, "V", "min", f"0.6 kW is 25 A; {far:.0f} m of 4 AWG out and back. IEC 61131-2 lets a 24 V supply fall 15 %")
        m = max(measured()["Emergency oil pump, 125 V DC"]) + FIELD
        amps = DC_PUMP["motor"] * 1000 / 0.85 / 125
        c.add("Voltage at the emergency oil pump, end of its hour", CELLS * 1.75 - 2 * amps * LV_Z["1/0"][0] * m / 1000, 100.0, "V", "min", f"{m:.0f} m of 1/0 AWG out and back at {amps:.0f} A; a 125 V motor runs down to 80 %")
    c.add("480 V short circuit at the motor control centre", l4["isc"] / 1000, 42, "kA", basis="Unlimited 13.8 kV supply, 5.75 % transformer, motors adding four times full load")
    c.add("13.8 kV fuse against transformer full load", l4["fuse_ratio"], 3.0, "x", basis="40E current limiting fuse, NEC 450.3(A) limit for a supervised transformer")
    c.add("Time for the shafts to stop, against emergency oil pump run time", cd["minutes"], DC_PUMP["minutes"], "min", basis=f"{B['overspeed']['energy']:.0f} MJ stored, {cd['bearing_kw']:.0f} kW bearing and {cd['windage_kw']:.0f} kW air drag at full speed", source="assumed")
    c.add("Station battery size", AH, bat["need"], "Ah", "min", f"IEEE 485: {bat['raw']:.0f} Ah for the duty cycle, then 15 C (1.11), design margin (1.10) and 80 % end of life (1.25)", source="assumed")
    c.add("Battery voltage at the end of discharge", CELLS * 1.75, 105, "V", "min", "60 cells at 1.75 V; 125 V equipment works from 105 to 140 V")
    c.add("Battery charger output", 75, bat["charger"], "A", "min", "Recharge in ten hours while carrying the standing load")
    for (route, kind), f in fill.items():
        c.add(f"Cable tray fill, {route} tray, {kind} side", f["area"], f["allowed"], "mm2", basis=f"{f['n']} cables in {f['wide']:.0f} mm of a 457 mm ladder tray with a divider, NEC 392.22(A)" + ("" if kind == "power" else "(2), half of the section"))
    ts = tray_support()
    c.add("Cable tray side rail stress, longest span", ts["tray"], 0.6 * 228, "MPa", basis=f"{ts['span']} m between supports, {ts['kg_m']:.0f} kg/m of cable, tray and cover, and a 90 kg person in the middle by mistake; sags {ts['sag']:.0f} mm under its own load")
    c.add("Tray support post stress", ts["stress"], 0.66 * 345, "MPa", basis="The same span, a 90 kg person on the outer rail, and 1.6 kPa wind on tray and post")
    c.add("Tray post anchor pull, each of two", ts["anchor"], 20, "kN", basis="M16 set 128 mm deep in resin; 7 MPa bond in cracked concrete gives 45 kN, divided by 2.2", source="assumed")
    c.add("Floodlight mast stress in wind", mast(), 0.66 * 240, "MPa", basis="NPS 4 pipe, 6 m, two floodlights, 1.6 kPa wind (about 50 m/s gust)")
    c.add("Earth conductor needed", earth_conductor(bus_sym), 107.2, "mm2", basis="IEEE 80, half a second, welded joints; 4/0 AWG fitted")
    c.add("Transformer bund volume", bund_volume(), 1.10 * XFMR["oil_l"], "litre", "min", "All the oil plus 10 % for rain")
    c.add("House cooling needed, one unit of two", house_heat(), 10.5, "kW", basis="45 C outside, 25 C inside; each unit is a nominal 3 ton", source="assumed")
    if CLEAR.exists():
        for r in json.loads(CLEAR.read_text(encoding="utf-8")):
            c.add(r["title"], r["value"], r["limit"], "mm", "min", r["basis"])
    c.note("Grid fault level (5000 MVA), step-up transformer (30 MVA, 9 %) and the 138 kV connection belong to the utility and must be confirmed before the 31.5 kA rating is frozen.")
    c.note("Generator transient reactance 0.25, time constants 0.035, 0.70 and 0.20 s and negative sequence reactance 0.18 are typical values. The generator maker must supply tested ones.")
    c.note("Booster fans K-403 A, B, C: three variable speed drives hold the driven room at 30 Pa from the room pressure sensor, all three running at 3.6 to 4.8 kW each. One stopped: alarm, the generator keeps running, but a door may need up to 239 N. All three stopped: unload and trip the generator. A fire trip stops them.")
    c.note("Start pump P-401 runs about 6 minutes a start, near 60 kW while purging and 89 kW while accelerating. Its cable and soft starter are rated for continuous running, so the longer run changes nothing.")
    c.note("Interlocks: the barring motor starts and runs only with both jacking lines above 50 bar. The jacking oil pump starts only with filtered supply above 1 bar, and runs only while the barring motor turns (4.2 kW). Its two pressure transmitters use spare pairs of the oil system instrument cable.")
    c.note("The motor control centre has no spare drawer left. Another motor needs a fifth section.")
    c.note("Auxiliary engine oil pump P-303, 125 V DC: starts on low oil pressure or on any trip and runs up to 34 minutes.")
    c.note(f"The 480 V load list uses the motors as drawn on 26 December 2026. Check calc/electrical.py LOADS again when the oil, module and enclosure designs are frozen. The transformer can take {100 * (XFMR['kva'] / dm['starting']['kva'] - 1):.0f} % more than a start needs.")
    c.note("The emergency oil pump is taken at its full motor rating, 4 kW on 125 V DC, for one hour. If the oil system designer needs more, the battery grows by about 1.9 Ah for each extra ampere-hour.")
    c.note("The neutral leads leave the generator in reverse order to the line leads: phase A at X -3450, phase C at X -4350. The differential relay must be wired by phase, not by position.")
    c.note("Stator capacitance is worked out from slot size and 3.2 mm of epoxy mica at permittivity 4.2. Measure it at the factory test, then set the neutral resistor tap.")
    c.note("Protection functions by ANSI number: " + "; ".join(f"{a} {b.lower() if not b.startswith('NO') else b}" for a, b, _ in PROTECTION) + ".")
    c.note("Switchgear, breaker, transformer, battery, panels and instrument transformers are bought equipment drawn to typical catalogue sizes. Dimensions change with the chosen maker.")
    bad = c.save()
    if show:
        print("\nfull load", {k: round(v, 1) for k, v in cur.items()})
        print("generator fault", {k: round(v, 3) for k, v in gf.items()}, "\ngrid", {k: round(v, 1) for k, v in uf.items()})
        print("cable", {k: float(f"{v:.4g}") for k, v in cab.items()}, "earthing", {k: (float(f"{v:.4g}") if not isinstance(v, dict) else {a: float(f"{b:.3g}") for a, b in v.items()}) for k, v in er.items()})
        print("demand", {k: {a: round(b) for a, b in v.items()} for k, v in dm.items()}, "480 V", {k: round(v, 1) for k, v in l4.items()})
        print("coast-down", {k: round(v, 1) for k, v in cd.items()}, "battery", bat)
    return bad


if __name__ == "__main__":
    main()
