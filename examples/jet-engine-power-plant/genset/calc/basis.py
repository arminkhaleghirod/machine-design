"""Run the whole-package calculations once and save them for every subsystem to read: build/basis.json."""
from __future__ import annotations

import json
from concurrent.futures import ThreadPoolExecutor
from dataclasses import asdict

import numpy as np

from .. import live
from ..checks import Checks
from ..kit import BUILD
from . import aero, bearings, cycle, gears, generator, ratings, train


def clean(o):
    if isinstance(o, dict):
        return {str(k): clean(v) for k, v in o.items() if k not in ("t", "shaft", "curve", "y") or not isinstance(v, np.ndarray)}
    if isinstance(o, (list, tuple)):
        return [clean(v) for v in o]
    if isinstance(o, np.ndarray):
        return clean(o.tolist())
    if isinstance(o, (np.floating, np.integer)):
        return float(o)
    return o


def main():
    pts = ratings.points()
    g = gears.GearSet()
    span = 960.0
    xs, relief = gears.lead_correction(g, 0.9 * ratings.SHAFT_CAP, span)
    corr = lambda x: np.interp(x, xs, relief)
    slope = lambda x: 6.0 * ((x % (g.face + g.gap)) / g.face)
    ld = gears.loads(g, ratings.SHAFT_CAP)
    k_hb = max(gears.face_load(g, ld, span, correction=lambda x, s=s: corr(x) + (slope(x) if s else 6.0 - slope(x)))[1].max() for s in (0, 1))
    r = gears.rate(g, ratings.SHAFT_CAP, k_hb=k_hb)
    loss = gears.losses(g, ld, ratings.N_LP, r["ka"] * r["kv"] * r["k_hb"])
    with ThreadPoolExecutor(3) as ex:
        lat = dict(zip(("generator", "pinion", "wheel"), ex.map(train.lateral, ("generator", "pinion", "wheel"))))
    tr, info = train.torsional()
    f, rated, lpt, lpc = train.faults(tr)
    over, sheared = train.overspeed(tr), train.overspeed(tr, connected=False)
    piston = train.balance_piston()
    gen = generator.size()
    mid = train.mid_shaft()
    val = cycle.validate()
    brg_loss = 2 * lat["pinion"]["bearing"]["loss"] + 2 * lat["wheel"]["bearing"]["loss"]
    gear_loss = sum(loss.values()) + brg_loss
    c = Checks("package")
    c.add("LM2500+ power predicted by the cycle model, error", abs(val[0][2] / val[0][1] - 1) * 100, 3, "%", basis="GE 30 MW marine gas turbine data sheet: 30.2 MW, 39.0 %")
    c.add("Running speed of the LP shaft against its certified limit", ratings.N_LP, ratings.N_LP_MAX, "rpm", basis="EASA TCDS E.004 issue 07, N1 limit 5382 rpm")
    c.add("Peak speed after losing full load", over["peak"] * 100, over["limit"] * 100, "% of running", basis="Energy balance, fuel cut in 0.12 s, 0.28 s gas path decay", source="assumed")
    c.add("Gear tooth contact safety", r["s_h"], 1.3, "", "min", "ISO 6336-2 method B, 25 MW, 175,000 h, KA 1.1")
    c.add("Pinion tooth bending safety", r["bend"][0]["s_f"], 1.7, "", "min", "ISO 6336-3 method B")
    c.add("Wheel tooth bending safety", r["bend"][1]["s_f"], 1.7, "", "min", "ISO 6336-3 method B")
    c.add("Tooth contact temperature", r["scuff"]["contact"], r["scuff"]["limit"], "C", basis="Blok flash temperature, ISO/TR 13989-1 friction, ISO VG 32 oil without additives")
    for k, lim in (("pinion", 20), ("wheel", 20), ("generator", 25)):
        c.add(f"{k.capitalize()} bearing oil film", lat[k]["bearing"]["hmin"], lim, "um", "min", "Finite difference Reynolds solution, oil in at 50 C")
        c.add(f"{k.capitalize()} bearing oil temperature", lat[k]["bearing"]["tmax"], 115, "C", basis="Same solution, API 614 style limit for babbitt")
    gc = [x for x, a in lat["generator"]["critical"]]
    c.add("Generator critical speed separation", min(abs(x / 1800 - 1) for x in gc) * 100, 15, "%", "min", "Finite element rotor on the solved oil film stiffness")
    hz = tr.hz[1:]
    c.add("Twist mode separation from 1x generator speed", min(abs(hz / 30 - 1)) * 100, 10, "%", "min", "Six-mass torsional model, API 684 practice; engine inertias to be confirmed", source="assumed")
    c.add("Twist mode separation from 1x engine speed", min(abs(hz / (ratings.N_LP / 60) - 1)) * 100, 10, "%", "min", "Six-mass torsional model")
    c.add("Twist mode separation from 60 Hz", min(abs(hz / 60 - 1)) * 100, 10, "%", "min", "Six-mass torsional model")
    c.add("Twist mode separation from 120 Hz", min(abs(hz / 120 - 1)) * 100, 10, "%", "min", "Six-mass torsional model")
    c.add("LP thrust bearing basic life with balance piston", train.ball_bearing(15000)[0], 50000, "h", "min", "ISO 281, 24 balls of 31.75 mm at 35 degrees, 15 kN left over. The thrust estimate is less accurate than that, so the piston pressure is trimmed from the measured bearing load; at 30 kN the life would be 6,800 h", source="assumed")
    c.add("LP mid-shaft safety on yield", mid["safety"], 2.0, "", "min", "Torsion at the highest rating, 1100 MPa yield, shaft 116 mm outside and 74 mm bore as drawn; the real shaft's size and strength are not public", source="assumed")
    c.add("LP turbine and shaft torque, continuous, over the engine's own takeoff torque", mid["steady"] / mid["turbofan"], 1.0, "x", "max",
          f"{mid['steady']:.1f} kNm against {mid['turbofan']:.1f} at takeoff ({mid['torque'] / mid['turbofan']:.2f} x at the peak rating). OPEN: the engine maker has to approve it or a stronger shaft and turbine drive have to be made. Holding takeoff torque limits output to about 17 MW electric")
    c.add("Generator efficiency", gen["eff"] * 100, 97.5, "%", "min", "Loss summation")
    c.note("Component efficiencies, cooling flows and the fan pressure ratio are fitted or estimated, not CFM International data.")
    c.note("LP rotor inertias, thrust bearing size and mid-shaft diameter are estimates from outside dimensions; the engine maker must confirm them.")
    c.note("High pressure rotor thrust is not checked. Cavity pressures inside the core are not public, and the simple sum in basis.json (about 147 kN) is not a prediction. The core is original hardware run at no more than 4 % above its takeoff pressure, so its balance should be close to certified, but the engine maker must confirm it.")
    c.note("The certified engine limits are for flight. Continuous generator duty needs its own life assessment and approval.")
    c.save()
    data = clean(dict(
        points={k: dict(asdict(p), eff=p.eff, electric=ratings.electric(p)) for k, p in pts.items()}, takeoff=ratings.base_engine(), validation=val,
        speeds=dict(lp=ratings.N_LP, hp=ratings.N_HP, gen=ratings.N_GEN), gear=dict(vars(g), loads=ld, contact_safety=r["s_h"], sig_h=r["sig_h"], bend=r["bend"], kv=r["kv"],
        k_hb=k_hb, scuff=dict(contact=r["scuff"]["contact"], limit=r["scuff"]["limit"], flash=r["scuff"]["flash"]), losses=loss, total_loss_kw=gear_loss, efficiency=1 - gear_loss / ratings.SHAFT_CAP,
        lead_correction=dict(x=xs, microns=relief)), lateral={k: {a: b for a, b in v.items() if a != "curve"} for k, v in lat.items()},
        torsion=dict(hz=tr.hz, names=tr.names, J=tr.J, **info), faults={k: {a: b for a, b in v.items() if a not in ("t", "shaft")} for k, v in f.items()}, rated_torque=rated,
        overspeed=over, sheared=sheared, thrust={k: train.thrust(k) for k in pts}, fan_pull=train.fan_pull(), balance_piston=piston,
        bearing_life=dict(without=train.ball_bearing(train.thrust("peak")["lp"])[0], with_piston=train.ball_bearing(15000)[0]), mid_shaft=mid, generator=dict(gen, **vars(generator.Machine())),
        aero=aero.as_dict()))
    BUILD.mkdir(exist_ok=True)
    (BUILD / "basis.json").write_text(json.dumps(data, indent=1), encoding="utf-8")
    b, p = pts["base"], pts["peak"]
    live.set_meta(title="Jet engine generator package", facts={
        "Continuous output, 15 °C": f"{ratings.electric(b)/1000:.1f} MW", "Peak output": f"{ratings.electric(p)/1000:.1f} MW",
        "Fuel to power": f"{100*b.eff*ratings.ETA_GEAR*ratings.ETA_GEN:.1f} %", "Turbine shaft": f"{ratings.N_LP:,.0f} rpm", "Generator": "1,800 rpm",
        "Gear teeth": f"{g.z1} / {g.z2}", "Air through engine": f"{b.w2:.0f} kg/s", "Exhaust": f"{b.t['5']-273.15:.0f} °C"},
        subs=dict(engine_cold="Engine, compressors", engine_hot="Engine, combustor and turbines", engine_ext="Engine accessories and mounts", couplings="Shaft couplings",
                  gearbox="Gearbox", generator="Generator", baseplate="Baseplate", enclosure="Enclosure", inlet="Air intake", exhaust="Exhaust", lube="Main oil system",
                  modules="Fuel, water and start modules", electrical="Electrical", structure="Steelwork and foundation", setup="Setup test"))
    print(f"gear losses {gear_loss:.0f} kW, efficiency {100*(1-gear_loss/ratings.SHAFT_CAP):.2f} %")


if __name__ == "__main__":
    main()
