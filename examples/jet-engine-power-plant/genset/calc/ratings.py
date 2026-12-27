"""Chosen operating points. Every subsystem is sized from these, not from hand-typed copies."""
from __future__ import annotations

from functools import lru_cache

from . import cycle, gas

# Speeds. 37 and 103 are both prime, so every tooth meets every other before the pattern repeats.
Z1, Z2 = 37, 103
N_GEN = 1800.0                      # rpm, four poles at 60 Hz
N_LP = N_GEN * Z2 / Z1              # 5010.8 rpm
N_LP_100, N_LP_MAX = 5175.0, 5382.0  # EASA TCDS E.004 (104 %)
N_HP = 14200.0                      # rpm at rating, estimate from corrected speed; limit below
N_HP_100, N_HP_MAX = 14460.0, 15183.0

SHAFT_CAP = 25000.0                 # kW, mechanical limit held by the control system
P3_CAP = 3055.0                     # kPa, 4 % above the fitted takeoff value; protects the compressor case on cold days
DERATE_BASE = -80.0                 # K below the fitted takeoff rotor inlet temperature
DERATE_PEAK = -40.0
WATER_RATIO = 1.0                   # kg water per kg gas for 25 ppm NOx with a standard combustor
ETA_GEAR, ETA_GEN = 0.990, 0.980    # from gears.losses + bearings, and generator.losses, rounded down


@lru_cache(maxsize=None)
def base_engine():
    return cycle.takeoff()


def _capped(t_c, dt, rh=0.60, name=""):
    """Best output at an ambient temperature, throttled back if it would pass the shaft or casing limit."""
    b = base_engine()
    p = cycle.genset(b, b["t41"] + dt, t_amb=273.15 + t_c, rh=rh, water_ratio=WATER_RATIO, name=name)
    fits = lambda q: q.power <= SHAFT_CAP and q.p["3"] <= P3_CAP + 1.0
    if fits(p):
        return p
    lo, hi = dt - 260.0, dt
    for _ in range(40):
        mid = (lo + hi) / 2
        q = cycle.genset(b, b["t41"] + mid, t_amb=273.15 + t_c, rh=rh, water_ratio=WATER_RATIO, name=name)
        lo, hi = (mid, hi) if fits(q) else (lo, mid)
    return q


@lru_cache(maxsize=None)
def points():
    return {
        "base": _capped(15.0, DERATE_BASE, name="Continuous, 15 C"),
        "peak": _capped(15.0, DERATE_PEAK, name="Peak, 15 C"),
        "hot": _capped(40.0, DERATE_BASE, rh=0.40, name="Continuous, 40 C"),
        "cold": _capped(-20.0, DERATE_BASE, name="Continuous, -20 C"),
    }


def electric(p):
    return p.power * ETA_GEAR * ETA_GEN


if __name__ == "__main__":
    print(f"LP speed {N_LP:.0f} rpm = {100*N_LP/N_LP_100:.1f} % N1; certified limit is {100*(N_LP_MAX/N_LP-1):.1f} % above it")
    for p in points().values():
        print(f"{p.name:18s} shaft {p.power/1000:5.2f} MW  electric {electric(p)/1000:5.2f} MW  heat rate {3600/(p.eff*ETA_GEAR*ETA_GEN):6.0f} kJ/kWh"
              f"  air {p.w2:5.1f}  exhaust {p.w_exh:5.1f} kg/s {p.t['5']-273.15:4.0f} C  gas {p.fuel:.3f}  water {p.water:.3f} kg/s"
              f"  P3 {p.p['3']:.0f} kPa T3 {p.t['3']-273.15:.0f} C  T41 {p.t['41']-273.15:.0f} C")
    print("\nAmbient sweep, continuous rating")
    for t in range(-20, 45, 10):
        p = _capped(float(t), DERATE_BASE)
        print(f"  {t:4d} C  {electric(p)/1000:5.2f} MWe  {p.w2:5.1f} kg/s  T41 {p.t['41']:.0f} K")
