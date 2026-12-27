"""Every solver in this folder against an answer that is known.  python -m design.calc.selfcheck

Run it before trusting a result, and add a line for every new solver. A solver nobody has checked is a guess with decimals.
"""
import sys

import numpy as np

from . import bearings, gas, gears, rotor


def rows():
    """(what, computed, reference, allowed error in %)."""
    L, d = 2.0, 0.1
    b, stiff = rotor.Beam([(L, d, 0, 1.0, 0)], 0.05), np.eye(2) * 1e13
    ends = [(x, stiff, np.zeros((2, 2))) for x in (0, L)]
    yield "simply supported beam, first bending, Hz", b.damped_modes(ends, 0.0)[0][0] / 60, np.pi / 2 / L**2 * np.sqrt(rotor.E * d**2 / 16 / rotor.RHO), 1.0
    t = rotor.Train(["a", "b"], [2.0, 3.0], [1e5])
    yield "two masses on a torsion spring, Hz", t.hz[1], np.sqrt(1e5 * (1 / 2 + 1 / 3)) / 2 / np.pi, 0.01
    got, ref = bearings.short_bearing_check()
    yield "short plain bearing load, N", got, ref, 3.0
    for name, got, ref in gas.self_check():
        if ref:
            yield name, got, ref, 1.0
    g = gears.GearSet(z1=20, z2=60, mn=5.0, centre=220.0, face=50.0)
    yield "gear pair: pitch radii add up to the centre distance, mm", (g.d1 + g.d2) / 2, 220.0, 0.001
    ld = gears.loads(g, 100.0, 1500.0)
    yield "gear pair: torque ratio equals tooth ratio", ld["t2"] / ld["t1"], 3.0, 0.001


def main():
    bad = 0
    for name, got, ref, tol in rows():
        err = 100 * (got / ref - 1)
        bad += abs(err) > tol
        print(f"  {'ok ' if abs(err) <= tol else 'BAD'} {name}: {got:.6g} against {ref:.6g} ({err:+.2f} %, {tol:g} allowed)")
    return bad


if __name__ == "__main__":
    sys.exit(1 if main() else 0)
