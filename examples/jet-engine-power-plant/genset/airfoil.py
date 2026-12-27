"""Blades and vanes from the mean-line results.

Local frame of a finished blade: X aft along the engine, Y in the direction of rotation, Z outward along the radius.
Place it with kit.circle(n, 0, origin, axis=(1,0,0), facing="radial"), which puts local Z on the radius.
"""
from __future__ import annotations

import numpy as np
from build123d import Edge, Face, Location, Solid, Vector, Wire

from .kit import _single, memo, rev


def section(axial, b_in, b_out, tc, turbine=False, n=28, te=None):
    """Closed airfoil outline as (x, y) points, trailing edge to nose to trailing edge. Angles in degrees from axial."""
    s = (1 - np.cos(np.linspace(0, np.pi, n))) / 2
    a, b = np.tan(np.radians(b_in)), np.tan(np.radians(b_out))
    k = 1.35 if turbine else 1.0
    y = (a * s + (b - a) * s ** (k + 1) / (k + 1)) * axial
    slope = a + (b - a) * s**k
    chord = np.hypot(axial, y[-1])
    f = 5 * (0.2969 * np.sqrt(s) - 0.1260 * s - 0.3516 * s**2 + 0.2843 * s**3 - 0.1015 * s**4)
    te = te if te is not None else max(0.35, 0.022 * chord)
    half = tc * chord * f + te / 2 * s
    nx, ny = -slope / np.hypot(1, slope), 1 / np.hypot(1, slope)
    x = s * axial
    up = np.stack([x + nx * half, y + ny * half], 1)
    lo = np.stack([x - nx * half, y - ny * half], 1)
    pts = np.vstack([up[::-1], lo[1:]])
    area = 0.5 * np.sum(pts[:-1, 0] * pts[1:, 1] - pts[1:, 0] * pts[:-1, 1])
    cen = np.mean(pts, 0)
    return pts - cen, abs(area)


@memo
def blade(axial, r_in_hub, r_in_tip, r_out_hub, r_out_tip, b_in, b_out, tc, turbine, tip_gap, sink, grow, stations):
    """One airfoil. tip_gap trims the tip short of the flow path (rotors); sink buries the root below the hub line;
    grow runs the tip into the outer band (vanes). x = 0 is mid-chord."""
    r0, r1 = min(r_in_hub, r_out_hub) - sink, max(r_in_tip, r_out_tip) + grow + 2
    hub, tip = (r_in_hub + r_out_hub) / 2, (r_in_tip + r_out_tip) / 2
    wires = []
    for r in np.linspace(r0, r1, stations):
        f = np.clip((r - hub) / (tip - hub), -0.15, 1.15) * 2
        bi, bo = (float(np.interp(f, [0, 1, 2], b)) if 0 <= f <= 2 else
                  float(b[0] + (b[1] - b[0]) * f if f < 0 else b[2] + (b[2] - b[1]) * (f - 2)) for b in (b_in, b_out))
        taper = (1.10 - 0.10 * f) if turbine else (1.04 - 0.04 * f)
        pts, _ = section(axial * taper, bi, bo, tc * (1.18 - 0.16 * f), turbine)
        p3 = [Vector(x, y, r) for x, y in pts]
        wires.append(Wire([Edge.make_spline(p3), Edge.make_line(p3[-1], p3[0])]))
    s = Solid.make_loft(wires)
    a = axial / 2
    ext = 3 * a
    line = lambda ra, rb, x: ra + (rb - ra) * (x + a) / (2 * a)
    top = lambda x: line(r_in_tip, r_out_tip, x) - tip_gap + grow
    keep = rev([(-ext, r0 + 0.01), (-ext, max(r0 + 1, top(-ext))), (ext, max(r0 + 1, top(ext))), (ext, r0 + 0.01)])
    return _single(s.intersect(keep))


def from_row(row, tip_gap=None, sink=1.5, grow=0.0, stations=4):
    """Airfoil for an aero.Row. Rotors get a running tip gap, vanes run into both bands."""
    turbine = row.module in ("hpt", "lpt")
    if tip_gap is None:
        tip_gap = 0.0 if row.kind == "stator" else {"lpc": 0.8, "hpc": 0.45, "hpt": 0.5, "lpt": 0.0}[row.module]
    if row.kind == "stator" and grow == 0:
        grow = 1.5
    r = lambda v: round(float(v), 4)
    return blade(r(row.axial), r(row.hub_in), r(row.tip_in), r(row.hub_out), r(row.tip_out), tuple(map(r, row.beta_in)), tuple(map(r, row.beta_out)),
                 row.tc, turbine, tip_gap, sink, grow, stations)
