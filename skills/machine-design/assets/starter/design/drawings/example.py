"""EX-101: the example bearing stand. The pattern for a part sheet: every number is measured on the solid, none is typed."""
from .common import *


def draw():
    it, s = item("example", "Bearing stand"), solid("example", "Bearing stand")
    b, a = s.bounding_box(), L.BASE_BOLTS
    S = Sheet("EX-101", "Bearing stand", size="A3", material=MAT[it["mat"]].spec, mass=it["mass"], treatment="Paint, except machined faces", tolerance="ISO 2768-mK")
    n = S.ts * 0.95
    end = View([s], "front", 1 / 2, at=(95, 100))                       # looking along the shaft
    S.view(end)
    S.heading(24, 24, "View along the shaft", end)
    S.dim(end, (-b.max.Y, 0), (-b.min.Y, 0), -10, size=n)
    S.dim(end, (b.max.Y, 0), (b.max.Y, L.SHAFT["z"]), 14, axis="v", size=n)
    S.centerline(end, (0, b.min.Z), (0, b.max.Z), 5)
    side = View([s], "side", 1 / 2, at=(245, 100), cut=0.0)               # cut through the middle
    S.view(side)
    S.heading(172, 24, "Section through the middle", side)
    S.dim(side, (b.min.X, 0), (b.max.X, 0), -10, size=n)
    S.rough(*side.xy(20, L.SHAFT["z"] - 24), 1.6)
    top = View([s], "top", 1 / 2, at=(95, 215))
    S.view(top)
    S.heading(24, 168, "View from above", top)
    S.dim(top, (-a["dx"] / 2, a["dy"] / 2), (a["dx"] / 2, a["dy"] / 2), 24, size=n)
    S.dim(top, (a["dx"] / 2, -a["dy"] / 2), (a["dx"] / 2, a["dy"] / 2), 40, axis="v", size=n)
    S.leader(top, (-a["dx"] / 2, -a["dy"] / 2), -12, 14, [f"4 x \u00d8{clearance_of(a['d']):g}"], n)
    S.notes = ["Break sharp edges 0.5 x 45\u00b0.", "Placeholder part from the starter project."]
    return S


def clearance_of(d):
    from ..kit import clearance
    return clearance(d)
