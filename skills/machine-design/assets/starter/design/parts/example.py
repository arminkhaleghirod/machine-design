"""Example section: a bearing stand. Shows the pattern every section follows. Delete it once the project has real sections."""
from ..kit import *
from .. import layout as L
from ..checks import Checks
from ..project import SPIN

W, D, T, WEB = 220.0, 140.0, 16.0, 20.0            # base length, depth, thickness; web thickness


@memo
def stand(w, d, t, web, z, bore, dx, dy, hole):
    """Every input is an argument, so the cached solid is rebuilt when a dimension changes."""
    base = box(-w / 2, w / 2, -d / 2, d / 2, 0, t)
    boss = rod(bore + 36, 50).moved(frame((-25, 0, z), (1, 0, 0)))
    upright = box(-web / 2, web / 2, -(bore + 30) / 2, (bore + 30) / 2, t - 1, z)
    rib = box(-60, 60, -6, 6, t - 1, z - 30)
    s = cut(fuse(base, boss, upright, rib), rod(bore, 60).moved(frame((-30, 0, z), (1, 0, 0))))
    return holes(s, grid(2, 2, dx, dy, (0, 0, t)), hole)


def build():
    s = Sub("example", "EX", explode=(0, 0, 0))
    b, sh = L.BASE_BOLTS, L.SHAFT
    s.say("Cutting the bearing stand.")
    s.add("Bearing stand", stand(W, D, T, WEB, sh["z"], sh["d"] + 8, b["dx"], b["dy"], clearance(b["d"])), mat="GJS-400",
          note="The rib stops the upright from bending when the belt pulls along the shaft.")
    s.add("Plain bearing bush", tube(sh["d"] + 8, sh["d"] + 0.05, 50), frame((-25, 0, sh["z"]), (1, 0, 0)), mat="BRONZE", explode=(120, 0, 0))
    s.add("Shaft", rod(sh["d"], 260), frame((-130, 0, sh["z"]), (1, 0, 0)), mat="42CrMo4", pn="EX-SHAFT", explode=(-160, 0, 0))
    bolts(s, b["d"], grid(2, 2, b["dx"], b["dy"], (0, 0, T)), L=50, nut=False, explode=(0, 0, 80))
    s.close()
    (BUILD / "example" / "spin.json").write_text(json.dumps({"shaft": {"EX-SHAFT": "all"}}), encoding="utf-8")

    c = Checks("example")
    load, arm, wide = 2000.0, sh["z"] - T, sh["d"] + 38.0       # N along the shaft, mm, mm
    c.add("Bending stress at the foot of the upright", load * arm / (wide * WEB**2 / 6), MAT["GJS-400"].fy / 2, "MPa", "max",
          f"{load:.0f} N along the shaft, plain cantilever {wide:.0f} x {WEB:.0f} mm without the rib, half of yield", source="assumed")
    c.add("Pressure on the bush", 1500 / (sh["d"] * 50), 5.0, "MPa", "max", "1,500 N downward over the projected area; common limit for cast bronze at low speed")
    c.note("Both loads are placeholders. A real project takes them from the calculated results.")
    c.save()


if __name__ == "__main__":
    build()
