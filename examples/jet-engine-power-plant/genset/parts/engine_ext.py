"""Everything bolted to the outside of the engine: mounts, accessory gearbox, fuel, water, oil, start and air pipework, bleed ducts
and ignition.

Built from _ee_mounts.py, _ee_agb.py, _ee_ducts.py, _ee_pipes.py and _ee_checks.py; shared helpers are in _ee_lib.py.
"""
import sys

from .. import live
from ._ee_lib import *


class ExtSub(Sub):
    """The kit's registry with a coarser mesh for small parts, which make up most of the triangles here."""

    def _publish(self, it):
        diag = it.shape.bounding_box().diagonal
        tol = it.tol or min(max(diag / 1500, 0.08), 2.5)
        v, n, t = live.mesh(it.shape, tol, 0.62 if diag < 130 else 0.42)
        live.write_part(self.key, it.pn, dict(name=it.name, spec=it.spec, finish=it.finish, mass=round(it.mass, 5), note=it.note, cover=it.cover, explode=it.explode), v, n, t, it.mats)
        it.dirty = False


def build(only=None):
    from . import _ee_mounts as M
    LINES.clear(); HANG.clear()
    s = ExtSub("engine_ext" if not only else "_t_engine_ext", "EE")
    if only:                                        # part builds go to a scratch folder and stay off the customer's activity list
        s.say = lambda text: print(f"  {text}", flush=True)
    if not only or "mounts" in only:
        M.mounts(s)
    if not only or "agb" in only:
        from . import _ee_agb as A
        A.agb(s)
    if not only or "ducts" in only:
        from . import _ee_ducts as D
        D.ducts(s)
    from . import _ee_pipes as P
    for k, fn in P.PARTS.items():
        if not only or k in only:
            fn(s)
    flush_hang(s)
    if not only:
        from . import _ee_checks as C
        s.facts = C.checks(s)
        print(s.facts)
    s.close()
    return s


if __name__ == "__main__":
    build(sys.argv[1].split(",") if len(sys.argv) > 1 else None)
