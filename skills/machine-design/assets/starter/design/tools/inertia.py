"""Weigh every turning part from its surface mesh and add up polar inertia about its own shaft line.

Independent of the CAD kernel's own volume figure, which has been seen to read thin airfoils light. Uses spin.json from each
subsystem to know what turns. Prints one table and saves build/rotors.json.
"""
import json

import numpy as np

from .. import project
from ..kit import BUILD, MAT
from ..live import DATA
from .bundle import read

AXIS = {k: (v["y"], v["z"]) for k, v in project.SPIN.items()}


def solid(v, idx):
    """Volume and second moments of a closed triangle mesh (signed tetrahedra), mm."""
    t = v[idx.reshape(-1, 3)].astype(float)
    a, b, c = t[:, 0], t[:, 1], t[:, 2]
    det = np.einsum("ij,ij->i", a, np.cross(b, c))
    vol = det.sum() / 6
    s = a + b + c
    first = (det[:, None] * s).sum(0) / 24
    second = np.einsum("i,ijk->jk", det, sum(x[:, :, None] * x[:, None, :] for x in (a, b, c, s))) / 120
    return vol, first, second


def main():
    out = {}
    for f in sorted(BUILD.glob("*/spin.json")):
        sub = f.parent.name
        if sub.startswith("_"):
            continue
        items = {i["pn"]: i for i in json.loads((BUILD / sub / "items.json").read_text(encoding="utf-8"))["items"]}
        for group, parts in json.loads(f.read_text(encoding="utf-8")).items():
            y0, z0 = AXIS[group]
            m_tot = j_tot = cad = 0.0
            for pn, which in parts.items():
                p = DATA / sub / f"{pn}.part"
                if not p.exists() or pn not in items:
                    continue
                h, v, _, idx, inst = read(p)
                vol, first, second = solid(v, idx)
                rho = MAT[items[pn]["mat"]].rho * 1e-9
                M = inst.reshape(-1, 4, 4).transpose(0, 2, 1).astype(float)
                for k in (range(len(M)) if which == "all" else which):
                    R, d = M[k][:3, :3], M[k][:3, 3] - np.array([0, y0, z0])
                    S = R @ second @ R.T + np.outer(R @ first, d) + np.outer(d, R @ first) + vol * np.outer(d, d)
                    m_tot += rho * vol
                    j_tot += rho * (S[1, 1] + S[2, 2]) * 1e-6
                    cad += items[pn]["mass"]
            out.setdefault(group, {})[sub] = dict(mass=m_tot, j=j_tot, cad_mass=cad)
    for g, d in out.items():
        for s, r in d.items():
            print(f"{g:8s} {s:12s} {r['mass']:10.4g} kg by mesh ({r['cad_mass']:.4g} by CAD volume)   J {r['j']:10.4g} kg m2")
    (BUILD / "rotors.json").write_text(json.dumps(out, indent=1), encoding="utf-8")
    return out


if __name__ == "__main__":
    main()
