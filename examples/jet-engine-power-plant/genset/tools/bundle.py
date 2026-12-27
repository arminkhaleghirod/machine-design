"""Pack the live model into compact files for the shareable page: share/model/<subsystem>.json plus model.json and checks.json.

Positions become 16 bit within each part's box (finer than 0.1 mm on anything under 6 m), normals 8 bit, then gzip.
"""
from __future__ import annotations

import gzip
import base64
import json
import shutil
import struct
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
DATA, OUT = ROOT / "live" / "data", ROOT / "share" / "model"


def read(path):
    raw = path.read_bytes()
    n = struct.unpack("<I", raw[4:8])[0]
    h = json.loads(raw[8:8 + n])
    o = 8 + n
    pos = np.frombuffer(raw, "<f4", h["nv"] * 3, o).reshape(-1, 3); o += h["nv"] * 12
    nrm = np.frombuffer(raw, "i1", h["nv"] * 4, o).reshape(-1, 4)[:, :3]; o += h["nv"] * 4
    idx = np.frombuffer(raw, "<u4", h["ni"], o); o += h["ni"] * 4
    inst = np.frombuffer(raw, "<f4", h["n"] * 16, o).reshape(-1, 16)
    return h, pos, nrm, idx, inst


def pack(sub):
    heads, blobs, off = [], [], 0

    def put(a):
        nonlocal off
        b = a.tobytes()
        b += b"\0" * (-len(b) % 4)
        blobs.append(b)
        at = off
        off += len(b)
        return at
    tris = 0
    for f in sorted((DATA / sub).glob("*.part")):
        h, pos, nrm, idx, inst = read(f)
        lo, hi = pos.min(0), pos.max(0)
        size = np.where(hi - lo > 1e-6, hi - lo, 1.0)
        q = np.round((pos - lo) / size * 65535).astype("<u2")
        wide = h["nv"] > 65535
        # neighbouring triangles share corners, so storing differences compresses far better
        d = np.diff(idx.astype(np.int64), prepend=0)
        heads.append({**{k: h[k] for k in ("id", "name", "spec", "finish", "mass", "note", "cover", "explode", "nv", "ni", "n")},
                      "lo": np.round(lo, 4).tolist(), "size": np.round(size, 4).tolist(),
                      "p": put(q.T.copy()), "m": put(nrm.T.copy()), "i": put(d.astype("<i4")),
                      "t": put(inst.reshape(-1, 4, 4)[:, :, :3].astype("<f4"))})
        tris += h["ni"] // 3 * h["n"]
        _ = wide
    head = json.dumps(heads, separators=(",", ":")).encode()
    head += b" " * (-len(head) % 4)
    raw = struct.pack("<I", len(head)) + head + b"".join(blobs)
    z = gzip.compress(raw, 9)
    OUT.mkdir(parents=True, exist_ok=True)
    text = json.dumps({"gzip": base64.b64encode(z).decode()})          # text, because binary files are not served on a public link
    (OUT / f"{sub}.json").write_text(text, encoding="ascii")
    return dict(id=sub, bytes=len(text), raw=len(raw), designs=len(heads), pieces=sum(h["n"] for h in heads), mass=sum(h["mass"] * h["n"] for h in heads), tris=tris)


RATIO = {"lp": -5010.81 / 1800, "hp": -14200 / 1800, "gen": 1.0, "lp_cage": -5010.81 / 1800 * 0.44, "hp_cage": -14200 / 1800 * 0.45}


def spin_map():
    """Which parts turn, about which shaft and how fast relative to the generator. From each subsystem's spin.json."""
    out = {}
    for f in (ROOT / "build").glob("*/spin.json"):
        if f.parent.name.startswith("_"):
            continue
        for group, parts in json.loads(f.read_text(encoding="utf-8")).items():
            if group not in RATIO:
                continue
            for pn, which in parts.items():
                e = dict(y=700.0 if group == "gen" else 0.0, z=1950.0, ratio=round(RATIO[group], 5))
                if which != "all":
                    e["only"] = which
                out[f"{f.parent.name}/{pn}"] = e
    return out


def checks():
    """Every engineering check, grouped by subsystem, for the report tables."""
    out = {}
    for f in sorted((ROOT / "build" / "checks").glob("*.json")):
        d = json.loads(f.read_text(encoding="utf-8"))
        out[f.stem] = dict(rows=[[r["title"], r["value"], r["limit"], r["unit"], r["kind"], r["ok"], r["basis"], r["source"]] for r in d["rows"]], notes=d["notes"])
    return out


def performance():
    """Operating points for the report table, straight from the cycle calculation."""
    b = json.loads((ROOT / "build" / "basis.json").read_text(encoding="utf-8"))
    out = []
    for k, title in (("base", "Continuous, 15 °C"), ("peak", "Peak, 15 °C"), ("hot", "Hot day, 40 °C"), ("cold", "Cold day, -20 °C")):
        p = b["points"][k]
        out.append(dict(name=title, mw=p["electric"] / 1000, eff=p["electric"] / p["fuel"] / p["lhv"], fuel=p["fuel"], water=p["water"], flow=p["w_exh"], exhaust=p["t"]["5"] - 273.15))
    return out


def weights():
    """Tonnes of machinery and steel, and of concrete with its reinforcement."""
    kg = dict(machine=0.0, foundation=0.0)
    for f in (ROOT / "build").glob("*/items.json"):
        if f.parent.name.startswith("_") or f.parent.name == "setup":
            continue
        for i in json.loads(f.read_text(encoding="utf-8"))["items"]:
            below = i["mat"] in ("CONCRETE", "GROUT") or "einforcing" in i["name"]
            kg["foundation" if below else "machine"] += i["mass"] * len(i["matrices"])
    return {k: v / 1000 for k, v in kg.items()}


def main():
    meta = json.loads((DATA / "_meta.json").read_text(encoding="utf-8"))
    names = meta.get("subs", {})
    subs = [s for s in names if (DATA / s).exists() and s != "setup" and any((DATA / s).glob("*.part"))]
    OUT.mkdir(parents=True, exist_ok=True)
    for f in OUT.glob("*"):
        if f.stem not in [*subs, "model", "checks"] or f.suffix == ".bin":
            f.unlink()
    with ProcessPoolExecutor(6) as ex:
        rows = list(ex.map(pack, subs))
    for r in rows:
        r["name"] = names[r["id"]]
    spin = spin_map()
    (DATA / "_spin.json").write_text(json.dumps(spin), encoding="utf-8")            # the live screen uses it too
    (OUT / "model.json").write_text(json.dumps(dict(subs=rows, facts=meta.get("facts", {}), spin=spin, perf=performance(), tonnes=weights())), encoding="utf-8")
    c = checks()
    (OUT / "checks.json").write_text(json.dumps(c), encoding="utf-8")
    shutil.copy2(ROOT / "live" / "viewer.js", ROOT / "share" / "viewer.js")
    for r in rows:
        print(f"{r['id']:14s} {r['designs']:5d} designs {r['pieces']:7,d} pieces {r['tris']:11,d} triangles drawn  {r['bytes']/1e6:6.2f} MB")
    print(f"total {sum(r['bytes'] for r in rows)/1e6:.1f} MB, {sum(r['pieces'] for r in rows):,} pieces, {sum(r['tris'] for r in rows):,} triangles; {len(spin)} turning designs; {sum(len(v['rows']) for v in c.values())} checks")


if __name__ == "__main__":
    main()
