"""Rebuild every subsystem in parallel and print one result line for each.

  python -m genset.tools.build_all            everything
  python -m genset.tools.build_all gearbox    just these
"""
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SKIP = {"__init__", "lube_cooler", "lube_jack", "lube_pipe", "lube_units", "modules_lib"}          # helpers of other sections
ROUND = {"electrical": 1, "engine_ext": 1, "couplings": 1, "structure": 2, "baseplate": 2}          # these read finished parts of other sections, so they wait for them


def one(name):
    t = time.time()
    r = subprocess.run([sys.executable, "-m", f"genset.parts.{name}"], cwd=ROOT, capture_output=True, text=True, encoding="utf-8", errors="replace", timeout=900)
    log = ROOT / "build" / "logs"
    log.mkdir(parents=True, exist_ok=True)
    (log / f"{name}.txt").write_text(r.stdout + "\n--- errors ---\n" + r.stderr, encoding="utf-8")
    keep = [l for l in r.stdout.splitlines() if "designs," in l or "FAIL" in l or "checks saved" in l]
    return name, r.returncode, time.time() - t, keep, r.stderr.strip().splitlines()[-1:] if r.returncode else []


def main(names):
    names = names or sorted(p.stem for p in (ROOT / "genset" / "parts").glob("*.py") if p.stem not in SKIP and not p.stem.startswith("_"))
    bad = 0
    with ThreadPoolExecutor(4) as ex:
        rounds = [[n for n in names if ROUND.get(n, 0) == k] for k in range(3)]
        for name, code, dt, keep, err in (r for batch in rounds for r in list(ex.map(one, batch))):
            bad += code != 0
            print(f"{name}: {'ok' if code == 0 else 'FAILED'} in {dt:.0f} s")
            for l in keep + err:
                print("   ", l)
    return bad


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
