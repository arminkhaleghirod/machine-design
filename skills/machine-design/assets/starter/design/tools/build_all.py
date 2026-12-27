"""Rebuild every subsystem in parallel and print one result line for each.

  python -m design.tools.build_all            everything
  python -m design.tools.build_all frame drive  just these
"""
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SKIP = {"__init__"}


def one(name):
    t = time.time()
    r = subprocess.run([sys.executable, "-m", f"design.parts.{name}"], cwd=ROOT, capture_output=True, text=True, encoding="utf-8", errors="replace", timeout=900)
    log = ROOT / "build" / "logs"
    log.mkdir(parents=True, exist_ok=True)
    (log / f"{name}.txt").write_text(r.stdout + "\n--- errors ---\n" + r.stderr, encoding="utf-8")
    keep = [l for l in r.stdout.splitlines() if "designs," in l or "FAIL" in l or "checks saved" in l]
    return name, r.returncode, time.time() - t, keep, r.stderr.strip().splitlines()[-1:] if r.returncode else []


def main(names):
    names = names or sorted(p.stem for p in (ROOT / "design" / "parts").glob("*.py") if p.stem not in SKIP and not p.stem.startswith("_"))
    bad = 0
    with ThreadPoolExecutor(6) as ex:
        for name, code, dt, keep, err in ex.map(one, names):
            bad += code != 0
            print(f"{name}: {'ok' if code == 0 else 'FAILED'} in {dt:.0f} s")
            for l in keep + err:
                print("   ", l)
    return bad


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
