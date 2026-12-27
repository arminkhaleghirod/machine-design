"""Make the drawing set: every sheet in its own process, then one combined PDF with an index sheet.

  python -m genset.drawings.build_all                 all sheets, combined PDF, index
  python -m genset.drawings.build_all pinion wheel    only these, then the combined PDF from what is on disk
PDFs go to out/drawings, pictures 1800 dots wide to out/drawings/png and 3600 wide to out/drawings/png/large.
"""
from __future__ import annotations

import importlib
import json
import sys
import time
from concurrent.futures import ProcessPoolExecutor, as_completed
from pathlib import Path

from ..drawing import Sheet, book, png, text_w
from ..kit import CACHE, ROOT
from .common import SHEETS

sys.stdout.reconfigure(encoding="utf-8", errors="replace")
OUT = ROOT / "out" / "drawings"
KEEP = CACHE / "dwg" / "svg"                                    # finished sheets waiting for the combined file


def make(module, look=False):
    """Draw one sheet, check it and write its files. Returns a line for the log."""
    t = time.time()
    s = importlib.import_module(f"genset.drawings.{module}").draw()
    k = [m for *_, m in SHEETS].index(module) + 1 if module in [m for *_, m in SHEETS] else 0
    s.info["sheet"] = f"{k} of {len(SHEETS) + 1}" if k else "1 of 1"
    bad = s.lint()
    if s.notes:                                                 # the notes are laid out when the sheet is finished, so check again after that
        s.svg_text = s.svg()
        bad = s.lint()
    else:
        s.svg_text = s.svg()
    KEEP.mkdir(parents=True, exist_ok=True)
    (KEEP / f"{s.number}.json").write_text(json.dumps(dict(number=s.number, title=s.title, size=s.size, w=s.w, h=s.h, scale=s.info["scale"] or s._scales(), lint=bad)), encoding="utf-8")
    (KEEP / f"{s.number}.svg").write_text(s.svg_text, encoding="utf-8")
    log = [(kind, list(map(float, a)), list(map(float, b)), float(val), txt, float(v.scale)) for v, kind, a, b, val, txt in s.log]
    (KEEP / f"{s.number}.dims.json").write_text(json.dumps(log), encoding="utf-8")
    if look:
        return s, bad
    book([(s.svg_text, s.w, s.h, s.number)], OUT / f"{s.number} {file_name(s.title)}.pdf", title=f"{s.number} {s.title}")
    png(s.svg_text, s.w, s.h, OUT / "png" / f"{s.number}.png")
    png(s.svg_text, s.w, s.h, OUT / "png" / "large" / f"{s.number}.png", zoom=2)
    return f"{s.number} {s.title}: {s.size}, scale {s.info['scale'] or s._scales()}, {len(s.log)} dimensions, {len(bad)} marks from the sheet check, {time.time()-t:.0f} s"


def file_name(title):
    return "".join(c for c in title.lower() if c.isalnum() or c in " -").strip()


def single(module, args=()):
    """Draw one sheet for a look: shots/dwg_<module>.png, or a close-up with x0 y0 x1 y1 in sheet mm. "out" writes the finished files."""
    if args and args[0] == "out":
        print(make(module))
        return
    t = time.time()
    s, bad = make(module, look=True)
    shots = ROOT / "shots"
    png(s.svg_text, s.w, s.h, shots / f"dwg_{module}.png", zoom=2 if s.size in ("A0", "A1") else 1.5)
    print(f"{s.number} {s.size}: {len(s.svg_text)/1e6:.2f} MB, {len(s.log)} dimensions, {time.time()-t:.0f} s, {len(bad)} marks")
    print("\n".join("  " + b for b in bad[:60]))


def index(rows):
    """Sheet 0: list of the set."""
    s = Sheet("GP-000", "Drawing index", size="A3", material="Not applicable", treatment="Not applicable", tolerance="Not applicable", finish="Not applicable", scale="Not applicable", mass="Not applicable", sheet=f"0 of {len(SHEETS) + 1}")
    s.schematic = "Not applicable"
    s.text(24, 32, "25 MW class jet engine generator package", 7.0, bold=True)
    s.text(24, 40, "Drawing set for design review", 4.4)
    t = [["Sheet", "Number", "Title", "Size", "Scale", "Rev"]]
    for k, r in enumerate(rows, 1):
        t.append([str(k), r["number"], r["title"], r["size"], r["scale"], "A"])
    s.table(24, 54, t, [16, 26, 168, 16, 46, 14], size=3.8, head=True, align="clllll")
    s.notes = ["Dimensions are read from the solid model and the calculations when the set is printed. Fits, tolerances, finishes and test requirements are choices made on the sheets.", "Status of the whole set: for review, not for manufacture. Nothing here has been checked or approved by a licensed engineer."]
    return s


def combine():
    """Index sheet and all finished sheets in one PDF, in the order of the set. The electrical diagram joins from its own module."""
    rows, pages = [], []
    for no, title, mod in SHEETS:
        f = KEEP / f"{no}.json"
        if f.exists():
            r = json.loads(f.read_text(encoding="utf-8"))
            rows.append(r)
            pages.append(((KEEP / f"{no}.svg").read_text(encoding="utf-8"), r["w"], r["h"], no))
    try:
        from . import single_line
        e = single_line.draw()
        e.info["sheet"] = f"{len(SHEETS) + 1} of {len(SHEETS) + 1}"
        e.schematic, e.info["scale"], e.info["mass"] = "See the key", "Not to scale", "Not applicable"      # a diagram has no projection, scale or weight
        rows.append(dict(number=e.number, title=e.title, size=e.size, scale=e.info["scale"]))
        svg = e.svg()
        pages.append((svg, e.w, e.h, e.number))
        png(svg, e.w, e.h, OUT / "png" / f"{e.number}.png")
        png(svg, e.w, e.h, OUT / "png" / "large" / f"{e.number}.png", zoom=2)
        book([(svg, e.w, e.h, e.number)], OUT / f"{e.number} {file_name(e.title)}.pdf", title=f"{e.number} {e.title}")
    except Exception as x:
        print("electrical single line diagram left out:", x)
    ix = index(rows)
    svg = ix.svg()
    png(svg, ix.w, ix.h, OUT / "png" / "GP-000.png")
    png(svg, ix.w, ix.h, OUT / "png" / "large" / "GP-000.png", zoom=2)
    f = book([(svg, ix.w, ix.h, ix.number)] + pages, OUT / "Drawing set, all sheets.pdf", title="25 MW class jet engine generator package, drawing set for review")
    print(f"{f.name}: {len(pages) + 1} pages")


def main(names):
    mods = [m for *_, m in SHEETS if not names or m in names]
    mods = [m for m in mods if (Path(__file__).parent / f"{m}.py").exists()]
    t = time.time()
    bad = []
    with ProcessPoolExecutor(min(3, len(mods))) as ex:
        jobs = {ex.submit(make, m): m for m in mods}
        for j in as_completed(jobs):
            try:
                print(j.result(), flush=True)
            except Exception as x:
                bad.append(jobs[j])
                print(f"{jobs[j]} FAILED: {type(x).__name__}: {x}", flush=True)
    combine()
    print(f"{len(mods) - len(bad)} sheets in {time.time()-t:.0f} s. Failed: {bad or 'none'}")


if __name__ == "__main__":
    main(sys.argv[1:])
