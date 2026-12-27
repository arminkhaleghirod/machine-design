"""Bill of materials: out/parts_list.xlsx with one sheet per subsystem, hardware totals and a weight summary."""
from __future__ import annotations

import json
from collections import defaultdict
from pathlib import Path

BUILD = Path(__file__).resolve().parents[2] / "build"
OUT = Path(__file__).resolve().parents[2] / "out"
KIND = {"make": "Make", "buy": "Buy", "std": "Standard", "reuse": "Reused"}


def collect():
    meta = json.loads((BUILD.parent / "live" / "data" / "_meta.json").read_text(encoding="utf-8")).get("subs", {})
    data = {p.parent.name: json.loads(p.read_text(encoding="utf-8")) for p in BUILD.glob("*/items.json") if not p.parent.name.startswith("_")}
    order = [k for k in meta if k in data] + [k for k in data if k not in meta]
    return [(k, meta.get(k, k), data[k]) for k in order]


def main():
    from openpyxl import Workbook
    from openpyxl.styles import Alignment, Font, PatternFill
    from openpyxl.utils import get_column_letter
    subs = collect()
    wb = Workbook()
    ws = wb.active
    ws.title = "Summary"
    head = Font(bold=True, color="FFFFFF")
    fill = PatternFill("solid", fgColor="15202B")

    def table(ws, cols, rows, widths, start=1):
        for c, t in enumerate(cols, 1):
            x = ws.cell(start, c, t); x.font = head; x.fill = fill; x.alignment = Alignment(vertical="center", wrap_text=True)
        for r, row in enumerate(rows, start + 1):
            for c, v in enumerate(row, 1):
                x = ws.cell(r, c, v)
                x.alignment = Alignment(vertical="top", wrap_text=isinstance(v, str) and len(v) > 40)
        for c, w in enumerate(widths, 1):
            ws.column_dimensions[get_column_letter(c)].width = w
        ws.freeze_panes = ws.cell(start + 1, 1)
        ws.auto_filter.ref = f"A{start}:{get_column_letter(len(cols))}{start + len(rows)}"

    names, rows, used = {}, [], set()
    for k, title, d in subs:
        t = title[:28].replace("/", "-")
        while t in used:
            t = t[:26] + "2"
        used.add(t); names[k] = t
        n = len(d["items"])
        q = f"'{t}'!"
        rows.append([title, n, f"=SUM({q}D2:D{n+1})", f"=SUM({q}F2:F{n+1})/1000"] + [round(v / 1000, 3) for v in d["cg"]])
    n = len(rows)
    rows.append(["Whole package", f"=SUM(B2:B{n+1})", f"=SUM(C2:C{n+1})", f"=SUM(D2:D{n+1})"] + [f"=SUMPRODUCT(D2:D{n+1},{c}2:{c}{n+1})/D{n+2}" for c in "EFG"])
    table(ws, ["Subsystem", "Designs", "Pieces", "Weight, t", "Centre of gravity X, m", "Y, m", "Z, m"], rows, [40, 11, 11, 12, 16, 10, 10])
    for c in range(1, 8):
        ws.cell(n + 2, c).font = Font(bold=True)
    for r in range(2, n + 3):
        for c, f in ((2, "#,##0"), (3, "#,##0"), (4, "#,##0.0"), (5, "0.00"), (6, "0.00"), (7, "0.00")):
            ws.cell(r, c).number_format = f
    hw = defaultdict(lambda: [0, 0.0, "", ""])
    for k, title, d in subs:
        w = wb.create_sheet(names[k])
        items = sorted(d["items"], key=lambda i: (i["kind"] == "std", i["pn"]))
        table(w, ["Part number", "Name", "Material", "Quantity", "Weight each, kg", "Weight total, kg", "Source", "Notes"],
              [[i["pn"], i["name"], i["spec"], i["qty"], round(i["mass"], 4), f"=D{r}*E{r}", KIND.get(i["kind"], i["kind"]), i["note"]] for r, i in enumerate(items, 2)],
              [24, 44, 46, 10, 14, 15, 11, 80])
        for r in range(2, len(items) + 2):
            w.cell(r, 5).number_format = w.cell(r, 6).number_format = "#,##0.000"
        for i in items:
            if i["kind"] == "std":
                h = hw[(i["pn"], i["name"])]
                h[0] += i["qty"]; h[1] = i["mass"]; h[2] = i["spec"]; h[3] = (h[3] + ", " + title).strip(", ")
    w = wb.create_sheet("Hardware totals", 1)
    table(w, ["Item", "Description", "Material", "Total quantity", "Weight each, kg", "Used in"],
          [[k[0], k[1], v[2], v[0], round(v[1], 4), v[3]] for k, v in sorted(hw.items())], [26, 46, 40, 14, 14, 70])
    OUT.mkdir(exist_ok=True)
    wb.save(OUT / "parts_list.xlsx")
    tot = sum(i["qty"] for *_, d in subs for i in d["items"])
    print(f"parts_list.xlsx: {len(subs)} subsystems, {sum(len(d['items']) for *_, d in subs)} designs, {tot:,} pieces, {sum(d['mass'] for *_, d in subs):,.1f} kg")


if __name__ == "__main__":
    main()
