"""Record engineering checks so the report can list every one with its limit and basis."""
from __future__ import annotations

import json
from pathlib import Path

OUT = Path(__file__).resolve().parents[1] / "build" / "checks"


class Checks:
    def __init__(self, sub: str):
        self.sub, self.rows, self.notes = sub, [], []

    def add(self, title, value, limit, unit="", kind="max", basis="", source="calculated"):
        """kind "max": value must not exceed limit. "min": value must reach limit. basis: method and reference in one line.
        source: calculated, published or assumed (assumed values need confirming by a supplier)."""
        value, limit = float(value), float(limit)
        ok = value <= limit if kind == "max" else value >= limit
        margin = (limit / value - 1) * 100 if kind == "max" and value else (value / limit - 1) * 100 if limit else 0.0
        self.rows.append(dict(sub=self.sub, title=title, value=value, limit=limit, unit=unit, kind=kind, ok=ok, margin=margin, basis=basis, source=source))
        print(f"  {'pass' if ok else 'FAIL'}  {title}: {value:.4g} {unit} ({'limit' if kind == 'max' else 'needs'} {limit:.4g}), margin {margin:.0f} %")
        return ok

    def note(self, text):
        """An assumption or an item a supplier must confirm."""
        self.notes.append(text)

    def save(self):
        OUT.mkdir(parents=True, exist_ok=True)
        (OUT / f"{self.sub}.json").write_text(json.dumps(dict(rows=self.rows, notes=self.notes), indent=1), encoding="utf-8")
        bad = [r["title"] for r in self.rows if not r["ok"]]
        print(f"[{self.sub}] {len(self.rows)} checks saved, failing: {bad or 'none'}")
        return bad
