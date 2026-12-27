# Design brief and interface rules

A 25 MW class generator package built around a used CFM56-7B27 airliner engine core. An experienced mechanical
engineer will inspect this model part by part. It has to hold up: every part exists for a reason, is made of a
sensible material, is attached to something, and could be manufactured. Volume of parts does not matter, correctness does.

## Where the numbers live
- `genset/layout.py` positions, interfaces, nozzle points, zones. The single source for where things go.
- `build/basis.json` results: loads, speeds, temperatures, flows, torques, bearing and gear data. Read it, do not retype it.
- `genset/calc/*.py` the calculations. `calc/aero.py` holds every blade row; `genset/airfoil.py` makes the airfoils.
- `genset/kit.py` materials, bolts, flanges, pipe, steel sections, motors, valves, placement helpers, part registry.

Do not edit any of those shared files. If one is wrong or missing something you need, put a helper in your own module and
say so in your report. If an interface cannot work as drawn, keep to it as closely as you can and report the conflict with numbers.

## The concept, so your part makes sense
- Fan removed. Two new front compressor stages plus the original three boosters make a five-stage LP compressor, so the core
  sees the same inlet conditions it had behind the fan. LP shaft drives forward (cold end) through the inlet plenum.
- LP shaft 5010.8 rpm -> double helical gear 37/103 teeth -> 1800 rpm four-pole generator, 13.8 kV.
- All spools turn clockwise seen from behind (vector -X). The wheel and generator turn the other way (+X).
- Losing the fan removes the forward pull on the LP shaft. A balance piston behind the LP turbine replaces it.
- No shear pin or torque fuse anywhere in the drive line: if it let go, the turbine would pass its speed limit in 0.09 s.
- Standard combustor with water injection for NOx. Natural gas fuel. Outdoor installation.

## Conventions
- Millimetres, kilograms. X aft, Y to the right looking forward, Z up. Engine-local x + 2450 = global X.
- Metric ISO fasteners for machinery, ASME B16.5 / B36.10 for piping, AISC shapes for steelwork.
- Threads are plain cylinders at nominal size; cut tapped holes at nominal diameter so screw and hole coincide.
- Interference fits are drawn line to line. Give real running clearances (seal gaps, tip gaps, bearing clearances).

## Building a subsystem
Write `genset/parts/<name>.py` with a `build()` function and `if __name__ == "__main__": build()`. Run with
`.venv/Scripts/python.exe -m genset.parts.<name>` from the CAD folder. Pattern:

    from ..kit import *
    from .. import layout as L
    from ..checks import Checks
    def build():
        s = Sub("gearbox", "GB", explode=(0, 0, 0))
        s.say("Cutting the pinion: 37 teeth, ground after hardening.")
        s.add("Pinion shaft", solid, Location((0, 0, L.Z_CL)), mat="18CrNiMo7-6", note="...")
        bolts(s, 24, circle(12, 135, origin=..., axis=(1,0,0)), grip=60, grade="10.9")
        s.close()

- The live screen updates as you add parts. The customer is watching it. `s.say()` lines are read by them: plain words,
  one short factual sentence, no hype, no jargon they cannot guess. Use them at real milestones, not for every part.
- Names and notes are shown when someone clicks a part. Name it the way a parts list would. Use the note for what it does or
  why it is built that way when that is not obvious (one or two sentences).
- Repeat parts by passing a list of placements. Never fuse a pattern of identical separate parts into one solid.
- `explode` moves a part when the "pull apart" slider is used: give covers, casing halves and rotors sensible directions (mm).
- `cover=True` for panels and casing covers that hide the inside, so they can be hidden with one click.
- Wrap slow builders in `@memo` and pass every input as an argument. Keep a full run under about two minutes.
- Keep unique geometry under roughly 300,000 triangles for the subsystem; `tools.zones` prints the count. Use `tol=` on heavy parts.
- Do not repeatedly add bolts one at a time: collect placements and call `bolts` once per size and grip.

## Engineering checks
Record the calculations that size your parts: `c = Checks("<name>")`, `c.add(title, value, limit, unit, kind, basis, source)`,
`c.note(...)` for assumptions a supplier must confirm, `c.save()`. Compute from basis.json, state the method, and use real
allowables. If something fails, change the design until it passes. Never loosen a limit to get a pass.

## Before you report, verify
1. `python -m genset.tools.zones <name>` nothing outside its zone.
2. `python -m genset.tools.clash <name>` no clashes. Use `--workers 3`. Fix real ones; explain any you leave.
3. Pictures. `python -m genset.tools.shot shots/<name>_1.png --only <name> --view iso` then Read the PNG. Look from several
   sides and cut it open (`--cut y@0`, `--nocovers`, `--part PN`). Check for floating parts, missing bolts, wrong orientation,
   gaps, parts passing through each other, and anything a machinist would laugh at. Fix and repeat until it is right.
4. Zero invalid solids from `s.close()`.

Work only inside the CAD folder. Scratch files go in `shots/` or `cache/`. Do not install packages, do not touch other
subsystems' files, do not use the browser tools (the customer is looking at that window). Do not start your own subagents.

## Report back
Short and factual: what you built (designs, pieces, tonnes), check results that matter with numbers, assumptions, anything
simplified or left out, and any interface problem another subsystem has to know about.
