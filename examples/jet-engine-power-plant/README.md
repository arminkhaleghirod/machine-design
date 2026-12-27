# A power plant around a used airliner engine

A 21 MW generator package built around the core of a CFM56-7B, the engine on the Boeing 737: two new compressor stages in place of the fan, a 5,011 to 1,800 rpm gearbox, a 28.5 MVA generator, one
steel base with the oil tank inside, air intake, exhaust, enclosure, fuel, water, oil and electrical systems, steelwork and foundation.

**[Walk through it in 3D](https://claude.ai/artifact/5Gbk8VzkCg1S5MXpM2WT5u)**, with the full report underneath.

![The plant](../../docs/img/plant.jpg)

| | Continuous, 15 °C | Peak, 15 °C | Hot day, 40 °C | Cold day, -20 °C |
|---|---|---|---|---|
| Electric output | 21.4 MW | 23.7 MW | 17.0 MW | 22.1 MW |
| Fuel to electricity | 38.0 % | 38.7 % | 35.5 % | 39.4 % |
| Exhaust | 58 kg/s at 494 °C | 60 kg/s at 508 °C | 51 kg/s at 521 °C | 64 kg/s at 413 °C |

Calculated at the generator terminals, at sea level, before the plant's own pumps and fans. The same method predicts the published power of GE's LM2500+ within 1 %.

## What is here

| Folder | What it holds |
|---|---|
| `drawings/` | 15 sheets as one PDF: general arrangement, gears, bearings, couplings, rotor, baseplate, foundation, piping and single line diagrams |
| `parts_list.xlsx` | 6,139 designs and 65,447 pieces with material and weight |
| `genset/calc/` | engine cycle, stage by stage sizing, gear rating, oil film bearings, shaft vibration, generator, oil system, steelwork |
| `genset/parts/` | one module per section; running it builds the solids |
| `genset/drawings/`, `genset/tools/` | drawing sheets; overlap, zone and weight checks, exports, pictures |
| `live/`, `share/` | the live 3D screen and the report page |
| `DESIGN_BRIEF.md` | the rules every designer worked to |

STEP files for all 14 sections are attached to the [latest release](../../../../releases/latest).

## Build it yourself

Five to ten minutes, with Python 3.11 and a few GB of free memory:

```bash
python -m venv .venv
.venv/Scripts/python -m pip install "build123d==0.14.0" numpy scipy pillow openpyxl      # .venv/bin/python on macOS and Linux
.venv/Scripts/python -m genset.calc.basis            # the calculations
.venv/Scripts/python -m genset.tools.build_all       # every section
.venv/Scripts/python live/server.py                  # then open http://127.0.0.1:4177
```

This is the project the skill grew out of, kept as it was. New projects start from the cleaner toolkit in `skills/machine-design/assets/starter`.

## Three checks that are failing on purpose

- **Shaft torque.** At continuous power the engine's inner shaft and low-pressure turbine would carry 1.20 times their takeoff torque. Only the engine's maker can approve that. Without it, output is about 17 MW.
- **Overspeed.** If the grid disappeared during a nearby short circuit, the turbine would briefly reach 108.8 % of running speed. The limit is 107.4 %.
- **Working space.** 646 mm in front of one switchgear cabinet, where 762 mm is usual.

## Read this before using any of it

This is a concept for review, not a design to build from. The engine's internals are a reconstruction from public data, and heavier than the real thing. Detailed stress, temperature, life and flow
analysis, a safety study, permits, supplier ratings and physical testing are all still to do. It is not affiliated with or approved by CFM International, GE, Safran, FTAI or anyone else named.
