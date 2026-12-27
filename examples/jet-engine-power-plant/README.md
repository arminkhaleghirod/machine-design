# Jet engine power plant

A 21 MW power plant built around the core of a CFM56-7B, the engine on the Boeing 737. [Walk through it in 3D.](https://claude.ai/artifact/5Gbk8VzkCg1S5MXpM2WT5u)

![The plant](../../docs/img/plant.jpg)

| | Continuous, 15 °C | Peak, 15 °C | Hot day, 40 °C | Cold day, -20 °C |
|---|---|---|---|---|
| Electric output | 21.4 MW | 23.7 MW | 17.0 MW | 22.1 MW |
| Fuel to electricity | 38.0 % | 38.7 % | 35.5 % | 39.4 % |
| Exhaust | 58 kg/s at 494 °C | 60 kg/s at 508 °C | 51 kg/s at 521 °C | 64 kg/s at 413 °C |

These are calculated values at sea level, before the plant's own pumps and fans.

## Files

- `drawings/`: all 15 sheets in one PDF
- `parts_list.xlsx`: every part with its material and weight
- `genset/calc/`: the calculations
- `genset/parts/`: the model, one file or group of files per section
- `live/` and `share/`: the 3D viewer and the report page
- `DESIGN_BRIEF.md`: the instructions the agents worked from

The STEP files are too big for the repo, so they are in [releases](../../../../releases).

## Build it

Takes five to ten minutes and a few GB of memory. Use Python 3.11.

```bash
python -m venv .venv
.venv/Scripts/python -m pip install "build123d==0.14.0" numpy scipy pillow openpyxl      # .venv/bin/python on macOS and Linux
.venv/Scripts/python -m genset.calc.basis
.venv/Scripts/python -m genset.tools.build_all
.venv/Scripts/python live/server.py                  # then open http://127.0.0.1:4177
```

This project came before the skill, so the code is rougher than what a new project starts with.

## Status

It's a concept. The inside of the engine is reconstructed from public data, and nobody has done the detailed stress, life and safety work it would need.

Three of the 694 checks fail:

- The engine's inner shaft carries 1.2 times its takeoff torque at continuous power. Staying within takeoff torque would cut the output to about 17 MW.
- If the grid is lost during a nearby short circuit, the turbine reaches 108.8 % of running speed. The limit is 107.4 %.
- One electrical cabinet has 646 mm of space in front of it, and 762 mm is usual.

The yard is also about 0.7 m too short to pull the generator rotor out.

Not affiliated with any of the companies mentioned.
