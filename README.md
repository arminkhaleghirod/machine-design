# machine-design

A Claude skill for designing physical things. Describe a machine, a fixture, a frame or a mechanism, and Claude works out the sizes, models it in 3D and gives you files you can send to a shop.

[![A machine built with the skill, coming apart and going back together](docs/img/pull-apart.gif)](https://claude.ai/artifact/5Gbk8VzkCg1S5MXpM2WT5u)

[Open this one in 3D](https://claude.ai/artifact/5Gbk8VzkCg1S5MXpM2WT5u)

## What you get

- A 3D model made of separate parts, with real materials and weights, down to the washers
- The calculations behind the sizes, each with the limit it was checked against
- STEP files, PDF drawings and a parts list in Excel
- For bigger projects, a web page where you can cut the model open, pull it apart and read the report

The model shows up in your browser while Claude builds it, so you can watch and change your mind early.

## Install

The easy way is to paste this to your agent:

```
Install the machine-design skill for me by copying the skills/machine-design folder from https://github.com/arminkhaleghirod/machine-design into my skills folder (~/.claude/skills for Claude Code).
```

As a Claude Code plugin:

```
/plugin marketplace add arminkhaleghirod/machine-design
/plugin install machine-design@machine-design
```

By hand:

```bash
git clone https://github.com/arminkhaleghirod/machine-design
cp -r machine-design/skills/machine-design ~/.claude/skills/
```

You need Python 3.10 to 3.13 (or [uv](https://docs.astral.sh/uv/)) and Chrome or Edge. Blender is optional and only used for nicer renders. The CAD library, [build123d](https://github.com/gumyr/build123d), is installed for you when a project starts.

So far it has only been tested on Windows. It should run on macOS and Linux too.

## Use

Ask for what you want in plain words:

> design a hand crank winch for my garage wall, 150 kg, 3 m of lift

> I need a stand for a 40 kg gearbox so I can work on both sides of it. drawings and a STEP file please

> can this bracket be aluminum instead of steel? here are the loads

Claude handles small jobs by itself. A large machine can be split between several agents, which uses a lot of tokens, so it asks you first.

## How it works

Claude looks up real data and does the math before it draws anything. Values it had to assume are labeled as assumptions.

Every part is Python code, so changing a dimension and rebuilding is quick. Once the parts exist, Claude weighs them, reruns the math with the real weights and checks that nothing overlaps. Bigger designs also get a review from an agent that had no part in making them.

When a check fails, the design has to change. The skill doesn't let Claude loosen the limit to get a pass, and anything it can't fix stays marked as failed in the report.

## Example: a jet engine power plant

The animation above is part of this project, a power plant built around a used airliner engine. It was a stress test for the method: 65,447 parts, 694 checks and 15 drawings, made by 13 agents in about five and a half hours.

| | |
|---|---|
| ![The whole plant](docs/img/plant.jpg) | ![The engine cut in half](docs/img/engine.jpg) |
| ![The gearbox with its cover off](docs/img/gearbox.jpg) | ![One of the drawings](docs/img/drawing.png) |

You can [walk through it in 3D](https://claude.ai/artifact/5Gbk8VzkCg1S5MXpM2WT5u), read [the source and drawings](examples/jet-engine-power-plant), or download the STEP files from [releases](../../releases).

## Before you build anything

Treat the output as a first design. Have a qualified engineer check anything that lifts, spins fast, holds pressure or carries a person.
