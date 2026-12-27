<div align="center">

# machine-design

**A Claude skill that designs, calculates and 3D-models real machines.**

Ask for a bracket, a winch, a robot arm or a power plant. Get sized parts, honest checks,<br>shop drawings, STEP files, a parts list and a 3D model you can take apart in the browser.

[**See it in 3D**](https://claude.ai/artifact/5Gbk8VzkCg1S5MXpM2WT5u) · [Install](#install) · [How it works](#how-it-works) · [The power plant](examples/jet-engine-power-plant) · [Limits](#what-it-is-not)

<a href="https://claude.ai/artifact/5Gbk8VzkCg1S5MXpM2WT5u"><img src="docs/img/pull-apart.gif" alt="A generator, gearbox and jet engine on one steel base, pulling apart and coming back together" width="100%"></a>

</div>

## The showcase

The skill was distilled from one long session in which Claude designed a power plant around a used airliner engine, the kind of unit now being built for data centers. It started
from public data and nothing else.

<table>
<tr><td><b>65,447</b><br>pieces, from 6,139 designs</td><td><b>694</b><br>engineering checks, 3 left openly failing</td><td><b>21.4 MW</b><br>continuous, 23.7 MW peak</td><td><b>15</b><br>drawing sheets with tolerances</td></tr>
</table>

### [▶ Walk through the finished machine](https://claude.ai/artifact/5Gbk8VzkCg1S5MXpM2WT5u)

Scroll to follow the air and the power from the intake to the grid. Slice it open, pull it apart, run it, or click any bolt. The full engineering report is underneath: every check with its
limit, the mistakes that were caught, what an independent reviewer found, and what is still missing before anyone could build it.

<a href="https://claude.ai/artifact/5Gbk8VzkCg1S5MXpM2WT5u"><img src="docs/img/plant.jpg" alt="The whole plant: air intake, enclosure, exhaust stack and equipment skids" width="100%"></a>

<table>
<tr>
<td width="50%"><img src="docs/img/engine.jpg" alt="The jet engine cut in half"><br><sub>The engine cut in half. Air enters on the left.</sub></td>
<td width="50%"><img src="docs/img/turbine_room.jpg" alt="The engine on its mounts with pipes and ducts"><br><sub>On its mounts, with fuel, oil and bleed air piping.</sub></td>
</tr>
<tr>
<td><img src="docs/img/gearbox.jpg" alt="The reduction gearbox with its cover off"><br><sub>5,011 rpm in, 1,800 rpm out. A double helical pair, 37 and 103 teeth.</sub></td>
<td><img src="docs/img/drawing.png" alt="Shop drawing of the pinion"><br><sub>Every dimension on a sheet is read from the solid model.</sub></td>
</tr>
</table>

<img src="docs/img/shaftline.jpg" alt="The shaft line sliced open at shaft height" width="100%">

The source, drawings and parts list are in [`examples/jet-engine-power-plant`](examples/jet-engine-power-plant). STEP files are attached to the [latest release](../../releases/latest).

## Install

In Claude Code:

```
/plugin marketplace add arminkhaleghirod/machine-design
/plugin install machine-design@machine-design
```

Or copy the skill by hand:

```bash
git clone https://github.com/arminkhaleghirod/machine-design
cp -r machine-design/skills/machine-design ~/.claude/skills/
```

**Needs:** Python 3.10 to 3.13 or [uv](https://docs.astral.sh/uv/), and Chrome, Edge or Chromium for pictures and PDFs. Blender is optional, for photo-like renders. The skill installs its CAD library
([build123d](https://github.com/gumyr/build123d)) into each project by itself. Built and tested on Windows 11; the macOS and Linux paths are handled but have not been tried yet.

## Use

Just ask:

> design me a little hand crank winch that bolts to my garage wall, 150 kg, 3 m up. want to actually get it made

> we need a test rig that holds a 40 kg gearbox and loads it to 200 Nm. drawings and a STEP file please

> model a two-axis solar tracker for four panels and show me what fails first in a 40 m/s wind

It picks the size of the job first. A bracket is one Claude and a short answer. A whole machine becomes a team of designers with an independent reviewer, and it asks before starting one,
because that is expensive: the power plant took 13 agents, about five and a half hours and many millions of tokens.

## How it works

1. **Real numbers.** Published data first, each value marked published, calculated or assumed.
2. **Calculations before drawing.** Solvers are checked against textbook answers, and the whole method against a real product.
3. **One layout.** A single file says where everything is, so sections designed apart still meet.
4. **Model as code.** Every dimension traces to a number, and the whole machine rebuilds after a change. A live 3D screen shows parts as they are made.
5. **Close the loop.** Finished parts are weighed and the sums rerun. This is where surprises come from.
6. **Test, then review.** Overlap tests, sections, thin margins, then someone who built none of it.
7. **Hand over.** Drawings, STEP, parts list, pictures and the interactive report.

The rule behind all of it: **never move a limit to pass a check.** Change the design, or leave the check failing with its honest number and say so.

### A few things that were caught that way

| What looked fine | What the numbers said | After |
|---|---|---|
| The first generator shaft | natural vibration at 1,746 rpm, running speed 1,800 | 34 % clear |
| Removing the engine's fan | thrust bearing worn out in 130 hours | 54,600 hours, with a balance piston |
| The turbine's guessed weight | twisting vibration 9 % from engine speed, 10 % needed | 17 % clear |
| Generator on its feet | the whole 60 t machine swaying at almost running speed | 23 % clear |
| "No overlaps found" | the checker missed every part standing at an angle | fixed, and it now tests itself before each run |

## What is in the box

```
skills/machine-design/
  SKILL.md                 the playbook
  references/              engineering checks and traps, toolkit, running a team, the report
  scripts/new_project.py   starts a project and proves the whole chain works in about a minute
  assets/starter/          the toolkit every project gets
```

The starter brings materials with real properties, ISO bolts, ASME pipe and flanges, steel sections, motors and valves; solvers for shaft vibration, oil film bearings, gears and combustion gas; the
live 3D viewer; overlap, zone and weight checks; a drawing engine with sections, tolerances and title blocks; STEP, parts list, Blender renders; and the walkthrough page.

## What it is not

- **Not a licensed engineer.** Results are concepts for review. Anything that lifts, spins, holds pressure or carries people needs a qualified engineer to check and sign it before it is built.
- **Not a finished power plant.** The showcase says plainly what is missing: data only the engine's maker has, detailed stress and life analysis, permits, testing. Its engine internals are a
  reconstruction from public data.
- **Not affiliated** with CFM International, GE, Safran or any other company named in the example. Names are used only to say what the public data describes.
