"""What this project is. One file the live screen, the exports, the pictures, the drawings and the report page all read.

Run it after changing it:  python -m design.project
"""
from . import live

TITLE = "Untitled machine"
PORT = 4177                        # of the live screen. Each project has its own, so pictures are never taken of another one
SECTIONS = {                       # key of each section (its file in design/parts), and the name people see. Order is display order.
    "example": "Bearing stand",
}
FACTS = {}                         # up to eight headline numbers for the live screen, for example {"Payload": "250 kg"}. Fill from calculated results.
OPEN = ("z", 100.0)                # the "Open" button: cutting axis and position in mm. For a machine with a shaft, just under the shaft line
FLOOR = 0.0                        # height of the ground in the model, mm (the shadow floor and grid sit just below it)
SITE = None                        # ((x0, x1), (y0, y1), (z0, z1)): nothing may be outside this. tools.extent flags strays
SPIN = {                           # groups of turning parts. Shafts parallel to X: y and z of the axis, speed relative to the others (sign is direction)
    "shaft": dict(y=0.0, z=120.0, ratio=1.0),
}
TABLE = None                       # main results for the report: dict(cols=["Rated", "Peak"], rows=[["Output, kW", "5.0", "7.5"]], note="How it was calculated")
SHEETS = [                         # drawings: number, title, module in design/drawings
    ("EX-101", "Bearing stand", "example"),
]
PICTURES = dict(                   # stills for the report, arguments of tools.render.render
    hero=dict(az=-38, el=16, fov=26, zoom=1.0, size=(2400, 1350), light="studio", ground=False),
)


def publish():
    live.set_meta(title=TITLE, subs=SECTIONS, facts=FACTS, open=list(OPEN), floor=FLOOR)


if __name__ == "__main__":
    publish()
    print(f"{TITLE}: {len(SECTIONS)} sections, {len(SHEETS)} drawings")
