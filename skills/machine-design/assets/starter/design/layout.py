"""Master layout: the only place that says where things are. Every section positions itself from this file.

Axes, millimetres: X along the main shaft or the long side, Y to the left when looking along +X, Z up. Z = 0 is the floor.
Put here: axes and centre lines, interface faces, bolt circles that two sections share, nozzle and cable points, and the zone
each section must stay inside. Anything two people need belongs here; anything only one needs belongs in that part's file.
"""

SHAFT = dict(y=0.0, z=120.0, d=40.0)              # example: centre line and diameter of a shaft
BASE_BOLTS = dict(dx=160.0, dy=90.0, d=12)        # example: hold-down pattern shared by the stand and whatever it stands on

# Interfaces that connect two sections: position, outward direction, and what is there
PORTS = {}

# Space each section may use: ((x0, x1), (y0, y1), (z0, z1)). tools.zones reports parts that leave it.
ZONES = {"example": ((-150.0, 150.0), (-90.0, 90.0), (-60.0, 220.0))}
