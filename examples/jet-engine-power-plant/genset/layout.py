"""Master layout and interface dimensions. Every subsystem positions itself from this file.

Global axes, millimetres:  X aft along the gas path, Y to the right when looking forward, Z up.
X = 0 is the middle of the gear mesh, Y = 0 is the engine and pinion axis, Z = 0 is the top of the concrete.
Running left to right in X: exciter, generator, low speed coupling, gearbox, high speed coupling (through the inlet
plenum), engine, exhaust collector.
"""
from .calc import aero, gears, generator, ratings

# ---------------------------------------------------------------- shaft line
Z_CL = 1950.0                    # height of every main shaft centre
Y_ENG, Y_GEN = 0.0, 700.0        # engine and pinion axis; wheel and generator axis
GEAR = gears.GearSet()
SPIN_ENG = (-1, 0, 0)            # rotation vectors (right hand rule): engine turns clockwise seen from behind
SPIN_GEN = (1, 0, 0)             # so the mesh at Y = +185 moves down: wheel pressed down, pinion pushed up

PINION_BRG_X = (-480.0, 480.0)   # bearing centres; journals 220 dia x 220 long
WHEEL_BRG_X = (-480.0, 480.0)    # journals 280 dia x 210 long
HS_FLANGE_X = 790.0              # pinion coupling flange face, facing +X
HS_FLANGE = dict(od=330.0, bc=270.0, bolts=16, d=24, spigot=180.0)   # 16, not 12: gives 1.5 x grip at the short circuit peak
ENG_DRIVE_X = 2290.0             # engine LP drive flange face, facing -X, same flange as above
LS_FLANGE_X = -825.0             # wheel coupling flange face, facing -X
LS_FLANGE = dict(od=590.0, bc=480.0, bolts=16, d=42, spigot=340.0)
GEN_FLANGE_X = -1325.0           # generator coupling flange face, facing +X, same flange as above
LS_SPACER = (320.0, 290.0)       # low speed spacer tube, outside and bore. Tuned: do not stiffen it (see calc/train.py)

# ---------------------------------------------------------------- generator (axis Y_GEN, Z_CL)
GEN = generator.Machine()
GEN_CORE_X = (-4525.0, -2725.0)
GEN_BRG_X = (-5395.0, -1855.0)   # journals 340 dia x 240 long
GEN_SHAFT_X = (-6075.0, GEN_FLANGE_X)
GEN_FEET_Z = 800.0               # underside of the frame feet, on 50 mm sole plates
GEN_FEET = [(x, y) for x in (-4750.0, -3625.0, -2500.0) for y in (-360.0, 1760.0)]
GEN_FRAME_Y = (-480.0, 1880.0)
GEN_FRAME_TOP = 3150.0

# ---------------------------------------------------------------- gearbox
GB_FEET_Z = 1150.0               # underside of the casing feet, on the pedestal machined pads
GB_FEET = [(x, y) for x in (-560.0, 0.0, 560.0) for y in (-330.0, 1240.0)]
GB_BOX = ((-700.0, 690.0), (-420.0, 1330.0), (1150.0, 2680.0))

# ---------------------------------------------------------------- engine (axis Y_ENG, Z_CL)
X_ENG = 2450.0                   # add this to an aero x to get a global X
ROWS, STAGES, MARKS = aero.build()
row = {r.name: r for r in ROWS}
eng = lambda x: X_ENG + x
# Fixed planes in engine-local x (mm). Radii in mm.
ENGINE = dict(
    drive_flange=-160.0,         # LP front stub shaft flange face
    bellmouth_edge=(-260.0, 740.0),   # x, radius where the bellmouth lip meets the plenum aft wall seal
    inner_cone_front=(-450.0, 230.0), # x, radius where the inlet inner cone meets the coupling tunnel
    front_frame=(560.0, 895.0),  # gooseneck: 12 struts, sump A, accessory drive; outer ring radius 560
    trunnion_x=760.0,            # front mount plane, trunnion pins at 3 and 9 o'clock on the front frame, radius 560
    lp_joint=690.0,              # front stub shaft to LP mid-shaft: spline and nut
    brg1=600.0, brg2=700.0,      # LP thrust ball bearing, LP roller bearing
    brg3=830.0,                  # HP thrust ball bearing with its roller, inside the inlet gearbox
    igb=755.0,                   # bevel gear plane; radial drive shaft goes straight down (6 o'clock)
    cold_hot_case=1400.0,        # flange joint between compressor case and combustor case: od radius 372, 60 x M8 on radius 360
    cold_hot_rotor=1400.0,       # HP drum aft flange to CDP seal and HP shaft: 36 x M10 on radius 196, outer radius 208
    hp_front_stub_r=62.0,        # bore radius of the HP rotor, must clear the LP mid-shaft
    mid_shaft=(116.0, 74.0),     # LP mid-shaft outside and bore diameter from x = 760 to 1960
    combustor_case=(1400.0, 1790.0, 415.0),  # x range and outside radius of the shell; flanges out to radius 450
    lpt_case=((1830.0, 475.0), (2185.0, 615.0)),  # x, inside radius of the cone at each end
    trf=(2181.0, 2396.0),        # turbine rear frame
    rear_mount_x=2290.0,         # rear mount plane, links to lugs at radius 640 on the frame outer ring
    brg4=1880.0, brg5=2290.0,    # HP aft intershaft roller bearing; LP aft roller bearing
    exhaust_flange=(2396.0, 600.0, 360.0),   # x, outer and inner gas path radius handed to the exhaust diffuser
    exhaust_flange_od=660.0,     # radius of the outer flange, 72 x M10 on radius 642
)

# ---------------------------------------------------------------- baseplate and civil
BASE_TOP, BASE_BOT = 750.0, 50.0
BASE_X, BASE_Y = (-6650.0, 7150.0), (-1350.0, 2050.0)
BASE_SPLIT_X = 1000.0            # bolted splice between the driven skid and the turbine skid
RESERVOIR = ((-6300.0, -700.0), (-340.0, 1740.0), (120.0, 720.0))   # main oil tank built into the driven skid

# ---------------------------------------------------------------- inlet
PLENUM = ((1080.0, 2180.0), (-1250.0, 1250.0), (880.0, 3450.0))
PLENUM_TOP = dict(center=(1630.0, 0.0, 3450.0), size=(1000.0, 2300.0))   # clear opening, flange 80 wide outside it
PLENUM_AFT_HOLE_R = 790.0        # opening in the aft wall for the bellmouth and its flexible seal
TUNNEL_OD = 460.0                # coupling tunnel through the plenum, X 1080 to 2000
FILTER_HOUSE = ((-6700.0, -1500.0), (-2350.0, 3050.0), (4350.0, 7250.0))
SILENCER_IN = ((-700.0, 900.0), (-1250.0, 1250.0), (4500.0, 6900.0))

# ---------------------------------------------------------------- exhaust
COLLECTOR = ((5000.0, 7050.0), (-1250.0, 1250.0), (800.0, 3700.0))
COLLECTOR_TOP = dict(center=(6000.0, 0.0, 3700.0), size=(1900.0, 2300.0))
STACK_TOP_Z = 13000.0

# ---------------------------------------------------------------- enclosures
ENCL_TURBINE = ((2200.0, 4980.0), (-1350.0, 1850.0), (750.0, 4050.0))
ENCL_DRIVEN = ((-6650.0, 1000.0), (-1350.0, 2050.0), (750.0, 3750.0))

# ---------------------------------------------------------------- support steel columns (feet on concrete)
COLUMNS_INLET = [(x, y) for x in (-6500.0, -2400.0, 600.0, 2650.0) for y in (-1750.0, 2350.0)]
COLUMNS_STACK = [(x, y) for x in (5080.0, 7400.0) for y in (-1750.0, 2350.0)]

# ---------------------------------------------------------------- modules at grade
M_LUBE = ((-5900.0, -2300.0), (-4700.0, -2500.0), (0.0, 2600.0))         # pumps, filters, controls for the main oil system
M_ENGINE_OIL = ((-500.0, 2600.0), (-4500.0, -2500.0), (0.0, 2600.0))     # engine oil and hydraulic start
M_FUEL = ((5100.0, 7700.0), (-4500.0, -2500.0), (0.0, 2600.0))       # moved aft 2100: the engine rolls out sideways ahead of it
M_WATER = ((8000.0, 10400.0), (-4500.0, -2500.0), (0.0, 2600.0))
ENGINE_EXIT = ((2300.0, 4980.0), (-5400.0, -1400.0), (0.0, 3900.0))  # only bolted, removable spools and landings may stand here
M_CO2 = ((5300.0, 6900.0), (3000.0, 3900.0), (0.0, 2300.0))
M_COOLER = ((1500.0, 6500.0), (4600.0, 7200.0), (0.0, 3600.0))           # air cooled oil coolers
M_LINE_CUBICLE = ((-5200.0, -2700.0), (2600.0, 3900.0), (0.0, 2900.0))   # line and neutral cubicle
M_EHOUSE = ((-6500.0, 500.0), (4600.0, 7900.0), (0.0, 4100.0))           # electrical and control house

# ---------------------------------------------------------------- nozzles: position, outward direction, NPS, class
NOZZLE = {
    "GB-N1 oil supply": ((0.0, -480.0, 1500.0), (0, -1, 0), 4, 150),
    "GB-N2 oil drain": ((-350.0, -480.0, 1300.0), (0, -1, 0), 8, 150),
    "GB-P1 shaft driven pump suction": ((900.0, 700.0, 1700.0), (0, 0, -1), 6, 150),
    "GB-P2 shaft driven pump discharge": ((900.0, 700.0, 2200.0), (0, 0, 1), 4, 150),
    "GEN-N1 drive end bearing supply": ((-1855.0, -480.0, 1750.0), (0, -1, 0), 1, 150),
    "GEN-N2 drive end bearing drain": ((-1855.0, -480.0, 1420.0), (0, -1, 0), 3, 150),
    "GEN-N3 exciter end bearing supply": ((-5395.0, -480.0, 1750.0), (0, -1, 0), 1, 150),
    "GEN-N4 exciter end bearing drain": ((-5395.0, -480.0, 1420.0), (0, -1, 0), 3, 150),
    "ENG-N1 fuel gas": ((4050.0, -1000.0, 1650.0), (0, -1, 0), 3, 600),
    "ENG-N2 water": ((4250.0, -1000.0, 1450.0), (0, -1, 0), 1.5, 600),
    "ENG-N3 engine oil supply": ((3300.0, -1000.0, 1250.0), (0, -1, 0), 1.5, 150),
    "ENG-N4 engine oil scavenge": ((3450.0, -1000.0, 1150.0), (0, -1, 0), 2, 150),
    "ENG-N5 hydraulic start supply": ((3600.0, -1000.0, 1250.0), (0, -1, 0), 1, 600),
    "ENG-N6 hydraulic start return": ((3700.0, -1000.0, 1150.0), (0, -1, 0), 1.5, 150),
}
# Generator terminals leave through the +Y side of the frame: three phases at X = -4350, -3900, -3450.
GEN_LINE = [((x, 1880.0, 2350.0), (0, 1, 0)) for x in (-4350.0, -3900.0, -3450.0)]
GEN_NEUTRAL = [((x, 1880.0, 1650.0), (0, 1, 0)) for x in (-4350.0, -3900.0, -3450.0)]

# Envelope of each subsystem. Parts must stay inside unless the interface note says otherwise.
ZONES = {
    "gearbox": ((-1000.0, 1080.0), (-620.0, 1400.0), (1100.0, 2900.0)),
    "couplings": ((-1330.0, 2300.0), (-330.0, 1100.0), (1500.0, 2400.0)),
    "engine_cold": ((2000.0, 3862.0), (-760.0, 760.0), (1190.0, 2710.0)),
    "engine_hot": ((3130.0, 4850.0), (-680.0, 680.0), (1270.0, 2630.0)),
    "generator": ((-6640.0, -1300.0), (-640.0, 2050.0), (790.0, 3750.0)),
    "baseplate": ((-6800.0, 7300.0), (-1600.0, 2300.0), (0.0, 2000.0)),
    "structure": ((-9500.0, 11400.0), (-5600.0, 8800.0), (-1300.0, 13500.0)),
    "enclosure": ((-6900.0, 5300.0), (-1700.0, 2500.0), (740.0, 5600.0)),
    "inlet": ((-7300.0, 2300.0), (-3200.0, 3900.0), (870.0, 7900.0)),
    "exhaust": ((4840.0, 7400.0), (-1700.0, 1700.0), (760.0, 13400.0)),
}
