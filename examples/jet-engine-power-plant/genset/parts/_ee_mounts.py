"""Engine mounts: two front towers with trunnions, two rear towers with links, and the rail that carries the service pipes.

u is the distance out from the engine axis, so Y = s * u with s = +1 on the right (looking forward) and -1 on the left.
The right front tower holds the engine lengthways and sideways. The left one holds it lengthways only: its pin slides in the bearing.
"""
from ._ee_lib import *

XF, XR = X0 + L.ENGINE["trunnion_x"], X0 + L.ENGINE["rear_mount_x"]        # 3210 and 4740
R_LUG = 640.0
SHIM = 3.0
OUT = lambda s: (0.0, s * 1.0, 0.0)

# ---------------------------------------------------------------- front tower, mm
FT = dict(base=(212.0, 50.0), web_t=35.0, end_t=30.0, z_top=1830.0, cap=20.0, inner=(790.0, 645.0), outer=(960.0, 850.0), z0=L.BASE_TOP + SHIM + 50.0,
          u_brg=630.0, head=(600.0, 660.0), pipe=(3300.0, 1250.0))
GE = (70.0, 105.0, 49.0, 40.0)                       # front spherical bearing GE 70: bore, outside, ball width, ring width
PIN_D = 70.0
EAR_X, EAR_U, EAR_Z = 150.0, 612.0, 1940.0           # upper pins of the gearbox links, each side of the trunnion

# ---------------------------------------------------------------- rear link and tower
N4_Y = 768.0                                         # where the used oil pipe is clamped to the left tower
FORK_NECK = 11.0                                     # half width of the upper fork's arms beside the turbine frame
LINK_L, LINK_A = 450.0, 10.0                         # pin to pin, and how far the links splay out at the bottom, degrees
XB = XR + 4.5                                        # lower pin sits half the hot growth aft, so the link leans 4.5 mm each way
UB, ZB = R_LUG + LINK_L * math.sin(math.radians(LINK_A)), ZC - LINK_L * math.cos(math.radians(LINK_A))
GR = (30.0, 47.0, 22.0, 18.0)                        # lower spherical bearing GE 30
RT = dict(base=(4540.0, 4846.0, 35.0), plate=20.0, gap=32.0, z0=L.BASE_TOP + SHIM + 35.0)

RAIL = dict(z=1040.0, u=842.0, a=80.0, t=6.3, x=(3422.0, 4540.0), bolt=((-30.0, -60.0), (-30.0, 60.0), (30.0, -60.0), (30.0, 60.0)))          # service pipe rail between the left towers


def lerp(z, pair, z0, z1):
    return pair[0] + (pair[1] - pair[0]) * (z - z0) / (z1 - z0)


def web_u(z, which):
    """Face of the front tower's inner or outer web at height z."""
    return lerp(z, FT[which], FT["z0"], FT["z_top"])


# ================================================================ front tower
@memo
def front_tower(s, base, web_t, end_t, z_top, cap, inner, outer, z0, u_brg, head, pipe, ge, hole, rail):
    """Welded tower: two leaning webs between two end plates, base, cap and bearing head. s: side. pipe: sleeve for the oil supply pipe or None."""
    b, bt = base
    X = 3210.0
    yz = lambda pts, x0, x1: prism_yz([(s * u, z) for u, z in pts], x0, x1)
    wi = [(inner[0], z0 - 1), (inner[0] + web_t, z0 - 1), (inner[1] + web_t, z_top + 1), (inner[1], z_top + 1)]
    wo = [(outer[0] - web_t, z0 - 1), (outer[0], z0 - 1), (outer[1], z_top + 1), (outer[1] - web_t, z_top + 1)]
    webs = [yz(w, X - b + end_t - 1, X + b - end_t + 1) for w in (wi, wo)]
    k = (inner[1] - inner[0]) / (z_top - z0)
    ko = (outer[1] - outer[0]) / (z_top - z0)
    end = [(700, z0 - 1), (700, z0 + 22), (inner[0] + k * 210 - 6, z0 + 210), (inner[1] - 6, z_top + 1), (outer[1] + 6, z_top + 1), (outer[0] + ko * 270 + 6, z0 + 270), (1100, z0 + 22), (1100, z0 - 1)]
    ends = [yz(end, X - b, X - b + end_t), yz(end, X + b - end_t, X + b)]
    y = lambda a, c: (min(s * a, s * c), max(s * a, s * c))
    plate = box(X - b, X + b, *y(700, 1100), z0 - bt, z0)
    top = fuse(box(X - b + 12, X + b - 12, *y(inner[1] - 12, outer[1] + 10), z_top, z_top + cap), box(X - 96, X + 96, *y(head[0], inner[1]), z_top, z_top + cap))
    zc, zt = 1950.0, z_top + cap
    blk = fuse(prism_xz([(X - 92, zt - 1), (X + 92, zt - 1), (X + 92, zc), (X - 92, zc)], *y(*head)), rod(184, head[1] - head[0]).moved(frame((X, y(*head)[0], zc), (0, 1, 0))))
    gus = [yz([(head[1] - 1, zt - 1), (outer[1] - 4, zt - 1), (outer[1] - 4, zt + 22), (head[1] + 26, zc + 62), (head[1] - 1, zc + 62)], X + a - 8, X + a + 8) for a in (-84, 84)]
    dia = [yz([(web_in(z, inner, z0, z_top) + web_t - 1, z), (web_in(z, outer, z0, z_top) - web_t + 1, z), (web_in(z + 14, outer, z0, z_top) - web_t + 1, z + 14), (web_in(z + 14, inner, z0, z_top) + web_t - 1, z + 14)], X - b + end_t - 1, X + b - end_t + 1) for z in (1120.0, 1520.0)]
    parts = [plate, *webs, *ends, top, blk, *gus, *dia]
    if pipe:
        a, c = web_in(pipe[1], inner, z0, z_top) - 14, web_in(pipe[1], outer, z0, z_top) + 5
        parts.append(rod(108, c - a).moved(frame((pipe[0], y(a, c)[0], pipe[1]), (0, 1, 0))))
    t = fuse(*parts)
    cuts = [rod(ge[1], 200).moved(frame((X, s * (u_brg - ge[3] / 2), zc), (0, s, 0))), rod(94, 80).moved(frame((X, s * (head[0] - 5), zc), (0, s, 0)))]
    cuts += [rod(33, bt + 10).moved(Location((X + a, s * (900 + c), z0 - bt - 5))) for a in (-150, 150) for c in (-150, 150)]
    cuts += [rod(8, 26).moved(frame((X + 64 * math.cos(q), s * (head[1] - 25), zc + 64 * math.sin(q)), (0, s, 0))) for q in np.radians((0, 60, 120, 180, 240, 300))]
    cuts += [rod(hole, 40).moved(frame((X + sg * 84 - 20, s * 716, zc - 8), (1, 0, 0))) for sg in (-1, 1)]          # shackle holes for lifting the tower
    cuts += [rod(60, 60).moved(Location((X + a, s * (web_in(z, inner, z0, z_top) + web_in(z, outer, z0, z_top)) / 2, z - 20))) for z in (1120.0, 1520.0) for a in (-90, 40)]
    if pipe:
        cuts.append(rod(92, 400).moved(frame((pipe[0], s * 650, pipe[1]), (0, s, 0))))
    if rail:
        cuts += [rod(12, 60).moved(frame((X + b - 40, s * (rail[1] + dy), rail[0] + dz), (1, 0, 0))) for dy, dz in rail[2]]
        cuts += [rod(8, 60).moved(frame((X + b - 25, s * rail[3], 1150 + q), (1, 0, 0))) for q in (-28.875, 28.875)]          # clamp of the used oil pipe
        cuts += [rod(74, 150).moved(frame((3450, s * 865, 1150), (0, s, 0)))]                       # and room for its reducer
    return cut(t, *cuts)


def web_in(z, pair, z0, z1):
    return pair[0] + (pair[1] - pair[0]) * (z - z0) / (z1 - z0)


@memo
def trunnion(s, fixed, d, ear_x, ear_u, ear_z, u_brg, B):
    """Trunnion forging: spigot into the frame boss, bolting flange, bearing journal, and a cross arm with lugs for the gearbox links."""
    X, zc = 3210.0, 1950.0
    sh = u_brg - B / 2 - (0.0 if fixed else 8.5)
    end = u_brg + B / 2 + (-1.0 if fixed else 8.5)
    prof = [(514, 0), (514, 38.5), (515.5, 40), (560, 40), (560, 67), (584, 67), (584, 42.5), (sh, 42.5), (sh, d / 2), (end - 2, d / 2), (end, d / 2 - 2), (end, 0)]
    f = frame((X, 0, zc), (0, s, 0), (1, 0, 0))
    b = rev(prof, axis="z").moved(f)
    y = lambda a, c: (min(s * a, s * c), max(s * a, s * c))
    arm = box(X - ear_x - 26, X + ear_x + 26, *y(566, 584), zc - 28, zc + 28)
    lug = [(582, zc - 28), (582, zc + 28), (612, zc + 16), (634, zc - 2), (634, zc - 18), (616, zc - 28)]
    lugs = [prism_yz([(s * u, z) for u, z in lug], X + sg * ear_x + q, X + sg * ear_x + q + 10) for sg in (-1, 1) for q in (-23.5, 13.5)]
    b = fuse(b, arm, *lugs)
    cuts = [rod(13.5, 40).moved(f * Location((54 * math.cos(a), 54 * math.sin(a), 555))) for a in np.radians(np.arange(22.5, 360, 45))]
    cuts += [rod(20, 60).moved(frame((X + sg * ear_x - 30, s * ear_u, ear_z), (1, 0, 0))) for sg in (-1, 1)]
    cuts += [rod(10, 26).moved(f * Location((22 * math.cos(a), 22 * math.sin(a), end - 25))) for a in np.radians((90, 210, 330))]
    cuts += [rod(8, 18).moved(frame((X - 118 + q, s * 568, zc), (0, s, 0))) for q in (-11, 11)]              # vibration pickup screws
    return cut(b, *cuts)


# ================================================================ rear link and tower
@memo
def rear_fork(d, r_eye, inner, arm, reach, body, thread, stem):
    """Fork end. Pin axis along local X at the origin, link running along +Z. The arms are waisted where they pass the edge of the turbine frame."""
    cheeks = []
    for sg in (1, -1):
        x0, x1 = (inner, inner + arm) if sg > 0 else (-inner - arm, -inner)
        cheeks.append(rod(2 * r_eye, arm).moved(Location((x0, 0, 0), (0, 90, 0))))
        cheeks.append(Solid.extrude(Face(Wire.make_polygon([Vector(x0, a, b) for a, b in ((-20, 6), (20, 6), (20, 18), (FORK_NECK, 29), (FORK_NECK, 52), (20, 63), (20, reach + 1), (-20, reach + 1), (-20, 63), (-FORK_NECK, 52), (-FORK_NECK, 29), (-20, 18))], close=True)), Vector(arm, 0, 0)))
    blk = box(-inner - arm, inner + arm, -20, 20, reach, reach + body)
    b = fuse(*cheeks, blk, rod(thread, stem + 1).moved(Location((0, 0, reach + body - 1))))
    return cut(b, rod(d, 200).moved(Location((-100, 0, 0), (0, 90, 0))))


@memo
def rear_eye(D, B, od, C, thread, top, neck):
    """Eye end with a bore for the spherical bearing. Pin axis along local X, link running along +Z. A flat neck as wide as the eye runs up
    between the lugs; the round collar and the thread start above it at `neck`, the thread ends at `top`."""
    b = fuse(rod(od, C).moved(Location((-C / 2, 0, 0), (0, 90, 0))), box(-C / 2, C / 2, -od * 0.36, od * 0.36, 0, neck + 1), rod(thread + 10, 10).moved(Location((0, 0, neck))), rod(thread, top - neck).moved(Location((0, 0, neck))))
    return cut(b, rod(D, C + 2).moved(Location((-C / 2 - 1, 0, 0), (0, 90, 0))))


@memo
def turnbuckle(af, length, d):
    """Hexagon body threaded right hand at one end and left hand at the other."""
    return cut(hexagon(af, length), rod(d, length + 2).moved(Location((0, 0, -1))))


@memo
def rear_tower(s, base, plate, gap, z0, xb, ub, zb, pin_d, rail):
    """Rear tower: twin plates that hold the lower link pin between them, cross ribs and base."""
    x0, x1, bt = base
    y = lambda a, c: (min(s * a, s * c), max(s * a, s * c))
    base_ = box(x0, x1, *y(700, 1100), z0 - bt, z0)
    prof = [(716, z0 - 1), (716, z0 + 24), (742, z0 + 330), (ub - 42, zb), (ub + 42, zb), (900, z0 + 330), (1084, z0 + 24), (1084, z0 - 1)]
    tw = []
    for sg in (1, -1):
        a = xb + sg * gap / 2 if sg > 0 else xb - gap / 2 - plate
        tw += [prism_yz([(s * u, z) for u, z in prof], a, a + plate), rod(84, plate).moved(frame((a, s * ub, zb), (1, 0, 0)))]
    xa, xc = xb - gap / 2 - plate, xb + gap / 2 + plate
    ribs = []
    for u in (822.0, 978.0):
        h = 300.0 if u < 900 else 190.0
        ribs.append(prism_xz([(x0 + 14, z0 - 1), (x0 + 14, z0 + 26), (xa + 1, z0 + h), (xa + 1, z0 - 1)], *y(u - 8, u + 8)))
        ribs.append(prism_xz([(xc - 1, z0 - 1), (xc - 1, z0 + h * 0.6), (x1 - 4, z0 + 22), (x1 - 4, z0 - 1)], *y(u - 8, u + 8)))
        ribs.append(box(xa + plate - 1, xc - plate + 1, *y(u - 8, u + 8), z0 - 1, z0 + h))
    parts = [base_, *tw, *ribs]
    if rail:                                                                                # end post for the service rail
        zr, ur, holes_ = rail
        parts += [box(x0, x0 + 14, *y(ur - 60, ur + 60), z0 - 1, zr + 80), prism_xz([(x0 + 13, zr - 40), (xa + 1, zr - 40), (xa + 1, zr + 40), (x0 + 13, zr + 40)], *y(ur - 6, ur + 6))]
    t = fuse(*parts)
    cuts = [rod(33, bt + 10).moved(Location((4590.0, s * u, z0 - bt - 5))) for u in (750.0, 1050.0)]
    cuts += [rod(pin_d, 200).moved(frame((xb - 100, s * ub, zb), (1, 0, 0)))]
    if rail:
        cuts += [rod(13.5, 40).moved(frame((x0 - 5, s * (ur + dy), zr + dz), (1, 0, 0))) for dy, dz in holes_]
    return cut(t, *cuts)


def u_shim(w, l, t, slots):
    """Slotted shim: slides in round the bolts without taking them out."""
    b = box(-w / 2, w / 2, -l / 2, l / 2, 0, t)
    return cut(b, *[fuse(rod(34, t + 2).moved(Location((x, y, -1))), box(min(x, sx * w), max(x, sx * w), y - 17, y + 17, -1, t + 1)) for x, y, sx in slots])


# ================================================================ build
def mounts(s: Sub):
    s.say("Standing the engine on its mounts: two front towers take the weight, the pull and the twist.")
    zc = ZC
    for side, nm in ((1, "right"), (-1, "left")):
        ex = (0, side * 900, 0)
        o = OUT(side)
        pipe = FT["pipe"] if side < 0 else None
        rail = (RAIL["z"], RAIL["u"], RAIL["bolt"], N4_Y) if side < 0 else None
        tw = front_tower(side, FT["base"], FT["web_t"], FT["end_t"], FT["z_top"], FT["cap"], FT["inner"], FT["outer"], FT["z0"], FT["u_brg"], FT["head"], pipe, GE, 26.0, rail)
        s.add(f"Front engine tower, {nm}", tw, mat="A572-50", explode=ex, pn=f"EE-FT-{nm[0].upper()}",
              note=("Holds the engine lengthways and sideways. Stays in place when the engine is changed." if side > 0 else
                    "Holds the engine lengthways; the pin can slide in its bearing. Undo four bolts and draw this tower out to the left for an engine change. The sleeve lets the oil supply pipe through."))
        s.std("EE-SHIM-F", "Shim, front tower, 3 mm stainless", lambda: u_shim(400, 400, SHIM, [(-150, -150, -1), (-150, 150, -1), (150, -150, 1), (150, 150, 1)]), Location((XF, side * 900, L.BASE_TOP)), mat="304L", explode=ex,
              note="Ground to thickness at line-up. Sets the height of the engine shaft.")
        bolts(s, 30, [Location((XF + a, side * (900 + c), FT["z0"])) for a in (-150, 150) for c in (-150, 150)], 50 + SHIM, L=110, nut=False, grade="8.8", explode=ex)
        # trunnion
        fixed = side > 0
        f = frame((XF, 0, zc), o, (1, 0, 0))
        s.add(f"Front trunnion, {nm}, {'holds sideways' if fixed else 'free sideways'}", trunnion(side, fixed, PIN_D, EAR_X, EAR_U, EAR_Z, FT["u_brg"], GE[2]), mat="17-4PH", explode=(0, side * 420, 0),
              note="Fits the 80 mm bore in the front frame boss, so the bolts only clamp it. The arm carries the two links that hold up the accessory gearbox.")
        bolts(s, 12, [f * Location((54 * math.cos(a), 54 * math.sin(a), 584)) for a in np.radians(np.arange(22.5, 360, 45))], 24, L=50, nut=False, cap=True, washers=False, grade="12.9", explode=(0, side * 480, 0))
        spherical(s, "EE-GE70", GE, f * Location((0, 0, FT["u_brg"])), f * Location((0, 0, FT["u_brg"])), explode=(0, side * 700, 0), note="Lined with PTFE fabric. Lets the engine tilt a little and turn on the pin without bending the tower.")
        end = FT["u_brg"] + GE[2] / 2 + (0.0 if fixed else 8.5)
        s.std("EE-RET70", "Trunnion retaining plate", lambda: cut(rod(88, 10), *[rod(11, 12).moved(Location((22 * math.cos(a), 22 * math.sin(a), -1))) for a in np.radians((90, 210, 330))]), f * Location((0, 0, end)), mat="42CrMo4", explode=(0, side * 1000, 0),
              note="On the right it clamps the ball to the pin. On the left there is 8 mm of play each way, so the frame can grow sideways as it warms.")
        bolts(s, 10, [f * Location((22 * math.cos(a), 22 * math.sin(a), end + 10)) for a in np.radians((90, 210, 330))], 10, L=30, nut=False, cap=True, washers=False, grade="10.9", explode=(0, side * 1080, 0))
        cov = fuse(tube(150, 97, 8).moved(Location((0, 0, 660))), tube(104.9, 97, 10.5).moved(Location((0, 0, 650))))
        cov = cut(cov, *[rod(9, 20).moved(Location((64 * math.cos(a), 64 * math.sin(a), 655))) for a in np.radians((0, 60, 120, 180, 240, 300))])
        s.std("EE-COV70", "Bearing cover ring", lambda: cov, f, mat="42CrMo4", explode=(0, side * 860, 0), note="Holds the outer ring of the bearing in the tower head.")
        bolts(s, 8, [f * Location((64 * math.cos(a), 64 * math.sin(a), 668)) for a in np.radians((0, 60, 120, 180, 240, 300))], 8, L=25, nut=False, cap=True, washers=False, grade="8.8", explode=(0, side * 940, 0))

    s.say("Hanging the back of the engine on two links that lean as it grows 9 mm longer when hot.")
    for side, nm in ((1, "right"), (-1, "left")):
        ex = (0, side * 900, 0)
        top, bot = (XR, side * R_LUG, zc), (XB, side * UB, ZB)
        s.add(f"Rear engine tower, {nm}", rear_tower(side, RT["base"], RT["plate"], RT["gap"], RT["z0"], XB, UB, ZB, GR[0], (RAIL["z"], RAIL["u"], RAIL["bolt"]) if side < 0 else None), mat="A572-50", explode=ex,
              note="Only carries the lower pin of the link. It never pushes the engine lengthways." + (" Comes out with the left front tower for an engine change." if side < 0 else ""))
        s.std("EE-SHIM-R", "Shim, rear tower, 3 mm stainless", lambda: u_shim(306, 400, SHIM, [(-103, -150, -1), (-103, 150, -1)]), Location((4693.0, side * 900, L.BASE_TOP)), mat="304L", explode=ex)
        bolts(s, 30, [Location((4590.0, side * u, RT["z0"])) for u in (750.0, 1050.0)], 35 + SHIM, L=90, nut=False, grade="8.8", explode=ex)
        z = unit(top, bot)
        fu = frame(top, z, (1, 0, 0))                                                        # from the engine lug down the link
        fd = frame(bot, tuple(-q for q in z), (1, 0, 0))
        link_ex = (0, side * 500, 0)
        s.std("EE-FORK", "Rear link, upper fork end", lambda: rear_fork(30.9, 27.0, 19.0, 15.0, 74.0, 26.0, 36.0, 74.0), fu, mat="A286", explode=link_ex, note="Straddles the lug on the turbine rear frame. A286 because the lug runs at about 450 C.")
        s.std("EE-EYE", "Rear link, lower eye end", lambda: rear_eye(GR[1] + 0.2, GR[2], 76.0, 20.0, 36.0, 142.0, 48.0), fd, mat="42CrMo4", explode=link_ex)
        spherical(s, "EE-GE30", GR, frame(bot, (1, 0, 0)), frame(bot, (1, 0, 0)), explode=link_ex)
        s.std("EE-TBK", "Rear link, turnbuckle body", lambda: turnbuckle(55.0, 170.0, 36.0), fu * Location((0, 0, 122.0)), mat="42CrMo4", explode=link_ex,
              note="Right hand thread at one end, left hand at the other. Turning it sets how much weight each link carries.")
        s.std("EE-LN36", "Lock nut M36", lambda: cut(hexagon(55, 18), rod(36, 20).moved(Location((0, 0, -1)))), [fu * Location((0, 0, 103.8)), fu * Location((0, 0, 292.2))], mat="8.8", explode=link_ex)
        s.std("EE-SP30", "Spacer, lug bearing", lambda: tube(38, 30, 4.8), [frame(top, (sg, 0, 0)) * Location((0, 0, 14.1)) for sg in (1, -1)], mat="A286", explode=link_ex, note="Fills the gap between the ball and the fork, so the fork stays clear of the lug.")
        s.std("EE-SP30B", "Spacer, lower bearing", lambda: tube(40, 30, 4.9), [frame(bot, (sg, 0, 0)) * Location((0, 0, 11.05)) for sg in (1, -1)], mat="42CrMo4", explode=link_ex)
        pin = lambda n: fuse(rod(30, n), rod(40, 8).moved(Location((0, 0, -8))))
        s.std("EE-PIN30U", "Rear link pin, upper", lambda: cut(pin(80), rod(8, 80).moved(Location((0, 40, 74), (90, 0, 0)))), frame((XR - 34.35, *top[1:]), (1, 0, 0)), mat="IN718", explode=(-160, side * 500, 0), note="Pull this pin and the link folds down clear of the engine.")
        s.std("EE-PIN30L", "Rear link pin, lower", lambda: cut(pin(84), rod(8, 80).moved(Location((0, 40, 78), (90, 0, 0)))), frame((XB - 36.05, *bot[1:]), (1, 0, 0)), mat="42CrMo4", explode=(-160, side * 700, 0))
        cot = [frame((XR - 34.35 + 74, top[1], top[2]), (0, 0, 1)) * Location((0, 0, -20)), frame((XB - 36.05 + 78, bot[1], bot[2]), (0, 0, 1)) * Location((0, 0, -20))]
        s.std("EE-LOCK8", "Pin locking bolt 8 mm", lambda: fuse(rod(8, 40), rod(13, 5).moved(Location((0, 0, 40)))), cot, mat="A2-70", explode=(160, side * 500, 0))

    # service rail between the two left towers
    r = RAIL
    x0, x1 = r["x"]
    rl = fuse(hss(r["a"], r["a"], r["t"], x1 - x0 - 24).moved(frame((x0 + 12, -r["u"], r["z"]), (1, 0, 0), (0, 1, 0))), *[cut(box(a, a + 12, -r["u"] - 48, -r["u"] + 48, r["z"] - 78, r["z"] + 78), *[rod(13.5, 20).moved(frame((a - 2, -r["u"] + dy, r["z"] + dz), (1, 0, 0))) for dy, dz in r["bolt"]]) for a in (x0, x1 - 12)])
    s.add("Service pipe rail", rl, mat="A500C", explode=(0, -900, 0), note="Carries the six pipes near their flanges. Bolted between the two left towers, and comes out with them for an engine change.")
    bolts(s, 12, [frame((x0 + 12, -r["u"] + dy, r["z"] + dz), (1, 0, 0)) for dy, dz in r["bolt"]], 12, L=35, nut=False, grade="8.8", explode=(0, -900, 0))
    bolts(s, 12, [frame((x1 - 12, -r["u"] + dy, r["z"] + dz), (-1, 0, 0)) for dy, dz in r["bolt"]], 26, grade="8.8", explode=(0, -900, 0))
