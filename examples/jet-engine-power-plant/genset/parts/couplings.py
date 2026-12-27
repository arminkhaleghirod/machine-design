"""Shaft couplings: the dry flexible disc coupling from the pinion to the engine, the one from the wheel to the generator, and their guards.

Each end of a coupling is drawn once, with X measured from the shaft flange face toward the middle of the coupling, and then placed at both ends.
A disc pack is bolted alternately to the adapter on the shaft and to the spacer between the shafts, so it passes torque in its own plane and
bends easily out of it. If a pack ever broke, the bolt heads running in clearance holes and the anti-flail ring keep the spacer in place.
"""
from __future__ import annotations

from ..kit import *
from .. import layout as L
from .gearbox import GUARD_HS, GUARD_LS, HS_FLANGE_T, NUT_HIGH, WHEEL_FLANGE_T, Lite, axial, disc, pol, reach, sector, spin, strong_nuts, strong_studs, write_spin

ZC = L.Z_CL
AX_HS, AX_LS = Location((0, L.Y_ENG, ZC)), Location((0, L.Y_GEN, ZC))
TURN = Location((0, 0, 0), (0, 0, 180))
HS_ENDS = {"gearbox end": AX_HS * Location((L.HS_FLANGE_X, 0, 0)), "engine end": AX_HS * Location((L.ENG_DRIVE_X, 0, 0)) * TURN}
LS_ENDS = {"gearbox end": AX_LS * Location((L.LS_FLANGE_X, 0, 0)) * TURN, "generator end": AX_LS * Location((L.GEN_FLANGE_X, 0, 0))}

# Sizes, mm. u is the distance from the shaft flange face. Bolts 0, 2, 4, 6 hold a pack to the adapter, bolts 1, 3, 5, 7 to the spacer.
# d_wash must stay smaller than d_clear: as a pack flexes, each clamp washer moves into the clearance hole facing it.
HS = dict(r_bolt=148.0, d=24, n=8, r_rim=180.0, u_back=70.0, u_front=94.0, wash=8.0, pack=12.0, rim=22.0, gap=6.0, ring=8.0, r_lobe=27.0, w_link=40.0, d_bush=36.0, d_wash=46.0,
          d_clear=52.0, d_sleeve=40.0, lam=0.4)
LS = dict(r_bolt=330.0, d=30, n=8, r_rim=373.0, u_back=14.0, u_front=44.0, wash=8.0, pack=16.0, rim=28.0, gap=8.0, ring=10.0, r_lobe=36.0, w_link=48.0, d_bush=44.0, d_wash=58.0,
          d_clear=66.0, d_sleeve=50.0, lam=0.4)
for q in (HS, LS):
    q["u_pack"] = q["u_front"] + q["wash"]
    q["u_rim"] = q["u_pack"] + q["pack"] + q["wash"]
    q["u_ring"] = q["u_rim"] + q["rim"] + q["gap"]
ENGINE_FLANGE_T, GEN_FLANGE_T = 28.0, 60.0             # thickness of the shaft flanges the studs pass through; those of pinion and wheel come from the gearbox
HS_EMBED, LS_EMBED = 31.0, 43.0                         # thread in the adapters: 1 mm short of their full thickness
HS_SHELL, LS_SHELL = 224.0, 398.0                       # inside radius of the guards
LS_END, LS_LIP, GEN_SHAFT = -1462.0, 200.0, 170.0       # the low speed guard reaches past the nuts on the generator flange and closes in round the shaft, whose radius is 170
HS_TUBE, LS_TUBE = (120.0, 95.0), (L.LS_SPACER[0] / 2, L.LS_SPACER[1] / 2)


def ang(q, odd):
    return [360 / q["n"] * i for i in range(int(odd), q["n"], 2)]


@memo
def disc_pack(r, n, r_lobe, w, t, d):
    """Laminated ring: a lobe round every bolt, joined by straight links."""
    p = [axial(0, t, *pol(r, 360 / n * i), 2 * r_lobe) for i in range(n)]
    half = r * math.sin(math.pi / n)
    mid = r * math.cos(math.pi / n)
    p += [box(0, t, mid - w / 2, mid + w / 2, -half, half).moved(spin(360 / n * (i + 0.5))) for i in range(n)]
    return cut(fuse(*p), *[axial(-1, t + 1, *pol(r, 360 / n * i), d) for i in range(n)])


@memo
def hs_adapter(fl, q_bolt, r_rim, u_back, u_front, n, d_clear, d_bolt):
    """Adapter on the high speed shaft flange: flange with tapped holes, neck, and the flange that carries the disc pack."""
    o, sp = fl["od"] / 2, fl["spigot"] / 2
    a = rev([(-5, 72), (-5, sp - 1), (-4, sp), (0, sp), (0, o - 1.5), (1.5, o), (32, o), (32, 104), (u_back, 104), (u_back, r_rim - 1.5), (u_back + 1.5, r_rim), (u_front - 1.5, r_rim),
             (u_front, r_rim - 1.5), (u_front, 78), (8, 78), (2, 72)], radii={7: 6, 8: 6})
    a = cut(a, *[axial(-1, 33, *pol(fl["bc"] / 2, 360 / fl["bolts"] * i), fl["d"]) for i in range(fl["bolts"])])
    return cut(a, *[axial(u_back - 1, u_front + 1, *pol(q_bolt, 360 / n * i), d_clear if i % 2 else d_bolt + 0.2) for i in range(n)])


@memo
def ls_adapter(fl, q_bolt, r_rim, u_back, u_front, n, d_clear, d_bolt):
    """Adapter ring on the low speed shaft flange. Studs screw into it, so its front face is flush and the spacer can use the full length."""
    sp = fl["spigot"] / 2
    a = rev([(0, sp + 0.03), (0, 288), (2, 290), (u_back, 290), (u_back, r_rim - 2), (u_back + 2, r_rim), (u_front - 2, r_rim), (u_front, r_rim - 2), (u_front, sp + 0.03)], radii={3: 5})
    a = cut(a, *[axial(-1, u_front + 1, *pol(fl["bc"] / 2, 360 / fl["bolts"] * i), fl["d"]) for i in range(fl["bolts"])])
    return cut(a, *[axial(u_back - 1, u_front + 1, *pol(q_bolt, 360 / n * i), d_clear if i % 2 else d_bolt + 0.2) for i in range(n)])


def _rim_holes(span, u0, u1, r, n, d_clear, d_bolt):
    """Bolt holes of a spacer rim at both ends of a spacer drawn from u = 0 to span. The far end is the near end turned about the vertical axis."""
    near = [axial(u0 - 1, u1 + 1, *pol(r, 360 / n * i), d_bolt + 0.2 if i % 2 else d_clear) for i in range(n)]
    return near + [h.moved(Location((span, 0, 0)) * TURN) for h in near]


@memo
def hs_spacer(span, u_rim, rim, r_rim, tube_r, r, n, d_clear, d_bolt):
    """Spacer tube with a rim at each end, one piece."""
    ro, ri = tube_r
    u1 = u_rim + rim
    pts = [(u_rim, ri), (u_rim, r_rim - 1.5), (u_rim + 1.5, r_rim), (u1 - 1.5, r_rim), (u1, r_rim - 1.5), (u1, ro)]
    s = rev(pts + [(span - a, b) for a, b in pts[::-1]], radii={5: 6, 6: 6})
    return cut(s, *_rim_holes(span, u_rim, u1, r, n, d_clear, d_bolt))


@memo
def ls_spacer(span, u_start, u_rim, rim, r_rim, tube_r, r, n, d_clear, d_bolt):
    """Tuned spacer. The rims are dished back over the adapters, so the tube twists over nearly the whole distance between the shafts."""
    ro, ri = tube_r
    u1 = u_rim + rim
    pts = [(u_start, ri), (u_start, 170), (u_start + 2, 174), (u_rim, 286), (u_rim, r_rim - 2), (u_rim + 2, r_rim), (u1 - 2, r_rim), (u1, r_rim - 2), (u1, 292), (u_start + 23, 180), (u_start + 23 + 10, ro)]
    s = rev(pts + [(span - a, b) for a, b in pts[::-1]], radii={2: 4, 3: 6, 8: 6, 9: 14, 10: 14, 11: 14, 12: 14, 13: 6, 18: 6, 19: 4})
    return cut(s, *_rim_holes(span, u_rim, u1, r, n, d_clear, d_bolt))


def flail_ring(q, r_in):
    """Ring behind the spacer rim, carried on the four adapter bolts."""
    c = disc(0, q["ring"], q["r_rim"] - 2, r_in)
    return cut(c, *[axial(-1, q["ring"] + 1, *pol(q["r_bolt"], a), q["d"] + 0.2) for a in ang(q, 0)], *[axial(-1, q["ring"] + 1, *pol(q["r_bolt"], a), q["d_clear"]) for a in ang(q, 1)])


def coupling(s: Sub, tag, q, ends, adapter, spacer, span, r_ring, spread, spec, tube_mat, stud_d, notes):
    """One complete coupling. spread(end sign, layer) gives the pull-apart move of each layer."""
    P = lambda e, a, u=0.0: e * Location((u, *pol(q["r_bolt"], a)))
    sg = {k: (-1 if i == 0 else 1) for i, k in enumerate(ends)} if tag == "High speed" else {k: (1 if i == 0 else -1) for i, k in enumerate(ends)}
    lam = int(round(q["pack"] / q["lam"]))
    pack = disc_pack(q["r_bolt"], q["n"], q["r_lobe"], q["w_link"], q["pack"], q["d_bush"] + 0.2)
    d, h = q["d"], q["d"] + 0.4
    hole = lambda od, t: tube(od, h, t).moved(frame((0, 0, 0), (1, 0, 0)))
    ring = flail_ring(q, r_ring)
    fit, loose = d + 0.2, d + 0.4                                   # holes to draw free of their bolts on screen
    s.add(f"{tag} spacer", spacer, list(ends.values())[0], mat=tube_mat, explode=spread(0, 0), note=notes["spacer"], tol=0.5, snug=(fit,))
    for nm, e in ends.items():
        sd = sg[nm]
        s.add(f"{tag} adapter, {nm}", adapter, e, mat="42CrMo4", explode=spread(sd, 4), note=notes["adapter"], snug=(fit, stud_d))
        s.add(f"{tag} disc pack, {nm}", pack, e * Location((q["u_pack"], 0, 0)), mat="304L", spec=spec, explode=spread(sd, 2), snug=(q["d_bush"] + 0.2,),
              note=f"{lam} sheets of {q['lam']} mm spring steel. Stiff in twist, soft in bending, and needs no oil. It takes up the engine's growth and any misalignment.")
        s.add(f"{tag} pack bushing, {nm}", hole(q["d_bush"], q["pack"]), [P(e, a, q["u_pack"]) for a in ang(q, 0) + ang(q, 1)], mat="42CrMo4", explode=spread(sd, 2), snug=(loose,))
        s.add(f"{tag} pack washer, {nm}", hole(q["d_wash"], q["wash"]), [P(e, a, u) for a in ang(q, 0) + ang(q, 1) for u in (q["u_front"], q["u_pack"] + q["pack"])], mat="42CrMo4", explode=spread(sd, 2), snug=(loose,),
              note="Rounded clamp washer. It spreads the clamping load so the thin sheets do not crack at the bolt.")
        s.add(f"{tag} bolt sleeve, {nm}", hole(q["d_sleeve"], q["u_ring"] - q["u_rim"]), [P(e, a, q["u_rim"]) for a in ang(q, 0)], mat="42CrMo4", explode=spread(sd, 1), snug=(loose,))
        s.add(f"{tag} anti-flail ring, {nm}", ring, e * Location((q["u_ring"], 0, 0)), mat="42CrMo4", explode=spread(sd, 1), snug=(fit,),
              note="Never touched in normal running. If a disc pack broke, this ring and the bolts through it would hold the spacer on its axis.")
        # adapter bolts: head behind the adapter, nut outside the anti-flail ring. spacer bolts: head in the adapter's clearance hole, nut behind the spacer rim
        back = lambda a, u: e * frame((u, *pol(q["r_bolt"], a)), (-1, 0, 0))
        g1, g2 = q["u_ring"] + q["ring"] - q["u_back"], q["u_rim"] + q["rim"] - q["u_front"]
        _pack_bolts(s, d, [back(a, q["u_back"]) for a in ang(q, 0)], g1, spread(sd, 3), tag)
        _pack_bolts(s, d, [back(a, q["u_front"]) for a in ang(q, 1)], g2, spread(sd, 3), tag)


def _pack_bolts(s, d, seat, grip, ex, tag):
    """Fitted bolt with a washer and nut on the far side only."""
    ln = 5 * math.ceil((grip + ISO[d][5] + NUT_HIGH[d] + 1.2 * ISO[d][0]) / 5)
    s.std(f"FB-M{d}x{ln}-12.9", f"Fitted bolt M{d} x {ln}, reamed shank", lambda: hex_bolt(d, ln), seat, mat="12.9", explode=ex, note="Turned shank in a reamed hole.")
    strong_nuts(s, d, [flip(q, grip) for q in seat], "12.9", ex)


def flange_seats(end, fl, t):
    """Nut seats on the back of a shaft flange of thickness t. The first is on +Y; with a count that divides by four there is one straight up as well."""
    return [end * frame((-t, *pol(fl["bc"] / 2, 360 / fl["bolts"] * i)), (-1, 0, 0)) for i in range(fl["bolts"])]


def high_speed(s: Sub):
    s.say("Building the high speed coupling: a hollow shaft 1.5 m long between two packs of thin steel discs.")
    q, fl, span = HS, dict(L.HS_FLANGE), L.ENG_DRIVE_X - L.HS_FLANGE_X
    ad = hs_adapter(fl, q["r_bolt"], q["r_rim"], q["u_back"], q["u_front"], q["n"], q["d_clear"], q["d"])
    sp = hs_spacer(span, q["u_rim"], q["rim"], q["r_rim"], HS_TUBE, q["r_bolt"], q["n"], q["d_clear"], q["d"])
    spread = lambda sd, layer: (sd * 160.0 * layer, -1300.0, 0)
    coupling(s, "High speed", q, HS_ENDS, ad, sp, span, 128.0, spread, "AISI 301 full hard stainless strip, ASTM A666", "42CrMo4", fl["d"],
             dict(spacer="Tube 240 outside, 190 bore, thick on purpose: it keeps the engine's own twisting mode clear of running speed. Carries 25 MW at 5,011 rpm. The two disc packs share up to 4 mm of growth between cold and hot, in either direction.",
                  adapter="Fits the shaft flange on a spigot. The studs screw into it, so the nuts are on the shaft side where a spanner fits."))
    for nm, t in (("gearbox end", HS_FLANGE_T), ("engine end", ENGINE_FLANGE_T)):
        strong_studs(s, fl["d"], flange_seats(HS_ENDS[nm], fl, t), t, HS_EMBED, "12.9", spread(-1 if nm == "gearbox end" else 1, 5))


LS_U0 = 52.0                                            # where the low speed tube starts, 8 mm clear of the adapter


def low_speed(s: Sub):
    s.say("Building the low speed coupling. Its tube is a tuned spring that keeps the shaft line from resonating.")
    q, fl, span = LS, dict(L.LS_FLANGE), L.LS_FLANGE_X - L.GEN_FLANGE_X
    ad = ls_adapter(fl, q["r_bolt"], q["r_rim"], q["u_back"], q["u_front"], q["n"], q["d_clear"], q["d"])
    sp = ls_spacer(span, LS_U0, q["u_rim"], q["rim"], q["r_rim"], LS_TUBE, q["r_bolt"], q["n"], q["d_clear"], q["d"])
    spread = lambda sd, layer: (sd * 150.0 * layer, 1500.0, 0)
    coupling(s, "Low speed", q, LS_ENDS, ad, sp, span, 300.0, spread, "AISI 301 full hard stainless strip, ASTM A666", "42CrMo4", fl["d"],
             dict(spacer="Tube 320 outside, 290 bore. The wall is chosen for its twist, not its strength: it puts the first twist frequency at 25 Hz, below the 30 Hz of the generator. Do not replace it with a thicker one.",
                  adapter="Stays on the shaft when the spacer is lifted out. The studs screw into it, which leaves its front face flush."))
    for nm, t in (("gearbox end", WHEEL_FLANGE_T), ("generator end", GEN_FLANGE_T)):
        strong_studs(s, fl["d"], flange_seats(LS_ENDS[nm], fl, t), t, LS_EMBED, "10.9", spread(1 if nm == "gearbox end" else -1, 5))


# ================================================================ guards
def _shell(x0, x1, r, t, a0, a1, tabs, tab_r, slots, rings, r_ring, lip):
    """Half of a round guard about X: rolled sheet, joint flanges along both edges, end tabs, stiffening rings and vent slots."""
    p = [sector(x0, x1, r, r + t, a0, a1)]
    for a, sg in ((a0, 1), (a1, -1)):                                           # joint flanges, 4 thick, just inside the joint plane
        p.append(box(x0, x1, r + t - 0.5, r + t + 26, 0 if sg > 0 else -4, 4 if sg > 0 else 0).moved(spin(a)))
    d0 = min(x0, x1, key=abs)
    sx = 1 if x1 > 0 else -1
    for a in tabs:
        p.append(box(d0 if sx > 0 else d0 - 4, d0 + 4 if sx > 0 else d0, r + 1, tab_r + 18, -20, 20).moved(spin(a)))
    e = math.degrees(6 / (r + t))
    p += [sector(x - 2.5, x + 2.5, *sorted((r + t / 2, r_ring)), a0 + e, a1 - e) for x in rings]          # outside the sheet, or inside it when r_ring is the smaller
    if lip:
        p.append(sector(lip[0], lip[1], lip[2], r + 0.5, a0, a1))
    g = fuse(*p)
    g = cut(g, *[axial(d0 - 6, d0 + 6, *pol(tab_r, a), 13.5) for a in tabs])
    return cut(g, *[box(x - w / 2, x + w / 2, r - 3, r + t + 3, -7, 7).moved(spin(a)) for x, w, a in slots])


@memo
def guard(x0, x1, r, t, split, tabs, tab_r, slots, rings, r_ring, lip, bolt_x):
    """Both halves of a guard. split: angle of the joint plane."""
    pick = lambda lst, lo, get: tuple(q for q in lst if (get(q) - split) % 360 < 180) if lo == 0 else tuple(q for q in lst if (get(q) - split) % 360 >= 180)
    out = []
    for k in (0, 1):
        g = _shell(x0, x1, r, t, split + 180 * k, split + 180 * (k + 1), pick(tabs, k, lambda a: a), tab_r, pick(slots, k, lambda q: q[2]), rings, r_ring, lip)
        locs = [Location((x, *pol(r + t + 14, a))) * Location((0, 0, 0), (a, 0, 0)) for x in bolt_x for a in (split, split + 180)]
        out.append(cut(g, *[rod(9, 16).moved(q * Location((0, 0, -8))) for q in locs]))
    return Compound(children=out)


def guards(s: Sub):
    s.say("Putting guards over the couplings so nobody can touch a turning shaft.")
    ls_x, hs_x = -690.0, 690.0
    # ---- low speed, on the gearbox end wall
    split = 45.0
    x1 = LS_END
    slots = tuple((x, 90.0, a) for x in (-790.0, -950.0, -1110.0, -1240.0, -1370.0) for a in [75 + 12 * i for i in range(10)] + [255 + 12 * i for i in range(10)])
    bx = (-740.0, -870.0, -1030.0, -1180.0, -1305.0, -1435.0)
    g = guard(x1, ls_x, LS_SHELL, 2.0, split, tuple(a for _, a in GUARD_LS), GUARD_LS[0][0], slots, (-1030.0,), LS_SHELL - 28, (x1, x1 + 3, LS_LIP), bx).solids()
    top, bot = sorted(g, key=lambda q: q.center().Y - q.center().Z)
    ex = (0, -700, 1100)
    s.add("Low speed coupling guard, removable half", top, AX_LS, mat="GALV", finish="yellow", cover=True, explode=ex, note="Split at 45 degrees so this half lifts off toward the walkway. Slots let out the warm air the coupling stirs up. A ring inside, between the two rims, keeps it round.")
    s.add("Low speed coupling guard, fixed half", bot, AX_LS, mat="GALV", finish="yellow", explode=(0, 700, -500), cover=True, note="Bolted to bosses on the gearbox end wall. It reaches over the generator flange, whose nuts turn as well, but does not touch the generator.")
    bolts(s, 12, [AX_LS * frame((ls_x - 4, *pol(r, a)), (-1, 0, 0)) for r, a in GUARD_LS], L=25, nut=False, explode=ex)
    _joint(s, AX_LS, [(x, a) for x in bx for a in (split, split + 180)], LS_SHELL + 2, ex)
    # ---- high speed, from the gearbox end wall to the plenum
    x1 = 1076.0
    slots = tuple((x, 60.0, a) for x in (790.0, 880.0, 970.0) for a in (60, 75, 90, 105, 120, 240, 255, 270, 285, 300))
    bx = (730.0, 880.0, 1040.0)
    g = guard(hs_x, x1, HS_SHELL, 3.0, 0.0, tuple(a for _, a in GUARD_HS), GUARD_HS[0][0], slots, (), 0.0, None, bx).solids()
    top, bot = sorted(g, key=lambda q: -q.center().Z)
    ex2 = (0, -250, 1100)
    s.add("High speed coupling guard, upper half", top, AX_HS, mat="GALV", finish="yellow", cover=True, explode=ex2, note="Covers the gap between the gearbox and the air intake. Beyond that the coupling runs inside a fixed tunnel.")
    s.add("High speed coupling guard, lower half", bot, AX_HS, mat="GALV", finish="yellow", cover=True, explode=(0, -250, -700))
    bolts(s, 12, [AX_HS * frame((hs_x + 4, *pol(r, a)), (1, 0, 0)) for r, a in GUARD_HS], L=25, nut=False, explode=ex2)
    _joint(s, AX_HS, [(x, a) for x in bx for a in (0.0, 180.0)], HS_SHELL + 3, ex2)
    s.add("Guard seal strip", cut(disc(1050, 1079.9, 233, 227.05), *[box(1049, 1076.5, -260, 260, -4.5, 4.5)]), AX_HS, mat="RUBBER", explode=(200, -250, 0), cover=True, note="Closes the last 4 mm to the intake wall without tying the gearbox to it.")
    for pn, it in s.items.items():
        if pn.startswith(("HB-M12x25", "W-M12", "HB-M8", "W-M8", "N-M8")):
            it.cover = it.dirty = True


def _joint(s, ax, places, r, ex):
    """M8 bolts along the joint flanges of a guard. The two 4 mm flanges meet on the joint plane."""
    locs = [ax * Location((x, *pol(r + 14, a))) * Location((0, 0, 0), (a, 0, 0)) * Location((0, 0, 4)) for x, a in places]
    bolts(s, 8, locs, grip=8, explode=ex)


# ================================================================ engineering checks
E_S, E_D, G_S, MU = 206000.0, 193000.0, 79300.0, 0.15               # MPa: steel, disc steel, shear; friction, dry machined faces
LIFE_GROWTH = 4.0                                                   # change in length between cold and hot that the high speed coupling must take, mm
SAFE = 2.0                                                          # on yield, for every stress under the fault torque
# low profile hydraulic wrenches that fit these nuts, from the maker's table: name, nose radius and width in mm, greatest torque in Nm
TOOL = {24: ("Enerpac W2000X with its 36 mm cassette", 31.0, 32.0, 2712.0), 42: ("Enerpac W4000X with its 65 mm cassette", 49.5, 40.9, 5424.0)}


def pack_numbers(q, torque):
    """Stress and stiffness of one disc pack. Only the pulled links carry torque, because a thin sheet cannot push."""
    r, n = q["r_bolt"] / 1000, q["n"]
    chord = 2 * r * math.sin(math.pi / n)
    free = chord - q["d_wash"] / 1000                               # between clamp washers
    a = q["w_link"] * q["pack"] * 1e-6
    pull = torque / (n / 2 * r * math.cos(math.pi / n))             # N in each pulled link
    ea = E_D * 1e6 * a / (free + 0.3 * q["d_wash"] / 1000)
    k_t = n / 2 * ea * (r * math.cos(math.pi / n)) ** 2             # N m / rad
    t = q["lam"] / 1000
    bend = lambda d: 3 * E_D * t * d / free**2                      # MPa for one bolt moved d metres out of plane
    stretch = lambda d: E_D * (d / free) ** 2 / 2
    i = q["pack"] / q["lam"] * q["w_link"] / 1000 * t**3 / 12
    force = lambda d: n * (12 * E_D * 1e6 * i / free**3 * d + E_D * 1e6 * a * (d / free) ** 3 / 2)
    return dict(pull=pull, stress=pull / a / 1e6, k_t=k_t, free=free, bend=bend, stretch=stretch, force=force)


def tube_k(od, idd, length):
    return 79.3e9 * math.pi / 32 * ((od / 1000) ** 4 - (idd / 1000) ** 4) / (length / 1000)


def series(*k):
    return 1 / sum(1 / v for v in k)


def disc_k(r0, r1, t):
    """Twist stiffness of a flat ring between two radii, mm."""
    return 4 * math.pi * 79.3e9 * t / 1000 / ((1000 / r0) ** 2 - (1000 / r1) ** 2)


def twist_model(s: Sub, b):
    """The shaft line rebuilt with the drawn shafts and couplings: masses, stiffness, twist frequencies and the torque peaks of a generator short circuit."""
    from ..calc import rotor, train
    from .gearbox import turning
    items = list(s.items.values())
    body = L.ENG_DRIVE_X - L.HS_FLANGE_X - 2 * HS["u_rim"]
    ls_t, hs_t = pack_numbers(LS, 1.0)["k_t"], pack_numbers(HS, 1.0)["k_t"]
    k_tube = tube_k(320, 290, 500 - 2 * LS_U0 - 2 * 10)             # the dished webs take hold about 10 mm in from each end
    k_web = disc_k(LS_TUBE[0], 290, 24)
    k_ls_c = series(k_tube, k_web, k_web, ls_t, ls_t)
    k_hs_c = series(tube_k(2 * HS_TUBE[0], 2 * HS_TUBE[1], body), hs_t, hs_t, tube_k(208, 156, 70), tube_k(208, 156, 70))
    props = {}
    for key, tag, y in (("hs", "High speed", L.Y_ENG), ("ls", "Low speed", L.Y_GEN)):
        own = [it for it in items if it.name.startswith(tag) and "guard" not in it.name]
        m, j, x = turning(own, y, lambda it: range(len(it.mats)))
        std = [it for it in items if it.pn.startswith(("FB-", "W-M24", "W-M30", "W-M42", "N-M24", "N-M30", "N-M42", "ST-"))]
        near = (lambda q: q[0, 3] > 0) if key == "hs" else (lambda q: q[0, 3] < 0)
        m2, j2, x2 = turning(std, y, lambda it: [i for i, q in enumerate(it.mats) if near(q)])
        props[key] = dict(mass=m + m2, j=j + j2, cg_x=(m * x + m2 * x2) / (m + m2))
    gb = BUILD / "gearbox" / "rotors.json"
    gear = json.loads(gb.read_text()) if gb.exists() else dict(pinion=dict(mass=747.0, j=10.1), wheel=dict(mass=4498.0, j=514.0))
    _, info = train.torsional()
    g = train.gears.GearSet()
    u = g.u
    k_ls = series(tube_k(700, 0, 550), tube_k(360, 0, 850), tube_k(400, 0, 55), tube_k(280, 0, 265), tube_k(330, 0, 210 - WHEEL_FLANGE_T), k_ls_c)       # generator end as in calc/train.py, then the wheel shaft
    k_hs = series(tube_k(260, 60, 51), tube_k(220, 60, 260), tube_k(205, 60, 184 - HS_FLANGE_T), k_hs_c, tube_k(190, 100, 650))                       # pinion shaft, coupling, engine front shaft
    mesh = 20e9 * g.b / 1000 * (g.db2 / 2000) ** 2
    J = [train.CAD["exciter"], info["j_gen"] + props["ls"]["j"] / 2, gear["wheel"]["j"] + props["ls"]["j"] / 2, (gear["pinion"]["j"] + props["hs"]["j"] / 2) * u**2, (train.CAD["lp_front"] + props["hs"]["j"] / 2) * u**2, train.CAD["lp_turbine"] * u**2]
    tr = rotor.Train(["exciter", "generator", "wheel", "pinion", "LP compressor", "LP turbine"], J, [tube_k(220, 0, 700), k_ls, mesh, k_hs * u**2, info["k_mid"] * u**2])
    fault, *_ = train.faults(tr)
    peak = {k: max(fault["three-phase"][k], fault["line-line"][k], b["faults"]["three-phase"][k]) for k in ("ls", "mesh", "hs")}
    props["ls"].update(k_twist=k_ls_c, k_tube=k_tube, k_web=k_web, k_pack=ls_t)
    props["hs"].update(k_twist=k_hs_c)
    out = {k: {a: float(v) for a, v in q.items()} for k, q in props.items()}
    out.update(twist_hz=[float(v) for v in tr.hz[1:]], peak={k: float(v) for k, v in peak.items()})
    (BUILD / "couplings" / "rotors.json").write_text(json.dumps(out, indent=1))
    return out


def checks(s: Sub):
    from ..calc import rotor
    from ..checks import Checks
    from .gearbox import AS_, CORE, FORGED, PROOF
    c = Checks("couplings")
    b = json.loads((BUILD / "basis.json").read_text(encoding="utf-8"))
    ld, u = b["gear"]["loads"], b["gear"]["u"]
    t1, t2 = ld["t1"], ld["t2"]                                     # N m at 25 MW
    tw = twist_model(s, b)
    # The transient is linear, so its peaks scale with the load the fault strikes at. basis.json uses 22.8 MW (cold day, continuous). Here it is 25 MW, the generator nameplate and the control limit.
    pk = dict(hs=tw["peak"]["hs"] * t2 / u, ls=tw["peak"]["ls"] * t2)
    v_max = 5382.0

    # ------------------------------------------------ flanges held by friction. Both joints do the same job, so both have the same limits
    joints = (
        ("High speed", L.HS_FLANGE, "12.9", 0.75, pk["hs"], HS_EMBED, (("pinion flange", HS_FLANGE_T, 25.0, CORE[1]), ("adapter", 32.0, 24.0, 650.0), ("engine flange", ENGINE_FLANGE_T, 26.0, 600.0)),
         (102.5, 6.0), HS_FLANGE_T, L.HS_FLANGE_X - 690.0),
        ("Low speed", L.LS_FLANGE, "10.9", 0.70, pk["ls"], LS_EMBED, (("wheel flange", WHEEL_FLANGE_T, 43.0, FORGED[1]), ("adapter", LS["u_front"], 42.0, 650.0), ("generator flange", GEN_FLANGE_T, 43.0, 585.0)),
         (165.0, 25.0), WHEEL_FLANGE_T, -690.0 - L.LS_FLANGE_X))
    for nm, fl, gr, share, t_pk, eng, members, (r_neck, fillet), t_fl, room in joints:
        d, n = fl["d"], fl["bolts"]
        f = share * PROOF[gr] * AS_[d]
        c.add(f"{nm} flange: friction grip against the peak in a short circuit", n * f * MU * fl["bc"] / 2000 / t_pk, 1.5, "x", "min",
              f"{n} x M{d} class {gr} at {share*100:.0f} % of yield ({f/1000:.0f} kN each), friction {MU}, peak {t_pk/1000:.1f} kNm with the fault at 25 MW")
        pitch, d2 = ISO[d][0], d - 0.6495 * ISO[d][0]
        ds = d2 - 0.2887 * pitch                                    # stress diameter
        t_thr, t_nut = f * (0.159 * pitch + 0.578 * d2 * 0.12) / 1000, f * 0.12 * (0.95 * ISO[d][1] + d + 1) / 4 / 1000          # N m, friction 0.12 oiled
        eq = math.hypot(f / AS_[d], math.sqrt(3) * 16 * t_thr * 1000 / (math.pi * ds**3))
        c.add(f"{nm} studs: pull and twist together while the nut is turned", eq / PROOF[gr] * 100, 90, "% of yield", "max", f"{f/AS_[d]:.0f} MPa pull plus {t_thr:.0f} Nm in the thread, friction 0.12; VDI 2230 allows 90 %")
        c.add(f"{nm} adapter: shear in the stud threads", f / (0.5 * math.pi * d * eng), 650 * 0.577 / 1.25, "MPa", "max", f"{eng:.0f} mm of thread in 42CrMo4, half the cylinder effective, full preload")
        # stress left between the holes: the whole torque crosses the bolt circle in shear; a tapped hole is also wedged open by its thread
        worst = None
        for who, thick, hole, fy in members:
            lig = fl["bc"] * math.sin(math.pi / n) - hole
            tau = t_pk * 1000 / (fl["bc"] / 2 * thick * n * lig)
            hoop = f * math.tan(math.radians(30)) / (math.pi * d * eng) * hole / lig if who == "adapter" else 0.0
            vm = math.hypot(hoop, math.sqrt(3) * tau)
            if worst is None or vm / fy > worst[0] / worst[1]:
                worst = (vm, fy, who, lig, tau, hoop)
        vm, fy, who, lig, tau, hoop = worst
        c.add(f"{nm} flange: stress between the stud holes in a short circuit", vm, fy / SAFE, "MPa", "max",
              f"Worst is the {who}: {lig:.1f} mm between holes, {tau:.0f} MPa shear with friction between the faces ignored" + (f", {hoop:.0f} MPa from the threads wedging the holes open" if hoop else "") + f"; half of {fy:.0f} MPa yield")
        wa = math.pi / 4 * (ISO[d][4] ** 2 - max(m_[2] for m_ in members) ** 2)
        c.add(f"{nm} flange: pressure under the washers", f / wa, min(m_[3] for m_ in members if m_[0] != "adapter") / SAFE, "MPa", "max", f"300 HV washer {ISO[d][4]} mm outside; half the yield of the shaft flange")
        # room for the tool, on the back of the shaft flange
        name, nose, wide, top = TOOL[d]
        back = r_neck + max(0.0, fillet - math.sqrt(max(0.0, fillet**2 - max(0.0, fillet - ISO[d][5]) ** 2)))                     # shaft radius at the level of the nut seat
        gap = min(fl["bc"] * math.sin(math.pi / n) - ISO[d][1] / math.sqrt(3), fl["bc"] / 2 - back)
        c.add(f"{nm} studs: room round a nut for the tightening tool", gap, nose, "mm", "min", f"From the stud to the corner of the next nut and to the shaft, whichever is nearer. Nose radius of an {name}, good for {top:,.0f} Nm; the nut needs {t_thr + t_nut:,.0f}")
        c.add(f"{nm} studs: length behind the flange for the tightening tool", room - t_fl - ISO[d][5], wide, "mm", "min", "From the washer to the gearbox end cover; width of the same tool")
        nut = NUT_HIGH[d] if gr == "12.9" else ISO[d][3]
        end = math.ceil(eng + t_fl + ISO[d][5] + nut + 1.5 * pitch) - eng                       # from the flange face to the free end of the stud
        c.add(f"{nm} studs: a nut goes on with the flanges closed", room - end, nut, "mm", "min", "From the end of the stud to the gearbox end cover, against the height of the nut")
    c.add("High speed adapter: shear stress in the neck in a short circuit", 2 * pk["hs"] * 1000 * 104 / (math.pi * (104**4 - 78**4)), 650 * 0.577 / SAFE, "MPa", "max", "Neck 208 outside, 156 bore, 42CrMo4")
    c.add("Low speed adapter: shear stress in the ring in a short circuit", pk["ls"] * 1000 / (330 * (LS["u_front"] - LS["u_back"]) * (2 * math.pi * 330 - 4 * LS["d_clear"] - 4 * 30.2)), 650 * 0.577 / SAFE, "MPa", "max", "Through the row of pack bolt holes, 30 mm thick")
    c.add("High speed pack bolts: room for a spanner between their heads and the stud flange", HS["u_back"] - ISO[24][2] - 32.0, 15.0, "mm", "min", "The 16 studs end flush inside the 32 mm flange, so they never come near the pack bolts or bushings")

    # ------------------------------------------------ spacer tubes
    for nm, (ro, ri), t_pk, t_run in (("High speed", HS_TUBE, pk["hs"], t1), ("Low speed", LS_TUBE, pk["ls"], t2)):
        tau = lambda t: 2 * t * 1000 * ro / (math.pi * (ro**4 - ri**4))
        c.add(f"{nm} tube shear stress in a short circuit", tau(t_pk), 650 * 0.577 / SAFE, "MPa", "max", f"42CrMo4, half of shear yield; {tau(t_run):.0f} MPa at 25 MW")

    # ------------------------------------------------ disc packs
    hs, ls = pack_numbers(HS, pk["hs"]), pack_numbers(LS, pk["ls"])
    hs_r, ls_r = pack_numbers(HS, t1 * 1.1), pack_numbers(LS, t2 * 1.1)
    se, su = 240.0, 1275.0                                          # fretting fatigue limit and tensile strength of full hard 301
    for nm, q, run, tilt, ax in (("High speed", HS, hs_r, 0.10, LIFE_GROWTH / 2), ("Low speed", LS, ls_r, 0.10, 1.0)):
        alt = run["bend"](q["r_bolt"] / 1000 * math.radians(tilt))
        mean = run["stress"] + run["bend"](ax / 1000) + run["stretch"](ax / 1000)
        c.add(f"{nm} disc pack: fatigue safety", 1 / (alt / se + mean / su), 2.0, "", "min",
              f"Goodman: {run['stress']:.0f} MPa pull at 1.1 x 25 MW, {ax:.0f} mm endways per pack, {tilt} degree misalignment bending {alt:.0f} MPa each turn; fretting limit 240 MPa")
    for nm, q, n_, t_pk in (("High speed", HS, hs, pk["hs"]), ("Low speed", LS, ls, pk["ls"])):
        c.add(f"{nm} disc pack stress in a short circuit", n_["stress"], 965 / SAFE, "MPa", "max", "Pulled links only, against half of yield")
        c.add(f"{nm} pack bolts: shear in a short circuit", t_pk / (q["n"] / 2 * q["r_bolt"] / 1000) / (math.pi / 4 * q["d"] ** 2), 1100 * 0.577 / SAFE, "MPa", "max", "Fitted shanks carry it all, clamping friction ignored; half of shear yield")
    cap = lambda n_: 2 * next(d for d in np.arange(0.1, 30, 0.05) if n_["bend"](d / 1000) + n_["stretch"](d / 1000) > 300)
    c.add("High speed coupling: endways movement it can take each way", cap(hs), LIFE_GROWTH, "mm", "min", "Both packs together, bending plus stretch held to 300 MPa, against the whole 4 mm between cold and hot with no stretch set in when bolting up", "assumed")
    c.add("Disc packs: room for each clamp washer to move into the hole facing it", min((q_["d_clear"] - q_["d_wash"]) / 2 for q_ in (HS, LS)), 2.0, "mm", "min", "All round, tighter of the two couplings. Without it a pack could flex one way only")
    c.add("Low speed coupling: endways movement it can take each way", min(cap(ls), 6.0), 3.0, "mm", "min", "Held to 6 mm by the 8 mm gap between spacer and adapter, not by stress; generator shaft growth toward the gearbox under 2 mm", "assumed")
    push = hs["force"](LIFE_GROWTH / 2 / 1000) / 1000, ls["force"](3.0 / 2 / 1000) / 1000
    c.add("Both couplings: push on the thrust bearing with no movement relieved", sum(push), 50, "kN", "max", f"Bending plus stretch of 8 links in each pack: {push[0]:.0f} kN from the high speed coupling at 4 mm, {push[1]:.0f} from the low speed one at 3 mm. 50 kN is what the bearing was sized for")
    tilt = lambda n_, q: min(0.5, math.degrees(next(a for a in np.arange(0.0002, 0.05, 0.0001) if n_["bend"](q["r_bolt"] / 1000 * a) > 100)))
    c.add("High speed coupling: misalignment each pack can run with", tilt(hs, HS), 0.10, "deg", "min", f"100 MPa alternating, and not more than the usual catalogue limit of 0.5; equals {math.tan(math.radians(tilt(hs, HS)))*1276:.0f} mm of offset between the shafts")
    c.add("Low speed coupling: misalignment each pack can run with", tilt(ls, LS), 0.10, "deg", "min", "Same rule and same demand as the high speed coupling")
    c.add("Room between the high speed coupling and its guard and tunnel", HS_SHELL - HS["r_rim"], 25, "mm", "min", "Bore 448; space for air so windage does not heat it")
    tip = L.GEN_FLANGE_X - GEN_FLANGE_T - (math.ceil(LS_EMBED + GEN_FLANGE_T + ISO[42][5] + ISO[42][3] + 1.5 * ISO[42][0]) - LS_EMBED - GEN_FLANGE_T)         # free ends of the studs in the generator flange
    c.add("Room between the low speed coupling and its guard", min(LS_SHELL - LS["r_rim"], tip - LS_END - 3, LS_LIP - GEN_SHAFT), 25, "mm", "min",
          f"Least of {LS_SHELL - LS['r_rim']:.0f} round the rims, {tip - LS_END - 3:.0f} from the stud ends to the end plate and {LS_LIP - GEN_SHAFT:.0f} round the generator shaft; same demand as the high speed coupling")

    # ------------------------------------------------ spacer whirling
    def whirl(sec, disks, lo, hi):
        bm = rotor.Beam([(a / 1000, d / 1000, i / 1000, 1, 0) for a, d, i in sec], 0.04)
        for x, m, j in disks:
            bm.disk(x / 1000, m, j)
        k = np.eye(2) * 4e8                                         # disc pack radial stiffness, N/m
        modes = bm.damped_modes([(lo / 1000, k, np.zeros((2, 2))), (hi / 1000, k, np.zeros((2, 2)))], v_max, 6)
        return min(f for f, _ in modes)
    span = L.ENG_DRIVE_X - L.HS_FLANGE_X
    body = span - 2 * HS["u_rim"]
    n1 = whirl([(HS["rim"], 360, 2 * HS_TUBE[1]), (body - 2 * HS["rim"], 2 * HS_TUBE[0], 2 * HS_TUBE[1]), (HS["rim"], 360, 2 * HS_TUBE[1])], [(4, 7.0, 0.15), (body - 4, 7.0, 0.15)], 0, body)
    c.add("High speed tube whirling speed", n1, 1.2 * v_max, "rpm", "min", "Beam model with rims and pack hardware on the disc pack stiffness (4e8 N/m); 1.2 x the 5,382 rpm certified limit")
    l_ls = 500 - 2 * LS["u_rim"]
    n2 = whirl([(LS["rim"], 2 * LS["r_rim"], 600), (l_ls - 2 * LS["rim"], 320, 290), (LS["rim"], 2 * LS["r_rim"], 600)], [(4, 60.0, 5.0), (l_ls - 4, 60.0, 5.0)], 0, l_ls)
    c.add("Low speed tube whirling speed", n2, 1.2 * 1933, "rpm", "min", "Same method")

    # ------------------------------------------------ twist: this is what the low speed tube is for
    q, k_goal, hz = tw["ls"], series(tube_k(320, 290, 500), 4.5e8), np.array(tw["twist_hz"])
    c.add("Low speed coupling twist stiffness against the value the shaft line was tuned with", q["k_twist"] / k_goal, 1.0, "x", "max",
          f"Tube {q['k_tube']/1e6:.0f}, webs {q['k_web']/1e6:.0f} each, packs {q['k_pack']/1e6:.0f} each: {q['k_twist']/1e6:.1f} MN m/rad in all against {k_goal/1e6:.1f}. Softer is safe, stiffer moves toward 30 Hz")
    for nm, f in (("generator speed, 30 Hz", 30.0), ("engine speed, 83.5 Hz", b["speeds"]["lp"] / 60), ("60 Hz", 60.0), ("120 Hz", 120.0)):
        c.add(f"Twist frequency separation from {nm}", min(abs(hz / f - 1)) * 100, 10, "%", "min", "Six-mass model rebuilt with the drawn shafts and couplings: " + ", ".join(f"{v:.1f}" for v in hz[:4]) + " Hz")
    print("  rotating parts:", {k: {a: round(tw[k][a], 3) for a in ("mass", "j", "cg_x")} for k in ("hs", "ls")}, "twist modes", np.round(hz, 1), "peaks", {k: round(v, 3) for k, v in tw["peak"].items()})
    c.note(f"Rotating masses as drawn: high speed coupling {tw['hs']['mass']:.0f} kg, polar inertia {tw['hs']['j']:.2f} kg m2; low speed coupling {tw['ls']['mass']:.0f} kg, {tw['ls']['j']:.1f} kg m2. "
           f"Twist stiffness {tw['hs']['k_twist']/1e6:.2f} and {tw['ls']['k_twist']/1e6:.1f} MN m/rad.")
    c.note(f"Peak torque in a generator short circuit struck at 25 MW, with the drawn parts: {pk['ls']/1000:.0f} kNm at the low speed coupling ({tw['peak']['ls']:.2f} x full load), {tw['peak']['mesh']:.2f} x at the teeth, "
           f"{pk['hs']/1000:.1f} kNm at the high speed coupling ({tw['peak']['hs']:.2f} x). At the 22.8 MW of basis.json they are 9 % lower.")
    c.note(f"Tighten the {L.HS_FLANGE['bolts']} x M24 studs at each end of the high speed coupling to 75 % of yield, 291 kN each, in three rounds, with the flange faces dry and degreased. Measure the stretch of every stud: grip needs 277 kN and the stress limit allows 292, which a torque wrench cannot hold (about 1,090 Nm with oiled threads, but 20 % scatter). "
           "Behind the pinion flange a socket is too long: use a low profile hydraulic wrench, with the upper guard half off and the barring motor bringing each nut to the top.")
    c.note("Disc packs are drawn as solid packs of 30 and 40 sheets. The coupling maker must confirm the fatigue limit of the strip, the axial stiffness and the balance grade (API 671).")
    c.note("Set the flange distance of the high speed coupling to 1,500 mm cold, packs flat. It can then take 4 mm in either direction, so no stretch has to be set in.")
    c.note("The high speed coupling goes in and out through the tunnel with the engine rolled back. The low speed spacer lifts out between its adapters.")
    c.save()
    return c


def spinning(s: Sub):
    """Everything that lies wholly inside the shell of a guard turns; the guards, their bolts and the seal strip do not. The engine side has X above zero."""
    turns = {"lp": {}, "gen": {}}
    for it in s.items.values():
        for shaft, y0, shell, sg in (("lp", L.Y_ENG, HS_SHELL, 1), ("gen", L.Y_GEN, LS_SHELL, -1)):
            turns[shaft][it.pn] = ([i for i, (x, r) in enumerate(reach(it, y0)) if (r < shell - 5).all() and (sg * x > 0).all()], len(it.mats))
    write_spin(s.key, turns)


def build():
    s = Lite("couplings", "CP")
    high_speed(s)
    low_speed(s)
    guards(s)
    s.close()
    spinning(s)
    checks(s)
    return s


if __name__ == "__main__":
    build()
