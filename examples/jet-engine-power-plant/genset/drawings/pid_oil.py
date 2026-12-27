"""LO-201: piping and instrument diagram of the main oil system with the jacking oil set. Sizes and flows are read from the pipe model and calc/lube.py."""
from __future__ import annotations

import re

from .common import *
from ..calc import lube as H
from ._pid import Pid

LN = json.loads((BUILD / "lube" / "lines.json").read_text())


def nps(k):
    v = H.LINES[k][0] if k in H.LINES else None
    return f"NPS {v:g}".replace("0.75", "3/4")


def lpm(k):
    q = LN[str(k)]["lpm"]
    return f"{q:,.0f} L/min" if q else ""


def t(k, flow=True):
    return f"{k}, {nps(k)}" + (f", {lpm(k)}" if flow and lpm(k) else "")


def motor_tag(name):
    """Tag of a motor from the electrical load list, so that this sheet and the single line diagram agree."""
    from ..calc import electrical as E
    return next(q[0] for q in E.LOADS if q[1].lower() == name)


def draw():
    S = Sheet("LO-201", "Piping and instruments, main oil", size="A1", material="See line list", mass="Not applicable", treatment="Not applicable", tolerance="Not applicable", finish="Not applicable", scale="Not to scale")
    S.ts, S.schematic = 4.1, "ISA-5.1, ISO 10628-2"
    n = 3.4
    P = Pid(S, n)
    J = H.JACK
    S.text(24, 27, "Main oil system at 25 MW", S.ts * 1.3, bold=True)
    S.text(24, 27 + S.ts * 1.5, "Shaft-driven pump running, standby and emergency pumps ready. Not to scale", n)
    # ================================================================ pipes
    A, B, C, R, D = 80, 140, 360, 320, 380                 # columns: three pumps, supply riser, drain
    y_h, y_rel, y_d, y_s = 385, 437, 200, 52               # discharge header, relief header, drain header, supply header
    # suction
    P.pipe((430, 527), (408, 527), (408, 560), (B, 560), (B, 515)); P.pipe((C, 560), (C, 515))
    P.pipe((420, 527), (420, 570), (A, 570), (A, 515))
    # discharges
    P.pipe((A, 515), (A, y_h)); P.pipe((B, 515), (B, y_h)); P.pipe((C, 515), (C, 286), (R, 286))
    P.pipe((60, y_h), (200, y_h)); P.pipe((200, y_h), (232, y_h))
    for x, k in ((A, 1), (B, 1), (C, -1)):
        P.pipe((x, 480), (x + 16 * k, 480), (x + 16 * k, 470)); P.pipe((x + 16 * k, 466), (x + 28 * k, 466), (x + 28 * k, y_rel))
    P.pipe((60, y_h), (40, y_h), (40, y_rel), (405, y_rel), (405, 455))
    # cooler loop
    P.pipe((170, y_h), (170, 74), (68, 74), (68, 98)); P.pipe((135, 74), (135, 98))
    P.pipe((68, 126), (68, 150), (200, 150), (200, y_h)); P.pipe((135, 126), (135, 150))
    # filters
    P.pipe((232, y_h), (232, 372), (296, 372), (296, y_h), (R, y_h)); P.pipe((232, y_h), (232, 402), (296, 402), (296, y_h))
    # supply
    P.pipe((R, y_h), (R, y_s), (552, y_s), (552, 95)); P.pipe((378, y_s), (378, 95)); P.pipe((448, y_s), (448, 95)); P.pipe((474, y_s), (474, 66), w=0.4)
    P.pipe((R, 356), (258, 356), (258, 340)); P.pipe((282, 356), (282, 340))
    # drains
    P.pipe((580, y_d), (D, y_d), (D, 468), (398, 468), w=0.9); P.pipe((568, 135), (568, y_d), w=0.9); P.pipe((386, 135), (386, y_d)); P.pipe((456, 135), (456, y_d))
    P.pipe((412, 498), (430, 498), w=0.9)
    P.pipe((548, y_d), (548, 462), (565, 462)); P.pipe((565, 482), (565, 396))
    P.pipe((450, 482), (450, 462)); P.pipe((575, 540), (575, 553), (588, 553))
    # jacking oil
    P.pipe((R, 330), (440, 330), w=0.4); P.pipe((440, 330), (520, 330), w=0.4)
    P.pipe((490, 330), (490, 244), (370, 244), (370, 135), w=0.4); P.pipe((520, 330), (520, 232), (440, 232), (440, 135), w=0.4)
    P.pipe((466, 330), (466, 346), w=0.4); P.pipe((470, 350), (478, 350), (478, 424), (392, 424), (392, y_rel), w=0.4)
    P.pipe((52, 551), (A, 551), w=0.4)
    P.flush()
    S.path(f"M{R} 302H60V{y_h-10.5}", 0.25, dash="3 1")     # sensing tube of the spill valve
    # ================================================================ zones
    P.zone(30, 280, 375.5, 581, "Oil module", 33, 578)
    # ================================================================ tank
    P.vessel(430, 482, 590, 540)
    lv, _, full, rd, _ = H.tank_levels()
    b = solid("lube", "Level switch float").bounding_box()
    z = sorted(m[2][3] + (b.min.Z + b.max.Z) / 2 for m in item("lube", "Level switch float")["matrices"])
    S.path("M430 503H590", 0.2, dash="4 1.4")
    P.label(438, 512, ["Oil tank in the baseplate", f"{lv:.1f} m\u00b3 running, {full:.1f} m\u00b3 filled"], bold=True)
    P.heater(447, 533); P.heater(465, 533)
    P.label(476, 534.4, "H-101, two heaters of 6 kW")
    P.bubble(541, 494, "LT-101", (541, 482)); P.bubble(553.5, 494, "LS-101", (553.5, 482)); P.bubble(583, 516, "LG-101", (590, 516), screen=False)
    # fill and drain
    P.valve(450, 472, 90, note="NC", side=-1); P.flag(450, 462, "Fill", 0)
    P.valve(581, 553, 0); S.path("M588 550.5v5M589.2 550.5v5", 0.4); S.text(571, 556, t(144, False), n * 0.94, "end")
    # breather
    P.filter(565, 440, 90, 8, 6); P.fan(565, 418)
    P.motor(580, 418, 570, 418, 4.2); S.path("M560 396h10l-5 -4Z", 0.35, "#fff")
    S.text(574, 442, "Mist", n); S.text(574, 442 + n * 1.3, "separator", n)
    S.text(566, 388, "To above the roof", n, "middle"); S.text(580, 411, "K-101", n, "middle")
    P.tag(565, 406, "142", True); P.tag(565, 474, "140", True); P.tag(548, 300, t(141, False) + ", air balance", True)
    P.tag(420, 555, "102", True)
    # return pot
    P.vessel(398, 455, 412, 505, 2.5)
    S.path("M405 455V492", 0.5)
    P.label(415, 455, "Return pot")
    S.text(421, 494.8, "124", n * 0.94, "middle", halo=True)
    P.flow(D, 330, 270); P.flow(300, y_rel, 0); P.flow(405, 447, 270)
    # ================================================================ pumps
    P.tag(270, 560, t(101)); P.tag(270, 570.0 + 5.6, t(102)); P.flow(320, 560, 180); P.flow(340, 570, 180)
    P.valve(398, 570, 180, "butterfly"); P.check(384, 570, 180)
    P.label(391, 578.5, "Foot valve", "middle")
    for x, k, tg in ((A, 105, "PI-105"), (B, 106, "PI-106"), (C, 112, "PI-112")):
        if x != A:
            P.valve(x, 548, 90, "butterfly", note="LO", side=-1); P.strainer(x, 535, 90)
        P.pump(x, 515, 90)
        if x == A:
            P.hose(x, 537, 90)
        P.hose(x, 499, 90, 4.0)
        k_ = -1 if x == C else 1
        P.bubble(x - 14 if x != C else x + 9, 489, tg, (x, 489), screen=False)
        P.relief(x + 16 * k_, 466, k_ > 0)
        P.check(x, 459, 90); P.valve(x, 447, 90, "butterfly", note="LO", side=-1)
        P.flow(x, 420, 90)
    P.tag(A, 410, t(105, False), True); P.tag(B, 410, t(106, False), True); P.tag(C, 380, t(112), True)
    S.rect(69, 505.5, 91, 524.5, 0.25, "none", "2.4 1.2"); P.pump(A, 515, 90)
    P.label(93, 514, ["Shaft-driven pump", "on the gearbox", f"{H.PUMP_GB:.0f} L/min"])
    P.motor(162, 515, 146.5, 515); P.label(169, 511, [f"{motor_tag('standby oil pump')} standby pump", f"{H.PUMP:.0f} L/min, {H.MOTOR_AC:g} kW"])
    P.motor(338, 515, 353.5, 515); P.label(331, 509, ["Emergency pump", f"{H.PUMP_DC:.0f} L/min, {H.MOTOR_DC:g} kW", "125 V battery"], "end")
    P.lock(162, 528, 1); P.signal((162, 519.6), (162, 523.6)); P.lock(338, 528, 3); P.signal((338, 519.6), (338, 523.6))
    for x, k in ((A, "RV-105"), (B, "RV-106")):
        S.text(x + 19, 476, k, n)
    S.text(C - 19, 476, "RV-112", n, "end")
    for x in (A + 28, B + 28):
        P.tag(x, 453, "131", True)
    S.text(C - 26.5, 454, "131", n * 0.94, halo=True); S.text(B - 5, 541, "103", n * 0.94, "end", halo=True); S.text(C - 5, 541, "104", n * 0.94, "end", halo=True)
    P.check(66, 551, 0); P.orifice(72, 551, 0); P.flag(52, 551, "A", 180, 10)
    S.text(56, 546.5, "115", n * 0.94, "middle")
    # header, spill valve, temperature valve
    P.control(60, y_h, 0, "self"); S.text(66, y_h - 6.5, "PCV-130", n)
    S.text(110, y_h - 1.6, "107", n * 0.94, "middle", halo=True)
    P.three_way(200, y_h); P.label(206, y_h + 10, ["TCV-110", f"{H.T_SUPPLY:.0f} °C"])
    P.flow(150, y_h, 0); P.flow(215, y_h, 0); P.tag(230, y_rel, f"{t(130, False)}, spill and relief")
    P.bubble(212, y_h - 15, "TE-110", (212, y_h))
    # filters
    for y, k in ((372, "A"), (402, "B")):
        P.filter(264, y, 0, 13, 6); S.text(264, y - 7.6 if k == "A" else y + 10.4, f"Filter {k}", n, "middle", halo=True)
    P.three_way(232, y_h, (180, 90, 270)); P.three_way(296, y_h, (0, 90, 270))
    S.path(f"M235 {y_h}H293", 0.25, dash="2 1")
    S.text(264, y_h + 4.6, "10 \u00b5m, one in use", n, "middle", halo=True)
    S.line(226, y_h, 226, 422, 0.2); S.sg.pop(); S.line(302, y_h, 302, 422, 0.2); S.sg.pop(); S.line(226, 422, 302, 422, 0.2); S.sg.pop()
    P.bubble(264, 422, "PDT-110"); P.bubble(222, 362, "PI-110", (222, y_h), screen=False)
    # accumulators
    P.valve(304, 356, 180, note="")
    for x in (258, 282):
        P.vessel(x - 6, 312, x + 6, 342, 5); S.path(f"M{x-6} 326q6 -4 12 0", 0.3)
    S.text(270, 308.6, "Accumulators, 2 x 57 L", n, "middle", halo=True); S.text(292, 361.5, "116", n * 0.94, "middle", halo=True)
    P.bubble(335, 345, "PI-111", (R, 345), screen=False); P.bubble(335, 316, "TE-111", (R, 316))
    P.tag(R, 200, t(111), True); P.flow(R, 170, 90); P.flow(340, 286, 180)
    # ================================================================ cooler
    S.text(40, 62, f"Oil cooler, two bundles, {sum(H.budget()[i][1] for i in range(6)):.0f} kW from the bearings and the gear", n * 1.08, bold=True)
    for x in (68, 135):
        P.cooler(x - 26, 98, x + 26, 126)
        P.fan(x, 178); P.motor(x + 16, 178, x + 5.2, 178, 4.4)
        for d in (-12, 12):
            S.path(f"M{x+d} 170V160", 0.3); S.arrow(x + d, 158, 90, 3)
    m = item("lube", "Cooler fan motor", exact=False)
    S.text(40, 192, f"K-301 A and B, {re.search(r'([0-9.]+) kW', m['note']).group(1)} kW each, air drawn up through the bundles", n)
    P.tag(170, 243, t(108), True); P.tag(200, 243, t(109), True); P.flow(170, 205, 90); P.flow(200, 205, 270); P.bubble(215, 175, "TE-109", (200, 175))
    # ================================================================ machines
    S.rect(354, 88, 472, 142, 0.25, "none", "4 1.5"); P.label(413, 86, "Generator", "middle", True)
    for x, a, b in ((378, "Exciter end", "bearing"), (448, "Drive end", "bearing")):
        S.rect(x - 14, 95, x + 14, 135, 0.45, "#fff")
        P.label(x, 113, [a, b], "middle")
    S.rect(500, 95, 592, 135, 0.55, "#fff")
    g = {k: q for k, _, q, w in H.budget() if w == "GB"}
    P.label(504, 102, ["Gearbox"], bold=True)
    for i, (k, q) in enumerate(g.items()):
        P.label(504, 108 + i * 5.2, f"{k}, {q:.0f} L/min")
    for x, k, o in ((378, 114, "RO-114"), (448, 113, "RO-113"), (552, 111, "RO-111")):
        P.orifice(x, 64, 270); P.hose(x, 80, 270)
        S.text(x + 5, 65.2, o, n)
    S.text(381, 58.4, t(114), n * 0.94, halo=True); S.text(445.6, 58.4, t(113), n * 0.94, "end", halo=True)
    P.flag(474, 66, "A", 0, 10); S.text(476, 60.5, t(115), n * 0.94, halo=True)
    for i, x in enumerate((506, 519, 532)):
        P.bubble(x, y_s - 12, "PT-111" + "ABC"[i], (x, y_s))
    P.signal((511.3, y_s - 12), (513.7, y_s - 12)); P.signal((524.3, y_s - 12), (526.7, y_s - 12)); P.signal((537.3, y_s - 12), (546, y_s - 12)); P.lock(550.4, y_s - 12, 1); P.lock(560.4, y_s - 12, 2); P.lock(570.4, y_s - 12, 3)
    S.text(576.5, y_s - 10.8, "2 of 3", n)
    P.flow(415, y_s, 0); P.flow(490, y_s, 0)
    # drains
    P.bellows(568, 148, 270); S.text(572, 162, t(121, False), n * 0.94)
    for x, k, tx in ((386, 123, "start"), (456, 122, "start")):
        P.bellows(x, 148, 270); P.sight(x, 160, 270); S.text(x + 4.5, 172, t(k), n * 0.94)
    P.bubble(472, 186, "TE-122", (456, 186)); P.bubble(520, 186, "TE-120", (520, y_d))
    for x in (532, 540):
        P.sight(x, y_d, 0)
    S.text(537, y_d + 7.6, "Sight ports", n, "middle"); P.flow(500, y_d, 180); P.flow(420, y_d, 180)
    sl = LN["120"]["slope"]
    S.text(486, y_d + 7.6, f"{t(120)}, falls 1 in {1/sl:.0f}", n * 0.94, "middle")
    S.path(f"M580 {y_d-3}v6", 0.8)
    # ================================================================ jacking oil
    P.zone(406, 252, 541, 418, "Jacking oil set, on the oil module", 409, 414)
    P.valve(414, 330, 0, note="LO"); P.pump(440, 330, 0, 6); P.motor(440, 350, 440, 336); P.lock(440, 364, 4); P.signal((440, 354.6), (440, 359.6))
    P.label(426, 374, [f"{motor_tag('jacking oil pump')} jacking pump,", f"{J['pump']:.0f} L/min, {J['motor']:g} kW"])
    P.relief(466, 350); S.text(482, 356, [f"RV-118, {J['relief']:.0f} bar"][0], n)
    for x, k, b in ((490, 119, "PT-119"), (520, 125, "PT-125")):
        P.control(x, 317, 90, "self", side=-1); P.valve(x, 299, 90, note="LO", side=-1); P.check(x, 288, 90)
        P.bubble(x + 11, 275, b, (x, 275))
    S.text(505, 339.5, f"Each branch holds {J['pump']/2:g} L/min", n, "middle", halo=True)
    od = f"{J['od']:.0f} x {J['wall']:g} tube"
    S.text(396, 241.6, f"119, {od}", n * 0.94, halo=True)
    S.text(460, 229.6, f"125, {od}", n * 0.94, halo=True); S.text(392, 327.4, "117", n * 0.94, "middle", halo=True); S.text(440, 421.8, "118", n * 0.94, "middle", halo=True)
    P.hose(370, 152, 90); P.hose(440, 152, 90)
    data(S, n, z)
    return S


def data(S, n, z):
    x0, _ = S.block_box()
    W = S.w - 10 - x0
    q = 3.05
    sch = lambda k: {"40": "40, carbon steel", "10S": "10S, 316L"}[H.LINES[k][1][0]]
    rows = [["Line", "NPS", "Schedule", "Service", "L/min", "m/s"]]
    for k in H.LINES:
        f = LN[str(k)]["lpm"]
        full = k not in (120, 121, 122, 123, 140, 141, 142)
        rows.append([str(k), f"{H.LINES[k][0]:g}", sch(k), H.LINES[k][2].split(", no flow")[0], f"{f:,.0f}" if f else "", f"{H.speed(f, H.LINES[k][0], H.LINES[k][1][0]):.2f}" if f and full else ""])
    J = H.JACK
    rows += [["117", "", "16 x 1.5, 316L", "filtered oil to the jacking pump", f"{J['pump']:.0f}", ""], ["118", "", "12 x 1.5, 316L", "jacking relief valve to the spill line", "", ""], ["119", "", f"{J['od']:.0f} x {J['wall']:g}, 316L", "jacking oil, exciter end bearing", f"{J['pump']/2:g}", ""], ["125", "", f"{J['od']:.0f} x {J['wall']:g}, 316L", "jacking oil, drive end bearing", f"{J['pump']/2:g}", ""]]
    y = S.table(x0, 22, rows, [12, 12, 42, W - 98, 18, 14], size=q, head=True, align="crllrr")
    rv = item("lube", "Relief valve 2 x 3")["note"]
    a, b = re.search(r"open at ([\d.]+) bar, the emergency pump's at ([\d.]+) bar", rv).groups()
    jk = re.search(r"above (\d+) bar", " ".join(notes_of("lube", "barring gear motor"))).group(1)
    st = re.search(r"supply above ([\d.]+) bar", " ".join(notes_of("lube", "barring gear motor"))).group(1)
    ck = lambda t_: check("lube", t_)
    rows = [["Set points", ""], ["PCV-130, holds the pressure after the filters", f"{H.P_HEADER:g} bar"], ["At the machine flanges, after the orifices", f"{H.P_BEARING:g} bar"], ["RV-105 and RV-106; RV-112", f"{a} bar; {b} bar"], ["PDT-110, change the filter elements", f"{H.FILTER_DIRTY:g} bar"],
            ["LS-101, height above grade: high, low, lowest", ", ".join(f"{v:.0f}" for v in z[::-1]) + " mm"], ["Accumulators hold 1 bar at the bearings for", f"{ck('Time the accumulators')['value']:.1f} s"], ["Bearing pressure on the emergency pump alone", f"{ck('Bearing oil pressure on the emergency')['value']:.2f} bar"]]
    y = S.table(x0, y + 5, rows, [W - 62, 62], size=q, head=True)
    rows = [["", "Interlocks"], ["1", "Standby pump starts by itself when the oil pressure falls"], ["2", "Two of three PT-111 low: the set trips"], ["3", "Emergency pump starts from the battery on low oil pressure, so also when all other power is lost"], ["4", f"Jacking pump starts only with filtered oil above {st} bar. Barring gear turns only while PT-119 and PT-125 both show more than {jk} bar"]]
    y = S.table(x0, y + 5, rows, [10, W - 10], size=q, head=True, align="cl")
    Pid(S, n).legend(x0, y + 13, ["ball", "relief", "check", "control", "butterfly", "three", "orifice", "hose", "bellows", "strainer", "filter", "sight", "field", "screen"], dy=12.5)
    S.notes = ["LO locked open, NC normally closed. A line across a bubble: also shown in the control system. Instruments carry the number of their line.",
               f"Design pressure after the pumps {H.P_DESIGN:g} bar, pipe and flanges to ASME B31.3 and B16.5 Class 150.",
               "The pressures for interlocks 1 to 3 are not fixed yet. They lie below the header pressure; the trip must come after the accumulators have had their time.",
               "Twelve vent and drain valves at high and low points are not shown."]


if __name__ == "__main__":
    import sys
    from .build_all import single
    single("pid_oil", sys.argv[1:])
