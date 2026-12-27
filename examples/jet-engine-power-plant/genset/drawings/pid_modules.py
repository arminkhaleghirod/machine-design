"""MD-201: piping and instrument diagram of the fuel gas, NOx water, engine oil and hydraulic start systems. Sizes, flows and settings from calc/modules.py and the built parts."""
from __future__ import annotations

import re

from .common import *
from ..calc import modules as C
from ._pid import Pid

XB, XH, XE = 478.0, 500.0, 530.0                      # break flanges, hoses, engine flanges


def tg(k, flow=False):
    v = C.LINES[k]
    return f"{k}, NPS {v[0]:g}".replace("0.75", "3/4") + (f", {v[5]}" if flow else "")


def draw():
    S = Sheet("MD-201", "Piping and instruments, fuel gas, water, engine oil and start", size="A1", material="See line list", mass="Not applicable", treatment="Not applicable", tolerance="Not applicable", finish="Not applicable", scale="Not to scale")
    S.ts, S.schematic = 4.1, "ISA-5.1, ISO 10628-2"
    P = Pid(S, 3.4)
    S.rect(XB - 6, 46, XE - 4, 577, 0.25, "none", "9 1.6 1.6 1.6 1.6 1.6")
    S.text((XB + XE) / 2 - 4, 43, "Comes away for an engine change", 3.4, "middle")
    fuel(S, P); P.shifted(8, water); P.shifted(8, oil); P.shifted(8, start)
    data(S)
    return S


def title(S, y, t, sub):
    S.text(24, y, t, S.ts * 1.2, bold=True)
    S.text(24, y + S.ts * 1.4, sub, 3.4)


def fuel(S, P):
    n, y1, y2 = P.n, 132.0, 104.0                      # inlet level, outlet level
    title(S, 27, "Fuel gas", f"{C.W_FUEL:g} kg/s at peak power, " + re.search(r"between (\d+ and \d+ bar g)", " ".join(C.ASSUMED)).group(1).replace("and", "to") + " at the battery limit")
    V, M = (112, 134), 306.0                           # filter vessel, vent mast
    P.pipe((60, y1), (V[0], y1)); P.pipe((V[1], y2), (XE, y2))
    P.pipe((123, 86), (123, 78)); P.pipe((123, 74), (134, 74), (134, 62), (M, 62))
    P.pipe((123, 152), (123, 172), (56, 172)); P.pipe((V[1], 116), (150, 116), (150, 172), (123, 172), w=0.45)
    P.pipe((284, y2), (284, 78), (M, 78)); P.pipe((M, 92), (M, 48), w=0.8); P.pipe((M, 88), (323, 88), w=0.4)
    P.flush()
    P.inlet(60, y1, "Gas supply"); P.valve(74, y1); S.text(74, y1 - 4.4, "HV-101", n, "middle")
    P.tag(94, y1, "FG-101"); P.flow(104, y1, 0)
    P.vessel(V[0], 86, V[1], 152, 6)
    S.path(f"M{V[0]} 122H{V[1]}", 0.45); S.rect(118, 94, 128, 122, 0.35, "none", "1.4 0.9")
    P.label(138, 93, ["F-101", "coalescing filter"], bold=True)
    P.relief(123, 74); S.text(118, 73, f"PSV-101", n, "end"); P.tag(215, 62, tg("FG-106"))
    P.bubble(98, 145, "PIT-101", (V[0], 140)); P.bubble(98, 160, "LG-104", (V[0] + 1, 147), screen=False)
    P.bubble(99, 115, "PDT-102", (V[0], 110)); S.line(103.6, 117.7, V[0], 126, 0.2); S.sg.pop()
    P.valve(108, 172, 180, "gate"); S.text(108, 179, "HV-105", n, "middle"); P.valve(150, 156, 270, "gate"); S.text(154.5, 157.2, "HV-106", n)
    P.control(78, 172, 180, "spring", side=-1); S.text(78, 179, "LV-104", n, "middle"); P.signal((92.7, 160), (78, 160))
    P.flag(56, 172, "Drain", 180); P.tag(136, 172, "FG-108")
    P.meter(180, y2); S.text(180, y2 + 7.5, "FT-104", n, "middle"); P.bubble(200, y2 - 14, "TT-105", (200, y2)); P.tag(160, y2, "FG-102, NPS 3"); P.flow(212, y2, 0)
    P.control(230, y2, 0, "S", fail="FC"); S.text(234, y2 - 8, "XV-102", n); P.lock(230, y2 - 17.6, 1)
    P.reducer(244, y2); P.bubble(262, y2 - 14, "PT-106", (262, y2))
    P.control(284, 91, 90, "S", side=1, fail=""); S.text(288, 92.2, "XV-103", n); S.text(288, 96.6, "FO", n * 0.86); P.lock(274.8, 80.4, 1)
    P.tag(295, 78, "FG-105")
    P.control(324, y2, 0, "dia", fail="FC"); S.text(330, y2 - 6, "FCV-106", n)
    P.strainer(356, y2); S.text(356, y2 - 5, "S-107", n, "middle")
    for x in (346, 366):
        S.line(x, y2, x, y2 + 14, 0.2); S.sg.pop()
    S.line(346, y2 + 14, 366, y2 + 14, 0.2); S.sg.pop(); P.bubble(356, y2 + 14, "PDT-108")
    P.bubble(382, y2 - 14, "PT-107", (382, y2)); P.bubble(396, y2 - 14, "PI-107", (396, y2), screen=False)
    P.tag(400, y2 + 6.5, "FG-103, NPS 2"); P.flow(414, y2, 0)
    P.control(446, y2, 0, "S", fail="FC"); S.text(446, y2 + 10.5, "XV-110", n, "middle"); P.lock(446, y2 - 17.6, 1)
    P.breaks(XB, y2); P.hose(XH, y2); P.flag(XE, y2, "ENG-N1 gas"); P.tag(XH, y2 - 2.4, "FG-104"); P.breaks(XE - 1.5, y2)
    # mast
    S.path(f"M{M-4} 48h8M{M-4} 48l6 -4", 0.45); S.text(M + 8, 50, f"Vent mast FG-107, tip {C.VENT_TOP/1000:g} m up", n)
    P.valve(316, 88, 0, "gate"); S.text(325, 89.2, "Rain drain", n)
    P.zone(66, 40, 424, 186, "Fuel gas module", 370, 182.5); S.text(446, y2 + 15.2, "at the stack column", n * 0.9, "middle")
    P.label(168, 140, ["XV-110 stands close to the engine on purpose: gas left behind the last", "valve goes on feeding the turbine after a trip.", f"Gas is cut {ckv('Fuel cut, from breaker'):.0f} ms after the breaker opens."])


def ckv(t):
    return check("modules", t)["value"]


def kw(tag):
    """Rating of a motor or heater from the load list."""
    return f"{next(q for q in C.LOADS if q[0] == tag)[2]:g} kW"


def water(S, P):
    n, yh, ya, yb = P.n, 218.0, 262.0, 301.0
    title(S, 183.5, "NOx water", f"{C.W_WATER:g} kg/s of demineralised water at peak power")
    T = (118, 172)                                     # break tank
    P.pipe((60, 246), (T[0], 246)); P.pipe((T[0], 256), (104, 256), (104, 312), (56, 312)); P.pipe((130, 296), (130, 312), (104, 312))
    P.pipe((T[1], 290), (214, 290)); P.pipe((214, ya), (214, yb), (240, yb)); P.pipe((214, ya), (240, ya))
    P.pipe((240, ya), (314, ya)); P.pipe((240, yb), (314, yb), (314, yh)); P.pipe((314, yh), (160, yh), (160, 238))
    P.pipe((262, ya), (262, 255)); P.pipe((262, 251), (274, 251), (274, 225), (148, 225), (148, 238)); P.pipe((262, yb), (262, 297)); P.pipe((262, 293), (268, 293), (268, 232), (136, 232), (136, 238))
    P.pipe((314, yh), (XE, yh))
    for x in (396, 450, 467):
        P.pipe((x, yh), (x, yh + 14), w=0.4)
    P.flush()
    P.inlet(60, 246, "Water supply"); P.valve(74, 246); S.text(74, 254, "HV-201", n, "middle"); P.control(90, 246, 0, "spring"); S.text(90, 254, "LV-201", n, "middle"); P.tag(108, 246, "NW-201")
    P.vessel(T[0], 238, T[1], 296, 3); P.label(124, 262, ["T-201", "break tank"], bold=True)
    P.heater(145, 290); S.text(145, 285, f"EH-201, {kw('EH-201')}", n, "middle")
    P.bubble(166, 262, "LG-201", (T[1], 262), screen=False)
    P.bubble(124, 226, "LT-201", (124, 238)); P.signal((118.7, 226), (110.4, 226)); P.signal((101.6, 226), (90, 226), (90, 234.2)); P.lock(106, 226, 2)
    P.valve(130, 304, 270, "gate"); S.text(134.5, 305.4, "HV-210", n); P.flag(56, 312, "Site drain", 180); P.tag(84, 312, "NW-206, overflow")
    P.valve(182, 290); S.text(182, 297.5, "HV-202", n, "middle"); P.strainer(200, 290); S.text(200, 297.5, "S-202", n, "middle"); S.text(191, 285, "NW-202", n * 0.94, "middle", halo=True)
    for y, k in ((ya, "A"), (yb, "B")):
        P.valve(226, y); S.text(226, y - 4.2 if k == "A" else y + 7.4, f"HV-203{k}", n, "middle"); P.pump(244, y, 0)
        P.motor(244, y + 14, 244, y + 6.5, 4.2); S.text(251, y + 15.4, f"P-{k}, {kw('P-A/B')}", n)
        P.relief(262, y - 11); S.text(257, y - 12, f"PSV-203{k}", n, "end")
        P.check(284, y); S.text(284, y + 7, f"CV-204{k}", n, "middle"); P.valve(300, y); S.text(301, y + (7 if k == "A" else 7), f"HV-204{k}", n, "middle")
    P.bubble(328, 238, "PI-203", (314, 238), screen=False); S.text(317, 262, "NW-203, NPS 1", n * 0.94, halo=True)
    P.control(292, yh, 180, "self", side=-1); S.text(287, yh - 7, "PCV-209", n, "end"); P.tag(215, yh, "NW-205, spill and two relief returns")
    for x in (328, 352):
        S.line(x, yh, x, yh + 13, 0.2); S.sg.pop()
    S.line(328, yh + 13, 352, yh + 13, 0.2); S.sg.pop(); P.bubble(340, yh + 13, "PDT-204"); P.filter(340, yh, 0, 5.5, 3.8); S.text(340, yh - 5.6, "F-204, 20 \u00b5m", n, "middle")
    P.meter(364, yh, "mass"); S.text(364, yh + 7.5, "FT-205", n, "middle")
    P.control(382, yh, 0, "S", fail="FC"); S.text(377, yh - 8, "XV-206", n, "end"); P.lock(382, yh - 17.6, 1); P.valve(396, yh + 9, 270, "gate"); S.text(396, yh + 17.5, "NC", n * 0.86, "middle")
    P.control(410, yh, 0, "S", fail="FC"); S.text(415, yh - 8, "XV-207", n); P.lock(410, yh - 17.6, 1)
    P.bubble(423, yh + 13, "PT-206", (423, yh))
    P.control(436, yh, 0, "dia", fail="FC"); S.text(436, yh - 13, "FCV-208", n, "middle")
    for x, t in ((450, "HV-211"), (467, "HV-212")):
        P.valve(x, yh + 9, 270, "gate"); S.text(x, yh + 17.5, t, n, "middle", halo=True)
    P.breaks(XB, yh); P.hose(XH, yh); P.flag(XE, yh, "ENG-N2 water"); P.tag(XH, yh - 2.4, "NW-204"); P.breaks(XE - 1.5, yh)
    P.zone(66, 194, 458, 322, "Water module", 424, 318.5)
    P.label(342, 270, ["One pump runs, the other stands by. A plunger pump always moves the", "same amount, so PCV-209 sends back what the engine does not take.", "HV-211 and HV-212 drain the line before a freeze, and before the", "flanges are opened."])


def oil(S, P):
    n, ys, yr, yp = P.n, 436.0, 368.0, 408.0
    title(S, 336, "Engine oil", f"{C.OIL_LPM:g} L/min of synthetic oil, {C.OIL_HEAT:g} kW taken out")
    T = (74, 128)
    P.pipe((T[1], ys), (XE, ys)); P.pipe((XE, yr), (158, yr), (158, 352), (94, 352))
    P.pipe((T[1], yp), (206, yp), (206, ys), w=0.45); P.pipe((290, yr), (290, yp), (274, yp), w=0.45); P.pipe((268, 401), (268, 392), (252, 392), (252, yr), w=0.45)
    P.pipe((116, 366), (116, 340), (128, 340), w=0.45)
    P.pipe((90, 446), (90, 455), (56, 455), w=0.45)
    P.flush()
    P.vessel(T[0], 366, T[1], 446, 3); P.label(80, 402, ["T-301", f"engine oil tank", f"{C.TANK_L:.0f} L"], bold=True)
    P.heater(101, 440); S.text(101, 435.4, f"EH-301, {kw('EH-301')}", n, "middle"); P.bubble(66, 424, "LG-301", (T[0], 424), screen=False); P.bubble(66, 392, "TT-301", (T[0], 392))
    P.vessel(86, 345, 102, 366, 3); S.text(83, 353, "Air", n, "end"); S.text(83, 353 + n * 1.3, "separator", n, "end")
    P.filter(116, 357, 90, 6, 5); P.arrester(116, 345); P.flag(128, 340, "Vent, EO-303", 0)
    P.valve(76, 455, 180, "gate"); S.text(76, 462, "HV-304", n, "middle"); P.flag(56, 455, "Fill, drain", 180)
    # supply
    P.valve(152, ys, 0, note=""); S.text(152, ys + 7.2, "HV-301, LO", n, "middle"); P.strainer(172, ys); S.text(172, ys + 7.2, "S-301", n, "middle")
    for x in (138, 184):
        S.line(x, ys, x, 420, 0.2); S.sg.pop()
    S.line(138, 420, 184, 420, 0.2); S.sg.pop(); P.bubble(161, 420, "PDT-301"); P.check(194, ys, 0); S.text(194, ys + 7.2, "CV-303", n, "middle")
    P.tag(330, ys, tg("EO-301", False)); P.flow(300, ys, 0)
    # auxiliary pump
    P.valve(152, yp); S.text(152, yp - 4.4, "HV-303, LO", n, "middle"); P.pump(180, yp, 0, 6)
    S.path(f"M186 {yp-2.2}H262", 0.35, dash="2 1"); S.circle(229, yp - 2.2, 4.6, 0.4, "#fff"); S.text(229, yp - 0.8, "M", 3.9, "middle"); P.lock(229, yp - 15, 3); P.signal((229, yp - 6.8), (229, yp - 10.6))
    P.pump(268, yp, 180, 6); P.bubble(219, 424, "PT-305", (206, 424))
    P.label(296, yp + 1, ["P-303, two stages on one", f"battery motor, {kw('P-303')}"]); S.text(196, yp + 5, "EO-305", n * 0.94, "middle", halo=True)
    S.text(293, 390, "EO-306", n * 0.94, halo=True)
    # return
    P.chip(420, yr); S.text(420, yr - 5.2, "XE-302", n, "middle"); P.filter(360, yr, 180, 6, 4.2); S.text(360, yr - 6.2, "F-302, 10 \u00b5m, two bowls", n, "middle")
    for x in (344, 376):
        S.line(x, yr, x, yr + 14, 0.2); S.sg.pop()
    S.line(344, yr + 14, 376, yr + 14, 0.2); S.sg.pop(); P.bubble(360, yr + 14, "PDT-302")
    P.check(271, yr, 180); S.text(271, yr - 5, "CV-304", n, "middle"); P.bubble(238, yr + 13, "PT-303", (238, yr)); P.tag(448, yr, "EO-302"); P.flow(400, yr, 180); P.flow(310, yr, 180)
    P.cooler(172, yr - 9, 218, yr + 9); S.text(195, yr - 12, "E-301 oil cooler", n, "middle", bold=True)
    for x in (184, 206):
        P.fan(x, yr + 19, 4.4)
    S.text(195, yr + 20.2, "2 x", n, "middle"); S.text(212.5, yr + 20.2, kw("E-301"), n)
    for y, k in ((ys, "EO-301"), (yr, "EO-302")):
        P.breaks(XB, y); P.hose(XH, y); P.breaks(XE - 1.5, y)
    P.flag(XE, ys, "ENG-N3 oil in"); P.flag(XE, yr, "ENG-N4 oil out")
    for x, y, t in ((465, ys, "HV-305"), (465, yr, "HV-306")):
        S.line(x, y, x, y + 7, 0.4); S.sg.pop(); P.valve(x, y + 10, 270, "gate"); S.text(x, y + 18, t, n, "middle")


def start(S, P):
    n, yp, yr = P.n, 548.0, 500.0
    title(S, 474, "Hydraulic start", C.LINES["HS-401"][5])
    T = (84, 142)
    P.pipe((100, 526), (100, yp)); P.pipe((100, yp), (XE, yp)); P.pipe((XE, yr), (T[1], yr))
    P.pipe((166, yp), (166, 538)); P.pipe((166, 534), (180, 534), (180, 516), (T[1], 516), w=0.45)
    P.pipe((93.5, 551), (62, 551), (62, 482), (112, 482), (112, 488), w=0.4)
    P.pipe((128, 526), (128, 534), (140, 534), w=0.4)
    P.flush()
    P.vessel(T[0], 488, T[1], 526, 3); P.label(106, 501, ["T-401", "start oil tank"], bold=True); P.heater(130, 521); S.text(129, 516.5, f"EH-401, {kw('EH-401')}", n, "middle")
    P.bubble(76, 507, "LG-401", (T[0], 507), screen=False)
    P.valve(100, 531.5, 270, "butterfly", s=2.6); S.text(95.5, 532.8, "HV-401, LO", n, "end", halo=True); P.bellows(100, 538.5, 270, 2.6); P.pump(100, yp, 0)
    P.motor(80, yp + 11, 96, yp + 5.5, 4.4); S.text(88, yp + 15, f"P-401, {kw('P-401')}", n)
    P.valve(134, 534, 0, "gate", 3.0); S.text(134, 541, "HV-405", n, "middle")
    P.check(130, yp); S.text(130, yp + 7, "CV-401", n, "middle"); P.relief(166, 534); S.text(170, 542, "RV-401", n)
    P.filter(210, yp, 0, 6, 4.2); S.text(210, yp - 6, "F-401, 10 \u00b5m", n, "middle")
    for x in (194, 226):
        S.line(x, yp, x, yp + 13, 0.2); S.sg.pop()
    S.line(194, yp + 13, 226, yp + 13, 0.2); S.sg.pop(); P.bubble(210, yp + 13, "PDT-401"); P.bubble(248, yp - 14, "PT-401", (248, yp)); P.tag(330, yp, tg("HS-401")); P.flow(300, yp, 0)
    P.poly(62, 516, 90, [(-7, -5), (7, -5), (7, 5), (-7, 5)], 0.45); S.path("M62 523v-2.4l-3 -1.6l6 -2.4l-6 -2.4l6 -2.4l-3 -1.6v-1", 0.3) ; P.fan(48, 516, 4.4); S.text(48, 526, "E-402", n, "middle"); S.text(60, 540, "Case drain", n * 0.94, "end", halo=True); S.text(104, 541, "HS-403", n * 0.94, halo=True)
    P.chip(300, yr); S.text(300, yr - 5.2, "XE-402", n, "middle"); P.filter(176, yr, 180, 6, 4.2); S.text(176, yr - 6.2, "F-402", n, "middle"); P.tag(400, yr, tg("HS-402")); P.flow(360, yr, 180); P.flow(240, yr, 180)
    for y in (yp, yr):
        P.breaks(XB, y); P.hose(XH, y); P.breaks(XE - 1.5, y)
    P.flag(XE, yp, "ENG-N5 starter in"); P.flag(XE, yr, "ENG-N6 starter out")
    for x, y, t in ((465, yp, "HV-406"), (465, yr, "HV-407")):
        S.line(x, y, x, y + 5, 0.4); S.sg.pop(); P.valve(x, y + 8, 270, "gate", 3.0); S.text(x, y + 15.2, t, n, "middle")
    P.zone(19, 326, 458, 569, "Oil and start module", 404, 565.5)


def data(S):
    x0, _ = S.block_box()
    W = S.w - 10 - x0
    q = 3.05
    ll = {r["line"]: r for r in json.loads((BUILD / "modules" / "line_list.json").read_text(encoding="utf-8"))}
    rows = [["Line", "NPS", "Sch.", "Material", "Service", "Design"]]
    for k, v in C.LINES.items():
        if k[:2] != "CD":
            r = ll[k] if k in ll else dict(nps=v[0], schedule=v[1], material=v[3], service=v[4], design_bar_g=v[6], design_c=v[7])
            rows.append([k, f"{r['nps']:g}", r["schedule"], {"A106B": "A106 B"}.get(r["material"], r["material"]), r["service"], f"{r['design_bar_g']:g} bar g, {r['design_c']:.0f} °C"])
    y = S.table(x0, 22, rows, [19, 12, 13, 19, W - 99, 36], size=q, head=True, align="lrclll")
    psv = lambda nm: re.search(r"set at ([\d.]+) bar", item("modules", nm)["note"], re.I).group(1)
    trip = notes_of("modules", "Trip logic")[0]
    ov = re.search(r"above ([\d.]+) % speed", trip).group(1)
    ac = re.search(r"above ([\d.]+) %/s", trip).group(1)
    rows = [["Set points", ""], ["PSV-101; PSV-203 A and B; RV-401", f"{psv('Relief valve NPS 1 x 2')}; {psv('Relief valve NPS 1 x 1, water')}; {C.P_SPSV:g} bar g"], ["PCV-209, water pump pressure", f"{C.P_PUMP:g} bar g"], ["P-401 holds", f"{C.P_START:g} bar g"], ["Start: up to purge speed, purge, then light-off to self-sustaining", "{} s, {} s, {} s".format(*re.search(r"(\d+) s to purge speed, (\d+) s purge, (\d+) s from light-off", check("modules", "Whole start without")["basis"]).groups())],
            ["Closing time of the gas valves, from the signal", f"{ckv('Fuel cut, from breaker'):.0f} ms, 120 allowed"]]
    y = S.table(x0, y + 5, rows, [W - 72, 72], size=q, head=True)
    import inspect
    from ..parts import modules as M
    low = re.search(r"fall below ([\d.]+) bar", inspect.getsource(M.oil_module)).group(1)
    rows = [["", "Interlocks"], ["1", f"Trip: breaker opens, speed above {ov} %, acceleration above {ac} %/s, or the two ends of the LP shaft disagree by 1 %. XV-102, XV-110, XV-206 and XV-207 close, XV-103 opens"], ["2", "Low level in T-201 stops the water pumps"], ["3", f"P-303 starts when two of three oil pressures on the engine fall below {low} bar, or on any trip"]]
    y = S.table(x0, y + 5, rows, [10, W - 10], size=q, head=True, align="cl")
    Pid(S, 3.4).legend(x0, y + 13, ["ball", "gate", "S", "check", "control", "butterfly", "relief", "strainer", "filter", "chip", "breaks", "field", "screen", "lock"], dy=12.5)
    S.notes = ["LO locked open, NC normally closed, FC closes and FO opens when power or pilot gas is lost.",
               "Root valves of the instruments are not shown.",
               "The site's pressure regulator and slam-shut valve stand upstream and are by others.",
               "The CO\u2082 fire system (lines CD-501 and CD-502) is not on this sheet."]


if __name__ == "__main__":
    import sys
    from .build_all import single
    single("pid_modules", sys.argv[1:])
