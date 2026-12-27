"""EL-001: single line diagram of the package, from the generator neutral to the grid.

  python -m genset.drawings.single_line        writes out/drawings/EL-001 single line diagram.pdf
Numbers come from calc/electrical.py. Sheet A2, millimetres from the top left corner.
"""
from __future__ import annotations

from ..calc import electrical as C
from ..drawing import Sheet, book

THIN, LINE, BUS = 0.18, 0.35, 1.1
DASH = "1.6 1.0"


class SLD(Sheet):
    """Sheet with the electrical symbols on it. Power runs vertically unless noted."""

    def circ(self, x, y, r, w=LINE, fill="none"):
        self.path(f"M{x-r:.2f} {y:.2f}a{r} {r} 0 1 0 {2*r} 0a{r} {r} 0 1 0 {-2*r} 0Z", w, fill)

    def dot(self, x, y, r=0.8):
        self.circ(x, y, r, 0, "#111")

    def vl(self, x, y0, y1, w=LINE, dash=None):
        self.line(x, y0, x, y1, w, dash)

    def hl(self, x0, x1, y, w=LINE, dash=None):
        self.line(x0, y, x1, y, w, dash)

    def poly(self, pts, w=THIN, dash=DASH):
        self.path("M" + "L".join(f"{x:.2f} {y:.2f}" for x, y in pts), w, dash=dash)

    def rect(self, x0, y0, x1, y1, w=LINE, dash=None, fill="none"):
        self.path(f"M{x0:.2f} {y0:.2f}H{x1:.2f}V{y1:.2f}H{x0:.2f}Z", w, fill, dash=dash)

    def breaker(self, x, y, s=7.0, drawout=True):
        self.rect(x - s / 2, y - s / 2, x + s / 2, y + s / 2, 0.5, fill="#fff")
        if drawout:
            for k, sg in ((y - s / 2 - 1.2, -1), (y + s / 2 + 1.2, 1)):
                self.path(f"M{x-2.2} {k+sg*2.2}L{x} {k}L{x+2.2} {k+sg*2.2}M{x-2.2} {k+sg*3.8}L{x} {k+sg*1.6}L{x+2.2} {k+sg*3.8}", LINE)

    def small_breaker(self, x, y, s=4.2):
        self.rect(x - s / 2, y - s / 2, x + s / 2, y + s / 2, 0.4, fill="#fff")

    def fuse(self, x, y, h=6.0):
        self.rect(x - 1.3, y - h / 2, x + 1.3, y + h / 2, LINE, fill="#fff")
        self.vl(x, y - h / 2, y + h / 2, THIN)

    def switch(self, x, y):
        self.circ(x, y - 3, 0.5, LINE, "#fff")
        self.line(x, y + 3, x - 2.8, y - 2.6, LINE)

    def ct(self, x, y, r=2.4):
        self.circ(x, y, r, LINE)

    def vt(self, x, y, r=2.8):
        """Two windings one above the other, y is the top terminal. Returns the bottom."""
        self.circ(x, y + r, r); self.circ(x, y + r * 2.45, r)
        return y + r * 3.45

    def xfmr(self, x, y, r=7.0):
        self.circ(x, y + r, r, 0.45); self.circ(x, y + r * 2.4, r, 0.45)
        return y + r * 3.4

    def star(self, x, y, s=2.2, earth=False):
        self.path(f"M{x} {y}V{y+s}M{x} {y}L{x-s*.87} {y-s*.5}M{x} {y}L{x+s*.87} {y-s*.5}", LINE)

    def delta(self, x, y, s=2.4):
        self.path(f"M{x} {y-s}L{x+s*.87} {y+s*.5}H{x-s*.87}Z", LINE)

    def earth(self, x, y):
        self.path(f"M{x-3} {y}H{x+3}M{x-1.9} {y+1.2}H{x+1.9}M{x-.9} {y+2.4}H{x+.9}", LINE)

    def cap(self, x, y):
        self.path(f"M{x-2.6} {y}H{x+2.6}M{x-2.6} {y+1.6}H{x+2.6}", 0.45)

    def arrester(self, x, y):
        self.rect(x - 1.6, y, x + 1.6, y + 7, LINE, fill="#fff")
        self.path(f"M{x} {y}V{y+3.6}M{x-1} {y+2.2}L{x} {y+4}L{x+1} {y+2.2}", LINE)

    def resistor(self, x, y, h=9.0):
        n = 6
        p = [f"M{x} {y}"] + [f"L{x + (1.7 if i % 2 else -1.7):.2f} {y + h * (i + .5) / n:.2f}" for i in range(n)] + [f"L{x} {y+h}"]
        self.path("".join(p), LINE)

    def relay(self, x, y, s, r=4.7):
        self.circ(x, y, r, LINE, "#fff")
        n = len(s)
        self.text(x, y + 1.0, s, 3.1 if n <= 3 else 2.6 if n == 4 else 2.15, "middle")

    def tag(self, x, y, lines, size=2.7, anchor="start", lead=1.32, bold=True):
        for i, t in enumerate([lines] if isinstance(lines, str) else lines):
            self.text(x, y + i * size * lead, t, size, anchor, bold=bold and i == 0)

    def flow(self, x, y, ang):
        self.arrow(x, y, ang, 2.4)


def draw():
    C.CABLE["length"] = max(C.measured().get("Generator cable", [C.CABLE["length"]]))         # as laid in the model
    cur, gf, uf = C.currents(), C.generator_fault(), C.grid_fault()
    cab, l4, er, dm, bat = C.cable_ampacity(), C.lv(), C.earthing(C.cable_ampacity()), C.demand(), C.battery()
    G = C.G
    s = SLD("EL-001", "Single line diagram", size="A2", material="13.8 kV, 480 V, 125 V DC systems", scale="None", tolerance="Not applicable", finish="Not applicable", treatment="Drawn as one line for three phases")
    X = 118.0                                                              # main line
    YB = 122.0                                                             # 13.8 kV bus

    # ================================================================ grid and step-up transformer, by others
    s.circ(X, 22, 5, 0.45); s.text(X, 23.1, "Grid", 3.0, "middle")
    s.tag(X + 8, 20.5, ["138 kV utility system", "5000 MVA fault level, assumed"])
    s.vl(X, 27, 33); s.breaker(X, 36, 6, False); s.vl(X, 39, 44)
    s.tag(X + 6, 35.4, ["138 kV breaker"], bold=False)
    y = s.xfmr(X, 44)
    s.star(X, 50.0); s.delta(X, 61.4)
    s.tag(X + 10, 52, ["Step-up transformer", "138 / 13.8 kV, 30 MVA", "9 % impedance, star to delta"])
    s.vl(X, y, 84)
    s.path(f"M22 {y+4.5}H206", 0.3, dash="6 1.5 1.2 1.5")
    s.text(24, y + 3.4, "Above this line: by the utility and others", 2.7)
    s.text(24, y + 8.6, "Below this line: this package", 2.7)
    s.tag(X + 4, 80.5, ["Feeder cables in duct bank, 2 x 750 kcmil per phase"], 2.5, bold=False)

    # ================================================================ feeder 52F
    s.ct(X, 86.5); s.vl(X, 84, 92)
    s.breaker(X, 98.5); s.vl(X, 92, 93); s.vl(X, 104, YB)
    s.ct(X, 111.5)
    s.tag(X + 6.5, 96.2, ["52F  Feeder breaker", "15 kV, 2000 A, 31.5 kA, vacuum"])
    s.tag(X + 4.5, 112.4, ["2000:5"], 2.4, bold=False); s.tag(X + 4.5, 87.2, ["2000:5"], 2.4, bold=False)
    s.rect(34, 90.5, 88, 107, LINE)
    s.text(36, 94, "Feeder relay F1", 2.7, bold=True)
    for k, t in enumerate(("50/51", "50BF", "27/59", "81")):
        s.relay(41 + 13.2 * k, 100.8, t)
    s.poly([(X - 2.4, 86.5), (92, 86.5), (92, 96), (88, 96)]); s.flow(88, 96, 0)
    s.poly([(88, 101), (X - 3.5, 101)]); s.flow(X - 3.5, 101, 180)
    s.text(90, 100, "trip", 2.3)

    # ================================================================ 13.8 kV bus
    s.hl(30, 316, YB, BUS)
    s.text(214, YB - 2.6, "13.8 kV main bus, 2000 A, 31.5 kA for 2 s, metal-clad switchgear in the control house", 2.9, bold=True)
    # bus voltage transformers
    xb = 46.0
    s.vl(xb, YB, 126); s.fuse(xb, 129); s.vl(xb, 132, 134)
    yv = s.vt(xb, 134)
    s.earth(xb, yv + 2); s.vl(xb, yv, yv + 2)
    s.tag(xb + 5, 131, ["Bus VT, 3 off", "14,400:120 V", "broken delta"], 2.4)
    s.rect(24, 150.5, 71, 166.5, LINE)
    s.text(26, 154, "Bus relay B1", 2.7, bold=True)
    for k, t in enumerate(("59N", "27/59", "81")):
        s.relay(31.5 + 13.2 * k, 160.4, t)
    s.poly([(xb - 2.8, 141), (27, 141), (27, 150.5)]); s.flow(27, 150.5, -90)

    # ================================================================ generator breaker 52G and synchroniser
    s.vl(X, YB, 127); s.ct(X, 130); s.vl(X, 127, 133.4)
    s.breaker(X, 140.5); s.vl(X, 133.4, 135); s.vl(X, 146, 157)
    s.ct(X, 151.5)
    s.tag(X + 6.5, 137.8, ["52G  Generator breaker", "15 kV, 2000 A, 31.5 kA, vacuum", "class G2, IEC/IEEE 62271-37-013"])
    s.tag(X + 4.5, 130.9, ["2000:5"], 2.4, bold=False); s.tag(X + 4.5, 152.4, ["2000:5"], 2.4, bold=False)
    s.relay(94, 140.5, "25"); s.relay(83, 140.5, "25A")
    s.poly([(98.7, 140.5), (X - 3.5, 140.5)]); s.flow(X - 3.5, 140.5, 180)
    s.text(100.5, 139.4, "close", 2.3)
    s.tag(77.5, 133.0, ["Synchroniser"], 2.5)
    s.poly([(xb + 2.8, 141), (78.3, 141)], dash=DASH); s.flow(78.3, 141, 180)
    # cable
    s.vl(X, 157, 170)
    s.path(f"M{X-1.6} 162.5l3.2 -2.2M{X-1.6} 164.7l3.2 -2.2", LINE)
    s.tag(X + 4.5, 161.6, [f"2 x 750 kcmil copper per phase, 15 kV, 133 %, {C.CABLE['length']:.0f} m", f"carries {cur['top']:.0f} A at most, good for {2*cab['amps']*0.95:.0f} A"], 2.5, bold=False)

    # ================================================================ line cubicle
    yl0, yl1 = 170.0, 218.0
    s.rect(96, yl0, 206, yl1, 0.3, "4 1.2")
    s.text(203.5, yl0 + 4.2, "Line and neutral cubicle, line side", 2.7, "end", bold=True)
    s.vl(X, 170, 246)
    s.ct(X, 177.5); s.ct(X, 184.5)
    s.tag(X + 4.5, 178.4, ["2000:5  metering, regulator"], 2.4, bold=False); s.tag(X + 4.5, 185.4, ["2000:5  relays G1 and G2"], 2.4, bold=False)
    # voltage transformers on truck
    s.dot(X, 194); s.hl(X, 176, 194); xv = 176.0
    s.path(f"M{xv-6} 191.8l-2.2 2.2l2.2 2.2M{xv-9} 191.8l-2.2 2.2l2.2 2.2", LINE)
    s.vl(xv, 194, 196.4); s.fuse(xv, 199); s.vl(xv, 201.6, 203)
    yv = s.vt(xv, 203); s.vl(xv, yv, yv + 1.6); s.earth(xv, yv + 1.6)
    s.tag(xv + 5, 199.6, ["VT truck, 3 off", "14,400:120 V", "two windings"], 2.4)
    # arrester and capacitor
    s.dot(X, 207.5); s.hl(X, 160, 207.5)
    s.arrester(134, 207.5); s.vl(134, 214.5, 215.5)
    s.earth(134, 215.0)
    s.dot(134, 207.5, 0.6)
    s.vl(160, 207.5, 210.4); s.cap(160, 210.4); s.vl(160, 212, 215); s.earth(160, 215)
    s.tag(137.2, 211.6, ["18 kV arrester"], 2.3, bold=False); s.tag(163.3, 212.6, ["0.25 \u00b5F"], 2.3, bold=False)
    # generator terminals
    s.path(f"M{X} 222.5c2.4 1.1 2.4 1.9 0 3s-2.4 1.9 0 3", 0)
    s.tag(X + 4.5, 225.4, ["Bus duct, 100 x 10 mm copper bars, flexible links"], 2.4, bold=False)
    s.ct(X, 236.5); s.tag(X + 4.5, 237.4, ["1500:5  on the generator bushings"], 2.4, bold=False)

    # ================================================================ generator, exciter
    yg = 258.0
    s.circ(X, yg, 12, 0.6, "#fff"); s.text(X, yg + 0.6, "G", 6.0, "middle", bold=True); s.star(X, yg + 5.6, 2.0)
    s.tag(98.5, 246.0, [f"{G['mva']:.1f} MVA", "13.8 kV, 0.85 pf", f"{cur['rated']:.0f} A, 60 Hz", "1800 rpm, 4 pole", "X\u2033d 0.17 pu"], 2.5, "end")
    s.hl(X + 12, 146, yg, LINE)
    s.circ(151, yg, 5, 0.45); s.text(151, yg + 1.1, "E", 3.4, "middle", bold=True)
    s.tag(151, 267.2, ["Brushless exciter", "rotating diodes"], 2.4, "middle", bold=False)
    s.relay(136, 250.5, "64F"); s.poly([(136, 255.2), (136, yg)])
    s.rect(170, 249, 204, 267, LINE)
    s.tag(187, 253.4, ["Voltage regulator", "two channels", "41  field breaker"], 2.4, "middle")
    s.hl(156, 170, yg, LINE); s.flow(156, yg, 0)
    s.poly([(187, 249), (187, 222), (191, 222), (191, 206.5), (178.8, 206.5)]); s.flow(187, 249, -90)

    # ================================================================ neutral
    s.vl(X, 270, 306)
    s.ct(X, 274.5); s.tag(X + 4.5, 275.4, ["1500:5  on the generator bushings"], 2.4, bold=False)
    s.rect(96, 279, 206, 345, 0.3, "4 1.2")
    s.text(203.5, 283.2, "Line and neutral cubicle, neutral side", 2.7, "end", bold=True)
    s.ct(X, 285); s.ct(X, 292)
    s.tag(X + 4.5, 288.8, ["2000:5, two sets, relays G1 and G2"], 2.4, bold=False)
    s.hl(X - 8, X + 8, 299, 0.9); s.tag(X + 10, 299.9, ["Star bar"], 2.4, bold=False)
    s.switch(X, 306.5); s.tag(X + 4.5, 307.2, ["Isolating link"], 2.4, bold=False)
    s.vl(X, 309.5, 313)
    yn = s.xfmr(X, 313, 4.2)
    s.tag(X + 6.5, 318.4, ["Neutral earthing transformer", f"{C.NGT['kva']:.0f} kVA, 13.8 kV to 240 V, cast resin"], 2.5)
    s.vl(X, yn, yn + 2); s.hl(X, 138, yn + 2)
    s.resistor(138, yn + 2, 9.5)
    s.hl(X, 138, yn + 11.5); s.vl(X, yn + 11.5, yn + 13.5); s.earth(X, yn + 13.5)
    s.tag(142, yn + 6.0, [f"{er['r_secondary']:.2f} ohm, {er['i2']:.0f} A for one minute", f"holds an earth fault to {C.NGT['amps']:.0f} A"], 2.5, bold=False)

    # ================================================================ generator relay block
    x0, y0, x1, y1 = 20, 184, 84, 246
    s.rect(x0, y0, x1, y1, LINE)
    s.text(22, 188, "Generator relays G1 and G2", 2.8, bold=True)
    s.text(22, 191.4, "two alike, on separate transformer windings", 2.3)
    fn = [["87G", "51V", "46", "40", "32"], ["24", "27/59", "81", "60", "50/27"], ["49", "50BF", "27TN", "64G", "86G"]]
    for j, row in enumerate(fn):
        for i, t in enumerate(row):
            s.relay(27.0 + 12.5 * i, 199.5 + 13.2 * j, t)
    s.text(22, 236.6, "86G lockout trips 52G, field breaker 41", 2.3)
    s.text(22, 239.8, "and the fuel shut-off valves together.", 2.3)
    s.text(22, 243.0, "Hand reset.", 2.3)
    # signals into the block
    s.poly([(X - 2.4, 184.5), (91, 184.5), (91, 196), (84, 196)]); s.flow(84, 196, 0)
    s.poly([(X - 2.4, 236.5), (88, 236.5), (88, 230), (84, 230)]); s.flow(84, 230, 0)
    s.poly([(xv - 2.8, 212.66), (171.8, 212.66), (171.8, 219.8), (91, 219.8), (91, 210), (84, 210)]); s.flow(84, 210, 0)
    s.poly([(X - 2.4, 274.5), (76, 274.5), (76, 246)]); s.flow(76, 246, 90)
    s.poly([(X - 2.4, 292), (66, 292), (66, 246)]); s.flow(66, 246, 90)
    s.poly([(X, yn + 5.4), (56, yn + 5.4), (56, 246)]); s.flow(56, 246, 90)
    s.text(58, yn + 4.4, "neutral voltage: 64G (59N), 27TN", 2.3)
    # generator side voltage for the synchroniser, and the trip to 52G
    s.dot(106, 219.8, 0.6)
    s.poly([(106, 219.8), (106, 148.8), (94, 148.8), (94, 145.2)]); s.flow(94, 145.2, 90)
    s.poly([(80, 184), (80, 172), (103, 172), (103, 143), (X - 3.5, 143)]); s.flow(X - 3.5, 143, 180)
    s.text(82, 171, "trip from 86G", 2.3)

    # ================================================================ auxiliary transformer and 480 V
    xa, y48 = 300.0, 196.0
    s.dot(xa, YB); s.vl(xa, YB, 127); s.switch(xa, 130.5); s.vl(xa, 133.5, 135.5); s.fuse(xa, 138.5); s.vl(xa, 141.5, 150)
    s.tag(xa + 5, 129.6, ["Fused switch, 600 A", f"{C.XFMR['fuse']}E current limiting fuses"])
    s.tag(xa + 5, 144.4, [f"3 x 1/0 AWG, 15 kV, {l4['hv_amps']:.0f} A"], 2.5, bold=False)
    ya = s.xfmr(xa, 150, 6.5)
    s.delta(xa, 155.6); s.star(xa, 166.6)
    s.hl(xa + 6.5, xa + 12, 165.6); s.vl(xa + 12, 165.6, 168.4); s.earth(xa + 12, 168.4)
    s.tag(xa + 18, 153.4, ["Auxiliary transformer", f"{C.XFMR['kva']:.0f} kVA, 13.8 kV to 480/277 V", f"{C.XFMR['z']} %, natural ester filled", f"{l4['fla']:.0f} A at full load"])
    s.relay(284, 154, "49"); s.relay(284, 164.5, "63/71")
    s.poly([(288.7, 154), (293.5, 154)]); s.poly([(288.7, 164.5), (293.5, 164.5)])
    s.vl(xa, ya, 178); s.small_breaker(xa, 181.5, 6); s.vl(xa, 184.5, y48)
    s.ct(xa, 175.2, 2.0)
    s.tag(xa + 5.5, 180.4, ["Main breaker, 800 A", "50, 51, 51G"])
    x480 = (222.0, 582.0)
    s.hl(*x480, y48, BUS)
    s.text(xa + 6, y48 - 2.6, f"480 V motor control centre in the control house, 800 A, braced for 42 kA, fault level {l4['isc']/1000:.0f} kA", 2.9, bold=True)

    feeders = []
    for r in C.load_table():
        n = r["n"]
        for k in range(n):
            suf = f" {'ABC'[k]}" if n > 1 and r["kind"] != "feeder" else f" {k + 1}" if n > 1 else ""
            feeders.append((r, suf))
    pitch = (x480[1] - x480[0] - 16) / (len(feeders) - 1)
    for i, (r, suf) in enumerate(feeders):
        x = x480[0] + 8 + pitch * i
        s.vl(x, y48, y48 + 5); s.small_breaker(x, y48 + 7.1); s.vl(x, y48 + 9.2, y48 + 13)
        yy = y48 + 13
        if r is None:
            s.text(x + 1.0, yy + 3, "Spare, kept for jacking oil pump", 2.6, "start", rot=90)
            continue
        if r["kind"] in ("motor", "soft", "heater", "drive"):
            if r["kind"] == "drive":
                s.rect(x - 3.0, yy, x + 3.0, yy + 5.2, 0.4, fill="#fff"); s.text(x, yy + 3.4, "VSD", 2.2, "middle")
            elif r["kind"] == "soft":
                s.rect(x - 2.6, yy, x + 2.6, yy + 5.2, 0.4, fill="#fff"); s.path(f"M{x-1.6} {yy+4.2}L{x+1.6} {yy+1}", 0.3)
            else:
                s.path(f"M{x-1.5} {yy}V{yy+4.4}M{x+1.5} {yy}V{yy+4.4}", 0.4)
            yy += 5.2
        s.vl(x, yy, yy + 3)
        yy += 3
        if r["kind"] in ("motor", "soft", "drive"):
            s.circ(x, yy + 4.6, 4.6, 0.45); s.text(x, yy + 5.8, "M", 3.4, "middle", bold=True); yy += 9.2
        elif r["kind"] == "heater":
            s.rect(x - 2.4, yy, x + 2.4, yy + 9.2, 0.45); s.path(f"M{x-1.4} {yy+1.2}l2.8 1.7l-2.8 1.7l2.8 1.7l-2.8 1.7", 0.3); yy += 9.2
        else:
            s.flow(x, yy + 1.6, -90); yy += 1.6
        nm = r["name"]
        kw = f"{r['kw']:g} kW, {r['amps']:.0f} A, {C.WIRE[r['tag']]}"
        s.text(x - 1.2, yy + 2.6, f"{nm}{suf}", 2.6, "start", rot=90, bold=True)
        t, sf = r["tag"], suf.strip()
        lab = t if r["n"] == 1 else f"AC-{sf}" if r["kind"] == "feeder" else t[:-3] + sf if t.endswith("A/B") else f"{t}-{sf}"
        s.text(x + 2.6, yy + 2.6, f"{lab}  {kw}", 2.4, "start", rot=90)
    s.text(x480[0], 284.5, "Motors: breaker, contactor, overload relay (49, 50, 51). Start pump: soft starter held to three times running current. VSD: variable speed drive, holds the driven room at 30 Pa.", 2.5)

    # ================================================================ battery system
    yd = 318.0
    s.text(214, 293.5, "Direct current and uninterruptible supply", 3.1, bold=True)
    xc = 228.0
    s.vl(xc, 299, 302); s.tag(xc + 3, 300.6, ["from BC-1 feeder, 480 V"], 2.4, bold=False)
    s.rect(xc - 5, 302, xc + 5, 311, 0.45); s.path(f"M{xc-5} 311L{xc+5} 302M{xc-3.4} 304.6q0.9 -1.6 1.8 0t1.8 0M{xc+0.6} 308.4h3M{xc+0.6} 309.6h3", 0.3)
    s.vl(xc, 311, yd); s.tag(xc + 7.5, 305.4, ["Battery charger", "two rectifiers, 75 A"], 2.5)
    s.hl(214, 392, yd, 0.9); s.text(300, yd - 1.8, "125 V DC bus", 2.7, bold=True)
    xk = 222.0
    s.vl(xk, yd, yd + 4); s.fuse(xk, yd + 7); s.vl(xk, yd + 10, yd + 13)
    for k in range(3):
        s.path(f"M{xk-3.6} {yd+13+3*k}H{xk+3.6}M{xk-1.9} {yd+14.5+3*k}H{xk+1.9}", 0.5)
    s.vl(xk, yd + 20.5, yd + 22.6, LINE)
    s.tag(214, yd + 27, ["Station battery", f"{C.CELLS} gel cells, {C.AH:.0f} Ah", f"needs {bat['need']:.0f} Ah"], 2.5)
    s.relay(236, yd + 7.6, "27DC", 4.4); s.relay(247, yd + 7.6, "64DC", 4.4); s.poly([(236, yd), (236, yd + 3.2)]); s.poly([(247, yd), (247, yd + 3.2)])
    dl = [("M", "Emergency oil pump", "4 kW, one hour"), ("M", "Engine oil pump P-303", "1.1 kW, 34 minutes"), ("", "Turbine control", "and 24 V valves"), ("", "Protection panel", "relays G1, G2, regulator"), ("", "Switchgear", "trip and close coils"), ("", "Fire and gas", "panel, exit lights")]
    for i, (sym, a, b) in enumerate(dl):
        x = 262 + 14.5 * i
        s.vl(x, yd, yd + 4); s.small_breaker(x, yd + 6.1, 3.8); s.vl(x, yd + 8, yd + 11)
        yy = yd + 11
        if sym:
            s.circ(x, yy + 4.2, 4.2, 0.45); s.text(x, yy + 5.4, "M", 3.2, "middle", bold=True); yy += 8.4
        else:
            s.flow(x, yy + 1.6, -90); yy += 1.6
        s.text(x - 1.2, yy + 2.4, a, 2.5, "start", rot=90, bold=True); s.text(x + 2.4, yy + 2.4, b, 2.3, "start", rot=90)
    xu = 262 + 14.5 * 6 + 2
    s.vl(xu, yd, yd + 4); s.small_breaker(xu, yd + 6.1, 3.8); s.vl(xu, yd + 8, yd + 11)
    s.rect(xu - 5, yd + 11, xu + 5, yd + 20, 0.45); s.path(f"M{xu-5} {yd+20}L{xu+5} {yd+11}M{xu-3.8} {yd+13}h3M{xu-3.8} {yd+14.2}h3M{xu+0.4} {yd+17.8}q0.9 -1.6 1.8 0t1.8 0", 0.3)
    s.tag(xu + 7, yd + 14.6, ["Inverter 5 kVA", "and static switch,", "bypass from UPS-1"], 2.4)
    s.vl(xu, yd + 20, yd + 27); s.hl(xu - 8, 392, yd + 27, 0.8)
    s.text(xu - 8, yd + 31, "120 V AC: controls, network,", 2.4); s.text(xu - 8, yd + 34.2, "vibration monitor, fire panel", 2.4)

    # ================================================================ key to the symbols
    s.text(372, 126.5, "Symbols", 3.1, bold=True)
    key = [("Circuit breaker", lambda x, y: s.small_breaker(x, y, 5)), ("Breaker on a truck, can be drawn out", lambda x, y: s.breaker(x, y, 4.0)), ("Fuse", lambda x, y: s.fuse(x, y)), ("Switch or link", lambda x, y: s.switch(x, y)),
           ("Current transformer", lambda x, y: s.ct(x, y)), ("Power or voltage transformer", lambda x, y: s.vt(x, y - 4.8)), ("Winding in star, in delta", lambda x, y: (s.star(x - 2.6, y), s.delta(x + 2.8, y))), ("Connection to earth", lambda x, y: s.earth(x, y - 1)),
           ("Surge arrester", lambda x, y: s.arrester(x, y - 3.5)), ("Surge capacitor", lambda x, y: s.cap(x, y - 0.8)), ("Resistor", lambda x, y: s.resistor(x, y - 4.5)), ("Protection function, see table", lambda x, y: s.relay(x, y, "50")),
           ("Contactor", lambda x, y: s.path(f"M{x-1.5} {y-2.2}V{y+2.2}M{x+1.5} {y-2.2}V{y+2.2}", 0.4)), ("Soft starter", lambda x, y: (s.rect(x - 2.6, y - 2.6, x + 2.6, y + 2.6, 0.4, fill="#fff"), s.path(f"M{x-1.6} {y+1.6}L{x+1.6} {y-1.6}", 0.3))),
           ("Motor", lambda x, y: (s.circ(x, y, 4.6, 0.45), s.text(x, y + 1.2, "M", 3.4, "middle", bold=True))), ("Measuring or trip signal", lambda x, y: (s.poly([(x - 5, y), (x + 5, y)]), s.flow(x + 5, y, 0)))]
    for i, (nm, sym) in enumerate(key):
        x, y = 379 + 52.0 * (i % 4), 136 + 15.0 * (i // 4)
        sym(x, y)
        words, lines = nm.split(), [""]
        for w_ in words:
            if len(lines[-1]) + len(w_) > 24:
                lines.append("")
            lines[-1] = (lines[-1] + " " + w_).strip()
        s.tag(x + 7.5, y + 0.9 - 1.65 * (len(lines) - 1), lines, 2.5, bold=False)

    # ================================================================ tables
    rows = [["No.", "Function", "Measured from"]] + [[a, b, c] for a, b, c in C.PROTECTION]
    s.table(388, 21, rows, [17, 82, 95], title="Protection functions, ANSI device numbers", size=2.5, head=True)
    tot = lambda k: f"{dm[k]['kw']:.0f}"
    lt = [["Tag", "480 V load", "kW", "No.", "Run", "Start", "Hot stop"]]
    for r in C.load_table():
        cells = [r["input"] * r["n"] * st for st in r["states"]]
        lt.append([r["tag"], r["name"], f"{r['kw']:g}", str(r["n"]), *[f"{c:.0f}" if c >= 0.5 else "-" for c in cells]])
    lt.append(["", "Total from the transformer, kW", "", "", tot("running"), tot("starting"), tot("standby")])
    lt.append(["", f"Total, kVA (transformer {C.XFMR['kva']:.0f})", "", "", *[f"{dm[k]['kva']:.0f}" for k in ("running", "starting", "standby")]])
    s.table(214, 21, lt, [17, 62, 14, 11, 14, 14, 18], title="Load list, input power by state", size=2.5, head=True)

    # ================================================================ notes
    notes = [
        f"Short circuit at the 13.8 kV bus: generator {gf['sym']/1000:.1f} kA plus grid {uf['sym']/1000:.1f} kA, first cycle.",
        f"Generator fault current is {gf['asym']*100:.0f} % offset when 52G opens, so it needs a generator class breaker.",
        "Phases A, B, C are the generator's U, V, W. Its neutral ends come out in reverse order: A at X -3450, C at X -4350. Wire the differential relay by phase, not by position.",
        f"Motor sizes are those drawn by the other designers. The transformer also covers the larger first estimates of the brief, {C.demand(C.FIRST)['starting']['kva']:.0f} kVA while starting.",
        "Booster fans: one stopped gives an alarm; all three stopped unloads and trips the generator. The emergency oil pump starts on low oil pressure; P-303 on low oil pressure or any trip. The barring motor runs only with both jacking oil lines above 50 bar; the jacking pump starts only with filtered supply above 1 bar.",
        "Grid fault level and step-up transformer data to be confirmed by the utility.",
    ]
    s.note_block(400, 298, notes, 2.55, 184)
    return s


def main():
    out = book([draw()], "out/drawings/EL-001 single line diagram.pdf", "cache")
    print(out)
    return out


if __name__ == "__main__":
    main()
