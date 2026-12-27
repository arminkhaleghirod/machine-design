"""Piping and instrument symbols on a sheet, after ISA-5.1 and ISO 10628-2. Coordinates are sheet millimetres, y down.

Draw every pipe first with pipe(), then flush(), then the symbols: each symbol blanks the pipe under it. Where two pipes cross, the upright one is broken.
"""
from __future__ import annotations

import math

from ..drawing import text_w

W = "#fff"


class Pid:
    def __init__(self, S, n=3.4):
        self.S, self.n, self.runs = S, n, []

    # ------------------------------------------------ pipes
    def pipe(self, *pts, w=0.6, dash=None):
        self.runs.append((list(pts), w, dash))

    def flush(self):
        segs = [(a, b, i) for i, (p, _, _) in enumerate(self.runs) for a, b in zip(p[:-1], p[1:])]
        for i, (p, w, dash) in enumerate(self.runs):
            d = ""
            for a, b in zip(p[:-1], p[1:]):
                self.S.sg.append((*a, *b, "pipe"))
                cuts = []
                if abs(a[0] - b[0]) < 1e-6:
                    lo, hi = sorted((a[1], b[1]))
                    cuts = sorted({round(c[1], 3) for c, e, j in segs if j != i and abs(c[1] - e[1]) < 1e-6 and lo + 1 < c[1] < hi - 1 and min(c[0], e[0]) + 1 < a[0] < max(c[0], e[0]) - 1})
                if not cuts:
                    d += f"M{a[0]:.2f} {a[1]:.2f}L{b[0]:.2f} {b[1]:.2f}"
                    continue
                y = lo
                for c in [*cuts, None]:
                    e = hi if c is None else c - 1.5
                    if e > y:
                        d += f"M{a[0]:.2f} {y:.2f}V{e:.2f}"
                    y = (c or 0) + 1.5
            self.S.path(d, w, dash=dash)
        self.runs = []

    def flow(self, x, y, d):
        """Flow arrow at a point; d in degrees, 0 to the right, 90 up."""
        t = math.radians(d)
        self.S.arrow(x + 1.7 * math.cos(t), y - 1.7 * math.sin(t), 180 - d, 3.4)

    def tag(self, x, y, s, up=False, anchor="middle"):
        """Line number beside a pipe: above a level one, left of an upright one."""
        self.S.text(x - 1.3 if up else x, y if up else y - 1.3, s, self.n * 0.94, anchor, rot=-90 if up else 0, halo=True)

    # ------------------------------------------------ helpers
    def _pt(self, x, y, o, u, v):
        t = math.radians(o)
        return x + u * math.cos(t) + v * math.sin(t), y - u * math.sin(t) + v * math.cos(t)

    def poly(self, x, y, o, pts, w=0.35, fill=W, close=True, dash=None):
        self.S.path("M" + "L".join("%.2f %.2f" % self._pt(x, y, o, *p) for p in pts) + ("Z" if close else ""), w, fill, dash)

    def blank(self, x, y, o, a, b=1.2):
        self.poly(x, y, o, [(-a, -b), (a, -b), (a, b), (-a, b)], 0)

    def label(self, x, y, s, anchor="start", bold=False):
        for i, t in enumerate([s] if isinstance(s, str) else s):
            self.S.text(x, y + i * self.n * 1.3, t, self.n, anchor, bold=bold and i == 0, halo=True)

    # ------------------------------------------------ valves. o: direction of flow in degrees
    def valve(self, x, y, o=0, kind="ball", s=3.6, note="", side=1):
        self.blank(x, y, o, s)
        if kind == "butterfly":
            self.poly(x, y, o, [(-2.4, -2.4), (-2.4, 2.4)], 0.4, "none", False); self.poly(x, y, o, [(2.4, -2.4), (2.4, 2.4)], 0.4, "none", False)
            self.poly(x, y, o, [(-2.4, 2.4), (2.4, -2.4)], 0.35, "none", False)
            self.S.circle(x, y, 0.8, 0, "#111")
        else:
            self.poly(x, y, o, [(-s, -2.2), (-s, 2.2), (s, -2.2), (s, 2.2)], 0.35)
            if kind == "ball":
                self.S.circle(x, y, 1.35, 0.35, W)
        if note:
            u = o % 180 == 90
            self.S.text(x + 4.2 * side if u else x, y + self.n * 0.35 if u else y - 3.4, note, self.n * 0.86, ("start" if side > 0 else "end") if u else "middle", halo=True)

    def check(self, x, y, o=0):
        self.blank(x, y, o, 2.8)
        self.poly(x, y, o, [(-2.8, -2.3), (-2.8, 2.3)], 0.4, "none", False); self.poly(x, y, o, [(2.8, -2.3), (2.8, 2.3)], 0.4, "none", False)
        self.poly(x, y, o, [(-2.8, -2.3), (2.8, 2.3)], 0.35, "none", False)
        self.S.circle(*self._pt(x, y, o, -2.8, -2.3), 0.75, 0, "#111")

    def control(self, x, y, o=0, act="dia", side=1, fail=""):
        """Valve with an actuator. act: dia (diaphragm), S (solenoid), spring (piston with spring), self (diaphragm fed by a sensing tube)."""
        self.valve(x, y, o, "globe")
        a, b = self._pt(x, y, o, 0, 0), self._pt(x, y, o, 0, -7.0 * side)
        self.S.path(f"M{a[0]:.2f} {a[1]:.2f}L{b[0]:.2f} {b[1]:.2f}", 0.35)
        if act in ("dia", "self"):
            p, q = self._pt(x, y, o, -3.4, -7.0 * side), self._pt(x, y, o, 3.4, -7.0 * side)
            self.S.path(f"M{p[0]:.2f} {p[1]:.2f}A3.4 3.4 0 0 {1 if side > 0 else 0} {q[0]:.2f} {q[1]:.2f}Z", 0.35, W)
        else:
            c = self._pt(x, y, o, 0, -9.2 * side)
            self.S.rect(c[0] - 2.6, c[1] - 2.6, c[0] + 2.6, c[1] + 2.6, 0.35, W)
            if act == "S":
                self.S.text(c[0], c[1] + 1.2, "S", 3.4, "middle")
            else:
                self.S.path(f"M{c[0]-1.8:.2f} {c[1]+1.8:.2f}l.9 -3.6l.9 3.6l.9 -3.6l.9 3.6", 0.25)
        if fail:
            q = self._pt(x, y, o, 0, 5.4 * side)
            self.S.text(q[0], q[1] + 1.2, fail, self.n * 0.86, "middle", halo=True)

    def three_way(self, x, y, ports=(180, 90, 0), s=3.8):
        for a in ports:
            self.poly(x, y, a, [(0, 0), (s, -2.3), (s, 2.3)], 0.35)

    def relief(self, x, y, right=True):
        """Angle relief valve: inlet from below, outlet to one side. (x, y) is the corner."""
        k = 1 if right else -1
        self.S.path(f"M{x} {y}l-2.2 4h4.4Z", 0.35, W)
        self.S.path(f"M{x} {y}l{4*k} -2.2v4.4Z", 0.35, W)
        self.S.path(f"M{x} {y}v-1.6l-1.6 -.7l3.2 -1.1l-3.2 -1.1l3.2 -1.1l-1.6 -.7", 0.3)

    # ------------------------------------------------ equipment
    def pump(self, x, y, d=90, r=6.5):
        self.S.circle(x, y, r, 0.45, W)
        t = [math.radians(d + a) for a in (0, 125, -125)]
        self.S.path("M" + "L".join(f"{x + r*math.cos(q):.2f} {y - r*math.sin(q):.2f}" for q in t) + "Z", 0.35)

    def motor(self, x, y, x1, y1, r=4.6, s="M"):
        """Motor at (x, y) driving the machine at (x1, y1)."""
        self.S.path(f"M{x} {y}L{x1} {y1}", 0.45, dash="2 1")
        self.S.circle(x, y, r, 0.4, W)
        self.S.text(x, y + 1.4, s, 3.9, "middle")

    def strainer(self, x, y, o=0, s=3.6):
        self.poly(x, y, o, [(-s, -2.8), (s, -2.8), (s, 2.8), (-s, 2.8)], 0.4)
        self.poly(x, y, o, [(-s, 2.8), (s, -2.8)], 0.3, "none", False, "1.2 0.8")

    def filter(self, x, y, o=0, a=7.0, b=5.0):
        self.poly(x, y, o, [(-a, -b), (a, -b), (a, b), (-a, b)], 0.45)
        self.poly(x, y, o, [(0, -b), (0, b)], 0.35, "none", False, "1.4 0.9")

    def orifice(self, x, y, o=0):
        self.blank(x, y, o, 0.8)
        for k in (-0.8, 0.8):
            self.poly(x, y, o, [(k, -2.8), (k, 2.8)], 0.35, "none", False)

    def reducer(self, x, y, o=0):
        self.poly(x, y, o, [(-2.2, -2.0), (2.2, -1.1), (2.2, 1.1), (-2.2, 2.0)], 0.35)

    def hose(self, x, y, o=0, a=5.0):
        self.blank(x, y, o, a)
        pts = [(-a + 2 * a * i / 40, 1.5 * math.sin(i / 40 * 6 * math.pi)) for i in range(41)]
        self.poly(x, y, o, pts, 0.45, "none", False)

    def bellows(self, x, y, o=0, a=3.4):
        self.blank(x, y, o, a)
        for k in (-a, a):
            self.poly(x, y, o, [(k, -2.4), (k, 2.4)], 0.35, "none", False)
        for sg in (-1, 1):
            self.poly(x, y, o, [(-a + 2 * a * i / 6, sg * (1.1 if i % 2 == 0 else 2.2)) for i in range(7)], 0.3, "none", False)

    def sight(self, x, y, o=0):
        self.poly(x, y, o, [(-3, -2.4), (3, -2.4), (3, 2.4), (-3, 2.4)], 0.4)
        self.S.circle(x, y, 1.5, 0.3)

    def meter(self, x, y, kind="turbine"):
        """Flow meter in the line: a turbine wheel, or the bent tubes of a mass flow meter."""
        self.poly(x, y, 0, [(-4.4, -3), (4.4, -3), (4.4, 3), (-4.4, 3)], 0.4)
        self.S.path(f"M{x} {y}c-1 -1.6 -3 -2 -3.4 0c.4 2 2.4 1.6 3.4 0c1 -1.6 3 -2 3.4 0c-.4 2 -2.4 1.6 -3.4 0" if kind == "turbine" else f"M{x-3} {y+1.6}v-1.6a3 2 0 0 1 6 0v1.6M{x-1.6} {y+1.6}v-1.2a1.6 1 0 0 1 3.2 0v1.2", 0.3)

    def chip(self, x, y, o=0):
        """Magnetic chip detector housing."""
        self.poly(x, y, o, [(-3.4, -2.6), (3.4, -2.6), (3.4, 2.6), (-3.4, 2.6)], 0.4)
        self.S.path(f"M{x-1.4} {y-1.5}v1.6a1.4 1.4 0 0 0 2.8 0v-1.6", 0.55)

    def arrester(self, x, y):
        self.S.rect(x - 2.8, y - 2.8, x + 2.8, y + 2.8, 0.4, W)
        for k in (-1.4, 0, 1.4):
            self.S.path(f"M{x+k} {y-2.8}v5.6", 0.25)

    def cooler(self, x0, y0, x1, y1, fans=1, below=True):
        """Air cooled bundle with its fans."""
        self.S.rect(x0, y0, x1, y1, 0.45, W)
        m = (y0 + y1) / 2
        k = (x1 - x0) / 6
        self.S.path(f"M{x0:.2f} {m:.2f}h{k:.2f}l{k/2:.2f} {-(y1-y0)*.32:.2f}l{k:.2f} {(y1-y0)*.64:.2f}l{k:.2f} {-(y1-y0)*.64:.2f}l{k:.2f} {(y1-y0)*.64:.2f}l{k/2:.2f} {-(y1-y0)*.32:.2f}h{k:.2f}", 0.35)

    def fan(self, x, y, r=5.2):
        self.S.circle(x, y, r, 0.4, W)
        self.S.path(f"M{x} {y}c-1 -1.6 -3.6 -2.2 -4.2 0c.6 2.2 3.2 1.6 4.2 0c1 -1.6 3.6 -2.2 4.2 0c-.6 2.2 -3.2 1.6 -4.2 0", 0.3)

    def vessel(self, x0, y0, x1, y1, r=3.0, w=0.55):
        self.S.path(f"M{x0+r} {y0}H{x1-r}a{r} {r} 0 0 1 {r} {r}V{y1-r}a{r} {r} 0 0 1 {-r} {r}H{x0+r}a{r} {r} 0 0 1 {-r} {-r}V{y0+r}a{r} {r} 0 0 1 {r} {-r}Z", w, W)

    def zone(self, x0, y0, x1, y1, t, tx=None, ty=None):
        """Edge of a skid or a room."""
        self.S.rect(x0, y0, x1, y1, 0.25, "none", "9 1.6 1.6 1.6 1.6 1.6")
        self.S.text(tx if tx is not None else x0 + 3, ty if ty is not None else y0 + self.n * 1.5, t, self.n * 1.12, bold=True, halo=True)

    # ------------------------------------------------ instruments
    def bubble(self, x, y, tag, frm=None, screen=True, r=5.3):
        """Instrument PT-101A at (x, y), joined to a point on the pipe. screen: also read in the control system."""
        a, _, b = tag.partition("-")
        if frm:
            L = math.hypot(frm[0] - x, frm[1] - y)
            q = (x + (frm[0] - x) / L * r, y + (frm[1] - y) / L * r)
            self.S.line(*frm, *q, 0.2)
            self.S.sg.pop()
        self.S.circle(x, y, r, 0.35, W)
        if screen:
            self.S.path(f"M{x-r} {y}h{2*r}", 0.25)
        if b:
            self.S.text(x, y - 0.95, a, self.n * 0.88, "middle"); self.S.text(x, y + self.n * 0.9, b, self.n * 0.88, "middle")
        else:
            self.S.text(x, y + (-0.7 if screen else 1.1), a, self.n * (0.8 if screen else 0.88), "middle")

    def signal(self, *pts):
        self.S.path("M" + "L".join(f"{x:.2f} {y:.2f}" for x, y in pts), 0.22, dash="1.8 1.1")
        for a, b in zip(pts[:-1], pts[1:]):
            self.S.sg.append((*a, *b, "signal"))

    def lock(self, x, y, k, r=4.4):
        """Interlock, numbered as in the table."""
        self.S.path(f"M{x} {y-r}l{r} {r}l{-r} {r}l{-r} {-r}Z", 0.35, W)
        self.S.text(x, y + 1.3, str(k), 3.6, "middle", bold=True)

    def flag(self, x, y, s, d=0, w=None):
        """Connection to something off this sheet or elsewhere on it. The pointed end is at (x, y) for flow leaving (d 0 right, 180 left), or the flat end takes the flow in."""
        n = self.n
        w = w or text_w(s, n) + 6
        k = 1 if d == 0 else -1
        x0, x1 = x, x + k * w
        self.S.path(f"M{x0:.2f} {y-3}H{x1 - k*3:.2f}L{x1:.2f} {y}L{x1 - k*3:.2f} {y+3}H{x0:.2f}Z", 0.35, W)
        self.S.text((x0 + x1) / 2 - k * 1.0, y + n * 0.36, s, n, "middle")

    def inlet(self, x, y, s, w=None):
        """Same shape, pointing right, with its point at (x, y): something that comes in."""
        w = w or text_w(s, self.n) + 6
        self.S.path(f"M{x:.2f} {y}l-3 -3h{-(w-3):.2f}v6h{w-3:.2f}Z", 0.35, W)
        self.S.text(x - w / 2 - 1, y + self.n * 0.36, s, self.n, "middle")

    def heater(self, x, y, a=7.0):
        """Electric heater element in a tank."""
        self.S.rect(x - a, y - 2, x + a, y + 2, 0.35, W)
        k = a / 4
        self.S.path(f"M{x-a+1:.2f} {y}" + "".join(f"l{k*0.43:.2f} {-1.2 if i % 2 == 0 else 1.2}l{k*0.43:.2f} {1.2 if i % 2 == 0 else -1.2}" for i in range(int((2 * a - 2) / (k * 0.86)))), 0.25)

    def breaks(self, x, y, o=0):
        """Flanges that are opened for an engine change."""
        self.blank(x, y, o, 0.9)
        for k in (-0.9, 0.9):
            self.poly(x, y, o, [(k, -2.9), (k, 2.9)], 0.5, "none", False)

    def legend(self, x, y, names, cols=2, w=112.0, dy=8.6, title="Symbols"):
        """Key to the symbols used. names: from KEY."""
        S = self.S
        S.text(x, y, title, S.ts * 1.05, bold=True)
        KEY = {"ball": ("Ball valve", lambda a, b: self.valve(a, b)), "gate": ("Gate valve", lambda a, b: self.valve(a, b, kind="gate")), "butterfly": ("Butterfly valve", lambda a, b: self.valve(a, b, kind="butterfly")),
               "check": ("Check valve, flow to the right", lambda a, b: self.check(a, b)), "control": ("Control valve", lambda a, b: self.control(a, b + 2.4)), "relief": ("Relief valve", lambda a, b: self.relief(a - 1, b + 0.5)),
               "S": ("Shutoff valve, solenoid and spring", lambda a, b: self.control(a, b + 3.4, act="S")), "three": ("Three-way valve", lambda a, b: self.three_way(a, b)), "orifice": ("Orifice plate", lambda a, b: self.orifice(a, b)),
               "hose": ("Hose", lambda a, b: self.hose(a, b)), "bellows": ("Expansion joint", lambda a, b: self.bellows(a, b)), "strainer": ("Strainer", lambda a, b: self.strainer(a, b)), "filter": ("Filter", lambda a, b: self.filter(a, b, 0, 5, 3)),
               "sight": ("Sight glass", lambda a, b: self.sight(a, b)), "chip": ("Magnetic chip detector", lambda a, b: self.chip(a, b)), "breaks": ("Flanges opened for an engine change", lambda a, b: self.breaks(a, b)),
               "field": ("Instrument read on the spot", lambda a, b: self.bubble(a, b, "PI-", screen=False, r=3.8)), "screen": ("Instrument on the control screen", lambda a, b: self.bubble(a, b, "PT-", r=3.8)),
               "lock": ("Interlock, see table", lambda a, b: self.lock(a, b, 1, 3.8)), "fan": ("Fan", lambda a, b: self.fan(a, b, 3.8))}
        rows = math.ceil(len(names) / cols)
        for i, k in enumerate(names):
            t, f = KEY[k]
            a, b = x + 6 + (i // rows) * w, y + 9 + (i % rows) * dy
            if k not in ("field", "screen", "lock", "fan", "relief", "three"):
                S.path(f"M{a-6} {b + {'control': 2.4, 'S': 3.4}.get(k, 0)}h12", 0.6)
            f(a, b)
            S.text(a + 9, b + 1.2, t, self.n)
        return y + 9 + rows * dy

    def shifted(self, dy, fn):
        """Run fn, then move everything it drew down by dy."""
        S = self.S
        a, b, c = len(S.el), len(S.tb), len(S.sg)
        fn(S, self)
        S.el[a:] = [f'<g transform="translate(0 {dy})">' + "".join(S.el[a:]) + "</g>"]
        S.tb[b:] = [([(x, y + dy) for x, y in q], t, h) for q, t, h in S.tb[b:]]
        S.sg[c:] = [(x1, y1 + dy, x2, y2 + dy, k) for x1, y1, x2, y2, k in S.sg[c:]]
