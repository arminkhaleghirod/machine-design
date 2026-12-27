"""Four-pole synchronous generator: electromagnetic sizing, losses, reactances and weights."""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from . import ratings

MU0 = 4e-7 * np.pi


@dataclass
class Machine:
    kv: float = 13.8
    pf: float = 0.85
    hz: float = 60.0
    poles: int = 4
    slots: int = 96
    pitch: int = 20                 # coil throw, slots (24 per pole)
    bore: float = 1250.0            # mm
    gap: float = 20.0
    core: float = 1800.0            # gross stator length
    ducts: int = 20
    duct_w: float = 8.0
    slot_w: float = 19.0
    slot_h: float = 134.0
    bar_cu: float = 300.0           # copper per bar, mm2
    core_od: float = 2010.0
    rotor_slots: int = 40
    field_turns: int = 55           # per pole, five coils of eleven
    field_w: float = 30.0
    field_t: float = 8.0
    rslot_w: float = 34.0
    rslot_h: float = 138.0
    xdpp: float = 0.17              # subtransient reactance, specified minimum 0.16

    @property
    def rotor_od(self):
        return self.bore - 2 * self.gap


def size(m: Machine = Machine(), shaft_kw: float = ratings.SHAFT_CAP):
    kw = shaft_kw * ratings.ETA_GEAR * ratings.ETA_GEN
    mva = kw / m.pf / 1000
    amps = mva * 1e6 / (np.sqrt(3) * m.kv * 1000)
    vph = m.kv * 1000 / np.sqrt(3)
    q = m.slots / m.poles / 3
    n_ph = m.slots * 2 / 6
    kp = np.sin(m.pitch / (m.slots / m.poles) * np.pi / 2)
    kd = np.sin(np.pi / 6) / (q * np.sin(np.pi / 6 / q))
    kw_ = kp * kd
    flux = vph / (np.sqrt(2) * np.pi * m.hz * n_ph * kw_)
    tau = np.pi * m.bore / 1000 / m.poles
    iron = (m.core - m.ducts * m.duct_w) / 1000 * 0.95
    l_eff = (m.core - m.ducts * m.duct_w * 0.45) / 1000
    b1 = flux / (2 / np.pi * tau * l_eff)
    pitch = np.pi * m.bore / m.slots
    tooth13 = np.pi * (m.bore + 2 * m.slot_h / 3) / m.slots - m.slot_w
    b_tooth = b1 * pitch * l_eff / (tooth13 / 1000 * iron) / 1000
    yoke = (m.core_od - m.bore) / 2 - m.slot_h
    b_yoke = flux / 2 / (yoke / 1000 * iron)
    ac = m.slots * 2 * amps / (np.pi * m.bore / 1000)
    fg = b1 * m.gap / 1000 * 1.08 / MU0
    fa = 2.7 * n_ph * kw_ * amps / m.poles
    xl = 0.13
    xd = fa / fg + xl
    i = complex(m.pf, -np.sqrt(1 - m.pf**2))
    ef = abs(1 + 1j * xd * i)
    ff = ef * fg * 1.10                                   # 10 % for iron
    i_f = ff / m.field_turns
    a_f = m.field_w * m.field_t
    rho = 2.25e-8                                         # copper at 95 C
    turn = 2 * (m.core / 1000 + 1.35)
    cu_s = 3 * amps**2 * rho * turn * n_ph / (m.bar_cu * 1e-6) / 1000
    steel = 7650.0
    vol_core = np.pi / 4 * ((m.core_od / 1000) ** 2 - ((m.bore + 2 * m.slot_h) / 1000) ** 2) * iron
    vol_teeth = m.slots * tooth13 / 1000 * m.slot_h / 1000 * iron
    m_yoke, m_teeth = vol_core * steel, vol_teeth * steel
    w15 = 2.6                                             # W/kg at 1.5 T, 60 Hz, 0.35 mm sheet
    fe = 1.6 * w15 * (m_yoke * (b_yoke / 1.5) ** 2 + m_teeth * (b_tooth / 1.5) ** 2) / 1000
    mean_f = 2 * (m.core / 1000 + 0.95)
    r_f = rho * m.field_turns * m.poles * mean_f / (a_f * 1e-6)
    cu_f = i_f**2 * r_f / 1000
    r, w = m.rotor_od / 2000, ratings.N_GEN * np.pi / 30
    wind = 0.5 * 1.1 * w**3 * r**4 * 2 * np.pi * (m.core / 1000 + 1.0) * 0.0035 * 2 / 1000
    loss = dict(stator_copper=cu_s * 1.15, core=fe, field=cu_f, stray=0.0028 * mva * 1000, windage=wind, fans=55.0, bearings=16.0,
                exciter=0.12 * cu_f)
    total = sum(loss.values())
    vent = (total - loss["bearings"]) / (1.10 * 1.007 * 30)
    v_os = np.pi * m.rotor_od / 1000 * 1.2 * ratings.N_GEN / 60
    return dict(kw=kw, mva=mva, amps=amps, kw_factor=kw_, flux=flux, b_gap=b1, b_tooth=b_tooth, b_yoke=b_yoke, ac=ac,
                j_stator=amps / m.bar_cu, xd=xd, scr=1 / xd * 1.08, ef=ef, field_amps=i_f, j_field=i_f / a_f, loss=loss,
                loss_total=total, eff=kw / (kw + total), vent_m3s=vent, ring_hoop=7850 * v_os**2 / 1e6 * 2.5,
                surface_overspeed=v_os, m_yoke=m_yoke, m_teeth=m_teeth,
                m_bars=m.slots * 2 * (m.core / 1000 + 1.35) * m.bar_cu * 1e-6 * 8900,
                m_rotor_body=np.pi / 4 * (m.rotor_od / 1000) ** 2 * m.core / 1000 * 7850)


if __name__ == "__main__":
    s = size()
    for k, v in s.items():
        print(f"{k:18s}", {a: round(b, 1) for a, b in v.items()} if isinstance(v, dict) else round(float(v), 4))
