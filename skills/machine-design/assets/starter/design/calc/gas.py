"""Gas properties from the NASA 7-term polynomials (GRI-Mech 3.0 thermo file).

A stream is an array of molar flows in kmol/s, ordered as SPECIES. Enthalpies are sensible,
measured from 298.15 K, so fuel heat release enters separately as a lower heating value.
"""
from __future__ import annotations

import numpy as np

RU = 8.314462618  # kJ/kmol/K
T_REF = 298.15
SPECIES = ("N2", "O2", "AR", "CO2", "H2O")
M = np.array([28.0134, 31.9988, 39.948, 44.0095, 18.01528])  # kg/kmol

_LOW = np.array([
    [3.298677, 1.4082404e-3, -3.963222e-6, 5.641515e-9, -2.444854e-12, -1020.8999, 3.950372],
    [3.78245636, -2.99673416e-3, 9.84730201e-6, -9.68129509e-9, 3.24372837e-12, -1063.94356, 3.65767573],
    [2.5, 0, 0, 0, 0, -745.375, 4.366],
    [2.35677352, 8.98459677e-3, -7.12356269e-6, 2.45919022e-9, -1.43699548e-13, -48371.9697, 9.90105222],
    [4.19864056, -2.03643410e-3, 6.52040211e-6, -5.48797062e-9, 1.77197817e-12, -30293.7267, -0.849032208],
])
_HIGH = np.array([
    [2.92664, 1.4879768e-3, -5.68476e-7, 1.0097038e-10, -6.753351e-15, -922.7977, 5.980528],
    [3.28253784, 1.48308754e-3, -7.57966669e-7, 2.09470555e-10, -2.16717794e-14, -1088.45772, 5.45323129],
    [2.5, 0, 0, 0, 0, -745.375, 4.366],
    [3.85746029, 4.41437026e-3, -2.21481404e-6, 5.23490188e-10, -4.72084164e-14, -48759.166, 2.27163806],
    [3.03399249, 2.17691804e-3, -1.64072518e-7, -9.70419870e-11, 1.68200992e-14, -30004.2971, 4.96677010],
])


def _coef(t):
    return _LOW if t < 1000.0 else _HIGH


def h_abs(t):
    """Molar enthalpy including formation, kJ/kmol."""
    a = _coef(t)
    return RU * (a[:, 0] * t + a[:, 1] * t**2 / 2 + a[:, 2] * t**3 / 3 + a[:, 3] * t**4 / 4
                 + a[:, 4] * t**5 / 5 + a[:, 5])


_H298 = h_abs(T_REF)


def h(t):
    return h_abs(t) - _H298


def cp(t):
    a = _coef(t)
    return RU * (a[:, 0] + a[:, 1] * t + a[:, 2] * t**2 + a[:, 3] * t**3 + a[:, 4] * t**4)


def s0(t):
    a = _coef(t)
    return RU * (a[:, 0] * np.log(t) + a[:, 1] * t + a[:, 2] * t**2 / 2 + a[:, 3] * t**3 / 3
                 + a[:, 4] * t**4 / 4 + a[:, 6])


def H(n, t):
    """Stream enthalpy flow, kW."""
    return float(n @ h(t))


def mass(n):
    return float(n @ M)


def cp_mass(n, t):
    return float(n @ cp(t)) / mass(n)


def gamma(n, t):
    c = float(n @ cp(t)) / n.sum()
    return c / (c - RU)


def r_mass(n):
    return RU * n.sum() / mass(n)


def T_from_H(n, target, guess=900.0):
    t = guess
    for _ in range(60):
        dt = (target - H(n, t)) / float(n @ cp(t))
        t = min(max(t + dt, 150.0), 3400.0)
        if abs(dt) < 1e-7:
            break
    return t


def T_from_s0(n, target, guess=700.0):
    t = guess
    for _ in range(80):
        dt = (target - float(n @ s0(t))) / (float(n @ cp(t)) / t)
        t = min(max(t + dt, 120.0), 3400.0)
        if abs(dt) < 1e-7:
            break
    return t


def humid_air(m_total, humidity=0.00637):
    """Moist air, kg/s. Default humidity is 60 % RH at 15 C (kg water per kg dry air)."""
    dry = m_total / (1 + humidity)
    x = np.array([0.78084, 0.20946, 0.00934, 0.0004, 0.0])
    x /= x.sum()
    n = x * dry / float(x @ M)
    n[4] += dry * humidity / M[4]
    return n


def saturation_humidity(t_c, rh, p_pa=101325.0):
    """Humidity ratio from relative humidity (Magnus form)."""
    pv = rh * 610.94 * np.exp(17.625 * t_c / (t_c + 243.04))
    return 0.62198 * pv / (p_pa - pv)


def compress(n, t, pr, eta_p):
    """Polytropic compression. Returns exit temperature and power, kW."""
    s = float(n @ s0(t)) + RU * n.sum() * np.log(pr) / eta_p
    t2 = T_from_s0(n, s, t * pr**0.29)
    return t2, H(n, t2) - H(n, t)


def expand(n, t, pr, eta_p):
    """Polytropic expansion through pressure ratio pr (>1). Returns exit temperature and power, kW."""
    s = float(n @ s0(t)) - eta_p * RU * n.sum() * np.log(pr)
    t2 = T_from_s0(n, s, t * pr**-0.23)
    return t2, H(n, t) - H(n, t2)


def expand_for_power(n, t, power, eta_p):
    """Pressure ratio a turbine needs to make a given power, kW."""
    t2 = T_from_H(n, H(n, t) - power, t * 0.8)
    pr = np.exp((float(n @ s0(t)) - float(n @ s0(t2))) / (eta_p * RU * n.sum()))
    return t2, pr


def burn(n, t3, m_fuel, lhv, carbon, hydrogen, eff=0.998, water=0.0, t_water=300.0):
    """Burn C_x H_y fuel (lhv in kJ/kg) in stream n, with optional liquid water injection, kg/s."""
    mw = 12.011 * carbon + 1.008 * hydrogen
    k = m_fuel / mw
    out = n.copy()
    out[1] -= k * (carbon + hydrogen / 4)
    out[3] += k * carbon
    out[4] += k * hydrogen / 2 + water / M[4]
    heat = H(n, t3) + m_fuel * lhv * eff - water * (2442.0 - 4.186 * (t_water - T_REF))
    return out, T_from_H(out, heat, 1600.0)


def self_check():
    """Compare against handbook values; returns (name, computed, reference) rows."""
    h0 = _H298 / 1000
    ch4 = -74.6
    lhv = -(h0[3] + 2 * h0[4] - ch4 - 2 * h0[1]) * 1000 / 16.043
    air = humid_air(1.0, 0.0)
    return [
        ("CO2 formation enthalpy, kJ/mol", h0[3], -393.5),
        ("H2O formation enthalpy, kJ/mol", h0[4], -241.8),
        ("methane lower heating value, kJ/kg", lhv, 50030.0),
        ("dry air cp at 300 K, kJ/kg/K", cp_mass(air, 300.0), 1.005),
        ("dry air cp at 1200 K, kJ/kg/K", cp_mass(air, 1200.0), 1.173),
        ("polynomial join at 1000 K, max cp jump %",
         100 * max(abs(RU * (_LOW[:, :5] - _HIGH[:, :5]) @ np.array([1, 1e3, 1e6, 1e9, 1e12])) / cp(999.9)), 0.0),
    ]


if __name__ == "__main__":
    for name, got, ref in self_check():
        print(f"{name:48s} {got:12.4f}  ref {ref}")
