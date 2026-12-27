"""Shaft vibration: lateral critical speeds, twisting modes, short circuit and load rejection."""
from __future__ import annotations

import numpy as np
from scipy.linalg import eig, eigh, solve
from scipy.integrate import solve_ivp

E, G, RHO = 206e9, 79.3e9, 7850.0


class Beam:
    """Timoshenko beam rotor with gyroscopics. Sections are (length, OD, ID, stiffness factor, extra kg/m) in metres."""

    def __init__(self, sections, max_el=0.09):
        self.x, els = [0.0], []
        for L, od, idd, kf, extra in sections:
            n = max(1, int(np.ceil(L / max_el)))
            for _ in range(n):
                els.append((L / n, od, idd, kf, extra))
                self.x.append(self.x[-1] + L / n)
        self.x = np.array(self.x)
        n = 4 * len(self.x)
        self.M, self.K, self.Gy = np.zeros((n, n)), np.zeros((n, n)), np.zeros((n, n))
        self.mass = 0.0
        for e, (L, od, idd, kf, extra) in enumerate(els):
            A, I = np.pi / 4 * (od**2 - idd**2), np.pi / 64 * (od**4 - idd**4)
            phi = 12 * E * I * kf / (G * A * 0.886 * L**2)
            k = E * I * kf / ((1 + phi) * L**3) * np.array([
                [12, 6 * L, -12, 6 * L], [6 * L, (4 + phi) * L**2, -6 * L, (2 - phi) * L**2],
                [-12, -6 * L, 12, -6 * L], [6 * L, (2 - phi) * L**2, -6 * L, (4 + phi) * L**2]])
            mu = RHO * A + extra
            mt = mu * L / 420 * np.array([[156, 22 * L, 54, -13 * L], [22 * L, 4 * L**2, 13 * L, -3 * L**2],
                                          [54, 13 * L, 156, -22 * L], [-13 * L, -3 * L**2, -22 * L, 4 * L**2]])
            rot = np.array([[36, 3 * L, -36, 3 * L], [3 * L, 4 * L**2, -3 * L, -L**2],
                            [-36, -3 * L, 36, -3 * L], [3 * L, -L**2, -3 * L, 4 * L**2]]) / (30 * L)
            mr = RHO * I * rot
            gy = 2 * RHO * I * rot
            ix = [4 * e, 4 * e + 2, 4 * e + 4, 4 * e + 6]
            iy = [4 * e + 1, 4 * e + 3, 4 * e + 5, 4 * e + 7]
            for d in (ix, iy):
                self.K[np.ix_(d, d)] += k
                self.M[np.ix_(d, d)] += mt + mr
            self.Gy[np.ix_(ix, iy)] += gy
            self.Gy[np.ix_(iy, ix)] -= gy
            self.mass += mu * L

    def node(self, x):
        return int(np.argmin(abs(self.x - x)))

    def disk(self, x, m, jp, jd=None):
        i = 4 * self.node(x)
        jd = jp / 2 if jd is None else jd
        self.M[i, i] += m; self.M[i + 1, i + 1] += m
        self.M[i + 2, i + 2] += jd; self.M[i + 3, i + 3] += jd
        self.Gy[i + 2, i + 3] += jp; self.Gy[i + 3, i + 2] -= jp
        self.mass += m
        return self

    def supported(self, bearings):
        """bearings: list of (x, K 2x2 N/m, C 2x2 Ns/m)."""
        K, C = self.K.copy(), np.zeros_like(self.K)
        for x, kb, cb in bearings:
            i = 4 * self.node(x)
            K[i:i + 2, i:i + 2] += kb
            C[i:i + 2, i:i + 2] += cb
        return K, C

    def damped_modes(self, bearings, rpm, top=6):
        K, C = self.supported(bearings)
        w = rpm * np.pi / 30
        n = len(K)
        D = C + w * self.Gy
        A = np.block([[np.zeros((n, n)), np.eye(n)], [-solve(self.M, K), -solve(self.M, D)]])
        s = np.linalg.eigvals(A)
        s = s[s.imag > 1.0]
        s = s[np.argsort(s.imag)]
        return [(z.imag * 60 / 2 / np.pi, -2 * np.pi * z.real / z.imag) for z in s if -2 * np.pi * z.real / z.imag < 6][:top]

    def response(self, bearings, unbalance, probe, rpms):
        """Synchronous response amplitude (micrometres, zero to peak) at probe positions."""
        K, C = self.supported(bearings)
        out = []
        for rpm in rpms:
            w = rpm * np.pi / 30
            f = np.zeros(len(K), complex)
            for x, me in unbalance:                       # me in kg m
                i = 4 * self.node(x)
                f[i] += me * w**2; f[i + 1] += -1j * me * w**2
            q = np.linalg.solve(K - w**2 * self.M + 1j * w * (C + w * self.Gy), f)
            out.append([max(abs(q[4 * self.node(p)]), abs(q[4 * self.node(p) + 1])) * 1e6 for p in probe])
        return np.array(out)


def peaks(rpms, amp):
    """Critical speeds and amplification factors from a response curve."""
    out = []
    for i in range(1, len(rpms) - 1):
        if amp[i] > amp[i - 1] and amp[i] >= amp[i + 1]:
            half = amp[i] * 0.707
            lo = i
            while lo > 0 and amp[lo] > half:
                lo -= 1
            hi = i
            while hi < len(amp) - 1 and amp[hi] > half:
                hi += 1
            af = rpms[i] / max(rpms[hi] - rpms[lo], 1e-9)
            if af > 2.5:
                out.append((float(rpms[i]), float(af)))
    return out


class Train:
    """Torsional model, all values referred to the generator shaft. J in kg m2, k in Nm/rad."""

    def __init__(self, names, J, k, damping=0.012):
        self.names, self.J, self.k = names, np.array(J, float), np.array(k, float)
        n = len(J)
        self.K = np.zeros((n, n))
        for i, kk in enumerate(self.k):
            self.K[i, i] += kk; self.K[i + 1, i + 1] += kk
            self.K[i, i + 1] -= kk; self.K[i + 1, i] -= kk
        w2, self.V = eigh(self.K, np.diag(self.J))
        self.w = np.sqrt(np.maximum(w2, 0))
        self.zeta = damping

    @property
    def hz(self):
        return self.w / 2 / np.pi

    def run(self, torque, t_end, theta0=None):
        """torque(t) -> vector. Returns time and shaft torques. Modal damping."""
        V, w, z = self.V, self.w, self.zeta
        x0 = np.zeros(len(self.J)) if theta0 is None else theta0
        q0 = V.T @ (self.J * x0)

        def f(t, y):
            q, v = y[:len(w)], y[len(w):]
            return np.concatenate([v, V.T @ torque(t) - 2 * z * w * v - w**2 * q])
        s = solve_ivp(f, (0, t_end), np.concatenate([q0, np.zeros(len(w))]), max_step=4e-4, rtol=1e-6)
        x = V @ s.y[:len(w)]
        return s.t, (self.k[:, None] * (x[:-1] - x[1:]))

    def steady(self, T):
        """Wind-up angles for steady torque vector T that sums to zero."""
        return np.linalg.lstsq(self.K, T, rcond=None)[0]


def short_circuit(train, gen_index, T_steady, T_rated, xdpp, pf, kind="line-line", clear=0.30):
    """Shaft torque through a terminal short circuit. T_steady is the drive torque vector at rated load."""
    w = 2 * np.pi * 60
    amp = T_rated / (xdpp * pf)
    ta, td = 0.12, 0.06

    def torque(t):
        T = T_steady.copy()
        T[gen_index] = 0.0                                 # the grid load vanishes, the fault torque replaces it
        if t < clear:
            if kind == "three-phase":
                e = amp * np.exp(-t / ta) * np.sin(w * t)
            else:
                e = amp * np.sqrt(3) / 2 * (np.exp(-t / ta) * np.sin(w * t) - 0.5 * np.exp(-t / td) * np.sin(2 * w * t))
            T[gen_index] = -e
        return T
    return train.run(torque, 0.5, train.steady(T_steady))


if __name__ == "__main__":
    # closed-form checks before trusting the solver
    L, d = 2.0, 0.1
    b = Beam([(L, d, 0, 1.0, 0)], 0.05)
    stiff = np.eye(2) * 1e13
    f1 = b.damped_modes([(0, stiff, np.zeros((2, 2))), (L, stiff, np.zeros((2, 2)))], 0.0)[0][0] / 60
    ref = np.pi / 2 / L**2 * np.sqrt(E * d**2 / 16 / RHO)
    t = Train(["a", "b"], [2.0, 3.0], [1e5])
    print(f"simply supported beam: {f1:.2f} Hz against {ref:.2f} Hz;  two-mass twist: {t.hz[1]:.3f} Hz against {np.sqrt(1e5*(1/2+1/3))/2/np.pi:.3f} Hz")
