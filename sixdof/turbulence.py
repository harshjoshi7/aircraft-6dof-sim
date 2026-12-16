"""Atmospheric disturbances for the closed-loop runs: Dryden turbulence, the logarithmic
wind-shear profile and the discrete 1-cosine gust (MIL-HDBK-1797 / MIL-F-8785C, low altitude).

Dryden, low altitude (h < 1000 ft), with h in ft and W20 the wind speed at 20 ft:
    L_w = h,  L_u = L_v = h / (0.177 + 0.000823 h)^1.2
    sigma_w = 0.1 W20,  sigma_u = sigma_v = sigma_w / (0.177 + 0.000823 h)^0.4
Spectra (spatial frequency Omega, path coordinate xi = V t):
    Phi_u = sigma_u^2 (2 L_u / pi) / (1 + (L_u Omega)^2)
    Phi_v = sigma_v^2 (L_v / pi) (1 + 3 (L_v Omega)^2) / (1 + (L_v Omega)^2)^2   (same for w)
with autocorrelations
    R_u(xi) = sigma_u^2 exp(-xi / L_u),   R_v(xi) = sigma_v^2 exp(-xi / L_v) (1 - xi / (2 L_v)).

Discretisation is exact for white-noise input (no dependence on the step size):
  - u: first-order Gauss-Markov,  x+ = a x + sigma sqrt(1 - a^2) n,  a = exp(-dt / T), T = L / V.
  - v, w: shaping filter (1 + sqrt(3) T s) / (1 + T s)^2 in state-space form
        z'' + (2/T) z' + z / T^2 = n / T^2,   y = K (z + sqrt(3) T z'),
    stationary covariance P = diag(1/(4T), 1/(4T^3)) for unit-intensity noise, output
    variance 1/T, so K = sigma sqrt(T). One step: s+ = Ad s + chol(P - Ad P Ad^T) n, with the
    closed-form matrix exponential of the critically damped system.
The turbulence axes follow the flight path in the horizontal plane (u along the ground
track, v to its right, w down), as is usual for flight simulation. Only the translational
components are modelled; the rotational (p, q, r) gust terms of the standard are omitted.

Random numbers come from mulberry32 with the Box-Muller transform, the same generator as
web/js/aplogic.js, so a seed reproduces the same turbulence in Python and in the browser.

Wind shear (MIL-F-8785C, Category C flight phases, z0 = 0.15 ft):
    W(h) = W20 ln(h / z0) / ln(20 ft / z0)
1-cosine gust of amplitude A and gust length d along the path: A/2 (1 - cos(pi s / d)) for
0 <= s <= 2d, zero elsewhere.
"""
import math

import numpy as np

FT = 0.3048
Z0 = 0.15 * FT          # surface roughness length for Category C (terminal) flight phases [m]
H20 = 20 * FT           # reference height of W20 [m]


class Mulberry32:
    """Seedable uniform generator, bit-for-bit the mulberry32 of web/js/aplogic.js."""

    def __init__(self, seed):
        self.a = int(seed) & 0xFFFFFFFF

    def random(self):
        self.a = (self.a + 0x6D2B79F5) & 0xFFFFFFFF
        t = self.a
        t = _imul(t ^ (t >> 15), t | 1)
        t ^= (t + _imul(t ^ (t >> 7), t | 61)) & 0xFFFFFFFF
        t &= 0xFFFFFFFF
        return ((t ^ (t >> 14)) & 0xFFFFFFFF) / 4294967296.0

    def gaussian(self):
        """Box-Muller, as main.js gaussian()."""
        return math.sqrt(-2.0 * math.log(self.random() + 1e-12)) * math.cos(2.0 * math.pi * self.random())


def _imul(a, b):
    return (a * b) & 0xFFFFFFFF


def dryden_scales(h, W20, Lw_min=0.0):
    """Low-altitude Dryden scale lengths [m] and intensities [m/s] at height h [m]
    (clamped to 10-1000 ft as the standard's low-altitude model) for wind W20 [m/s] at 20 ft.
    Lw_min: optional floor on the vertical scale length (sensitivity runs only)."""
    hf = min(max(h / FT, 10.0), 1000.0)
    k = 0.177 + 0.000823 * hf
    Lu = hf / k ** 1.2 * FT
    Lw = max(hf * FT, Lw_min)
    sw = 0.1 * W20
    su = sw / k ** 0.4
    return dict(Lu=Lu, Lv=Lu, Lw=Lw, su=su, sv=su, sw=sw)


def shear_factor(h):
    """W(h) / W20 for the logarithmic profile, h [m] above the ground (floored at 2 z0)."""
    return math.log(max(h, 2 * Z0) / Z0) / math.log(H20 / Z0)


def gust_1cos(s, d, A):
    """1-cosine gust velocity at path distance s [m] into a gust of length d [m], amplitude A."""
    return 0.5 * A * (1.0 - math.cos(math.pi * s / d)) if 0.0 <= s <= 2.0 * d else 0.0


def _tail(x, m):
    """sum_{k>=m} x^k / k!, without the cancellation of e^x - (1 + x + ...) at small x."""
    if x < 0.5:
        term = x ** m / math.factorial(m)
        out = 0.0
        for k in range(m, m + 25):
            out += term
            term *= x / (k + 1)
        return out
    return math.exp(x) - sum(x ** k / math.factorial(k) for k in range(m))


def _second_order_step(T, dt):
    """State transition Ad and the Cholesky factor of the exact process-noise covariance
    Qd = int_0^dt e^{A tau} B B^T e^{A^T tau} dtau of the critically damped shaping filter
    (B = [0, 1/T^2]). With e^{A tau} B = T^-2 e^{-tau/T} [tau, 1 - tau/T] and x = 2 dt / T:
        I0 = int e^{-2tau/T} = T/2 (1 - e^-x),  I1 = int tau e^{-2tau/T} = (T/2)^2 e^-x S2(x),
        I2 = int tau^2 e^{-2tau/T} = 2 (T/2)^3 e^-x S3(x),  S_m(x) = sum_{k>=m} x^k / k!,
    q11 = I2 / T^4, q21 = (I1 - I2 / T) / T^4, q22 = (I0 - 2 I1 / T + I2 / T^2) / T^4.
    (Forming Qd as P - Ad P Ad^T instead loses about six digits at dt/T ~ 1e-3.)"""
    e = math.exp(-dt / T)
    r = dt / T
    Ad = ((e * (1 + r), e * dt), (-e * dt / T ** 2, e * (1 - r)))
    x, h = 2 * dt / T, T / 2
    ex = math.exp(-x)
    I0 = -h * math.expm1(-x)
    I1 = h * h * ex * _tail(x, 2)
    I2 = 2 * h ** 3 * ex * _tail(x, 3)
    T4 = T ** 4
    q11, q21, q22 = I2 / T4, (I1 - I2 / T) / T4, (I0 - 2 * I1 / T + I2 / T ** 2) / T4
    l11 = math.sqrt(max(q11, 0.0))
    l21 = q21 / l11 if l11 > 0 else 0.0
    l22 = math.sqrt(max(q22 - l21 * l21, 0.0))
    return Ad, ((l11, 0.0), (l21, l22))


class Dryden:
    """Dryden translational turbulence. State per component; works on n independent
    realisations at once (n = 1 in flight, many for the statistics check)."""

    def __init__(self, seed=1, n=1, rng=None, Lw_min=0.0):
        self.rng = rng or Mulberry32(seed)
        self.n = n
        self.xu = np.zeros(n)
        self.sv = np.zeros((2, n))
        self.sw = np.zeros((2, n))
        self.started = False
        self.Lw_min = Lw_min

    def _noise(self, k):
        if hasattr(self.rng, "standard_normal"):        # numpy Generator: fast path for large ensembles
            return self.rng.standard_normal((k, self.n))
        return np.array([[self.rng.gaussian() for _ in range(self.n)] for _ in range(k)])

    def start_stationary(self, V, h, W20):
        """Draw the initial filter states from the stationary distribution."""
        sc = dryden_scales(h, W20, self.Lw_min)
        self.xu = self._noise(1)[0]
        for name in ("v", "w"):
            T = sc["L" + name] / max(V, 1.0)
            st = np.sqrt([1 / (4 * T), 1 / (4 * T ** 3)])[:, None] * self._noise(2)
            setattr(self, "s" + name, st)
        self.started = True

    def output(self, V, h, W20):
        """Current gusts (u, v, w) [m/s] in path axes from the filter states."""
        if not self.started:
            self.start_stationary(V, h, W20)
        sc = dryden_scales(h, W20, self.Lw_min)
        V = max(V, 1.0)
        out = [sc["su"] * self.xu]
        for name in ("v", "w"):
            T = sc["L" + name] / V
            s = getattr(self, "s" + name)
            out.append(sc["s" + name] * math.sqrt(T) * (s[0] + math.sqrt(3.0) * T * s[1]))
        return out[0], out[1], out[2]

    def step(self, dt, V, h, W20):
        """Advance the filters by dt at airspeed V [m/s] and height h [m]; returns the new
        gusts (u, v, w) [m/s] in path axes (arrays of length n)."""
        if not self.started:
            self.start_stationary(V, h, W20)
        sc = dryden_scales(h, W20, self.Lw_min)
        Vc = max(V, 1.0)
        nu = self._noise(5)
        a = math.exp(-dt * Vc / sc["Lu"])
        self.xu = a * self.xu + math.sqrt(1 - a * a) * nu[0]
        for k, name in enumerate(("v", "w")):
            Ad, Lc = _second_order_step(sc["L" + name] / Vc, dt)
            s, n0, n1 = getattr(self, "s" + name), nu[1 + 2 * k], nu[2 + 2 * k]
            setattr(self, "s" + name, np.array([Ad[0][0] * s[0] + Ad[0][1] * s[1] + Lc[0][0] * n0,
                                                Ad[1][0] * s[0] + Ad[1][1] * s[1] + Lc[1][0] * n0 + Lc[1][1] * n1]))
        return self.output(V, h, W20)

    def autocorr_theory(self, comp, lag_m, L, sigma):
        """Analytic autocorrelation at path lag lag_m [m] (for the validation)."""
        x = lag_m / L
        return sigma ** 2 * math.exp(-x) * (1.0 if comp == "u" else 1.0 - 0.5 * x)


class WindField:
    """Mean wind with log shear, Dryden turbulence and an optional 1-cosine gust, sampled
    once per integration step. Call (t, x, dt, V_air) -> (W_ned, W_rate_ned): the wind at the
    start of the step and its rate over the step (piecewise-linear wind for RK4).

    W20:      mean wind vector at 20 ft [m/s, NED]; the profile scales it with height.
    turb_W20: wind speed that sets the turbulence intensity (MIL standard: W20 itself).
    gust:     dict(start_h, d, A, dir) with dir a unit NED vector, or None.
    ground:   runway height [m] (height above ground = -x[2] - ground; the CG height is used).
    """

    def __init__(self, W20, turb_W20=0.0, seed=1, gust=None, ground=0.0, shear=True, Lw_min=0.0):
        self.W20 = np.asarray(W20, float)
        self.turb_W20 = turb_W20
        self.dry = Dryden(seed, Lw_min=Lw_min) if turb_W20 > 0 else None
        self.gust = gust
        self.ground = ground
        self.shear = shear
        self.s_gust = None
        self.last_turb = np.zeros(3)

    def _mean(self, h):
        return self.W20 * (shear_factor(h) if self.shear else 1.0)

    def peek(self, x, V_air):
        """Wind at the current state without advancing the turbulence (for initial conditions)."""
        h = -x[2] - self.ground
        vel = _ground_velocity(x)
        chi = math.atan2(vel[1], vel[0])
        W = self._mean(h)
        if self.dry is not None:
            g0 = np.array([c[0] for c in self.dry.output(V_air, h, self.turb_W20)])
            W = W + _rot(chi, g0)
        return W

    def __call__(self, t, x, dt, V_air):
        h = -x[2] - self.ground
        vel = _ground_velocity(x)
        chi, gs, hdot = math.atan2(vel[1], vel[0]), math.hypot(vel[0], vel[1]), -vel[2]
        W = self._mean(h)
        W_next = self._mean(h + hdot * dt)
        self.last_turb = np.zeros(3)
        if self.dry is not None:
            g0 = np.array([c[0] for c in self.dry.output(V_air, h, self.turb_W20)])
            g1 = np.array([c[0] for c in self.dry.step(dt, V_air, h, self.turb_W20)])
            r0, r1 = _rot(chi, g0), _rot(chi, g1)
            self.last_turb = r0
            W = W + r0
            W_next = W_next + r1
        if self.gust is not None:
            gu = self.gust
            if self.s_gust is None and h <= gu["start_h"]:
                self.s_gust = 0.0
            if self.s_gust is not None:
                d = np.asarray(gu["dir"], float)
                W = W + d * gust_1cos(self.s_gust, gu["d"], gu["A"])
                self.s_gust += gs * dt
                W_next = W_next + d * gust_1cos(self.s_gust, gu["d"], gu["A"])
        return W, (W_next - W) / dt


def _rot(chi, g):
    """Path axes (track angle chi) to NED, as turbulence.js."""
    c, s = math.cos(chi), math.sin(chi)
    return np.array([c * g[0] - s * g[1], s * g[0] + c * g[1], g[2]])


def _ground_velocity(x):
    """Earth-relative velocity in NED from the body-axis state: C^T v (C row-major), written out
    in the same order as turbulence.js."""
    from .rigidbody import dcm_body_from_ned
    C = dcm_body_from_ned(x[9:13]).ravel()
    u, v, w = x[3], x[4], x[5]
    return np.array([C[0] * u + C[3] * v + C[6] * w, C[1] * u + C[4] * v + C[7] * w, C[2] * u + C[5] * v + C[8] * w])
