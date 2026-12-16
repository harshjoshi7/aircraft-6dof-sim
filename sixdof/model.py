"""Aircraft model: stability-derivative aerodynamics + rigid body.

Aerodynamic coefficients (Nelson Ch. 2-3 and 5; Etkin & Reid Ch. 5), with
alpha = atan(w/u), beta = asin(v/V), hat-rates p b/2V, q c/2V, r b/2V, alpha_dot c/2V.
Body axes coincide with the stability axes of the reference flight condition, so
alpha and beta are measured from that reference (alpha_ref = 0, CL(0) = CL0).

  CL = CL0 + CLa a + CLq q^ + CLadot adot^ + CLde de
  CD = CDp + K CL^2                       (polar reproducing CD_ref and CD_alpha)
  Cm = Cma a + Cmq q^ + Cmadot adot^ + Cmde de      (Cm = 0 at the reference)
  CY = CYb b + CYdr dr
  Cl = Clb b + Clp p^ + Clr r^ + Clda da + Cldr dr
  Cn = Cnb b + Cnp p^ + Cnr r^ + Cnda da + Cndr dr

Lift and drag act in the stability frame and are rotated to body axes by alpha.
Thrust acts along body x, magnitude set by the throttle input [N].

The alpha_dot terms make the equations implicit. Because CL_alpha_dot enters only the
Z-force, the derivative is evaluated in two passes: (1) translational accelerations
with the alpha_dot lift term from the previous estimate (exact when CLadot = 0, as for
the Navion; otherwise iterated to convergence), (2) alpha_dot from u_dot, w_dot, then
moments.

At zero airspeed the dynamic pressure is zero, so every aerodynamic force and moment
vanishes; the hat-rate and sideslip normalisations then use a unit speed instead of V
(and alpha_dot is taken as 0 when u = w = 0) so the derivative stays finite. At any
nonzero airspeed the arithmetic is unchanged.

Optional steady wind: ctrl["wind"] = NED velocity of the air [m/s] (exogenous input, as in
web/js/physics.js). Aerodynamics then use the air-relative velocity v - C w, and alpha_dot
uses the air-relative accelerations v_dot + omega x (C w). Without the key the code path and
results are exactly those of the still-air model.
Time-varying wind (turbulence, gusts, shear): ctrl["wind_rate"] = dW/dt in NED [m/s^2]; the
air-relative acceleration then also subtracts C dW/dt, so alpha_dot (and the CLadot, Cmadot
terms) see the gust-induced change in angle of attack. sixdof.autopilot.fly passes the wind
as piecewise linear over each RK4 step (wind at each stage time, constant rate).
"""
import numpy as np

from .rigidbody import rigid_body_derivative, inertia_matrix, dcm_body_from_ned, G0
from .atmosphere import isa


class AircraftModel:
    def __init__(self, ac, altitude_density=None):
        self.ac = ac
        self.I = inertia_matrix(ac.Ix, ac.Iy, ac.Iz, ac.Ixz)
        self.I_inv = np.linalg.inv(self.I)
        self.rho_fixed = altitude_density

    def rho(self, h):
        if self.rho_fixed is not None:
            return self.rho_fixed
        return isa(min(max(h, -1000.0), 11000.0))[2]

    def aero(self, x, ctrl, adot):
        """Forces/moments in body axes [N, N m] (no gravity) plus diagnostics."""
        ac = self.ac
        u, v, w = x[3:6]
        wind = ctrl.get("wind")
        if wind is not None:
            u, v, w = np.array([u, v, w]) - dcm_body_from_ned(x[9:13]) @ np.asarray(wind, float)
        p, q, r = x[6:9]
        V = np.sqrt(u * u + v * v + w * w)
        Vn = V if V > 0.0 else 1.0          # normaliser; qbar = 0 makes the aero terms vanish at V = 0
        alpha = np.arctan2(w, u)
        beta = np.arcsin(np.clip(v / Vn, -1, 1))
        rho = self.rho(-x[2])
        qbar = 0.5 * rho * V * V
        ph, qh, rh = p * ac.b / (2 * Vn), q * ac.c / (2 * Vn), r * ac.b / (2 * Vn)
        adh = adot * ac.c / (2 * Vn)
        de, da, dr, T = ctrl["de"], ctrl["da"], ctrl["dr"], ctrl["thrust"]
        CL = ac.CL0 + ac.CLa * alpha + ac.CLq * qh + ac.CLadot * adh + ac.CLde * de
        CD = ac.CDp + ac.K_polar * CL ** 2
        Cm = ac.Cma * alpha + ac.Cmq * qh + ac.Cmadot * adh + ac.Cmde * de
        CY = ac.CYb * beta + ac.CYdr * dr
        Cl = ac.Clb * beta + ac.Clp * ph + ac.Clr * rh + ac.Clda * da + ac.Cldr * dr
        Cn = ac.Cnb * beta + ac.Cnp * ph + ac.Cnr * rh + ac.Cnda * da + ac.Cndr * dr
        L, D, Y = qbar * ac.S * CL, qbar * ac.S * CD, qbar * ac.S * CY
        ca, sa = np.cos(alpha), np.sin(alpha)
        F = np.array([-D * ca + L * sa + T, Y, -D * sa - L * ca])
        M = np.array([qbar * ac.S * ac.b * Cl, qbar * ac.S * ac.c * Cm, qbar * ac.S * ac.b * Cn])
        return F, M, dict(V=V, alpha=alpha, beta=beta, qbar=qbar, CL=CL, CD=CD)

    def derivative(self, t, x, ctrl):
        u, w = x[3], x[5]
        owb = None
        wind = ctrl.get("wind")
        if wind is not None:
            wb = dcm_body_from_ned(x[9:13]) @ np.asarray(wind, float)
            u, w = u - wb[0], w - wb[2]
            owb = np.cross(x[6:9], wb)             # steady wind: d(w_b)/dt = -omega x w_b
            rate = ctrl.get("wind_rate")
            if rate is not None:                   # unsteady wind: d(w_b)/dt = -omega x w_b + C dW/dt
                owb = owb - dcm_body_from_ned(x[9:13]) @ np.asarray(rate, float)
        adot = 0.0
        for _ in range(20):
            F, M, _ = self.aero(x, ctrl, adot)
            xd = rigid_body_derivative(x, F, M, self.ac.m, self.I, self.I_inv)
            udot, wdot = xd[3], xd[5]
            if owb is not None:
                udot, wdot = udot + owb[0], wdot + owb[2]
            uw2 = u * u + w * w
            new = (u * wdot - w * udot) / uw2 if uw2 > 0.0 else 0.0
            if abs(new - adot) < 1e-12 or self.ac.CLadot == 0.0:
                adot = new
                break
            adot = new
        F, M, _ = self.aero(x, ctrl, adot)
        return rigid_body_derivative(x, F, M, self.ac.m, self.I, self.I_inv)
