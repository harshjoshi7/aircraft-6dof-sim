"""Verification and validation cases (used by validate.py and tests/)."""
import numpy as np
from scipy.integrate import solve_ivp
from scipy.linalg import expm

from .aircraft import NAVION
from .atmosphere import isa
from .model import AircraftModel
from .rigidbody import rigid_body_derivative, inertia_matrix, quat_from_euler, euler_from_quat, G0
from .analysis import (trim_level, linearise, split_long_lat, analytic_matrices, identify_modes,
                       classical_approximations, simulate)


def _case(name, computed, reference, tol, source, kind="rel", note=""):
    if kind == "rel":
        err = abs(computed - reference) / abs(reference)
    else:
        err = abs(computed - reference)
    return dict(name=name, computed=float(computed), reference=float(reference), err=float(err),
                kind=kind, tol=tol, passed=bool(err <= tol), source=source, note=note)


def reference_condition(ac=NAVION):
    """Sea-level speed at which the reference CL0 = 0.41 is exactly the trim CL."""
    rho = isa(0.0)[2]
    V = np.sqrt(2 * ac.W / (rho * ac.S * ac.CL0))
    return rho, V


# ------------------------------------------------------------------ rigid-body checks
def _integrate_rb(x0, m, I, t_end, gravity, F=np.zeros(3), M=np.zeros(3)):
    Iinv = np.linalg.inv(I)
    sol = solve_ivp(lambda t, x: rigid_body_derivative(x, F, M, m, I, Iinv, gravity),
                    (0, t_end), x0, method="DOP853", rtol=1e-11, atol=1e-11, dense_output=True)
    return sol


def torque_free_axisymmetric():
    """Axisymmetric body (I1 = I2): omega_3 is constant and the transverse rate vector
    rotates in body axes at Omega = (I3 - I1)/I1 * omega_3 (Euler's equations; Goldstein,
    Classical Mechanics, Sec. 5.6)."""
    I1, I3, w0, w3 = 2.0, 3.0, 0.3, 1.5
    I = np.diag([I1, I1, I3])
    x0 = np.zeros(13)
    x0[6:9] = [w0, 0.0, w3]
    x0[9] = 1.0
    t = 10.0
    sol = _integrate_rb(x0, 1.0, I, t, gravity=False)
    xt = sol.y[:, -1]
    Om = (I3 - I1) / I1 * w3
    src = "Torque-free axisymmetric top, analytic (Goldstein, Classical Mechanics, Sec. 5.6)"
    return [_case("Torque-free top: omega_x(10 s)", xt[6], w0 * np.cos(Om * t), 1e-8, src, "abs"),
            _case("Torque-free top: omega_y(10 s)", xt[7], w0 * np.sin(Om * t), 1e-8, src, "abs"),
            _case("Torque-free top: omega_z(10 s)", xt[8], w3, 1e-10, src, "abs")]


def torque_free_asymmetric():
    """General body: kinetic energy and inertial angular-momentum vector are conserved."""
    I = inertia_matrix(1.0, 2.0, 3.5, 0.3)
    x0 = np.zeros(13)
    x0[6:9] = [0.4, 1.1, -0.7]
    x0[9:13] = quat_from_euler(0.2, -0.3, 0.5)
    sol = _integrate_rb(x0, 1.0, I, 30.0, gravity=False)

    def invariants(x):
        om = x[6:9]
        from .rigidbody import dcm_body_from_ned
        C = dcm_body_from_ned(x[9:13])
        return 0.5 * om @ I @ om, C.T @ (I @ om), np.linalg.norm(x[9:13])
    T0, H0, _ = invariants(sol.y[:, 0])
    T1, H1, n1 = invariants(sol.y[:, -1])
    src = "Conservation of energy and angular momentum (torque-free rigid body)"
    return [_case("Asymmetric body, 30 s: kinetic energy", T1, T0, 1e-9, src),
            _case("Asymmetric body, 30 s: |H_inertial - H0| / |H0|",
                  np.linalg.norm(H1 - H0) / np.linalg.norm(H0), 0.0, 1e-9, src, "abs"),
            _case("Asymmetric body, 30 s: quaternion norm", n1, 1.0, 1e-9, src, "abs")]


def constant_rate_attitude():
    """Constant body rate about a single axis from a known attitude: Euler angle grows
    linearly (kinematics check of the quaternion propagation and Euler extraction)."""
    I = np.eye(3)
    out = []
    for axis, name in [(0, "roll"), (1, "pitch"), (2, "yaw")]:
        x0 = np.zeros(13)
        x0[9] = 1.0
        rate = 0.2
        x0[6 + axis] = rate
        sol = _integrate_rb(x0, 1.0, I, 5.0, gravity=False)
        ang = euler_from_quat(sol.y[9:13, -1])[axis]
        out.append(_case(f"Constant {name} rate 0.2 rad/s for 5 s: angle", ang, 1.0, 1e-9,
                         "Rigid-body kinematics, exact", "abs"))
    return out


def ballistic():
    """Gravity only, initial velocity (V, 0, 0) level: z = g t^2/2, x = V t."""
    x0 = np.zeros(13)
    x0[3] = 50.0
    x0[9] = 1.0
    sol = _integrate_rb(x0, 1.0, np.eye(3), 4.0, gravity=True)
    src = "Projectile motion, exact"
    return [_case("Ballistic: down position at 4 s [m]", sol.y[2, -1], 0.5 * G0 * 16, 1e-10, src),
            _case("Ballistic: north position at 4 s [m]", sol.y[0, -1], 200.0, 1e-10, src)]


# ------------------------------------------------------------------ aircraft checks
def trim_and_linear_model():
    ac = NAVION
    rho, V = reference_condition(ac)
    model = AircraftModel(ac)
    x, ctrl, info = trim_level(model, V)
    A, _ = linearise(model, x, ctrl)
    Alon_n, Alat_n = split_long_lat(A)
    Alon_a, Alat_a, d = analytic_matrices(ac, rho, V)
    src_t = "Force/moment balance in steady level flight (closed form at CL = CL0)"
    src_a = ("Analytic small-perturbation matrices, Nelson Ch. 4-5 / Etkin & Reid Ch. 4-5 "
             "(independent code path)")
    out = [
        _case("Trim alpha [rad]", info["alpha"], 0.0, 1e-10, src_t, "abs"),
        _case("Trim elevator [rad]", info["de"], 0.0, 1e-10, src_t, "abs"),
        _case("Trim thrust = W CD/CL [N]", info["thrust"], ac.W * ac.CD0_ref / ac.CL0, 1e-10, src_t),
        _case("Longitudinal A: max |numerical - analytic| / max|A|",
              np.max(np.abs(Alon_n - Alon_a)) / np.max(np.abs(Alon_a)), 0.0, 1e-6, src_a, "abs"),
        _case("Lateral A: max |numerical - analytic| / max|A|",
              np.max(np.abs(Alat_n - Alat_a)) / np.max(np.abs(Alat_a)), 0.0, 1e-6, src_a, "abs"),
        _case("Lon/lat coupling at symmetric trim: max |A_lon,lat|",
              np.max(np.abs(A[np.ix_([0, 2, 4, 7], [1, 3, 5, 6])])), 0.0, 1e-9,
              "Symmetric aircraft in symmetric flight decouples", "abs"),
    ]
    mn, ma = identify_modes(Alon_n, Alat_n), identify_modes(Alon_a, Alat_a)
    for k in ("short_period", "phugoid", "dutch_roll", "roll", "spiral"):
        out.append(_case(f"Eigenvalue {k}: numerical vs analytic (|d lambda|/|lambda|)",
                         abs(mn[k]["lam"] - ma[k]["lam"]) / abs(ma[k]["lam"]), 0.0, 1e-5,
                         src_a, "abs"))
    return out


def elevator_pulse_responses(de_deg=0.2, t_end=20.0):
    """Small elevator pulse: nonlinear 6-DOF q(t) and the linear model's exact response."""
    ac = NAVION
    rho, V = reference_condition(ac)
    model = AircraftModel(ac)
    x, ctrl, _ = trim_level(model, V)
    de_amp, t_on = np.radians(de_deg), 1.0

    def cfn(t):
        c = dict(ctrl)
        c["de"] = ctrl["de"] + (de_amp if t < t_on else 0.0)
        return c
    t, X = simulate(model, x, cfn, t_end, dt_out=0.01)
    q_nl = X[:, 7]
    Alon, _, d = analytic_matrices(ac, rho, V)
    Q = d["Q"]
    Zde = -ac.CLde * Q * ac.S / ac.m
    Mde = ac.Cmde * Q * ac.S * ac.c / ac.Iy
    Xde = -2 * ac.K_polar * ac.CL0 * ac.CLde * Q * ac.S / ac.m
    B = np.array([Xde, Zde, Mde + d["Mwd"] * Zde, 0.0])
    # exact discretisation of the piecewise-constant input
    dt = t[1] - t[0]
    n = len(A_ := Alon)
    Mbig = np.zeros((n + 1, n + 1))
    Mbig[:n, :n], Mbig[:n, n] = A_ * dt, B * dt
    E = expm(Mbig)
    Ad, Bd = E[:n, :n], E[:n, n]
    xl = np.zeros(4)
    q_lin = [0.0]
    for k in range(len(t) - 1):
        u_in = de_amp if t[k] < t_on - 1e-12 else 0.0
        xl = Ad @ xl + Bd * u_in
        q_lin.append(xl[2])
    q_lin = np.array(q_lin)
    return t, q_nl, q_lin


def nonlinear_vs_linear_response():
    t, q_nl, q_lin = elevator_pulse_responses(0.2)
    rms = np.sqrt(np.mean((q_nl - q_lin) ** 2)) / np.max(np.abs(q_lin))
    return [_case("Elevator pulse 0.2 deg: nonlinear vs linear q(t), RMS / peak", rms, 0.0, 0.01,
                  "Small-perturbation theory (linear model is the first-order limit)", "abs")]


def classical_approximation_checks():
    """Literal-approximation checks (sanity, approximation accuracy is limited)."""
    ac = NAVION
    rho, V = reference_condition(ac)
    Alon, Alat, d = analytic_matrices(ac, rho, V)
    m = identify_modes(Alon, Alat)
    ap = classical_approximations(ac, d, V)
    s = "Nelson Sec. 4.4 / 5.6 approximate formulas"
    return [
        _case("Short-period wn: exact vs approximation", m["short_period"]["wn"], ap["wn_sp"], 0.03, s),
        _case("Short-period zeta: exact vs approximation", m["short_period"]["zeta"], ap["zeta_sp"], 0.03, s),
        _case("Phugoid wn: exact vs Lanchester sqrt(2) g/u0", m["phugoid"]["wn"], ap["wn_ph"], 0.25, s,
              note="Lanchester neglects pitch-stiffness coupling; known to over-predict"),
        _case("Phugoid zeta: exact vs (1/sqrt 2) CD/CL", m["phugoid"]["zeta"], ap["zeta_ph"], 0.15, s),
        _case("Roll subsidence: exact vs L_p", m["roll"]["lam"].real, ap["lam_roll"], 0.02, s),
        _case("Spiral root: exact vs -E/D small-root approximation", m["spiral"]["lam"].real,
              ap["lam_spiral"], 0.15, "Small-root approximation of the lateral quartic (Etkin & Reid Ch. 6)"),
        _case("Dutch roll wn: exact vs 2-DOF approximation", m["dutch_roll"]["wn"], ap["wn_dr"], 0.12, s),
        _case("Dutch roll zeta: exact vs 2-DOF approximation", m["dutch_roll"]["zeta"], ap["zeta_dr"], 0.20, s,
              note="2-DOF Dutch-roll damping is a rough estimate"),
    ]


def data_consistency():
    """Nelson's tabulated condition: does W/(qS) at M = 0.158, sea level equal CL0?"""
    ac = NAVION
    T, p, rho, a = isa(0.0)
    V = 0.158 * a
    CL = ac.W / (0.5 * rho * V ** 2 * ac.S)
    return [_case("Data consistency: W/(qS) at M 0.158 vs tabulated CL = 0.41", CL, ac.CL0, 0.02,
                  "Nelson Table B.1 / Fig. B.1",
                  note="informational: the simulator trims at the speed where CL = 0.41 exactly")]


def all_cases():
    out = []
    for f in (torque_free_axisymmetric, torque_free_asymmetric, constant_rate_attitude, ballistic,
              trim_and_linear_model, nonlinear_vs_linear_response, classical_approximation_checks,
              data_consistency):
        out += f()
    return out
