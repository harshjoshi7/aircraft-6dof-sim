"""Verification and validation cases (used by validate.py and tests/)."""
from dataclasses import replace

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
    """kind rel / abs: |computed - reference| (relative or absolute) within tol.
    kind max / min: requirement bound; passes when computed <= tol (max) or >= tol (min);
    reference then holds the open-loop or comparison value, for information."""
    if kind == "rel":
        err = abs(computed - reference) / abs(reference)
        ok = err <= tol
    elif kind == "abs":
        err = abs(computed - reference)
        ok = err <= tol
    else:
        err = computed
        ok = computed <= tol if kind == "max" else computed >= tol
    return dict(name=name, computed=float(computed), reference=float(reference), err=float(err),
                kind=kind, tol=tol, passed=bool(ok), source=source, note=note)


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


def elevator_pulse_responses(de_deg=0.2, t_end=20.0, ac=NAVION):
    """Small elevator pulse: nonlinear 6-DOF q(t) and the linear model's exact response.

    The pulse ends at t_on = 1 s. The nonlinear model is integrated in two segments,
    [0, t_on] with the elevator deflected and [t_on, t_end] with it returned, restarting
    DOP853 at t_on, so no adaptive step straddles the input discontinuity."""
    rho, V = reference_condition(ac)
    model = AircraftModel(ac)
    x, ctrl, _ = trim_level(model, V)
    de_amp, t_on, dt_out = np.radians(de_deg), 1.0, 0.01
    t = np.arange(0.0, t_end + 1e-9, dt_out)
    X = np.empty((len(t), 13))
    x_seg = x
    for t0, t1, de in ((0.0, t_on, ctrl["de"] + de_amp), (t_on, t_end, ctrl["de"])):
        c = dict(ctrl, de=de)
        sel = (t >= t0 - 1e-9) & (t <= t1 + 1e-9)
        sol = solve_ivp(lambda tt, xx: model.derivative(tt, xx, c), (t0, t1), x_seg, method="DOP853",
                        t_eval=t[sel], rtol=1e-9, atol=1e-9, max_step=0.05)
        if not sol.success:
            raise RuntimeError(sol.message)
        X[sel] = sol.y.T
        x_seg = sol.y[:, -1]                     # state at t1 (t1 is on the output grid)
    q_nl = X[:, 7]
    Alon, _, d = analytic_matrices(ac, rho, V)
    Q = d["Q"]
    Zde = -ac.CLde * Q * ac.S / ac.m / (1.0 - d["Zwd"])          # w_dot row, (1 - Z_wdot) scaled
    Mde = ac.Cmde * Q * ac.S * ac.c / ac.Iy
    Xde = -2 * ac.K_polar * ac.CL0 * ac.CLde * Q * ac.S / ac.m
    B = np.array([Xde + d["Xwd"] * Zde, Zde, Mde + d["Mwd"] * Zde, 0.0])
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


def generalised_aircraft():
    """Navion copy with a product of inertia and an alpha-dot lift derivative, values of the
    order typical of light aircraft (synthetic, for verification only)."""
    return replace(NAVION, name="Navion, synthetic Ixz and CL_alpha_dot", Ixz=0.12 * NAVION.Ix, CLadot=1.7)


def generalised_linear_model():
    """Analytic matrices with Ixz != 0 and CL_alpha_dot != 0 vs the numerical Jacobian of
    the full nonlinear model, plus the linear vs nonlinear elevator-pulse response."""
    ac = generalised_aircraft()
    rho, V = reference_condition(ac)
    model = AircraftModel(ac)
    x, ctrl, _ = trim_level(model, V)
    A, _ = linearise(model, x, ctrl)
    Alon_n, Alat_n = split_long_lat(A)
    Alon_a, Alat_a, _ = analytic_matrices(ac, rho, V)
    src = ("Analytic matrices with (1 - Z_wdot) scaling and primed (Ixz) derivatives, "
           "Etkin & Reid Sec. 4.9 / Nelson Ch. 4-5")
    t, q_nl, q_lin = elevator_pulse_responses(0.2, 20.0, ac)
    rms = np.sqrt(np.mean((q_nl - q_lin) ** 2)) / np.max(np.abs(q_lin))
    return [
        _case("Ixz = 0.12 Ix, CL_adot = 1.7: longitudinal A, max |num - analytic| / max|A|",
              np.max(np.abs(Alon_n - Alon_a)) / np.max(np.abs(Alon_a)), 0.0, 1e-6, src, "abs"),
        _case("Ixz = 0.12 Ix, CL_adot = 1.7: lateral A, max |num - analytic| / max|A|",
              np.max(np.abs(Alat_n - Alat_a)) / np.max(np.abs(Alat_a)), 0.0, 1e-6, src, "abs"),
        _case("Ixz = 0.12 Ix, CL_adot = 1.7: elevator pulse 0.2 deg, q(t) RMS / peak", rms, 0.0, 0.01,
              "Small-perturbation theory (linear model is the first-order limit)", "abs"),
    ]


def standstill_derivative():
    """Zero airspeed (parked) and pure sideways motion: derivative must be finite, with no
    aerodynamic force (only gravity) at V = 0."""
    out = []
    for name, ac in (("Navion", NAVION), ("synthetic Ixz, CL_adot", generalised_aircraft())):
        model = AircraftModel(ac)
        ctrl = dict(de=0.0, da=0.0, dr=0.0, thrust=0.0)
        x = np.zeros(13)
        x[9] = 1.0
        xd0 = model.derivative(0.0, x, ctrl)
        xs = x.copy()
        xs[4] = 3.0                                  # u = w = 0, v = 3 m/s
        xd1 = model.derivative(0.0, xs, ctrl)
        s = "Zero airspeed: dynamic pressure is zero, so only gravity acts"
        out += [_case(f"{name}, V = 0: all derivative components finite (count of non-finite)",
                      float(np.sum(~np.isfinite(xd0))), 0.0, 0.0, s, "abs"),
                _case(f"{name}, V = 0: w_dot = g [m/s^2]", xd0[5], G0, 1e-12, s),
                _case(f"{name}, u = w = 0, v = 3 m/s: non-finite components",
                      float(np.sum(~np.isfinite(xd1))), 0.0, 0.0,
                      "alpha_dot taken as 0 when u = w = 0", "abs")]
    return out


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


# ------------------------------------------------------------- closed-loop (autopilot) checks
def yaw_damper_dutch_roll():
    """Dutch-roll damping with the washout yaw damper, from the lateral Jacobian of the
    nonlinear model (rudder column by central difference) augmented with the washout state."""
    from . import autopilot as ap
    from .analysis import f9
    rho, V = reference_condition()
    model = AircraftModel(NAVION, rho)
    x, c, _ = trim_level(model, V)
    A9, z0 = linearise(model, x, c)
    cp, cm = dict(c), dict(c)
    cp["dr"] += 1e-6
    cm["dr"] -= 1e-6
    lat = [1, 3, 5, 6]
    Bdr = ((f9(model, z0, x, cp) - f9(model, z0, x, cm)) / 2e-6)[lat]
    _, Alat = split_long_lat(A9)
    Kr, tau = ap.GAINS["K_r"], ap.GAINS["tau_wo"]
    Acl = np.zeros((5, 5))                          # [v, p, r, phi, x_wo], dr = Kr (r - x_wo)
    Acl[:4, :4] = Alat
    Acl[:4, 2] += Bdr * Kr
    Acl[:4, 4] -= Bdr * Kr
    Acl[4, 2], Acl[4, 4] = 1 / tau, -1 / tau
    def dr_zeta(Am):
        ev = np.linalg.eigvals(Am)
        e = max(ev[ev.imag > 0.3], key=lambda z: z.imag)
        return -e.real / abs(e), abs(e)
    z0_, wn0 = dr_zeta(Alat)
    z1, wn1 = dr_zeta(Acl)
    s = "Washout yaw damper dr = K_r (r - r_wo), tau = 2 s (Nelson Ch. 8; Stevens & Lewis Ch. 4)"
    return [_case("Open-loop Dutch-roll damping ratio (reference)", z0_, 0.203, 0.01, "Nelson Table B.1 Navion: 0.203", "abs"),
            _case(f"Yaw damper on (K_r = {Kr}): Dutch-roll damping ratio > 0.50", z1, z0_, 0.50, s, "min",
                  note=f"wn {wn0:.2f} -> {wn1:.2f} rad/s"),
            _case("Yaw damper on: all lateral closed-loop roots stable (max real part)",
                  float(np.max(np.linalg.eigvals(Acl).real)), 0.0, 0.0, s, "max",
                  note="the spiral root is the least stable")]


def hdg_alt_capture_run(t_end=120.0):
    """Autopilot engaged in trim at 53.381 m/s; at t = 1 s HDG +30 deg, ALT +50 m and SPD
    (hold trim speed) are selected together. Fixed-step RK4 at 1/240 s, ISA density.
    Returns (rows, model, V)."""
    from . import autopilot as ap
    from .engine import thrust
    rho, V = reference_condition()
    model = AircraftModel(NAVION)
    x, c, info = trim_level(model, V)
    a = ap.Autopilot()
    m0 = ap.measure(x)
    a.engage(m0, c["de"], info["thrust"] / thrust(1.0, V, model.rho(0.0)))
    events = {240: lambda a_, m: (a_.set_hdg(m["psi"] + 30 * ap.D2R), a_.set_alt(m, m["h"] + 50.0), a_.set_spd(V))}
    rows, _, _ = ap.fly(model, x, a, t_end, events=events)
    return rows, model, V


def hdg_alt_capture():
    from . import autopilot as ap
    rows, model, V = hdg_alt_capture_run()
    D = 180 / np.pi
    h = np.array([r["m"]["h"] for r in rows])
    psi = np.array([r["m"]["psi"] for r in rows]) * D
    t = np.array([r["t"] for r in rows])
    cmd = np.array([[r["cmd"][k] for k in ("de", "da", "dr", "throttle")] for r in rows])
    last = t >= t[-1] - 30.0
    eh, epsi = abs(h[-1] - 50.0), abs(psi[-1] - 30.0)
    t_set = t[np.where((np.abs(h - 50) > 0.5) | (np.abs(psi - 30) > 0.2))[0][-1] + 1]
    s = "Closed loop, nonlinear 6-DOF + engine model, RK4 1/240 s"
    return [_case("HDG +30 deg / ALT +50 m: altitude error at 120 s [m]", eh, 0.0, 0.5, s, "max"),
            _case("HDG +30 deg / ALT +50 m: heading error at 120 s [deg]", epsi, 0.0, 0.2, s, "max"),
            _case("HDG +30 deg / ALT +50 m: airspeed error at 120 s [m/s]", abs(rows[-1]["m"]["V"] - V), 0.0, 0.1, s, "max"),
            _case("HDG +30 deg / ALT +50 m: altitude overshoot [m]", max(h.max() - 50.0, 0.0), 0.0, 1.0, s, "max"),
            _case("HDG +30 deg / ALT +50 m: settled (0.5 m, 0.2 deg) by [s]", t_set, 0.0, 60.0, s, "max"),
            _case("HDG +30 deg / ALT +50 m: non-finite commands (count)", float(np.sum(~np.isfinite(cmd))), 0.0, 0.0, s, "abs"),
            _case("HDG +30 deg / ALT +50 m: surface activity in last 30 s, max |de|,|da|,|dr| change [deg]",
                  float(np.max(np.ptp(cmd[last, :3], axis=0)) * D), 0.0, 0.1, s, "max",
                  note="no residual oscillation")]


def large_step_no_spike():
    """Anti-windup / bumpless check: at t = 1 s select ALT +300 m and HDG +150 deg together
    (both outer loops saturate their vertical-speed and bank limits for a long time). The
    attitude commands must stay inside their limits, the elevator must not hit its stop, and
    the climb must end without overshooting the selected altitude."""
    from . import autopilot as ap
    from .engine import thrust
    rho, V = reference_condition()
    model = AircraftModel(NAVION)
    x, c, info = trim_level(model, V)
    a = ap.Autopilot()
    a.engage(ap.measure(x), c["de"], info["thrust"] / thrust(1.0, V, model.rho(0.0)))
    events = {240: lambda a_, m: (a_.set_hdg(m["psi"] + 150 * ap.D2R), a_.set_alt(m, m["h"] + 300.0), a_.set_spd(V))}
    rows, _, _ = ap.fly(model, x, a, 180.0, events=events)
    D = 180 / np.pi
    h = np.array([r["m"]["h"] for r in rows])
    de = np.array([abs(r["cmd"]["de"]) for r in rows]) * D
    th = np.array([r["m"]["theta"] for r in rows]) * D
    ph = np.array([abs(r["m"]["phi"]) for r in rows]) * D
    s = "Large simultaneous ALT/HDG step: saturated outer loops, conditional integration"
    return [_case("ALT +300 m with HDG +150 deg: max |elevator| [deg] (stop 25)", de.max(), 0.0, 20.0, s, "max"),
            _case("ALT +300 m with HDG +150 deg: max pitch [deg] (command limit 15)", th.max(), 0.0, 15.0, s, "max"),
            _case("ALT +300 m with HDG +150 deg: max bank [deg] (command limit 25)", ph.max(), 0.0, 26.0, s, "max"),
            _case("ALT +300 m with HDG +150 deg: altitude overshoot [m]", max(h.max() - 300.0, 0.0), 0.0, 2.0, s, "max"),
            _case("ALT +300 m with HDG +150 deg: altitude error at 180 s [m]", abs(h[-1] - 300.0), 0.0, 0.5, s, "max")]


def ils_autoland_run(wind_kt=10.0, t_end=200.0):
    """ILS approach from 3 nm final (on the localiser and 3 deg glideslope, wings level,
    heading = runway course, 70 kt) to a flat runway at sea level, with a steady 90 deg
    crosswind from the right. Ends at main-wheel contact (the Python model has no gear)."""
    from . import autopilot as ap
    from .engine import thrust
    from .rigidbody import dcm_body_from_ned
    rho, _ = reference_condition()
    model = AircraftModel(NAVION, rho)
    Vapp = 70 * 0.514444
    wind = np.array([0.0, -wind_kt * 0.514444, 0.0])
    d0 = 3 * 1852.0
    x, c, info = trim_level(model, Vapp, h=d0 * np.tan(ap.GS_ANGLE))
    x[0] = -d0
    x[3:6] = x[3:6] + dcm_body_from_ned(x[9:13]) @ wind
    a = ap.Autopilot()
    m0 = ap.measure(x, wind, 0.0)
    a.engage(m0, c["de"], info["thrust"] / thrust(1.0, Vapp, rho))
    a.set_apr(m0, dict(N=0.0, E=0.0, h=0.0, course=0.0), Vapp)
    rows, _, res = ap.fly(model, x, a, t_end, wind=wind, ground=0.0, stop_at_touchdown=True)
    return rows, res["touchdown"]


def ils_autoland():
    rows, td = ils_autoland_run()
    D = 180 / np.pi
    s = "Closed loop ILS: LOC/GS, flare, decrab; 10 kt 90 deg crosswind; RK4 1/240 s"
    if td is None:
        return [_case("ILS autoland: touchdown reached", 0.0, 1.0, 0.0, s, "abs")]
    m = td["m"]
    gs = [r for r in rows if r["fma"].endswith("G/S") and r["t"] > 60.0]
    c_max = max(abs(r["m"]["E"]) for r in gs)
    seg = [r for r in gs if r["t"] < 140.0]
    crab = np.mean([r["m"]["psi"] for r in seg]) * D
    Vw = np.linalg.norm(rows[0]["ctrl"]["wind"])
    crab_th = np.arcsin(Vw / np.mean([r["m"]["V"] for r in seg])) * D
    return [_case("ILS 10 kt crosswind: centreline offset at touchdown [m]", abs(m["E"]), 0.0, 3.0, s, "max"),
            _case("ILS 10 kt crosswind: sink rate at touchdown [m/s]", -m["hdot"], 0.0, 1.5, s, "max",
                  note=f"{-m['hdot'] / 0.3048 * 60:.0f} ft/min"),
            _case("ILS 10 kt crosswind: crab angle left at touchdown [deg]", abs(m["psi"]) * D, 0.0, 3.0, s, "max",
                  note="decrab by rudder in the flare"),
            _case("ILS 10 kt crosswind: bank at touchdown [deg]", abs(m["phi"]) * D, 0.0, 6.0, s, "max"),
            _case("ILS 10 kt crosswind: max localiser deviation after 60 s [m]", c_max, 0.0, 1.0, s, "max"),
            _case("ILS 10 kt crosswind: touchdown beyond aiming point [m]", m["N"], 0.0, 300.0, s, "max",
                  note="aiming point 0 m; positive = past it"),
            _case("ILS 10 kt crosswind: crab angle on the localiser vs asin(Vw / V) [deg]", abs(crab), crab_th, 0.05, s, "abs",
                  note=f"analytic {crab_th:.3f} deg; mean over G/S, 60-140 s")]


def dryden_statistics(n=4000, t_rec=600.0, dt=0.1, V=36.0, h=60.0, W20_kt=15.0, seed=7):
    """Ensemble check of the Dryden filters against the analytic spectra: n independent
    realisations started from the stationary distribution, t_rec seconds each."""
    from .turbulence import Dryden, dryden_scales
    W20 = W20_kt * 0.514444
    sc = dryden_scales(h, W20)
    d = Dryden(n=n, rng=np.random.default_rng(seed))
    d.start_stationary(V, h, W20)
    k = int(round(t_rec / dt))
    U = np.empty((3, k, n))
    U[:, 0] = np.array(d.output(V, h, W20))
    for i in range(1, k):
        U[:, i] = np.array(d.step(dt, V, h, W20))
    src = (f"Dryden low-altitude model, MIL-HDBK-1797; h {h:.0f} m, V {V:.0f} m/s, W20 {W20_kt:.0f} kt; "
           f"{n} realisations x {t_rec:.0f} s, exact discretisation dt {dt} s")
    out = []
    for j, (c, L, sg) in enumerate([("u", sc["Lu"], sc["su"]), ("v", sc["Lv"], sc["sv"]), ("w", sc["Lw"], sc["sw"])]):
        var = np.mean(U[j] ** 2)
        out.append(_case(f"Dryden {c}: variance / sigma^2 (sigma {sg:.3f} m/s)", var / sg ** 2, 1.0, 0.02, src, "abs"))
        for lag_L in ((1.0,) if c == "u" else (1.0, 2.0)):
            lag = int(round(lag_L * L / V / dt))
            r = np.mean(U[j, :-lag] * U[j, lag:]) / sg ** 2
            th = d.autocorr_theory(c, lag * dt * V, L, sg) / sg ** 2
            out.append(_case(f"Dryden {c}: autocorrelation at {lag_L:.0f} scale length(s) / sigma^2", r, th, 0.02, src, "abs",
                             note=f"L = {L:.0f} m; theory {th:.4f}"))
    return out


def unsteady_wind_path_identity():
    """The unsteady-wind path (WindField, piecewise-linear wind in RK4, wind_rate term) with a
    constant wind must reproduce the steady-wind closed loop exactly."""
    from . import autopilot as ap
    from .engine import thrust
    from .rigidbody import dcm_body_from_ned
    from .turbulence import WindField
    rho, _ = reference_condition()
    model = AircraftModel(NAVION, rho)
    V = 70 * 0.514444
    W = np.array([0.0, -10 * 0.514444, 0.0])
    res = []
    for wind in (W, WindField(W, shear=False)):
        x, c, info = trim_level(model, V, h=300.0)
        x[3:6] = x[3:6] + dcm_body_from_ned(x[9:13]) @ W
        a = ap.Autopilot()
        m0 = ap.measure(x, W, None)
        a.engage(m0, c["de"], info["thrust"] / thrust(1.0, V, rho))
        a.set_hdg(30 * np.pi / 180)
        res.append(ap.fly(model, x, a, 20.0, wind=wind)[1])
    err = np.max(np.abs(res[0] - res[1]))
    return [_case("Unsteady-wind path with a constant wind vs steady-wind path: max state difference", err, 0.0, 1e-12,
                  "Identity: same closed loop (HDG +30 deg, 10 kt crosswind, 20 s)", "abs")]


def all_cases():
    out = []
    for f in (torque_free_axisymmetric, torque_free_asymmetric, constant_rate_attitude, ballistic,
              trim_and_linear_model, nonlinear_vs_linear_response, generalised_linear_model,
              standstill_derivative, classical_approximation_checks, data_consistency,
              yaw_damper_dutch_roll, hdg_alt_capture, large_step_no_spike, ils_autoland,
              dryden_statistics, unsteady_wind_path_identity):
        out += f()
    return out
