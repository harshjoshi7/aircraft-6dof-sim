"""Trim, numerical linearisation, analytic small-perturbation model, modal analysis,
time integration."""
import numpy as np
from scipy.optimize import fsolve
from scipy.integrate import solve_ivp

from .rigidbody import quat_from_euler, euler_from_quat, G0


# ----------------------------------------------------------------------------- trim
def trim_level(model, V, h=0.0):
    """Wings-level, constant-altitude, straight flight. Unknowns: alpha, de, thrust.
    Returns (state13, controls, info)."""
    def state(alpha):
        x = np.zeros(13)
        x[2] = -h
        x[3], x[5] = V * np.cos(alpha), V * np.sin(alpha)
        x[9:13] = quat_from_euler(0.0, alpha, 0.0)      # theta = alpha (gamma = 0)
        return x

    def resid(z):
        alpha, de, T = z
        ctrl = dict(de=de, da=0.0, dr=0.0, thrust=T)
        xd = model.derivative(0.0, state(alpha), ctrl)
        return [xd[3], xd[5], xd[7]]                    # u_dot, w_dot, q_dot

    z, info, ier, msg = fsolve(resid, [0.0, 0.0, 0.05 * model.ac.W], xtol=1e-13, full_output=True)
    if ier != 1:
        raise RuntimeError("trim did not converge: " + msg)
    alpha, de, T = z
    ctrl = dict(de=de, da=0.0, dr=0.0, thrust=T)
    x = state(alpha)
    return x, ctrl, dict(alpha=alpha, de=de, thrust=T,
                         residual=np.max(np.abs(model.derivative(0.0, x, ctrl)[3:9])))


# ------------------------------------------------- linearisation (Euler-angle states)
# Reduced 9-state vector used for linearisation: [u, v, w, p, q, r, phi, theta, psi]
def _to13(z9, x_ref):
    x = x_ref.copy()
    x[3:9] = z9[0:6]
    x[9:13] = quat_from_euler(*z9[6:9])
    return x


def _euler_rates(phi, theta, p, q, r):
    phid = p + (q * np.sin(phi) + r * np.cos(phi)) * np.tan(theta)
    thd = q * np.cos(phi) - r * np.sin(phi)
    psid = (q * np.sin(phi) + r * np.cos(phi)) / np.cos(theta)
    return np.array([phid, thd, psid])


def f9(model, z9, x_ref, ctrl):
    xd = model.derivative(0.0, _to13(z9, x_ref), ctrl)
    return np.concatenate([xd[3:9], _euler_rates(z9[6], z9[7], *z9[3:6])])


def linearise(model, x_trim, ctrl, eps=1e-6):
    """Central-difference Jacobian A = df/dz of the full nonlinear model about trim."""
    phi, theta, psi = euler_from_quat(x_trim[9:13])
    z0 = np.concatenate([x_trim[3:9], [phi, theta, psi]])
    A = np.zeros((9, 9))
    for j in range(9):
        dz = np.zeros(9)
        dz[j] = eps * max(1.0, abs(z0[j]))
        A[:, j] = (f9(model, z0 + dz, x_trim, ctrl) - f9(model, z0 - dz, x_trim, ctrl)) / (2 * dz[j])
    return A, z0


def split_long_lat(A9):
    """Longitudinal [u, w, q, theta] and lateral [v, p, r, phi] sub-matrices."""
    lon = [0, 2, 4, 7]
    lat = [1, 3, 5, 6]
    return A9[np.ix_(lon, lon)], A9[np.ix_(lat, lat)]


# ------------------------------------------------- analytic small-perturbation model
def analytic_matrices(ac, rho, u0):
    """Dimensional stability derivatives and state matrices, written directly from the
    textbook small-perturbation equations (Nelson Ch. 4 Table 4.2 and Ch. 5 Table 5.1;
    Etkin & Reid Ch. 4-5) for straight level flight at theta0 = 0 with constant thrust
    (C_Tu = 0), C_Lu = C_Du = C_mu = 0 (low Mach). Independent of the nonlinear code path.
    Longitudinal x = [du, dw, dq, dtheta]; lateral x = [dv, dp, dr, dphi].

    General in CL_alpha_dot and Ixz:
      * CL_alpha_dot gives Z_wdot (and X_wdot through the parabolic polar), so the
        w-equation is (1 - Z_wdot) w_dot = Z_u u + Z_w w + (u0 + Z_q) q; the X and M rows
        add X_wdot w_dot and M_wdot w_dot with that w_dot (Nelson Sec. 4.2, Etkin & Reid 4.9).
      * Ixz couples roll and yaw: the rolling- and yawing-moment derivatives are the primed
        ones L' = (L + (Ixz/Ix) N) / (1 - Ixz^2/(Ix Iz)), N' = (N + (Ixz/Iz) L) / (1 - ...)
        (Etkin & Reid Sec. 4.9; Nelson Sec. 5.2), i.e. the inverse of the coupled inertia
        matrix with det = Ix Iz - Ixz^2.
    With CL_alpha_dot = 0 and Ixz = 0 these reduce exactly (bit for bit) to the plain forms.
    The returned derivs hold the primed L_*, N_* values (equal to unprimed when Ixz = 0)."""
    Q = 0.5 * rho * u0 ** 2
    S, c, b, m = ac.S, ac.c, ac.b, ac.m
    CL0 = ac.CL0
    CD0 = ac.CDp + ac.K_polar * CL0 ** 2
    Xu = -2 * CD0 * Q * S / (m * u0)
    Xw = -(ac.CDa - CL0) * Q * S / (m * u0)
    # Drag due to pitch rate implied by the parabolic polar, CD_q = 2 K CL0 CL_q.
    # Textbook tables neglect CD_q (Xq = 0); kept here so the two models are identical.
    Xq = -2 * ac.K_polar * CL0 * ac.CLq * c / (2 * u0) * Q * S / m
    Zu = -2 * CL0 * Q * S / (m * u0)
    Zw = -(ac.CLa + CD0) * Q * S / (m * u0)
    Zq = -ac.CLq * c / (2 * u0) * Q * S / m
    Mw = ac.Cma * Q * S * c / (u0 * ac.Iy)
    Mwd = ac.Cmadot * c / (2 * u0) * Q * S * c / (u0 * ac.Iy)
    Mq = ac.Cmq * c / (2 * u0) * Q * S * c / ac.Iy
    # alpha_dot lift (and the drag it induces through CD = CDp + K CL^2); alpha_dot = w_dot/u0
    Zwd = -ac.CLadot * c / (2 * u0) * Q * S / (m * u0)
    Xwd = -2 * ac.K_polar * CL0 * ac.CLadot * c / (2 * u0) * Q * S / (m * u0)
    g = G0
    Zrow = np.array([Zu, Zw, u0 + Zq, 0.0]) / (1.0 - Zwd)          # w_dot row
    Alon = np.array([
        np.array([Xu, Xw, Xq, -g]) + Xwd * Zrow,
        Zrow,
        np.array([0.0, Mw, Mq, 0.0]) + Mwd * Zrow,
        [0.0, 0.0, 1.0, 0.0],
    ])
    Yv = ac.CYb * Q * S / (m * u0)
    Lv = ac.Clb * Q * S * b / (ac.Ix * u0)
    Nv = ac.Cnb * Q * S * b / (ac.Iz * u0)
    Lp = ac.Clp * b / (2 * u0) * Q * S * b / ac.Ix
    Lr = ac.Clr * b / (2 * u0) * Q * S * b / ac.Ix
    Np = ac.Cnp * b / (2 * u0) * Q * S * b / ac.Iz
    Nr = ac.Cnr * b / (2 * u0) * Q * S * b / ac.Iz
    # primed derivatives: coupled roll/yaw inertia (exactly the plain ones when Ixz = 0)
    kx = 1.0 - ac.Ixz ** 2 / (ac.Ix * ac.Iz)
    ex, ez = ac.Ixz / ac.Ix, ac.Ixz / ac.Iz
    Lv, Nv = (Lv + ex * Nv) / kx, (Nv + ez * Lv) / kx
    Lp, Np = (Lp + ex * Np) / kx, (Np + ez * Lp) / kx
    Lr, Nr = (Lr + ex * Nr) / kx, (Nr + ez * Lr) / kx
    Alat = np.array([
        [Yv, 0.0, -u0, g],
        [Lv, Lp, Lr, 0.0],
        [Nv, Np, Nr, 0.0],
        [0.0, 1.0, 0.0, 0.0],
    ])
    derivs = dict(Xu=Xu, Xw=Xw, Xq=Xq, Xwd=Xwd, Zu=Zu, Zw=Zw, Zq=Zq, Zwd=Zwd, Mw=Mw, Mwd=Mwd, Mq=Mq,
                  Yv=Yv, Lv=Lv, Nv=Nv, Lp=Lp, Lr=Lr, Np=Np, Nr=Nr, Q=Q, CD0=CD0)
    return Alon, Alat, derivs


def classical_approximations(ac, d, u0):
    """Textbook mode approximations (Nelson Sec. 4.4 and 5.6; Etkin & Reid Ch. 6):
    short period, Lanchester phugoid, roll subsidence, spiral, Dutch roll.
    Lateral formulas use the primed derivatives from analytic_matrices (Ixz included)."""
    Za, Ma, Mad = u0 * d["Zw"], u0 * d["Mw"], u0 * d["Mwd"]
    Mq = d["Mq"]
    wn_sp = np.sqrt(Za * Mq / u0 - Ma)
    z_sp = -(Mq + Mad + Za / u0) / (2 * wn_sp)
    wn_ph = np.sqrt(2) * G0 / u0
    z_ph = (1 / np.sqrt(2)) * d["CD0"] / ac.CL0
    lam_roll = d["Lp"]
    Lb, Nb = u0 * d["Lv"], u0 * d["Nv"]
    Yb = u0 * d["Yv"]
    # spiral: small-root approximation lambda = -E/D of the lateral quartic
    # (Etkin & Reid, Dynamics of Flight, Ch. 6), with primed L, N derivatives, Yp = Yr = 0
    Np = d["Np"]
    lam_spiral = -(G0 / u0) * (Lb * d["Nr"] - d["Lr"] * Nb) / (Lb * Np - d["Lp"] * Nb)
    wn_dr = np.sqrt((Yb * d["Nr"] + u0 * Nb) / u0)
    z_dr = -(Yb + u0 * d["Nr"]) / (2 * wn_dr * u0)
    return dict(wn_sp=wn_sp, zeta_sp=z_sp, wn_ph=wn_ph, zeta_ph=z_ph,
                lam_roll=lam_roll, lam_spiral=lam_spiral, wn_dr=wn_dr, zeta_dr=z_dr)


def modes(A):
    """Eigenvalues with natural frequency, damping ratio, period, time to half/double.

    t_half = ln 2 / (-Re lambda) for stable roots (Re < 0); inf for neutral (Re = 0) and
    unstable roots, which never halve. t_double = ln 2 / Re lambda for unstable roots, inf
    otherwise. stable is True only for Re < 0."""
    out = []
    for lam in np.linalg.eigvals(A):
        if lam.imag < -1e-12:
            continue
        wn = abs(lam)
        zeta = -lam.real / wn if wn > 0 else np.nan
        out.append(dict(lam=lam, wn=wn, zeta=zeta, stable=bool(lam.real < 0),
                        period=2 * np.pi / lam.imag if lam.imag > 1e-12 else np.inf,
                        t_half=np.log(2) / -lam.real if lam.real < 0 else np.inf,
                        t_double=np.log(2) / lam.real if lam.real > 0 else np.inf))
    return out


SPLIT_WN = 1.0   # rad/s: a lone longitudinal pair below this is called phugoid, above it short period


def identify_modes(Alon, Alat):
    """Label eigenvalues: longitudinal pairs by frequency; lateral real roots by size.

    Classical case: two longitudinal pairs (phugoid = slower, short period = faster), one
    lateral pair (Dutch roll) and two lateral real roots (spiral = smaller, roll = larger).
    If a mode has split into real roots (e.g. an overdamped short period or Dutch roll),
    the labels that cannot be assigned are None instead of raising IndexError; a lone
    longitudinal pair is labelled by its frequency against SPLIT_WN."""
    lon = sorted([m for m in modes(Alon) if m["lam"].imag > 1e-9], key=lambda m: m["wn"])
    lat = modes(Alat)
    osc = sorted([m for m in lat if m["lam"].imag > 1e-9], key=lambda m: m["wn"])
    real = sorted([m for m in lat if abs(m["lam"].imag) <= 1e-9], key=lambda m: abs(m["lam"].real))
    res = dict(phugoid=None, short_period=None, dutch_roll=None, spiral=None, roll=None)
    if len(lon) >= 2:
        res["phugoid"], res["short_period"] = lon[0], lon[-1]
    elif len(lon) == 1:
        res["short_period" if lon[0]["wn"] > SPLIT_WN else "phugoid"] = lon[0]
    if osc:
        res["dutch_roll"] = osc[0]
    # spiral is the small real root, roll subsidence the large one
    if len(real) >= 2:
        res["spiral"], res["roll"] = real[0], real[-1]
    elif len(real) == 1:
        res["roll"] = real[0]
    return res


# ----------------------------------------------------------------------------- simulate
def simulate(model, x0, ctrl_fn, t_end, dt_out=0.02, rtol=1e-9, atol=1e-9):
    """Integrate with an embedded 8(5,3) Runge-Kutta (DOP853). ctrl_fn(t) -> dict."""
    t_eval = np.arange(0.0, t_end + 1e-9, dt_out)
    sol = solve_ivp(lambda t, x: model.derivative(t, x, ctrl_fn(t)), (0.0, t_end), x0,
                    method="DOP853", t_eval=t_eval, rtol=rtol, atol=atol, max_step=0.05)
    if not sol.success:
        raise RuntimeError(sol.message)
    return sol.t, sol.y.T
