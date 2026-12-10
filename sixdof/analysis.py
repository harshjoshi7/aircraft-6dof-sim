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
    Longitudinal x = [du, dw, dq, dtheta]; lateral x = [dv, dp, dr, dphi]."""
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
    g = G0
    Alon = np.array([
        [Xu, Xw, Xq, -g],
        [Zu, Zw, u0 + Zq, 0.0],
        [Mwd * Zu, Mw + Mwd * Zw, Mq + Mwd * (u0 + Zq), 0.0],
        [0.0, 0.0, 1.0, 0.0],
    ])
    Yv = ac.CYb * Q * S / (m * u0)
    Lv = ac.Clb * Q * S * b / (ac.Ix * u0)
    Nv = ac.Cnb * Q * S * b / (ac.Iz * u0)
    Lp = ac.Clp * b / (2 * u0) * Q * S * b / ac.Ix
    Lr = ac.Clr * b / (2 * u0) * Q * S * b / ac.Ix
    Np = ac.Cnp * b / (2 * u0) * Q * S * b / ac.Iz
    Nr = ac.Cnr * b / (2 * u0) * Q * S * b / ac.Iz
    Alat = np.array([
        [Yv, 0.0, -u0, g],
        [Lv, Lp, Lr, 0.0],
        [Nv, Np, Nr, 0.0],
        [0.0, 1.0, 0.0, 0.0],
    ])
    derivs = dict(Xu=Xu, Xw=Xw, Xq=Xq, Zu=Zu, Zw=Zw, Zq=Zq, Mw=Mw, Mwd=Mwd, Mq=Mq,
                  Yv=Yv, Lv=Lv, Nv=Nv, Lp=Lp, Lr=Lr, Np=Np, Nr=Nr, Q=Q, CD0=CD0)
    return Alon, Alat, derivs


def classical_approximations(ac, d, u0):
    """Textbook mode approximations (Nelson Sec. 4.4 and 5.6; Etkin & Reid Ch. 6):
    short period, Lanchester phugoid, roll subsidence, spiral, Dutch roll."""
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
    # (Etkin & Reid, Dynamics of Flight, Ch. 6), with Ixz = 0, Yp = Yr = 0
    Np = d["Np"]
    lam_spiral = -(G0 / u0) * (Lb * d["Nr"] - d["Lr"] * Nb) / (Lb * Np - d["Lp"] * Nb)
    wn_dr = np.sqrt((Yb * d["Nr"] + u0 * Nb) / u0)
    z_dr = -(Yb + u0 * d["Nr"]) / (2 * wn_dr * u0)
    return dict(wn_sp=wn_sp, zeta_sp=z_sp, wn_ph=wn_ph, zeta_ph=z_ph,
                lam_roll=lam_roll, lam_spiral=lam_spiral, wn_dr=wn_dr, zeta_dr=z_dr)


def modes(A):
    """Eigenvalues with natural frequency, damping ratio, period, time to half/double."""
    out = []
    for lam in np.linalg.eigvals(A):
        if lam.imag < -1e-12:
            continue
        wn = abs(lam)
        zeta = -lam.real / wn if wn > 0 else np.nan
        out.append(dict(lam=lam, wn=wn, zeta=zeta,
                        period=2 * np.pi / lam.imag if lam.imag > 1e-12 else np.inf,
                        t_half=np.log(2) / -lam.real if lam.real < 0 else -np.log(2) / -lam.real))
    return out


def identify_modes(Alon, Alat):
    """Label eigenvalues: longitudinal pairs by frequency; lateral real roots by size."""
    lon = sorted([m for m in modes(Alon) if m["lam"].imag > 1e-9], key=lambda m: m["wn"])
    lat = modes(Alat)
    osc = [m for m in lat if m["lam"].imag > 1e-9]
    real = sorted([m for m in lat if abs(m["lam"].imag) <= 1e-9], key=lambda m: abs(m["lam"].real))
    res = {"phugoid": lon[0], "short_period": lon[-1], "dutch_roll": osc[0]}
    # one real root is ~0 (heading-like/phi integration absent here); spiral is the small
    # nonzero root, roll subsidence the large one
    res["spiral"], res["roll"] = real[0], real[-1]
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
