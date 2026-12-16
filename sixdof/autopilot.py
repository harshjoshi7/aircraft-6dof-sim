"""Classical flight control system for the Navion: stability augmentation, autopilot modes
and an ILS approach with flare, decrab and rollout. Reference implementation; ported line by
line to web/js/autopilot.js and checked against it by tests/js/check_model.mjs.

Structure (cascaded inner/outer loops, Nelson Ch. 8 / Stevens, Lewis & Johnson Ch. 4):

  yaw damper     dr = K_r * r_wo,  r_wo = washout(r), tau = 2 s   (always on with the AP)
  roll hold      da = -K_phi (phi_cmd - phi) + K_p p                (PD; phi_cmd within +/-25 deg,
                 rate-limited to 5 deg/s; theta_cmd rate-limited to 3 deg/s)
  pitch hold     de = -(K_th e_th + I_th) + K_q q,  dI_th = K_i,th e_th   (PI + rate damping;
                 theta_cmd within -10..+15 deg; I_th starts at -de so engaging is bumpless)
  HDG            phi_cmd = K_psi wrap(psi_sel - psi)
  ALT / G/S      vertical-speed loop: theta_cmd = I_v + K_v (hdot_cmd - hdot), dI_v = K_iv (...)
                 ALT: hdot_cmd = K_h (h_sel - h) within +/-3 m/s
                 G/S: hdot_cmd = -V_g tan(3 deg) + K_gs (h_gs - h)
  SPD            throttle = K_V (V_sel - V) + I_V,  dI_V = K_iV (V_sel - V)    (0..1)
  LOC            ground-track law: chi_cmd = runway course - K_c c; phi_cmd = K_chi wrap(chi_cmd - chi)
                 (tracking the ground track, not the heading, makes the aircraft crab into a
                 crosswind with no steady centreline offset)
  FLARE          below 12 m main-wheel height: exponential flare hdot_cmd = -(h_w / tau_f + v_td)
                 with tau_f chosen for continuity at flare entry and v_td = 0.4 m/s (law target;
                 the achieved touchdown rate is higher because the vertical loop lags), plus a
                 pitch feedforward of the commanded path-angle change, led by 1.5 s. The PI zero
                 (K_ivf / K_vf = 0.2 rad/s) sits well below the flare loop's 1.3-1.6 rad/s
                 oscillation frequency and the pitch cue may move at 6 deg/s; with the earlier
                 K_ivf = 0.10 the integral dominated there and the loop oscillated in turbulence
                 and landed hard (results/montecarlo_autoland.md). The
                 autothrottle holds speed down to 2 m, then retards to idle at contact; rudder
                 blends from the yaw damper to heading alignment (decrab) between 9 m and 2 m while LOC
                 keeps the track with up to 6 deg of bank (wing low)
  ROLLOUT        on main-wheel contact: elevator eases the nose wheel down, wings level, rudder
                 and nose-wheel steering track the centreline, brakes ramp to 0.35

Every integrator has anti-windup: it integrates only while its output is not saturated in the
direction the error would push it (conditional integration), and it is re-initialised from
the current output when its loop engages.

Sign conventions (Nelson): positive de is trailing edge down (nose down), positive da rolls
left (Cl_da < 0), positive dr yaws left (Cn_dr < 0). Angles in rad, SI units.
"""
import math

from .engine import thrust

D2R = math.pi / 180.0
G0 = 9.80665
LIM_DE, LIM_DA, LIM_DR = 25 * D2R, 15 * D2R, 25 * D2R
PHI_MAX, TH_MIN, TH_MAX = 25 * D2R, -10 * D2R, 15 * D2R
PHI_RATE, TH_RATE = 5 * D2R, 3 * D2R      # attitude-command rate limits [rad/s]
GS_ANGLE = 3.0 * D2R
MAIN_GEAR = ((-0.35, -1.3, 1.15), (-0.35, 1.3, 1.15))   # body-axis main-wheel contact points [m]

GAINS = dict(
    K_r=0.35, tau_wo=2.0,                    # yaw damper
    K_phi=0.5, K_p=0.05,                     # roll attitude
    K_th=2.0, K_ith=0.6, K_q=0.6,            # pitch attitude
    K_psi=1.5,                               # heading select
    K_h=0.15, VS_MAX=3.0, K_v=0.02, K_iv=0.01,   # altitude / vertical speed
    K_V=0.08, K_iV=0.02,                     # autothrottle
    K_c=0.004, C_MAX=25 * D2R, K_chi=1.5,    # localiser (ground track)
    K_gs=0.25, HD_MIN=-5.0, HD_MAX=2.0,      # glideslope
    K_vf=0.05, K_ivf=0.01, T_LEAD=1.5, TH_RATE_F=6 * D2R,   # flare: feedback, integral, path-lag lead [s], pitch-cue rate
    H_RETARD=2.0, H_FLARE=12.0, V_TD=0.4, H_DECRAB=9.0, K_dc=8.0, K_dcr=3.0, PHI_FLARE=6 * D2R,
    K_rc=0.05, K_rpsi=2.0, BRAKE=0.35,       # rollout
)


def clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


def wrap(a):
    """Angle wrapped to (-pi, pi]."""
    return a - 2 * math.pi * math.floor((a + math.pi) / (2 * math.pi))


def euler(x):
    q0, q1, q2, q3 = x[9], x[10], x[11], x[12]
    n = math.sqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3)
    q0, q1, q2, q3 = q0 / n, q1 / n, q2 / n, q3 / n
    phi = math.atan2(2 * (q0 * q1 + q2 * q3), 1 - 2 * (q1 * q1 + q2 * q2))
    theta = math.asin(clamp(2 * (q0 * q2 - q3 * q1), -1.0, 1.0))
    psi = math.atan2(2 * (q0 * q3 + q1 * q2), 1 - 2 * (q2 * q2 + q3 * q3))
    return phi, theta, psi


def dcm(x):
    """Row-major C (9 values) with v_body = C v_ned, as web/js/physics.js dcm()."""
    q0, q1, q2, q3 = x[9], x[10], x[11], x[12]
    n = math.sqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3)
    q0, q1, q2, q3 = q0 / n, q1 / n, q2 / n, q3 / n
    return [q0 * q0 + q1 * q1 - q2 * q2 - q3 * q3, 2 * (q1 * q2 + q0 * q3), 2 * (q1 * q3 - q0 * q2),
            2 * (q1 * q2 - q0 * q3), q0 * q0 - q1 * q1 + q2 * q2 - q3 * q3, 2 * (q2 * q3 + q0 * q1),
            2 * (q1 * q3 + q0 * q2), 2 * (q2 * q3 - q0 * q1), q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3]


def measure(x, wind=None, ground=None):
    """Sensor set used by the autopilot. wind: NED air velocity or None; ground: terrain
    height [m] under the aircraft or None (unknown). Returns a dict."""
    C = dcm(x)
    u, v, w = x[3], x[4], x[5]
    vN = C[0] * u + C[3] * v + C[6] * w
    vE = C[1] * u + C[4] * v + C[7] * w
    vD = C[2] * u + C[5] * v + C[8] * w
    au, av, aw = u, v, w
    if wind is not None:
        au = u - (C[0] * wind[0] + C[1] * wind[1] + C[2] * wind[2])
        av = v - (C[3] * wind[0] + C[4] * wind[1] + C[5] * wind[2])
        aw = w - (C[6] * wind[0] + C[7] * wind[1] + C[8] * wind[2])
    phi, theta, psi = euler(x)
    hw = math.nan
    if ground is not None:
        hw = math.inf
        for r in MAIN_GEAR:                    # lower main wheel, height above the ground
            dD = C[2] * r[0] + C[5] * r[1] + C[8] * r[2]
            hw = min(hw, -(x[2] + dD) - ground)
    return dict(V=math.sqrt(au * au + av * av + aw * aw), h=-x[2], hdot=-vD, vN=vN, vE=vE,
                N=x[0], E=x[1], phi=phi, theta=theta, psi=psi, p=x[6], q=x[7], r=x[8], hw=hw)


class Autopilot:
    """Mode logic and control laws. Call engage() to switch the AP on, set the outer modes
    with set_hdg/set_alt/set_spd/set_apr, then update(m, dt, wow) every physics step.
    update() returns the surface deflections [rad], throttle 0..1 and brake 0..1."""

    def __init__(self, gains=None):
        self.k = dict(GAINS if gains is None else gains)
        self.on = False
        self.lat = "ROL"          # ROL, HDG, LOC, ROLLOUT
        self.vert = "PIT"         # PIT, ALT, GS, FLARE, ROLLOUT
        self.thr = "MAN"          # MAN, SPD, IDLE
        self.psi_sel = 0.0
        self.h_sel = 0.0
        self.V_sel = 0.0
        self.th_hold = 0.0
        self.phi_hold = 0.0
        self.rwy = None           # dict(N, E, h, course): aiming point and approach course
        self.xwo = 0.0            # washout filter state
        self.I_th = 0.0
        self.I_v = 0.0
        self.I_V = 0.0
        self.tau_f = 1.0
        self.t_mode = 0.0         # time in the current vertical mode
        self.thr_flare = 0.0
        self.de_td = 0.0
        self.hd_entry = 0.0
        self.phi_cmd = 0.0
        self.th_cmd = 0.0
        self.hd_cmd = 0.0
        self.out = dict(de=0.0, da=0.0, dr=0.0, throttle=0.0, brake=0.0)

    # ------------------------------------------------------------------ mode selection
    def engage(self, m, de, throttle):
        """Switch on with the current flight condition held (bumpless)."""
        self.on = True
        self.lat, self.vert, self.thr = "ROL", "PIT", "MAN"
        self.phi_hold = 0.0 if abs(m["phi"]) < 6 * D2R else clamp(m["phi"], -PHI_MAX, PHI_MAX)
        self.th_hold = clamp(m["theta"], TH_MIN, TH_MAX)
        self.xwo = m["r"]
        self.I_th = -de
        self.I_v = self.th_hold
        self.I_V = throttle
        self.phi_cmd, self.th_cmd = m["phi"], m["theta"]
        self.out = dict(de=de, da=0.0, dr=0.0, throttle=throttle, brake=0.0)

    def disengage(self):
        self.on = False

    def sync(self, m, de, throttle):
        """Re-initialise the integrators from the current attitude and the controls in use
        (bumpless AP engage while the flight director is already guiding)."""
        self.I_th = -de
        self.I_V = throttle
        self.I_v = clamp(m["theta"], TH_MIN, TH_MAX)
        self.phi_cmd, self.th_cmd = m["phi"], m["theta"]
        self.out = dict(self.out, de=de, throttle=throttle)

    def set_rol(self, phi_hold=0.0):
        self.lat, self.phi_hold = "ROL", clamp(phi_hold, -PHI_MAX, PHI_MAX)

    def set_pit(self, m):
        self.vert, self.th_hold = "PIT", clamp(m["theta"], TH_MIN, TH_MAX)

    def set_man(self):
        self.thr = "MAN"

    def set_hdg(self, psi_sel):
        self.lat, self.psi_sel = "HDG", psi_sel

    def set_alt(self, m, h_sel):
        if self.vert not in ("ALT", "GS"):
            self.I_v = clamp(m["theta"], TH_MIN, TH_MAX)
        self.vert, self.h_sel = "ALT", h_sel

    def set_spd(self, V_sel):
        if self.thr != "SPD":
            self.I_V = self.out["throttle"]
        self.thr, self.V_sel = "SPD", V_sel

    def set_apr(self, m, rwy, V_sel):
        """ILS approach to rwy = dict(N, E, h, course): localiser, glideslope, 70 kt."""
        self.rwy = rwy
        self.lat = "LOC"
        if self.vert not in ("ALT", "GS"):
            self.I_v = clamp(m["theta"], TH_MIN, TH_MAX)
        self.vert, self.t_mode = "GS", 0.0
        self.set_spd(V_sel)

    def fma(self):
        """Flight-mode annunciator text: throttle | lateral | vertical."""
        thr = {"MAN": "MAN THR", "SPD": "SPD %dKT" % round(self.V_sel / 0.514444), "IDLE": "IDLE"}[self.thr]
        lat = {"ROL": "ROL", "HDG": "HDG %03d" % (round(self.psi_sel / D2R) % 360), "LOC": "LOC",
               "ROLLOUT": "ROLLOUT"}[self.lat]
        vert = {"PIT": "PIT", "ALT": "ALT %d" % round(self.h_sel / 0.3048), "GS": "G/S", "FLARE": "FLARE",
                "ROLLOUT": "ROLLOUT"}[self.vert]
        return thr + " | " + lat + " | " + vert

    # ------------------------------------------------------------------ control laws
    def update(self, m, dt, wow=False):
        k = self.k
        out = self.out
        # ---- approach geometry: cross-track c (right +), along-track s, glideslope height
        c = s = 0.0
        if self.rwy is not None:
            dN, dE = m["N"] - self.rwy["N"], m["E"] - self.rwy["E"]
            cc, sc = math.cos(self.rwy["course"]), math.sin(self.rwy["course"])
            s = dN * cc + dE * sc
            c = -dN * sc + dE * cc
        # ---- vertical mode transitions
        self.t_mode += dt
        if self.vert == "GS" and m["hw"] < k["H_FLARE"]:
            self.vert, self.t_mode = "FLARE", 0.0
            self.tau_f = m["hw"] / max(-m["hdot"] - k["V_TD"], 0.3)
            self.hd_entry = m["hdot"]
        if self.vert == "FLARE" and self.thr == "SPD" and m["hw"] < k["H_RETARD"]:
            self.thr, self.thr_flare = "IDLE", out["throttle"]     # retard: idle at contact
        if self.vert == "FLARE" and wow:
            self.vert, self.lat, self.t_mode = "ROLLOUT", "ROLLOUT", 0.0
            self.de_td = out["de"]
        # ---- lateral guidance -> phi_cmd
        phi_max = PHI_MAX
        if self.lat == "HDG":
            phi_cmd = k["K_psi"] * wrap(self.psi_sel - m["psi"])
        elif self.lat == "LOC":
            chi = math.atan2(m["vE"], m["vN"])
            chi_cmd = self.rwy["course"] - clamp(k["K_c"] * c, -k["C_MAX"], k["C_MAX"])
            phi_cmd = k["K_chi"] * wrap(chi_cmd - chi)
            if self.vert == "FLARE":
                phi_max = k["PHI_FLARE"]
        elif self.lat == "ROLLOUT":
            phi_cmd = 0.0
        else:
            phi_cmd = self.phi_hold
        phi_cmd = clamp(phi_cmd, -phi_max, phi_max)
        phi_cmd = self.phi_cmd + clamp(phi_cmd - self.phi_cmd, -PHI_RATE * dt, PHI_RATE * dt)
        self.phi_cmd = phi_cmd                      # flight-director bank cue
        # ---- roll attitude (PD)
        da = clamp(-k["K_phi"] * (phi_cmd - m["phi"]) + k["K_p"] * m["p"], -LIM_DA, LIM_DA)
        # ---- yaw: washout yaw damper, decrab in the flare, centreline steering on the ground
        r_wo = m["r"] - self.xwo
        self.xwo += (m["r"] - self.xwo) / k["tau_wo"] * dt
        dr = k["K_r"] * r_wo
        if self.vert == "FLARE":
            b = clamp((k["H_DECRAB"] - m["hw"]) / (k["H_DECRAB"] - 2.0), 0.0, 1.0)
            dr_al = k["K_dc"] * wrap(m["psi"] - self.rwy["course"]) + k["K_dcr"] * m["r"]
            dr = (1 - b) * dr + b * dr_al
        elif self.lat == "ROLLOUT":
            dr = k["K_rc"] * c + k["K_rpsi"] * wrap(m["psi"] - self.rwy["course"])
        dr = clamp(dr, -LIM_DR, LIM_DR)
        # ---- vertical guidance -> theta_cmd (vertical-speed loop, PI with anti-windup)
        de = out["de"]
        if self.vert == "ROLLOUT":
            de = self.de_td + (5 * D2R - self.de_td) * min(1.0, self.t_mode / 2.0)   # nose wheel down
        else:
            if self.vert == "PIT":
                th_cmd = self.th_hold
            else:
                if self.vert == "ALT":
                    hd_cmd = clamp(k["K_h"] * (self.h_sel - m["h"]), -k["VS_MAX"], k["VS_MAX"])
                elif self.vert == "GS":
                    vg = m["vN"] * math.cos(self.rwy["course"]) + m["vE"] * math.sin(self.rwy["course"])
                    h_gs = self.rwy["h"] - s * math.tan(GS_ANGLE)
                    hd_cmd = clamp(-vg * math.tan(GS_ANGLE) + k["K_gs"] * (h_gs - m["h"]), k["HD_MIN"], k["HD_MAX"])
                else:                                                      # FLARE
                    hd_cmd = -(max(m["hw"], 0.0) / self.tau_f + k["V_TD"])
                self.hd_cmd = hd_cmd
                e_v = hd_cmd - m["hdot"]
                flare = self.vert == "FLARE"
                th_raw = self.I_v + (k["K_vf"] if flare else k["K_v"]) * e_v
                if flare:   # feedforward: path-angle change of the flare law, led by T_LEAD
                    h_ahead = max(m["hw"] + m["hdot"] * k["T_LEAD"], 0.0)
                    th_raw += (-(h_ahead / self.tau_f + k["V_TD"]) - self.hd_entry) / max(m["V"], 10.0)
                th_cmd = clamp(th_raw, TH_MIN, TH_MAX)
                if th_cmd == th_raw or (th_raw > TH_MAX and e_v < 0) or (th_raw < TH_MIN and e_v > 0):
                    self.I_v = clamp(self.I_v + (k["K_ivf"] if flare else k["K_iv"]) * e_v * dt, TH_MIN, TH_MAX)
            th_cmd = clamp(th_cmd, TH_MIN, TH_MAX)
            thr_lim = (k["TH_RATE_F"] if self.vert == "FLARE" else TH_RATE) * dt
            th_cmd = self.th_cmd + clamp(th_cmd - self.th_cmd, -thr_lim, thr_lim)
            self.th_cmd = th_cmd                    # flight-director pitch cue
            # ---- pitch attitude (PI + rate damping, anti-windup)
            e_th = th_cmd - m["theta"]
            de_raw = -(k["K_th"] * e_th + self.I_th) + k["K_q"] * m["q"]
            de = clamp(de_raw, -LIM_DE, LIM_DE)
            # I_th raises nose-up command; saturation at -LIM_DE is nose-up limit
            if de == de_raw or (de_raw < -LIM_DE and e_th < 0) or (de_raw > LIM_DE and e_th > 0):
                self.I_th += k["K_ith"] * e_th * dt
        # ---- throttle and brakes
        thr = out["throttle"]
        brake = 0.0
        if self.thr == "SPD":
            e_V = self.V_sel - m["V"]
            thr_raw = k["K_V"] * e_V + self.I_V
            thr = clamp(thr_raw, 0.0, 1.0)
            if thr == thr_raw or (thr_raw > 1 and e_V < 0) or (thr_raw < 0 and e_V > 0):
                self.I_V += k["K_iV"] * e_V * dt
        elif self.thr == "IDLE":
            thr = min(thr, self.thr_flare * clamp(m["hw"] / k["H_RETARD"], 0.0, 1.0))
        if self.vert == "ROLLOUT":
            thr = 0.0
            brake = clamp((self.t_mode - 2.0) * 0.2, 0.0, k["BRAKE"])
        self.out = dict(de=de, da=da, dr=dr, throttle=thr, brake=brake)
        return self.out


# ---------------------------------------------------------------------- closed-loop runs
def rk4(model, x, ctrl, dt):
    """Classical RK4 step, as web/js/physics.js rk4()."""
    k1 = model.derivative(0.0, x, ctrl)
    k2 = model.derivative(0.0, x + dt / 2 * k1, ctrl)
    k3 = model.derivative(0.0, x + dt / 2 * k2, ctrl)
    k4 = model.derivative(0.0, x + dt * k3, ctrl)
    return x + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)


def rk4_wind(model, x, ctrl, dt, W0, Wd):
    """RK4 step with the wind linear in time over the step: W(t0 + c dt) = W0 + c dt Wd."""
    def f(xx, c):
        cc = dict(ctrl, wind=W0 + c * dt * Wd, wind_rate=Wd)
        return model.derivative(0.0, xx, cc)
    k1 = f(x, 0.0)
    k2 = f(x + dt / 2 * k1, 0.5)
    k3 = f(x + dt / 2 * k2, 0.5)
    k4 = f(x + dt * k3, 1.0)
    return x + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)


def fly(model, x0, ap, t_end, dt=1 / 240, wind=None, ground=None, events=None, stop_at_touchdown=False,
        record_every=12):
    """Fixed-step closed-loop simulation (same structure as the browser loop): measure, AP
    update, thrust from the engine model at the current airspeed, one RK4 step.
    wind: None, a steady NED vector, or a callable (t, x, dt, V_air) -> (W, dW/dt) such as
    sixdof.turbulence.WindField, sampled once per step and held linear over it.
    events: {step index: callable(ap, m)} for mode changes. Returns (rows, x, info) where rows
    hold t, state and commands every record_every steps (12 -> 20 Hz)."""
    import numpy as np
    x = np.array(x0, float)
    rows = []
    n = int(round(t_end / dt))
    info = dict(touchdown=None)
    unsteady = callable(wind)
    W, Wd = (None, None)
    for i in range(n + 1):
        if unsteady:
            W, Wd = wind(i * dt, x, dt, measure(x, W if W is not None else np.zeros(3), ground)["V"])
            m = measure(x, W, ground)
        else:
            W = wind
            m = measure(x, wind, ground)
        if events and i in events:
            events[i](ap, m)
        wow = stop_at_touchdown is False and ground is not None and m["hw"] <= 0.0
        cmd = ap.update(m, dt, wow)
        rho = model.rho(-x[2])
        ctrl = dict(de=cmd["de"], da=cmd["da"], dr=cmd["dr"], thrust=thrust(cmd["throttle"], m["V"], rho))
        if W is not None and not unsteady:
            ctrl["wind"] = W
        if i % record_every == 0:
            rows.append(dict(t=i * dt, x=x.copy(), m=m, cmd=dict(cmd), ctrl=dict(ctrl, wind=W), fma=ap.fma(),
                             thc=ap.th_cmd, phic=ap.phi_cmd, hdc=ap.hd_cmd))
        if stop_at_touchdown and ground is not None and m["hw"] <= 0.0:
            info["touchdown"] = dict(t=i * dt, m=m, x=x.copy(), wind=None if W is None else np.array(W))
            break
        if i == n:
            break
        x = rk4_wind(model, x, ctrl, dt, np.asarray(W, float), Wd) if unsteady else rk4(model, x, ctrl, dt)
    return rows, x, info
