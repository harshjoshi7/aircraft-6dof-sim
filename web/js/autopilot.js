// Classical flight control system: yaw damper, roll/pitch attitude hold, HDG, ALT, SPD and an
// ILS approach with flare, decrab and rollout. Line-by-line port of sixdof/autopilot.py (the
// reference implementation, which documents the control laws); tests/js/check_model.mjs flies
// the same closed-loop manoeuvre with both and compares them.
// Sign conventions (Nelson): +de trailing edge down (nose down), +da rolls left, +dr yaws left.
const D2R = Math.PI / 180;
export const LIM_DE = 25 * D2R, LIM_DA = 15 * D2R, LIM_DR = 25 * D2R;
export const PHI_MAX = 25 * D2R, TH_MIN = -10 * D2R, TH_MAX = 15 * D2R;
export const PHI_RATE = 5 * D2R, TH_RATE = 3 * D2R;    // attitude-command rate limits [rad/s]
export const GS_ANGLE = 3.0 * D2R;
const MAIN_GEAR = [[-0.35, -1.3, 1.15], [-0.35, 1.3, 1.15]];   // body-axis main-wheel contact points [m]

export const GAINS = {
  K_r: 0.35, tau_wo: 2.0,                    // yaw damper
  K_phi: 0.5, K_p: 0.05,                     // roll attitude
  K_ari: 0,                                  // aileron per rudder in the decrab (designs only, see scaledGains)
  K_th: 2.0, K_ith: 0.6, K_q: 0.6,           // pitch attitude
  K_psi: 1.5,                                // heading select
  K_h: 0.15, VS_MAX: 3.0, K_v: 0.02, K_iv: 0.01,   // altitude / vertical speed
  K_V: 0.08, K_iV: 0.02,                     // autothrottle
  K_c: 0.004, C_MAX: 25 * D2R, K_chi: 1.5,   // localiser (ground track)
  K_gs: 0.25, HD_MIN: -5.0, HD_MAX: 2.0,     // glideslope
  K_vf: 0.05, K_ivf: 0.01, T_LEAD: 1.5, TH_RATE_F: 6 * D2R,   // flare: feedback, integral, path-lag lead [s], pitch-cue rate
  H_RETARD: 2.0, H_FLARE: 12.0, V_TD: 0.4, H_DECRAB: 9.0, K_dc: 8.0, K_dcr: 3.0, PHI_FLARE: 6 * D2R,
  K_rc: 0.05, K_rpsi: 2.0, BRAKE: 0.35,      // rollout
};

// Gains for another aircraft: each surface gain is scaled by the ratio of the Navion's control
// effectiveness to the design's, so a given error commands the same angular acceleration
// (rolling: the same steady roll rate); throttle by thrust-to-weight.
export function scaledGains(ref, ac) {
  const pitch = a => a.S * a.c * Math.abs(a.Cmde) / a.Iy, yaw = a => a.S * a.b * Math.abs(a.Cndr) / a.Iz;
  const roll = a => Math.abs(a.Clda / a.Clp) / a.b;
  const kp = pitch(ref) / pitch(ac), kr = roll(ref) / roll(ac), ky = yaw(ref) / yaw(ac);
  const kt = (ref.Tref / ref.m) / (ac.Tref / ac.m);
  const g = { ...GAINS };
  for (const n of ["K_th", "K_ith", "K_q"]) g[n] *= kp;
  for (const n of ["K_phi", "K_p"]) g[n] *= kr;
  for (const n of ["K_r", "K_dc", "K_dcr"]) g[n] *= ky;
  for (const n of ["K_V", "K_iV"]) g[n] *= kt;
  // Aileron that balances the roll of a steady sideslip held with rudder (beta = -Cndr dr / Cnb). The
  // Navion needs almost none, because its Cldr cancels its Clb; most designs do need it to decrab wings-low.
  g.K_ari = Math.max(-2, Math.min(2, (ac.Clb * ac.Cndr / Math.max(ac.Cnb, 0.02) - ac.Cldr) / ac.Clda));
  return g;
}

export const clamp = (v, lo, hi) => (v < lo ? lo : v > hi ? hi : v);
export const wrap = a => a - 2 * Math.PI * Math.floor((a + Math.PI) / (2 * Math.PI));

function euler(x) {
  let [q0, q1, q2, q3] = [x[9], x[10], x[11], x[12]];
  const n = Math.sqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
  q0 /= n; q1 /= n; q2 /= n; q3 /= n;
  const phi = Math.atan2(2 * (q0 * q1 + q2 * q3), 1 - 2 * (q1 * q1 + q2 * q2));
  const theta = Math.asin(clamp(2 * (q0 * q2 - q3 * q1), -1.0, 1.0));
  const psi = Math.atan2(2 * (q0 * q3 + q1 * q2), 1 - 2 * (q2 * q2 + q3 * q3));
  return [phi, theta, psi];
}

function dcm(x) {
  let [q0, q1, q2, q3] = [x[9], x[10], x[11], x[12]];
  const n = Math.sqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
  q0 /= n; q1 /= n; q2 /= n; q3 /= n;
  return [q0 * q0 + q1 * q1 - q2 * q2 - q3 * q3, 2 * (q1 * q2 + q0 * q3), 2 * (q1 * q3 - q0 * q2),
    2 * (q1 * q2 - q0 * q3), q0 * q0 - q1 * q1 + q2 * q2 - q3 * q3, 2 * (q2 * q3 + q0 * q1),
    2 * (q1 * q3 + q0 * q2), 2 * (q2 * q3 - q0 * q1), q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3];
}

// Sensor set used by the autopilot. wind: NED air velocity or null; ground: terrain height [m]
// under the aircraft or null (unknown, then hw is NaN and the flare cannot start).
export function measure(x, wind = null, ground = null, mainGear = MAIN_GEAR) {
  const C = dcm(x);
  const u = x[3], v = x[4], w = x[5];
  const vN = C[0] * u + C[3] * v + C[6] * w;
  const vE = C[1] * u + C[4] * v + C[7] * w;
  const vD = C[2] * u + C[5] * v + C[8] * w;
  let au = u, av = v, aw = w;
  if (wind) {
    au = u - (C[0] * wind[0] + C[1] * wind[1] + C[2] * wind[2]);
    av = v - (C[3] * wind[0] + C[4] * wind[1] + C[5] * wind[2]);
    aw = w - (C[6] * wind[0] + C[7] * wind[1] + C[8] * wind[2]);
  }
  const [phi, theta, psi] = euler(x);
  let hw = NaN;
  if (ground !== null && ground !== undefined && Number.isFinite(ground)) {
    hw = Infinity;
    for (const r of mainGear) {               // lower main wheel, height above the ground
      const dD = C[2] * r[0] + C[5] * r[1] + C[8] * r[2];
      hw = Math.min(hw, -(x[2] + dD) - ground);
    }
  }
  return { V: Math.sqrt(au * au + av * av + aw * aw), h: -x[2], hdot: -vD, vN, vE,
    N: x[0], E: x[1], phi, theta, psi, p: x[6], q: x[7], r: x[8], hw };
}

export class Autopilot {
  constructor(gains = GAINS, lim = { de: LIM_DE, da: LIM_DA, dr: LIM_DR }) {
    this.k = { ...gains }; this.lim = lim;            // lim: control travel [rad]
    this.on = false;
    this.lat = "ROL";          // ROL, HDG, LOC, ROLLOUT
    this.vert = "PIT";         // PIT, ALT, GS, FLARE, ROLLOUT
    this.thr = "MAN";          // MAN, SPD, IDLE
    this.psi_sel = 0; this.h_sel = 0; this.V_sel = 0;
    this.th_hold = 0; this.phi_hold = 0;
    this.rwy = null;           // {N, E, h, course}: aiming point and approach course
    this.xwo = 0;              // washout filter state
    this.I_th = 0; this.I_v = 0; this.I_V = 0;
    this.tau_f = 1; this.t_mode = 0; this.thr_flare = 0; this.de_td = 0; this.hd_entry = 0;
    this.phi_cmd = 0; this.th_cmd = 0; this.hd_cmd = 0;
    this.out = { de: 0, da: 0, dr: 0, throttle: 0, brake: 0 };
  }

  // ---------------------------------------------------------------- mode selection
  engage(m, de, throttle) {    // switch on with the current flight condition held (bumpless)
    this.on = true;
    this.lat = "ROL"; this.vert = "PIT"; this.thr = "MAN";
    this.phi_hold = Math.abs(m.phi) < 6 * D2R ? 0 : clamp(m.phi, -PHI_MAX, PHI_MAX);
    this.th_hold = clamp(m.theta, TH_MIN, TH_MAX);
    this.xwo = m.r;
    this.I_th = -de;
    this.I_v = this.th_hold;
    this.I_V = throttle;
    this.phi_cmd = m.phi; this.th_cmd = m.theta;
    this.out = { de, da: 0, dr: 0, throttle, brake: 0 };
  }
  disengage() { this.on = false; }
  sync(m, de, throttle) {      // re-initialise integrators (bumpless engage with FD active)
    this.I_th = -de;
    this.I_V = throttle;
    this.I_v = clamp(m.theta, TH_MIN, TH_MAX);
    this.phi_cmd = m.phi; this.th_cmd = m.theta;
    this.out = { ...this.out, de, throttle };
  }
  setRol(phi_hold = 0) { this.lat = "ROL"; this.phi_hold = clamp(phi_hold, -PHI_MAX, PHI_MAX); }
  setPit(m) { this.vert = "PIT"; this.th_hold = clamp(m.theta, TH_MIN, TH_MAX); }
  setMan() { this.thr = "MAN"; }
  setHdg(psi_sel) { this.lat = "HDG"; this.psi_sel = psi_sel; }
  setAlt(m, h_sel) {
    if (this.vert !== "ALT" && this.vert !== "GS") this.I_v = clamp(m.theta, TH_MIN, TH_MAX);
    this.vert = "ALT"; this.h_sel = h_sel;
  }
  setSpd(V_sel) {
    if (this.thr !== "SPD") this.I_V = this.out.throttle;
    this.thr = "SPD"; this.V_sel = V_sel;
  }
  setApr(m, rwy, V_sel) {      // ILS approach to rwy = {N, E, h, course}: LOC, G/S, 70 kt
    this.rwy = rwy;
    this.lat = "LOC";
    if (this.vert !== "ALT" && this.vert !== "GS") this.I_v = clamp(m.theta, TH_MIN, TH_MAX);
    this.vert = "GS"; this.t_mode = 0;
    this.setSpd(V_sel);
  }
  fma() {                      // flight-mode annunciator: throttle | lateral | vertical
    const thr = { MAN: "MAN THR", SPD: `SPD ${Math.round(this.V_sel / 0.514444)}KT`, IDLE: "IDLE" }[this.thr];
    const hdg = ((Math.round(this.psi_sel / D2R) % 360) + 360) % 360;
    const lat = { ROL: "ROL", HDG: `HDG ${String(hdg).padStart(3, "0")}`, LOC: "LOC", ROLLOUT: "ROLLOUT" }[this.lat];
    const vert = { PIT: "PIT", ALT: `ALT ${Math.round(this.h_sel / 0.3048)}`, GS: "G/S", FLARE: "FLARE", ROLLOUT: "ROLLOUT" }[this.vert];
    return [thr, lat, vert];
  }

  // ---------------------------------------------------------------- control laws
  update(m, dt, wow = false) {
    const k = this.k, out = this.out, { de: LIM_DE, da: LIM_DA, dr: LIM_DR } = this.lim;
    // ---- approach geometry: cross-track c (right +), along-track s, glideslope height
    let c = 0, s = 0;
    if (this.rwy) {
      const dN = m.N - this.rwy.N, dE = m.E - this.rwy.E;
      const cc = Math.cos(this.rwy.course), sc = Math.sin(this.rwy.course);
      s = dN * cc + dE * sc;
      c = -dN * sc + dE * cc;
    }
    // ---- vertical mode transitions
    this.t_mode += dt;
    if (this.vert === "GS" && m.hw < k.H_FLARE) {
      this.vert = "FLARE"; this.t_mode = 0;
      this.tau_f = m.hw / Math.max(-m.hdot - k.V_TD, 0.3);
      this.hd_entry = m.hdot;
    }
    if (this.vert === "FLARE" && this.thr === "SPD" && m.hw < k.H_RETARD) {
      this.thr = "IDLE"; this.thr_flare = out.throttle;       // retard: idle at contact
    }
    if (this.vert === "FLARE" && wow) {
      this.vert = "ROLLOUT"; this.lat = "ROLLOUT"; this.t_mode = 0;
      this.de_td = out.de;
    }
    // ---- lateral guidance -> phi_cmd
    let phi_max = PHI_MAX, phi_cmd;
    if (this.lat === "HDG") {
      phi_cmd = k.K_psi * wrap(this.psi_sel - m.psi);
    } else if (this.lat === "LOC") {
      const chi = Math.atan2(m.vE, m.vN);
      const chi_cmd = this.rwy.course - clamp(k.K_c * c, -k.C_MAX, k.C_MAX);
      phi_cmd = k.K_chi * wrap(chi_cmd - chi);
      if (this.vert === "FLARE") phi_max = k.PHI_FLARE;
    } else if (this.lat === "ROLLOUT") {
      phi_cmd = 0;
    } else {
      phi_cmd = this.phi_hold;
    }
    phi_cmd = clamp(phi_cmd, -phi_max, phi_max);
    phi_cmd = this.phi_cmd + clamp(phi_cmd - this.phi_cmd, -PHI_RATE * dt, PHI_RATE * dt);
    this.phi_cmd = phi_cmd;                      // flight-director bank cue
    // ---- roll attitude (PD)
    let da = clamp(-k.K_phi * (phi_cmd - m.phi) + k.K_p * m.p, -LIM_DA, LIM_DA);
    // ---- yaw: washout yaw damper, decrab in the flare, centreline steering on the ground
    const r_wo = m.r - this.xwo;
    this.xwo += (m.r - this.xwo) / k.tau_wo * dt;
    let dr = k.K_r * r_wo;
    if (this.vert === "FLARE") {
      const b = clamp((k.H_DECRAB - m.hw) / (k.H_DECRAB - 2.0), 0.0, 1.0);
      const dr_al = k.K_dc * wrap(m.psi - this.rwy.course) + k.K_dcr * m.r;
      dr = (1 - b) * dr + b * dr_al;
      if (k.K_ari) da = clamp(da + k.K_ari * clamp(dr, -LIM_DR, LIM_DR), -LIM_DA, LIM_DA);
    } else if (this.lat === "ROLLOUT") {
      dr = k.K_rc * c + k.K_rpsi * wrap(m.psi - this.rwy.course);
    }
    dr = clamp(dr, -LIM_DR, LIM_DR);
    // ---- vertical guidance -> theta_cmd (vertical-speed loop, PI with anti-windup)
    let de = out.de;
    if (this.vert === "ROLLOUT") {
      de = this.de_td + (5 * D2R - this.de_td) * Math.min(1.0, this.t_mode / 2.0);   // nose wheel down
    } else {
      let th_cmd;
      if (this.vert === "PIT") {
        th_cmd = this.th_hold;
      } else {
        let hd_cmd;
        if (this.vert === "ALT") {
          hd_cmd = clamp(k.K_h * (this.h_sel - m.h), -k.VS_MAX, k.VS_MAX);
        } else if (this.vert === "GS") {
          const vg = m.vN * Math.cos(this.rwy.course) + m.vE * Math.sin(this.rwy.course);
          const h_gs = this.rwy.h - s * Math.tan(GS_ANGLE);
          hd_cmd = clamp(-vg * Math.tan(GS_ANGLE) + k.K_gs * (h_gs - m.h), k.HD_MIN, k.HD_MAX);
        } else {                                                      // FLARE
          hd_cmd = -(Math.max(m.hw, 0.0) / this.tau_f + k.V_TD);
        }
        this.hd_cmd = hd_cmd;
        const e_v = hd_cmd - m.hdot;
        const flare = this.vert === "FLARE";
        let th_raw = this.I_v + (flare ? k.K_vf : k.K_v) * e_v;
        if (flare) {   // feedforward: path-angle change of the flare law, led by T_LEAD
          const h_ahead = Math.max(m.hw + m.hdot * k.T_LEAD, 0.0);
          th_raw += (-(h_ahead / this.tau_f + k.V_TD) - this.hd_entry) / Math.max(m.V, 10.0);
        }
        th_cmd = clamp(th_raw, TH_MIN, TH_MAX);
        if (th_cmd === th_raw || (th_raw > TH_MAX && e_v < 0) || (th_raw < TH_MIN && e_v > 0))
          this.I_v = clamp(this.I_v + (flare ? k.K_ivf : k.K_iv) * e_v * dt, TH_MIN, TH_MAX);
      }
      th_cmd = clamp(th_cmd, TH_MIN, TH_MAX);
      const thr_lim = (this.vert === "FLARE" ? k.TH_RATE_F : TH_RATE) * dt;
      th_cmd = this.th_cmd + clamp(th_cmd - this.th_cmd, -thr_lim, thr_lim);
      this.th_cmd = th_cmd;                      // flight-director pitch cue
      // ---- pitch attitude (PI + rate damping, anti-windup)
      const e_th = th_cmd - m.theta;
      const de_raw = -(k.K_th * e_th + this.I_th) + k.K_q * m.q;
      de = clamp(de_raw, -LIM_DE, LIM_DE);
      // I_th raises nose-up command; saturation at -LIM_DE is nose-up limit
      if (de === de_raw || (de_raw < -LIM_DE && e_th < 0) || (de_raw > LIM_DE && e_th > 0))
        this.I_th += k.K_ith * e_th * dt;
    }
    // ---- throttle and brakes
    let thr = out.throttle, brake = 0;
    if (this.thr === "SPD") {
      const e_V = this.V_sel - m.V;
      const thr_raw = k.K_V * e_V + this.I_V;
      thr = clamp(thr_raw, 0.0, 1.0);
      if (thr === thr_raw || (thr_raw > 1 && e_V < 0) || (thr_raw < 0 && e_V > 0)) this.I_V += k.K_iV * e_V * dt;
    } else if (this.thr === "IDLE") {
      thr = Math.min(thr, this.thr_flare * clamp(m.hw / k.H_RETARD, 0.0, 1.0));
    }
    if (this.vert === "ROLLOUT") {
      thr = 0;
      brake = clamp((this.t_mode - 2.0) * 0.2, 0.0, k.BRAKE);
    }
    this.out = { de, da, dr, throttle: thr, brake };
    return this.out;
  }
}
