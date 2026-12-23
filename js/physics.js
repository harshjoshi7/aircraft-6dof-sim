// Navion 6-DOF flight model: a line-by-line port of sixdof/ (Python), plus the additions a
// pilot-in-the-loop simulator needs: propeller thrust, landing gear contact, wind.
// The Python port is checked against the Python results by tests/js/check_model.mjs.
//
// State x (13): [N, E, D, u, v, w, p, q, r, q0, q1, q2, q3]  (NED position, body velocity,
// body rates, attitude quaternion scalar-first, rotating NED vectors into body axes).

export const G0 = 9.80665;
const FT = 0.3048, LBF = 4.4482216152605, SLUG_FT2 = 1.3558179483314;

// Nelson, Flight Stability and Automatic Control, 2nd ed., Table B.1 (same values as sixdof/aircraft.py)
export const NAVION = (() => {
  const a = {
    W: 2750 * LBF, S: 184 * FT * FT, b: 33.4 * FT, c: 5.7 * FT,
    Ix: 1048 * SLUG_FT2, Iy: 3000 * SLUG_FT2, Iz: 3530 * SLUG_FT2, Ixz: 0,
    CL0: 0.41, CD0_ref: 0.05, CLa: 4.44, CDa: 0.33, Cma: -0.683, CLadot: 0, Cmadot: -4.36,
    CLq: 3.8, Cmq: -9.96, CLde: 0.355, Cmde: -0.923,
    CYb: -0.564, Clb: -0.074, Cnb: 0.071, Clp: -0.410, Cnp: -0.0575, Clr: 0.107, Cnr: -0.125,
    Clda: -0.134, Cnda: -0.0035, CYdr: 0.157, Cldr: 0.107, Cndr: -0.072,
    Cm0: 0, CYp: 0, CYr: 0,   // not in Nelson's table; used by Wingwright designs
  };
  a.m = a.W / G0;
  a.K = a.CDa / (2 * a.CL0 * a.CLa);
  a.CDp = a.CD0_ref - a.K * a.CL0 * a.CL0;
  return a;
})();

// ---- Additions for piloted flight. ASSUMED values (not from Nelson), see README. ----
export const ENGINE = {
  P_shaft: 205 * 745.7,   // W: Continental E-185 take-off rating, 205 hp (assumption)
  eta_prop: 0.80,         // propeller efficiency (assumption)
  T_static: 2900,         // N, static-thrust cap (assumption; ~14 N per kW, typical light aircraft)
};
// Gear contact points in body axes relative to the CG [m] (x fwd, y right, z down), with the
// body x axis level when the aircraft stands on level ground. Approximate Navion geometry.
export const GEAR = {
  points: [
    { name: "nose", r: [1.9, 0, 1.15], k: 40e3, c: 4.0e3, steer: true, brake: false },
    { name: "left", r: [-0.35, -1.3, 1.15], k: 70e3, c: 7.0e3, steer: false, brake: true },
    { name: "right", r: [-0.35, 1.3, 1.15], k: 70e3, c: 7.0e3, steer: false, brake: true },
  ],
  mu_roll: 0.025, mu_brake: 0.55, mu_side: 0.7,
  // Parking brake (static friction): a braked wheel is held to the point where it stopped by the tyre's
  // horizontal stiffness (assumed 100 kN/m per wheel, light-aircraft order of magnitude) with damping
  // for a damping ratio of ~0.7, up to the full braking friction (mu_roll + mu_brake) N; beyond that it slides.
  k_tyre: 1.0e5, c_tyre: 1.1e4,
  steer_max: 20 * Math.PI / 180,
};
// Points that must never touch the ground (crash detection)
export const AIRFRAME_POINTS = [[3.6, 0, 0.2], [-4.6, 0, -0.2], [0, -5.09, -0.25], [0, 5.09, -0.25], [-4.7, 0, -1.6]];
export const LIMITS = { de: 25, da: 15, dr: 25 }; // deg, control-surface travel (assumption)

// ---- The aircraft being flown: the Navion unless a Wingwright design is loaded (js/design.js).
// A design brings its own derivatives, mass, thrust table, gear, control travel and a stall model.
export let AC = NAVION;
const NAVION_SETUP = { gear: GEAR.points.map(g => ({ ...g })), frame: AIRFRAME_POINTS.map(r => [...r]), limits: { ...LIMITS } };
export function setAircraft(d) {
  AC = d ? d.ac : NAVION;
  const u = d || NAVION_SETUP;
  GEAR.points.splice(0, GEAR.points.length, ...u.gear);
  AIRFRAME_POINTS.splice(0, AIRFRAME_POINTS.length, ...u.frame);
  Object.assign(LIMITS, u.limits);
}

// ---- ISA troposphere (U.S. Standard Atmosphere 1976), as sixdof/atmosphere.py
export function isa(h) {
  const T0 = 288.15, P0 = 101325, L = 0.0065, R = 287.05287;
  h = Math.min(Math.max(h, -1000), 11000);
  const T = T0 - L * h;
  const p = P0 * Math.pow(T / T0, G0 / (R * L));
  return { T, p, rho: p / (R * T), a: Math.sqrt(1.4 * R * T) };
}

// ---- quaternion utilities, as sixdof/rigidbody.py
export function quatFromEuler(phi, theta, psi) {
  const cf = Math.cos(phi / 2), sf = Math.sin(phi / 2), ct = Math.cos(theta / 2), st = Math.sin(theta / 2),
    cp = Math.cos(psi / 2), sp = Math.sin(psi / 2);
  return [cf * ct * cp + sf * st * sp, sf * ct * cp - cf * st * sp, cf * st * cp + sf * ct * sp, cf * ct * sp - sf * st * cp];
}
export function eulerFromQuat(x) {
  let [q0, q1, q2, q3] = [x[9], x[10], x[11], x[12]];
  const n = Math.hypot(q0, q1, q2, q3); q0 /= n; q1 /= n; q2 /= n; q3 /= n;
  return [Math.atan2(2 * (q0 * q1 + q2 * q3), 1 - 2 * (q1 * q1 + q2 * q2)),
    Math.asin(Math.max(-1, Math.min(1, 2 * (q0 * q2 - q3 * q1)))),
    Math.atan2(2 * (q0 * q3 + q1 * q2), 1 - 2 * (q2 * q2 + q3 * q3))];
}
// C such that v_body = C v_ned (row-major 3x3)
export function dcm(x) {
  let [q0, q1, q2, q3] = [x[9], x[10], x[11], x[12]];
  const n = Math.hypot(q0, q1, q2, q3); q0 /= n; q1 /= n; q2 /= n; q3 /= n;
  return [
    q0 * q0 + q1 * q1 - q2 * q2 - q3 * q3, 2 * (q1 * q2 + q0 * q3), 2 * (q1 * q3 - q0 * q2),
    2 * (q1 * q2 - q0 * q3), q0 * q0 - q1 * q1 + q2 * q2 - q3 * q3, 2 * (q2 * q3 + q0 * q1),
    2 * (q1 * q3 + q0 * q2), 2 * (q2 * q3 - q0 * q1), q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3];
}
const mulC = (C, v) => [C[0] * v[0] + C[1] * v[1] + C[2] * v[2], C[3] * v[0] + C[4] * v[1] + C[5] * v[2], C[6] * v[0] + C[7] * v[1] + C[8] * v[2]];
const mulCT = (C, v) => [C[0] * v[0] + C[3] * v[1] + C[6] * v[2], C[1] * v[0] + C[4] * v[1] + C[7] * v[2], C[2] * v[0] + C[5] * v[1] + C[8] * v[2]];
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];

// ---- engine: thrust from throttle, airspeed and density
export function thrust(throttle, V, rho) {
  if (AC.thrustTable) return throttle * tableThrust(AC.thrustTable, V, rho);
  const sigma = rho / 1.225;
  const lapse = Math.max(0, sigma - (1 - sigma) / 7.55);   // Gagg-Ferrar power lapse
  const P = throttle * ENGINE.P_shaft * lapse;
  return Math.min(throttle * ENGINE.T_static * sigma, ENGINE.eta_prop * P / Math.max(V, 1));
}

// Full-throttle thrust of a design, bilinear in airspeed and density (Wingwright's blade-element propeller).
function tableThrust(t, V, rho) {
  const at = (xs, x) => {                       // xs ascending; clamped
    let i = 0; while (i < xs.length - 2 && x > xs[i + 1]) i++;
    return [i, Math.min(1, Math.max(0, (x - xs[i]) / (xs[i + 1] - xs[i])))];
  };
  const [i, f] = at(t.rho, rho), [j, g] = at(t.V, V);
  const row = k => t.T[k][j] * (1 - g) + t.T[k][j + 1] * g;
  return row(i) * (1 - f) + row(i + 1) * f;
}

// Stall of a design (the Navion model is linear and has none). Below alphaStall nothing changes. Above it
// the attached-flow lift stops growing and is blended over 8 deg into flat-plate lift and drag, and roll
// damping fades. The stall ANGLE follows from Wingwright's trimmed CL,max; the post-stall shape is ASSUMED.
const STALL_BLEND = 8 * Math.PI / 180, CL_PLATE = 1.1, CD_PLATE = 1.6;
function stallBlend(ac, alpha) {
  if (ac.alphaStall === undefined) return 0;
  const over = alpha > 0 ? alpha - ac.alphaStall : -alpha + ac.alphaStallNeg;
  const t = Math.min(1, Math.max(0, over / STALL_BLEND));
  return t * t * (3 - 2 * t);
}

// ---- aerodynamics, as AircraftModel.aero. ctrl: {de, da, dr, thrust} (rad, N). wind: NED [m/s]
export function aero(x, ctrl, adot, env) {
  const ac = AC;
  let u = x[3], v = x[4], w = x[5];
  if (env && env.wind) {
    const wb = mulC(dcm(x), env.wind);
    u -= wb[0]; v -= wb[1]; w -= wb[2];
  }
  const [p, q, r] = [x[6], x[7], x[8]];
  const V = Math.sqrt(u * u + v * v + w * w);
  const rho = env && env.rho !== undefined ? env.rho : isa(-x[2]).rho;
  const qbar = 0.5 * rho * V * V;
  const Vr = Math.max(V, 5);                      // hat-rate normaliser (only differs while taxiing slowly)
  const alpha = Math.atan2(w, u);
  const beta = V > 1e-9 ? Math.asin(Math.max(-1, Math.min(1, v / V))) : 0;
  const ph = p * ac.b / (2 * Vr), qh = q * ac.c / (2 * Vr), rh = r * ac.b / (2 * Vr), adh = adot * ac.c / (2 * Vr);
  const { de, da, dr } = ctrl;
  const st = stallBlend(ac, alpha);
  const al = ac.alphaStall === undefined ? alpha : Math.min(ac.alphaStall, Math.max(ac.alphaStallNeg, alpha));
  let CL = ac.CL0 + ac.CLa * al + ac.CLq * qh + ac.CLadot * adh + ac.CLde * de;
  let CD = ac.CDp + ac.K * CL * CL;
  if (st > 0) {
    CL = (1 - st) * CL + st * CL_PLATE * Math.sin(2 * alpha);
    CD = (1 - st) * CD + st * (ac.CDp + CD_PLATE * Math.sin(alpha) ** 2);
  }
  const Cm = ac.Cm0 + ac.Cma * alpha + ac.Cmq * qh + ac.Cmadot * adh + ac.Cmde * de;
  const CY = ac.CYb * beta + ac.CYp * ph + ac.CYr * rh + ac.CYdr * dr;
  const Cl = ac.Clb * beta + ac.Clp * (1 - 0.8 * st) * ph + ac.Clr * rh + ac.Clda * da + ac.Cldr * dr;
  const Cn = ac.Cnb * beta + ac.Cnp * ph + ac.Cnr * rh + ac.Cnda * da + ac.Cndr * dr;
  const qS = qbar * ac.S;
  const L = qS * CL, D = qS * CD, Y = qS * CY;
  const ca = Math.cos(alpha), sa = Math.sin(alpha);
  const T = ctrl.thrust;
  return {
    F: [-D * ca + L * sa + T, Y, -D * sa - L * ca],
    M: [qS * ac.b * Cl, qS * ac.c * Cm, qS * ac.b * Cn],
    diag: { V, alpha, beta, qbar, CL, CD, rho, T },
  };
}

// ---- landing gear: spring-damper struts with Coulomb-like (tanh-smoothed) tyre friction.
// env.ground(N, E) -> terrain height [m] (up). Returns body force/moment and contact info.
export function gearForces(x, ctrl, env) {
  const F = [0, 0, 0], M = [0, 0, 0];
  const contacts = [];
  if (!env || !env.ground || env.gearUp) return { F, M, contacts };
  const C = dcm(x);
  const vel = [x[3], x[4], x[5]], om = [x[6], x[7], x[8]];
  const fwd = mulCT(C, [1, 0, 0]);                       // body x in NED
  const hdg = Math.atan2(fwd[1], fwd[0]);
  for (const g of GEAR.points) {
    const pn = mulCT(C, g.r);
    const N = x[0] + pn[0], E = x[1] + pn[1], h = -(x[2] + pn[2]);
    const pen = env.ground(N, E) - h;
    if (pen <= 0) continue;
    const vb = [vel[0] + om[1] * g.r[2] - om[2] * g.r[1], vel[1] + om[2] * g.r[0] - om[0] * g.r[2], vel[2] + om[0] * g.r[1] - om[1] * g.r[0]];
    const vn = mulCT(C, vb);                                // point velocity, NED
    const vUp = -vn[2];
    const Fn = Math.max(0, g.k * pen - g.c * vUp);
    const steer = g.steer ? -ctrl.dr / (LIMITS.dr * Math.PI / 180) * GEAR.steer_max : 0;
    const wh = hdg + steer;
    const ex = [Math.cos(wh), Math.sin(wh)], ey = [-Math.sin(wh), Math.cos(wh)];
    const vl = vn[0] * ex[0] + vn[1] * ex[1], vs = vn[0] * ey[0] + vn[1] * ey[1];
    const mu_l = GEAR.mu_roll + (g.brake ? GEAR.mu_brake * (ctrl.brake || 0) : 0);
    let fN, slip = false;
    const anchor = ctrl.park && g.brake && env.anchors ? env.anchors[g.name] : null;
    if (anchor) {
      // parked: static friction as a tyre spring-damper to the anchor point, capped at the braking limit
      let fx = -GEAR.k_tyre * (N - anchor[0]) - GEAR.c_tyre * vn[0], fy = -GEAR.k_tyre * (E - anchor[1]) - GEAR.c_tyre * vn[1];
      const cap = (GEAR.mu_roll + GEAR.mu_brake) * Fn, mag = Math.hypot(fx, fy);
      if (mag > cap) { fx *= cap / mag; fy *= cap / mag; slip = true; }
      fN = [fx, fy, -Fn];
    } else {
      const Fl = -mu_l * Fn * Math.tanh(vl / 0.3);
      const Fs = -GEAR.mu_side * Fn * Math.tanh(vs / 0.15);
      fN = [Fl * ex[0] + Fs * ey[0], Fl * ex[1] + Fs * ey[1], -Fn];
    }
    const fb = mulC(C, fN);
    const mb = cross(g.r, fb);
    for (let i = 0; i < 3; i++) { F[i] += fb[i]; M[i] += mb[i]; }
    contacts.push({ name: g.name, Fn, pen, vUp, N, E, slip });
  }
  return { F, M, contacts };
}

function rigidBody(x, F, M) {
  const ac = AC;
  const C = dcm(x);
  const g = [C[2] * G0, C[5] * G0, C[8] * G0];
  const vel = [x[3], x[4], x[5]], om = [x[6], x[7], x[8]];
  const ovel = cross(om, vel);
  const vd = [F[0] / ac.m + g[0] - ovel[0], F[1] / ac.m + g[1] - ovel[1], F[2] / ac.m + g[2] - ovel[2]];
  // I = [[Ix,0,-Ixz],[0,Iy,0],[-Ixz,0,Iz]]
  const Iom = [ac.Ix * om[0] - ac.Ixz * om[2], ac.Iy * om[1], -ac.Ixz * om[0] + ac.Iz * om[2]];
  const gyro = cross(om, Iom);
  const m = [M[0] - gyro[0], M[1] - gyro[1], M[2] - gyro[2]];
  const det = ac.Ix * ac.Iz - ac.Ixz * ac.Ixz;
  const od = [(ac.Iz * m[0] + ac.Ixz * m[2]) / det, m[1] / ac.Iy, (ac.Ixz * m[0] + ac.Ix * m[2]) / det];
  const [p, q, r] = om;
  const [q0, q1, q2, q3] = [x[9], x[10], x[11], x[12]];
  const k = 1.0 * (1 - (q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3));
  const qd = [0.5 * (-p * q1 - q * q2 - r * q3) + k * q0, 0.5 * (p * q0 + r * q2 - q * q3) + k * q1,
    0.5 * (q * q0 - r * q1 + p * q3) + k * q2, 0.5 * (r * q0 + q * q1 - p * q2) + k * q3];
  const pd = mulCT(C, vel);
  return [pd[0], pd[1], pd[2], vd[0], vd[1], vd[2], od[0], od[1], od[2], qd[0], qd[1], qd[2], qd[3]];
}

// Full state derivative, as AircraftModel.derivative (two-pass alpha-dot), plus gear forces.
export function derivative(x, ctrl, env) {
  const ext = gearForces(x, ctrl, env);
  let u = x[3], w = x[5];
  // Air-relative velocity v_air = v - w_b with w_b = C w_ned. For a steady wind, w_b changes
  // only because the body rotates: d(w_b)/dt = -omega x w_b, so v_air_dot = v_dot + omega x w_b.
  // alpha_dot is formed from the air-relative u_dot, w_dot (no change when there is no wind).
  let owb = null;
  if (env && env.wind) {
    const wb = mulC(dcm(x), env.wind); u -= wb[0]; w -= wb[2];
    owb = cross([x[6], x[7], x[8]], wb);
    if (env.windRate) {                       // unsteady wind: d(w_b)/dt = -omega x w_b + C dW/dt
      const wr = mulC(dcm(x), env.windRate); owb = [owb[0] - wr[0], owb[1] - wr[1], owb[2] - wr[2]];
    }
  }
  let adot = 0;
  for (let i = 0; i < 20; i++) {
    const a = aero(x, ctrl, adot, env);
    const F = [a.F[0] + ext.F[0], a.F[1] + ext.F[1], a.F[2] + ext.F[2]];
    const xd = rigidBody(x, F, a.M);
    const ud = owb ? xd[3] + owb[0] : xd[3], wd = owb ? xd[5] + owb[2] : xd[5];
    const nw = (u * wd - w * ud) / Math.max(u * u + w * w, 25);
    const done = Math.abs(nw - adot) < 1e-12 || AC.CLadot === 0;
    adot = nw;
    if (done) break;
  }
  const a = aero(x, ctrl, adot, env);
  const F = [a.F[0] + ext.F[0], a.F[1] + ext.F[1], a.F[2] + ext.F[2]];
  const M = [a.M[0] + ext.M[0], a.M[1] + ext.M[1], a.M[2] + ext.M[2]];
  return rigidBody(x, F, M);
}

// Classical 4th-order Runge-Kutta step
export function rk4(x, ctrl, env, dt) {
  const add = (a, b, s) => a.map((v, i) => v + s * b[i]);
  const k1 = derivative(x, ctrl, env);
  const k2 = derivative(add(x, k1, dt / 2), ctrl, env);
  const k3 = derivative(add(x, k2, dt / 2), ctrl, env);
  const k4 = derivative(add(x, k3, dt), ctrl, env);
  return x.map((v, i) => v + dt / 6 * (k1[i] + 2 * k2[i] + 2 * k3[i] + k4[i]));
}

// RK4 step with the wind linear in time over the step (turbulence, gusts, shear), as
// sixdof/autopilot.rk4_wind: wind W0 + c dt rate at each stage, constant rate.
export function rk4Wind(x, ctrl, env, dt, W0, rate) {
  const add = (a, b, s) => a.map((v, i) => v + s * b[i]);
  const E = c => ({ ...env, wind: W0.map((v, i) => v + c * dt * rate[i]), windRate: rate });
  const k1 = derivative(x, ctrl, E(0));
  const k2 = derivative(add(x, k1, dt / 2), ctrl, E(0.5));
  const k3 = derivative(add(x, k2, dt / 2), ctrl, E(0.5));
  const k4 = derivative(add(x, k3, dt), ctrl, E(1));
  return x.map((v, i) => v + dt / 6 * (k1[i] + 2 * k2[i] + 2 * k3[i] + k4[i]));
}

// Steady level-flight trim at speed V and altitude h (solves alpha, elevator, thrust by Newton
// iteration on u_dot = w_dot = q_dot = 0), as sixdof/analysis.trim_level.
export function trimLevel(V, h, heading = 0) {
  let al = 0.02, de = 0, T = 1500;
  const mk = (al, de, T) => {
    const x = [0, 0, -h, V * Math.cos(al), 0, V * Math.sin(al), 0, 0, 0, ...quatFromEuler(0, al, heading)];
    return { x, ctrl: { de, da: 0, dr: 0, thrust: T } };
  };
  const res = (s) => { const d = derivative(s.x, s.ctrl, null); return [d[3], d[5], d[7]]; };
  for (let it = 0; it < 50; it++) {
    const r0 = res(mk(al, de, T));
    if (Math.hypot(...r0) < 1e-11) break;
    const J = [];
    const steps = [1e-6, 1e-6, 1e-3];
    for (let j = 0; j < 3; j++) {
      const p = [al, de, T]; p[j] += steps[j];
      const r1 = res(mk(...p));
      J.push(r1.map((v, i) => (v - r0[i]) / steps[j]));
    }
    // solve J^T-columns system: sum_j J[j][i] d_j = -r0[i]
    const A = [[J[0][0], J[1][0], J[2][0]], [J[0][1], J[1][1], J[2][1]], [J[0][2], J[1][2], J[2][2]]];
    const d = solve3(A, r0.map(v => -v));
    al += d[0]; de += d[1]; T += d[2];
  }
  const s = mk(al, de, T);
  return { x: s.x, ctrl: s.ctrl, alpha: al, de, thrust: T };
}
function solve3(A, b) {
  const det = (m) => m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
  const D = det(A);
  return [0, 1, 2].map(j => det(A.map((row, i) => row.map((v, k) => (k === j ? b[i] : v)))) / D);
}
