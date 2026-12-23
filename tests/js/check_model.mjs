// Checks the browser flight model (web/js/physics.js) against the validated Python model.
//   node tests/js/check_model.mjs        (exit code 1 on any failure)
// Writes results/js_port_check.md, or the path given as an argument.
import fs from "node:fs";
import { NAVION, trimLevel, rk4, rk4Wind, quatFromEuler, eulerFromQuat, aero, gearForces, GEAR, thrust, isa, G0, dcm as dcmOf } from "../../web/js/physics.js";

const D2R = Math.PI / 180;
const rows = [];
let fails = 0;
function check(name, got, ref, tol, unit = "", note = "") {
  const err = Math.abs(got - ref);
  const ok = err <= tol;
  if (!ok) fails++;
  rows.push(`| ${name} | ${got.toPrecision(8)} | ${ref.toPrecision(8)} | ${err.toExponential(2)} ${unit} | ${tol} | ${ok ? "PASS" : "FAIL"} | ${note} |`);
}

// 1. trim at the Python reference condition (sea level, CL = CL0)
const sim = JSON.parse(fs.readFileSync("web/data.js", "utf8").replace(/^[^=]*=\s*/s, "").replace(/;\s*$/, ""));
const V = sim.trim.V;
const tr = trimLevel(V, 0);
check("Trim thrust [N]", tr.thrust, sim.trim.thrust_N, 1e-6, "N", "Python trim_level");
check("Trim alpha [deg]", tr.alpha / D2R, sim.trim.alpha_deg, 1e-8, "deg");
check("Trim elevator [deg]", tr.de / D2R, sim.trim.de_deg, 1e-8, "deg");

// 2. scenario time histories vs Python (DOP853, rtol 1e-9) CSV output
const pulse = (t, t0, t1, a) => (t >= t0 - 1e-12 && t < t1 - 1e-12 ? a : 0);
const SC = {
  elevator_doublet: { tEnd: 90, c: t => ({ de: pulse(t, 0.5, 1.5, -2 * D2R) + pulse(t, 1.5, 2.5, 2 * D2R) }) },
  aileron_pulse: { tEnd: 60, c: t => ({ da: pulse(t, 0.5, 2.0, 5 * D2R) }) },
  rudder_doublet: { tEnd: 20, c: t => ({ dr: pulse(t, 0.5, 1.5, 5 * D2R) + pulse(t, 1.5, 2.5, -5 * D2R) }) },
  bank_60_release: { tEnd: 120, c: () => ({}), bank: 60 * D2R },
};
function readCsv(p) {
  const L = fs.readFileSync(p, "utf8").trim().split(/\r?\n/);
  const h = L[0].split(",");
  return L.slice(1).map(l => Object.fromEntries(l.split(",").map((v, i) => [h[i], +v])));
}
function fly(key, dt) {
  const sc = SC[key];
  let x = tr.x.slice();
  if (sc.bank) x.splice(9, 4, ...quatFromEuler(sc.bank, tr.alpha, 0));
  const out = [{ t: 0, x: x.slice() }];
  const n = Math.round(sc.tEnd / dt);
  for (let i = 0; i < n; i++) {
    const t = i * dt;
    const c = { ...tr.ctrl, ...Object.fromEntries(Object.entries(sc.c(t)).map(([k, v]) => [k, tr.ctrl[k] + v])) };
    // controls are piecewise constant; steps are aligned with every pulse edge
    x = rk4(x, c, null, dt);
    out.push({ t: (i + 1) * dt, x: x.slice() });
  }
  return out;
}

for (const [dt, label] of [[0.005, "dt 5 ms"], [1 / 240, "dt 1/240 s (real-time step)"]]) {
  for (const key of Object.keys(SC)) {
    const py = readCsv(`results/${key}.csv`);
    const js = fly(key, dt);
    const stride = 0.05 / dt;
    let eAng = 0, eV = 0, eh = 0, eP = 0;
    let psiPrev = 0, unwrap = 0;
    for (let i = 0; i < py.length; i++) {
      const j = Math.round(i * stride);
      if (j >= js.length) break;
      const x = js[j].x;
      const [phi, th, psi0] = eulerFromQuat(x);
      let psi = psi0 / D2R + unwrap;
      if (psi - psiPrev > 180) { unwrap -= 360; psi -= 360; } else if (psi - psiPrev < -180) { unwrap += 360; psi += 360; }
      psiPrev = psi;
      const r = py[i];
      eAng = Math.max(eAng, Math.abs(phi / D2R - r.phi), Math.abs(th / D2R - r.theta), Math.abs(psi - r.psi));
      eV = Math.max(eV, Math.abs(Math.hypot(x[3], x[4], x[5]) - r.V));
      eh = Math.max(eh, Math.abs(-x[2] - r.h));
      eP = Math.max(eP, Math.hypot(x[0] - r.N, x[1] - r.E));
    }
    const tight = dt === 0.005;
    check(`${key} (${label}): max attitude error`, eAng, 0, tight ? 1e-4 : 1e-2, "deg", "phi, theta, psi vs Python CSV");
    check(`${key} (${label}): max airspeed error`, eV, 0, tight ? 1e-5 : 1e-3, "m/s");
    check(`${key} (${label}): max height error`, eh, 0, tight ? 1e-3 : 5e-2, "m");
    check(`${key} (${label}): max horizontal position error`, eP, 0, tight ? 1e-2 : 0.5, "m");
  }
}

// 2b. steady uniform wind (Galilean invariance): attitude and air-relative velocity must not
// depend on a steady wind. Needs alpha_dot from the air-relative accelerations
// (v_air_dot = v_dot + omega x w_b); with inertial accelerations the Cm_alpha_dot moment differs.
{
  const wind = [-12, 9, 0];                                       // NED air velocity [m/s]
  const runW = (useWind, n) => {
    let x = tr.x.slice(); x.splice(9, 4, ...quatFromEuler(60 * D2R, tr.alpha, 0));
    if (useWind) { const cb = dcmOf(x); for (let i = 0; i < 3; i++) x[3 + i] += cb[3 * i] * wind[0] + cb[3 * i + 1] * wind[1] + cb[3 * i + 2] * wind[2]; }
    const env = useWind ? { wind } : null;
    const hist = [];
    for (let i = 0; i < n; i++) { x = rk4(x, tr.ctrl, env, 1 / 240); hist.push(x.slice()); }
    return hist;
  };
  const n = 240 * 60, a0 = runW(false, n), a1 = runW(true, n);
  let eAng = 0, eVa = 0;
  for (let i = 0; i < n; i++) {
    const e0 = eulerFromQuat(a0[i]), e1 = eulerFromQuat(a1[i]);
    for (let k = 0; k < 3; k++) { let d = Math.abs(e0[k] - e1[k]) / D2R; if (d > 180) d = 360 - d; eAng = Math.max(eAng, d); }
    const cb = dcmOf(a1[i]);
    const va = [0, 1, 2].map(k => a1[i][3 + k] - (cb[3 * k] * wind[0] + cb[3 * k + 1] * wind[1] + cb[3 * k + 2] * wind[2]));
    eVa = Math.max(eVa, Math.hypot(va[0] - a0[i][3], va[1] - a0[i][4], va[2] - a0[i][5]));
  }
  check("Steady 15 m/s wind, 60 deg bank release, 60 s: attitude vs still air", eAng, 0, 1e-6, "deg", "Galilean invariance");
  check("Steady 15 m/s wind, 60 deg bank release, 60 s: air-relative velocity vs still air", eVa, 0, 1e-6, "m/s", "Galilean invariance");
}

// 2c. closed-loop parity: the autopilot heading + altitude capture flown with web/js/autopilot.js
// and the browser physics, against sixdof/autopilot.py (results/autopilot_hdg_alt.csv, written by
// run_scenarios.py). Same structure in both: measure, AP update, engine thrust, RK4 at 1/240 s.
{
  const AP = await import("../../web/js/autopilot.js");
  const dt = 1 / 240, n = Math.round(120 / dt);
  let x = tr.x.slice();
  const ap = new AP.Autopilot();
  ap.engage(AP.measure(x), tr.ctrl.de, tr.thrust / thrust(1, V, isa(0).rho));
  const js = [];
  for (let i = 0; i <= n; i++) {
    const m = AP.measure(x);
    if (i === 240) { ap.setHdg(m.psi + 30 * D2R); ap.setAlt(m, m.h + 50); ap.setSpd(V); }
    const cmd = ap.update(m, dt, false);
    const c = { de: cmd.de, da: cmd.da, dr: cmd.dr, thrust: thrust(cmd.throttle, m.V, isa(-x[2]).rho) };
    if (i % 12 === 0) js.push({ x: x.slice(), c });
    if (i === n) break;
    x = rk4(x, c, null, dt);
  }
  const py = readCsv("results/autopilot_hdg_alt.csv");
  let eAng = 0, eV = 0, eh = 0, eP = 0, eC = 0;
  for (let i = 0; i < py.length && i < js.length; i++) {
    const { x: xs, c } = js[i], r = py[i];
    const [phi, th, psi] = eulerFromQuat(xs);
    eAng = Math.max(eAng, Math.abs(phi / D2R - r.phi), Math.abs(th / D2R - r.theta), Math.abs(psi / D2R - r.psi));
    eV = Math.max(eV, Math.abs(aero(xs, c, 0, null).diag.V - r.V));
    eh = Math.max(eh, Math.abs(-xs[2] - r.h));
    eP = Math.max(eP, Math.hypot(xs[0] - r.N, xs[1] - r.E));
    eC = Math.max(eC, Math.abs(c.de / D2R - r.de), Math.abs(c.da / D2R - r.da), Math.abs(c.dr / D2R - r.dr));
  }
  check("Autopilot HDG +30 / ALT +50 (closed loop, 1/240 s): samples compared", Math.min(py.length, js.length), 2401, 0, "", "120 s at 20 Hz");
  check("Autopilot HDG/ALT: max attitude error", eAng, 0, 1e-6, "deg", "web/js/autopilot.js vs sixdof/autopilot.py");
  check("Autopilot HDG/ALT: max airspeed error", eV, 0, 1e-7, "m/s");
  check("Autopilot HDG/ALT: max height error", eh, 0, 1e-6, "m");
  check("Autopilot HDG/ALT: max horizontal position error", eP, 0, 1e-5, "m");
  check("Autopilot HDG/ALT: max surface command error", eC, 0, 1e-6, "deg", "de, da, dr");
}

// 2d. closed-loop parity on the crosswind ILS approach (LOC/GS, flare, decrab, autothrottle,
// steady 10 kt crosswind), to main-wheel contact; results/ils_crosswind_autoland.csv.
{
  const AP = await import("../../web/js/autopilot.js");
  const dt = 1 / 240, rho = isa(0).rho, Vapp = 70 * 0.514444, wind = [0, -10 * 0.514444, 0];
  const d0 = 3 * 1852, tra = trimLevel(Vapp, 0);   // sea-level density, as the Python run
  let x = tra.x.slice(); x[0] = -d0; x[2] = -d0 * Math.tan(AP.GS_ANGLE);
  const C = dcmOf(x);
  for (let i = 0; i < 3; i++) x[3 + i] += C[3 * i] * wind[0] + C[3 * i + 1] * wind[1] + C[3 * i + 2] * wind[2];
  const env = { rho, wind };
  const ap = new AP.Autopilot();
  const m0 = AP.measure(x, wind, 0);
  ap.engage(m0, tra.ctrl.de, tra.thrust / thrust(1, Vapp, rho));
  ap.setApr(m0, { N: 0, E: 0, h: 0, course: 0 }, Vapp);
  const js = [];
  let td = null;
  for (let i = 0; i <= Math.round(200 / dt); i++) {
    const m = AP.measure(x, wind, 0);
    const cmd = ap.update(m, dt, false);
    const c = { de: cmd.de, da: cmd.da, dr: cmd.dr, thrust: thrust(cmd.throttle, m.V, rho) };
    if (i % 12 === 0) js.push({ x: x.slice(), c });
    if (m.hw <= 0) { td = { t: i * dt, m }; break; }
    x = rk4(x, c, env, dt);
  }
  const py = readCsv("results/ils_crosswind_autoland.csv");
  let eAng = 0, eV = 0, eh = 0, eP = 0, eC = 0;
  const h0 = -js[0].x[2];
  for (let i = 0; i < py.length && i < js.length; i++) {
    const { x: xs, c } = js[i], r = py[i];
    const [phi, th, psi] = eulerFromQuat(xs);
    eAng = Math.max(eAng, Math.abs(phi / D2R - r.phi), Math.abs(th / D2R - r.theta), Math.abs(psi / D2R - r.psi));
    eV = Math.max(eV, Math.abs(aero(xs, c, 0, env).diag.V - r.V));
    eh = Math.max(eh, Math.abs(-xs[2] - h0 - r.h));
    eP = Math.max(eP, Math.hypot(xs[0] - r.N, xs[1] - r.E));
    eC = Math.max(eC, Math.abs(c.de / D2R - r.de), Math.abs(c.da / D2R - r.da), Math.abs(c.dr / D2R - r.dr));
  }
  check("ILS crosswind autoland (closed loop, 1/240 s): samples compared", Math.min(py.length, js.length), py.length, 0, "", "3 nm final to main-wheel contact, 20 Hz");
  check("ILS autoland: samples in JS run equal Python", js.length, py.length, 0);
  check("ILS autoland: max attitude error", eAng, 0, 1e-6, "deg", "web/js/autopilot.js vs sixdof/autopilot.py");
  check("ILS autoland: max airspeed error", eV, 0, 1e-7, "m/s");
  check("ILS autoland: max height error", eh, 0, 1e-6, "m");
  check("ILS autoland: max horizontal position error", eP, 0, 1e-5, "m");
  check("ILS autoland: max surface command error", eC, 0, 1e-6, "deg", "de, da, dr");
  check("ILS autoland (JS): centreline offset at touchdown", Math.abs(td.m.E), 0, 3, "m", "requirement < 3 m");
  check("ILS autoland (JS): sink rate at touchdown", -td.m.hdot, 0, 1.5, "m/s", "requirement < 1.5 m/s");
}

// 2e. closed-loop parity with Dryden turbulence, log wind shear and a 1-cosine gust
// (web/js/turbulence.js vs sixdof/turbulence.py, same seed), 3 nm final to main-wheel contact;
// results/ils_turbulence_autoland.csv from sixdof.montecarlo.run_case.
{
  const AP = await import("../../web/js/autopilot.js");
  const T = await import("../../web/js/turbulence.js");
  const { seededRandom } = await import("../../web/js/aplogic.js");
  const meta = sim.scenarios.find(s => s.key === "ils_turbulence_autoland").meta;
  const dt = 1 / 240, rho = isa(0).rho, V = 70 * 0.514444, d0 = 3 * 1852, KT = 0.514444;
  const g = seededRandom(meta.seed + 100000);                       // as sixdof.montecarlo.disturbances
  const lateral = g() < 0.5, sgn = g() < 0.5 ? 1 : -1;
  const gust = { A: 6 * g(), d: 30 + 90 * g(), start_h: 10 + 110 * g(), dir: lateral ? [0, sgn, 0] : [0, 0, sgn] };
  const wf = new T.WindField({ W20: [0, -meta.W20_kt * KT, 0], turbW20: Math.max(meta.W20_kt, 15) * KT, seed: meta.seed, gust });
  const tra = trimLevel(V, 0);
  let x = tra.x.slice(); x[0] = -d0; x[2] = -d0 * Math.tan(AP.GS_ANGLE);
  const C0 = dcmOf(x), W0 = wf.peek(x, C0, V, -x[2]);
  for (let i = 0; i < 3; i++) x[3 + i] += C0[3 * i] * W0[0] + C0[3 * i + 1] * W0[1] + C0[3 * i + 2] * W0[2];
  const ap = new AP.Autopilot();
  const m0 = AP.measure(x, W0, 0);
  ap.engage(m0, tra.ctrl.de, tra.thrust / thrust(1, V, rho));
  ap.setApr(m0, { N: 0, E: 0, h: 0, course: 0 }, V);
  const js = [];
  let W = null, td = null;
  for (let i = 0; i <= Math.round(240 / dt); i++) {
    const Vm = AP.measure(x, W || [0, 0, 0], 0).V;
    const ws = wf.sample(x, dcmOf(x), dt, Vm, -x[2]);
    W = ws.W;
    const m = AP.measure(x, W, 0);
    const cmd = ap.update(m, dt, false);
    const c = { de: cmd.de, da: cmd.da, dr: cmd.dr, thrust: thrust(cmd.throttle, m.V, rho) };
    if (i % 12 === 0) js.push({ x: x.slice(), c, W: W.slice() });
    if (m.hw <= 0) { td = { t: i * dt, m }; break; }
    x = rk4Wind(x, c, { rho }, dt, W, ws.rate);
  }
  const py = readCsv("results/ils_turbulence_autoland.csv");
  let eAng = 0, eV = 0, eh = 0, eP = 0, eC = 0;
  const h0 = -js[0].x[2];
  for (let i = 0; i < py.length && i < js.length; i++) {
    const { x: xs, c, W: Wi } = js[i], r = py[i];
    const [phi, th, psi] = eulerFromQuat(xs);
    eAng = Math.max(eAng, Math.abs(phi / D2R - r.phi), Math.abs(th / D2R - r.theta), Math.abs(psi / D2R - r.psi));
    eV = Math.max(eV, Math.abs(aero(xs, c, 0, { rho, wind: Wi }).diag.V - r.V));
    eh = Math.max(eh, Math.abs(-xs[2] - h0 - r.h));
    eP = Math.max(eP, Math.hypot(xs[0] - r.N, xs[1] - r.E));
    eC = Math.max(eC, Math.abs(c.de / D2R - r.de), Math.abs(c.da / D2R - r.da), Math.abs(c.dr / D2R - r.dr));
  }
  const note = `W20 ${meta.W20_kt} kt, seed ${meta.seed}, Dryden + shear + 1-cosine gust`;
  check("Turbulent ILS autoland (closed loop, 1/240 s): samples in JS run equal Python", js.length, py.length, 0, "", note);
  check("Turbulent autoland: max attitude error", eAng, 0, 1e-6, "deg", "web/js/turbulence.js vs sixdof/turbulence.py");
  check("Turbulent autoland: max airspeed error", eV, 0, 1e-7, "m/s");
  check("Turbulent autoland: max height error", eh, 0, 1e-6, "m");
  check("Turbulent autoland: max horizontal position error", eP, 0, 1e-5, "m");
  check("Turbulent autoland: max surface command error", eC, 0, 1e-6, "deg", "de, da, dr");
}

// 3. landing gear statics: parked on level ground, engine off -> strut loads balance the weight
{
  const env = { ground: () => 0, rho: isa(0).rho };
  const ctrl = { de: 0, da: 0, dr: 0, thrust: 0, brake: 0 };
  let x = [0, 0, -1.10, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0];
  for (let i = 0; i < 240 * 20; i++) x = rk4(x, ctrl, env, 1 / 240);
  const g = gearForces(x, ctrl, env);
  const Fn = Object.fromEntries(g.contacts.map(c => [c.name, c.Fn]));
  const total = Fn.nose + Fn.left + Fn.right;
  check("Parked: sum of strut loads = weight [N]", total, NAVION.W, NAVION.W * 1e-4, "N", "after 20 s settling");
  // moment balance about the CG with the settled pitch angle: horizontal lever arm of each
  // contact = x cos(theta) + z sin(theta)
  const th = eulerFromQuat(x)[1];
  const arm = r => r[0] * Math.cos(th) + r[2] * Math.sin(th);
  const a_n = arm(GEAR.points[0].r), a_m = -arm(GEAR.points[1].r);
  check("Parked: nose-wheel load = W a_main/(a_nose + a_main) [N]", Fn.nose, NAVION.W * a_m / (a_n + a_m), NAVION.W * 1e-4, "N",
    `statics, settled pitch ${(th / D2R).toFixed(2)} deg`);
  check("Parked: left = right main load [N]", Fn.left, Fn.right, 1e-3, "N");
  check("Parked: residual speed [m/s]", Math.hypot(x[3], x[4], x[5]), 0, 1e-4, "m/s", "brakes off");
}

// 4. engine model: power-limited thrust and the maximum level speed it gives (information)
{
  const rho = isa(0).rho;
  check("Thrust at 50 m/s, full throttle = eta P / V [N]", thrust(1, 50, 1.225), 0.8 * 205 * 745.7 / 50, 1e-9, "N");
  check("Static thrust cap [N]", thrust(1, 0, 1.225), 2900, 1e-9, "N");
  // find V where full-throttle thrust equals level-flight drag
  let lo = 40, hi = 120;
  for (let i = 0; i < 80; i++) {
    const m = (lo + hi) / 2;
    const CL = NAVION.W / (0.5 * rho * m * m * NAVION.S);
    const D = 0.5 * rho * m * m * NAVION.S * (NAVION.CDp + NAVION.K * CL * CL);
    (thrust(1, m, rho) > D ? (lo = m) : (hi = m));
  }
  rows.push(`| Maximum level speed at sea level (information) | ${lo.toFixed(2)} m/s = ${(lo / 0.514444).toFixed(0)} kt | - | - | - | INFO | assumed engine + Nelson polar |`);
  const Vs = Math.sqrt(2 * NAVION.W / (rho * NAVION.S * (NAVION.CL0 + NAVION.CLa * 12 * D2R)));
  rows.push(`| Lift-off speed at alpha_ref = 12 deg (information) | ${Vs.toFixed(2)} m/s = ${(Vs / 0.514444).toFixed(0)} kt | - | - | - | INFO | linear CL |`);
}

const md = ["# Browser flight model vs Python model (generated by tests/js/check_model.mjs)", "",
  "| Check | Browser model | Reference | Error | Tolerance | Result | Note |", "|---|---|---|---|---|---|---|", ...rows, "",
  `**${rows.filter(r => r.includes("PASS")).length} passed, ${fails} failed.**`, ""];
fs.writeFileSync(process.argv[2] ?? "results/js_port_check.md", md.join("\n"));
console.log(md.join("\n"));
process.exit(fails ? 1 : 0);
