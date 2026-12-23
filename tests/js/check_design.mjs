// Flies Wingwright designs headless in the browser flight model and compares with Wingwright's predictions.
//   node tests/js/check_design.mjs [design ...]     (default: all; exit code 1 on any failure)
// designs.json holds the records Wingwright writes (js/flysim.js) for its four presets and three changed
// designs; regenerate it with: node <wingwright>/tests/make_sim_designs.js > tests/js/designs.json
import fs from "node:fs";
import { NAVION, AC, GEAR, LIMITS, setAircraft, aero, gearForces, rk4, thrust, isa, trimLevel, quatFromEuler, eulerFromQuat, dcm, G0 } from "../../web/js/physics.js";
import { Autopilot, measure } from "../../web/js/autopilot.js";
import { readDesign, setupDesign, check as checkRecord } from "../../web/js/design.js";
import { FlightTest } from "../../web/js/flighttest.js";

const D2R = Math.PI / 180, DT = 1 / 240;
let pass = 0, fails = 0;
const say = (ok, name, detail = "") => { ok ? pass++ : fails++; console.log(`${ok ? "PASS" : "FAIL"}  ${name}${detail ? "  " + detail : ""}`); };
const within = (name, got, ref, tol, unit) => say(Math.abs(got - ref) <= tol * Math.abs(ref), name, `flown ${got === undefined ? "none" : got.toFixed(2)} ${unit}, Wingwright ${ref.toFixed(2)} (${((got / ref - 1) * 100).toFixed(1)} %, tolerance ${tol * 100} %)`);
const designs = JSON.parse(fs.readFileSync(new URL("./designs.json", import.meta.url), "utf8"));
const encode = d => "#design=" + Buffer.from(JSON.stringify(d)).toString("base64url");

/** Fly from state x for T s. law(m, x, t) -> {de, da, dr, throttle, brake}; stop(x, contacts, t) ends early. */
function fly(x, T, law, { env = null, ft = null, stop = null } = {}) {
  let next = 0, contacts = [];
  for (let t = 0; t < T; t += DT) {
    const wind = env && env.wind, m = measure(x, wind, env && env.ground ? env.ground(x[0], x[1]) : null, [GEAR.points[1].r, GEAR.points[2].r]);
    const u = law(m, x, t, contacts), rho = isa(-x[2]).rho, c = { brake: 0, ...u, thrust: thrust(u.throttle, m.V, rho) };
    if (env) contacts = gearForces(x, c, env).contacts;
    if (ft && t >= next - 1e-9) {
      const a = aero(x, c, 0, env); next += 0.05;
      ft.sample({ t, V: m.V, h: m.h, rho, phi: m.phi, alpha: a.diag.alpha, alphaStall: AC.alphaStall, nz: -a.F[2] / AC.W, throttle: u.throttle, wheels: contacts.length, N: x[0], E: x[1], groundSpeed: Math.hypot(m.vN, m.vE) });
    }
    x = rk4(x, c, env, DT);
    if (!x.every(Number.isFinite)) return { x, contacts, t, nan: true };
    if (stop && stop(x, contacts, t)) return { x, contacts, t };
  }
  return { x, contacts, t: T };
}
const clamp = (v, a) => Math.max(-a, Math.min(a, v));

const only = process.argv.slice(2);
for (const [key, d] of Object.entries(designs).filter(([k]) => !only.length || only.includes(k))) {
  console.log(`\n--- ${key}: ${d.name}`);
  const s = setupDesign(readDesign(encode(d)));
  setAircraft(s);
  const deMax = LIMITS.de * D2R, k = s.gains, lat = m => ({ da: clamp(k.K_phi * m.phi + k.K_p * m.p, LIMITS.da * D2R), dr: 0 });
  const flat = { ground: () => 0 };

  // take-off, flaps up, calm: full throttle, from 5 % below the lift-off speed 1.1 Vs pull 20 deg of elevator until the nose is up
  let ft = new FlightTest(s.predict);
  const g = GEAR.points[1].r[2], tr = trimLevel(1.2 * s.vApp / 1.3, 0);
  let x = [0, 0, -(g - 0.07), 0, 0, 0, 0, 0, 0, ...quatFromEuler(0, 0, 0)];
  const thTo = Math.min(AC.alphaStall * 0.9, 12 * D2R);
  let r = fly(x, 90, (m, _, t, c) => ({ ...lat(m), dr: clamp(2 * m.psi * k.K_r + k.K_r * m.r + 0.02 * m.E, 0.25), throttle: t < 1 ? 0 : 1, brake: 0,
    de: m.V < 0.95 * s.vRotate ? tr.de : c.length && m.theta < 5 * D2R ? -20 * D2R : clamp(-(k.K_th * (thTo - m.theta)) + k.K_q * m.q + tr.de, deMax) }), { env: flat, ft, stop: (x) => -x[2] > 40 });
  say(ft.done.toRoll !== undefined && !r.nan, "takes off", `at t = ${r.t.toFixed(0)} s`);
  if (ft.done.toRoll) within("take-off roll", ft.done.toRoll.got, ft.done.toRoll.ref, 0.25, "m");

  // power-off stall from 1.4 Vs at 1500 m, wings level, slowly raising the nose
  ft = new FlightTest(s.predict);
  const rho = isa(1500).rho, V0 = 1.4 * s.predict.vsEAS / Math.sqrt(rho / 1.225), t0 = trimLevel(V0, 1500);
  let maxA = 0;
  r = fly(t0.x, 60, (m, x, t) => { maxA = Math.max(maxA, Math.atan2(x[5], x[3])); return { ...lat(m), throttle: 0, de: clamp(t0.de - 0.25 * D2R * t, deMax) }; }, { ft, stop: () => ft.done.stall && maxA > AC.alphaStall + 3 * D2R });
  say(!!ft.done.stall, "elevator can stall the wing", `max alpha ${(maxA / D2R).toFixed(1)} deg, stall angle ${(AC.alphaStall / D2R).toFixed(1)} deg`);
  if (ft.done.stall) within("stall speed", ft.done.stall.got, ft.done.stall.ref, 0.04, "m/s EAS");
  // recovery: stick to trim, full throttle
  r = fly(r.x, 40, m => ({ ...lat(m), throttle: 0.7, de: t0.de }));
  say(!r.nan && Math.atan2(r.x[5], r.x[3]) < AC.alphaStall, "recovers from the stall with the stick released", `alpha ${(Math.atan2(r.x[5], r.x[3]) / D2R).toFixed(1)} deg after 40 s`);

  // climb at Vy, full throttle, from 500 m; then level at 1000 m to top speed on the scaled autopilot
  ft = new FlightTest(s.predict);
  const vy = s.predict.vy[0] / Math.sqrt(isa(500).rho / 1.225), tc = trimLevel(vy, 500);
  const roc = s.predict.roc[0];
  let th = tc.alpha + Math.asin(Math.min(0.5, roc / vy)), I = 0;
  r = fly(tc.x, 60, m => { const e = m.V - vy; I += 0.002 * e * DT; const c = th + 0.02 * e + I; return { ...lat(m), throttle: 1, de: clamp(tc.de - k.K_th * (c - m.theta) + k.K_q * m.q, deMax) }; }, { ft });
  if (ft.done.climb) within("best climb", ft.done.climb.got, ft.done.climb.ref, 0.06, "m/s"); else say(false, "climbs");
  ft = new FlightTest(s.predict);
  const ap = new Autopilot(k, s.lim), tv = trimLevel(s.predict.vmax[0] * 0.9, 1000);
  let m0 = measure(tv.x); ap.engage(m0, tv.de, 1); ap.setAlt(m0, 1000); ap.setHdg(0.35);
  r = fly(tv.x, 240, m => ap.update(m, DT), { ft });
  if (ft.done.vmax) within("level top speed", ft.done.vmax.got, ft.done.vmax.ref, 0.03, "m/s"); else say(false, "reaches a steady top speed", `V ${measure(r.x).V.toFixed(1)}, h ${(-r.x[2]).toFixed(0)}`);
  say(Math.abs(-r.x[2] - 1000) < 8 && Math.abs(measure(r.x).psi - 0.35) < 1 * D2R, "autopilot holds altitude and heading", `h ${(-r.x[2]).toFixed(1)} m, heading ${(measure(r.x).psi / D2R).toFixed(1)} deg`);

  // autoland from 3 nm, calm and with 5 m/s of crosswind
  for (const wind of [null, [0, 5, 0]]) {
    const env = { ground: () => 0, wind }, h = 5556 * Math.tan(3 * D2R) + 2, t3 = trimLevel(s.vApp, h);
    x = t3.x.slice(); x[0] = -5556;
    if (wind) { const C = dcm(x); for (let i = 0; i < 3; i++) x[3 + i] += C[3 * i + 1] * wind[1]; }
    const ap = new Autopilot(k, s.lim); m0 = measure(x, wind, 0, s.mainGear);
    ap.engage(m0, t3.de, Math.min(1, t3.thrust / thrust(1, s.vApp, isa(h).rho))); ap.setApr(m0, { N: 0, E: 0, h: 0, course: 0 }, s.vApp);
    let sink = null, Etd = null;
    r = fly(x, 300, (m, x, t, c) => ap.update(m, DT, c.some(q => q.name !== "nose")), { env, stop: (x, c) => { if (sink === null && c.length) { sink = -Math.min(...c.map(q => q.vUp)); Etd = x[1]; } return ap.vert === "ROLLOUT" && Math.hypot(x[3], x[4]) < 0.5; } });
    say(!r.nan && sink !== null && sink < 1.8 && Math.abs(Etd) < 8 && ap.vert === "ROLLOUT" && Math.abs(r.x[1]) < 12 && Math.abs(eulerFromQuat(r.x)[0]) < 5 * D2R,
      `autoland, ${wind ? "5 m/s crosswind" : "calm"}`, `sink ${sink === null ? "none" : (sink * 196.85).toFixed(0)} ft/min, ${Etd === null ? "-" : Etd.toFixed(1)} m off the centreline, stopped after ${r.t.toFixed(0)} s`);
  }
}

// the Navion comes back unchanged
setAircraft(null);
say(AC === NAVION && GEAR.points[0].r[0] === 1.9 && LIMITS.de === 25 && LIMITS.dr === 25, "Navion restored after flying a design");
// links that must be refused
const good = Object.values(designs)[0], refuses = (name, fn) => { try { fn(); say(false, name, "accepted"); } catch (e) { say(true, name, e.message); } };
say(readDesign("") === null && readDesign("#other") === null, "no design in the link: Navion");
refuses("damaged link refused", () => readDesign("#design=abc"));
refuses("non-link characters refused", () => readDesign("#design=<script>"));
refuses("impossible mass refused", () => checkRecord({ ...good, m: -5 }));
refuses("missing derivative refused", () => checkRecord({ ...good, aero: { ...good.aero, Cma: undefined } }));
refuses("broken thrust table refused", () => checkRecord({ ...good, thrust: { ...good.thrust, T: [[1]] } }));
say(setupDesign({ ...good, link: '#p=x"><img src=x onerror=1>' }).editUrl === "https://harshjoshi7.github.io/wingwright/", "unsafe edit link dropped");

console.log(`\n${pass} passed, ${fails} failed.`);
process.exit(fails ? 1 : 0);
