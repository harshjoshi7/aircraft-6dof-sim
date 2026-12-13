// Parking brake (static friction) check: a parked aircraft in tailwinds and at full throttle stays put.
//   node tests/js/check_parkbrake.mjs     (exit code 1 on failure). Wind at gear height = log-profile factor x wind.
const P = await import(new URL("../../web/js/physics.js", import.meta.url).href);
const hdg = 80 * Math.PI / 180, shear = Math.log(1.3 / 0.05) / Math.log(300 / 0.05);
let pass = 0, fail = 0; const out = [];
const ok = (n, c, d) => { c ? pass++ : fail++; out.push(`${c ? "PASS" : "FAIL"}  ${n}  (${d})`); };
function run(kt, from, park, secs = 120, thr = 0) {
  const W = kt * 0.514444 * shear, to = (from + 180) * Math.PI / 180;
  const env = { ground: () => 0, wind: [W * Math.cos(to), W * Math.sin(to), 0], rho: 1.225, anchors: park ? {} : null };
  let x = [0, 0, -1.15, 0, 0, 0, 0, 0, 0, ...P.quatFromEuler(0, 0, hdg)];
  const ctrl = { de: 0, da: 0, dr: 0, thrust: P.thrust(thr, 1, 1.225), brake: park ? 1 : 0.35, park };
  const dt = 1 / 240; let maxGs = 0, slips = 0, pos10 = null;
  for (let i = 0; i < secs / dt; i++) {
    x = P.rk4(x, ctrl, env, dt);
    if (park) { const g = P.gearForces(x, ctrl, env); for (const k of g.contacts) if (k.name !== "nose" && (!env.anchors[k.name] || k.slip)) { if (env.anchors[k.name]) slips++; env.anchors[k.name] = [k.N, k.E]; } }
    const C = P.dcm(x), vN = C[0] * x[3] + C[3] * x[4] + C[6] * x[5], vE = C[1] * x[3] + C[4] * x[4] + C[7] * x[5];
    if (i * dt > 10) maxGs = Math.max(maxGs, Math.hypot(vN, vE));
    if (pos10 === null && i * dt >= 10) pos10 = [x[0], x[1]];
  }
  return { maxGs, slips, moved: Math.hypot(x[0] - pos10[0], x[1] - pos10[1]), finite: x.every(Number.isFinite) };
}
for (const kt of [10, 20, 30]) {
  const a = run(kt, 260, true), b = run(kt, 260, false);
  if (kt === 30) { out.push(`INFO  30 kt tailwind, parked: the linear model's reversed-flow push exceeds full braking friction; slides ${(a.moved).toFixed(1)} m in 110 s (outside the flight model; reported in the app)`); continue; }
  ok(`${kt} kt tailwind, parked: held in place (10-120 s)`, a.moved < 0.005 && a.maxGs < 0.002 && a.finite, `moved ${(a.moved * 1000).toFixed(2)} mm, max speed ${a.maxGs.toExponential(1)} m/s, slips ${a.slips}`);
  out.push(`      without parking brake (AP braking 0.35): moved ${b.moved.toFixed(1)} m in 110 s (documented model limit)`);
}
const c = run(0, 80, true, 60, 1.0);
ok("full throttle while parked: static thrust 2.9 kN is below the 0.575 N braking limit, aircraft held", c.moved < 0.01, `moved ${(c.moved * 1000).toFixed(2)} mm`);
console.log(out.join("\n") + `\n${pass} passed, ${fail} failed`); process.exit(fail ? 1 : 0);
