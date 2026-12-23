// Loads an aircraft designed in Wingwright (harshjoshi7.github.io/wingwright, js/flysim.js) from the
// page link, #design=<base64url JSON>, and turns it into the setup setAircraft() needs. The link can be
// edited by anyone, so every number is range-checked; anything missing or implausible rejects the design.
// No DOM: used by main.js and tested in Node (tests/js/check_design.mjs).
import { G0, NAVION } from "./physics.js";
import { scaledGains } from "./autopilot.js";

const D2R = Math.PI / 180;
const MAX_LINK = 20000;
const R = {                                     // accepted range of every number in the record
  m: [100, 6000], Ix: [30, 3e5], Iy: [30, 3e5], Iz: [30, 3e5], S: [2, 100], b: [3, 45], c: [0.2, 6], CLmax: [0.5, 4],
  aero: {
    CL0: [-1, 2], CLa: [1, 9], CLq: [0, 40], CLadot: [0, 20], CLde: [0, 3], CDp: [0.005, 0.3], K: [0.003, 0.5],
    Cm0: [-1, 1], Cma: [-15, 5], Cmq: [-200, 0], Cmadot: [-80, 0], Cmde: [-10, -0.02],
    CYb: [-4, 0], CYp: [-2, 2], CYr: [-2, 4], CYdr: [0, 2], Clb: [-1, 1], Clp: [-1.5, -0.05], Clr: [-1, 1.5], Clda: [-1, -0.01], Cldr: [-0.5, 0.5],
    Cnb: [-0.5, 1], Cnp: [-1, 1], Cnr: [-2, 0.1], Cnda: [-0.2, 0.2], Cndr: [-1, -0.001],
  },
  geom: {
    xNose: [0.3, 15], L: [2, 25], w: [0.4, 4], xWing: [-5, 5], taper: [0.05, 1.5], dihedral: [-15, 20], inc: [-10, 15],
    xTail: [-20, -0.5], hArea: [0.1, 30], hSpan: [0.3, 20], vArea: [0.1, 20], vHeight: [0.2, 8], propD: [0.5, 5],
  },
};
const ok = (v, [lo, hi]) => typeof v === "number" && Number.isFinite(v) && v >= lo && v <= hi;
const list = (a, n, r) => Array.isArray(a) && a.length === n && a.every(v => ok(v, r));
const listOrNull = (a, n, r) => Array.isArray(a) && a.length === n && a.every(v => v === null || ok(v, r));
const rising = a => a.every((v, i) => i === 0 || v > a[i - 1]);

/** Design record from location.hash: null when there is none; throws with a readable reason when it is bad. */
export function readDesign(hash) {
  const h = /^#design=([A-Za-z0-9_-]+)$/.exec(hash || "");
  if (!h) { if (/^#design=/.test(hash || "")) throw new Error("the link is damaged"); return null; }
  if (h[1].length > MAX_LINK) throw new Error("the link is too long");
  let d;
  try { d = JSON.parse(new TextDecoder().decode(Uint8Array.from(atob(h[1].replace(/-/g, "+").replace(/_/g, "/")), c => c.charCodeAt(0)))); }
  catch { throw new Error("the link is damaged or incomplete"); }
  check(d);
  return d;
}

export function check(d) {
  const bad = n => { throw new Error(`${n} is missing or outside the range the simulator accepts`); };
  if (!d || d.v !== 1) throw new Error("it was made by a different version of Wingwright");
  for (const [k, r] of Object.entries(R)) {
    if (Array.isArray(r)) { if (!ok(d[k], r)) bad(k); } else for (const [n, q] of Object.entries(r)) if (!d[k] || !ok(d[k][n], q)) bad(`${k}.${n}`);
  }
  const t = d.thrust, g = d.gear, p = d.predict;
  if (!t || !Array.isArray(t.h) || !Array.isArray(t.V) || t.h.length < 2 || t.V.length < 2 || t.h.length > 20 || t.V.length > 60) bad("thrust");
  if (!list(t.h, t.h.length, [-500, 12000]) || !rising(t.h) || !list(t.V, t.V.length, [0, 200]) || !rising(t.V)) bad("thrust");
  if (!Array.isArray(t.T) || t.T.length !== t.h.length || !t.T.every(row => list(row, t.V.length, [-1e5, 1e5]))) bad("thrust");
  if (!g || !list(g.nose, 2, [-5, 12]) || !list(g.main, 3, [-5, 8]) || g.nose[0] < 0.2 || g.main[0] > -0.1 || g.main[1] < 0.3 || g.nose[1] < 0.3 || g.main[2] < 0.3) bad("gear");
  if (!p || !Array.isArray(p.h) || p.h.length < 2 || !list(p.h, p.h.length, [-500, 12000]) || !rising(p.h)) bad("predict");
  if (!listOrNull(p.roc, p.h.length, [-50, 50]) || !listOrNull(p.vy, p.h.length, [5, 200]) || !listOrNull(p.vmax, p.h.length, [5, 200]) || !listOrNull(p.toRoll, p.h.length, [1, 1e5])) bad("predict");
  if (!ok(p.vsEAS, [5, 100]) || !ok(p.vLof, [5, 120])) bad("predict");
}

const densityISA = h => 1.225 * Math.pow(1 - 0.0065 * h / 288.15, G0 / (287.05287 * 0.0065) - 1);

/** Everything the simulator needs to fly the record. */
export function setupDesign(d) {
  const a = d.aero, g = d.geom;
  const ac = { ...a, m: d.m, W: d.m * G0, S: d.S, b: d.b, c: d.c, Ix: d.Ix, Iy: d.Iy, Iz: d.Iz, Ixz: 0, CLmax: d.CLmax };
  // Stall angle: where the lift with the elevator that trims it reaches Wingwright's trimmed CL,max, so the
  // 1 g stall speed is Wingwright's. Inverted stall at -0.8 CL,max (assumed).
  const slope = a.CLa - a.CLde * a.Cma / a.Cmde;
  ac.alphaStall = (d.CLmax - a.CL0 + a.CLde * a.Cm0 / a.Cmde) / slope;
  ac.alphaStallNeg = (-0.8 * d.CLmax - a.CL0) / a.CLa;
  if (!(ac.alphaStall > 2 * D2R && ac.alphaStall < 40 * D2R)) throw new Error("its stall angle is not plausible");
  // thrust table on ascending density
  const order = d.thrust.h.map((_, i) => i).reverse();
  ac.thrustTable = { rho: order.map(i => densityISA(d.thrust.h[i])), V: d.thrust.V, T: order.map(i => d.thrust.T[i]) };
  const at36 = d.thrust.V.reduce((k, v, i) => (Math.abs(v - 36) < Math.abs(d.thrust.V[k] - 36) ? i : k), 0);
  ac.Tref = Math.max(d.thrust.T[0][at36], 100);
  const ref = { ...NAVION, Tref: 2900 };        // Navion full-throttle thrust at 36 m/s (physics.js thrust())

  // struts and tyres of the Navion, scaled with weight (static deflection and damping ratio unchanged)
  const f = d.m / NAVION.m, [xn, zn] = d.gear.nose, [xm, ym, zm] = d.gear.main;
  const gear = [
    { name: "nose", r: [xn, 0, zn], k: 40e3 * f, c: 4.0e3 * f, steer: true, brake: false },
    { name: "left", r: [xm, -ym, zm], k: 70e3 * f, c: 7.0e3 * f, steer: false, brake: true },
    { name: "right", r: [xm, ym, zm], k: 70e3 * f, c: 7.0e3 * f, steer: false, brake: true },
  ];
  const zWing = (g.high ? -0.85 : 0.40) * g.w, zTip = zWing - d.b / 2 * Math.tan(g.dihedral * D2R);
  const frame = [[g.xNose, 0, 0.1], [g.xNose - g.L, 0, -0.15 * g.w], [g.xWing, -d.b / 2, zTip], [g.xWing, d.b / 2, zTip], [g.xNose - g.L, 0, -0.3 * g.w - g.vHeight]];
  const limits = { de: 28, da: 20, dr: 16 };    // deg: the Cessna 172 travel Wingwright's estimates assume
  const vs = d.predict.vsEAS;
  return {
    ac, gear, frame, limits, geom: { ...g, zWing, S: d.S, b: d.b }, name: String(d.name || "Wingwright design").slice(0, 80), predict: d.predict, retract: !!d.gear.retract,
    editUrl: "https://harshjoshi7.github.io/wingwright/" + (/^#p=[\w.%&=+-]*$/.test(d.link || "") ? d.link : ""),
    gains: scaledGains(ref, ac), lim: { de: limits.de * D2R, da: limits.da * D2R, dr: limits.dr * D2R }, mainGear: [gear[1].r, gear[2].r],
    vApp: 1.3 * vs, vRotate: d.predict.vLof,    // m/s EAS, flaps up (the simulator has no flaps)
  };
}
