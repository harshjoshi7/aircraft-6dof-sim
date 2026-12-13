// Pure helpers for the autopilot user interface (no DOM, testable in Node: tests/js/check_aplogic.mjs).

// Autoland ends when the aircraft has come to rest: all three wheels in contact continuously for
// HOLD s with the ground speed (earth-relative, not airspeed: a steady wind must not hold it in
// ROLLOUT) below V. Continuous contact excludes a bounce and an airborne near-zero ground speed.
export const AUTOLAND_STOP = { V: 0.3, HOLD: 2.0 };        // m/s, s
export function stopTimer(prev, { wheels, groundSpeed, dt }) {
  const three = ["left", "right", "nose"].every(n => wheels.includes(n));
  return three && groundSpeed < AUTOLAND_STOP.V ? prev + dt : 0;
}

// Selected-target fields. `raw` is the field text; `badInput` is the browser's flag for text an
// <input type=number> could not parse (its value is then ""). Blank, non-numeric or out-of-range
// entries are rejected (null) so the previous target and mode stay; 0 is a value, not "empty".
export const AP_TARGET = { hdg: [0, 360], alt: [0, 20000], spd: [55, 140] };   // deg, ft, kt
export function parseTarget(raw, badInput, [lo, hi]) {
  const s = String(raw ?? "").trim();
  if (s === "" || badInput) return null;
  const v = Number(s);
  return Number.isFinite(v) && v >= lo && v <= hi ? v : null;
}

// Air from behind on the ground (tailwind at low ground speed). The aerodynamic model is Nelson's
// linear stability-derivative set, valid only for small angles of attack; with the air-relative
// body-x velocity negative it is evaluated near alpha = 180 deg, where it gives CL ~ 14 and
// CD ~ 18 and pushes the aircraft forward with ~2 kN (a real 20 kt tailwind gives ~0.1-0.2 kN).
// The aircraft then cannot come to rest, so this state is detected and reported instead.
// Detected when all three wheels are down, the airspeed is above V_MIN and u_air < 0 for HOLD s.
export const REVERSED_FLOW = { V_MIN: 1.0, HOLD: 2.0 };   // m/s, s
export function reversedFlowTimer(prev, { wheels, uAir, airspeed, dt }) {
  const three = ["left", "right", "nose"].every(n => wheels.includes(n));
  return three && airspeed > REVERSED_FLOW.V_MIN && uAir < 0 ? prev + dt : 0;
}

// Small seedable random source (mulberry32) so turbulence can be reproduced (URL ?seed=N).
export function seededRandom(seed) {
  let a = seed >>> 0;
  return () => {
    a = (a + 0x6D2B79F5) >>> 0;
    let t = a;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}
