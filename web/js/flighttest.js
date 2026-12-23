// Flight-test card for a Wingwright design: measures performance while the user flies and puts it next
// to Wingwright's prediction. Both use the same aerodynamic data, so agreement shows that the design
// flies as calculated, not that the calculation is right about a real aircraft.
// No DOM: used by main.js and tested in Node (tests/js/check_design.mjs).
const G0 = 9.80665, D2R = Math.PI / 180, WINDOW = 10;   // s

/** Linear interpolation in altitude; null where Wingwright found no level flight. */
export function predicted(p, key, h) {
  let i = 0; while (i < p.h.length - 2 && h > p.h[i + 1]) i++;
  const a = p[key][i], b = p[key][i + 1], f = Math.min(1, Math.max(0, (h - p.h[i]) / (p.h[i + 1] - p.h[i])));
  return a === null || b === null ? null : a + f * (b - a);
}

export class FlightTest {
  constructor(predict) { this.p = predict; this.done = {}; this.restart(); }
  restart() { this.win = []; this.roll = null; this.wasStalled = false; this.air = 0; }   // new flight, results kept
  /** One 20 Hz sample: {t, V, h, rho, phi, alpha, alphaStall, nz, throttle, wheels, N, E, groundSpeed}. */
  sample(s) {
    const e = V => V * Math.sqrt(s.rho / 1.225);
    // take-off roll: from rest to the last wheel leaving the ground, counted once airborne for 1 s
    if (s.wheels) {
      if (s.groundSpeed < 1) this.roll = { N: s.N, E: s.E, h: s.h, end: null };
      else if (this.roll) this.roll.end = Math.hypot(s.N - this.roll.N, s.E - this.roll.E);
      this.air = 0; this.win = [];
      return;
    }
    this.air += 0.05;
    if (this.roll && this.roll.end && this.air >= 1) { this.done.toRoll = { got: this.roll.end, ref: predicted(this.p, "toRoll", this.roll.h) }; this.roll = null; }
    // stall: speed at which the wing reaches its stall angle, corrected to 1 g
    const stalled = s.alpha >= s.alphaStall;
    if (stalled && !this.wasStalled && s.nz > 0.7 && s.nz < 1.4 && this.air > 3) this.done.stall = { got: e(s.V) / Math.sqrt(s.nz), ref: this.p.vsEAS };
    this.wasStalled = stalled;
    // steady full-throttle window: climb from the energy height (height + V^2/2g), top speed when level
    if (s.throttle < 0.98 || Math.abs(s.phi) > 15 * D2R || stalled) { this.win = []; return; }
    this.win.push(s);
    while (s.t - this.win[0].t > WINDOW + 1e-6) this.win.shift();
    const a = this.win[0], T = s.t - a.t;
    if (T < WINDOW - 0.06) return;
    const h = (a.h + s.h) / 2, ps = (s.h - a.h + (s.V * s.V - a.V * a.V) / (2 * G0)) / T;
    const best = (key, got, ref) => { const o = this.done[key]; if (ref !== null && (!o || got / ref > o.got / o.ref)) this.done[key] = { got, ref, h }; };
    const roc = predicted(this.p, "roc", h);
    if (roc !== null && roc > 0 && s.h - a.h > 0) best("climb", ps, roc);
    if (Math.abs(s.h - a.h) < 5 && Math.abs(s.V - a.V) < 0.2) best("vmax", (s.V + a.V) / 2, predicted(this.p, "vmax", h));
  }
}
