// Atmospheric disturbances: Dryden turbulence (MIL-HDBK-1797, low altitude), the MIL-F-8785C
// logarithmic wind-shear profile and the 1-cosine gust. Line-by-line port of
// sixdof/turbulence.py (see its docstring for the equations); the same seed gives the same
// turbulence in both. tests/js/check_model.mjs compares a turbulent autoland with Python.
import { seededRandom } from "./aplogic.js";

const FT = 0.3048;
export const Z0 = 0.15 * FT, H20 = 20 * FT;

export function drydenScales(h, W20) {
  const hf = Math.min(Math.max(h / FT, 10), 1000), k = 0.177 + 0.000823 * hf;
  const Lu = hf / k ** 1.2 * FT, sw = 0.1 * W20, su = sw / k ** 0.4;
  return { Lu, Lv: Lu, Lw: hf * FT, su, sv: su, sw };
}
export const shearFactor = h => Math.log(Math.max(h, 2 * Z0) / Z0) / Math.log(H20 / Z0);
export const gust1cos = (s, d, A) => (s >= 0 && s <= 2 * d ? 0.5 * A * (1 - Math.cos(Math.PI * s / d)) : 0);

// sum_{k>=m} x^k / k! without cancellation at small x (as sixdof/turbulence._tail)
function tail(x, m) {
  const fact = n => { let f = 1; for (let k = 2; k <= n; k++) f *= k; return f; };
  if (x < 0.5) {
    let term = x ** m / fact(m), out = 0;
    for (let k = m; k < m + 25; k++) { out += term; term *= x / (k + 1); }
    return out;
  }
  let s = 0; for (let k = 0; k < m; k++) s += x ** k / fact(k);
  return Math.exp(x) - s;
}
// Ad and the Cholesky factor of the exact process-noise covariance (see sixdof/turbulence.py)
function secondOrderStep(T, dt) {
  const e = Math.exp(-dt / T), r = dt / T;
  const Ad = [[e * (1 + r), e * dt], [-e * dt / T ** 2, e * (1 - r)]];
  const x = 2 * dt / T, h = T / 2, ex = Math.exp(-x);
  const I0 = -h * Math.expm1(-x), I1 = h * h * ex * tail(x, 2), I2 = 2 * h ** 3 * ex * tail(x, 3), T4 = T ** 4;
  const q11 = I2 / T4, q21 = (I1 - I2 / T) / T4, q22 = (I0 - 2 * I1 / T + I2 / T ** 2) / T4;
  const l11 = Math.sqrt(Math.max(q11, 0)), l21 = l11 > 0 ? q21 / l11 : 0, l22 = Math.sqrt(Math.max(q22 - l21 * l21, 0));
  return { Ad, L: [[l11, 0], [l21, l22]] };
}

export class Dryden {
  constructor(seed = 1) {
    const rnd = seededRandom(seed);
    this.gaussian = () => Math.sqrt(-2 * Math.log(rnd() + 1e-12)) * Math.cos(2 * Math.PI * rnd());
    this.xu = 0; this.sv = [0, 0]; this.sw = [0, 0]; this.started = false;
  }
  startStationary(V, h, W20) {
    const sc = drydenScales(h, W20);
    this.xu = this.gaussian();
    for (const name of ["v", "w"]) {
      const T = sc["L" + name] / Math.max(V, 1);
      const n0 = this.gaussian(), n1 = this.gaussian();     // Python draws a (2, n) array row by row
      this["s" + name] = [Math.sqrt(1 / (4 * T)) * n0, Math.sqrt(1 / (4 * T ** 3)) * n1];
    }
    this.started = true;
  }
  output(V, h, W20) {
    if (!this.started) this.startStationary(V, h, W20);
    const sc = drydenScales(h, W20), Vc = Math.max(V, 1), out = [sc.su * this.xu];
    for (const name of ["v", "w"]) {
      const T = sc["L" + name] / Vc, s = this["s" + name];
      out.push(sc["s" + name] * Math.sqrt(T) * (s[0] + Math.sqrt(3) * T * s[1]));
    }
    return out;
  }
  step(dt, V, h, W20) {
    if (!this.started) this.startStationary(V, h, W20);
    const sc = drydenScales(h, W20), Vc = Math.max(V, 1);
    const nu = [0, 1, 2, 3, 4].map(() => this.gaussian());
    const a = Math.exp(-dt * Vc / sc.Lu);
    this.xu = a * this.xu + Math.sqrt(1 - a * a) * nu[0];
    ["v", "w"].forEach((name, k) => {
      const { Ad, L } = secondOrderStep(sc["L" + name] / Vc, dt), s = this["s" + name], n = [nu[1 + 2 * k], nu[2 + 2 * k]];
      this["s" + name] = [Ad[0][0] * s[0] + Ad[0][1] * s[1] + L[0][0] * n[0],
                          Ad[1][0] * s[0] + Ad[1][1] * s[1] + L[1][0] * n[0] + L[1][1] * n[1]];
    });
    return this.output(V, h, W20);
  }
}

// Mean wind (W20 at 20 ft, NED) with log shear, Dryden turbulence and an optional 1-cosine gust.
// sample(x, dt, Vair, hAgl) -> { W, rate }: wind at the start of the step and its rate over it.
export class WindField {
  constructor({ W20 = [0, 0, 0], turbW20 = 0, seed = 1, gust = null, shear = true } = {}) {
    this.W20 = W20; this.turbW20 = turbW20; this.dry = turbW20 > 0 ? new Dryden(seed) : null;
    this.gust = gust; this.shear = shear; this.sGust = null; this.lastTurb = [0, 0, 0];
  }
  mean(h) { const f = this.shear ? shearFactor(h) : 1; return this.W20.map(v => v * f); }
  peek(x, C, Vair, h) {          // wind now, without advancing the turbulence (initial conditions)
    const vn = C[0] * x[3] + C[3] * x[4] + C[6] * x[5], ve = C[1] * x[3] + C[4] * x[4] + C[7] * x[5];
    const chi = Math.atan2(ve, vn), W = this.mean(h);
    if (!this.dry) return W;
    const g = this.dry.output(Vair, h, this.turbW20), c = Math.cos(chi), s = Math.sin(chi);
    return [W[0] + c * g[0] - s * g[1], W[1] + s * g[0] + c * g[1], W[2] + g[2]];
  }
  sample(x, C, dt, Vair, h) {
    // earth velocity in NED = C^T v_body (C row-major, v_body = C v_ned)
    const vn = C[0] * x[3] + C[3] * x[4] + C[6] * x[5], ve = C[1] * x[3] + C[4] * x[4] + C[7] * x[5], vd = C[2] * x[3] + C[5] * x[4] + C[8] * x[5];
    const chi = Math.atan2(ve, vn), gs = Math.hypot(vn, ve), hdot = -vd;
    let W = this.mean(h), Wn = this.mean(h + hdot * dt);
    this.lastTurb = [0, 0, 0];
    if (this.dry) {
      const g0 = this.dry.output(Vair, h, this.turbW20), g1 = this.dry.step(dt, Vair, h, this.turbW20);
      const c = Math.cos(chi), s = Math.sin(chi), rot = g => [c * g[0] - s * g[1], s * g[0] + c * g[1], g[2]];
      const r0 = rot(g0), r1 = rot(g1);
      this.lastTurb = r0;
      W = W.map((v, i) => v + r0[i]); Wn = Wn.map((v, i) => v + r1[i]);
    }
    if (this.gust) {
      const g = this.gust;
      if (this.sGust === null && h <= g.start_h) this.sGust = 0;
      if (this.sGust !== null) {
        const a0 = gust1cos(this.sGust, g.d, g.A); this.sGust += gs * dt; const a1 = gust1cos(this.sGust, g.d, g.A);
        W = W.map((v, i) => v + g.dir[i] * a0); Wn = Wn.map((v, i) => v + g.dir[i] * a1);
      }
    }
    return { W, rate: Wn.map((v, i) => (v - W[i]) / dt) };
  }
}
