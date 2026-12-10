// Runway geometry, terrain flattening, markings, edge lights and PAPI.
import * as THREE from "three";
import { curvatureDrop } from "./geo.js";

const FT = 0.3048;

export class Runway {
  constructor(ap, frame) {
    this.ap = ap;
    const a = frame.toLocal(ap.le.lat, ap.le.lon), b = frame.toLocal(ap.he.lat, ap.he.lon);
    this.A = a; this.B = b;
    this.hA = ap.le.elev_ft * FT; this.hB = ap.he.elev_ft * FT;
    this.L = Math.hypot(b.N - a.N, b.E - a.E);
    this.W = ap.width_ft * FT;
    this.ux = { N: (b.N - a.N) / this.L, E: (b.E - a.E) / this.L };   // along, le -> he
    this.hdg = Math.atan2(this.ux.E, this.ux.N);                       // true heading le -> he [rad]
    this.dispA = (ap.le.disp_ft || 0) * FT; this.dispB = (ap.he.disp_ft || 0) * FT;
  }
  // along-track s from the le end and cross-track c (positive right of le->he)
  local(N, E) {
    const dN = N - this.A.N, dE = E - this.A.E;
    return { s: dN * this.ux.N + dE * this.ux.E, c: -dN * this.ux.E + dE * this.ux.N };
  }
  point(s, c) { return { N: this.A.N + s * this.ux.N - c * this.ux.E, E: this.A.E + s * this.ux.E + c * this.ux.N }; }
  elev(s) { const f = Math.min(Math.max(s / this.L, 0), 1); return this.hA + f * (this.hB - this.hA); }
  // terrain filter: the runway strip is exactly flat (linear slope between the ends) and the
  // surrounding terrain blends into it over 300 m.
  flatten(N, E, h) {
    const { s, c } = this.local(N, E);
    const ds = Math.max(-s - 150, s - this.L - 150, 0), dc = Math.max(Math.abs(c) - this.W / 2 - 75, 0);
    const d = Math.hypot(ds, dc);
    if (d >= 300) return h;
    const w = d <= 0 ? 1 : 1 - smooth(d / 300);
    return h + w * (this.elev(s) - h);
  }
  // exact runway-strip height (used by the flight model) where the terrain is fully flattened
  core(N, E) {
    const { s, c } = this.local(N, E);
    return s >= -150 && s <= this.L + 150 && Math.abs(c) <= this.W / 2 + 75 ? this.elev(s) : null;
  }
  // spawn positions
  threshold(end) {          // end 0: land/take off from le towards he; end 1: the reverse
    const s = end === 0 ? this.dispA + 20 : this.L - this.dispB - 20;
    const p = this.point(s, 0);
    return { ...p, h: this.elev(s), hdg: end === 0 ? this.hdg : this.hdg + Math.PI };
  }
  aimPoint(end) {           // touchdown aiming point, 300 m past the landing threshold
    const s = end === 0 ? this.dispA + 300 : this.L - this.dispB - 300;
    return { ...this.point(s, 0), h: this.elev(s), s };
  }
  // ------------------------------------------------------------------ 3D objects
  build(scene) {
    this.group = new THREE.Group(); scene.add(this.group);
    // marked surface: a strip of quads following the runway slope, 0.08 m above the terrain
    const tex = markingTexture(this);
    const segs = 40, pos = [], uv = [], idx = [];
    for (let k = 0; k <= segs; k++) {
      const s = -10 + (this.L + 20) * k / segs;
      for (const side of [-1, 1]) {
        const p = this.point(s, side * this.W / 2);
        pos.push(p.E, this.elev(s) + 0.08 - curvatureDrop(p.N, p.E), -p.N);
        uv.push(side < 0 ? 0 : 1, k / segs);
      }
      if (k < segs) { const a = 2 * k; idx.push(a, a + 1, a + 2, a + 1, a + 3, a + 2); }   // upward-facing
    }
    const g = new THREE.BufferGeometry();
    g.setAttribute("position", new THREE.Float32BufferAttribute(pos, 3));
    g.setAttribute("uv", new THREE.Float32BufferAttribute(uv, 2));
    g.setIndex(idx);
    this.surfaceMat = new THREE.MeshBasicMaterial({ map: tex, fog: true, polygonOffset: true, polygonOffsetFactor: -2, polygonOffsetUnits: -4 });
    this.surfaceMat.toneMapped = false;
    const m = new THREE.Mesh(g, this.surfaceMat); m.renderOrder = 10; this.group.add(m);
    // lights: edge (white), threshold (green), runway end (red), PAPI on the left of each aim point
    const light = (color) => new THREE.SpriteMaterial({ map: glowTexture(), color, blending: THREE.AdditiveBlending, depthWrite: false, fog: false, transparent: true });
    const mats = { white: light(0xfff2d6), green: light(0x4dff7a), red: light(0xff3b30) };
    this.lightMats = Object.values(mats);
    const addLight = (s, c, mat, scale = 1.2) => {
      const p = this.point(s, c);
      const sp = new THREE.Sprite(mat);
      sp.position.set(p.E, this.elev(s) + 0.5 - curvatureDrop(p.N, p.E), -p.N);
      sp.scale.setScalar(scale); this.group.add(sp); return sp;
    };
    for (let s = 0; s <= this.L; s += 60) for (const c of [-1, 1]) addLight(s, c * (this.W / 2 + 1.5), mats.white);
    for (let c = -this.W / 2; c <= this.W / 2; c += 3) { addLight(this.dispA - 2, c, mats.green); addLight(this.L - this.dispB + 2, c, mats.green); addLight(-3, c, mats.red); addLight(this.L + 3, c, mats.red); }
    this.papi = [];
    for (const end of [0, 1]) {
      const aim = this.aimPoint(end);
      const units = [];
      for (let i = 0; i < 4; i++) {
        // PAPI units left of the runway as seen by the landing pilot, 9 m apart; setting angles
        // 3.5, 3.17, 2.83, 2.5 deg from the runway edge outwards (ICAO Annex 14, Vol. I, 5.3.5)
        const side = end === 0 ? -1 : 1;
        const c = side * (this.W / 2 + 15 + 9 * (3 - i));
        const mat = new THREE.SpriteMaterial({ map: glowTexture(), color: 0xffffff, blending: THREE.AdditiveBlending, depthWrite: false, fog: false, transparent: true });
        const sp = addLight(aim.s, c, mat, 3.0);
        units.push({ sp, angle: [3.5, 3.17, 2.83, 2.5][3 - i] });
      }
      this.papi.push({ end, aim, units });
    }
  }
  // PAPI colours for an aircraft at (N, E, h): each unit is white if the eye is above its angle
  updatePapi(N, E, h) {
    for (const p of this.papi) {
      const d = Math.hypot(N - p.aim.N, E - p.aim.E);
      const ang = Math.atan2(h - p.aim.h, d) * 180 / Math.PI;
      for (const u of p.units) u.sp.material.color.set(ang > u.angle ? 0xffffff : 0xff2a1a);
    }
  }
  setLightLevel(night) {
    for (const m of this.lightMats) m.opacity = 0.35 + 0.65 * night;
    for (const p of this.papi) for (const u of p.units) u.sp.material.opacity = 0.8 + 0.2 * night;
    this.group.children.forEach(o => { if (o.isSprite && !this.papi.some(p => p.units.some(u => u.sp === o))) o.scale.setScalar(0.8 + 1.4 * night); });
  }
  // Free GPU resources: the runway mesh geometry, the surface CanvasTexture and material, and
  // every per-runway light/PAPI SpriteMaterial. The glow texture is shared by all runways
  // (module cache) and the sprite geometry is shared by three.js, so neither is disposed.
  dispose(scene) {
    scene.remove(this.group);
    const mats = new Set();
    this.group.traverse(o => {
      if (o.isMesh && o.geometry) o.geometry.dispose();
      if (o.material) (Array.isArray(o.material) ? o.material : [o.material]).forEach(m => mats.add(m));
    });
    for (const m of mats) {
      if (m.map && m.map !== _glow) m.map.dispose();
      m.dispose();
    }
    this.papi = []; this.lightMats = [];
  }
}

const smooth = x => x * x * (3 - 2 * x);

let _glow = null;
function glowTexture() {
  if (_glow) return _glow;
  const c = document.createElement("canvas"); c.width = c.height = 64;
  const g = c.getContext("2d"), r = g.createRadialGradient(32, 32, 0, 32, 32, 32);
  r.addColorStop(0, "rgba(255,255,255,1)"); r.addColorStop(0.25, "rgba(255,255,255,0.8)"); r.addColorStop(1, "rgba(255,255,255,0)");
  g.fillStyle = r; g.fillRect(0, 0, 64, 64);
  _glow = new THREE.CanvasTexture(c); return _glow;
}

// Runway markings to ICAO Annex 14 layout (simplified): threshold stripes, designators,
// centreline (30 m stripes, 20 m gaps), aiming-point and touchdown-zone markings.
function markingTexture(rw) {
  const Wpx = 256, mpp = rw.W / Wpx;                       // metres per pixel across
  const Ltot = rw.L + 20, Hpx = 8192, mppL = Ltot / Hpx;   // along
  const c = document.createElement("canvas"); c.width = Wpx; c.height = Hpx;
  const g = c.getContext("2d");
  // asphalt with subtle noise and a darker rubber-streaked centre band near both ends
  g.fillStyle = "#3b3c3e"; g.fillRect(0, 0, Wpx, Hpx);
  for (let i = 0; i < 26000; i++) { g.fillStyle = `rgba(${Math.random() < 0.5 ? "255,255,255" : "0,0,0"},${0.03 + Math.random() * 0.05})`; g.fillRect(Math.random() * Wpx, Math.random() * Hpx, 2, 2 + Math.random() * 6); }
  const Y = s => Hpx - (s + 10) / mppL;                    // texture v=0 is s=-10 (le end) at the bottom
  const rect = (s0, s1, c0, c1, col = "#f2f2ee") => { g.fillStyle = col; g.fillRect(Wpx / 2 + c0 / mpp, Y(s1), (c1 - c0) / mpp, (s1 - s0) / mppL); };
  for (const [s0, s1] of [[0, 400], [rw.L - 400, rw.L]]) { const gr = g.createLinearGradient(0, Y(s1), 0, Y(s0)); g.fillStyle = "rgba(20,20,20,0.35)"; g.fillRect(Wpx * 0.3, Y(s1), Wpx * 0.4, (s1 - s0) / mppL); }
  rect(0, rw.L, -rw.W / 2 + 0.5, -rw.W / 2 + 1.4); rect(0, rw.L, rw.W / 2 - 1.4, rw.W / 2 - 0.5);   // side stripes
  const ends = [{ s: rw.dispA, dir: 1, id: rw.ap.le.id }, { s: rw.L - rw.dispB, dir: -1, id: rw.ap.he.id }];
  for (const e of ends) {
    const sT = e.s + e.dir * 6, n = rw.W >= 45 ? 12 : 8, sw = 1.8, gap = (rw.W - 6) / n;
    for (let i = 0; i < n; i++) {
      const c0 = -rw.W / 2 + 3 + i * gap + (gap - sw) / 2;
      if (Math.abs(c0 + sw / 2) < 2) continue;
      const a = Math.min(sT, sT + e.dir * 30), b = Math.max(sT, sT + e.dir * 30);
      rect(a, b, c0, c0 + sw);
    }
    // designator, 9 m tall, after the stripes, readable by the landing pilot
    g.save();
    const sD = e.s + e.dir * 48;
    g.translate(Wpx / 2, Y(sD)); if (e.dir < 0) g.rotate(Math.PI);
    g.scale(1, mpp / mppL);
    g.fillStyle = "#f2f2ee"; g.font = `bold ${9 / mpp}px Arial, sans-serif`; g.textAlign = "center"; g.textBaseline = "middle";
    g.fillText(e.id, 0, 0);
    g.restore();
    // aiming point (300 m) and touchdown zone pairs
    const sA = e.s + e.dir * 300;
    rect(Math.min(sA, sA + e.dir * 45), Math.max(sA, sA + e.dir * 45), -rw.W * 0.33, -rw.W * 0.33 + 6);
    rect(Math.min(sA, sA + e.dir * 45), Math.max(sA, sA + e.dir * 45), rw.W * 0.33 - 6, rw.W * 0.33);
    for (const d of [150, 450, 600]) {
      const s0 = e.s + e.dir * d;
      for (const side of [-1, 1]) for (let k = 0; k < (d === 150 ? 3 : d === 450 ? 2 : 1); k++) {
        const c0 = side * (rw.W * 0.33 - 3 - k * 2.2);
        rect(Math.min(s0, s0 + e.dir * 22.5), Math.max(s0, s0 + e.dir * 22.5), c0 - 0.9, c0 + 0.9);
      }
    }
    // chevrons/arrows before a displaced threshold
    for (let s = e.dir > 0 ? 10 : rw.L - 10; e.dir > 0 ? s < e.s - 20 : s > e.s + 20; s += e.dir * 40) rect(Math.min(s, s + e.dir * 20), Math.max(s, s + e.dir * 20), -0.45, 0.45);
  }
  // centreline
  for (let s = rw.dispA + 70; s < rw.L - rw.dispB - 70; s += 50) rect(s, s + 30, -0.45, 0.45);
  const t = new THREE.CanvasTexture(c);
  t.colorSpace = THREE.SRGBColorSpace; t.anisotropy = 16; t.wrapS = t.wrapT = THREE.ClampToEdgeWrapping;
  return t;
}
