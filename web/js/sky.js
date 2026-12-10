// Physically based sky (Preetham model, three.js Sky addon), sun position from date, latitude and
// local solar time, matching fog/terrain tint, and a cumulus layer made of soft sprites.
import * as THREE from "three";
import { Sky } from "three/addons/objects/Sky.js";

const D2R = Math.PI / 180;

// Solar elevation/azimuth (approximate: Cooper declination, local solar time, accuracy ~1 deg)
export function sunPosition(latDeg, dayOfYear, solarHour) {
  const dec = 23.44 * D2R * Math.sin(2 * Math.PI * (284 + dayOfYear) / 365);
  const H = (solarHour - 12) * 15 * D2R, lat = latDeg * D2R;
  const sinEl = Math.sin(lat) * Math.sin(dec) + Math.cos(lat) * Math.cos(dec) * Math.cos(H);
  const el = Math.asin(sinEl);
  const az = Math.atan2(-Math.sin(H) * Math.cos(dec), Math.cos(lat) * Math.sin(dec) - Math.sin(lat) * Math.cos(dec) * Math.cos(H));
  return { el, az: (az + 2 * Math.PI) % (2 * Math.PI) };      // az clockwise from north
}

export class SkySystem {
  constructor(scene, renderer) {
    this.scene = scene;
    this.sky = new Sky(); this.sky.scale.setScalar(4e5); scene.add(this.sky);
    const u = this.sky.material.uniforms;
    u.turbidity.value = 4; u.rayleigh.value = 1.2; u.mieCoefficient.value = 0.004; u.mieDirectionalG.value = 0.8;
    this.sun = new THREE.DirectionalLight(0xffffff, 2.5);
    this.sun.castShadow = true;
    this.sun.shadow.mapSize.set(2048, 2048);
    const sc = this.sun.shadow.camera; sc.left = sc.bottom = -14; sc.right = sc.top = 14; sc.near = 1; sc.far = 200;
    this.sun.shadow.bias = -0.0005;
    scene.add(this.sun); scene.add(this.sun.target);
    this.hemi = new THREE.HemisphereLight(0xbcd4ff, 0x6b5a45, 0.9); scene.add(this.hemi);
    scene.fog = new THREE.FogExp2(0xb7c9dc, 1 / 45000);
    this.dir = new THREE.Vector3();
    this.clouds = new THREE.Group(); scene.add(this.clouds);
    this.cloudMat = new THREE.SpriteMaterial({ map: cloudTexture(), transparent: true, depthWrite: false, fog: true, opacity: 0.92 });
    this.renderer = renderer;
  }
  set(latDeg, dayOfYear, solarHour) {
    const { el, az } = sunPosition(latDeg, dayOfYear, solarHour);
    // three: x = East, y = Up, z = South
    this.dir.set(Math.cos(el) * Math.sin(az), Math.sin(el), -Math.cos(el) * Math.cos(az));
    this.sky.material.uniforms.sunPosition.value.copy(this.dir);
    const day = THREE.MathUtils.smoothstep(el / D2R, -6, 8);            // 0 night .. 1 day
    const low = 1 - THREE.MathUtils.smoothstep(el / D2R, 2, 25);        // warm light near the horizon
    const sunCol = new THREE.Color(1, 1, 1).lerp(new THREE.Color(1.0, 0.62, 0.36), low * 0.85);
    this.sun.color.copy(sunCol); this.sun.intensity = 2.8 * day;
    this.hemi.intensity = 0.12 + 0.85 * day;
    const fogDay = new THREE.Color(0xb7c9dc).lerp(new THREE.Color(0xd9a77f), low * 0.6);
    this.scene.fog.color.copy(new THREE.Color(0x0b1020).lerp(fogDay, day));
    this.renderer.toneMappingExposure = 0.32 + 0.18 * day;           // twilight sky stays visible
    this.terrainTint = new THREE.Color(0.06, 0.07, 0.11).lerp(new THREE.Color(1, 1, 1).lerp(new THREE.Color(1.0, 0.78, 0.6), low * 0.6), day * day);
    this.cloudMat.color.copy(new THREE.Color(0.12, 0.13, 0.18).lerp(new THREE.Color(1, 1, 1).lerp(new THREE.Color(1.0, 0.75, 0.6), low * 0.7), day * day));
    this.night = 1 - day;
    this.elevationDeg = el / D2R;
    return this;
  }
  follow(pos) {          // keep the shadow camera around the aircraft
    this.sun.position.copy(pos).addScaledVector(this.dir, 100);
    this.sun.target.position.copy(pos);
  }
  // cumulus field: coverage 0..1, base height [m MSL]
  setClouds(coverage, baseH, seed = 7) {
    this.clouds.clear();
    let s = seed; const rnd = () => ((s = (s * 16807) % 2147483647) / 2147483647);
    const n = Math.round(coverage * 220);
    for (let i = 0; i < n; i++) {
      const r = 2000 + rnd() * 38000, a = rnd() * 2 * Math.PI;
      const cx = r * Math.cos(a), cz = r * Math.sin(a), size = 400 + rnd() * 900;
      const g = new THREE.Group(); g.position.set(cx, baseH + rnd() * 250, cz);
      const puffs = 5 + Math.floor(rnd() * 8);
      for (let k = 0; k < puffs; k++) {
        const sp = new THREE.Sprite(this.cloudMat);
        const sc = size * (0.45 + rnd() * 0.6);
        sp.scale.set(sc, sc * 0.7, 1);
        sp.position.set((rnd() - 0.5) * size * 1.3, rnd() * size * 0.45, (rnd() - 0.5) * size * 1.3);
        g.add(sp);
      }
      this.clouds.add(g);
    }
  }
}

function cloudTexture() {
  const c = document.createElement("canvas"); c.width = c.height = 256;
  const g = c.getContext("2d");
  let s = 3; const rnd = () => ((s = (s * 16807) % 2147483647) / 2147483647);
  for (let i = 0; i < 40; i++) {
    const x = 70 + rnd() * 116, y = 80 + rnd() * 100, r = 30 + rnd() * 55;
    const gr = g.createRadialGradient(x, y - r * 0.2, 0, x, y, r);
    const shade = 235 + Math.floor(rnd() * 20);
    gr.addColorStop(0, `rgba(${shade},${shade},${shade + 2},0.55)`); gr.addColorStop(1, "rgba(255,255,255,0)");
    g.fillStyle = gr; g.fillRect(0, 0, 256, 256);
  }
  // flatter, greyer underside
  const sh = g.createLinearGradient(0, 120, 0, 220); sh.addColorStop(0, "rgba(0,0,0,0)"); sh.addColorStop(1, "rgba(120,130,145,0.35)");
  g.globalCompositeOperation = "source-atop"; g.fillStyle = sh; g.fillRect(0, 0, 256, 256);
  const t = new THREE.CanvasTexture(c); t.colorSpace = THREE.SRGBColorSpace; return t;
}
