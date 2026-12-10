// Low-poly Navion built in body axes (x forward, y right, z down, origin at the CG), so the
// physics attitude matrix can be applied directly. Dimensions approximate the real aircraft:
// span 10.18 m, length 8.4 m, tailplane span 4.0 m.
import * as THREE from "three";
import { GEAR, LIMITS } from "./physics.js";

const PAINT = new THREE.MeshStandardMaterial({ color: 0xeeeae0, metalness: 0.35, roughness: 0.45 });
const TRIM = new THREE.MeshStandardMaterial({ color: 0x1d4f91, metalness: 0.3, roughness: 0.5 });
const RED = new THREE.MeshStandardMaterial({ color: 0xb3261e, metalness: 0.3, roughness: 0.5 });
const DARK = new THREE.MeshStandardMaterial({ color: 0x222428, metalness: 0.4, roughness: 0.6 });
const GLASS = new THREE.MeshStandardMaterial({ color: 0x9fb8c8, metalness: 0.9, roughness: 0.08, transparent: true, opacity: 0.35, side: THREE.DoubleSide });
const TYRE = new THREE.MeshStandardMaterial({ color: 0x151515, roughness: 0.9 });

function airfoilPanel(span, cRoot, cTip, tRoot, tTip, sweepLE = 0) {
  // wing panel along +y from y=0 to y=span; chord along -x from the leading edge at x=0
  const shape = (c, t) => {
    const pts = [];
    for (let i = 0; i <= 16; i++) {
      const xc = 1 - Math.cos(Math.PI * i / 16) * 0.5 - 0.5;   // 0..1
      const yt = 5 * t * (0.2969 * Math.sqrt(xc) - 0.126 * xc - 0.3516 * xc ** 2 + 0.2843 * xc ** 3 - 0.1015 * xc ** 4);
      pts.push([xc * c, yt * c]);
    }
    return pts;
  };
  const r = shape(cRoot, tRoot), tp = shape(cTip, tTip), pos = [], idx = [];
  const ring = (pts, y, dx) => {
    const out = [];
    for (const [x, z] of pts) out.push([-x - dx, y, -z]);           // upper surface (z up = -z body)
    for (let i = pts.length - 2; i > 0; i--) out.push([-pts[i][0] - dx, y, pts[i][1]]);
    return out;
  };
  const R = ring(r, 0, 0), T = ring(tp, span, sweepLE);
  [...R, ...T].forEach(p => pos.push(...p));
  const n = R.length;
  for (let i = 0; i < n; i++) { const j = (i + 1) % n; idx.push(i, j, n + i, j, n + j, n + i); }   // outward normals
  for (let i = 1; i < n - 1; i++) { idx.push(0, i, i + 1); idx.push(n, n + i + 1, n + i); }
  const g = new THREE.BufferGeometry();
  g.setAttribute("position", new THREE.Float32BufferAttribute(pos, 3)); g.setIndex(idx); g.computeVertexNormals();
  return g;
}

export function buildNavion() {
  const root = new THREE.Group();
  const parts = {};
  // fuselage: lathe about the x axis
  const prof = [[0, 3.75], [0.28, 3.6], [0.48, 3.2], [0.58, 2.4], [0.66, 1.4], [0.68, 0.4], [0.62, -0.8], [0.48, -2.3], [0.3, -3.8], [0.16, -4.75], [0, -4.85]];
  const lathe = new THREE.LatheGeometry(prof.slice().reverse().map(([r, x]) => new THREE.Vector2(r, x)), 28);   // ascending axis -> outward faces
  lathe.rotateZ(-Math.PI / 2);                               // lathe axis y -> x
  const fus = new THREE.Mesh(lathe, PAINT); fus.scale.set(1, 1, 1.12); root.add(fus);
  const stripe = new THREE.Mesh(new THREE.CylinderGeometry(0.695, 0.5, 6.0, 28, 1, true, Math.PI * 0.42, Math.PI * 0.16), TRIM);
  stripe.rotation.z = -Math.PI / 2; stripe.position.x = -0.6; stripe.scale.set(1, 1, 1.12);
  const stripe2 = stripe.clone(); stripe2.rotation.x = Math.PI; root.add(stripe, stripe2);
  const canopy = new THREE.Mesh(new THREE.SphereGeometry(1, 24, 12, 0, Math.PI * 2, 0, Math.PI / 2), GLASS);
  canopy.scale.set(1.3, 0.56, 0.55); canopy.rotation.x = Math.PI; canopy.position.set(0.3, 0, -0.5); root.add(canopy); parts.canopy = canopy;
  // cowling and spinner
  const spinner = new THREE.Mesh(new THREE.ConeGeometry(0.2, 0.45, 20), RED); spinner.rotation.z = -Math.PI / 2; spinner.position.x = 3.95; root.add(spinner);
  const prop = new THREE.Group(); prop.position.x = 3.8;
  for (const s of [1, -1]) { const b = new THREE.Mesh(new THREE.BoxGeometry(0.04, 0.16, 1.05), DARK); b.position.z = s * 0.55; b.rotation.y = s * 0.25; prop.add(b); }
  const disc = new THREE.Mesh(new THREE.CircleGeometry(1.1, 40), new THREE.MeshBasicMaterial({ color: 0x777777, transparent: true, opacity: 0.0, side: THREE.DoubleSide, depthWrite: false }));
  disc.rotation.y = Math.PI / 2; prop.add(disc); root.add(prop);
  parts.prop = prop; parts.disc = disc;
  // wings: low wing, 7.5 deg dihedral, 1.6 deg incidence ignored (body axis = reference axis)
  const dih = 7.5 * Math.PI / 180, semi = 5.09 - 0.6;
  for (const side of [1, -1]) {
    const w = new THREE.Group(); w.position.set(0.85, side * 0.6, 0.38);
    w.rotation.x = -side * dih;
    const panel = new THREE.Mesh(airfoilPanel(semi, 2.05, 1.3, 0.15, 0.12, 0.25), PAINT);
    if (side < 0) panel.scale.y = -1;
    w.add(panel);
    const tip = new THREE.Mesh(new THREE.BoxGeometry(1.05, 0.06, 0.14), RED); tip.position.set(-0.75, side * semi, 0); w.add(tip);
    // aileron: outer 45 % of the semi-span, rear 25 % chord, hinged at its leading edge
    const ail = new THREE.Group(); ail.position.set(-1.05, side * semi * 0.78, 0.0);
    const ag = new THREE.Mesh(new THREE.BoxGeometry(0.38, semi * 0.42, 0.05), PAINT); ag.position.x = -0.19; ail.add(ag);
    w.add(ail); parts[side > 0 ? "ailR" : "ailL"] = ail;
    root.add(w);
  }
  // tailplane and elevator
  const ht = new THREE.Group(); ht.position.set(-4.0, 0, -0.05);
  for (const side of [1, -1]) { const p = new THREE.Mesh(airfoilPanel(2.0, 0.85, 0.6, 0.1, 0.1, 0.15), PAINT); if (side < 0) p.scale.y = -1; ht.add(p); }
  const elev = new THREE.Group(); elev.position.set(-0.7, 0, 0);
  const eg = new THREE.Mesh(new THREE.BoxGeometry(0.36, 3.9, 0.04), PAINT); eg.position.x = -0.18; elev.add(eg);
  ht.add(elev); root.add(ht); parts.elev = elev;
  // fin and rudder (fin points up = -z)
  const fin = new THREE.Mesh(airfoilPanel(1.45, 1.25, 0.7, 0.1, 0.1, 0.55), PAINT);
  fin.rotation.x = -Math.PI / 2; fin.position.set(-3.75, 0, -0.35); root.add(fin);
  const finStripe = new THREE.Mesh(new THREE.BoxGeometry(0.75, 0.13, 0.3), TRIM); finStripe.position.set(-4.4, 0, -1.4); root.add(finStripe);
  const rud = new THREE.Group(); rud.position.set(-4.95, 0, -0.35);
  const rg = new THREE.Mesh(new THREE.BoxGeometry(0.42, 0.04, 1.5), RED); rg.position.set(-0.21, 0, -0.75); rud.add(rg);
  root.add(rud); parts.rud = rud;
  // landing gear (tricycle); wheel contact points match physics GEAR
  const gear = new THREE.Group();
  const leg = (x, y) => {
    const g = new THREE.Group(); g.position.set(x, y, 0.35);
    const strut = new THREE.Mesh(new THREE.CylinderGeometry(0.04, 0.04, 0.55, 8), DARK); strut.rotation.x = Math.PI / 2; strut.position.z = 0.27; g.add(strut);
    const wheel = new THREE.Mesh(new THREE.CylinderGeometry(0.25, 0.25, 0.14, 18), TYRE); wheel.position.z = 0.55; g.add(wheel);
    gear.add(g); return g;
  };
  parts.legs = [leg(1.9, 0), leg(-0.35, -1.3), leg(-0.35, 1.3)];
  root.add(gear); parts.gear = gear;
  // instrument panel (seen from the cockpit view)
  const panelMat = new THREE.MeshStandardMaterial({ color: 0x555b64, roughness: 0.8, emissive: 0x24282e });
  const panel = new THREE.Mesh(new THREE.BoxGeometry(0.06, 0.92, 0.34), panelMat); panel.position.set(1.42, 0, -0.5); root.add(panel);
  const glare = new THREE.Mesh(new THREE.BoxGeometry(0.28, 0.94, 0.03), new THREE.MeshStandardMaterial({ color: 0x33373d, roughness: 0.9, emissive: 0x101215 })); glare.position.set(1.3, 0, -0.665); root.add(glare);
  for (const [y, z] of [[-0.36, -0.55], [-0.2, -0.55], [-0.04, -0.55], [-0.36, -0.4], [-0.2, -0.4], [-0.04, -0.4]]) {
    const gauge = new THREE.Mesh(new THREE.CircleGeometry(0.065, 24), new THREE.MeshStandardMaterial({ color: 0x0c0d10, roughness: 0.4 }));
    gauge.rotation.y = -Math.PI / 2; gauge.position.set(1.385, y, z); root.add(gauge);
    const ring = new THREE.Mesh(new THREE.RingGeometry(0.065, 0.075, 24), new THREE.MeshStandardMaterial({ color: 0x9aa3ad, metalness: 0.8, roughness: 0.3 }));
    ring.rotation.y = -Math.PI / 2; ring.position.set(1.384, y, z); root.add(ring);
  }
  root.traverse(o => { if (o.isMesh) { o.castShadow = true; } });
  root.userData.parts = parts;
  return root;
}

// deflect control surfaces [rad], spin the propeller, compress struts
export function animateNavion(obj, ctrl, throttle, dt, contacts, gearUp) {
  const p = obj.userData.parts;
  p.elev.rotation.y = ctrl.de;           // positive de = trailing edge down (Nelson)
  p.ailR.rotation.y = ctrl.da;           // positive da = right aileron trailing edge down (Nelson, Clda < 0)
  p.ailL.rotation.y = -ctrl.da;
  p.rud.rotation.z = ctrl.dr;            // positive dr = trailing edge left (Nelson, Cndr < 0)
  const rpm = 600 + 2100 * throttle;
  p.prop.rotation.x += rpm / 60 * 2 * Math.PI * dt;
  p.disc.material.opacity = Math.min(0.28, throttle * 0.5);
  p.prop.children.forEach((c, i) => { if (i < 2) c.visible = throttle < 0.25; });
  p.gear.visible = !gearUp;
  p.legs.forEach((g, i) => {
    const c = contacts && contacts.find(k => k.name === ["nose", "left", "right"][i]);
    g.position.z = 0.35 - (c ? Math.min(c.pen, 0.3) : 0);
  });
  // nose-wheel steering, same law as physics gearForces: positive angle turns the wheel right
  p.legs[0].rotation.z = -ctrl.dr / (LIMITS.dr * Math.PI / 180) * GEAR.steer_max;
}
