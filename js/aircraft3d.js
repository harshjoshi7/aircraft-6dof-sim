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
  // instrument panel, seen through the canopy from outside; the cockpit view has the painted board instead
  const dash = new THREE.Group(); root.add(dash); parts.dash = dash;
  const panelMat = new THREE.MeshStandardMaterial({ color: 0x555b64, roughness: 0.8, emissive: 0x24282e });
  const panel = new THREE.Mesh(new THREE.BoxGeometry(0.06, 0.92, 0.34), panelMat); panel.position.set(1.42, 0, -0.5); dash.add(panel);
  const glare = new THREE.Mesh(new THREE.BoxGeometry(0.28, 0.94, 0.03), new THREE.MeshStandardMaterial({ color: 0x33373d, roughness: 0.9, emissive: 0x101215 })); glare.position.set(1.3, 0, -0.665); dash.add(glare);
  for (const [y, z] of [[-0.36, -0.55], [-0.2, -0.55], [-0.04, -0.55], [-0.36, -0.4], [-0.2, -0.4], [-0.04, -0.4]]) {
    const gauge = new THREE.Mesh(new THREE.CircleGeometry(0.065, 24), new THREE.MeshStandardMaterial({ color: 0x0c0d10, roughness: 0.4 }));
    gauge.rotation.y = -Math.PI / 2; gauge.position.set(1.385, y, z); dash.add(gauge);
    const ring = new THREE.Mesh(new THREE.RingGeometry(0.065, 0.075, 24), new THREE.MeshStandardMaterial({ color: 0x9aa3ad, metalness: 0.8, roughness: 0.3 }));
    ring.rotation.y = -Math.PI / 2; ring.position.set(1.384, y, z); dash.add(ring);
  }
  root.traverse(o => { if (o.isMesh) { o.castShadow = true; } });
  root.userData.parts = parts;
  return root;
}

// A Wingwright design drawn from its own dimensions (design.js setup). Same axes and moving parts as
// buildNavion; body shape and gear legs are generic, sized to the design's fuselage and wheel positions.
export function buildDesign(s) {
  const root = new THREE.Group(), parts = {}, g = s.geom, rx = g.w / 2;
  const mesh = (geo, mat, parent = root) => { const m = new THREE.Mesh(geo, mat); parent.add(m); return m; };
  const at = f => g.xNose - f * g.L;                                // body x at a fraction of the length
  // fuselage: a high-wing cabin carries the wing on its roof; a low-wing one has a bubble canopy
  const prof = [[0.045, 0.26], [0.06, 0.55], [0.12, 0.8], [0.22, 0.97], [0.33, 1], [0.45, 0.93], [0.6, 0.62], [0.78, 0.4], [0.93, 0.25], [0.995, 0.12], [1, 0]];
  const lathe = new THREE.LatheGeometry([[0.045, 0], ...prof].reverse().map(([f, r]) => new THREE.Vector2(r * rx, at(f))), 28);
  lathe.rotateZ(-Math.PI / 2);
  mesh(lathe, PAINT).scale.set(1, 1, 1.12);
  const cab = mesh(new THREE.SphereGeometry(1, 28, 14), GLASS);
  cab.scale.set(0.17 * g.L, rx * (g.high ? 0.94 : 0.82), g.high ? 0.62 * g.w : 0.5 * g.w); cab.position.set(at(0.31), 0, (g.high ? -0.26 : -0.38) * g.w); parts.canopy = cab;
  for (const y of [1, -1]) { const st = mesh(new THREE.BoxGeometry(0.24 * g.L, 0.015, 0.09), TRIM); st.position.set(at(0.33), y * rx * 0.985, 0.02); }
  const spin = mesh(new THREE.ConeGeometry(0.26 * rx, 0.05 * g.L, 20), RED); spin.rotation.z = -Math.PI / 2; spin.position.x = at(0.025);
  // propeller
  const prop = new THREE.Group(), R = g.propD / 2; prop.position.x = at(0.04);
  for (const y of [1, -1]) { const b = mesh(new THREE.BoxGeometry(0.04, 0.14, R), DARK, prop); b.position.z = y * R / 2; b.rotation.y = y * 0.25; }
  const disc = mesh(new THREE.CircleGeometry(R, 40), new THREE.MeshBasicMaterial({ color: 0x777777, transparent: true, opacity: 0, side: THREE.DoubleSide, depthWrite: false }), prop);
  disc.rotation.y = Math.PI / 2; root.add(prop); parts.prop = prop; parts.disc = disc;
  // wing: straight quarter-chord line, as in Wingwright
  const semi = g.b / 2, cr = 2 * g.S / (g.b * (1 + g.taper)), ct = cr * g.taper, dih = g.dihedral * Math.PI / 180, dc = cr - ct;
  // a hinged flap box following the trailing edge between two span fractions; returns the hinge group
  const flap = (parent, side, span, c0, c1, sweepLE, e0, e1, frac, mat, thick) => {
    const em = (e0 + e1) / 2, c = c0 + (c1 - c0) * em, hinge = new THREE.Group(), yaw = new THREE.Group();
    yaw.position.set(-(sweepLE * em + (1 - frac) * c), side * span * em, 0); yaw.rotation.z = side * Math.atan((sweepLE + (1 - frac) * (c1 - c0)) / span);
    const m = mesh(new THREE.BoxGeometry(frac * c, span * (e1 - e0), thick), mat, hinge); m.position.x = -frac * c / 2;
    yaw.add(hinge); parent.add(yaw); return hinge;
  };
  for (const side of [1, -1]) {
    const w = new THREE.Group(); w.position.set(g.xWing + 0.25 * cr, 0, g.zWing); w.rotation.set(-side * dih, g.inc * Math.PI / 180, 0);
    const p = mesh(airfoilPanel(semi, cr, ct, 0.12, 0.12, 0.25 * dc), PAINT, w); if (side < 0) p.scale.y = -1;
    const tip = mesh(new THREE.BoxGeometry(0.75 * ct, 0.05, 0.1 * ct), RED, w); tip.position.set(-0.25 * dc - 0.45 * ct, side * semi, 0);
    parts[side > 0 ? "ailR" : "ailL"] = flap(w, side, semi, cr, ct, 0.25 * dc, 0.54, 0.95, 0.25, TRIM, 0.035 * cr);
    root.add(w);
    if (g.struts) {
      const a = new THREE.Vector3(g.xWing - 0.1, side * rx * 0.95, 0.4 * g.w), b = new THREE.Vector3(g.xWing, side * 0.47 * semi, g.zWing - 0.47 * semi * Math.tan(dih));
      const st = mesh(new THREE.CylinderGeometry(0.035, 0.035, a.distanceTo(b), 8), PAINT);
      st.position.copy(a).add(b).multiplyScalar(0.5); st.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), b.clone().sub(a).normalize());
    }
  }
  // tailplane, elevator, fin and rudder
  const ch = 2 * g.hArea / (g.hSpan * 1.6), ht = new THREE.Group(); ht.position.set(g.xTail + 0.25 * ch, 0, -0.15 * g.w);
  for (const side of [1, -1]) { const p = mesh(airfoilPanel(g.hSpan / 2, ch, 0.6 * ch, 0.09, 0.09, 0.2 * ch), PAINT, ht); if (side < 0) p.scale.y = -1; }
  const elev = new THREE.Group(); elev.position.x = -0.62 * ch;
  mesh(new THREE.BoxGeometry(0.32 * ch, 0.96 * g.hSpan, 0.035), TRIM, elev).position.x = -0.16 * ch; ht.add(elev); root.add(ht); parts.elev = elev;
  const cv = 2 * g.vArea / (g.vHeight * 1.55), sweep = 0.5 * g.vHeight, zFin = -0.12 * g.w;
  const fin = mesh(airfoilPanel(g.vHeight, cv, 0.55 * cv, 0.09, 0.09, sweep), PAINT); fin.rotation.x = -Math.PI / 2; fin.position.set(at(0.995) + cv, 0, zFin);
  const rudAxis = new THREE.Group(); rudAxis.position.set(at(0.995) + 0.35 * cv, 0, zFin); rudAxis.rotation.y = Math.atan((sweep - 0.29 * cv) / g.vHeight);
  const rud = new THREE.Group(); mesh(new THREE.BoxGeometry(0.35 * cv, 0.035, g.vHeight), RED, rud).position.set(-0.17 * cv, 0, -g.vHeight / 2); rudAxis.add(rud); root.add(rudAxis); parts.rud = rud;
  // tricycle gear on the physics contact points
  const gear = new THREE.Group(); parts.legs = []; parts.legZ = GEAR.points[0].r[2] - 0.75;
  for (const { r: [x, y, z] } of GEAR.points) {
    const l = new THREE.Group(), rw = 0.2; l.position.set(x, y, parts.legZ);
    mesh(new THREE.CylinderGeometry(rw, rw, 0.13, 18), TYRE, l).position.z = z - parts.legZ - rw;
    const top = new THREE.Vector3(0, -Math.sign(y) * Math.max(0, Math.abs(y) - 0.5 * rx), 0.35 * g.w - parts.legZ), bot = new THREE.Vector3(0, -Math.sign(y) * 0.09, z - parts.legZ - rw);
    const st = mesh(new THREE.CylinderGeometry(0.035, 0.035, top.distanceTo(bot), 8), DARK, l);
    st.position.copy(top).add(bot).multiplyScalar(0.5); st.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), bot.clone().sub(top).normalize());
    gear.add(l); parts.legs.push(l);
  }
  root.add(gear); parts.gear = gear;
  // glare shield, and where the pilot's eye is
  const glare = mesh(new THREE.BoxGeometry(0.3, 0.8 * g.w, 0.02), new THREE.MeshStandardMaterial({ color: 0x33373d, roughness: 0.9, emissive: 0x101215 }));
  glare.position.set(at(0.17), 0, -0.44 * g.w);
  parts.dash = glare;
  parts.eye = [at(0.3), -0.28 * g.w, -0.72 * g.w];
  root.traverse(o => { if (o.isMesh) o.castShadow = true; });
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
    g.position.z = (p.legZ ?? 0.35) - (c ? Math.min(c.pen, 0.3) : 0);
  });
  // nose-wheel steering, same law as physics gearForces: positive angle turns the wheel right
  p.legs[0].rotation.z = -ctrl.dr / (LIMITS.dr * Math.PI / 180) * GEAR.steer_max;
}
