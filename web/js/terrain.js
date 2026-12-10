// Streaming terrain: a quadtree of Web-Mercator tiles refined around the camera.
//  * Elevation: AWS Terrain Tiles (open data, "terrarium" PNG encoding: h = R*256 + G + B/256 - 32768).
//  * Imagery: Esri World Imagery tiles (attribution shown in the app).
// Each mesh tile is a 32 x 32 grid with skirts (hides cracks between levels). The flight model
// queries heights from the same vertex grids, so wheels touch exactly what is drawn.
import * as THREE from "three";
import { tileLat, tileLon, lonToTileX, latToTileY, curvatureDrop } from "./geo.js";

const SEG = 32;
const ELEV_URL = (z, x, y) => `https://s3.amazonaws.com/elevation-tiles-prod/terrarium/${z}/${x}/${y}.png`;
const IMG_URL = (z, x, y) => `https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/${z}/${y}/${x}`;
const MAX_Z = 17, ROOT_Z = 9, ELEV_MAX_Z = 13, SPLIT = 2.2, MAX_ACTIVE = 8;
const ELEV_RETRY_MS = 15000, ELEV_FALLBACK_LEVELS = 6, ELEV_ATTEMPTS = 3;

// Fetch and decode one terrarium tile with retries on transient errors. Returns null on failure.
async function fetchElevation(z, x, y) {
  for (let attempt = 0; attempt < ELEV_ATTEMPTS; attempt++) {
    if (attempt) await new Promise(r => setTimeout(r, 500 * 3 ** (attempt - 1)));
    let r;
    try { r = await fetch(ELEV_URL(z, x, y)); } catch { continue; }          // network error: retry
    if (!r.ok) { if (r.status >= 500 || r.status === 429) continue; return null; }
    try {
      const bmp = await createImageBitmap(await r.blob());
      const c = new OffscreenCanvas(256, 256), g = c.getContext("2d");
      g.drawImage(bmp, 0, 0);
      const d = g.getImageData(0, 0, 256, 256).data, h = new Float32Array(256 * 256);
      for (let i = 0; i < h.length; i++) h[i] = d[4 * i] * 256 + d[4 * i + 1] + d[4 * i + 2] / 256 - 32768;
      return h;
    } catch { return null; }                                                 // undecodable payload
  }
  return null;
}

export class Terrain {
  constructor(scene, frame, heightFilter) {
    this.scene = scene; this.frame = frame; this.filter = heightFilter; // filter(N, E, h) -> h
    this.group = new THREE.Group(); scene.add(this.group);
    this.tiles = new Map(); this.elev = new Map();
    this.queue = []; this.active = 0; this.frameNo = 0; this.disposed = false;
    this.tint = new THREE.Color(1, 1, 1);
    this.texLoader = new THREE.TextureLoader(); this.texLoader.setCrossOrigin("anonymous");
    // elevMissing: tiles built with no elevation at any zoom (not drawn, retried later);
    // elevCoarse: tiles built from a coarser elevation tile after the native one failed;
    // imageryMissing: tiles drawn untextured because the imagery request failed.
    this.stats = { loaded: 0, failed: 0, visible: 0, elevMissing: 0, elevCoarse: 0, imageryMissing: 0, lastElevFail: 0, lastElevOk: 0 };
    const cz = ROOT_Z, cx = Math.floor(lonToTileX(frame.lon0, cz)), cy = Math.floor(latToTileY(frame.lat0, cz));
    this.roots = [];
    for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) this.roots.push(this.tile(cz, cx + dx, cy + dy));
  }
  tile(z, x, y) {
    const key = `${z}/${x}/${y}`;
    let t = this.tiles.get(key);
    if (!t) {
      const lat0 = tileLat(y, z), lat1 = tileLat(y + 1, z), lon0 = tileLon(x, z), lon1 = tileLon(x + 1, z);
      const a = this.frame.toLocal(lat0, lon0), b = this.frame.toLocal(lat1, lon1);
      const c = this.frame.toLocal((lat0 + lat1) / 2, (lon0 + lon1) / 2);
      t = { key, z, x, y, state: "new", mesh: null, heights: null, lastUsed: 0,
        cN: c.N, cE: c.E, size: Math.max(Math.abs(a.N - b.N), Math.abs(a.E - b.E)), lat0, lat1, lon0, lon1 };
      this.tiles.set(key, t);
    }
    return t;
  }
  children(t) {
    return [0, 1, 2, 3].map(i => this.tile(t.z + 1, 2 * t.x + (i & 1), 2 * t.y + (i >> 1)));
  }
  // ---------------------------------------------------------------- loading
  request(t, prio) {
    if (t.state !== "new") return;
    t.state = "queued"; t.prio = prio; this.queue.push(t);
  }
  pump() {
    this.queue.sort((a, b) => a.prio - b.prio);
    while (this.active < MAX_ACTIVE && this.queue.length) {
      const t = this.queue.shift();
      this.active++;
      this.load(t).catch(e => { console.warn("tile", t.key, e); t.state = "failed"; this.stats.failed++; })
        .finally(() => { this.active--; });
    }
  }
  // Elevation raster for one terrarium tile, or null if it could not be obtained.
  // Transient failures (network errors, HTTP 5xx/429) are retried with back-off. A failed
  // result is NOT cached: the entry is dropped after ELEV_RETRY_MS so a later request tries
  // again, instead of a failed download permanently becoming zero-height (sea-level) data.
  elevation(z, x, y) {
    const key = `${z}/${x}/${y}`;
    if (!this.elev.has(key)) {
      const p = fetchElevation(z, x, y).then(h => {
        if (h) this.stats.lastElevOk = performance.now();
        else {
          this.stats.lastElevFail = performance.now();
          setTimeout(() => { if (this.elev.get(key) === p) this.elev.delete(key); }, ELEV_RETRY_MS);
        }
        return h;
      });
      this.elev.set(key, p);
    }
    return this.elev.get(key);
  }
  // Native elevation for the tile if available, otherwise the nearest coarser tile that loads.
  async elevationFor(t) {
    const ez0 = Math.min(t.z, ELEV_MAX_Z);
    for (let ez = ez0; ez >= Math.max(0, ez0 - ELEV_FALLBACK_LEVELS); ez--) {
      const f = 2 ** (t.z - ez), ex = Math.floor(t.x / f), ey = Math.floor(t.y / f);
      const elev = await this.elevation(ez, ex, ey);
      if (elev) return { elev, f, ex, ey, coarse: ez < ez0 };
    }
    return null;
  }
  async load(t) {
    t.state = "loading";
    const texP = new Promise(res => this.texLoader.load(IMG_URL(t.z, t.x, t.y), res, undefined, () => res(null)));
    const [src, tex] = await Promise.all([this.elevationFor(t), texP]);
    if (this.disposed) { tex?.dispose(); return; }          // airport switched while loading
    if (!src) {
      // No elevation at any usable zoom: do not invent a flat surface. Leave the tile undrawn
      // (its parent, if any, stays visible and supplies heights) and retry later.
      tex?.dispose();
      t.state = "failed"; t.retryAt = performance.now() + ELEV_RETRY_MS; this.stats.elevMissing++;
      return;
    }
    const { elev, f, ex, ey } = src;
    t.elevCoarse = src.coarse;
    if (src.coarse) { this.stats.elevCoarse++; t.retryAt = performance.now() + ELEV_RETRY_MS; }
    if (!tex) this.stats.imageryMissing++;
    // vertex grid
    const n = SEG + 1, heights = new Float32Array(n * n), pos = [], uv = [];
    const sample = (px, py) => {                       // bilinear in the 256 px elevation raster
      const fx = Math.min(Math.max(px - 0.5, 0), 254.999), fy = Math.min(Math.max(py - 0.5, 0), 254.999);
      const i = Math.floor(fx), j = Math.floor(fy), a = fx - i, b = fy - j;
      const h = (ii, jj) => elev[jj * 256 + ii];
      return (1 - a) * (1 - b) * h(i, j) + a * (1 - b) * h(i + 1, j) + (1 - a) * b * h(i, j + 1) + a * b * h(i + 1, j + 1);
    };
    const merc0 = t.y, lonA = t.lon0, lonB = t.lon1;
    for (let j = 0; j < n; j++) {
      const ty = merc0 + j / SEG;                          // fractional tile y at this zoom
      const lat = tileLat(ty, t.z);
      for (let i = 0; i < n; i++) {
        const lon = lonA + (lonB - lonA) * i / SEG;
        const { N, E } = this.frame.toLocal(lat, lon);
        const px = ((t.x + i / SEG) / f - ex) * 256, py = ((ty) / f - ey) * 256;
        let h = Math.max(sample(px, py), 0);             // sea level clamp (no bathymetry)
        h = this.filter(N, E, h);
        const y = h - curvatureDrop(N, E);
        heights[j * n + i] = y;
        pos.push(E, y, -N); uv.push(i / SEG, 1 - j / SEG);
      }
    }
    // skirts: a lowered copy of the boundary ring
    const idx = [];
    for (let j = 0; j < SEG; j++) for (let i = 0; i < SEG; i++) {
      const a = j * n + i, b = a + 1, c = a + n, d = c + 1;
      idx.push(a, c, b, b, c, d);
    }
    const drop = 5 + t.size * 0.03;
    const ring = [];
    for (let i = 0; i < n; i++) ring.push(i);
    for (let j = 1; j < n; j++) ring.push(j * n + SEG);
    for (let i = SEG - 1; i >= 0; i--) ring.push(SEG * n + i);
    for (let j = SEG - 1; j >= 0; j--) ring.push(j * n);
    const base = pos.length / 3;
    ring.forEach((v, k) => { pos.push(pos[3 * v], pos[3 * v + 1] - drop, pos[3 * v + 2]); uv.push(uv[2 * v], uv[2 * v + 1]); });
    for (let k = 0; k < ring.length - 1; k++) {
      const a = ring[k], b = ring[k + 1], A = base + k, B = base + k + 1;
      idx.push(a, A, b, b, A, B);
    }
    const geo = new THREE.BufferGeometry();
    geo.setAttribute("position", new THREE.Float32BufferAttribute(pos, 3));
    geo.setAttribute("uv", new THREE.Float32BufferAttribute(uv, 2));
    geo.setIndex(idx);
    geo.computeBoundingSphere();
    if (tex) { tex.colorSpace = THREE.SRGBColorSpace; tex.anisotropy = 8; tex.generateMipmaps = true; }
    const mat = new THREE.MeshBasicMaterial({ map: tex, color: tex ? this.tint : new THREE.Color(0x6b7a5a), fog: true });
    mat.toneMapped = false;
    t.mesh = new THREE.Mesh(geo, mat); t.mesh.visible = false; t.mesh.frustumCulled = true;
    t.mesh.renderOrder = -t.z;
    t.heights = heights; t.state = "ready"; this.stats.loaded++;
    this.group.add(t.mesh);
  }
  // ---------------------------------------------------------------- level of detail
  update(camN, camE, camH) {
    this.frameNo++;
    for (const t of this.tiles.values()) if (t.mesh) t.mesh.visible = false;
    let vis = 0;
    const dist = t => {
      const dN = Math.max(Math.abs(camN - t.cN) - t.size / 2, 0), dE = Math.max(Math.abs(camE - t.cE) - t.size / 2, 0);
      return Math.hypot(dN, dE, camH);
    };
    const want = t => t.z < MAX_Z && dist(t) < SPLIT * t.size;
    const visit = (t) => {
      t.lastUsed = this.frameNo;
      this.revive(t);
      if (t.state === "new") this.request(t, t.z < ROOT_Z + 1 ? -1 : dist(t) / t.size);
      if (want(t)) {
        const kids = this.children(t);
        kids.forEach(k => { k.lastUsed = this.frameNo; this.revive(k); if (k.state === "new") this.request(k, dist(k) / k.size); });
        // Refine only when every child has a mesh; otherwise the parent keeps covering the
        // area (a child with no elevation would leave a hole).
        if (kids.every(k => k.state === "ready")) {
          for (const k of kids) visit(k);
          return;
        }
      }
      if (t.mesh) { t.mesh.visible = true; vis++; }
    };
    this.roots.forEach(visit);
    this.stats.visible = vis;
    this.pump();
    // evict tiles unused for a while (a tile still loading is kept until its load finishes)
    if (this.tiles.size > 900) {
      let dropped = false;
      for (const [k, t] of this.tiles) {
        if (this.frameNo - t.lastUsed > 600 && t.z > ROOT_Z && t.state !== "loading") {
          if (t.state === "ready") this.stats.loaded--;
          if (t.state === "queued") dropped = true;
          if (t.elevCoarse) this.stats.elevCoarse--;
          if (t.state === "failed" && t.retryAt) this.stats.elevMissing = Math.max(0, this.stats.elevMissing - 1);
          this.dropMesh(t); t.state = "evicted";
          this.tiles.delete(k);
        }
      }
      if (dropped) this.queue = this.queue.filter(t => t.state === "queued");
    }
  }
  // ---------------------------------------------------------------- height query (rendered surface)
  heightAt(N, E) {
    const { lat, lon } = this.frame.toLatLon(N, E);
    for (let z = MAX_Z; z >= ROOT_Z; z--) {
      const fx = lonToTileX(lon, z), fy = latToTileY(lat, z);
      const t = this.tiles.get(`${z}/${Math.floor(fx)}/${Math.floor(fy)}`);
      if (!t || !t.heights) continue;
      const gx = (fx - t.x) * SEG, gy = (fy - t.y) * SEG;
      const i = Math.min(Math.floor(gx), SEG - 1), j = Math.min(Math.floor(gy), SEG - 1), a = gx - i, b = gy - j;
      const n = SEG + 1, H = t.heights;
      // same split as the mesh triangles (a, c, b) / (b, c, d)
      const h00 = H[j * n + i], h10 = H[j * n + i + 1], h01 = H[(j + 1) * n + i], h11 = H[(j + 1) * n + i + 1];
      const y = a + b <= 1 ? h00 + a * (h10 - h00) + b * (h01 - h00) : h11 + (1 - a) * (h01 - h11) + (1 - b) * (h10 - h11);
      return y + curvatureDrop(N, E);               // back to height above MSL in the flat frame
    }
    return null;
  }
  // Return a tile to "new" so it is requested again: a tile with no elevation after its retry
  // delay, or a tile built from coarser elevation once elevation downloads succeed again.
  revive(t) {
    const now = performance.now();
    if (t.state === "failed" && t.retryAt && now > t.retryAt) {
      t.state = "new"; t.retryAt = 0; this.stats.elevMissing = Math.max(0, this.stats.elevMissing - 1);
    } else if (t.state === "ready" && t.elevCoarse && now > t.retryAt && this.stats.lastElevOk > t.retryAt - ELEV_RETRY_MS) {
      this.dropMesh(t); t.elevCoarse = false; t.state = "new"; this.stats.elevCoarse--; this.stats.loaded--;
    }
  }
  dropMesh(t) {
    if (!t.mesh) return;
    t.mesh.geometry.dispose(); t.mesh.material.map?.dispose(); t.mesh.material.dispose();
    this.group.remove(t.mesh); t.mesh = null; t.heights = null;
  }
  setTint(c) { this.tint.copy(c); }
  dispose() {
    this.disposed = true;                                    // in-flight loads see this and abort
    for (const t of this.tiles.values()) this.dropMesh(t);
    this.scene.remove(this.group); this.tiles.clear(); this.queue = [];
  }
}
