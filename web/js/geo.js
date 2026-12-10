// Geodesy helpers: Web-Mercator tiles <-> lat/lon <-> local flat-Earth frame (N, E) around an origin.
// Local frame: sinusoidal projection about the origin (N = R dlat, E = R cos(lat) dlon), which keeps
// distortion well below 1 % within the 80 km scenery radius. Earth curvature is added to rendered
// heights as a drop of d^2 / (2R) so the horizon looks right; the flight model works in the same
// flat frame and the HUD adds the drop back when it reports altitude above mean sea level.
export const R_EARTH = 6371008.8;
const D2R = Math.PI / 180;

export class GeoFrame {
  constructor(lat0, lon0) { this.lat0 = lat0; this.lon0 = lon0; }
  toLocal(lat, lon) {
    return { N: R_EARTH * (lat - this.lat0) * D2R, E: R_EARTH * Math.cos(lat * D2R) * (lon - this.lon0) * D2R };
  }
  toLatLon(N, E) {
    const lat = this.lat0 + N / R_EARTH / D2R;
    return { lat, lon: this.lon0 + E / (R_EARTH * Math.cos(lat * D2R)) / D2R };
  }
}
export const curvatureDrop = (N, E) => (N * N + E * E) / (2 * R_EARTH);

export const tileLon = (x, z) => x / 2 ** z * 360 - 180;
export const tileLat = (y, z) => Math.atan(Math.sinh(Math.PI * (1 - 2 * y / 2 ** z))) / D2R;
export const lonToTileX = (lon, z) => (lon + 180) / 360 * 2 ** z;
export const latToTileY = (lat, z) => (1 - Math.log(Math.tan(Math.PI / 4 + lat * D2R / 2)) / Math.PI) / 2 * 2 ** z;
