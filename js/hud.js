// Primary-flight-display style overlay drawn on a 2D canvas: attitude indicator, speed and
// altitude tapes, heading tape, vertical speed, engine/controls state and messages; with the
// autopilot or flight director on: flight-mode annunciator (FMA), magenta flight-director bars
// and target bugs on the speed, altitude and heading tapes.
const KT = 1 / 0.514444, FTm = 1 / 0.3048, D = Math.PI / 180;

export class Hud {
  constructor(canvas) { this.c = canvas; this.g = canvas.getContext("2d"); }
  resize() {
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    this.c.width = innerWidth * dpr; this.c.height = innerHeight * dpr; this.dpr = dpr;
    this.touch = document.body.classList.contains("touch");
    // upright phones: the map credits sit at the bottom edge (index.html, same media query) with the
    // touch controls above them; keep the instruments above both
    this.narrow = matchMedia("(max-width: 700px) and (min-height: 501px)").matches;
    const credits = this.narrow ? document.getElementById("attrib").offsetHeight + 8 : 0;
    document.body.style.setProperty("--credits", credits + "px");
    this.foot = this.narrow && this.touch ? credits + document.getElementById("touch").offsetHeight + 18 : credits;
    const { size, base } = this.layout(innerWidth, innerHeight); this.top = base - size - 52;   // upper edge of the instruments
  }
  layout(W, H) {
    const small = W < 900 || (this.touch && !this.narrow && H < 600);
    return { size: small ? Math.min(150, W - 240) : 200, base: H - (this.narrow ? this.foot + 46 : 0) };   // narrow: room for the credits and a two-row readout strip
  }
  draw(s) {
    const g = this.g, dpr = this.dpr, W = this.c.width / dpr, H = this.c.height / dpr;
    g.setTransform(dpr, 0, 0, dpr, 0, 0); g.clearRect(0, 0, W, H);
    if (!s.show) return;
    const compact = W < 900, narrow = this.narrow, sides = this.touch && !narrow;   // sides: touch controls left and right
    const { size, base } = this.layout(W, H);
    const cx = W / 2, cy = base - size / 2 - 52;
    this.attitude(cx, cy, size, s.phi, s.theta, s.fpa, s.fd);
    this.tape(cx - size / 2 - 52, cy, size, s.V * KT, 10, "KT", s.Vtrend * KT, true, s.speedBugs);
    this.tape(cx + size / 2 + 52, cy, size, s.hMSL * FTm, 100, "FT", 0, false, s.altBugs);
    this.heading(cx, cy + size / 2 + 22, size + 120, s.psi, s.hdgBug);
    const fmaY = cy - size / 2 - 34;
    if (s.fma) this.fma(cx, fmaY, size + 120, s.fma);
    if (s.apDisc) {
      g.font = "800 14px system-ui, sans-serif"; g.textAlign = "center"; g.textBaseline = "middle";
      const y = s.fma ? fmaY - 30 : fmaY;
      g.fillStyle = "rgba(255,170,0,0.95)"; roundRect(g, cx - 95, y - 12, 190, 24, 5); g.fill();
      g.fillStyle = "#111"; g.fillText("AP DISENGAGED", cx, y + 1); g.textAlign = "left";
    }
    this.vsi(cx + size / 2 + 102, cy, size, s.vs * FTm * 60);
    // readouts (left block)
    const rows = [
      ["THR", `${Math.round(s.throttle * 100)} %`], ["AGL", Number.isFinite(s.agl) ? `${Math.round(s.agl * FTm)} ft` : "--"],
      ["α", Number.isFinite(s.alpha) ? `${(s.alpha / D).toFixed(1)}°` : "--"], ["β", Number.isFinite(s.beta) ? `${(s.beta / D).toFixed(1)}°` : "--"], ["n", `${s.nz.toFixed(2)} g`],
      ["TRIM", `${(s.trim / D).toFixed(1)}°`], ["BRK", s.park ? "PARK" : s.brake > 0 ? "ON" : "off"], ["GEAR", s.gearUp ? "UP" : "DOWN"],
    ];
    g.font = "600 12px ui-monospace, Consolas, monospace"; g.textBaseline = "middle";
    const cols = narrow ? 4 : 1, colW = narrow ? (W - 16) / 4 : 128, keyW = narrow ? 32 : 50, lines = rows.length / cols;
    const bx = sides ? 96 : compact ? 16 : W - 300, by = narrow ? base + 7 : H - lines * 18 - 20;
    if (!sides || W > 800) {                               // no room beside the touch controls on a small phone held sideways
      g.fillStyle = "rgba(10,14,20,0.55)"; roundRect(g, bx - 8, by - 14, cols * colW, lines * 18 + 10, 8); g.fill();
      rows.forEach(([k, v], i) => { const x = bx + (i % cols) * colW, y = by + Math.floor(i / cols) * 18; g.fillStyle = "#9fb3c8"; g.fillText(k, x, y); g.fillStyle = "#f4f7fb"; g.fillText(v, x + keyW, y); });
    }
    // control position box
    if (!compact && !sides) this.controls(W - 150, H - 150, 120, s);
    // messages
    if (s.message) {
      const small = W <= 700 || (sides && H < 600), top = small ? 98 : 70, lh = small ? 23 : 28;   // small: below the folded panel
      const room = sides ? W - 320 : W - 32;                                 // text wraps inside this width
      g.font = `700 ${small ? 17 : 22}px system-ui, sans-serif`; g.textAlign = "center";
      const lines = wrapText(g, s.message, room - 32), w = Math.max(...lines.map(l => g.measureText(l).width)) + 40, h = lines.length * lh + 14;
      g.fillStyle = s.messageColor || "rgba(180,30,30,0.85)"; roundRect(g, W / 2 - w / 2, top, w, h, 10); g.fill();
      g.fillStyle = "#fff"; lines.forEach((l, i) => g.fillText(l, W / 2, top + 7 + lh * (i + 0.5)));
      if (s.submessage) {
        g.font = "500 14px system-ui, sans-serif"; g.fillStyle = "rgba(255,255,255,0.92)";
        wrapText(g, s.submessage, room).forEach((l, i) => g.fillText(l, W / 2, top + h + 16 + 19 * i));
      }
      g.textAlign = "left";
    }
    if (s.warning) {
      g.font = "700 14px system-ui, sans-serif"; g.textAlign = "center";
      const lines = wrapText(g, s.warning, W - 44), h = lines.length * 18 + 8, wy = cy - size / 2 - (s.fma ? 78 : 14) - h;
      const ww = Math.max(...lines.map(l => g.measureText(l).width)) + 28;
      g.fillStyle = "rgba(230,140,0,0.9)"; roundRect(g, cx - ww / 2, wy, ww, h, 6); g.fill();
      g.fillStyle = "#111"; lines.forEach((l, i) => g.fillText(l, cx, wy + 4 + 18 * (i + 0.5))); g.textAlign = "left";
    }
  }
  // Flight-mode annunciator: throttle | lateral | vertical modes (green), AP / FD status.
  fma(cx, y, w, f) {
    const g = this.g, cells = [...f.modes, [f.ap ? "AP" : "", f.fd ? "FD" : ""].filter(Boolean).join(" ")];
    const ws = [0.3, 0.27, 0.27, 0.16].map(k => k * w);
    g.save(); g.fillStyle = "rgba(6,9,14,0.78)"; roundRect(g, cx - w / 2, y - 12, w, 24, 5); g.fill();
    g.font = "700 12px ui-monospace, Consolas, monospace"; g.textAlign = "center"; g.textBaseline = "middle";
    let x = cx - w / 2;
    cells.forEach((t, i) => {
      if (i) { g.strokeStyle = "rgba(255,255,255,0.25)"; g.lineWidth = 1; g.beginPath(); g.moveTo(x, y - 8); g.lineTo(x, y + 8); g.stroke(); }
      g.fillStyle = i === 3 ? "#f4f7fb" : "#7CFF9A";
      g.fillText(t, x + ws[i] / 2, y + 1); x += ws[i];
    });
    g.restore();
  }
  attitude(cx, cy, size, phi, theta, fpa, fd) {
    const g = this.g, r = size / 2, ppd = size / 50;     // pixels per degree of pitch
    g.save(); g.beginPath(); g.arc(cx, cy, r, 0, 2 * Math.PI); g.clip();
    g.translate(cx, cy); g.rotate(-phi);
    const off = theta / D * ppd;
    g.fillStyle = "#3d7fc4"; g.fillRect(-2 * r, -3 * r + off, 4 * r, 3 * r);
    g.fillStyle = "#7a5530"; g.fillRect(-2 * r, off, 4 * r, 3 * r);
    g.strokeStyle = "#fff"; g.lineWidth = 2; g.beginPath(); g.moveTo(-2 * r, off); g.lineTo(2 * r, off); g.stroke();
    g.font = "11px system-ui"; g.fillStyle = "#fff"; g.lineWidth = 1.4; g.textBaseline = "middle";
    for (let p = -30; p <= 30; p += 5) {
      if (!p) continue;
      const y = off - p * ppd, w = p % 10 === 0 ? r * 0.42 : r * 0.2;
      g.beginPath(); g.moveTo(-w / 2, y); g.lineTo(w / 2, y); g.stroke();
      if (p % 10 === 0) { g.fillText(Math.abs(p), w / 2 + 4, y); }
    }
    // flight path marker (velocity vector)
    if (Number.isFinite(fpa)) {
      const y = off - fpa / D * ppd;
      g.strokeStyle = "#7CFF9A"; g.lineWidth = 2; g.beginPath(); g.arc(0, y, 6, 0, 2 * Math.PI);
      g.moveTo(-16, y); g.lineTo(-6, y); g.moveTo(6, y); g.lineTo(16, y); g.moveTo(0, y - 6); g.lineTo(0, y - 12); g.stroke();
    }
    g.restore();
    // roll scale and pointer
    g.save(); g.translate(cx, cy); g.strokeStyle = "#fff"; g.lineWidth = 1.5;
    for (const a of [-60, -45, -30, -20, -10, 0, 10, 20, 30, 45, 60]) {
      const t = (a - 90) * D, l = a % 30 === 0 ? 10 : 6;
      g.beginPath(); g.moveTo(Math.cos(t) * r, Math.sin(t) * r); g.lineTo(Math.cos(t) * (r - l), Math.sin(t) * (r - l)); g.stroke();
    }
    g.rotate(-phi); g.fillStyle = "#ffd84d"; g.beginPath(); g.moveTo(0, -r + 12); g.lineTo(-7, -r + 24); g.lineTo(7, -r + 24); g.fill();
    g.restore();
    // aircraft symbol
    g.strokeStyle = "#ffd84d"; g.lineWidth = 4; g.beginPath();
    g.moveTo(cx - r * 0.55, cy); g.lineTo(cx - r * 0.18, cy); g.lineTo(cx - r * 0.1, cy + 8);
    g.moveTo(cx + r * 0.55, cy); g.lineTo(cx + r * 0.18, cy); g.lineTo(cx + r * 0.1, cy + 8); g.stroke();
    g.fillStyle = "#ffd84d"; g.fillRect(cx - 3, cy - 3, 6, 6);
    // flight director (split cue, aircraft-fixed): bars move toward the commanded pitch and bank
    if (fd) {
      const lim = r * 0.62;
      const dy = Math.max(-lim, Math.min(lim, -(fd.theta - theta) / D * ppd));
      const dx = Math.max(-lim, Math.min(lim, (fd.phi - phi) / D * (r * 0.6 / 20)));
      g.strokeStyle = "rgba(0,0,0,0.55)"; g.lineWidth = 6; g.lineCap = "round";
      g.beginPath(); g.moveTo(cx - r * 0.45, cy + dy); g.lineTo(cx + r * 0.45, cy + dy); g.moveTo(cx + dx, cy - r * 0.45); g.lineTo(cx + dx, cy + r * 0.45); g.stroke();
      g.strokeStyle = "#e06cff"; g.lineWidth = 3;
      g.beginPath(); g.moveTo(cx - r * 0.45, cy + dy); g.lineTo(cx + r * 0.45, cy + dy); g.moveTo(cx + dx, cy - r * 0.45); g.lineTo(cx + dx, cy + r * 0.45); g.stroke();
      g.lineCap = "butt";
    }
    g.strokeStyle = "rgba(255,255,255,0.6)"; g.lineWidth = 2; g.beginPath(); g.arc(cx, cy, r, 0, 2 * Math.PI); g.stroke();
  }
  tape(x, cy, size, val, step, unit, trend, left, bugs) {
    const g = this.g, h = size, w = 64, pps = h / 12;          // pixels per tape step
    g.save();
    g.fillStyle = "rgba(10,14,20,0.55)"; roundRect(g, x - w / 2, cy - h / 2, w, h, 6); g.fill();
    g.beginPath(); g.rect(x - w / 2, cy - h / 2, w, h); g.clip();
    g.strokeStyle = "#cfd8e3"; g.fillStyle = "#e8eef5"; g.font = "11px ui-monospace, Consolas, monospace"; g.textBaseline = "middle";
    const base = Math.floor(val / step) * step;
    for (let v = base - 6 * step; v <= base + 6 * step; v += step) {
      const y = cy - (v - val) / step * pps;
      const big = v % (step * 2) === 0;
      g.beginPath(); g.moveTo(left ? x + w / 2 - (big ? 10 : 6) : x - w / 2, y); g.lineTo(left ? x + w / 2 : x - w / 2 + (big ? 10 : 6), y); g.stroke();
      if (big && (v >= 0 || !left)) { g.textAlign = left ? "right" : "left"; g.fillText(v, left ? x + w / 2 - 13 : x - w / 2 + 13, y); }
    }
    if (bugs) for (const [v, col] of bugs) {
      const y = Math.max(cy - h / 2 + 4, Math.min(cy + h / 2 - 4, cy - (v - val) / step * pps));   // parked at the edge when off-scale
      g.fillStyle = col; g.fillRect(left ? x + w / 2 - 6 : x - w / 2, y - 2.5, 6, 5);
    }
    if (trend) { g.strokeStyle = "#7CFF9A"; g.lineWidth = 3; g.beginPath(); g.moveTo(x + (left ? w / 2 - 2 : -w / 2 + 2), cy); g.lineTo(x + (left ? w / 2 - 2 : -w / 2 + 2), cy - trend / step * pps); g.stroke(); }
    g.restore();
    // current value box
    g.fillStyle = "#0a0e14"; g.strokeStyle = "#fff"; g.lineWidth = 1.5;
    roundRect(g, x - w / 2 - 4, cy - 14, w + 8, 28, 4); g.fill(); g.stroke();
    g.fillStyle = "#fff"; g.font = "700 15px ui-monospace, Consolas, monospace"; g.textAlign = "center"; g.textBaseline = "middle";
    g.fillText(Math.round(val), x, cy);
    g.font = "600 10px system-ui"; g.fillStyle = "#9fb3c8"; g.fillText(unit, x, cy - h / 2 - 9); g.textAlign = "left";
  }
  heading(cx, y, w, psi, bug) {
    const g = this.g, hdg = ((psi / D) % 360 + 360) % 360, ppd = w / 70;
    g.save(); g.fillStyle = "rgba(10,14,20,0.55)"; roundRect(g, cx - w / 2, y - 12, w, 28, 6); g.fill();
    g.beginPath(); g.rect(cx - w / 2, y - 12, w, 28); g.clip();
    g.strokeStyle = "#cfd8e3"; g.fillStyle = "#e8eef5"; g.font = "11px ui-monospace, Consolas, monospace"; g.textAlign = "center"; g.textBaseline = "middle";
    for (let d = Math.floor(hdg / 5) * 5 - 40; d <= hdg + 40; d += 5) {
      const x = cx + (d - hdg) * ppd, dd = ((d % 360) + 360) % 360;
      g.beginPath(); g.moveTo(x, y - 12); g.lineTo(x, y - (dd % 10 === 0 ? 4 : 8)); g.stroke();
      if (dd % 10 === 0) g.fillText(({ 0: "N", 90: "E", 180: "S", 270: "W" })[dd] ?? String(dd / 10).padStart(2, "0"), x, y + 6);
    }
    if (bug !== null && bug !== undefined) {           // selected heading / course bug (magenta)
      let d = ((bug / D - hdg) % 360 + 540) % 360 - 180;
      const bx = cx + Math.max(-35, Math.min(35, d)) * ppd;
      g.fillStyle = "#e06cff"; g.fillRect(bx - 5, y + 10, 10, 6);
    }
    g.restore();
    g.fillStyle = "#ffd84d"; g.beginPath(); g.moveTo(cx, y - 12); g.lineTo(cx - 6, y - 20); g.lineTo(cx + 6, y - 20); g.fill();
    g.font = "700 12px ui-monospace, Consolas, monospace"; g.textAlign = "center"; g.fillStyle = "#fff";
    g.fillText(String(Math.round(hdg) % 360).padStart(3, "0") + "°", cx, y - 28); g.textAlign = "left";
  }
  vsi(x, cy, size, fpm) {
    const g = this.g, h = size * 0.8, clamp = Math.max(-2000, Math.min(2000, fpm));
    g.fillStyle = "rgba(10,14,20,0.55)"; roundRect(g, x - 14, cy - h / 2, 28, h, 6); g.fill();
    g.strokeStyle = "#7CFF9A"; g.lineWidth = 4; g.beginPath(); g.moveTo(x, cy); g.lineTo(x, cy - clamp / 2000 * h / 2); g.stroke();
    g.fillStyle = "#e8eef5"; g.font = "10px ui-monospace, Consolas, monospace"; g.textAlign = "center";
    g.fillText(`${Math.round(fpm / 10) * 10}`, x, cy + h / 2 + 10); g.fillText("FPM", x, cy - h / 2 - 8); g.textAlign = "left";
  }
  controls(x, y, s, st) {
    const g = this.g;
    g.fillStyle = "rgba(10,14,20,0.55)"; roundRect(g, x - 10, y - 18, s + 20, s + 40, 8); g.fill();
    g.strokeStyle = "rgba(255,255,255,0.35)"; g.lineWidth = 1; g.strokeRect(x, y, s, s);
    g.beginPath(); g.moveTo(x + s / 2, y); g.lineTo(x + s / 2, y + s); g.moveTo(x, y + s / 2); g.lineTo(x + s, y + s / 2); g.stroke();
    const px = x + s / 2 + st.stick[0] * s / 2, py = y + s / 2 + st.stick[1] * s / 2;
    g.fillStyle = "#ffd84d"; g.beginPath(); g.arc(px, py, 6, 0, 2 * Math.PI); g.fill();
    g.fillStyle = "#4dd2ff"; g.fillRect(x + s / 2 + st.pedal * s / 2 - 3, y + s + 6, 6, 8);
    g.fillStyle = "#9fb3c8"; g.font = "600 10px system-ui"; g.fillText("STICK / RUDDER", x, y - 7);
  }
}

// Split text into lines no wider than max, in the current font.
function wrapText(g, text, max) {
  const lines = [""];
  for (const word of text.split(" ")) {
    const next = lines[lines.length - 1] ? `${lines[lines.length - 1]} ${word}` : word;
    if (lines[lines.length - 1] && g.measureText(next).width > max) lines.push(word); else lines[lines.length - 1] = next;
  }
  return lines;
}
function roundRect(g, x, y, w, h, r) { g.beginPath(); g.roundRect(x, y, w, h, r); }
