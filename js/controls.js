// Pilot inputs from keyboard, mouse-yoke or gamepad, as normalised stick (-1..1), pedals (-1..1),
// throttle (0..1), brake (0..1) and elevator trim [rad].
export class PilotInput {
  constructor(el) {
    this.keys = new Set();
    this.keyOf = new Map();   // physical code -> character it produced (layout-aware throttle keys)
    this.stick = [0, 0];      // [roll right +, pull back +]
    this.pedal = 0;           // right pedal +
    this.throttle = 0;
    this.brake = 0;
    this.trim = 0;
    this.mouseYoke = false; this.mouse = [0, 0];
    this.events = [];         // discrete actions for the app
    addEventListener("keydown", e => {
      if (e.target.closest && e.target.closest("input, select, textarea")) return;
      if (!this.keys.has(e.code)) this.onPress(e.code);
      this.keys.add(e.code); this.keyOf.set(e.code, e.key);
      if (["ArrowUp", "ArrowDown", "ArrowLeft", "ArrowRight", "Space", "PageUp", "PageDown"].includes(e.code)) e.preventDefault();
    });
    addEventListener("keyup", e => { this.keys.delete(e.code); this.keyOf.delete(e.code); });
    addEventListener("blur", () => { this.keys.clear(); this.keyOf.clear(); });
    el.addEventListener("mousemove", e => { this.mouse = [e.clientX / innerWidth * 2 - 1, e.clientY / innerHeight * 2 - 1]; });
  }
  onPress(code) {
    const map = { KeyC: "camera", KeyP: "pause", KeyR: "reset", KeyY: "approach", KeyG: "gear", KeyH: "help", KeyM: "mouse", KeyV: "hud", KeyZ: "autopilot" };
    if (map[code]) this.events.push(map[code]);
    if (code === "KeyM") this.mouseYoke = !this.mouseYoke;
  }
  update(dt) {
    const k = c => this.keys.has(c);
    const axis = (neg, pos) => (pos.some(k) ? 1 : 0) - (neg.some(k) ? 1 : 0);
    // keyboard: deflection ramps toward the key's direction at 1.4 /s (full travel in ~0.7 s);
    // returning to centre, or reversing through zero, uses the faster 3 /s
    const ramp = (cur, tgt) => {
      const rate = tgt === 0 || tgt * cur < 0 ? 3 : 1.4;
      return cur + Math.max(-rate * dt, Math.min(rate * dt, tgt - cur));
    };
    const roll = axis(["ArrowLeft", "KeyA"], ["ArrowRight", "KeyD"]);
    const pitch = axis(["ArrowUp", "KeyW"], ["ArrowDown", "KeyS"]);
    const yaw = axis(["KeyQ"], ["KeyE"]);
    let gp = null;
    for (const p of (navigator.getGamepads ? navigator.getGamepads() : [])) if (p && p.connected) { gp = p; break; }
    this.gamepad = !!gp;
    const dz = v => (Math.abs(v) < 0.06 ? 0 : v);
    if (gp) {
      this.stick = [dz(gp.axes[0] || 0), dz(gp.axes[1] || 0)];
      this.pedal = dz(gp.axes[2] || 0);
      this.throttle = Math.min(1, Math.max(0, this.throttle - dz(gp.axes[3] || 0) * 0.6 * dt));
      this.brake = gp.buttons[6] ? gp.buttons[6].value : 0;
      if (gp.buttons[0] && gp.buttons[0].pressed && !this._a) this.events.push("camera");
      this._a = gp.buttons[0] && gp.buttons[0].pressed;
    }
    if (!gp || roll || pitch || yaw) {
      if (this.mouseYoke) this.stick = [dz(this.mouse[0]) * 1.1, dz(this.mouse[1]) * 1.1].map(v => Math.max(-1, Math.min(1, v)));
      else this.stick = [ramp(this.stick[0], roll), ramp(this.stick[1], pitch)];
      this.pedal = ramp(this.pedal, yaw);
    }
    // Throttle keys follow the character typed ("+"/"=" up, "-" down), so on ISO layouts where
    // "+" sits on the physical ] key it is throttle, not nose-down trim. Trim uses the [ and ]
    // positions only when they do not produce a throttle character.
    const THR = ["+", "=", "-", "_"];
    const ch = new Set(this.keyOf.values());
    const trimKey = c => k(c) && !THR.includes(this.keyOf.get(c));
    if (ch.has("+") || ch.has("=") || k("NumpadAdd") || k("PageUp")) this.throttle = Math.min(1, this.throttle + 0.45 * dt);
    if (ch.has("-") || ch.has("_") || k("NumpadSubtract") || k("PageDown")) this.throttle = Math.max(0, this.throttle - 0.45 * dt);
    if (trimKey("BracketLeft")) this.trim -= 2.5 * Math.PI / 180 * dt;      // nose-up trim (TE up)
    if (trimKey("BracketRight")) this.trim += 2.5 * Math.PI / 180 * dt;
    this.trim = Math.max(-10 * Math.PI / 180, Math.min(10 * Math.PI / 180, this.trim));
    if (!gp || !this.brake) this.brake = k("KeyB") || k("Space") ? 1 : 0;
    const ev = this.events; this.events = []; return ev;
  }
}
