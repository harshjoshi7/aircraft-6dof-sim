// Regression checks for web/js/aplogic.js: autoland completion rule and AP target-field parsing.
//   node tests/js/check_aplogic.mjs     (exit code 1 on failure)
import { AUTOLAND_STOP, stopTimer, AP_TARGET, parseTarget, REVERSED_FLOW, reversedFlowTimer, seededRandom } from "../../web/js/aplogic.js";

let fails = 0, n = 0;
const ok = (c, name) => { n++; if (!c) fails++; console.log(`${c ? "PASS" : "FAIL"}  ${name}`); };
const DT = 1 / 240, ALL = ["left", "nose", "right"];
const hold = (seq) => { let t = 0, done = null; seq.forEach((s, i) => { t = stopTimer(t, { ...s, dt: DT }); if (done === null && t >= AUTOLAND_STOP.HOLD) done = i; }); return done; };
const repeat = (s, k) => Array.from({ length: k }, () => s);
const steps = s => Math.round(s / DT);

// completion uses ground speed: a 20 kt wind (10.3 m/s airspeed at rest) no longer blocks it
const near = (a, b) => a !== null && Math.abs(a - b) <= 1;      // within one 1/240 s step (time is summed in floating point)
ok(near(hold(repeat({ wheels: ALL, groundSpeed: 0.001 }, steps(3))), steps(AUTOLAND_STOP.HOLD) - 1), "at rest on three wheels: completes after the hold time (to one step)");
ok(hold(repeat({ wheels: ALL, groundSpeed: 0.29 }, steps(3))) !== null, "slow creep below 0.3 m/s counts as stopped");
ok(hold(repeat({ wheels: ALL, groundSpeed: 0.37 }, steps(300))) === null, "steady 0.37 m/s creep (20 kt tailwind case) does not count");
ok(hold(repeat({ wheels: [], groundSpeed: 0 }, steps(10))) === null, "airborne with zero ground speed: never");
ok(hold(repeat({ wheels: ["left", "right"], groundSpeed: 0 }, steps(10))) === null, "main wheels only (nose up): never");
// bounce: contact lost for one step every 1.5 s
const bounce = []; for (let i = 0; i < 10; i++) { bounce.push(...repeat({ wheels: ALL, groundSpeed: 0 }, steps(1.5))); bounce.push({ wheels: [], groundSpeed: 0 }); }
ok(hold(bounce) === null, "bouncing every 1.5 s: never (timer restarts on every loss of contact)");
ok(hold([...bounce, ...repeat({ wheels: ALL, groundSpeed: 0 }, steps(2.5))]) !== null, "after the bounces stop: completes");
// a moving rollout that slows down
const roll = []; for (let v = 30; v > 0; v -= 0.02) roll.push({ wheels: ALL, groundSpeed: v }); roll.push(...repeat({ wheels: ALL, groundSpeed: 0.0 }, steps(3)));
const i = hold(roll), firstSlow = roll.findIndex(s => s.groundSpeed < AUTOLAND_STOP.V);
ok(near(i, firstSlow + steps(AUTOLAND_STOP.HOLD) - 1), "decelerating rollout: completes 2 s after the speed drops below 0.3 m/s");

// target fields
const P = (raw, r, bad = false) => parseTarget(raw, bad, r);
ok(P("", AP_TARGET.alt) === null && P("   ", AP_TARGET.alt) === null, "blank altitude rejected (was 0 ft)");
ok(P("", AP_TARGET.spd) === null, "blank speed rejected (was clamped to 55 kt)");
ok(P("", AP_TARGET.hdg) === null, "blank heading rejected (was 000)");
ok(P("0", AP_TARGET.alt) === 0 && P("0", AP_TARGET.hdg) === 0, "an entered 0 is a value for altitude and heading");
ok(P("0", AP_TARGET.spd) === null && P("30", AP_TARGET.spd) === null && P("200", AP_TARGET.spd) === null, "speed outside 55-140 kt rejected");
ok(P("4200", AP_TARGET.alt) === 4200 && P(" 90 ", AP_TARGET.spd) === 90 && P("360", AP_TARGET.hdg) === 360, "valid values accepted");
ok(P("-500", AP_TARGET.alt) === null && P("25000", AP_TARGET.alt) === null, "altitude outside 0-20000 ft rejected");
ok(P("abc", AP_TARGET.alt) === null && P("1e400", AP_TARGET.alt) === null && P("NaN", AP_TARGET.alt) === null, "non-numeric and non-finite rejected");
ok(P("", AP_TARGET.alt, true) === null, "browser bad-input flag rejected");
// reversed airflow on the ground (tailwind outside the aerodynamic model)
const rf = seq => { let t = 0, at = null; seq.forEach((s, k) => { t = reversedFlowTimer(t, { ...s, dt: DT }); if (at === null && t >= REVERSED_FLOW.HOLD) at = k; }); return at; };
ok(near(rf(repeat({ wheels: ALL, uAir: -3.4, airspeed: 3.4 }, steps(3))), steps(REVERSED_FLOW.HOLD) - 1), "air from behind on three wheels: reported after 2 s");
ok(rf(repeat({ wheels: ALL, uAir: 3.4, airspeed: 3.4 }, steps(5))) === null, "headwind on the ground: not reported");
ok(rf(repeat({ wheels: ALL, uAir: -0.5, airspeed: 0.5 }, steps(5))) === null, "calm air, tiny reverse flow below 1 m/s: not reported");
ok(rf(repeat({ wheels: ["left", "right"], uAir: -5, airspeed: 5 }, steps(5))) === null, "not on all three wheels: not reported");
const r1 = seededRandom(7), r2 = seededRandom(7), r3 = seededRandom(8), a1 = [r1(), r1(), r1()], a2 = [r2(), r2(), r2()];
ok(a1.every((v, k) => v === a2[k] && v >= 0 && v < 1) && a1[0] !== r3(), "seeded random source: repeatable, in [0, 1), seed-dependent");
console.log(`\n${n - fails}/${n} checks passed`);
process.exit(fails ? 1 : 0);
