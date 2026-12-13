# Aircraft 6-DOF flight simulator (North American Navion)

**[Live 3D Simulator](https://harshjoshi7.github.io/aircraft-6dof-sim/)** ·
**[Telemetry Replay Viewer](https://harshjoshi7.github.io/aircraft-6dof-sim/replay.html)**

A nonlinear six-degree-of-freedom flight simulator that you can **fly yourself in 3D** over real
terrain, from real runways. The flight model is verified against exact solutions and an
independent textbook linear model.

- **Fly it:** a browser simulator (Three.js) with streamed satellite imagery and elevation,
  real runway layouts from OurAirports, a physically based sky with a real sun position, cumulus
  clouds, wind and turbulence, runway lights and working PAPI. Keyboard, mouse-yoke or gamepad;
  chase, cockpit, tower and orbit cameras; a primary-flight-display overlay; graded touchdowns;
  and a CSV flight recorder.
- **Let it fly itself:** a classical flight control system (yaw damper, attitude hold, HDG,
  ALT, autothrottle, flight director) and a crosswind ILS autoland: press `Y` for a 3 nm final,
  click **ILS APR**, and it flies the approach, flare, decrab, touchdown and rollout hands-off.
- **Analyse it (Python):** trim, numerical linearisation, modal analysis and scripted
  manoeuvres, with a [replay page](web/replay.html) for the validated time histories.
- **The same physics in both:** the browser flight model and autopilot are line-by-line ports
  of the Python code, and automated checks show they reproduce the Python trajectories, open
  and closed loop.

The aircraft is the North American Navion, a four-seat general-aviation aircraft, using the
stability derivatives published in Nelson's *Flight Stability and Automatic Control*.

![Three nm final to runway 08 at Innsbruck](results/simulator_innsbruck.png)

## Quick start

```powershell
python -m venv .venv
.venv\Scripts\python.exe -m pip install -r requirements.txt
.venv\Scripts\python.exe -m pip install -e .   # optional: installs the sixdof package (pyproject.toml)
.venv\Scripts\python.exe validate.py        # verification cases, modes -> results/validation.md
.venv\Scripts\python.exe -m pytest -q       # the same cases as automated tests
.venv\Scripts\python.exe run_scenarios.py   # fly the manoeuvres -> results/*.csv, web/data.js
```

**Fly the simulator.** The page uses JavaScript modules, so serve the `web` folder rather than
opening the file directly:

```powershell
.venv\Scripts\python.exe -m http.server 8767 --bind 127.0.0.1 --directory web
```

Then open http://127.0.0.1:8767 in Edge or Chrome. The live version is at
https://harshjoshi7.github.io/aircraft-6dof-sim/ (the `gh-pages` branch, published from `web/` with
`git subtree push --prefix web origin gh-pages`).
Internet access is needed for the map tiles and for Three.js (loaded from the jsDelivr CDN,
pinned to version 0.170.0). Press `H` in the simulator for the controls.

**Check the browser flight model against Python** (needs Node.js; also run by pytest):

```powershell
node tests/js/check_model.mjs              # -> results/js_port_check.md
```

## Physics and method

| Part | Model | Source |
|---|---|---|
| Equations of motion | Rigid body, flat non-rotating Earth, NED inertial frame. Body-axis force and moment equations with full inertia tensor (Ixz supported). Attitude as a quaternion (no gimbal lock); Euler 3-2-1 angles output only | Stevens, Lewis & Johnson, *Aircraft Control and Simulation*, Ch. 1; Etkin & Reid, *Dynamics of Flight*, Ch. 4 |
| Aerodynamics | Linear stability-derivative build-up in alpha, beta, hat-rates (p b/2V, q c/2V, r b/2V), alpha-dot and control deflections. Lift and drag in the stability frame, rotated to body axes by alpha | Nelson Ch. 2-5 |
| Drag | Parabolic polar CD = CDp + K CL^2, with K and CDp chosen to reproduce **both** tabulated values CD = 0.05 at CL = 0.41 and CD_alpha = 0.33 (K = 0.0906, CDp = 0.0348) | Derived from Nelson Table B.1 |
| alpha-dot terms | Implicit in the equations; solved in two passes (translational accelerations, then alpha-dot, then moments), iterated to convergence when CL_alpha_dot is nonzero | |
| Zero airspeed | Dynamic pressure is zero, so the aerodynamic terms vanish; hat-rate and sideslip normalisations use a unit speed and alpha-dot is 0 when u = w = 0, so the derivative stays finite at standstill. Arithmetic at nonzero speed is unchanged | |
| Thrust | Constant, along body x, set by trim (C_Tu = 0) | Assumption |
| Atmosphere | ISA troposphere | U.S. Standard Atmosphere 1976 |
| Integration | DOP853 (8th-order Runge-Kutta), rtol = atol = 1e-9, max step 0.05 s | SciPy |
| Trim | Wings level, gamma = 0; solves alpha, elevator and thrust so that u_dot = w_dot = q_dot = 0 | |
| Linearisation | Central-difference Jacobian of the full nonlinear model in [u, v, w, p, q, r, phi, theta, psi] | |
| Independent linear model | Dimensional derivatives and state matrices written directly from the textbook small-perturbation equations, in a separate code path. General in CL_alpha_dot ((1 - Z_wdot) scaling of the w equation) and Ixz (primed roll/yaw derivatives from the coupled inertia inverse) | Nelson Ch. 4 (Table 4.2) and Ch. 5; Etkin & Reid Ch. 4-5 |

### Aircraft data

Nelson, *Flight Stability and Automatic Control*, 2nd ed., Appendix B, Table B.1 and Fig. B.1.
Nelson's data come from Teper (STI TR 176-1, 1969) and Heffley & Jewell (NASA CR-2144, 1972).

- **Mass and geometry:** W = 2750 lb, S = 184 ft^2, b = 33.4 ft, c = 5.7 ft;
  Ix = 1048, Iy = 3000, Iz = 3530 slug ft^2, Ixz = 0. The reference condition is sea level,
  M = 0.158.
- **Derivatives:** all per rad, as tabulated. The code converts everything to SI with exact
  factors.

**Data note (please check against your copy):** the scanned table I read prints Cn_beta as
**-0.071**. A negative Cn_beta means static directional instability. That contradicts the
Navion's flying qualities and the signs of the neighbouring entries, so the simulator uses
**+0.071**. This is the only value changed from the printed table.

**Reference speed:** at Nelson's M = 0.158 at sea level, W/(qS) = 0.404 rather than the
tabulated 0.41 (1.4% apart). The simulator trims at V = 53.381 m/s, the speed where CL = 0.41
exactly. The tabulated derivatives then apply at their own reference point, and trim is
alpha = 0, elevator = 0.

## Verification and validation

`validate.py` writes [`results/validation.md`](results/validation.md). **62 of 62 cases pass**
(41 open-loop model cases, 21 closed-loop flight-control cases, section 4).

**1. Rigid-body dynamics against exact solutions**

| Case | Result |
|---|---|
| Torque-free axisymmetric body: transverse rate precesses at (I3-I1)/I1 omega3 (Goldstein, *Classical Mechanics*, Sec. 5.6) | error below 2e-14 after 10 s |
| Torque-free asymmetric body with products of inertia: kinetic energy, inertial angular momentum and quaternion norm conserved over 30 s | relative drift 5e-11, 1e-10, 8e-13 |
| Constant roll, pitch and yaw rate: attitude grows linearly | error 2e-16 |
| Ballistic flight under gravity only | error 1e-15 |

**2. Nonlinear model against the independent textbook linear model**

| Case | Result |
|---|---|
| Trim alpha, elevator, thrust (= W CD/CL = 1491.78 N) | exact to 1e-16 |
| Longitudinal and lateral state matrices: numerical Jacobian vs analytic matrices | max difference 1.6e-11 and 3e-14 (relative to max entry) |
| All five mode eigenvalues | agree to 4e-11 |
| Longitudinal/lateral decoupling at symmetric trim | exactly zero |
| Response to a 0.2 deg, 1 s elevator pulse: nonlinear q(t) vs exact linear response | RMS difference 0.14% of peak (1.40e-3) |
| Same checks on a synthetic Navion copy with Ixz = 0.12 Ix and CL_alpha_dot = 1.7 | state matrices agree to 1.5e-11 and 3.1e-14; pulse RMS difference 0.14% of peak |
| Zero airspeed (parked) and pure sideways motion, both aircraft | derivative finite; at V = 0 only gravity acts (w_dot = g exactly) |

The elevator pulse is integrated in two segments, before and after the step at 1 s, so no
adaptive DOP853 step straddles the input discontinuity. The generalised check matters: with
the earlier CL_alpha_dot = 0, Ixz = 0 formulas the synthetic aircraft's matrices differ by
1.2e-2 (longitudinal) and 5.6e-3 (lateral).

One modelling difference had to be reconciled. The parabolic polar implies a small drag
derivative with pitch rate (CD_q = 2 K CL0 CL_q, giving X_q = -0.110 m/s per rad/s), which
textbook tables neglect. It is included in the analytic matrix so the two code paths describe
the same aircraft.

![Linear vs nonlinear](results/linear_vs_nonlinear.png)

The 5 deg pulse (right) shows the first visible nonlinear departure, in the phugoid.

**3. Classical mode approximations (sanity checks; these approximations have limited accuracy)**

| Mode | Exact | Approximation | Difference |
|---|---|---|---|
| Short period wn / zeta | 3.555 rad/s / 0.699 | 3.586 / 0.695 | 0.9% / 0.6% |
| Phugoid wn (Lanchester sqrt(2) g/u0) | 0.2156 rad/s | 0.2598 | 17% (known to over-predict) |
| Phugoid zeta ((1/sqrt 2) CD/CL) | 0.0788 | 0.0862 | 8.7% |
| Roll subsidence (L_p) | -8.390 1/s | -8.357 | 0.4% |
| Spiral (-E/D small-root approximation) | -0.00823 1/s | -0.00910 | 9.6% |
| Dutch roll wn / zeta (2-DOF) | 2.385 rad/s / 0.203 | 2.167 / 0.233 | 10% / 13% |

**4. Closed-loop flight control system** (see [Flight control system](#flight-control-system))

| Case | Result |
|---|---|
| Dutch-roll damping, washout yaw damper on (linear lateral model + washout state) | 0.203 open loop -> **0.652** (requirement > 0.50); wn 2.39 -> 2.31 rad/s; all roots stable |
| HDG +30 deg and ALT +50 m selected together at 53.381 m/s (nonlinear, RK4 1/240 s, 120 s) | altitude error 3.3e-4 m, heading error 4e-14 deg, airspeed error 3.5e-4 m/s; overshoot 0.23 m; inside 0.5 m / 0.2 deg from 26.2 s; no NaNs; surfaces still to 1.4e-3 deg over the last 30 s |
| ALT +300 m with HDG +150 deg (both outer loops saturated for a long time) | max elevator 1.5 deg (stop 25), max pitch 4.4 deg, max bank 25.3 deg (limit 25), overshoot 0.12 m, error 6e-4 m at 180 s |
| ILS from 3 nm final, 10 kt 90 deg crosswind, to main-wheel contact | **0.79 m** from the centreline (requirement < 3 m), sink **0.58 m/s = 114 ft/min** (requirement < 1.5 m/s), 1.08 deg crab left, 3.9 deg bank (wing low), localiser deviation below 0.04 m after 60 s, touchdown 156 m past the aiming point |

These are requirement checks of a controller designed for this model, not evidence about a real
Navion autopilot. Extra runs of the same autoland (not part of `validate.py`): calm air 0.57 m/s
on the centreline; crosswind from the left 0.58 m/s, 0.79 m (mirror image); 15 kt 0.61 m/s,
1.19 m, with 5.95 deg bank at touchdown, at the 6 deg flare bank limit.

What this does **not** prove: the comparisons check the equations, the implementation and their
consistency with the published derivatives. They are not a comparison with Navion flight-test
data, and the simulator is only as accurate as the linear derivative model behind it.

## Results

Navion modes at sea level, 53.38 m/s (from the linearised nonlinear model):

| Mode | Eigenvalue [1/s] | wn [rad/s] | zeta | Period [s] | Time to half amplitude [s] |
|---|---|---|---|---|---|
| Short period | -2.4837 +/- 2.5437j | 3.555 | 0.699 | 2.47 | 0.28 |
| Phugoid | -0.0170 +/- 0.2149j | 0.216 | 0.079 | 29.2 | 40.8 |
| Dutch roll | -0.4840 +/- 2.3358j | 2.385 | 0.203 | 2.69 | 1.43 |
| Roll subsidence | -8.390 | | | | 0.083 |
| Spiral | -0.00823 (stable) | | | | 84.2 |

All modes are stable, and the spiral is very slowly convergent.

Scenarios flown by `run_scenarios.py` (nonlinear; telemetry in `results/*.csv` and `web/data.js`, all six viewable in the [replay page](web/replay.html)):

| Scenario | Duration | Key results |
|---|---|---|
| Elevator doublet +/-2 deg | 90 s | Short-period transient, then a lightly damped phugoid; height within +/-3.2 m, nz 0.61-1.40 |
| Aileron pulse 5 deg, 1.5 s | 60 s | Bank to 21.6 deg, which then decays slowly (spiral mode); 35 m height loss |
| Rudder doublet +/-5 deg | 20 s | Dutch-roll oscillation, bank within +/-7 deg |
| Released from a 60 deg bank, controls fixed | 120 s | Nonlinear spiral-and-dive: the stable spiral rolls out from 60 to 14 deg bank, speed peaks at 76.9 m/s and height loss reaches 209 m |
| Autopilot: HDG +30 deg, ALT +50 m, SPD hold (closed loop, RK4 1/240 s) | 120 s | Captures 30.000 deg and +50.00 m at 53.381 m/s; 0.23 m altitude overshoot |
| ILS approach from 3 nm, 10 kt crosswind (closed loop) | 160 s | 8.2 deg crab on the localiser, flare from 12 m, decrab, main-wheel contact 0.80 m left of the centreline at 0.58 m/s |

![Scenarios](results/scenarios.png)

## Flight control system

[`sixdof/autopilot.py`](sixdof/autopilot.py) is the reference implementation;
[`web/js/autopilot.js`](web/js/autopilot.js) is a line-by-line port. The plant code
(`sixdof/model.py`, `web/js/physics.js`) is unchanged open loop: the autopilot only reads a
sensor set (attitude, rates, airspeed, inertial velocity, position, main-wheel height) and
writes elevator, aileron, rudder, throttle and brake. It is a cascaded inner/outer-loop design
in the style of Nelson Ch. 8:

| Loop | Law | Notes |
|---|---|---|
| Yaw damper (always on with the AP) | dr = 0.35 (r - r_washout), washout tau = 2 s | Washout passes steady turn rate, so it does not fight coordinated turns. Gain from the root locus of the linear lateral model |
| Roll attitude (ROL) | da = -0.5 (phi_cmd - phi) + 0.05 p | phi_cmd within +/-25 deg, rate-limited to 5 deg/s |
| Pitch attitude (PIT) | de = -(2.0 e_theta + I) + 0.6 q, dI/dt = 0.6 e_theta | theta_cmd within -10..+15 deg, rate-limited to 3 deg/s; integrator starts at -de, so engaging is bumpless |
| HDG | phi_cmd = 1.5 wrap(psi_sel - psi) | |
| ALT | hdot_cmd = 0.15 (h_sel - h), within +/-3 m/s; theta_cmd = I + 0.02 (hdot_cmd - hdot) | vertical-speed loop with integral |
| SPD (autothrottle) | throttle = 0.08 (V_sel - V) + I, dI/dt = 0.02 (V_sel - V), 0..1 | uses the browser engine model, mirrored in `sixdof/engine.py` |
| LOC | chi_cmd = course - 0.004 c (within 25 deg); phi_cmd = 1.5 wrap(chi_cmd - chi) | Tracks the **ground track**, not the heading, so the aircraft crabs into a crosswind with no steady centreline offset |
| G/S | hdot_cmd = -V_g tan 3 deg + 0.25 (h_gs - h) | 3 deg path to the runway aiming point (300 m past the threshold), 70 kt |
| FLARE (below 12 m main-wheel height) | hdot_cmd = -(h_w / tau_f + 0.4); tau_f set at flare entry for a continuous command; pitch feedforward of the commanded path-angle change, led by 1.5 s | Autothrottle holds speed to 2 m, then retards to idle. Rudder blends from the yaw damper to runway-heading alignment (decrab), dr = 8 (psi - course) + 3 r, between 9 m and 2 m; bank limited to 6 deg (wing low) |
| ROLLOUT (main-gear weight on wheels) | nose lowered over 2 s, wings level, rudder/nose-wheel steering on cross-track and heading error, brakes ramp to 0.35 | Browser only: the Python model has no landing gear |

Every PI loop uses conditional integration (no integration while its output is saturated in the
direction the error pushes it). When the AP is re-engaged with the flight director already on,
the integrators restart from the current attitude and controls, so there is no elevator step.

Design notes. Feeding back vertical speed through pitch removes short-period damping, because
hdot contains the fast w response. The linear closed-loop analysis put the limit at a feedback
gain of about 0.1 rad per m/s, and the nonlinear runs agreed. The flare therefore uses a modest
feedback gain plus feedforward. The first flare designs touched down at 1.0-1.9 m/s because
retarding the throttle at 12 m bled speed (36 -> 31 m/s), so the pitch-up went into angle of
attack, not path. Keeping the autothrottle on to 2 m fixed that. The flare law's 0.4 m/s target
is lower than the 0.58 m/s achieved, because the vertical loop lags. Removing an 8 deg crab in
the last seconds needs a brisk yaw; blending the decrab in from 9 m with yaw-rate damping keeps
the peak body rates near 5 deg/s (7.8 deg/s with an earlier 6 m blend).

**Using it in the simulator.** The panel's Autopilot section has `AP` (also key `Z`), `FD`
(magenta flight-director bars), `HDG`, `ALT`, `SPD` and `ILS APR`. Targets start at the current
heading, altitude and speed and can be typed in. `ILS APR` engages the AP and flies a synthetic
ILS to the selected runway end. The HUD shows a flight-mode annunciator (throttle | lateral |
vertical, for example `SPD 70KT | LOC | G/S`, then `IDLE | LOC | FLARE` and
`IDLE | ROLLOUT | ROLLOUT`) and magenta bugs for the selected speed, altitude and heading.
Moving the stick past 0.35 of its travel disconnects the AP (amber `AP DISENGAGED`; the FD
stays on) and hands the last elevator position to the trim.
Typed targets are checked before use. A blank, non-numeric or out-of-range entry is rejected and
the previous target and mode stay. The ranges are heading 0-360°, altitude 0-20,000 ft and speed
55-140 kt. An entered 0 is a valid value.

The autoland ends ("Autoland complete", AP and FD off, reported once) when all three wheels
have been on the ground continuously for 2 s with a ground speed below 0.3 m/s. Ground speed is
used, not airspeed, so a steady wind does not hold the AP in ROLLOUT. A bounce restarts the 2 s
hold. A stop off the paved runway is reported as "Stopped off the runway" instead. The rule is
in `web/js/aplogic.js` and is tested by `tests/js/check_aplogic.mjs`.

**Tailwind on the ground is outside the flight model.** Once the aircraft is slower than the tailwind, the air reaches it from behind. The aerodynamic model (Nelson's linear stability derivatives) is then evaluated near an angle of attack of 180°. There it gives CL ≈ 14 and CD ≈ 18, pushing the aircraft forward with about 2 kN; a real 20 kt tailwind pushes a stopped light aircraft with roughly 0.1–0.2 kN. The smoothed tyre friction (no static friction) can only resist that push while sliding, so with 20 kt from behind and autoland braking the aircraft creeps at about 0.37 m/s and does not stop. This is a model-validity limit, not a measured behaviour.

When all three wheels are down and the air comes from behind for 2 s, the simulator shows "Tailwind: outside the flight model". Autoland then stays in ROLLOUT and reports no stop. Head- and crosswind landings are not affected. Use headwind or crosswind runways for autoland; the 3 nm final starts with the wind you set.

**Parking brake.** When autoland stops the aircraft it sets the parking brake (HUD: `BRK PARK`) and hands over. While it is set, each main wheel is held to the point where it stopped by the tyre's horizontal stiffness (100 kN/m per wheel, assumed) up to the full braking friction; beyond that it slides. This is static friction, which the smoothed rolling friction lacks. It holds the aircraft in 10 and 20 kt tailwinds and at full throttle. At 30 kt the non-physical reversed-flow push of the linear model exceeds full braking, so the aircraft still slides; that case is outside the flight model. Advancing the throttle releases the brake.

Turbulence uses `Math.random`. Add `?seed=N` to the page address (for example `index.html?seed=1`) for a repeatable gust sequence.

Browser check (headless Edge, Innsbruck runway 08, `Y` then `ILS APR`, crosswind 10 kt from 90
deg right): touchdown 117 ft/min, on the centreline (0.0 m), 198 m past the aiming point;
rollout on the centreline (0.00 m); stopped 941 m along the 1995 m runway. With light
turbulence: 100 ft/min, 0.1 m. With 15 kt and moderate turbulence: 137 ft/min, 0.1 m. These
runs are a smoke test, not part of the automated checks.

## Interactive simulator

![Take-off from Innsbruck](results/simulator_takeoff.png)

### What is added for piloted flight

The browser model (`web/js/physics.js`) is the Python model plus the items below. These are
**assumptions** needed to fly from a runway; they are not from Nelson and are not validated
against Navion data.

| Addition | Model | Values (assumed) |
|---|---|---|
| Engine and propeller | Thrust = throttle x min(static cap x sigma, eta_p P lapse / V), with Gagg-Ferrar power lapse sigma - (1 - sigma)/7.55 | P = 205 hp (Continental E-185 take-off rating), eta_p = 0.80, static thrust 2.9 kN |
| Landing gear | Three spring-damper struts with tanh-smoothed rolling, braking and side friction; nose-wheel steering linked to the rudder pedals | Nose 1.9 m ahead of the CG, mains 0.35 m behind, track 2.6 m, 1.15 m below the CG; k = 40/70 kN/m; mu = 0.025 rolling, 0.55 braking, 0.7 side |
| Control travel | Elevator +/-25 deg, aileron +/-15 deg, rudder +/-25 deg; elevator trim +/-10 deg | |
| Wind and turbulence | Steady wind with a logarithmic profile near the ground, plus first-order Gauss-Markov gusts (time constant 2 s, sigma up to 4 m/s). Aerodynamics use the air-relative velocity, and alpha-dot uses the air-relative accelerations (v_dot + omega x w_body for a steady wind) | Simplified; not a Dryden or von Karman spectrum |
| Crash and touchdown logic | Checked at every 1/240 s physics step, so independent of the display refresh rate. Crash if airframe points touch the ground or sink rate exceeds 3.6 m/s (about 700 ft/min) at gear contact. Touchdowns are graded by the peak sink rate of the wheel(s) that touched first, over the first 0.25 s of contact, and by position relative to the aiming point | |
| Integration | Classical RK4 at a fixed 1/240 s step, in real time | |

The model is still linear in the aerodynamic derivatives, so **it cannot stall**. The HUD shows
an amber speed bug where the angle of attack reaches 12 deg, and a warning above it, to mark
where the linear model stops being credible.

### Browser model vs Python model

`node tests/js/check_model.mjs` writes [`results/js_port_check.md`](results/js_port_check.md).
**58 of 58 checks pass.**

| Check | Result (largest difference) |
|---|---|
| Trim at 53.381 m/s (thrust, alpha, elevator) | thrust within 1.3e-11 N of Python |
| All four Python scenarios replayed with RK4 at 5 ms, compared with the Python CSVs (DOP853, rtol 1e-9) | attitude 2.4e-6 deg, airspeed 4.0e-7 m/s, height 2.3e-6 m, position 5.9e-5 m |
| All four scenarios again at the real-time step of 1/240 s | attitude 2.4e-6 deg, airspeed 4.0e-7 m/s, height 2.3e-6 m, position 5.9e-5 m |
| Steady 15 m/s wind, 60 deg bank release, 60 s: motion relative to the air vs still air (Galilean invariance) | attitude 3.2e-11 deg, air-relative velocity 1.6e-11 m/s (before the alpha-dot wind correction: 1.65 deg and 0.79 m/s) |
| Closed loop: autopilot HDG +30 deg / ALT +50 m with autothrottle, `autopilot.js` + `physics.js` vs `autopilot.py` + `model.py`, RK4 1/240 s, 120 s | attitude 4.6e-14 deg, airspeed 3.6e-14 m/s, height 1.1e-14 m, position 5.7e-13 m, surface commands 1.7e-14 deg |
| Closed loop: crosswind ILS approach from 3 nm to main-wheel contact (LOC, G/S, flare, decrab, steady 10 kt crosswind) | 3210 samples; attitude 2.2e-11 deg, airspeed 1.4e-11 m/s, height 1.6e-11 m, position 1.6e-10 m, commands 5.3e-11 deg; JS touchdown 0.79 m, 0.58 m/s |
| Parked on the gear: strut loads sum to the weight; nose-wheel load matches the moment balance at the settled pitch angle (0.73 deg) | 1.1e-9 N and 4.8e-7 N |
| Engine model formulas | exact |

Tolerances are in `results/js_port_check.md`; the differences above are well inside them.

Derived from the assumed engine (information only): maximum level speed at sea level is
65.6 m/s (127 kt), and the speed at which alpha reaches 12 deg is 29.5 m/s (57 kt).

### Scenery and data sources

| Item | Source | Notes |
|---|---|---|
| Runways | [OurAirports](https://ourairports.com/data/) `runways.csv` (public domain), retrieved 10 Dec 2026 | Threshold coordinates, elevations, true headings, width and displaced thresholds for LOWI, KSFO (10R/28L), LXGB, NZQN and EGLC |
| Elevation | [AWS Terrain Tiles](https://registry.opendata.aws/terrain-tiles/) (open data; sources include SRTM, GMTED2010, NED and ETOPO1) | Terrarium PNG encoding. Sea level is clamped at 0 m (no bathymetry). The terrain is blended to the runway elevation within 300 m of the strip |
| Imagery | Esri World Imagery tile service | Attribution shown in the app. Check Esri's terms of use before any commercial use |
| Sky | Preetham analytic sky model (three.js `Sky`), sun position from date, latitude and local solar time | Sun position accurate to about 1 deg |
| Runway markings, lights, PAPI | Drawn by the app to the ICAO Annex 14 layout (simplified). PAPI units are set at 2.50, 2.83, 3.17 and 3.50 deg | |

Terrain streams as a quadtree of Web-Mercator tiles (zoom 9 to 17) refined around the camera,
with skirts to hide cracks. Positions use a local flat-Earth frame about the runway midpoint
(sinusoidal projection; distortion below 1% within the 80 km scenery). Earth curvature is drawn
as a d^2/2R drop so the horizon looks right. The flight model reads ground height from the
same vertex grids that are drawn, so the wheels touch what you see.

![Queenstown, Lake Wakatipu](results/simulator_queenstown.png)

## Limitations

- The aerodynamics are linear in the derivatives. There is no stall, no Mach or
  dynamic-pressure dependence of the derivatives, and no propeller slipstream or torque.
  Large-amplitude results (the 60 deg bank case) are a nonlinear rigid body driven by a linear
  aero model, not a stall- or high-alpha-capable model.
- Body axes are taken as the reference stability axes, so derivatives are not re-resolved at
  large alpha.
- Python model: thrust is constant in the open-loop cases; the closed-loop (autopilot) runs
  use the assumed engine model. It accepts an optional steady wind, but has no turbulence and
  no landing gear. The browser simulator adds an engine, landing gear, wind and turbulence (see
  above); those additions are assumptions and are not validated against Navion data.
- Autopilot: gains are hand-tuned for this model near 53 m/s cruise and the 70 kt approach,
  with perfect sensors and no actuator dynamics. The ILS is synthetic and geometric (no beam
  noise, no angular beam widening), with a fixed 3 deg glideslope to every runway end. The
  Python autoland check ends at main-wheel contact; flare-to-rollout with the gear is only
  smoke-tested in the browser. At 15 kt crosswind the touchdown bank reaches the 6 deg flare
  limit, so stronger crosswinds would need a different decrab strategy. The flight director and FMA are simplified, not a certified layout.
- No engine or actuator dynamics; no propeller torque, P-factor or slipstream; no flaps; the
  gear has no effect on drag.
- Flat, non-rotating Earth (fine for these short, low-speed flights).
- The simulator's terrain is as accurate as the open elevation data (roughly 30 m resolution
  in most places). Away from the runway, ground contact uses the drawn mesh, which is coarser
  far from the camera.
- The simulator needs an internet connection for map tiles and Three.js. Where terrain below
  the aircraft has not loaded yet (or the elevation service is down), the HUD shows AGL as
  "--" and the flight model has no ground to touch away from the runway; it never invents a
  flat surface. The camera and shadow fall back to the runway elevation.
- Single aircraft and flight condition. Adding another aircraft means adding one data block in
  `sixdof/aircraft.py`.

## Project layout

```
sixdof/aircraft.py     Navion data (Nelson Table B.1), unit conversion
sixdof/rigidbody.py    quaternion kinematics and 6-DOF equations
sixdof/model.py        stability-derivative aerodynamics, alpha-dot handling
sixdof/analysis.py     trim, linearisation, analytic linear model, modes, integration
sixdof/autopilot.py    flight control system: yaw damper, attitude, HDG, ALT, SPD, ILS autoland
sixdof/engine.py       engine/propeller thrust (as web/js/physics.js), closed-loop runs only
sixdof/validation.py   verification cases
run_scenarios.py       manoeuvres -> CSV, web/data.js, plots
web/index.html         interactive 3D simulator (Three.js)
web/js/physics.js      browser flight model (port of sixdof/ + engine, gear, wind)
web/js/autopilot.js    browser flight control system (port of sixdof/autopilot.py)
web/js/terrain.js      streamed elevation + imagery quadtree
web/js/runway.js       runway geometry, markings, lights, PAPI, terrain flattening
web/js/sky.js          sky, sun, clouds
web/js/aircraft3d.js   Navion 3D model with moving control surfaces
web/js/hud.js          primary flight display overlay, FMA, flight director, target bugs
web/js/controls.js     keyboard, mouse-yoke and gamepad input
web/replay.html        replay viewer for the validated Python scenarios
tests/js/check_model.mjs  browser model vs Python model
pyproject.toml         package metadata (pip install -e .) and pytest settings
.github/workflows/ci.yml  runs pytest and the browser-model check on push and pull request
```
