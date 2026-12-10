# Aircraft 6-DOF flight simulator with telemetry replay (North American Navion)

A modular, nonlinear six-degree-of-freedom rigid-body flight simulator. It covers:

- **trim** in steady level flight;
- **numerical linearisation** and modal (stability) analysis;
- **scripted manoeuvres**, exported as telemetry to an interactive **browser replay viewer**
  (chase view, ground track, time-history charts with hover readout).

The aircraft is the North American Navion, a four-seat general-aviation aircraft, using the
stability derivatives published in Nelson's *Flight Stability and Automatic Control*.

![Replay viewer](results/viewer.png)

## Quick start

```powershell
python -m venv .venv
.venv\Scripts\python.exe -m pip install -r requirements.txt
.venv\Scripts\python.exe validate.py        # verification cases, modes -> results/validation.md
.venv\Scripts\python.exe -m pytest -q       # the same cases as automated tests
.venv\Scripts\python.exe run_scenarios.py   # fly the manoeuvres -> results/*.csv, web/data.js
```

Open `web/index.html` in a browser. It is a static page (no server or install needed) and also
works on GitHub Pages.

## Physics and method

| Part | Model | Source |
|---|---|---|
| Equations of motion | Rigid body, flat non-rotating Earth, NED inertial frame. Body-axis force and moment equations with full inertia tensor (Ixz supported). Attitude as a quaternion (no gimbal lock); Euler 3-2-1 angles output only | Stevens, Lewis & Johnson, *Aircraft Control and Simulation*, Ch. 1; Etkin & Reid, *Dynamics of Flight*, Ch. 4 |
| Aerodynamics | Linear stability-derivative build-up in alpha, beta, hat-rates (p b/2V, q c/2V, r b/2V), alpha-dot and control deflections. Lift and drag in the stability frame, rotated to body axes by alpha | Nelson Ch. 2-5 |
| Drag | Parabolic polar CD = CDp + K CL^2, with K and CDp chosen to reproduce **both** tabulated values CD = 0.05 at CL = 0.41 and CD_alpha = 0.33 (K = 0.0906, CDp = 0.0348) | Derived from Nelson Table B.1 |
| alpha-dot terms | Implicit in the equations; solved exactly in two passes (translational accelerations, then alpha-dot, then moments) | |
| Thrust | Constant, along body x, set by trim (C_Tu = 0) | Assumption |
| Atmosphere | ISA troposphere | U.S. Standard Atmosphere 1976 |
| Integration | DOP853 (8th-order Runge-Kutta), rtol = atol = 1e-9, max step 0.05 s | SciPy |
| Trim | Wings level, gamma = 0; solves alpha, elevator and thrust so that u_dot = w_dot = q_dot = 0 | |
| Linearisation | Central-difference Jacobian of the full nonlinear model in [u, v, w, p, q, r, phi, theta, psi] | |
| Independent linear model | Dimensional derivatives and state matrices written directly from the textbook small-perturbation equations, in a separate code path | Nelson Ch. 4 (Table 4.2) and Ch. 5; Etkin & Reid Ch. 4-5 |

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

`validate.py` writes [`results/validation.md`](results/validation.md). **32 of 32 cases pass.**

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
| Response to a 0.2 deg, 1 s elevator pulse: nonlinear q(t) vs exact linear response | RMS difference 0.034% of peak |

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

Scenarios flown by `run_scenarios.py` (nonlinear; telemetry in `results/*.csv` and `web/data.js`):

| Scenario | Duration | Key results |
|---|---|---|
| Elevator doublet +/-2 deg | 90 s | Short-period transient, then a lightly damped phugoid; height within +/-3.2 m, nz 0.61-1.40 |
| Aileron pulse 5 deg, 1.5 s | 60 s | Bank to 21.6 deg, which then decays slowly (spiral mode); 35 m height loss |
| Rudder doublet +/-5 deg | 20 s | Dutch-roll oscillation, bank within +/-7 deg |
| Released from a 60 deg bank, controls fixed | 120 s | Nonlinear spiral-and-dive: the stable spiral rolls out from 60 to 14 deg bank, speed peaks at 76.9 m/s and height loss reaches 209 m |

![Scenarios](results/scenarios.png)

## Limitations

- The aerodynamics are linear in the derivatives. There is no stall, no Mach or
  dynamic-pressure dependence of the derivatives, and no propeller slipstream or torque.
  Large-amplitude results (the 60 deg bank case) are a nonlinear rigid body driven by a linear
  aero model, not a stall- or high-alpha-capable model.
- Body axes are taken as the reference stability axes, so derivatives are not re-resolved at
  large alpha.
- Thrust is constant (no throttle or speed dependence). There is no engine or actuator
  dynamics, and no control limits.
- Flat, non-rotating Earth (fine for these short, low-speed manoeuvres); no wind or turbulence.
- Single aircraft and flight condition. Adding another aircraft means adding one data block in
  `sixdof/aircraft.py`.

## Project layout

```
sixdof/aircraft.py     Navion data (Nelson Table B.1), unit conversion
sixdof/rigidbody.py    quaternion kinematics and 6-DOF equations
sixdof/model.py        stability-derivative aerodynamics, alpha-dot handling
sixdof/analysis.py     trim, linearisation, analytic linear model, modes, integration
sixdof/validation.py   verification cases
run_scenarios.py       manoeuvres -> CSV, web/data.js, plots
web/index.html         replay viewer (vanilla JS, canvas)
```
