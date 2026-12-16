"""Monte Carlo robustness study of the ILS autoland in crosswind, turbulence and gusts.

Each run: 3 nm final on the localiser and 3 deg glideslope at 70 kt, sea-level runway, the
same autopilot as the validation case, flown to main-wheel contact (the Python model has no
landing gear). Disturbances, all from one seed:
  - mean crosswind from the right (90 deg), W20 at 20 ft, with the MIL-F-8785C log profile
    (about 1.8 W20 at the 3 nm start height of 291 m);
  - Dryden turbulence with intensity from max(W20, 15 kt): at least the standard's "light"
    level, so the calm-wind case is not turbulence-free;
  - one 1-cosine gust, lateral or vertical with equal probability, amplitude 0-6 m/s,
    gust length 30-120 m, starting at a random height between 10 and 120 m.

Landing criteria (chosen for this study, stated in the README):
  meets autoland spec: |centreline offset| <= 3 m and sink rate <= 1.5 m/s, touching down
      between 300 m before and 600 m past the aiming point;
  within limits: |offset| <= 21 m (45 m runway, half main-gear track off the edge), sink rate
      <= 2.64 m/s (CS-23.473 limit descent velocity 4.4 (W/S)^0.25 ft/s for the Navion,
      W/S = 14.9 lb/ft^2), bank <= 10 deg (wing-tip clearance), crab <= 5 deg, same
      touchdown zone.
"""
import math

import numpy as np

KT = 0.514444
WS_LB_FT2 = 2750.0 / 184.0
SINK_LIMIT = 4.4 * WS_LB_FT2 ** 0.25 * 0.3048          # CS-23.473 limit descent velocity [m/s]


def disturbances(W20_kt, seed, Lw_min=0.0):
    """Wind field for one run (deterministic in W20 and seed)."""
    from .turbulence import WindField, Mulberry32
    g = Mulberry32(seed + 100000)
    lateral = g.random() < 0.5
    sgn = 1.0 if g.random() < 0.5 else -1.0
    gust = dict(A=6.0 * g.random(), d=30.0 + 90.0 * g.random(), start_h=10.0 + 110.0 * g.random(),
                dir=[0.0, sgn, 0.0] if lateral else [0.0, 0.0, sgn])
    W20 = np.array([0.0, -W20_kt * KT, 0.0])
    return WindField(W20, turb_W20=max(W20_kt, 15.0) * KT, seed=seed, gust=gust, Lw_min=Lw_min), gust


def run_case(W20_kt, seed, record=False, Lw_min=0.0, gains=None, d0_nm=3.0):
    from . import autopilot as ap
    from .engine import thrust
    from .rigidbody import dcm_body_from_ned
    from .validation import AircraftModel, NAVION, reference_condition, trim_level
    rho, _ = reference_condition()
    model = AircraftModel(NAVION, rho)
    V = 70 * KT
    d0 = d0_nm * 1852.0
    wf, gust = disturbances(W20_kt, seed, Lw_min)
    x, c, info = trim_level(model, V, h=d0 * math.tan(ap.GS_ANGLE))
    x[0] = -d0
    W0 = wf.peek(x, V)
    x[3:6] = x[3:6] + dcm_body_from_ned(x[9:13]) @ W0
    a = ap.Autopilot(None if gains is None else dict(ap.GAINS, **gains))
    m0 = ap.measure(x, W0, 0.0)
    a.engage(m0, c["de"], info["thrust"] / thrust(1.0, V, rho))
    a.set_apr(m0, dict(N=0.0, E=0.0, h=0.0, course=0.0), V)
    rows, _, res = ap.fly(model, x, a, 240.0, wind=wf, ground=0.0, stop_at_touchdown=True)
    td = res["touchdown"]
    out = dict(W20_kt=W20_kt, seed=seed, Lw_min=Lw_min, gust_A=gust["A"], gust_d=gust["d"], gust_h=gust["start_h"],
               gust_dir="lateral" if gust["dir"][1] else ("down" if gust["dir"][2] > 0 else "up"),
               landed=td is not None)
    if td is not None:
        m = td["m"]
        out.update(t=td["t"], offset_m=m["E"], sink_ms=-m["hdot"], crab_deg=math.degrees(m["psi"]),
                   bank_deg=math.degrees(m["phi"]), past_aim_m=m["N"], V_ms=m["V"])
        out.update(classify(out))
    else:
        out.update(spec=False, limits=False)
    if record:
        out["rows"] = rows
    return out


def classify(r):
    zone = -300.0 <= r["past_aim_m"] <= 600.0
    spec = zone and abs(r["offset_m"]) <= 3.0 and r["sink_ms"] <= 1.5
    limits = (zone and abs(r["offset_m"]) <= 21.0 and r["sink_ms"] <= SINK_LIMIT
              and abs(r["bank_deg"]) <= 10.0 and abs(r["crab_deg"]) <= 5.0)
    return dict(spec=spec, limits=limits)


def _job(args):
    return run_case(*args)


def run_study(winds=(0, 5, 10, 15, 20), seeds=range(1, 31), workers=20, Lw_min=0.0):
    from multiprocessing import Pool
    jobs = [(w, s, False, Lw_min) for w in winds for s in seeds]
    with Pool(workers) as p:
        return p.map(_job, jobs, chunksize=1)


def wilson(k, n, z=1.96):
    """95 % Wilson score interval for k successes out of n."""
    if n == 0:
        return (0.0, 0.0)
    p = k / n
    den = 1 + z * z / n
    c = (p + z * z / (2 * n)) / den
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / den
    return (max(0.0, c - h), min(1.0, c + h))
