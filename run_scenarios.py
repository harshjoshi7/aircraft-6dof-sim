"""Fly the scenario set with the nonlinear 6-DOF model, write telemetry for the replay
viewer (web/data.js), CSV files and summary plots.  Usage: python run_scenarios.py"""
import csv
import json
import os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from sixdof.aircraft import NAVION
from sixdof.model import AircraftModel
from sixdof.analysis import trim_level, simulate, linearise, split_long_lat, identify_modes
from sixdof.rigidbody import euler_from_quat, quat_from_euler
from sixdof.validation import reference_condition, hdg_alt_capture_run, ils_autoland_run
from sixdof.montecarlo import run_case

D2R = np.pi / 180


def pulse(t, t0, t1, amp):
    return amp if t0 <= t < t1 else 0.0


SCENARIOS = [
    dict(key="elevator_doublet", title="Elevator doublet (+/-2 deg): short period then phugoid",
         t_end=90.0, ctrl=lambda t: dict(de=pulse(t, 0.5, 1.5, -2 * D2R) + pulse(t, 1.5, 2.5, 2 * D2R))),
    dict(key="aileron_pulse", title="Aileron pulse (5 deg, 1.5 s): roll subsidence and spiral",
         t_end=60.0, ctrl=lambda t: dict(da=pulse(t, 0.5, 2.0, 5 * D2R))),
    dict(key="rudder_doublet", title="Rudder doublet (+/-5 deg): Dutch roll",
         t_end=20.0, ctrl=lambda t: dict(dr=pulse(t, 0.5, 1.5, 5 * D2R) + pulse(t, 1.5, 2.5, -5 * D2R))),
    dict(key="bank_60_release", title="Released from a 60 deg bank, controls fixed at trim (nonlinear)",
         t_end=120.0, ctrl=lambda t: {}, init_bank=60 * D2R),
]


def telemetry(model, t, X, ctrl_fn):
    h_start = -X[0][2]
    rows = []
    for ti, x in zip(t, X):
        c = ctrl_fn(ti)
        F, M, diag = model.aero(x, c, 0.0)
        phi, th, psi = euler_from_quat(x[9:13])
        rows.append(dict(t=ti, N=x[0], E=x[1], h=-x[2] - h_start, phi=phi / D2R, theta=th / D2R, psi=psi / D2R,
                         V=diag["V"], alpha=diag["alpha"] / D2R, beta=diag["beta"] / D2R,
                         p=x[6] / D2R, q=x[7] / D2R, r=x[8] / D2R,
                         de=c["de"] / D2R, da=c["da"] / D2R, dr=c["dr"] / D2R,
                         nz=-F[2] / model.ac.W))
    psi_unwrapped = np.degrees(np.unwrap(np.radians([r["psi"] for r in rows])))
    for r, ps in zip(rows, psi_unwrapped):
        r["psi"] = ps          # continuous heading (no +/-180 deg jumps)
    return rows


def autopilot_telemetry(model, rows):
    """Telemetry rows (same columns as telemetry()) from a closed-loop autopilot run."""
    h_start = -rows[0]["x"][2]
    out = []
    for r in rows:
        x, c = r["x"], r["ctrl"]
        F, M, diag = model.aero(x, c, 0.0)
        phi, th, psi = euler_from_quat(x[9:13])
        out.append(dict(t=r["t"], N=x[0], E=x[1], h=-x[2] - h_start, phi=phi / D2R, theta=th / D2R, psi=psi / D2R,
                        V=diag["V"], alpha=diag["alpha"] / D2R, beta=diag["beta"] / D2R,
                        p=x[6] / D2R, q=x[7] / D2R, r=x[8] / D2R,
                        de=c["de"] / D2R, da=c["da"] / D2R, dr=c["dr"] / D2R,
                        nz=-F[2] / model.ac.W))
    return out


AP_SCENARIO = dict(key="autopilot_hdg_alt", t_end=120.0,
                   title="Autopilot: HDG +30 deg, ALT +50 m, SPD hold selected at 1 s (closed loop)")
TURB_SCENARIO = dict(key="ils_turbulence_autoland", W20_kt=10, seed=3,
                     title="ILS approach, 10 kt crosswind at 20 ft with log shear, Dryden turbulence and a 1-cosine gust (Monte Carlo run, seed 3)")
ILS_SCENARIO = dict(key="ils_crosswind_autoland",
                    title="ILS approach from 3 nm, 10 kt crosswind: LOC/GS, flare, decrab to touchdown (closed loop)")


def main():
    os.makedirs("results", exist_ok=True)
    os.makedirs("web", exist_ok=True)
    rho, V = reference_condition()
    model = AircraftModel(NAVION)
    h0 = 0.0
    x_trim, ctrl_trim, info = trim_level(model, V, h0)
    out = dict(aircraft=dict(name=NAVION.name, b=NAVION.b, c=NAVION.c, S=NAVION.S, mass=NAVION.m),
               trim=dict(V=V, alpha_deg=info["alpha"] / D2R, de_deg=info["de"] / D2R,
                         thrust_N=info["thrust"]), scenarios=[])
    A, _ = linearise(model, x_trim, ctrl_trim)
    md = identify_modes(*split_long_lat(A))
    fin = lambda z: z if np.isfinite(z) else None          # JSON has no Infinity
    out["modes"] = {k: dict(re=v["lam"].real, im=v["lam"].imag, wn=v["wn"], zeta=v["zeta"],
                            period=fin(v["period"]), t_half=fin(v["t_half"]),
                            t_double=fin(v["t_double"]), stable=v["stable"])
                    for k, v in md.items() if v is not None}
    for sc in SCENARIOS:
        def cfn(t, sc=sc):
            c = dict(ctrl_trim)
            for k, v in sc["ctrl"](t).items():
                c[k] = ctrl_trim[k] + v
            return c
        x0 = x_trim.copy()
        if "init_bank" in sc:
            x0[9:13] = quat_from_euler(sc["init_bank"], info["alpha"], 0.0)
        t, X = simulate(model, x0, cfn, sc["t_end"], dt_out=0.05)
        rows = telemetry(model, t, X, cfn)
        with open(f"results/{sc['key']}.csv", "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            w.writeheader()
            w.writerows(rows)
        keys = list(rows[0].keys())
        out["scenarios"].append(dict(key=sc["key"], title=sc["title"],
                                     data={k: [round(r[k], 5) for r in rows] for k in keys}))
        s = {k: (min(r[k] for r in rows), max(r[k] for r in rows)) for k in ("h", "phi", "q", "r", "nz", "V")}
        print(f"{sc['key']:18s} t_end {sc['t_end']:5.0f} s | h {s['h'][0]:8.1f}..{s['h'][1]:7.1f} m | "
              f"phi {s['phi'][0]:6.1f}..{s['phi'][1]:5.1f} deg | V {s['V'][0]:5.1f}..{s['V'][1]:5.1f} | "
              f"nz {s['nz'][0]:.3f}..{s['nz'][1]:.3f}")
    # closed-loop scenarios (fixed-step RK4, 1/240 s): autopilot heading + altitude capture,
    # and the crosswind ILS approach to main-wheel contact
    ap_rows, ap_model, _ = hdg_alt_capture_run(AP_SCENARIO["t_end"])
    ils_rows, _ = ils_autoland_run()
    turb_rows = run_case(TURB_SCENARIO["W20_kt"], TURB_SCENARIO["seed"], record=True)["rows"]
    for sc, model_, raw in ((AP_SCENARIO, ap_model, ap_rows),
                            (ILS_SCENARIO, AircraftModel(NAVION, rho), ils_rows),
                            (TURB_SCENARIO, AircraftModel(NAVION, rho), turb_rows)):
        rows = autopilot_telemetry(model_, raw)
        psi_unwrapped = np.degrees(np.unwrap(np.radians([r["psi"] for r in rows])))
        for r, ps in zip(rows, psi_unwrapped):
            r["psi"] = ps
        with open(f"results/{sc['key']}.csv", "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            w.writeheader()
            w.writerows(rows)
        keys = list(rows[0].keys())
        entry = dict(key=sc["key"], title=sc["title"], data={k: [round(r[k], 5) for r in rows] for k in keys})
        if "seed" in sc:
            entry["meta"] = dict(W20_kt=sc["W20_kt"], seed=sc["seed"])
        out["scenarios"].append(entry)
        print(f"{sc['key']:22s} t_end {rows[-1]['t']:5.1f} s | dh {rows[-1]['h']:.2f} m | E {rows[-1]['E']:.3f} m | "
              f"psi -> {rows[-1]['psi']:.3f} deg | V {rows[-1]['V']:.3f} m/s")
    with open("web/data.js", "w", encoding="utf-8") as f:
        f.write("// generated by run_scenarios.py - nonlinear 6-DOF telemetry, SI units, angles in deg\n")
        f.write("window.SIM_DATA = " + json.dumps(out, separators=(",", ":")) + ";\n")
    print(f"trim: V {V:.3f} m/s, alpha {info['alpha']/D2R:.2e} deg, thrust {info['thrust']:.1f} N")

    # summary figure: one panel per scenario
    INK, INK2, GRID = "#1f1f1f", "#6b6b6b", "#e6e6e6"
    C1, C2 = "#257de0", "#f47230"
    fig, axs = plt.subplots(2, 2, figsize=(11, 6.5), dpi=140)
    specs = [("elevator_doublet", "q", "theta", "Pitch rate q [deg/s]", "Pitch angle [deg]"),
             ("aileron_pulse", "p", "phi", "Roll rate p [deg/s]", "Bank angle [deg]"),
             ("rudder_doublet", "r", "beta", "Yaw rate r [deg/s]", "Sideslip [deg]"),
             ("bank_60_release", "phi", "h", "Bank angle [deg]", "Height change [m]")]
    for ax, (key, a, b_, la, lb) in zip(axs.flat, specs):
        d = next(s for s in out["scenarios"] if s["key"] == key)["data"]
        ax.plot(d["t"], d[a], color=C1, lw=1.6, label=la)
        ax2 = ax.twinx() if False else None
        ax.plot(d["t"], d[b_], color=C2, lw=1.6, label=lb)
        ax.set_title(next(s["title"] for s in SCENARIOS if s["key"] == key), fontsize=9, color=INK, loc="left")
        ax.set_xlabel("Time [s]", color=INK)
        ax.grid(True, color=GRID)
        for s_ in ("top", "right"):
            ax.spines[s_].set_visible(False)
        ax.legend(frameon=False, fontsize=8)
    fig.tight_layout()
    fig.savefig("results/scenarios.png")
    plt.close(fig)


if __name__ == "__main__":
    main()
