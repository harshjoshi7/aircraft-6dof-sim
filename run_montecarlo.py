"""Monte Carlo robustness study of the ILS autoland (sixdof/montecarlo.py).

Writes results/montecarlo_autoland.csv, results/montecarlo_autoland.md and
results/montecarlo_autoland.png. 5 crosswinds x 30 seeds = 150 closed-loop runs at
RK4 1/240 s, plus a sensitivity set (3 crosswinds x 30 seeds) with the vertical turbulence
scale length floored at the wing span; about 8 minutes on 20 worker processes.
"""
import csv
import sys
import time

import numpy as np

from sixdof.montecarlo import run_study, wilson, SINK_LIMIT

WINDS = (0, 5, 10, 15, 20)
SEEDS = range(1, 31)
SENS_WINDS, SPAN = (0, 10, 20), 10.18          # Navion span [m]: L_w floor for the sensitivity runs
FIELDS = ["W20_kt", "seed", "Lw_min", "gust_dir", "gust_A", "gust_d", "gust_h", "landed", "t", "offset_m", "sink_ms",
          "crab_deg", "bank_deg", "past_aim_m", "V_ms", "spec", "limits"]


def summarise(rows, winds=WINDS):
    out = []
    for w in winds:
        r = [q for q in rows if q["W20_kt"] == w]
        n = len(r)
        ks, kl = sum(q["spec"] for q in r), sum(q["limits"] for q in r)
        L = [q for q in r if q["landed"]]
        out.append(dict(W20_kt=w, n=n, spec=ks, limits=kl, spec_ci=wilson(ks, n), limits_ci=wilson(kl, n),
                        offset_mean=np.mean([abs(q["offset_m"]) for q in L]), offset_max=max(abs(q["offset_m"]) for q in L),
                        sink_mean=np.mean([q["sink_ms"] for q in L]), sink_max=max(q["sink_ms"] for q in L),
                        bank_max=max(abs(q["bank_deg"]) for q in L), crab_max=max(abs(q["crab_deg"]) for q in L),
                        hard=sum(q["sink_ms"] > 1.5 for q in L), wide=sum(abs(q["offset_m"]) > 3.0 for q in L)))
    return out


def plot(rows, summ, sens, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    C_SPEC, C_LIM = "#2a6fdb", "#e0731b"           # two categorical series (validated pair)
    INK, MUTED, GRID = "#1d232b", "#5b6673", "#e3e7ec"
    plt.rcParams.update({"font.size": 9, "axes.edgecolor": MUTED, "axes.labelcolor": INK, "xtick.color": MUTED,
                         "ytick.color": MUTED, "axes.spines.top": False, "axes.spines.right": False})
    fig, ax = plt.subplots(1, 3, figsize=(12.5, 3.9), constrained_layout=True)
    w = np.array([s["W20_kt"] for s in summ])
    for key, col, lab, dx in (("spec", C_SPEC, "Meets autoland spec (3 m, 1.5 m/s)", -0.25), ("limits", C_LIM, "Within runway and structural limits", 0.25)):
        p = np.array([s[key] / s["n"] for s in summ]) * 100
        lo = np.array([s[key + "_ci"][0] for s in summ]) * 100
        hi = np.array([s[key + "_ci"][1] for s in summ]) * 100
        ax[0].errorbar(w + dx, p, yerr=[p - lo, hi - p], color=col, lw=2, marker="o", ms=5, capsize=3, label=lab)
    p = np.array([s["spec"] / s["n"] for s in sens]) * 100
    ax[0].plot(np.array([s["W20_kt"] for s in sens]) - 0.25, p, color=C_SPEC, lw=1.2, ls="--", marker="o", mfc="white", ms=5,
               label="Meets spec, L_w floored at the span (sensitivity)")
    ax[0].set(xlabel="Crosswind W20 at 20 ft [kt]", ylabel="Landings [%] of 30", ylim=(0, 118), xticks=WINDS, yticks=range(0, 101, 20))
    ax[0].set_title("Success rate, 95 % Wilson intervals", fontsize=9.5, color=INK, loc="left")
    ax[0].legend(frameon=False, fontsize=7.5, loc="upper right")
    rng = np.random.default_rng(0)
    for s in summ:
        r = [q for q in rows if q["W20_kt"] == s["W20_kt"] and q["landed"]]
        y = np.array([q["sink_ms"] for q in r])
        ax[1].scatter(s["W20_kt"] + rng.uniform(-0.9, 0.9, len(y)), y, s=12, color=C_SPEC, alpha=0.75, lw=0)
    ax[1].axhline(1.5, color=C_SPEC, lw=1, ls="--"); ax[1].text(20.8, 1.5, "spec 1.5", va="center", fontsize=7.5, color=MUTED)
    ax[1].axhline(SINK_LIMIT, color=C_LIM, lw=1, ls="--"); ax[1].text(20.8, SINK_LIMIT, f"limit {SINK_LIMIT:.2f}", va="center", fontsize=7.5, color=MUTED)
    ax[1].set(xlabel="Crosswind W20 [kt]", ylabel="Sink rate at touchdown [m/s]", xticks=WINDS, xlim=(-2, 24))
    ax[1].set_title("Sink rate, every run", fontsize=9.5, color=INK, loc="left")
    cmap = plt.get_cmap("Blues")
    for i, s in enumerate(summ):
        r = [q for q in rows if q["W20_kt"] == s["W20_kt"] and q["landed"]]
        ax[2].scatter([q["past_aim_m"] for q in r], [q["offset_m"] for q in r], s=13, lw=0, alpha=0.85,
                      color=cmap(0.35 + 0.65 * i / (len(summ) - 1)), label=f"{s['W20_kt']} kt")
    ax[2].axhspan(-3, 3, color=GRID, zorder=0)
    ax[2].set(xlabel="Touchdown past the aiming point [m]", ylabel="Centreline offset [m] (+ right)")
    ax[2].set_title("Touchdown points (band: +-3 m)", fontsize=9.5, color=INK, loc="left")
    ax[2].legend(frameon=False, fontsize=7.5, title="W20", title_fontsize=7.5, loc="upper right", ncol=1)
    for a in ax:
        a.grid(True, color=GRID, lw=0.8); a.set_axisbelow(True)
    fig.savefig(path, dpi=160)


def main():
    t0 = time.time()
    rows = run_study(WINDS, SEEDS)
    sens_rows = run_study(SENS_WINDS, SEEDS, Lw_min=SPAN)
    with open("results/montecarlo_autoland.csv", "w", newline="") as f:
        wr = csv.DictWriter(f, FIELDS, extrasaction="ignore")
        wr.writeheader()
        for r in rows + sens_rows:
            wr.writerow({k: (f"{v:.4f}" if isinstance(v, float) else v) for k, v in r.items() if k in FIELDS})
    summ = summarise(rows)
    sens = summarise(sens_rows, SENS_WINDS)
    lines = ["# ILS autoland Monte Carlo study (generated by run_montecarlo.py)", "",
             f"{len(rows)} closed-loop runs: crosswinds {', '.join(map(str, WINDS))} kt (W20, 90 deg from the right, log shear), "
             f"seeds {SEEDS.start}-{SEEDS.stop - 1}, Dryden turbulence at max(W20, 15 kt), one random 1-cosine gust per run. "
             "Criteria are in sixdof/montecarlo.py.", "",
             "| W20 [kt] | Meets spec | 95 % CI | Within limits | 95 % CI | Sink > 1.5 m/s | Offset > 3 m | mean / max offset [m] | mean / max sink [m/s] | max bank [deg] | max crab [deg] |",
             "|---|---|---|---|---|---|---|---|---|---|---|"]
    for s in summ:
        lines.append(f"| {s['W20_kt']} | {s['spec']}/{s['n']} | {s['spec_ci'][0]*100:.0f}-{s['spec_ci'][1]*100:.0f} % | "
                     f"{s['limits']}/{s['n']} | {s['limits_ci'][0]*100:.0f}-{s['limits_ci'][1]*100:.0f} % | {s['hard']} | {s['wide']} | "
                     f"{s['offset_mean']:.2f} / {s['offset_max']:.2f} | {s['sink_mean']:.2f} / {s['sink_max']:.2f} | "
                     f"{s['bank_max']:.1f} | {s['crab_max']:.1f} |")
    lines += ["", f"## Sensitivity: vertical scale length floored at the wing span ({SPAN} m)", "",
              "Near the ground the standard's L_w = h falls to 3 m, far below the span; a point-aircraft model with",
              "quasi-steady lift then overstates the response to those short gusts (no spanwise averaging, no",
              "unsteady-lift attenuation). Same seeds and gusts, L_w >= span:", "",
              "| W20 [kt] | Meets spec | 95 % CI | Within limits | 95 % CI | Sink > 1.5 m/s | mean / max sink [m/s] |", "|---|---|---|---|---|---|---|"]
    for s in sens:
        lines.append(f"| {s['W20_kt']} | {s['spec']}/{s['n']} | {s['spec_ci'][0]*100:.0f}-{s['spec_ci'][1]*100:.0f} % | "
                     f"{s['limits']}/{s['n']} | {s['limits_ci'][0]*100:.0f}-{s['limits_ci'][1]*100:.0f} % | {s['hard']} | "
                     f"{s['sink_mean']:.2f} / {s['sink_max']:.2f} |")
    lines += ["", f"Wall time {time.time() - t0:.0f} s."]
    open("results/montecarlo_autoland.md", "w", encoding="utf-8").write("\n".join(lines) + "\n")
    plot(rows, summ, sens, "results/montecarlo_autoland.png")
    print("\n".join(lines))


def replot():
    """Redraw the figure from results/montecarlo_autoland.csv (python run_montecarlo.py --plot-only)."""
    rows = []
    for r in csv.DictReader(open("results/montecarlo_autoland.csv")):
        q = {k: (r[k] == "True" if k in ("landed", "spec", "limits") else r[k]) for k in r}
        for k in ("W20_kt", "seed"):
            q[k] = int(q[k])
        for k in ("Lw_min", "gust_A", "gust_d", "gust_h", "t", "offset_m", "sink_ms", "crab_deg", "bank_deg", "past_aim_m", "V_ms"):
            q[k] = float(q[k]) if q[k] != "" else float("nan")
        rows.append(q)
    base, sens = [q for q in rows if q["Lw_min"] == 0], [q for q in rows if q["Lw_min"] > 0]
    plot(base, summarise(base), summarise(sens, SENS_WINDS), "results/montecarlo_autoland.png")


if __name__ == "__main__":
    sys.exit(replot() if "--plot-only" in sys.argv else main())
