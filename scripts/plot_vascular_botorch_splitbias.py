"""Convergence plot for the UpperLowerSplitBias BoTorch efficiency study (plan 9.9, task 3).

Usage: python scripts/plot_vascular_botorch_splitbias.py results/Vascular_v5_preview/botorch_splitbias_<tag>

Reads history.csv written by VascularBoTorchSplitBiasStudy and renders
  * convergence.png : normalised hypervolume (best-so-far) vs. evaluation, per seed and arm mean,
  * pareto.png      : feasible evaluations and the final Pareto fronts of both arms (dP vs. Cv),
and prints a small comparison table (HV at 40 / 60 / final, area under the HV curve, feasible fraction).
"""
import csv
import os
import sys
from collections import defaultdict

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402


def main(folder):
    rows = list(csv.DictReader(open(os.path.join(folder, "history.csv"))))
    runs = defaultdict(list)
    for r in rows:
        runs[(r["Arm"], int(r["Seed"]))].append(r)
    colors = {"free": "#1f5fa8", "frozen": "#d2691e"}

    fig, ax = plt.subplots(figsize=(8, 5))
    curves = defaultdict(list)
    for (arm, seed), rr in sorted(runs.items()):
        rr.sort(key=lambda x: int(x["N"]))
        hv = np.maximum.accumulate(np.array([float(x["HvNorm"]) for x in rr]))
        curves[arm].append(hv)
        ax.plot(np.arange(1, len(hv) + 1), hv, color=colors[arm], alpha=0.35, lw=1)
    for arm, cs in curves.items():
        n = min(len(c) for c in cs)
        m = np.mean([c[:n] for c in cs], axis=0)
        ax.plot(np.arange(1, n + 1), m, color=colors[arm], lw=2.5, label=f"{arm} (mean of {len(cs)} seeds)")
    ax.axvline(20, color="#888888", ls=":", lw=1)
    ax.text(20.5, 0.02, "Sobol cold start ends (free: 2d = 20)", fontsize=7, color="#555555")
    ax.set_xlabel("evaluation")
    ax.set_ylabel("hypervolume / HV(Halton-2000 front)")
    ax.set_title("UpperLowerSplitBias: BoTorch qLogNEHVI, free (10D) vs frozen (9D)")
    ax.grid(alpha=0.3)
    ax.legend()
    fig.tight_layout()
    fig.savefig(os.path.join(folder, "convergence.png"), dpi=120)

    fig, ax = plt.subplots(figsize=(7, 5))
    for arm in ("free", "frozen"):
        pts = [(float(x["PressureDropPa"]), float(x["FlowImbalanceCv"])) for (a, s), rr in runs.items() if a == arm for x in rr if x["Feasible"] == "1"]
        if not pts:
            continue
        p = np.array(pts)
        ax.scatter(p[:, 0], p[:, 1], s=8, alpha=0.35, color=colors[arm], label=f"{arm} feasible evaluations")
        order = np.argsort(p[:, 0])
        front, best = [], 1e9
        for i in order:
            if p[i, 1] < best:
                front.append(p[i])
                best = p[i, 1]
        front = np.array(front)
        ax.step(front[:, 0], front[:, 1], where="post", color=colors[arm], lw=2)
    ax.set_xlabel("predicted pressure drop [Pa]")
    ax.set_ylabel("flow imbalance Cv [-]")
    ax.set_xlim(0, 3600)
    ax.set_ylim(0, 0.85)
    ax.grid(alpha=0.3)
    ax.legend()
    fig.tight_layout()
    fig.savefig(os.path.join(folder, "pareto.png"), dpi=120)

    print(f"{'arm':8s} {'seed':>4s} {'HV@40':>7s} {'HV@60':>7s} {'HVend':>7s} {'AUC':>7s} {'feas':>6s}")
    for (arm, seed), rr in sorted(runs.items()):
        hv = np.maximum.accumulate(np.array([float(x["HvNorm"]) for x in sorted(rr, key=lambda x: int(x["N"]))]))
        feas = np.mean([x["Feasible"] == "1" for x in rr])
        print(f"{arm:8s} {seed:4d} {hv[min(39, len(hv) - 1)]:7.4f} {hv[min(59, len(hv) - 1)]:7.4f} {hv[-1]:7.4f} {hv.mean():7.4f} {feas:6.2f}")


if __name__ == "__main__":
    main(sys.argv[1])
