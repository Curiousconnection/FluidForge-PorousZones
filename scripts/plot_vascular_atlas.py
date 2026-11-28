"""Evaluate a StatorCoolingRing feasibility atlas CSV (plan v4.2, B0).

Usage: python scripts/plot_vascular_atlas.py <atlas.csv> [--set Halton] [--out <dir>]

Writes into <out> (default: directory of the CSV):
  gate_failures.png   - share of designs violating each hard gate (any violation)
  gate_vs_param.png   - heatmap: failure share of each gate per parameter decile
  worst_site.png      - worst gate @ location of the worst violation (infeasible designs)
  top20_worst.csv     - the 20 designs with the smallest worst normalized margin
"""
import argparse
import csv
import os
from collections import Counter

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

META = {"Set", "Index", "IsFeasible", "FirstFail", "WorstGate", "WorstMargin", "WorstSite", "BendEdge", "BendArcMm",
        "BendJunctionNode", "MaxBifNode", "TurnNode", "ExTurnEdge", "GapEdgeA", "GapEdgeB", "ObsEdge", "RuntimeMs",
        "UpperCount", "LowerCount", "RepairStage", "ReasonCode"}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("csv")
    ap.add_argument("--set", default="Halton")
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    out = a.out or os.path.dirname(os.path.abspath(a.csv))
    os.makedirs(out, exist_ok=True)
    rows = [r for r in csv.DictReader(open(a.csv, newline="")) if r["Set"] == a.set or a.set == "all"]
    if not rows:
        raise SystemExit("no rows for set " + a.set)
    gates = [k[2:] for k in rows[0] if k.startswith("M_")]
    params = [k for k in rows[0] if k not in META and not k.startswith(("V_", "M_"))]
    n = len(rows)
    fail = {g: np.array([float(r["M_" + g]) < 0 for r in rows]) for g in gates}
    raw = sum(1 for r in rows if r["IsFeasible"] == "1" and r["RepairStage"] == "0")

    # 1) failures per gate
    fig, ax = plt.subplots(figsize=(10, 5))
    shares = [100.0 * fail[g].mean() for g in gates]
    ax.barh(gates, shares, color="#c0504d")
    ax.set_xlabel("designs violating the gate [%]")
    ax.set_title(f"{a.set}: N={n}, raw feasible {100.0 * raw / n:.1f} %")
    ax.invert_yaxis()
    fig.tight_layout()
    fig.savefig(os.path.join(out, "gate_failures.png"), dpi=110)

    # 2) heatmap gate x parameter decile (max share over deciles minus mean -> where it concentrates)
    active = [g for g in gates if fail[g].any()]
    # rows repaired by the ladder carry their raw reason code: count those as raw failures of that gate class
    if not active:
        print("no remaining gate violation after the repair ladder; raw reason codes:",
              Counter(r["ReasonCode"].split("raw:")[-1] for r in rows if r["RepairStage"] != "0").most_common(8))
        return
    fig, axes = plt.subplots(1, len(params), figsize=(2.0 * len(params) + 2, 0.45 * len(active) + 2), sharey=True)
    for j, p in enumerate(params):
        x = np.array([float(r[p]) for r in rows])
        edges = np.quantile(x, np.linspace(0, 1, 11))
        idx = np.clip(np.searchsorted(edges, x, side="right") - 1, 0, 9)
        mat = np.array([[fail[g][idx == d].mean() if (idx == d).any() else 0 for d in range(10)] for g in active])
        axp = axes[j] if len(params) > 1 else axes
        axp.imshow(100 * mat, aspect="auto", cmap="Reds", vmin=0, vmax=100)
        axp.set_title(p, fontsize=7, rotation=20)
        axp.set_xticks([0, 9])
        axp.set_xticklabels(["low", "high"], fontsize=6)
        if j == 0:
            axp.set_yticks(range(len(active)))
            axp.set_yticklabels(active, fontsize=7)
    fig.suptitle("failure share [%] per parameter decile")
    fig.tight_layout()
    fig.savefig(os.path.join(out, "gate_vs_param.png"), dpi=110)

    # 3) worst site
    sites = Counter(f'{r["WorstGate"]}@{r["WorstSite"]}' for r in rows if r["IsFeasible"] == "0" or r["RepairStage"] != "0")
    fig, ax = plt.subplots(figsize=(10, 5))
    items = sites.most_common(15)
    ax.barh([k for k, _ in items], [100.0 * v / n for _, v in items], color="#4f81bd")
    ax.set_xlabel("share of all designs [%] (raw build not feasible)")
    ax.invert_yaxis()
    fig.tight_layout()
    fig.savefig(os.path.join(out, "worst_site.png"), dpi=110)

    # 4) top-20 worst
    worst = sorted(rows, key=lambda r: float(r["WorstMargin"]))[:20]
    with open(os.path.join(out, "top20_worst.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(worst)
    print(f"{a.set}: N={n}, raw feasible {raw} ({100.0 * raw / n:.2f} %) -> plots in {out}")


if __name__ == "__main__":
    main()
