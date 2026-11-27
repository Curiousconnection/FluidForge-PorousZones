"""Plot StatorCoolingRing vascular edge exports (top view colored by Z, side view) for visual review.

Usage: python scripts/plot_vascular_preview.py <csv> [<csv> ...] --out <png>
CSV columns: edge,parent,child,k,x,y,z,r (written by the StatorCoolingRing dev probe / preview export).
"""
import argparse
import csv
import math
import os
from collections import defaultdict

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402


def load(path):
    edges = defaultdict(list)
    with open(path, newline="") as f:
        for row in csv.DictReader(f):
            edges[int(row["edge"])].append((float(row["x"]), float(row["y"]), float(row["z"]), float(row["r"])))
    return edges


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("csv", nargs="+")
    ap.add_argument("--out", required=True)
    args = ap.parse_args()
    n = len(args.csv)
    fig, axes = plt.subplots(n, 2, figsize=(13, 5.6 * n), squeeze=False, gridspec_kw={"width_ratios": [1, 1.25]})
    cmap = plt.get_cmap("viridis")
    for i, path in enumerate(args.csv):
        edges = load(path)
        name = os.path.splitext(os.path.basename(path))[0]
        ax, axs = axes[i]
        for r, style in ((46, "r--"), (65, "g-."), (94, "--")):
            t = [2 * math.pi * k / 360 for k in range(361)]
            ax.plot([r * math.cos(a) for a in t], [r * math.sin(a) for a in t], style, lw=0.8)
        for ang in (60, 120, 240, 300):
            a = math.radians(ang)
            ax.add_patch(plt.Circle((84 * math.cos(a), 84 * math.sin(a)), 6.2, color="0.6"))
        ax.add_patch(plt.Rectangle((-4.2, 43), 8.4, 59, color="orange", alpha=0.35))
        for eid, pts in sorted(edges.items()):
            xs = [p[0] for p in pts]
            ys = [p[1] for p in pts]
            zs = [p[2] for p in pts]
            rs = [p[3] for p in pts]
            for k in range(len(pts) - 1):
                c = cmap((0.5 * (zs[k] + zs[k + 1]) - 5) / 40.0)
                ax.plot(xs[k:k + 2], ys[k:k + 2], color=c, lw=1.2 * (rs[k] + rs[k + 1]), solid_capstyle="round", alpha=0.85)
                axs.plot([math.degrees(math.atan2(ys[k], xs[k])), math.degrees(math.atan2(ys[k + 1], xs[k + 1]))],
                         zs[k:k + 2], color=plt.get_cmap("tab20")(eid % 20), lw=1.5)
            mid = len(pts) // 2
            ax.annotate(str(eid), (xs[mid], ys[mid]), fontsize=6, color="k")
        ax.set_aspect("equal")
        ax.set_xlim(-112, 100)
        ax.set_ylim(-100, 100)
        ax.set_title(f"{name} - top view (color = Z 5..45 mm)")
        axs.set_xlabel("theta [deg]")
        axs.set_ylabel("Z [mm]")
        axs.set_ylim(0, 56)
        axs.axhline(54, color="r", ls="--", lw=0.8)
        axs.set_title(f"{name} - unrolled side view (Z over angle)")
        axs.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(args.out, dpi=110)


if __name__ == "__main__":
    main()
