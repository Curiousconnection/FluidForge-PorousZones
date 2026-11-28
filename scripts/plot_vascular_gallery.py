"""Gallery plot for the vascular kernel gallery atlas (plan V.8).

Usage: python scripts/plot_vascular_gallery.py results/Vascular_v5_preview/gallery_<tag>

Reads gallery_meta.json + centerline CSVs written by VascularGalleryAtlas and renders one
PNG per domain: 12 designs (Base + first 11 Halton points, not cherry-picked) in top view
with a small side view strip, PASS/FAIL colouring and the failing gate + location.
"""
import csv
import json
import math
import os
import sys
from collections import defaultdict

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.patches import Circle, Rectangle  # noqa: E402


def load_centerlines(path):
    edges = defaultdict(list)
    with open(path, newline="") as f:
        for row in csv.DictReader(f):
            edges[int(row["edge"])].append((float(row["x"]), float(row["y"]), float(row["z"]), float(row["r"])))
    return {k: np.array(v) for k, v in edges.items()}


def draw_domain(ax, domain, view):
    if domain.startswith("Stator"):
        if view == "xy":
            a = np.linspace(0, 2 * math.pi, 361)
            for r, ls, col in ((46.0, "--", "#b22222"), (65.0, "-.", "#2e8b57"), (94.0, "--", "#444444")):
                ax.plot(r * np.cos(a), r * np.sin(a), ls=ls, color=col, lw=0.7)
            for ang in (60, 120, 240, 300):
                c = (84.0 * math.cos(math.radians(ang)), 84.0 * math.sin(math.radians(ang)))
                ax.add_patch(Circle(c, 6.2, color="#777777", alpha=0.5))
            ax.add_patch(Rectangle((-4.2, 43.0), 8.4, 59.0, color="#ff8c00", alpha=0.3))
            ax.add_patch(Rectangle((4.2, 42.5), 4.8, 59.5, color="#e040fb", alpha=0.25))
            ax.set_xlim(-100, 100); ax.set_ylim(-100, 100)
        else:
            ax.axhline(6.0, color="#444444", ls="--", lw=0.6); ax.axhline(54.0, color="#444444", ls="--", lw=0.6)
            ax.set_xlim(-180, 180); ax.set_ylim(0, 58)
    elif domain == "Box1to6":
        if view == "xy":
            ax.add_patch(Rectangle((0, -45), 120, 90, fill=False, ls="--", color="#333333", lw=0.8))
            for px, py in ((35, 0), (65, 14), (65, -18)):
                ax.add_patch(Circle((px, py), 7.0, color="#777777", alpha=0.5))
            ax.add_patch(Rectangle((83.5, -15.0), 9.0, 30.0, color="#ff8c00", alpha=0.4))
            ax.set_xlim(-5, 125); ax.set_ylim(-50, 50)
        else:
            ax.add_patch(Rectangle((0, 0), 120, 42, fill=False, ls="--", color="#333333", lw=0.8))
            ax.add_patch(Circle((88.0, 16.0), 4.5, color="#ff8c00", alpha=0.6))
            ax.set_xlim(-5, 125); ax.set_ylim(-2, 44)
    elif domain == "Plate1to16":
        if view == "xy":
            ax.add_patch(Rectangle((0, -60), 140, 120, fill=False, ls="--", color="#333333", lw=0.8))
            for px, py, pr in ((54, 30, 6), (82, -30, 6), (110, 0, 5)):
                ax.add_patch(Circle((px, py), pr, color="#777777", alpha=0.5))
            ax.set_xlim(-5, 145); ax.set_ylim(-65, 65)
        else:
            ax.add_patch(Rectangle((0, 0), 140, 32, fill=False, ls="--", color="#333333", lw=0.8))
            ax.set_xlim(-5, 145); ax.set_ylim(-2, 34)


def plot_domain(gdir, domain, items):
    n = len(items)
    cols = 4
    rows = int(math.ceil(n / cols))
    fig = plt.figure(figsize=(cols * 4.6, rows * 5.6))
    gs = fig.add_gridspec(rows * 2, cols, height_ratios=[4, 1.1] * rows, hspace=0.35, wspace=0.18)
    stator = domain.startswith("Stator")
    for i, it in enumerate(items):
        r, c = divmod(i, cols)
        ax = fig.add_subplot(gs[2 * r, c])
        axs = fig.add_subplot(gs[2 * r + 1, c])
        draw_domain(ax, domain, "xy")
        draw_domain(axs, domain, "side")
        edges = load_centerlines(os.path.join(gdir, it["File"]))
        rmax = max(e[:, 3].max() for e in edges.values())
        cmap = plt.get_cmap("viridis")
        for e in edges.values():
            rr = e[:, 3].mean() / rmax
            lw = 0.6 + 3.2 * rr
            col = cmap(0.15 + 0.75 * rr)
            ax.plot(e[:, 0], e[:, 1], color=col, lw=lw, solid_capstyle="round")
            if stator:
                th = np.degrees(np.arctan2(e[:, 1], e[:, 0]))
                th = np.where(np.abs(np.diff(th, prepend=th[0])) > 180, np.nan, th)
                axs.plot(th, e[:, 2], color=col, lw=0.4 + 1.6 * rr)
            else:
                axs.plot(e[:, 0], e[:, 2], color=col, lw=0.4 + 1.6 * rr)
        ok = it["Feasible"]
        status = "PASS" if ok else f"FAIL {it['WorstGate']} @{it['FailLocation']}"
        ax.set_title(f"{it['Set']}#{it['Index']} a={it['Alpha']:.2f} gen={it['MeanGenerations']:.1f} spr={it['MeanSpreadAngleDeg']:.0f}°\n{status}",
                     fontsize=8.5, color="#1a7f37" if ok else "#b42318")
        for a in (ax, axs):
            a.set_aspect("equal" if a is ax else "auto")
            a.tick_params(labelsize=6)
            for s in a.spines.values():
                s.set_edgecolor("#1a7f37" if ok else "#b42318"); s.set_linewidth(1.6)
    feas = sum(1 for it in items if it["Feasible"])
    fig.suptitle(f"{domain} — gallery ({feas}/{len(items)} PASS) — {os.path.basename(gdir)}", fontsize=14, fontweight="bold")
    out = os.path.join(gdir, f"gallery_{domain}.png")
    fig.savefig(out, dpi=85, bbox_inches="tight")
    plt.close(fig)
    print("wrote", out)


def main():
    gdir = sys.argv[1]
    with open(os.path.join(gdir, "gallery_meta.json")) as f:
        meta = json.load(f)
    for domain, items in meta.items():
        plot_domain(gdir, domain, items)


if __name__ == "__main__":
    main()
