"""3D gallery for the vascular generality stress test (plan 9.9, K9 user judgement).

Usage: python scripts/plot_vascular_3d_gallery.py results/Vascular_v5_preview/generality3d_<tag>

Reads gallery_meta.json, <id>.csv (centerlines) and <id>.scene.json (keep-in, obstacles, ports) written by
VascularGenerality3DTests.Run3DGeneralityMeasurement and renders
  * views/<id>.png       : isometric view + three orthographic views (XY, XZ, YZ) per design,
  * overview_<n>.png     : isometric overview pages (12 designs per page).
Tubes are drawn as centerlines with line width proportional to the fluid radius; inlets red, outlets blue arrows
(pointing into the part), keep-in black wireframe, obstacles grey. Designs are not cherry-picked (Base / Mid /
first Halton points per scenario, first non-degenerate Fuzz3D seeds).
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

VIEWS = {"xy": (0, 1), "xz": (0, 2), "yz": (1, 2)}


def load_centerlines(path):
    edges = defaultdict(list)
    with open(path, newline="") as f:
        for row in csv.DictReader(f):
            edges[int(row["edge"])].append((float(row["x"]), float(row["y"]), float(row["z"]), float(row["r"])))
    return {k: np.array(v) for k, v in edges.items()}


def circle(c, n, r, k=72):
    n = np.asarray(n, float)
    n = n / np.linalg.norm(n)
    a = np.array([1.0, 0, 0]) if abs(n[0]) < 0.9 else np.array([0, 1.0, 0])
    u = np.cross(n, a)
    u /= np.linalg.norm(u)
    v = np.cross(n, u)
    t = np.linspace(0, 2 * math.pi, k + 1)
    return np.asarray(c, float)[None, :] + r * (np.cos(t)[:, None] * u[None, :] + np.sin(t)[:, None] * v[None, :])


def primitive_lines(p):
    """Polylines (N x 3 arrays) of a scene primitive."""
    kind = p["kind"]
    if kind == "box":
        c, h = np.array(p["c"]), np.array(p["h"])
        ax = [np.array(p["u"]) * h[0], np.array(p["v"]) * h[1], np.array(p["w"]) * h[2]]
        corners = {}
        for i in (-1, 1):
            for j in (-1, 1):
                for k in (-1, 1):
                    corners[(i, j, k)] = c + i * ax[0] + j * ax[1] + k * ax[2]
        lines = []
        for (i, j, k), q in corners.items():
            for d in range(3):
                key = [i, j, k]
                if key[d] == -1:
                    key[d] = 1
                    lines.append(np.array([q, corners[tuple(key)]]))
        return lines
    if kind in ("cylinder", "capsule"):
        a, b, r = np.array(p["a"]), np.array(p["b"]), p["r"]
        n = b - a
        lines = [circle(a, n, r), circle(b, n, r)]
        ca, cb = circle(a, n, r, 4), circle(b, n, r, 4)
        for i in range(4):
            lines.append(np.array([ca[i], cb[i]]))
        return lines
    if kind == "prism":
        bot, top = np.array(p["bottom"]), np.array(p["top"])
        lines = [np.vstack([bot, bot[:1]]), np.vstack([top, top[:1]])]
        for i in range(len(bot)):
            lines.append(np.array([bot[i], top[i]]))
        return lines
    if kind == "sphere":
        c, r = np.array(p["c"]), p["r"]
        return [circle(c, n, r) for n in ((1, 0, 0), (0, 1, 0), (0, 0, 1))]
    return []


def draw(ax, view, scene, edges, rmax):
    def plot(pts, **kw):
        if view == "iso":
            ax.plot(pts[:, 0], pts[:, 1], pts[:, 2], **kw)
        else:
            i, j = VIEWS[view]
            ax.plot(pts[:, i], pts[:, j], **kw)

    for p in scene["keepIn"]:
        for ln in primitive_lines(p):
            plot(ln, color="#999999" if p.get("inner") else "#222222", lw=0.6, ls="--" if p.get("inner") else "-")
    for p in scene["obstacles"]:
        for ln in primitive_lines(p):
            plot(ln, color="#8a8a8a", lw=0.8)
        if p["kind"] in ("capsule", "cylinder"):
            plot(np.array([p["a"], p["b"]]), color="#b0b0b0", lw=max(1.0, 2.0 * p["r"] * 0.35), alpha=0.6)
    for e in edges.values():
        w = 0.6 + 2.6 * float(np.mean(e[:, 3])) / max(rmax, 1e-6)
        plot(e[:, :3], color="#1f5fa8", lw=w, solid_capstyle="round")
    for key, col in (("inlets", "#d62728"), ("outlets", "#2ca02c")):
        for port in scene[key]:
            pos, tan = np.array(port["pos"]), np.array(port["tan"])
            tip = pos + 9.0 * tan / np.linalg.norm(tan)
            plot(np.array([pos, tip]), color=col, lw=1.6)
            if view == "iso":
                ax.scatter([pos[0]], [pos[1]], [pos[2]], color=col, s=8)
            else:
                i, j = VIEWS[view]
                ax.plot([pos[i]], [pos[j]], "o", color=col, ms=2.5)


def bounds(scene, edges):
    pts = [np.vstack(primitive_lines(p)) for p in scene["keepIn"]]
    pts += [e[:, :3] for e in edges.values()]
    allp = np.vstack(pts)
    lo, hi = allp.min(axis=0), allp.max(axis=0)
    c, half = 0.5 * (lo + hi), 0.5 * (hi - lo).max() * 1.05
    return c, half


def setup(ax, view, c, half):
    if view == "iso":
        ax.set_xlim(c[0] - half, c[0] + half)
        ax.set_ylim(c[1] - half, c[1] + half)
        ax.set_zlim(c[2] - half, c[2] + half)
        ax.set_box_aspect((1, 1, 1))
        ax.view_init(elev=24, azim=-58)
        ax.set_xlabel("x", fontsize=6, labelpad=-8)
        ax.set_ylabel("y", fontsize=6, labelpad=-8)
        ax.set_zlabel("z", fontsize=6, labelpad=-8)
        ax.tick_params(labelsize=5, pad=-3)
    else:
        i, j = VIEWS[view]
        ax.set_xlim(c[i] - half, c[i] + half)
        ax.set_ylim(c[j] - half, c[j] + half)
        ax.set_aspect("equal")
        ax.set_title(view.upper(), fontsize=7)
        ax.tick_params(labelsize=5)


def title_of(item):
    status = "PASS" if item["IsFeasible"] else "FAIL " + item.get("Failed", "")
    return f"{item['Id']}  {status}\ndP={item['PredictedPressureDropPa']:.0f} Pa  Cv={item['PredictedFlowImbalanceCv']:.3f}"


def main(folder):
    meta = json.load(open(os.path.join(folder, "gallery_meta.json")))
    out_views = os.path.join(folder, "views")
    os.makedirs(out_views, exist_ok=True)
    loaded = []
    for item in meta:
        cl = os.path.join(folder, item["Id"] + ".csv")
        sc = os.path.join(folder, item["Id"] + ".scene.json")
        if not (os.path.exists(cl) and os.path.exists(sc)):
            continue
        edges, scene = load_centerlines(cl), json.load(open(sc))
        loaded.append((item, edges, scene))

    for item, edges, scene in loaded:
        rmax = max(float(e[:, 3].max()) for e in edges.values()) if edges else 1.0
        c, half = bounds(scene, edges)
        fig = plt.figure(figsize=(11, 8.2))
        ax = fig.add_subplot(2, 2, 1, projection="3d")
        draw(ax, "iso", scene, edges, rmax)
        setup(ax, "iso", c, half)
        for k, view in enumerate(("xy", "xz", "yz")):
            a2 = fig.add_subplot(2, 2, k + 2)
            draw(a2, view, scene, edges, rmax)
            setup(a2, view, c, half)
        fig.suptitle(title_of(item), fontsize=9, color="#1a7f1a" if item["IsFeasible"] else "#b22222")
        fig.tight_layout()
        fig.savefig(os.path.join(out_views, item["Id"] + ".png"), dpi=110)
        plt.close(fig)

    per_page = 12
    for page in range(0, len(loaded), per_page):
        chunk = loaded[page:page + per_page]
        fig = plt.figure(figsize=(16, 12))
        for k, (item, edges, scene) in enumerate(chunk):
            rmax = max(float(e[:, 3].max()) for e in edges.values()) if edges else 1.0
            c, half = bounds(scene, edges)
            ax = fig.add_subplot(3, 4, k + 1, projection="3d")
            draw(ax, "iso", scene, edges, rmax)
            setup(ax, "iso", c, half)
            ax.set_title(title_of(item), fontsize=7, color="#1a7f1a" if item["IsFeasible"] else "#b22222")
        fig.tight_layout()
        fig.savefig(os.path.join(folder, f"overview_{page // per_page + 1:02d}.png"), dpi=100)
        plt.close(fig)
    print(f"{len(loaded)} designs rendered to {out_views} and {folder}/overview_*.png")


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "results/Vascular_v5_preview/generality3d_dev")
