"""Generate the FluidForge Vascular v5 visual review package under results/Vascular_v5_preview/.

Produces:
  1. stator_5_morphologies_v5.png        - Top-down XY, unrolled side (theta vs Z), and 3D view of 5 Stator morphologies
  2. box_1to6_morphologies_v5.png        - Top-down XY, side XZ, and 3D view of 4 BoxCoolingManifold1to6 morphologies
  3. junction_smooth_blend_closeup_v5.png - Perpendicular voxel cross-sections (Circular & 45-deg Teardrop) vs analytic curve
  4. atlas_summary_v5.png                - Feasibility bars, hard-gate failure histogram, decile heatmap, sweep continuity
"""
import csv
import json
import math
import os
from collections import defaultdict

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Circle, Rectangle  # noqa: E402
from mpl_toolkits.mplot3d import Axes3D  # noqa: F401, E402
import numpy as np  # noqa: E402

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PREVIEW_DIR = os.path.join(REPO_ROOT, "results", "Vascular_v5_preview")


def load_centerlines(csv_path):
    edges = defaultdict(list)
    with open(csv_path, newline="", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            edges[int(row["edge"])].append((
                float(row["x"]),
                float(row["y"]),
                float(row["z"]),
                float(row["r"]),
                int(row["parent"]),
                int(row["child"]),
            ))
    return edges


def plot_stator_5_morphologies(out_dir, summary):
    morphs = [
        ("Base", "Base"),
        ("Mid", "Mid"),
        ("HighBundling_Asym4_8", "HighBundling (Asym 4/8)"),
        ("DirectShortPaths_AlphaHigh", "DirectShortPaths (Alpha=0.88)"),
        ("BalancedLongShort_BetaHigh", "BalancedLongShort (Beta=0.85)"),
    ]
    showcase_meta = {s["Name"]: s for s in summary["StatorCircular"]["Showcases"]}

    fig = plt.figure(figsize=(17, 22), dpi=130)
    cmap = plt.get_cmap("viridis")

    for row_idx, (key, title) in enumerate(morphs):
        csv_path = os.path.join(out_dir, f"stator_{key}.csv")
        edges = load_centerlines(csv_path)
        meta = showcase_meta.get(key, {})
        status = "PASS" if meta.get("IsFeasible", False) else f"FAIL ({meta.get('WorstGate', '?')})"
        subtitle = (
            f"{title} [{status}] | L={meta.get('TotalLengthMm', 0):.0f} mm, "
            f"dP={meta.get('PredictedPressureDropPa', 0):.0f} Pa, Cv={meta.get('PredictedFlowImbalanceCv', 0):.3f}"
        )

        # Col 1: Top-down XY
        ax_xy = fig.add_subplot(5, 3, row_idx * 3 + 1)
        angles = np.linspace(0, 2 * math.pi, 361)
        for r, ls, col in ((46.0, "--", "#b22222"), (65.0, "-.", "#2e8b57"), (94.0, "--", "#444444")):
            ax_xy.plot(r * np.cos(angles), r * np.sin(angles), ls=ls, color=col, lw=0.85)
        for ang_deg in (60, 120, 240, 300):
            rad = math.radians(ang_deg)
            ax_xy.add_patch(Circle((84.0 * math.cos(rad), 84.0 * math.sin(rad)), 6.2, color="#777777", alpha=0.55))
            ax_xy.add_patch(Circle((84.0 * math.cos(rad), 84.0 * math.sin(rad)), 8.2, fill=False, ls=":", color="#777777", lw=0.7))
        ax_xy.add_patch(Rectangle((-4.2, 43.0), 8.4, 59.0, color="#ff8c00", alpha=0.35, label="HV harness"))
        ax_xy.add_patch(Rectangle((6.6 - 2.4, 42.5), 4.8, 59.5, color="#e040fb", alpha=0.30, label="Sensor"))
        ax_xy.axvline(-96.5, color="#b22222", ls=":", lw=1.0)

        # Col 2: Side view (unrolled theta vs Z)
        ax_side = fig.add_subplot(5, 3, row_idx * 3 + 2)
        ax_side.axhline(6.0, color="#444444", ls="--", lw=0.8)
        ax_side.axhline(54.0, color="#b22222", ls="--", lw=0.8)
        ax_side.axhspan(0.0, 18.0, xmin=0.72, xmax=0.78, color="#ff8c00", alpha=0.20)

        # Col 3: 3D view
        ax_3d = fig.add_subplot(5, 3, row_idx * 3 + 3, projection="3d")
        for r, col in ((46.0, "#cccccc"), (94.0, "#cccccc")):
            ax_3d.plot(r * np.cos(angles), r * np.sin(angles), np.full_like(angles, 6.0), color=col, lw=0.5)
        for ang_deg in (60, 120, 240, 300):
            rad = math.radians(ang_deg)
            bx, by = 84.0 * math.cos(rad), 84.0 * math.sin(rad)
            ax_3d.plot([bx, bx], [by, by], [0, 54], color="#888888", lw=2.5, alpha=0.45)

        for eid, pts in sorted(edges.items()):
            xs = np.array([p[0] for p in pts])
            ys = np.array([p[1] for p in pts])
            zs = np.array([p[2] for p in pts])
            rs = np.array([p[3] for p in pts])
            thetas = np.degrees(np.arctan2(ys, xs))
            edge_col = plt.get_cmap("tab20")(eid % 20)

            for k in range(len(pts) - 1):
                z_norm = np.clip((0.5 * (zs[k] + zs[k + 1]) - 5.0) / 45.0, 0.0, 1.0)
                c = cmap(z_norm)
                lw = max(0.8, 0.7 * (rs[k] + rs[k + 1]))
                ax_xy.plot(xs[k:k + 2], ys[k:k + 2], color=c, lw=lw, solid_capstyle="round", alpha=0.90)
                if abs(thetas[k + 1] - thetas[k]) < 180.0:
                    ax_side.plot(thetas[k:k + 2], zs[k:k + 2], color=edge_col, lw=1.4)

            ax_3d.plot(xs, ys, zs, color=edge_col, lw=max(1.0, 0.45 * float(np.mean(rs))), alpha=0.9)

        ax_xy.set_aspect("equal")
        ax_xy.set_xlim(-106, 102)
        ax_xy.set_ylim(-102, 102)
        ax_xy.set_title(subtitle, fontsize=9, fontweight="bold", loc="left")
        ax_xy.set_xlabel("X [mm]", fontsize=8)
        ax_xy.set_ylabel("Y [mm]", fontsize=8)
        ax_xy.tick_params(labelsize=7)

        ax_side.set_xlim(-180, 180)
        ax_side.set_ylim(0, 58)
        ax_side.set_xlabel("Angle theta [deg]", fontsize=8)
        ax_side.set_ylabel("Z [mm]", fontsize=8)
        ax_side.set_title("Unrolled Side (theta vs Z)", fontsize=8)
        ax_side.grid(alpha=0.25)
        ax_side.tick_params(labelsize=7)

        ax_3d.set_xlim(-100, 100)
        ax_3d.set_ylim(-100, 100)
        ax_3d.set_zlim(0, 56)
        ax_3d.view_init(elev=28, azim=-125)
        ax_3d.set_title("3D View", fontsize=8)
        ax_3d.tick_params(labelsize=6)

    fig.suptitle("FluidForge Vascular v5 — StatorCoolingRing (5 Showcase Morphologies)", fontsize=14, fontweight="bold", y=0.995)
    fig.tight_layout(rect=[0, 0, 1, 0.99])
    fig.savefig(os.path.join(out_dir, "stator_5_morphologies_v5.png"), dpi=130)
    plt.close(fig)


def plot_box_1to6_morphologies(out_dir, summary):
    morphs = [
        ("Base", "Base (Alpha=0.68, Bal=0.25)"),
        ("AlphaLow_0.35", "High Bundling (Alpha=0.35)"),
        ("AlphaHigh_0.85", "Direct Paths (Alpha=0.85)"),
        ("BalanceHigh_0.75", "Path-Balanced (Bal=0.75)"),
    ]
    meta_map = {c["Name"]: c for c in summary["BoxCircular"]["Contrasts"]}

    fig = plt.figure(figsize=(17, 17), dpi=130)
    cmap = plt.get_cmap("viridis")

    pillars = [(35.0, 0.0, 7.0), (65.0, 14.0, 7.0), (65.0, -18.0, 7.0)]

    for row_idx, (key, title) in enumerate(morphs):
        csv_path = os.path.join(out_dir, f"box_{key}.csv")
        edges = load_centerlines(csv_path)
        meta = meta_map.get(key, {})
        status = "PASS" if meta.get("IsFeasible", False) else f"FAIL ({meta.get('WorstGate', '?')})"
        subtitle = (
            f"{title} [{status}] | L={meta.get('TotalLengthMm', 0):.0f} mm, "
            f"dP={meta.get('PressureDropPa', 0):.0f} Pa, Cv={meta.get('FlowImbalanceCv', 0):.3f}"
        )

        # Col 1: Top-down XY
        ax_xy = fig.add_subplot(4, 3, row_idx * 3 + 1)
        ax_xy.add_patch(Rectangle((0, -45), 120, 90, fill=False, ls="--", color="#333333", lw=1.0))
        for px, py, pr in pillars:
            ax_xy.add_patch(Circle((px, py), pr, color="#777777", alpha=0.6))
            ax_xy.add_patch(Circle((px, py), pr + 2.0, fill=False, ls=":", color="#777777", lw=0.7))
        ax_xy.add_patch(Rectangle((88.0 - 4.5, -15.0), 9.0, 30.0, color="#ff8c00", alpha=0.45, label="Crossbar Z=16"))

        # Col 2: Side XZ
        ax_xz = fig.add_subplot(4, 3, row_idx * 3 + 2)
        ax_xz.add_patch(Rectangle((0, 0), 120, 42, fill=False, ls="--", color="#333333", lw=1.0))
        for px, _, pr in pillars:
            ax_xz.add_patch(Rectangle((px - pr, 0), 2 * pr, 42, color="#777777", alpha=0.18))
        ax_xz.add_patch(Circle((88.0, 16.0), 4.5, color="#ff8c00", alpha=0.65))
        ax_xz.add_patch(Circle((88.0, 16.0), 6.5, fill=False, ls=":", color="#ff8c00", lw=0.8))

        # Col 3: 3D view
        ax_3d = fig.add_subplot(4, 3, row_idx * 3 + 3, projection="3d")
        for px, py, _ in pillars:
            ax_3d.plot([px, px], [py, py], [0, 42], color="#777777", lw=4.0, alpha=0.45)
        ax_3d.plot([88, 88], [-15, 15], [16, 16], color="#ff8c00", lw=4.0, alpha=0.7)

        for eid, pts in sorted(edges.items()):
            xs = np.array([p[0] for p in pts])
            ys = np.array([p[1] for p in pts])
            zs = np.array([p[2] for p in pts])
            rs = np.array([p[3] for p in pts])
            edge_col = plt.get_cmap("tab10")(eid % 10)

            for k in range(len(pts) - 1):
                z_norm = np.clip(0.5 * (zs[k] + zs[k + 1]) / 42.0, 0.0, 1.0)
                lw = max(0.9, 0.75 * (rs[k] + rs[k + 1]))
                ax_xy.plot(xs[k:k + 2], ys[k:k + 2], color=cmap(z_norm), lw=lw, solid_capstyle="round", alpha=0.9)
                ax_xz.plot(xs[k:k + 2], zs[k:k + 2], color=edge_col, lw=lw * 0.75, solid_capstyle="round", alpha=0.9)

            ax_3d.plot(xs, ys, zs, color=edge_col, lw=max(1.2, 0.5 * float(np.mean(rs))), alpha=0.9)

        ax_xy.set_aspect("equal")
        ax_xy.set_xlim(-5, 125)
        ax_xy.set_ylim(-50, 50)
        ax_xy.set_title(subtitle, fontsize=9, fontweight="bold", loc="left")
        ax_xy.set_xlabel("X [mm]", fontsize=8)
        ax_xy.set_ylabel("Y [mm]", fontsize=8)
        ax_xy.tick_params(labelsize=7)

        ax_xz.set_aspect("equal")
        ax_xz.set_xlim(-5, 125)
        ax_xz.set_ylim(-4, 46)
        ax_xz.set_title("Side View (X vs Z — Crossbar Detour)", fontsize=8)
        ax_xz.set_xlabel("X [mm]", fontsize=8)
        ax_xz.set_ylabel("Z [mm]", fontsize=8)
        ax_xz.grid(alpha=0.25)
        ax_xz.tick_params(labelsize=7)

        ax_3d.set_xlim(0, 120)
        ax_3d.set_ylim(-45, 45)
        ax_3d.set_zlim(0, 42)
        ax_3d.view_init(elev=25, azim=-120)
        ax_3d.set_title("3D View", fontsize=8)
        ax_3d.tick_params(labelsize=6)

    fig.suptitle("FluidForge Vascular v5 — BoxCoolingManifold1to6 (Domain 2, 4 Contrast Morphologies)", fontsize=14, fontweight="bold", y=0.995)
    fig.tight_layout(rect=[0, 0, 1, 0.99])
    fig.savefig(os.path.join(out_dir, "box_1to6_morphologies_v5.png"), dpi=130)
    plt.close(fig)


def plot_junction_cross_sections(out_dir):
    csv_path = os.path.join(out_dir, "cross_section_proof_v5.csv")
    groups = defaultdict(list)
    with open(csv_path, newline="", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            groups[(row["profile"], row["probe"])].append(row)

    profiles = ["Circular", "SmoothTeardrop45"]
    probes = [
        ("StraightTrunk", "Straight Trunk (r=5.0 mm)"),
        ("CurvedRisingBranchA", "Curved Rising Branch A (r=3.8 mm)"),
        ("NearJunctionRMask", "Near Smooth-Blend Junction (R_mask)"),
    ]

    fig, axes = plt.subplots(2, 3, figsize=(15, 9.5), dpi=130)
    for r_i, prof in enumerate(profiles):
        for c_i, (probe_key, probe_title) in enumerate(probes):
            ax = axes[r_i, c_i]
            rows = groups.get((prof, probe_key), [])
            if not rows:
                ax.set_title(f"{prof} / {probe_key} (missing)")
                continue

            u_vox = np.array([float(x["u_voxel_mm"]) for x in rows])
            v_vox = np.array([float(x["v_voxel_mm"]) for x in rows])
            u_ana = np.array([float(x["u_analytic_mm"]) for x in rows])
            v_ana = np.array([float(x["v_analytic_mm"]) for x in rows])
            # Close loops
            u_vox = np.append(u_vox, u_vox[0])
            v_vox = np.append(v_vox, v_vox[0])
            u_ana = np.append(u_ana, u_ana[0])
            v_ana = np.append(v_ana, v_ana[0])

            rms = float(rows[0]["rms_mm"])
            vx = float(rows[0]["voxel_size_mm"])
            rmask = float(rows[0]["r_mask_mm"])
            rad = float(rows[0]["fluid_radius_mm"])

            ax.plot(u_ana, v_ana, color="#1f77b4", lw=2.2, label="Analytic profile")
            ax.plot(u_vox, v_vox, color="#d62728", ls="--", lw=1.6, marker="o", ms=2.2, label="Measured voxel slice")
            ax.axhline(0, color="#cccccc", lw=0.7)
            ax.axvline(0, color="#cccccc", lw=0.7)
            ax.set_aspect("equal")
            lim = max(abs(u_ana).max(), abs(v_ana).max(), abs(u_vox).max(), abs(v_vox).max()) * 1.25
            ax.set_xlim(-lim, lim)
            ax.set_ylim(-lim, lim)
            ax.set_xlabel("Side axis [mm]", fontsize=8)
            ax.set_ylabel("Build-up axis (+Z) [mm]", fontsize=8)
            ax.set_title(
                f"{prof} — {probe_title}\nRMS = {rms:.4f} mm ({rms / vx:.3f}×vx, limit 0.60×vx) | R_mask={rmask:.1f} mm",
                fontsize=8.5,
                fontweight="bold",
            )
            ax.grid(alpha=0.25)
            if r_i == 0 and c_i == 0:
                ax.legend(fontsize=8, loc="upper right")
            ax.text(
                0.03, 0.04, f"r={rad:.1f} mm, vx={vx:.2f} mm, rays={len(rows)}/72",
                transform=ax.transAxes, fontsize=7.5,
                bbox=dict(boxstyle="round,pad=0.25", facecolor="white", alpha=0.85, edgecolor="#cccccc"),
            )

    fig.suptitle("FluidForge Vascular v5 — Perpendicular Voxel Cross-Section Proof (K5, VascularVoxelBuilder)", fontsize=13, fontweight="bold")
    fig.tight_layout(rect=[0, 0, 1, 0.96])
    fig.savefig(os.path.join(out_dir, "junction_smooth_blend_closeup_v5.png"), dpi=130)
    plt.close(fig)


def plot_atlas_summary(out_dir, summary):
    fig, axes = plt.subplots(2, 2, figsize=(16, 11.5), dpi=130)

    # (a) Feasibility bar chart across domains x profiles
    ax_bar = axes[0, 0]
    labels = [
        "Stator Circ\nHalton-2000",
        "Stator Circ\nRandom-200",
        "Stator Circ\nCorners-1024",
        "Stator Tear45\nHalton-1000",
        "Box 1->6 Circ\nHalton-500",
        "Box 1->6 Tear45\nHalton-500",
    ]
    rates = [
        summary["StatorCircular"]["Halton2000"]["FeasibleRatePct"],
        summary["StatorCircular"]["Random200"]["FeasibleRatePct"],
        summary["StatorCircular"]["Corners1024"]["FeasibleRatePct"],
        summary["StatorTeardrop45"]["Halton1000"]["FeasibleRatePct"],
        summary["BoxCircular"]["Halton500"]["FeasibleRatePct"],
        summary["BoxTeardrop45"]["Halton500"]["FeasibleRatePct"],
    ]
    colors = ["#2b8cbe", "#4eb3d3", "#7bccc4", "#e34a33", "#31a354", "#74c476"]
    bars = ax_bar.bar(range(len(labels)), rates, color=colors, edgecolor="#333333", lw=0.7)
    ax_bar.axhline(95.0, color="#1b7837", ls="--", lw=1.2, label="K2 Target Circular/Box (95%)")
    ax_bar.axhline(90.0, color="#d95f02", ls=":", lw=1.2, label="K2 Target Stator Teardrop (90%)")
    for b, val in zip(bars, rates):
        ax_bar.text(b.get_x() + b.get_width() / 2.0, val + 1.0, f"{val:.1f}%", ha="center", va="bottom", fontsize=8.5, fontweight="bold")
    ax_bar.set_xticks(range(len(labels)))
    ax_bar.set_xticklabels(labels, fontsize=8)
    ax_bar.set_ylim(0, 110)
    ax_bar.set_ylabel("Raw Feasible Rate (no repair/homotopy) [%]")
    ax_bar.set_title("(a) Twin Atlas Feasibility Across Domains & Profiles (K2)", fontweight="bold")
    ax_bar.legend(fontsize=8, loc="lower right")
    ax_bar.grid(axis="y", alpha=0.25)

    # (b) Hard-gate failure histogram
    ax_gate = axes[0, 1]
    gate_names = [
        "KeepInClearance", "ObstacleClearance", "SelfIntersection", "UnintendedCrossOrMerge",
        "SliverGap", "MinBranchRadius", "MaxTaperSlope", "MinBendRadiusRatio",
        "JunctionAngleBounds", "FluidVolumeBounds",
    ]
    suites = [
        ("Stator Circ H2000", summary["StatorCircular"]["Halton2000"], "#2b8cbe"),
        ("Stator Tear H1000", summary["StatorTeardrop45"]["Halton1000"], "#e34a33"),
        ("Box Circ H500", summary["BoxCircular"]["Halton500"], "#31a354"),
        ("Box Tear H500", summary["BoxTeardrop45"]["Halton500"], "#fe9929"),
    ]
    y_pos = np.arange(len(gate_names))
    bar_h = 0.20
    for s_idx, (s_label, s_data, s_col) in enumerate(suites):
        n_tot = max(1, s_data["Count"])
        gf = s_data["GateFailures"]
        pcts = [100.0 * gf.get(g, 0) / n_tot for g in gate_names]
        ax_gate.barh(y_pos + (s_idx - 1.5) * bar_h, pcts, height=bar_h, label=s_label, color=s_col)
    ax_gate.set_yticks(y_pos)
    ax_gate.set_yticklabels(gate_names, fontsize=8)
    ax_gate.invert_yaxis()
    ax_gate.set_xlabel("Failure share across suite [%]")
    ax_gate.set_title("(b) Hard-Gate Failure Breakdown (10 Hard Gates)", fontweight="bold")
    ax_gate.legend(fontsize=8, loc="lower right")
    ax_gate.grid(axis="x", alpha=0.25)

    # (c) Parameter-decile failure heatmap (Stator Circular Halton-2000)
    ax_hm = axes[1, 0]
    deciles = summary["StatorCircular"]["Deciles"]
    p_names = list(deciles.keys())
    mat = np.array([deciles[p] for p in p_names])
    vmax = max(10.0, float(mat.max()))
    im = ax_hm.imshow(mat, aspect="auto", cmap="YlOrRd", vmin=0.0, vmax=vmax)
    ax_hm.set_yticks(range(len(p_names)))
    ax_hm.set_yticklabels(p_names, fontsize=8)
    ax_hm.set_xticks(range(10))
    ax_hm.set_xticklabels([f"D{i + 1}" for i in range(10)], fontsize=8)
    ax_hm.set_xlabel("Parameter Decile (D1 = Min -> D10 = Max)")
    ax_hm.set_title("(c) Stator Circular Failure Rate [%] per Parameter Decile", fontweight="bold")
    for i in range(len(p_names)):
        for j in range(10):
            if mat[i, j] >= 0.5:
                ax_hm.text(j, i, f"{mat[i, j]:.0f}", ha="center", va="center", fontsize=6.5, color="black")
    fig.colorbar(im, ax=ax_hm, fraction=0.046, pad=0.04, label="Fail [%]")

    # (d) Sweep continuity curves (selected key axes through Base)
    ax_sw = axes[1, 1]
    sweep_csv = os.path.join(out_dir, "stator_circular_sweeps.csv")
    sweep_rows = defaultdict(list)
    with open(sweep_csv, newline="", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            if row["Anchor"] == "Base":
                sweep_rows[row["Axis"]].append(row)

    key_axes = ["BranchingAlpha", "UpperLowerSplitBias", "PathBalanceWeight", "TargetBranchAngleDeg", "ObstacleOverpassBias"]
    for axis in key_axes:
        rows = sweep_rows.get(axis, [])
        if not rows:
            continue
        xs = np.linspace(0.0, 1.0, len(rows))
        ys = np.array([float(r["TotalLengthMm"]) for r in rows])
        jumps = [i for i, r in enumerate(rows) if r["TopoJump"] == "1"]
        line, = ax_sw.plot(xs, ys, lw=1.8, label=f"{axis} ({len(jumps)} jumps)")
        if jumps:
            ax_sw.scatter(xs[jumps], ys[jumps], color=line.get_color(), marker="x", s=45, zorder=5)

    sw_meta = summary["StatorCircular"]["Sweeps"]
    rt_meta = summary["StatorCircular"]["RuntimeSequentialHalton100"]
    kd_meta = summary["StatorCircular"]["KDivHalton200"]
    ax_sw.set_xlabel("Normalized sweep coordinate [0 = Min, 1 = Max]")
    ax_sw.set_ylabel("Total centerline length [mm]")
    ax_sw.set_title(
        f"(d) Parameter Sweep Continuity (Base, 41 pts/axis) | MaxJumps={sw_meta['MaxJumpsPerSweep']} (K4<=3)",
        fontweight="bold",
    )
    ax_sw.legend(fontsize=7.5, loc="best")
    ax_sw.grid(alpha=0.25)
    ax_sw.text(
        0.02, 0.03,
        f"K3 K_DIV: std(L)={kd_meta['StdTotalLengthMm']:.1f} mm, std(Bif)={kd_meta['StdMeanBifDistMm']:.1f} mm, std(Spr)={kd_meta['StdMeanSpreadMm']:.2f} mm\n"
        f"K6 Runtime (seq): mean={rt_meta['MeanMs']:.1f} ms (<100), p95={rt_meta['P95Ms']:.1f} ms (<250)",
        transform=ax_sw.transAxes, fontsize=7.5,
        bbox=dict(boxstyle="round,pad=0.3", facecolor="white", alpha=0.9, edgecolor="#888888"),
    )

    fig.suptitle("FluidForge Vascular v5 — Twin Atlas Summary Dashboard (V.6b)", fontsize=14, fontweight="bold")
    fig.tight_layout(rect=[0, 0, 1, 0.96])
    fig.savefig(os.path.join(out_dir, "atlas_summary_v5.png"), dpi=130)
    plt.close(fig)


def main():
    summary_path = os.path.join(PREVIEW_DIR, "atlas_summary_v5.json")
    if not os.path.exists(summary_path):
        raise SystemExit(f"Missing {summary_path}. Run VascularAtlasRunner with RUN_VASCULAR_V5_ATLAS=1 first.")
    with open(summary_path, encoding="utf-8") as f:
        summary = json.load(f)

    plot_stator_5_morphologies(PREVIEW_DIR, summary)
    plot_box_1to6_morphologies(PREVIEW_DIR, summary)
    plot_junction_cross_sections(PREVIEW_DIR)
    plot_atlas_summary(PREVIEW_DIR, summary)
    print(f"Generated 4 preview PNGs in {PREVIEW_DIR}")


if __name__ == "__main__":
    main()
