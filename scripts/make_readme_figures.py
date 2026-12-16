#!/usr/bin/env python3
# Copyright 2026 Mrityunjay Tiwari
# SPDX-License-Identifier: Apache-2.0
"""make_readme_figures.py - regenerate docs/images/*.png from results/ and the config files.
Usage: python3 scripts/make_readme_figures.py <path to repository root>"""

import collections
import csv
import sys
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch, Rectangle, Circle, Polygon

R = sys.argv[1]
OUT = R + "/docs/images/"
BLUE, ORANGE, T1, T2, GRID = "#257de0", "#f47230", "#191919", "#666666", "#e6e6e6"
plt.rcParams.update(
    {
        "font.size": 10,
        "axes.edgecolor": "#bbbbbb",
        "axes.labelcolor": T2,
        "xtick.color": T2,
        "ytick.color": T2,
        "axes.spines.top": False,
        "axes.spines.right": False,
    }
)


def load(p):
    return list(csv.DictReader(open(p)))


b = load(R + "/results/baseline_centre_drop/pick_place_metrics.csv")
f = load(R + "/results/final_slot_drop/pick_place_metrics.csv")
rate = (
    lambda rows, src: 100
    * sum(r["success"] == "True" for r in rows if r["targets_source"] == src)
    / sum(r["targets_source"] == src for r in rows)
)
# Figure 1: overall success before/after
fig, ax = plt.subplots(figsize=(7, 3.6))
w = 0.34
xs = [0, 1]
for i, (src, col, lab) in enumerate(
    [("camera", BLUE, "Camera targets"), ("ground_truth", ORANGE, "Ground-truth targets")]
):
    vals = [rate(b, src), rate(f, src)]
    pos = [x + (i - 0.5) * (w + 0.02) for x in xs]
    bars = ax.bar(pos, vals, w, color=col, label=lab, zorder=3)
    for p, v in zip(pos, vals):
        ax.text(p, v + 1.5, f"{v:.1f}%", ha="center", va="bottom", color=T1, fontsize=9)
ax.set_xticks(
    xs,
    [
        "Baseline: all objects dropped\nat bin centre",
        "Final: three drop slots per bin\n+ hanging-object correction",
    ],
)
ax.set_ylim(0, 110)
ax.set_ylabel("Objects sorted correctly (%)")
ax.yaxis.grid(True, color=GRID, zorder=0)
ax.set_axisbelow(True)
ax.legend(frameon=False, loc="upper left", fontsize=9)
ax.set_title(
    "Sorting success, 10 randomised trials × 6 objects per condition", color=T1, fontsize=10.5, loc="left"
)
plt.tight_layout()
plt.savefig(OUT + "before_after_success.png", dpi=200)
plt.close()
# Figure 2: success by order into the bin (camera runs)
order = {
    "blue": ["blue_cube", "blue_cylinder", "blue_cuboid"],
    "green": ["green_cube", "green_cuboid", "green_cylinder"],
}


def byorder(rows):
    n = collections.Counter()
    ok = collections.Counter()
    for r in rows:
        if r["targets_source"] != "camera":
            continue
        k = order[r["colour"]].index(r["object"])
        n[k] += 1
        ok[k] += r["success"] == "True"
    return [100 * ok[k] / n[k] for k in range(3)]


fig, ax = plt.subplots(figsize=(7, 3.8))
xs = [0, 1, 2]
for i, (rows, col, lab) in enumerate(
    [(b, "#9c9c9c", "Baseline (centre drop)"), (f, BLUE, "Final (slot drop)")]
):
    vals = byorder(rows)
    pos = [x + (i - 0.5) * (w + 0.02) for x in xs]
    ax.bar(pos, vals, w, color=col, label=lab, zorder=3)
    for p, v in zip(pos, vals):
        ax.text(p, v + 1.5, f"{v:.0f}%", ha="center", va="bottom", color=T1, fontsize=9)
ax.set_xticks(xs, ["1st object into its bin", "2nd object", "3rd object"])
ax.set_ylim(0, 112)
ax.set_ylabel("Success (%)")
ax.yaxis.grid(True, color=GRID)
ax.set_axisbelow(True)
ax.legend(frameon=False, loc="lower center", bbox_to_anchor=(0.5, -0.32), ncol=2, fontsize=9)
ax.set_title("Success by order of arrival in the bin (camera runs)", color=T1, fontsize=10.5, loc="left")
plt.tight_layout()
plt.savefig(OUT + "success_by_bin_order.png", dpi=200)
plt.close()

# Figure 3: system architecture
fig, ax = plt.subplots(figsize=(11.5, 5.6))
ax.set_xlim(0, 112)
ax.set_ylim(0, 58)
ax.axis("off")


def box(x, y, w, h, title, sub, fc="#eef4fc", ec=BLUE):
    ax.add_patch(
        FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.4,rounding_size=1.2", fc=fc, ec=ec, lw=1.2)
    )
    ax.text(x + w / 2, y + h - 2.4, title, ha="center", va="top", fontsize=9.3, color=T1, weight="bold")
    ax.text(x + w / 2, y + h - 6.2, sub, ha="center", va="top", fontsize=7.7, color=T2, linespacing=1.35)


def arr(p1, p2, lab=None, lx=None, ly=None, rad=0.0, ha="center"):
    ax.add_patch(
        FancyArrowPatch(
            p1,
            p2,
            arrowstyle="-|>",
            mutation_scale=11,
            color="#555555",
            lw=1.1,
            connectionstyle=f"arc3,rad={rad}",
        )
    )
    if lab:
        ax.text(
            lx, ly, lab, ha=ha, va="center", fontsize=7.3, color=T2, bbox=dict(fc="white", ec="none", pad=0.6)
        )


G = "#f4f4f4"
GE = "#9c9c9c"
box(
    1,
    30,
    22,
    17,
    "Gazebo (Ignition Fortress)",
    "work cell world\n2 RGB cameras 640×360 @ 15 Hz\nDART physics, 2 ms step\nDetachableJoint grasp",
    G,
    GE,
)
box(
    31,
    33,
    20,
    14,
    "ros_gz_bridge",
    "images, camera_info, /clock\nground-truth poses\nattach / detach commands",
    G,
    GE,
)
box(59, 33, 20, 14, "object_detector.py", "HSV segmentation\npixel → table-plane ray\ntwo-camera fusion")
box(
    87,
    30,
    23,
    17,
    "pick_place_experiment.py",
    "trial reset & randomisation\ndata association\ngrasp / lift / slot place\nverification + CSV metrics",
)
box(
    59,
    5,
    20,
    15,
    "MoveIt 2 (move_group)",
    "KDL position-only IK\nOMPL RRTConnect\nplanning scene (table, bins,\nobjects as cylinders)",
)
box(31, 5, 20, 15, "ros2_control", "gz_ros2_control @ 100 Hz\narm & gripper\ntrajectory controllers", G, GE)
box(87, 5, 23, 15, "Outputs", "pick_place_metrics.csv\nanalyze_results.py →\nsummary tables, figures")
arr((23.4, 40), (30.6, 40))
arr((51.4, 40), (58.6, 40), "images", 55, 42.6)
arr((79.4, 40), (86.6, 40), "detections", 83, 42.6)
arr((41, 47.5), (98.5, 47.5), "ground-truth poses (scoring only)", 70, 53.5, rad=-0.12)
arr((92, 29.6), (79.4, 15), "plan, then execute", 80, 25, ha="left")
arr((58.6, 12.5), (51.4, 12.5), "trajectories", 55, 15.2)
arr((30.6, 12.5), (12, 29.6), "joint commands / states", 16, 18, ha="left")
arr((104, 29.6), (104, 20.4), "one row per object", 105, 25, ha="left")
ax.text(
    1,
    0.6,
    "Grey = simulator side (replaced by real cameras and servo drivers on a physical prototype);  "
    "blue = project software.",
    fontsize=7.6,
    color=T2,
)
plt.tight_layout()
plt.savefig(OUT + "system_architecture.png", dpi=200)
plt.close()

# Figure 4: work cell top view
import yaml

cfg = yaml.safe_load(open(R + "/src/manipulator_description/config/objects.yaml"))
cams = yaml.safe_load(open(R + "/src/manipulator_description/config/cameras.yaml"))["cameras"]
fig, ax = plt.subplots(figsize=(8, 7.2))
ax.set_aspect("equal")
ax.add_patch(Rectangle((0.75 - 1.3, -0.15 - 1.8), 2.6, 3.6, fc="#f3ece4", ec="#b59b80", lw=1))
ax.text(-0.5, -1.9, "table (top z = 0.48 m)", fontsize=8, color=T2, va="bottom")
ax.add_patch(Rectangle((0.75 - 0.525, -1.35 - 0.49), 1.05, 0.98, fc="#e4e4e4", ec="#9c9c9c"))
ax.text(0.75, -1.78, "robot platform", ha="center", fontsize=8, color=T2)
ax.add_patch(Circle((0.772, -1.293), 0.09, fc="#555555"))
ax.text(0.9, -1.25, "robot base\n(0.772, −1.293, 0.530)", fontsize=7.5, color=T1)
colmap = {"blue": BLUE, "green": "#008a17"}
import math

for o in cfg["objects"]:
    x, y, z, yaw = o["pose"]
    c = colmap[o["colour"]]
    if o["shape"] == "cylinder":
        ax.add_patch(Circle((x, y), 0.075, fc=c, ec="white", lw=1.5))
    else:
        L, W = o["size"][0] / 2, o["size"][1] / 2
        pts = [
            (x + dx * math.cos(yaw) - dy * math.sin(yaw), y + dx * math.sin(yaw) + dy * math.cos(yaw))
            for dx, dy in [(-L, -W), (L, -W), (L, W), (-L, W)]
        ]
        ax.add_patch(Polygon(pts, fc=c, ec="white", lw=1.5))
    ax.text(x, y - 0.16, o["name"].replace("_", "\n"), ha="center", va="top", fontsize=7, color=T1)
ax.add_patch(Rectangle((-0.9, -0.8), 3.3, 0.85, fill=False, ec="#9c9c9c", ls="--", lw=1))
ax.text(2.0, -0.77, "detector pick zone (ROI)", fontsize=7.5, color=T2, va="bottom", ha="right")
for col, bb in cfg["bins"].items():
    cx, cy = bb["centre"]
    sx, sy = bb["size"][:2]
    ax.add_patch(Rectangle((cx - sx / 2, cy - sy / 2), sx, sy, fc="none", ec=colmap[col], lw=2.5))
    for i, (dx, dy) in enumerate([(-0.10, -0.06), (0.10, -0.06), (0.0, 0.08)]):
        ax.plot(cx + dx, cy + dy, marker="x", color=colmap[col], ms=7, mew=1.6)
        ax.text(cx + dx + 0.02, cy + dy + 0.015, str(i + 1), fontsize=7, color=T1)
    ax.text(cx, cy + sy / 2 + 0.04, f"{bb['name']} ({col})", ha="center", fontsize=8, color=T1)
for c in cams:
    x, y, _ = c["xyz"]
    yaw = c["rpy"][2]
    ax.add_patch(
        Polygon(
            [
                (x, y),
                (x + 0.5 * math.cos(yaw - 0.65), y + 0.5 * math.sin(yaw - 0.65)),
                (x + 0.5 * math.cos(yaw + 0.65), y + 0.5 * math.sin(yaw + 0.65)),
            ],
            fc="#d9d9d9",
            ec="#777777",
            alpha=0.8,
        )
    )
    ax.plot(x, y, "s", color="#333333", ms=8)
    ax.text(
        x,
        y + 0.08,
        f"{c['name']}\n(z = {c['xyz'][2]} m, pitch {math.degrees(c['rpy'][1]):.0f}°)",
        ha="center",
        fontsize=7.5,
        color=T1,
    )
ax.set_xlim(-0.8, 2.35)
ax.set_ylim(-2.0, 1.95)
ax.set_xlabel("world x (m)")
ax.set_ylabel("world y (m)")
ax.set_title(
    "Work cell, top view (nominal object poses; × = drop slots 1–3)", color=T1, fontsize=10.5, loc="left"
)
plt.tight_layout()
plt.savefig(OUT + "workcell_top_view.png", dpi=200)
plt.close()
print("ok")
