#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Offline analysis of a Task 1 run.

Reads ``evidence/task1_trajectory.csv`` + ``task1_summary.json`` and writes

  * evidence/task1_trajectory.png  - labelled trajectory plot
  * evidence/task1_metrics.json    - objective accuracy metrics

Metrics are computed against the ideal letter-T segments:
  * coverage  = fraction of points along each ideal segment that have an
                actual odometry sample within 20 mm (path was drawn)
  * deviation = largest distance from an ideal segment sample to the closest
                actual odometry sample.
"""

import argparse
import csv
import json
import math
import os
import sys

import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import FancyArrowPatch  # noqa: E402

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(REPO_ROOT, "src", "exam_bot", "scripts"))
from trajectory_core import (  # noqa: E402
    BAR_HALF_WIDTH,
    STEM_HEIGHT,
    T2_OFFSET_X,
    T1_SEGMENTS,
    T2_SEGMENTS,
    TRANSFER_SEGMENTS,
)

T_SHAPES = {
    "T1_stem": ((0.0, 0.0), (0.0, STEM_HEIGHT)),
    "T1_top_bar": ((-BAR_HALF_WIDTH, STEM_HEIGHT), (BAR_HALF_WIDTH, STEM_HEIGHT)),
    "T2_stem": ((T2_OFFSET_X, 0.0), (T2_OFFSET_X, STEM_HEIGHT)),
    "T2_top_bar": (
        (T2_OFFSET_X - BAR_HALF_WIDTH, STEM_HEIGHT),
        (T2_OFFSET_X + BAR_HALF_WIDTH, STEM_HEIGHT),
    ),
}


def load_run(csv_path, summary_path):
    with open(summary_path) as f:
        summary = json.load(f)
    rows = []
    with open(csv_path) as f:
        for row in csv.DictReader(f):
            rows.append(
                (
                    float(row["t"]),
                    float(row["x"]),
                    float(row["y"]),
                    float(row["yaw"]),
                    float(row["v_cmd"]),
                    float(row["w_cmd"]),
                )
            )
    arr = np.asarray(rows, dtype=float)
    sx, sy = summary["start_odom"]["x"], summary["start_odom"]["y"]
    arr[:, 1] -= sx
    arr[:, 2] -= sy
    return arr, summary


def sample_segment(p0, p1, n=201):
    t = np.linspace(0.0, 1.0, n)[:, None]
    return np.asarray(p0)[None, :] * (1 - t) + np.asarray(p1)[None, :] * t


def nearest_distances(target_xy, cloud_xy):
    d = np.linalg.norm(target_xy[:, None, :] - cloud_xy[None, :, :], axis=2)
    return d.min(axis=1)


def compute_metrics(arr, summary):
    xy = arr[:, 1:3]
    metrics = {}
    coverage = {}
    for name, (p0, p1) in T_SHAPES.items():
        samples = sample_segment(p0, p1)
        dists = nearest_distances(samples, xy)
        coverage[name] = {
            "coverage_within_20mm": float(np.mean(dists <= 0.02)),
            "coverage_within_10mm": float(np.mean(dists <= 0.010)),
            "max_nearest_distance_m": float(dists.max()),
            "mean_nearest_distance_m": float(dists.mean()),
        }
    metrics["segments"] = coverage
    metrics["min_coverage_within_20mm"] = min(
        v["coverage_within_20mm"] for v in coverage.values()
    )

    # Accuracy of the straight lines: lateral deviation of samples near a line.
    lateral = {}
    for name, (p0, p1) in T_SHAPES.items():
        p0 = np.asarray(p0)
        p1 = np.asarray(p1)
        u = (p1 - p0) / np.linalg.norm(p1 - p0)
        rel = xy - p0
        along = rel @ u
        perp = rel @ np.array([-u[1], u[0]])
        seg_len = np.linalg.norm(p1 - p0)
        mask = (along > 0.05) & (along < seg_len - 0.05) & (np.abs(perp) < 0.05)
        if mask.any():
            lateral[name] = {
                "samples": int(mask.sum()),
                "max_abs_lateral_dev_m": float(np.abs(perp[mask]).max()),
                "mean_abs_lateral_dev_m": float(np.abs(perp[mask]).mean()),
            }
    metrics["straightness"] = lateral

    end_target = np.array([T2_OFFSET_X, STEM_HEIGHT])
    metrics["final_pose_error_to_plan_end_m"] = float(
        np.linalg.norm(xy[-1] - end_target)
    )
    metrics["final_position"] = [float(xy[-1, 0]), float(xy[-1, 1])]
    metrics["duration_sim_s"] = summary["sim_duration_sec"]
    metrics["driven_length_m"] = summary["driven_length_m"]
    metrics["plan_length_m"] = summary["plan_length_m"]
    metrics["path_length_ratio"] = summary["driven_length_m"] / summary["plan_length_m"]
    metrics["stopped_after_finish"] = summary["stopped_after_finish"]
    metrics["post_finish_displacement_m"] = summary["post_finish_displacement_m"]
    metrics["success"] = summary["success"]
    return metrics


def draw_plot(arr, summary, metrics, out_png):
    plt.rcParams.update({
        "font.size": 10.5,
        "axes.titlesize": 13,
        "axes.titleweight": "bold",
    })
    fig = plt.figure(figsize=(13.2, 9.6))
    gs = fig.add_gridspec(2, 1, height_ratios=[4.6, 1.15], hspace=0.28,
                          left=0.07, right=0.975, top=0.945, bottom=0.065)
    ax = fig.add_subplot(gs[0])
    ax2 = fig.add_subplot(gs[1])

    # ideal T shapes
    ideal_plotted = False
    for segs in (T1_SEGMENTS, T2_SEGMENTS):
        for (a, b) in segs:
            ax.plot([a[0], b[0]], [a[1], b[1]], color="#18a558", lw=6,
                    alpha=0.28, solid_capstyle="round",
                    label=("ideal T shape (target)" if not ideal_plotted else None))
            ideal_plotted = True
    for (a, b) in TRANSFER_SEGMENTS:
        ax.plot([a[0], b[0]], [a[1], b[1]], color="#888888", lw=2.0,
                ls=(0, (4, 4)), alpha=0.65, label="transfer legs (not part of the T)")

    # actual trajectory
    ax.plot(arr[:, 1], arr[:, 2], color="#1f6bff", lw=2.4,
            label="actual trajectory (/odom)", zorder=3)

    # start / end markers
    ax.scatter([arr[0, 1]], [arr[0, 2]], s=110, color="#ff8c00", edgecolor="k",
               zorder=5, label="start")
    ax.scatter([arr[-1, 1]], [arr[-1, 2]], s=170, marker="*", color="#e31a1c",
               edgecolor="k", zorder=6, label="end (auto stop)")

    # heading arrow at the start
    yaw0 = summary["start_odom"]["yaw"]
    ax.add_patch(FancyArrowPatch(
        (arr[0, 1], arr[0, 2]),
        (arr[0, 1] + 0.28 * math.cos(yaw0), arr[0, 2] + 0.28 * math.sin(yaw0)),
        arrowstyle="-|>", mutation_scale=15, lw=2.0, color="#ff8c00", zorder=5))

    # Annotate T1 / T2 and dimensions
    for cx, name in ((0.0, "T1"), (T2_OFFSET_X, "T2")):
        ax.text(cx, STEM_HEIGHT + 0.17, name, ha="center", va="bottom",
                fontsize=22, fontweight="bold", color="#127a42")
    ax.annotate("", xy=(T2_OFFSET_X - BAR_HALF_WIDTH, 1.28),
                xytext=(T2_OFFSET_X + BAR_HALF_WIDTH, 1.28),
                arrowprops=dict(arrowstyle="<->", color="#444444", lw=1.2))
    ax.text(T2_OFFSET_X, 1.31, "bar = 0.90 m", ha="center", va="bottom",
            fontsize=9, color="#333333")
    ax.annotate("", xy=(-0.62, 0.0), xytext=(-0.62, STEM_HEIGHT),
                arrowprops=dict(arrowstyle="<->", color="#444444", lw=1.2))
    ax.text(-0.66, STEM_HEIGHT / 2, "stem = 1.00 m", ha="center", va="center",
            rotation=90, fontsize=9, color="#333333")

    # stats text box
    stats = "\n".join([
        "run: %s" % summary.get("run_name", "task1"),
        "sim duration: %.1f s" % summary["sim_duration_sec"],
        "driven path: %.2f m (plan %.2f m)" % (
            summary["driven_length_m"], summary["plan_length_m"]),
        "final error to plan end: %.1f mm" % (
            metrics["final_pose_error_to_plan_end_m"] * 1000.0),
        "worst T-coverage (<=20 mm): %.1f %%" % (
            100.0 * metrics["min_coverage_within_20mm"]),
        "max |lateral| deviation: %.1f mm" % (
            1000.0 * max(v["max_abs_lateral_dev_m"]
                         for v in metrics["straightness"].values())),
        "drift after stop: %.2f mm" % (
            summary["post_finish_displacement_m"] * 1000.0),
    ])
    ax.text(0.985, 0.035, stats, transform=ax.transAxes, ha="right", va="bottom",
            fontsize=9.6, family="monospace",
            bbox=dict(boxstyle="round,pad=0.45", fc="#f7f9fc", ec="#9bb0c9", alpha=0.95))

    ax.set_xlim(-0.82, 2.52)
    ax.set_ylim(-0.24, 1.52)
    ax.set_aspect("equal", adjustable="box")
    ax.set_xlabel("x in odom frame (m)  -  world +x")
    ax.set_ylabel("y in odom frame (m)  -  robot starts facing +y")
    ax.set_title("Task 1  |  TurtleBot3 Burger in Gazebo: two letter-T trajectories drawn autonomously")
    ax.grid(True, color="#d8dde5", lw=0.7)
    ax.set_axisbelow(True)
    ax.legend(loc="lower left", fontsize=8.8, framealpha=0.95)

    # velocity commands
    t = arr[:, 0]
    ax2.plot(t, arr[:, 4], color="#1f6bff", lw=1.3, label="linear.x command (m/s)")
    ax2.set_xlabel("simulation time (s)")
    ax2.set_ylabel("|v| m/s", color="#1f6bff")
    ax2.tick_params(axis="y", labelcolor="#1f6bff")
    ax2.grid(True, color="#e1e5ec", lw=0.6)
    ax2.set_xlim(0, max(t[-1], 1.0))
    ax2.set_ylim(-0.01, 0.30)
    ax2b = ax2.twinx()
    ax2b.plot(t, arr[:, 5], color="#e67e22", lw=0.9, alpha=0.85,
              label="angular.z command (rad/s)")
    ax2b.set_ylabel("angular.z rad/s", color="#d4691b")
    ax2b.tick_params(axis="y", labelcolor="#d4691b")
    ax2b.set_ylim(-1.8, 1.8)
    lines = ax2.get_lines() + ax2b.get_lines()
    ax2.legend(lines, [l.get_label() for l in lines], loc="upper right",
               fontsize=8.5, ncol=2, framealpha=0.95)
    ax2.set_title("Commanded velocities over time (zero commands at the end -> automatic stop)",
                  fontsize=10.5)

    fig.savefig(out_png, dpi=150)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--evidence", default=os.path.join(REPO_ROOT, "evidence"))
    parser.add_argument("--run-name", default="task1")
    args = parser.parse_args()

    csv_path = os.path.join(args.evidence, args.run_name + "_trajectory.csv")
    summary_path = os.path.join(args.evidence, args.run_name + "_summary.json")
    arr, summary = load_run(csv_path, summary_path)
    metrics = compute_metrics(arr, summary)
    metrics["run_name"] = args.run_name
    metrics["source_csv"] = os.path.basename(csv_path)

    out_png = os.path.join(args.evidence, args.run_name + "_trajectory.png")
    out_json = os.path.join(args.evidence, args.run_name + "_metrics.json")
    draw_plot(arr, summary, metrics, out_png)
    with open(out_json, "w") as f:
        json.dump(metrics, f, indent=2)

    print(json.dumps(metrics, indent=2))
    print("plot:", out_png)


if __name__ == "__main__":
    main()
