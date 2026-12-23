#!/usr/bin/env python3
"""Measure where the scripted pick works, and how much position error it tolerates.

python3 code/benchmark.py            # writes docs/results/*.csv and docs/media/*.png
"""
import csv
from multiprocessing import Pool, cpu_count
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from picker import Picker

ROOT = Path(__file__).resolve().parents[1]
ANGLES = (0, 45)
NAMES = {0: "vertical", 45: "45 degrees"}
COLOURS = {0: "#2563eb", 45: "#ea580c"}
ERRORS_MM = (0, 2, 4, 6, 8, 10, 12, 15, 20, 25, 30)
X_RANGE, Y_RANGE = (-0.25, 0.25), (-0.48, -0.16)
_picker = None


def run(job):
    global _picker
    _picker = _picker or Picker()
    angle, x, y, yaw, dx, dy = job
    r = _picker.pick_and_place((x, y, yaw), angle_deg=angle, position_error=(dx, dy))
    planned = not np.isnan(r.grasp_tilt_deg)
    return dict(angle=angle, x=x, y=y, yaw=yaw, dx=dx, dy=dy, reachable=int(planned),
                lifted=int(r.lifted), success=int(r.success), place_error_mm=round(1000 * r.place_error, 2))


def save(rows, name):
    path = ROOT / "docs" / "results" / name
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)


def table_jobs(n=600):
    rng = np.random.default_rng(0)
    poses = [(rng.uniform(*X_RANGE), rng.uniform(*Y_RANGE), rng.uniform(-np.pi / 4, np.pi / 4)) for _ in range(n)]
    return [(a, *p, 0.0, 0.0) for a in ANGLES for p in poses]


def error_jobs(n=200):
    """Cubes well inside the workspace; the believed position is off by a set distance."""
    rng = np.random.default_rng(1)
    jobs = []
    for _ in range(n):
        pose = (rng.uniform(-0.10, 0.10), rng.uniform(-0.40, -0.28), rng.uniform(-np.pi / 4, np.pi / 4))
        heading = rng.uniform(0, 2 * np.pi)
        jobs += [(a, *pose, mm / 1000 * np.cos(heading), mm / 1000 * np.sin(heading))
                 for a in ANGLES for mm in ERRORS_MM]
    return jobs


def plot_table(rows):
    fig, axes = plt.subplots(1, 2, figsize=(11, 4.2), sharey=True)
    for ax, angle in zip(axes, ANGLES):
        mine = [r for r in rows if r["angle"] == angle]
        for ok, colour, label in ((1, "#16a34a", "placed"), (0, "#dc2626", "failed")):
            sel = [r for r in mine if r["success"] == ok]
            ax.scatter([r["x"] for r in sel], [r["y"] for r in sel], s=11, c=colour, label=label)
        ax.scatter([0], [0], marker="s", s=90, c="black")
        ax.annotate("robot base", (0, 0), (0.012, -0.012), fontsize=8)
        rate = 100 * np.mean([r["success"] for r in mine])
        ax.set_title(f"{NAMES[angle]}: {rate:.0f}% of {len(mine)} positions")
        ax.set_aspect("equal")
        ax.set_ylim(-0.50, 0.03)
        ax.set_xlabel("x (m)")
    axes[0].set_ylabel("y (m)")
    axes[1].legend(loc="upper right", fontsize=8)
    fig.tight_layout()
    fig.savefig(ROOT / "docs" / "media" / "where-it-works.png", dpi=130)


def plot_error(rows):
    fig, ax = plt.subplots(figsize=(7, 4))
    for angle in ANGLES:
        rate = [100 * np.mean([r["success"] for r in rows if r["angle"] == angle
                               and round(1000 * np.hypot(r["dx"], r["dy"])) == mm]) for mm in ERRORS_MM]
        ax.plot(ERRORS_MM, rate, "o-", color=COLOURS[angle], label=NAMES[angle])
    ax.set_xlabel("error in the cube position the arm is given (mm)")
    ax.set_ylabel("placed within 30 mm (%)")
    ax.set_ylim(0, 105)
    ax.grid(alpha=0.3)
    ax.legend()
    fig.tight_layout()
    fig.savefig(ROOT / "docs" / "media" / "position-error.png", dpi=130)


if __name__ == "__main__":
    with Pool(max(1, cpu_count() - 4)) as pool:
        table = pool.map(run, table_jobs(), chunksize=4)
        save(table, "positions.csv")
        plot_table(table)
        errors = pool.map(run, error_jobs(), chunksize=4)
        save(errors, "position_error.csv")
        plot_error(errors)
    for angle in ANGLES:
        t = [r for r in table if r["angle"] == angle]
        reach = [r for r in t if r["reachable"]]
        print(f"{NAMES[angle]}: reachable {len(reach)}/{len(t)}, placed {sum(r['success'] for r in t)}, "
              f"median error {np.median([r['place_error_mm'] for r in t if r['success']]):.1f} mm")
        for mm in ERRORS_MM:
            s = [r["success"] for r in errors if r["angle"] == angle and round(1000 * np.hypot(r["dx"], r["dy"])) == mm]
            print(f"  {mm} mm off: {100 * np.mean(s):.0f}%")
