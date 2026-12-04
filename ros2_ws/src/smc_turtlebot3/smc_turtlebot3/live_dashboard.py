#!/usr/bin/env python3
"""Real-time dashboard for TurtleBot3 SMC experiments."""
import csv
import glob
import os
import sys
from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation


def newest_csv(folder, trajectory_name):
    pattern = f"{trajectory_name}_*.csv"
    files = sorted(glob.glob(str(Path(folder) / pattern)), key=os.path.getmtime)
    return Path(files[-1]) if files else None


def load_rows(path):
    if path is None or not path.exists():
        return []
    try:
        with path.open(newline="", encoding="utf-8") as f:
            return list(csv.DictReader(f))
    except (OSError, csv.Error):
        return []


def as_float(rows, key):
    values = []
    for row in rows:
        try:
            values.append(float(row[key]))
        except (ValueError, KeyError, TypeError):
            values.append(float("nan"))
    return values


def main():
    folder = Path(sys.argv[1]) if len(sys.argv) > 1 else Path("results")
    trajectory_name = sys.argv[2] if len(sys.argv) > 2 else "figure_eight"
    initial_error = float(sys.argv[3]) if len(sys.argv) > 3 else 0.50
    reference_x, reference_y = [], []
    print(f"Dashboard watching CSV folder: {folder.resolve()}", flush=True)
    plt.ion()
    fig, axes = plt.subplots(2, 2, figsize=(13, 8))
    ax_path, ax_err, ax_s, ax_cmd = axes.flat
    fig.suptitle("TurtleBot3 SMC — LIVE experiment monitor", fontsize=15)
    fig.tight_layout(rect=(0, 0, 1, 0.95))

    # Create artists once. Only their data changes, so the plots visibly grow
    # in real time instead of being cleared/re-rendered from scratch.
    ref_line, = ax_path.plot([], [], "--", label="Controller reference", linewidth=1.8)
    ref_start, = ax_path.plot([], [], "s", markersize=8, label="Reference start")
    robot_line, = ax_path.plot([], [], label="Robot actual path", linewidth=1.8)
    start_mark, = ax_path.plot([], [], "o", markersize=7, label="Robot initial position")
    current_mark, = ax_path.plot([], [], "x", markersize=9, label="Current")
    disturbance_mark, = ax_path.plot([], [], "r.", markersize=10, label="Detected disturbance / recovery")
    ax_path.set_title(f"Analytical path: {trajectory_name}"); ax_path.set_xlabel("x (m)"); ax_path.set_ylabel("y (m)")
    ax_path.grid(True); ax_path.legend(loc="best"); ax_path.set_aspect("equal", adjustable="datalim")

    err_lines = [ax_err.plot([], [], label=n)[0] for n in ("ex (m)", "ey (m)", "eθ (rad)")]
    ax_err.set_title("Tracking errors"); ax_err.set_xlabel("Simulation time (s)")
    ax_err.grid(True); ax_err.legend(loc="best")
    s_lines = [ax_s.plot([], [], label=n)[0] for n in ("s1", "s2")]
    ax_s.axhline(0, linewidth=0.7); ax_s.set_title("Sliding surfaces")
    ax_s.set_xlabel("Simulation time (s)"); ax_s.grid(True); ax_s.legend(loc="best")
    cmd_lines = [ax_cmd.plot([], [], label=n)[0] for n in ("v command (m/s)", "ω command (rad/s)")]
    ax_cmd.set_title("Velocity commands"); ax_cmd.set_xlabel("Simulation time (s)")
    ax_cmd.grid(True); ax_cmd.legend(loc="best")

    last_file = None

    def update(_frame):
        nonlocal last_file
        path = newest_csv(folder, trajectory_name)
        rows = load_rows(path)
        if not rows:
            fig.suptitle(f"WAITING FOR CSV — {trajectory_name} | folder: {folder.resolve()}")

            return
        if path != last_file:
            last_file = path
            for line in [robot_line, *err_lines, *s_lines, *cmd_lines]:
                line.set_data([], [])
            start_mark.set_data([], [])
            current_mark.set_data([], [])
            disturbance_mark.set_data([], [])

        t = as_float(rows, "experiment_time_s")
        if not any(value == value for value in t):
            t = as_float(rows, "time_s")
        rx, ry = as_float(rows, "reference_x"), as_float(rows, "reference_y")
        x, y = as_float(rows, "actual_x"), as_float(rows, "actual_y")
        ex, ey, et = as_float(rows, "x_error"), as_float(rows, "y_error"), as_float(rows, "theta_error")
        s1, s2 = as_float(rows, "s1"), as_float(rows, "s2")
        v, w = as_float(rows, "command_v"), as_float(rows, "command_omega")

        # Reference path is complete as a visual guide; robot path and marker
        # are updated with each incoming CSV sample.
        ref_line.set_data(rx, ry)
        ref_start.set_data([rx[0]], [ry[0]])
        robot_line.set_data(x, y)
        start_mark.set_data([x[0]], [y[0]])
        current_mark.set_data([x[-1]], [y[-1]])
        event_x, event_y = [], []
        for row, px, py in zip(rows, x, y):
            try:
                active = float(row.get("disturbance_active", 0.0)) > 0.0
            except (TypeError, ValueError):
                active = False
            if active or row.get("phase") == "recovery":
                event_x.append(px)
                event_y.append(py)
        disturbance_mark.set_data(event_x, event_y)
        for line, vals in zip(err_lines, (ex, ey, et)): line.set_data(t, vals)
        for line, vals in zip(s_lines, (s1, s2)): line.set_data(t, vals)
        for line, vals in zip(cmd_lines, (v, w)): line.set_data(t, vals)

        # Expand time axis as simulation advances; data visibly scrolls/grows
        # across all panels on the same simulation-time clock.
        xmax = max(10.0, t[-1] + 0.5)
        for ax in (ax_err, ax_s, ax_cmd):
            ax.set_xlim(0.0, xmax)
            ax.relim(); ax.autoscale_view(scalex=False, scaley=True)
        ax_path.relim(); ax_path.autoscale_view()
        ax_path.set_aspect("equal", adjustable="datalim")

        n = len(rows)
        def finite_rms(values):
            finite = [value for value in values if value == value]
            return (sum(value * value for value in finite) / len(finite)) ** 0.5 if finite else float("nan")

        rmsx, rmsy, rmst = finite_rms(ex), finite_rms(ey), finite_rms(et)
        fig.suptitle(
            f"LIVE SMC | {path.name} | t={t[-1]:.2f}s | "
            f"RMS ex={rmsx:.2f}m ey={rmsy:.2f}m eθ={rmst:.2f}rad"
        )
        return [ref_line, ref_start, robot_line, start_mark, current_mark, disturbance_mark, *err_lines, *s_lines, *cmd_lines]

    animation = FuncAnimation(fig, update, interval=250, cache_frame_data=False)
    update(None)
    plt.show(block=True)


if __name__ == "__main__":
    main()
