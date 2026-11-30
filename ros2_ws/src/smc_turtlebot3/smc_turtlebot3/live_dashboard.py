#!/usr/bin/env python3
"""Live dashboard for the experiment CSV: path, tracking errors, and commands."""
import csv
import glob
import os
import sys
from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation


def newest_csv(folder):
    files = sorted(glob.glob(str(Path(folder) / "trajectory_*.csv")), key=os.path.getmtime)
    return Path(files[-1]) if files else None


def load_rows(path):
    if path is None or not path.exists():
        return []
    try:
        with path.open(newline="", encoding="utf-8") as f:
            return list(csv.DictReader(f))
    except (OSError, csv.Error):
        return []


def main():
    folder = Path(sys.argv[1]) if len(sys.argv) > 1 else Path("results")
    plt.ion()
    fig = plt.figure(figsize=(13, 8))
    fig.suptitle("TurtleBot3 SMC — Live Experiment Monitor", fontsize=15)
    ax_path = fig.add_subplot(2, 2, 1)
    ax_err = fig.add_subplot(2, 2, 2)
    ax_s = fig.add_subplot(2, 2, 3)
    ax_cmd = fig.add_subplot(2, 2, 4)
    fig.tight_layout(rect=(0, 0, 1, 0.95))

    def update(_):
        path = newest_csv(folder)
        rows = load_rows(path)
        if not rows:
            fig.suptitle(f"Live SMC Monitor — waiting for CSV in {folder}")
            return
        t = [float(r["time_s"]) for r in rows]
        rx, ry = [float(r["reference_x"]) for r in rows], [float(r["reference_y"]) for r in rows]
        x, y = [float(r["actual_x"]) for r in rows], [float(r["actual_y"]) for r in rows]
        ex, ey = [float(r["x_error"]) for r in rows], [float(r["y_error"]) for r in rows]
        et = [float(r["theta_error"]) for r in rows]
        s1, s2 = [float(r["s1"]) for r in rows], [float(r["s2"]) for r in rows]
        v, w = [float(r["command_v"]) for r in rows], [float(r["command_omega"]) for r in rows]

        for ax in (ax_path, ax_err, ax_s, ax_cmd):
            ax.clear()
        ax_path.plot(rx, ry, "--", label="Reference", linewidth=1.5)
        ax_path.plot(x, y, label="Robot", linewidth=1.7)
        ax_path.scatter(x[0], y[0], marker="o", label="Start")
        ax_path.scatter(x[-1], y[-1], marker="x", label="Current")
        ax_path.set_title("XY trajectory")
        ax_path.set_xlabel("x (m)"); ax_path.set_ylabel("y (m)")
        ax_path.axis("equal"); ax_path.grid(True); ax_path.legend(loc="best")

        ax_err.plot(t, ex, label="ex (m)")
        ax_err.plot(t, ey, label="ey (m)")
        ax_err.plot(t, et, label="eθ (rad)")
        ax_err.set_title("Tracking errors"); ax_err.set_xlabel("Time (s)")
        ax_err.grid(True); ax_err.legend(loc="best")

        ax_s.plot(t, s1, label="s1")
        ax_s.plot(t, s2, label="s2")
        ax_s.axhline(0, linewidth=0.7)
        ax_s.set_title("Sliding surfaces"); ax_s.set_xlabel("Time (s)")
        ax_s.grid(True); ax_s.legend(loc="best")

        ax_cmd.plot(t, v, label="v command (m/s)")
        ax_cmd.plot(t, w, label="ω command (rad/s)")
        ax_cmd.set_title("Commands"); ax_cmd.set_xlabel("Time (s)")
        ax_cmd.grid(True); ax_cmd.legend(loc="best")

        n = len(rows)
        rmsx = (sum(a*a for a in ex) / n) ** 0.5
        rmsy = (sum(a*a for a in ey) / n) ** 0.5
        rmst = (sum(a*a for a in et) / n) ** 0.5
        fig.suptitle(
            f"SMC Monitor | {path.name} | t={t[-1]:.1f}s | "
            f"RMS ex={rmsx:.2f}m ey={rmsy:.2f}m eθ={rmst:.2f}rad"
        )
        fig.canvas.draw_idle()

    animation = FuncAnimation(fig, update, interval=750, cache_frame_data=False)
    update(None)
    plt.show(block=True)


if __name__ == "__main__":
    main()
