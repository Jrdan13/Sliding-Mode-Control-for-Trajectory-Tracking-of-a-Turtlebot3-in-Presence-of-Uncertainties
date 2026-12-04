#!/usr/bin/env python3
"""Generate quantitative SMC experiment metrics and report plots from CSV."""
import csv
import json
import math
import statistics
import sys
from pathlib import Path


def finite(values):
    return [value for value in values if math.isfinite(value)]


def rms(values):
    data = finite(values)
    return math.sqrt(statistics.mean(v * v for v in data)) if data else float("nan")


def main():
    if len(sys.argv) != 2:
        raise SystemExit("Usage: python3 analyze_results.py <experiment.csv>")
    path = Path(sys.argv[1])
    with path.open(newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    if len(rows) < 2:
        raise SystemExit("The CSV must contain at least two samples.")

    def values(key):
        try:
            return [float(row[key]) for row in rows]
        except (KeyError, ValueError) as exc:
            raise SystemExit(f"Missing or invalid CSV column: {key}") from exc

    try:
        times = values("experiment_time_s")
        if not any(math.isfinite(value) for value in times):
            raise ValueError("experiment_time_s is empty")
    except SystemExit:
        times = values("time_s")
    metrics = {
        "file": str(path),
        "samples": len(rows),
        "duration_s": times[-1] - times[0],
        "tracking_error": {},
        "sliding_surfaces": {},
        "control_effort": {},
    }
    error_keys = ("x_error", "y_error", "theta_error")
    for key in error_keys:
        data = finite(values(key))
        metrics["tracking_error"][key] = {
            "rms": rms(data),
            "mean_abs": statistics.mean(abs(v) for v in data) if data else float("nan"),
            "max_abs": max(abs(v) for v in data) if data else float("nan"),
            "valid_samples": len(data),
        }
    for key in ("s1", "s2"):
        data = finite(values(key))
        metrics["sliding_surfaces"][key] = {
            "rms": rms(data),
            "max_abs": max(abs(v) for v in data) if data else float("nan"),
            "valid_samples": len(data),
        }
    for key in ("u1", "u2", "command_v", "command_omega"):
        data = finite(values(key))
        metrics["control_effort"][key] = {
            "rms": rms(data),
            "max_abs": max(abs(v) for v in data) if data else float("nan"),
            "valid_samples": len(data),
        }

    settling = None
    for i, row in enumerate(rows):
        if all(
            abs(float(sample["x_error"])) < 0.05
            and abs(float(sample["y_error"])) < 0.05
            and abs(float(sample["theta_error"])) < math.radians(5.0)
            for sample in rows[i:]
        ):
            settling = times[i]
            break
    metrics["settling_time_s_5cm_5deg"] = settling
    metrics["phase_sample_counts"] = {
        phase: sum(1 for row in rows if row.get("phase") == phase)
        for phase in sorted({row.get("phase", "unknown") for row in rows})
    }
    recovery_times = finite(values("recovery_elapsed_s")) if "recovery_elapsed_s" in rows[0] else []
    metrics["recovery"] = {
        "attempts": max((int(float(row.get("recovery_attempt", 0) or 0)) for row in rows), default=0),
        "max_single_attempt_duration_s": max(recovery_times) if recovery_times else 0.0,
        "samples": metrics["phase_sample_counts"].get("recovery", 0),
    }

    disturbance_indices = [
        i for i, row in enumerate(rows)
        if int(float(row.get("disturbance_active", 0))) == 1
    ]
    if disturbance_indices:
        start, end = disturbance_indices[0], disturbance_indices[-1]
        post_peak = max(
            math.hypot(float(row["x_error"]), float(row["y_error"]))
            for row in rows[start:]
        )
        recovery = None
        for i in range(end + 1, len(rows)):
            if all(
                math.hypot(float(sample["x_error"]), float(sample["y_error"])) < 0.05
                and abs(float(sample["theta_error"])) < math.radians(5.0)
                for sample in rows[i:]
            ):
                recovery = times[i] - times[end]
                break
        metrics["disturbance"] = {
            "start_s": times[start], "end_s": times[end],
            "peak_position_error_after_start_m": post_peak,
            "recovery_time_after_end_s": recovery,
        }

    output_json = path.with_suffix(".metrics.json")
    output_json.write_text(json.dumps(metrics, indent=2), encoding="utf-8")
    print(f"Metrics: {output_json}")
    print(f"Samples: {metrics['samples']} | duration: {metrics['duration_s']:.2f} s")
    for key, label in (("x_error", "Longitudinal"), ("y_error", "Lateral"), ("theta_error", "Heading")):
        unit = "rad" if key == "theta_error" else "m"
        item = metrics["tracking_error"][key]
        print(f"{label:12s}: RMS={item['rms']:.4f} {unit} | max={item['max_abs']:.4f} {unit}")
    print(f"Settling time (5 cm / 5 deg): {settling}")
    for key, item in metrics["sliding_surfaces"].items():
        print(f"{key}: RMS={item['rms']:.4f} | max={item['max_abs']:.4f}")

    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("Matplotlib unavailable: JSON metrics generated; plots skipped.")
        return

    fig, ax = plt.subplots(figsize=(8, 6))
    ax.plot(values("reference_x"), values("reference_y"), "--", label="Reference")
    ax.plot(values("actual_x"), values("actual_y"), label="Robot")
    ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)"); ax.set_title("SMC trajectory tracking")
    ax.axis("equal"); ax.grid(True); ax.legend()
    fig.tight_layout(); fig.savefig(path.with_name(path.stem + "_trajectory.png"), dpi=160); plt.close(fig)

    fig, axes = plt.subplots(3, 1, figsize=(9, 8), sharex=True)
    for ax, key, label in zip(axes, error_keys, ("Longitudinal error (m)", "Lateral error (m)", "Heading error (rad)")):
        ax.plot(times, values(key)); ax.set_ylabel(label); ax.grid(True)
    axes[-1].set_xlabel("Time (s)")
    fig.tight_layout(); fig.savefig(path.with_name(path.stem + "_errors.png"), dpi=160); plt.close(fig)

    fig, ax = plt.subplots(figsize=(9, 4))
    ax.plot(times, values("s1"), label="s1"); ax.plot(times, values("s2"), label="s2")
    ax.set_xlabel("Time (s)"); ax.set_title("Sliding surfaces"); ax.grid(True); ax.legend()
    fig.tight_layout(); fig.savefig(path.with_name(path.stem + "_sliding.png"), dpi=160); plt.close(fig)
    print("Plots generated: *_trajectory.png, *_errors.png, *_sliding.png")


if __name__ == "__main__":
    main()
