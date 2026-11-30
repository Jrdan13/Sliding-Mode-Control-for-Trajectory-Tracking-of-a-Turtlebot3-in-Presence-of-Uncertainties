#!/usr/bin/env python3
"""Compute tracking metrics from one SMC experiment CSV."""
import csv
import math
import statistics
import sys
from pathlib import Path


def main():
    if len(sys.argv) != 2:
        raise SystemExit("Usage: python3 analyze_results.py <experiment.csv>")
    path = Path(sys.argv[1])
    with path.open(newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    if not rows:
        raise SystemExit("The CSV contains no samples.")

    def values(key):
        return [float(row[key]) for row in rows]

    metrics = {}
    for key in ("x_error", "y_error", "theta_error"):
        data = values(key)
        metrics[key] = {
            "rms": math.sqrt(statistics.mean(v * v for v in data)),
            "max_abs": max(abs(v) for v in data),
        }

    theta_deg = [abs(v) * 180.0 / math.pi for v in values("theta_error")]
    metrics["theta_error"]["max_abs_deg"] = max(theta_deg)
    metrics["samples"] = len(rows)
    metrics["duration_s"] = values("time_s")[-1] - values("time_s")[0]

    convergence_time = None
    for i, row in enumerate(rows):
        if all(
            abs(float(sample["x_error"])) < 0.05
            and abs(float(sample["y_error"])) < 0.05
            and abs(float(sample["theta_error"])) < math.radians(5.0)
            for sample in rows[i:]
        ):
            convergence_time = float(row["time_s"])
            break
    metrics["settling_time_s"] = convergence_time

    print(f"File: {path}")
    print(f"Samples: {metrics['samples']}, duration: {metrics['duration_s']:.2f} s")
    for key in ("x_error", "y_error", "theta_error"):
        unit = "rad" if key == "theta_error" else "m"
        print(
            f"{key}: RMS={metrics[key]['rms']:.5f} {unit}, "
            f"max_abs={metrics[key]['max_abs']:.5f} {unit}"
        )
    print(f"Maximum orientation error: {metrics['theta_error']['max_abs_deg']:.3f} deg")
    print(f"Settling time (5 cm, 5 deg): {convergence_time}")


if __name__ == "__main__":
    main()
