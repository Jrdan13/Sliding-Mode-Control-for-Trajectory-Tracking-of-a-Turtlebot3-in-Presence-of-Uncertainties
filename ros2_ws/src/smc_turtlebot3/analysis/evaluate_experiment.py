#!/usr/bin/env python3
"""Compute tracking metrics and plots from an SMC experiment CSV."""
import argparse
import csv
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


REQUIRED = (
    "time_s", "reference_x", "reference_y", "actual_x", "actual_y",
    "x_error", "y_error", "theta_error", "s1", "s2",
    "reference_v", "reference_omega", "command_v", "command_omega",
)


def load_rows(path):
    with path.open(newline="", encoding="utf-8") as stream:
        reader = csv.DictReader(stream)
        missing = [name for name in REQUIRED if name not in (reader.fieldnames or [])]
        if missing:
            raise ValueError("CSV is missing required columns: " + ", ".join(missing))
        rows = []
        for line_number, row in enumerate(reader, start=2):
            try:
                values = {key: float(row[key]) for key in REQUIRED}
            except (TypeError, ValueError):
                raise ValueError(f"Invalid numeric value at CSV line {line_number}")

            phase = (row.get("phase") or "tracking").strip().lower()
            for key, value in values.items():
                if math.isfinite(value):
                    continue
                # SMC surfaces are intentionally undefined while the
                # geometric recovery/final-pose controller is active.
                if key in ("s1", "s2") and math.isnan(value) and phase in ("recovery", "finalizing"):
                    continue
                raise ValueError(
                    f"Non-finite value in {key} at CSV line {line_number} (phase={phase})"
                )

            # Preserve the paused trajectory clock for path-time metrics.
            trajectory_time = row.get("trajectory_time_s", "")
            values["trajectory_time_s"] = values["time_s"]
            if trajectory_time not in (None, ""):
                try:
                    values["trajectory_time_s"] = float(trajectory_time)
                except (TypeError, ValueError):
                    raise ValueError(
                        f"Invalid trajectory_time_s at CSV line {line_number}"
                    )

            # Use continuous experiment time for plots so recovery duration
            # remains visible while the trajectory clock is paused.
            experiment_time = row.get("experiment_time_s", "")
            if experiment_time not in (None, ""):
                try:
                    values["time_s"] = float(experiment_time)
                except (TypeError, ValueError):
                    raise ValueError(
                        f"Invalid experiment_time_s at CSV line {line_number}"
                    )
            if not math.isfinite(values["time_s"]):
                raise ValueError(f"Non-finite time at CSV line {line_number}")
            if not math.isfinite(values["trajectory_time_s"]):
                raise ValueError(f"Non-finite trajectory time at CSV line {line_number}")

            try:
                values["disturbance_active"] = int(
                    float(row.get("disturbance_active", 0) or 0)
                )
            except (TypeError, ValueError):
                raise ValueError(
                    f"Invalid disturbance_active value at CSV line {line_number}"
                )
            rows.append(values)
    if len(rows) < 2:
        raise ValueError("At least two valid data samples are required.")
    return rows


def calculate_metrics(rows):
    position_errors = [
        math.hypot(r["actual_x"] - r["reference_x"],
                   r["actual_y"] - r["reference_y"])
        for r in rows
    ]
    lateral = [r["y_error"] for r in rows]
    longitudinal = [r["x_error"] for r in rows]
    heading = [r["theta_error"] for r in rows]

    def stats(values):
        return {
            "rmse": math.sqrt(sum(v * v for v in values) / len(values)),
            "mae": sum(abs(v) for v in values) / len(values),
            "max_abs": max(abs(v) for v in values),
        }

    times = [r["time_s"] for r in rows]
    trajectory_times = [r["trajectory_time_s"] for r in rows]
    metrics = {
        "samples": len(rows),
        "experiment_duration_s": times[-1] - times[0],
        "tracking_duration_s": trajectory_times[-1] - trajectory_times[0],
        "position_error_m": stats(position_errors),
        "longitudinal_error_m": stats(longitudinal),
        "lateral_error_m": stats(lateral),
        "heading_error_rad": stats(heading),
        "disturbance_samples": sum(r["disturbance_active"] for r in rows),
        "peak_abs_command_linear_m_s": max(abs(r["command_v"]) for r in rows),
        "peak_abs_command_angular_rad_s": max(abs(r["command_omega"]) for r in rows),
    }
    disturbed = [i for i, r in enumerate(rows) if r["disturbance_active"]]
    nominal = [i for i, r in enumerate(rows) if not r["disturbance_active"]]
    for label, indices in (("during_disturbance", disturbed), ("outside_disturbance", nominal)):
        if indices:
            metrics[label] = stats([position_errors[i] for i in indices])
    return metrics, position_errors


def make_plots(rows, position_errors, output_dir, stem):
    t = [r["time_s"] for r in rows]

    fig, ax = plt.subplots()
    ax.plot([r["reference_x"] for r in rows],
            [r["reference_y"] for r in rows], label="Reference")
    ax.plot([r["actual_x"] for r in rows],
            [r["actual_y"] for r in rows], label="Robot")
    ax.set(title="Trajectory tracking", xlabel="X (m)", ylabel="Y (m)")
    ax.axis("equal")
    ax.grid(True)
    ax.legend()
    fig.tight_layout()
    fig.savefig(output_dir / f"{stem}_trajectory.png", dpi=180)
    plt.close(fig)

    fig, ax = plt.subplots()
    ax.plot(t, position_errors, label="Euclidean position error")
    ax.plot(t, [abs(r["y_error"]) for r in rows], label="Absolute lateral error")
    ax.set(title="Position tracking errors", xlabel="Time (s)", ylabel="Error (m)")
    ax.grid(True)
    ax.legend()
    fig.tight_layout()
    fig.savefig(output_dir / f"{stem}_position_errors.png", dpi=180)
    plt.close(fig)

    fig, ax = plt.subplots()
    ax.plot(t, [r["theta_error"] for r in rows], label="Heading error")
    ax.set(title="Heading tracking error", xlabel="Time (s)", ylabel="Error (rad)")
    ax.grid(True)
    ax.legend()
    fig.tight_layout()
    fig.savefig(output_dir / f"{stem}_heading_error.png", dpi=180)
    plt.close(fig)

    fig, ax = plt.subplots()
    ax.plot(t, [r["s1"] for r in rows], label="s1")
    ax.plot(t, [r["s2"] for r in rows], label="s2")
    ax.set(title="Sliding surfaces", xlabel="Time (s)", ylabel="Surface value")
    ax.grid(True)
    ax.legend()
    fig.tight_layout()
    fig.savefig(output_dir / f"{stem}_sliding_surfaces.png", dpi=180)
    plt.close(fig)

    fig, ax = plt.subplots()
    ax.plot(t, [r["reference_v"] for r in rows], label="Reference linear")
    ax.plot(t, [r["command_v"] for r in rows], label="Command linear")
    ax.plot(t, [r["reference_omega"] for r in rows], label="Reference angular")
    ax.plot(t, [r["command_omega"] for r in rows], label="Command angular")
    ax.set(title="Reference and command velocities", xlabel="Time (s)", ylabel="Velocity")
    ax.grid(True)
    ax.legend()
    fig.tight_layout()
    fig.savefig(output_dir / f"{stem}_velocities.png", dpi=180)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv_file", type=Path, help="Experiment CSV file")
    args = parser.parse_args()
    csv_path = args.csv_file.expanduser().resolve()
    if not csv_path.is_file():
        parser.error(f"CSV file not found: {csv_path}")

    rows = load_rows(csv_path)
    metrics, position_errors = calculate_metrics(rows)
    output_dir = csv_path.parent / (csv_path.stem + "_analysis")
    output_dir.mkdir(parents=True, exist_ok=True)
    metrics_path = output_dir / "metrics.json"
    metrics_path.write_text(json.dumps(metrics, indent=2) + "\n", encoding="utf-8")
    with (output_dir / "metrics.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(["metric", "value"])
        for key, value in metrics.items():
            if isinstance(value, dict):
                for subkey, subvalue in value.items():
                    writer.writerow([f"{key}_{subkey}", subvalue])
            else:
                writer.writerow([key, value])
    make_plots(rows, position_errors, output_dir, csv_path.stem)

    print(f"Samples analyzed: {metrics['samples']}")
    print(f"Experiment duration: {metrics['experiment_duration_s']:.2f} s")
    print(f"Trajectory time: {metrics['tracking_duration_s']:.2f} s")
    print(f"Position RMSE: {metrics['position_error_m']['rmse']:.4f} m")
    print(f"Position maximum error: {metrics['position_error_m']['max_abs']:.4f} m")
    print(f"Lateral RMSE: {metrics['lateral_error_m']['rmse']:.4f} m")
    print(f"Heading RMSE: {metrics['heading_error_rad']['rmse']:.4f} rad")
    print(f"Analysis files: {output_dir}")


if __name__ == "__main__":
    main()
