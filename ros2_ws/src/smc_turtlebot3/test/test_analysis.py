import csv
import math
import sys
from pathlib import Path

import pytest

ANALYSIS_DIR = Path(__file__).resolve().parents[1] / "analysis"
sys.path.insert(0, str(ANALYSIS_DIR))
import evaluate_experiment  # noqa: E402


FIELDS = [
    "time_s", "experiment_time_s", "phase",
    "reference_x", "reference_y", "actual_x", "actual_y",
    "x_error", "y_error", "theta_error", "s1", "s2",
    "reference_v", "reference_omega", "command_v", "command_omega",
    "disturbance_active",
]


def sample_row(phase, trajectory_time, experiment_time, s1, s2):
    return {
        "time_s": trajectory_time,
        "experiment_time_s": experiment_time,
        "phase": phase,
        "reference_x": 1.0,
        "reference_y": 0.0,
        "actual_x": 1.01,
        "actual_y": 0.01,
        "x_error": 0.01,
        "y_error": 0.01,
        "theta_error": 0.02,
        "s1": s1,
        "s2": s2,
        "reference_v": 0.1,
        "reference_omega": 0.0,
        "command_v": 0.1,
        "command_omega": 0.0,
        "disturbance_active": 0,
    }


def write_csv(path, rows):
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=FIELDS)
        writer.writeheader()
        writer.writerows(rows)


def test_analysis_accepts_expected_nan_surfaces_during_recovery(tmp_path):
    path = tmp_path / "recovery.csv"
    write_csv(path, [
        sample_row("tracking", 0.5, 0.5, 0.1, -0.1),
        sample_row("recovery", 0.5, 2.0, float("nan"), float("nan")),
        sample_row("finalizing", 10.0, 3.5, float("nan"), float("nan")),
    ])

    rows = evaluate_experiment.load_rows(path)
    metrics, _ = evaluate_experiment.calculate_metrics(rows)

    assert math.isnan(rows[1]["s1"])
    assert [row["time_s"] for row in rows] == pytest.approx([0.5, 2.0, 3.5])
    assert metrics["experiment_duration_s"] == pytest.approx(3.0)
    assert metrics["tracking_duration_s"] == pytest.approx(9.5)


def test_analysis_rejects_nan_surface_during_tracking(tmp_path):
    path = tmp_path / "invalid_tracking.csv"
    write_csv(path, [
        sample_row("tracking", 0.5, 0.5, float("nan"), 0.0),
        sample_row("tracking", 1.0, 1.0, 0.0, 0.0),
    ])

    with pytest.raises(ValueError, match="Non-finite value in s1"):
        evaluate_experiment.load_rows(path)


def test_analysis_rejects_nonfinite_pose_values_during_recovery(tmp_path):
    path = tmp_path / "invalid_pose.csv"
    first = sample_row("tracking", 0.5, 0.5, 0.0, 0.0)
    second = sample_row("recovery", 0.5, 2.0, float("nan"), float("nan"))
    second["actual_x"] = float("nan")
    write_csv(path, [first, second])

    with pytest.raises(ValueError, match="Non-finite value in actual_x"):
        evaluate_experiment.load_rows(path)
