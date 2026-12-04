"""CSV experiment logger for SMC trajectory tracking."""
import csv
from datetime import datetime
from pathlib import Path


class ExperimentLogger:
    FIELDS = [
        "time_s", "experiment_time_s", "trajectory_time_s", "phase", "recovery_attempt", "trajectory_progress_s", "recovery_target_s", "recovery_distance_m", "recovery_elapsed_s", "disturbance_active", "disturbance_force_x", "disturbance_force_y",
        "disturbance_force_z", "disturbance_torque_x", "disturbance_torque_y",
        "disturbance_torque_z", "actual_linear_velocity", "actual_angular_velocity",
        "disturbance_service_success",
        "nominal_command_v", "nominal_command_omega", "trajectory", "reference_x", "reference_y", "reference_theta",
        "actual_x", "actual_y", "actual_theta", "x_error", "y_error",
        "theta_error", "s1", "s2", "d1", "d2", "k1", "k2", "u1", "u2",
        "reference_v", "reference_omega", "command_v", "command_omega"
    ]

    def __init__(self, trajectory, output_dir="results"):
        folder = Path(output_dir).expanduser()
        folder.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.path = folder / f"{trajectory}_{stamp}.csv"
        self.file = self.path.open("w", newline="", encoding="utf-8")
        self.writer = csv.DictWriter(self.file, fieldnames=self.FIELDS)
        self.writer.writeheader()
        self.file.flush()

    def write(self, **row):
        self.writer.writerow(row)
        self.file.flush()

    def close(self):
        if not self.file.closed:
            self.file.flush()
            self.file.close()
