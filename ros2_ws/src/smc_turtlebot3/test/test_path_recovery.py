import math

import pytest

from smc_turtlebot3.path_recovery import project_to_reference_path
from smc_turtlebot3.trajectory_generator import PaperTrajectoryGenerator


def world_pose(generator, distance, origin, lateral_offset=0.0):
    local_x, local_y, heading, _ = generator._path_at_distance(distance)
    local_x -= lateral_offset * math.sin(heading)
    local_y += lateral_offset * math.cos(heading)
    x0, y0, yaw0 = origin
    c, s = math.cos(yaw0), math.sin(yaw0)
    return (
        x0 + c * local_x - s * local_y,
        y0 + s * local_x + c * local_y,
        yaw0 + heading,
    )


@pytest.mark.parametrize("trajectory", ["figure_eight", "circle"])
def test_projection_reacquires_nearby_displaced_pose(trajectory):
    generator = PaperTrajectoryGenerator(trajectory, geometry_scale=0.5)
    origin = (1.2, -0.7, 0.4)
    current_s = generator.length * 0.31
    x, y, yaw = world_pose(generator, current_s, origin, lateral_offset=0.22)

    projected_s, distance = project_to_reference_path(
        generator, x, y, yaw, origin, current_s
    )

    assert projected_s == pytest.approx(current_s, abs=0.015)
    assert distance == pytest.approx(0.22, abs=0.005)


def test_projection_stays_on_current_figure_eight_branch_at_crossing():
    generator = PaperTrajectoryGenerator("figure_eight", geometry_scale=0.5)
    origin = (0.0, 0.0, 0.0)
    crossing_s = generator.length * 0.25
    x, y, yaw = world_pose(generator, crossing_s, origin, lateral_offset=0.10)

    projected_s, distance = project_to_reference_path(
        generator, x, y, yaw, origin, crossing_s
    )

    assert projected_s == pytest.approx(crossing_s, abs=0.02)
    assert distance == pytest.approx(0.10, abs=0.005)


def test_projection_window_does_not_jump_to_a_distant_future_loop():
    generator = PaperTrajectoryGenerator("figure_eight", geometry_scale=0.5)
    origin = (0.0, 0.0, 0.0)
    current_s = generator.length * 0.20
    x, y, yaw = world_pose(generator, current_s, origin, lateral_offset=0.30)

    projected_s, _ = project_to_reference_path(
        generator, x, y, yaw, origin, current_s
    )

    assert abs(projected_s - current_s) <= 0.35
