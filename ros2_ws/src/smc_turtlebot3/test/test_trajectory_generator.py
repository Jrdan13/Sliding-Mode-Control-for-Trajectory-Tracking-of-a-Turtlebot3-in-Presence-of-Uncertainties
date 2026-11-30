import math

import pytest

from smc_turtlebot3.trajectory_generator import PaperTrajectoryGenerator


@pytest.mark.parametrize("name", ["trajectory_1", "trajectory_2"])
def test_reference_starts_at_local_origin_with_aligned_heading(name):
    generator = PaperTrajectoryGenerator(name)
    reference = generator.sample(0.0)
    assert reference.x == pytest.approx(0.0, abs=1e-6)
    assert reference.y == pytest.approx(0.0, abs=1e-6)
    assert reference.theta == pytest.approx(0.0, abs=1e-6)
    assert reference.linear_velocity == pytest.approx(0.0)


@pytest.mark.parametrize("name", ["trajectory_1", "trajectory_2"])
def test_reference_samples_are_finite_and_speed_is_nonnegative(name):
    generator = PaperTrajectoryGenerator(name)
    reference = generator.sample(8.0)
    values = (
        reference.x, reference.y, reference.theta,
        reference.linear_velocity, reference.angular_velocity,
        reference.linear_acceleration, reference.angular_acceleration,
    )
    assert all(math.isfinite(value) for value in values)
    assert reference.linear_velocity >= 0.0
