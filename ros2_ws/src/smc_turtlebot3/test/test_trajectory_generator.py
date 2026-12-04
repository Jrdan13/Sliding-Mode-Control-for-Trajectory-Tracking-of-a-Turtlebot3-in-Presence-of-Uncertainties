import math
import pytest

from smc_turtlebot3.trajectory_generator import PaperTrajectoryGenerator


@pytest.mark.parametrize("name", ["trajectory_1", "figure_eight", "circle", "paper_trajectory_2"])
def test_reference_starts_at_local_origin_with_aligned_heading(name):
    generator = PaperTrajectoryGenerator(name)
    reference = generator.sample(0.0)
    assert reference.x == pytest.approx(0.0, abs=1e-6)
    assert reference.y == pytest.approx(0.0, abs=1e-6)
    assert reference.theta == pytest.approx(0.0, abs=1e-6)
    assert reference.linear_velocity == pytest.approx(0.0)


@pytest.mark.parametrize("name", ["figure_eight", "circle"])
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


def test_circle_closes_after_one_lap():
    generator = PaperTrajectoryGenerator("circle")
    end = generator._path_at_distance(generator.length)
    start = generator._path_at_distance(0.0)
    assert math.hypot(end[0] - start[0], end[1] - start[1]) < 1e-6


def test_figure_eight_has_two_lobes_and_returns_to_start():
    generator = PaperTrajectoryGenerator("figure_eight")
    upper_lobe = generator._path_at_distance(generator.length * 0.125)
    lower_lobe = generator._path_at_distance(generator.length * 0.375)
    # The two lobes lie on opposite sides of the local x-axis after heading alignment.
    assert upper_lobe[0] * lower_lobe[0] < 0.0
    assert math.hypot(generator.points[-1][0] - generator.points[0][0],
                      generator.points[-1][1] - generator.points[0][1]) < 1e-6


@pytest.mark.parametrize("name", ["figure_eight", "circle", "paper_trajectory_2"])
def test_trajectory_has_finite_single_pass_duration(name):
    generator = PaperTrajectoryGenerator(name)
    assert math.isfinite(generator.duration)
    assert generator.duration > 0.0
    end = generator.sample(generator.duration)
    assert math.hypot(end.x - generator.points[-1][0],
                      end.y - generator.points[-1][1]) < 1e-3


def test_speed_scale_reduces_reference_speed_and_increases_duration():
    nominal = PaperTrajectoryGenerator("figure_eight", speed_scale=1.0)
    slow = PaperTrajectoryGenerator("figure_eight", speed_scale=0.60)
    assert slow.speed(4.0) == pytest.approx(0.60 * nominal.speed(4.0))
    # The speed profile keeps its transition times fixed, so duration is not
    # expected to scale by exactly 1 / speed_scale.
    assert slow.duration > nominal.duration


def test_geometry_scale_scales_path_length_without_changing_shape():
    nominal = PaperTrajectoryGenerator("figure_eight", geometry_scale=1.0)
    enlarged = PaperTrajectoryGenerator("figure_eight", geometry_scale=0.40)
    assert enlarged.length == pytest.approx(0.40 * nominal.length)
    assert max(abs(x) for x, _ in enlarged.points) == pytest.approx(
        0.40 * max(abs(x) for x, _ in nominal.points)
    )
    assert max(abs(y) for _, y in enlarged.points) == pytest.approx(
        0.40 * max(abs(y) for _, y in nominal.points)
    )


@pytest.mark.parametrize("scale", [0.0, -0.1, 2.1, float("nan")])
def test_invalid_geometry_scale_is_rejected(scale):
    with pytest.raises(ValueError):
        PaperTrajectoryGenerator("figure_eight", geometry_scale=scale)
