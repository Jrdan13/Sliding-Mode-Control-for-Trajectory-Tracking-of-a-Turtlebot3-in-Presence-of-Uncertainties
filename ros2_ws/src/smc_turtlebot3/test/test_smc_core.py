import math
import pytest

from smc_turtlebot3.smc_core import (
    ReferenceState, RobotState, SMCParameters, compute_smc, sat, wrap_angle,
)


def test_angle_wrap_handles_pi_boundary():
    assert wrap_angle(3.0 * math.pi) == pytest.approx(-math.pi)
    assert wrap_angle(-3.0 * math.pi) == pytest.approx(-math.pi)


def test_saturation_is_bounded():
    assert sat(-10.0) == -1.0
    assert sat(0.25) == 0.25
    assert sat(10.0) == 1.0


def test_zero_tracking_error_produces_zero_surfaces_and_commands():
    state = RobotState(0.0, 0.0, 0.0, 0.2, 0.0)
    reference = ReferenceState(0.0, 0.0, 0.0, 0.2, 0.0, 0.0, 0.0)
    result = compute_smc(state, reference, SMCParameters())
    assert result.x_error == pytest.approx(0.0)
    assert result.y_error == pytest.approx(0.0)
    assert result.theta_error == pytest.approx(0.0)
    assert result.s_1 == pytest.approx(0.0)
    assert result.s_2 == pytest.approx(0.0)
    assert result.linear_acceleration_command == pytest.approx(0.0)
    assert result.angular_acceleration_command == pytest.approx(0.0)


def test_longitudinal_initial_offset_is_detected():
    state = RobotState(0.5, 0.0, 0.0, 0.0, 0.0)
    reference = ReferenceState(0.0, 0.0, 0.0, 0.2, 0.0, 0.0, 0.0)
    result = compute_smc(state, reference, SMCParameters())
    assert result.x_error == pytest.approx(0.5)
    assert result.y_error == pytest.approx(0.0)
    assert result.s_1 > 0.0


def test_invalid_uncertainty_bound_is_rejected():
    params = SMCParameters(alpha_nom=1.0, delta_alpha_max=1.0)
    state = RobotState(0.0, 0.0, 0.0, 0.0, 0.0)
    reference = ReferenceState(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    with pytest.raises(ValueError):
        compute_smc(state, reference, params)


def test_signed_switching_gain_preserves_reaching_action_for_negative_surface():
    state = RobotState(-0.5, 0.0, 0.0, 0.0, 0.0)
    reference = ReferenceState(0.0, 0.0, 0.0, 0.2, 0.0, 0.0, 0.0)
    result = compute_smc(state, reference, SMCParameters())
    assert result.s_1 < 0.0
    assert result.k_1 < 0.0
    assert result.linear_acceleration_command < 0.0


def test_burger_nominal_coefficients_are_physical_and_finite():
    mass, inertia, radius, half_separation = 1.145, 0.0215, 0.033, 0.080
    alpha = 1.0 / (radius * mass)
    beta = half_separation / (radius * inertia)
    assert alpha == pytest.approx(26.48, rel=1e-3)
    assert beta == pytest.approx(112.77, rel=1e-3)


def test_smc_acceleration_channels_match_dynamic_coefficients():
    params = SMCParameters(alpha_nom=26.48, beta_nom=112.77)
    state = RobotState(0.5, 0.0, 0.0, 0.0, 0.0)
    reference = ReferenceState(0.0, 0.0, 0.0, 0.2, 0.0, 0.0, 0.0)
    result = compute_smc(state, reference, params)
    assert result.linear_acceleration_command == pytest.approx(params.alpha_nom * result.u_1)
    assert result.angular_acceleration_command == pytest.approx(params.beta_nom * result.u_2)
