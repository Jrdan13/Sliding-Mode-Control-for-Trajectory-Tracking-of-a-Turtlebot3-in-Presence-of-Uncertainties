"""Robust sliding-mode trajectory-tracking core.

Based on Solea, Filipescu and Nunes, Eqs. (20)-(28).
The signed switching correction from Eq. (28) is subtracted directly
from the equivalent input so that the reaching direction reverses with s.
"""
from dataclasses import dataclass
import math


def wrap_angle(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def sat(value: float) -> float:
    return max(-1.0, min(1.0, value))


@dataclass(frozen=True)
class SMCParameters:
    gamma_1: float = 0.75
    gamma_2: float = 1.25
    gamma_0: float = 0.5
    q_1: float = 0.01
    q_2: float = 0.01
    p_1: float = 0.1
    p_2: float = 0.1
    boundary_layer: float = 0.05
    alpha_nom: float = 1.0
    beta_nom: float = 1.0
    delta_alpha_max: float = 0.0
    delta_beta_max: float = 0.0

    def validate(self) -> None:
        positive = {
            "gamma_1": self.gamma_1, "gamma_2": self.gamma_2,
            "q_1": self.q_1, "q_2": self.q_2,
            "p_1": self.p_1, "p_2": self.p_2,
            "boundary_layer": self.boundary_layer,
            "alpha_nom": self.alpha_nom, "beta_nom": self.beta_nom,
        }
        for name, value in positive.items():
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f"{name} must be finite and strictly positive")
        if self.gamma_0 < 0.0:
            raise ValueError("gamma_0 must be non-negative")
        if self.delta_alpha_max < 0.0 or self.delta_beta_max < 0.0:
            raise ValueError("uncertainty bounds must be non-negative")
        if self.delta_alpha_max >= self.alpha_nom:
            raise ValueError("delta_alpha_max must be smaller than alpha_nom")
        if self.delta_beta_max >= self.beta_nom:
            raise ValueError("delta_beta_max must be smaller than beta_nom")


@dataclass(frozen=True)
class RobotState:
    x: float
    y: float
    theta: float
    linear_velocity: float
    angular_velocity: float


@dataclass(frozen=True)
class ReferenceState:
    x: float
    y: float
    theta: float
    linear_velocity: float
    angular_velocity: float
    linear_acceleration: float
    angular_acceleration: float


@dataclass(frozen=True)
class SMCOutput:
    x_error: float
    y_error: float
    theta_error: float
    x_error_rate: float
    y_error_rate: float
    theta_error_rate: float
    s_1: float
    s_2: float
    d_1: float
    d_2: float
    k_1: float
    k_2: float
    u_1: float
    u_2: float
    linear_acceleration_command: float
    angular_acceleration_command: float


def compute_smc(state: RobotState, reference: ReferenceState,
                params: SMCParameters) -> SMCOutput:
    """Evaluate the paper-based robust SMC law for one control step."""
    params.validate()
    values = (
        state.x, state.y, state.theta, state.linear_velocity,
        state.angular_velocity, reference.x, reference.y, reference.theta,
        reference.linear_velocity, reference.angular_velocity,
        reference.linear_acceleration, reference.angular_acceleration,
    )
    if not all(math.isfinite(value) for value in values):
        raise ValueError("state and reference values must all be finite")

    dx = state.x - reference.x
    dy = state.y - reference.y
    c_d = math.cos(reference.theta)
    s_d = math.sin(reference.theta)
    x_e = c_d * dx + s_d * dy
    y_e = -s_d * dx + c_d * dy
    theta_e = wrap_angle(state.theta - reference.theta)

    theta_error_rate = state.angular_velocity - reference.angular_velocity
    x_error_rate = (
        state.linear_velocity * math.cos(theta_e)
        + reference.angular_velocity * y_e
        - reference.linear_velocity
    )
    y_error_rate = (
        state.linear_velocity * math.sin(theta_e)
        - reference.angular_velocity * x_e
    )

    sign_theta = 1.0 if theta_e > 0.0 else -1.0 if theta_e < 0.0 else 0.0
    sign_y = 1.0 if y_e > 0.0 else -1.0 if y_e < 0.0 else 0.0
    s_1 = x_error_rate + params.gamma_1 * x_e
    s_2 = (
        theta_error_rate + params.gamma_2 * theta_e
        + params.gamma_0 * sign_theta * abs(y_e)
    )

    x_dot = state.linear_velocity * math.cos(state.theta)
    y_dot = state.linear_velocity * math.sin(state.theta)
    d_1 = (
        -x_dot * theta_error_rate * math.sin(reference.theta)
        + y_dot * theta_error_rate * math.cos(reference.theta)
        - reference.angular_acceleration * y_e
        - reference.angular_velocity * y_error_rate
        - reference.linear_acceleration
        - params.gamma_1 * x_error_rate
    )
    d_2 = (
        reference.angular_acceleration
        - params.gamma_2 * theta_error_rate
        - params.gamma_0 * sign_theta * y_error_rate * sign_y
    )

    cos_theta_e = math.cos(theta_e)
    if abs(cos_theta_e) < 0.1:
        raise ValueError("Outside the paper's local validity region |theta_error| < pi/2")

    sat_1 = sat(s_1 / params.boundary_layer)
    sat_2 = sat(s_2 / params.boundary_layer)
    alpha_upper = params.alpha_nom + params.delta_alpha_max
    beta_upper = params.beta_nom + params.delta_beta_max

    # Eq. (28): k_i is already a signed correction because its numerator
    # contains q_i*s_i + p_i*sat(s_i/phi). Do not multiply k_i by sat again.
    k_1 = (
        params.q_1 * s_1 + params.p_1 * sat_1
        - d_1 * params.delta_alpha_max / params.alpha_nom
    ) / (alpha_upper * cos_theta_e)
    k_2 = (
        params.q_2 * s_2 + params.p_2 * sat_2
        - d_2 * params.delta_beta_max / params.beta_nom
    ) / beta_upper

    u_eq_1 = -d_1 / (params.alpha_nom * cos_theta_e)
    # From theta_error = theta_robot - theta_reference and
    # theta_ddot_robot = beta * u_2:
    # s2_dot = beta * u_2 - d_2. Therefore s2_dot = 0 gives
    # u_eq_2 = +d_2 / beta_nom (not -d_2 / beta_nom).
    # The minus sign printed in Eq. (26) is inconsistent with Eqs. (7),
    # (16), (20), and (27); using it reverses the angular feedforward.
    u_eq_2 = d_2 / params.beta_nom

    # Reaching law: s_dot = -Q*s - P*sat(s/phi).
    # k_i is the signed robust correction from Eq. (28).
    u_1 = u_eq_1 - k_1
    u_2 = u_eq_2 - k_2

    return SMCOutput(
        x_error=x_e, y_error=y_e, theta_error=theta_e,
        x_error_rate=x_error_rate, y_error_rate=y_error_rate,
        theta_error_rate=theta_error_rate, s_1=s_1, s_2=s_2,
        d_1=d_1, d_2=d_2, k_1=k_1, k_2=k_2, u_1=u_1, u_2=u_2,
        linear_acceleration_command=params.alpha_nom * u_1,
        angular_acceleration_command=params.beta_nom * u_2,
    )
