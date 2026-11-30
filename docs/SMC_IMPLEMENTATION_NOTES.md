# SMC implementation notes

## Scientific source

The controller is based on R. Solea, A. Filipescu and U. Nunes,
"Sliding-Mode Control for Trajectory-Tracking of a Wheeled Mobile Robot in
Presence of Uncertainties".

The experimental values reported by the paper are used for the sliding-surface
and reaching-law gains:

| Parameter | Value |
|---|---:|
| gamma_1 | 0.75 |
| gamma_2 | 1.25 |
| gamma_0 | 0.5 |
| q_1, q_2 | 0.01 |
| p_1, p_2 | 0.1 |

The boundary-layer thickness and Burger dynamic coefficients are configuration
parameters and must be identified or tuned for this simulation.

## Error coordinates

For world pose (x, y, theta) and desired pose (x_d, y_d, theta_d), the
controller rotates the position error into the desired trajectory frame:

- x_e = cos(theta_d) * (x - x_d) + sin(theta_d) * (y - y_d)
- y_e = -sin(theta_d) * (x - x_d) + cos(theta_d) * (y - y_d)
- theta_e = wrap(theta - theta_d)

The unicycle error rates are:

- x_e_dot = v*cos(theta-theta_d) + omega_d*y_e - v_d
- y_e_dot = v*sin(theta-theta_d) - omega_d*x_e
- theta_e_dot = omega - omega_d

## Sliding surfaces and reaching law

- s_1 = x_e_dot + gamma_1*x_e
- s_2 = theta_e_dot + gamma_2*theta_e + gamma_0*sign(theta_e)*abs(y_e)

The switching function uses a saturation boundary layer instead of a
discontinuous sign function to reduce chattering. The nominal and uncertainty-
dependent expressions for equivalent controls and robust gains are implemented
in smc_turtlebot3/smc_core.py.

The model is considered outside the paper's local validity region when
abs(theta_e) >= pi/2; the core raises an exception instead of silently applying
the local controller outside that region.

## Important actuator-interface adaptation

The paper derives dynamic inputs u_1 and u_2 for a torque/force-level robot
model. TurtleBot3 Burger's Gazebo differential-drive plugin subscribes to
geometry_msgs/Twist on /cmd_vel: it accepts linear and angular velocity
setpoints, not the paper's torque inputs.

The implementation therefore exposes the SMC outputs as body linear and
angular acceleration commands (alpha_nom*u_1 and beta_nom*u_2). A separate ROS
adapter will integrate these accelerations into velocity setpoints at the
control sampling period and apply measured Burger velocity limits. This
interface conversion must be evaluated and documented; it must not be described
as direct torque actuation or an exact reproduction of the PatrolBot setup.

The paper's PatrolBot mass, wheel radius, wheel spacing and inertia are not
copied into the Burger configuration. The Burger drive wheel radius and
separation verified from the installed SDF are 0.033 m and 0.160 m.

## Validation sequence

1. Unit-test coordinate transforms, sliding surfaces and saturation.
2. Validate the reference generator and ROS odometry interface.
3. Run the paper's initial-error case: x_e(0)=0.50 m, y_e(0)=0,
   theta_e(0)=0; report recovery time and error curves.
4. Apply a physical Gazebo disturbance after tracking has settled.
5. Repeat with perturbed model coefficients and compare tracking metrics.
