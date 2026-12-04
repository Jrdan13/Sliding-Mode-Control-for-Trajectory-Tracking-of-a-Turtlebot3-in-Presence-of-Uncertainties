# SMC implementation notes

## Active control law

The ROS controller calls `compute_smc()` on every control cycle. The paper's
sliding surfaces, reaching law, equivalent controls and robust gains (Eqs.
20-28) therefore determine the acceleration commands used in the feedback
loop. The controller no longer uses the kinematic baseline gains kx, ky and
k_theta.

The dynamic acceleration channels are
`v_dot = alpha_nom*u1` and `omega_dot = beta_nom*u2` (paper Eq. 14).
The stock Gazebo Classic Burger differential-drive plugin accepts Twist
velocity setpoints rather than wheel torque. We integrate these acceleration
channels into bounded velocity setpoints. This is a platform actuator
adaptation, not direct torque actuation and not an exact reproduction of the
PatrolBot PI actuator architecture.

### Sign convention correction (paper Eqs. 23-28)

Equation (23) requires the switching action to reverse direction when each
surface changes sign. Equation (28) already produces a signed correction
because its numerator contains q_i*s_i + p_i*sat(s_i/phi). The previous code
multiplied this signed correction by sat(s_i/phi) a second time, destroying
the required sign reversal. The implementation now uses u_i = u_eq_i - k_i,
where k_i is the signed robust correction from Eq. (28). Unit tests check
both positive and negative surface values for both channels.

## Burger model estimates

Configured effective parameters:
- total effective mass: 1.145 kg
- yaw inertia estimate: 0.0215 kg m^2
- wheel radius: 0.033 m
- half wheel separation: 0.080 m

The ROBOTIS Gazebo model reports a base-link mass of 0.825735 kg and base-link
Izz of 0.019527 kg m^2, plus attached links and wheels. The configured mass
and inertia are lumped estimates including attached components; they are not
identified parameters. Verify the exact SDF installed in the lab before final
reporting. Do not use the PatrolBot values from the paper as Burger values.

The coefficients are calculated as `alpha_nom=1/(R*m)` and
`beta_nom=L/(R*Izz)`. The paper's controller gains remain
gamma1=0.75, gamma2=1.25, gamma0=0.5, q1=q2=0.01 and p1=p2=0.1.

## Experiment matrix

1. Nominal SMC: trajectory_1, zero uncertainty bounds, no injected disturbance.
2. Disturbance rejection: repeat nominal conditions with the Gazebo-only
   wrench injector enabled. Confirm the model/link and the service response
   before interpreting the trial. A Gazebo wrench is a project extension, not
   a reproduction of a paper experiment. Physical pushes are unmeasured and
   must be recorded separately from simulation force inputs.
3. Model uncertainty: repeat with `delta_alpha_max:=5.3` and
   `delta_beta_max:=22.5`, approximately 20% of nominal coefficients.
4. Repeat nominal tracking on trajectory_2.

For each run, retain the CSV and report RMS and peak absolute longitudinal,
lateral and heading errors; settling time; peak sliding surfaces; and
disturbance recovery time where applicable. Compare identical initial
conditions and trajectories.

## Limitations

The trajectory geometry and velocity profiles are approximations reconstructed
from the paper's figures. The stock velocity-command plugin requires the
acceleration-to-Twist adapter and command limits. Report these as platform
adaptations. Do not claim exact PatrolBot reproduction or robustness outside
the tested uncertainty bounds.


## Disturbance recovery state machine

The controller has separate `TRACKING` and geometric `RECOVERY` phases.
When odometry error crosses the configured threshold, the reference clock is
paused. The robot pose is projected onto a bounded path-distance interval
around the paused progress using distance, progress continuity and tangent
heading. The controller approaches a point ahead of the projection, aligns
with the local tangent, requires a settled pose, and resumes the SMC with
reference progress synchronized to measured forward speed.

Current physical values are maintained in `config/real_robot.yaml`:
position marker threshold 0.05 m, recovery position trigger 0.06 m, heading
trigger 0.30 rad, recovery position tolerance 0.035 m, heading tolerance
0.12 rad, approach timeout 30 s and total episode safety timeout 90 s.

The manual disturbance marker only annotates an externally applied push; it
does not measure force or command recovery. Automatic event detection is
odometry-based. Gazebo wrench injection is disabled in the physical launch.

The recovery projection is implemented in `path_recovery.py` and covered by
`test_path_recovery.py`, including figure-eight branch continuity. Recovery
trials still require closed-loop simulation and physical validation.
