# Scientific method and experimental protocol

## 1. Objective

Implement and evaluate a paper-based sliding-mode trajectory-tracking controller on a differential-drive TurtleBot3 Burger. The project separates:
- the equations transcribed from the publication;
- the TurtleBot3 actuator/interface adaptation;
- trajectory reconstruction;
- disturbance injection or physical disturbance annotation;
- path recovery and experiment analysis.

Do not describe a project adaptation as a result reported by the paper.

## 2. Paper-to-code traceability

The primary source and equation transcription are documented in [PAPER_REFERENCE.md](PAPER_REFERENCE.md). The implementation is organized as follows:

| Scientific element | Code |
|---|---|
| Sliding surfaces, reaching law, equivalent and robust control | `smc_turtlebot3/smc_core.py` |
| Reference paths and speed profiles | `smc_turtlebot3/trajectory_generator.py` |
| Closed-loop ROS controller and velocity adapter | `smc_turtlebot3/smc_controller_node.py` |
| Progress-consistent path projection during recovery | `smc_turtlebot3/path_recovery.py` |
| CSV logging and quantitative analysis | `smc_turtlebot3/data_logger.py`, `analysis/analyze_results.py` |

The paper's dynamic inputs are not published directly as `Twist`. The standard TurtleBot3 interface accepts velocity setpoints, so the project integrates bounded acceleration commands into velocity setpoints. This is a platform adaptation, not direct wheel-torque actuation.

## 3. Experiment A — initial-condition convergence

The robot initial pose and reference trajectory are independent. The physical configuration places the reference start 0.50 m ahead of the measured initial robot pose. The controller first acquires the entry point; it must not teleport the robot or initialize its odometry on the reference.

Record:
- initial robot and reference poses;
- acquisition duration;
- longitudinal, lateral and heading errors;
- actual and reference paths;
- SMC surfaces and command signals;
- convergence and final stopping errors.

## 4. Experiment B — disturbance rejection and recovery

### Gazebo experiment

Apply a finite-duration body wrench through Gazebo's `ApplyLinkWrench` service after nominal tracking is established. This is a project extension, not a reproduction of a specific disturbance trial in the paper. Confirm that Gazebo accepted the service request and record the force/torque, duration and model/link used. Do not edit the robot pose to imitate a disturbance.

### Physical experiment

Apply a gentle lateral push to the real robot only after a nominal run succeeds. The robot has no force/torque sensor, so the push is unmeasured. The `/smc/mark_disturbance` service records an annotation in the CSV; it does not apply or measure force and does not itself trigger recovery.

The controller detects deviation using odometry tracking error. Current configured event and recovery thresholds are in `config/real_robot.yaml`. A push too small to cross the recovery thresholds is not a valid recovery test.

### Recovery success criteria

A successful recovery must demonstrate every stage:
1. a measurable robot deviation from the reference;
2. transition from `TRACKING` to `RECOVERY`;
3. projection onto the correct local branch near the paused path progress;
4. physical return to the path and heading tolerances;
5. transition from `RECOVERY` back to `TRACKING`;
6. resumed forward progress without restarting the trajectory;
7. completion of the remaining one-pass path and a final stop.

The recovery algorithm pauses the reference clock, projects onto a bounded path-distance window, approaches a point ahead of the projection, waits for a settled pose, then synchronizes the reference clock with measured forward speed. A recovery timeout commands zero velocity; it is a safe failure, not a successful result.

## 5. Experiment C — model uncertainty

Vary mass/inertia estimates or physically justified simulated parameters one at a time. Record nominal and perturbed values. Compare tracking error, control effort and recovery behavior under identical trajectories and initial conditions.

The current mass and yaw inertia values are provisional estimates. Do not claim quantitative model robustness until they are identified or their uncertainty range is justified.

## 6. Logging and metrics

Each CSV preserves:
- continuous experiment time and trajectory-reference time separately;
- controller phase and recovery attempt;
- path progress, projection target and recovery distance/time;
- actual/reference pose and tracking errors;
- SMC surfaces and control channels during SMC tracking;
- measured velocities and commanded velocities;
- disturbance markers and Gazebo service status.

During geometric recovery, SMC surfaces are not active and are logged as NaN rather than misleading zeros.

For each run, report:
- position and heading RMSE and peak error;
- settling time;
- peak sliding surfaces during SMC tracking;
- command effort;
- number and duration of recovery attempts;
- whether the correct branch was reacquired;
- whether the remaining path was completed and the robot stopped;
- perturbation type and whether its magnitude was measured.

Keep raw CSV files and generated plots. A run is not validated until its physical/simulation behavior and numerical data agree.

## 7. Reproducibility and reporting

Record software commit, ROS distribution, robot model, trajectory and scales, speed/acceleration limits, battery/payload, floor, perturbation protocol and trial number. Preserve failed trials as well as successful ones.

Separate claims into:
- results reproduced from the publication;
- Gazebo results obtained in this project;
- physical TurtleBot3 results obtained in this project;
- unvalidated hypotheses or engineering adaptations.

Never claim a physical recovery, calibrated force or robustness range without the corresponding measured trial and data.
