# Physical TurtleBot3 Burger validation protocol

This document is the operational procedure for the real robot. The simulation disturbance injector must never be used on physical hardware.

## 1. Physical setup and configuration

- Robot: TurtleBot3 Burger with ROS 2 Humble bringup on its Raspberry Pi/SBC.
- Remote computer: Ubuntu 22.04 and ROS 2 Humble.
- ROS domain: `ROS_DOMAIN_ID=30` on both machines.
- Model: `TURTLEBOT3_MODEL=burger`.
- Active controller configuration: `config/real_robot.yaml`.

Current configured physical experiment:
- trajectory: `figure_eight`;
- geometry scale: 0.50;
- reference speed scale: 0.50;
- acquisition offset: 0.50 m;
- maximum linear speed: 0.16 m/s;
- maximum angular speed: 0.85 rad/s;
- maximum linear acceleration: 0.35 m/s²;
- maximum angular acceleration: 1.40 rad/s²;
- automatic disturbance marker threshold: 0.05 m;
- recovery trigger: position error 0.06 m or heading error 0.30 rad;
- recovery position tolerance: 0.035 m;
- recovery heading tolerance: 0.12 rad;
- recovery approach timeout: 30 s;
- recovery episode safety timeout: 90 s.

These are software configuration values, not proof of safe behavior on every floor, battery state or robot payload. Start at low speed in a controlled area and reduce the configured limits if the observed robot response requires it.

The effective mass (1.145 kg) and yaw inertia (0.0215 kg m²) are provisional lumped estimates. They are not experimentally identified.

## 2. Bringup

On the Raspberry Pi, leave the hardware bringup running:

```bash
export ROS_DOMAIN_ID=30
export TURTLEBOT3_MODEL=burger
export LDS_MODEL=LDS-02
source /opt/ros/humble/setup.bash
source ~/turtlebot3_ws/install/setup.bash
ros2 launch turtlebot3_bringup robot.launch.py
```

On the PC, build the latest branch:

```bash
cd ~/Sliding-Mode-Control-for-Trajectory-Tracking-of-a-Turtlebot3-in-Presence-of-Uncertainties
git switch main
git pull --ff-only origin main
cd ros2_ws
source /opt/ros/humble/setup.bash
source ~/turtlebot3_ws/install/setup.bash
colcon build --packages-select smc_turtlebot3 --symlink-install
source install/setup.bash
colcon test --packages-select smc_turtlebot3
colcon test-result --verbose
```

Do not test physical recovery if build or tests fail.

## 3. Pre-motion checks

On the PC, source the workspace and confirm that ROS sees the robot:

```bash
export ROS_DOMAIN_ID=30
export TURTLEBOT3_MODEL=burger
source /opt/ros/humble/setup.bash
source ~/turtlebot3_ws/install/setup.bash
cd ~/Sliding-Mode-Control-for-Trajectory-Tracking-of-a-Turtlebot3-in-Presence-of-Uncertainties/ros2_ws
source install/setup.bash

ros2 topic info /odom --verbose
ros2 topic echo /odom --once
ros2 topic info /cmd_vel --verbose
```

Requirements:
- odometry is live and pose/velocity values are plausible;
- `/cmd_vel` is `geometry_msgs/msg/Twist`;
- no teleoperation, navigation stack or second controller is publishing conflicting velocity commands;
- wheels, sensors and cables are clear;
- a physical emergency stop is accessible to the operator;
- the figure-eight area and stopping clearance are free of people, stairs and obstacles.

The ROS stop service is not an emergency stop.

## 4. Launch controller, RViz and dashboard

The physical launch starts the controller and RViz2 together. It disables Gazebo wrench injection:

```bash
ros2 launch smc_turtlebot3 real_robot.launch.py trajectory:=figure_eight
```

In another PC terminal, start the live dashboard before starting the run:

```bash
export ROS_DOMAIN_ID=30
source /opt/ros/humble/setup.bash
source ~/turtlebot3_ws/install/setup.bash
cd ~/Sliding-Mode-Control-for-Trajectory-Tracking-of-a-Turtlebot3-in-Presence-of-Uncertainties/ros2_ws
source install/setup.bash
mkdir -p results
ros2 run smc_turtlebot3 live_dashboard "$PWD/results" figure_eight
```

Verify the ROS graph:

```bash
ros2 node list
ros2 topic info /smc/reference_path
ros2 topic info /smc/actual_path
ros2 topic info /smc/follow_point
ros2 topic hz /odom
```

The controller should publish both path topics and `/smc/follow_point`, and receive odometry. RViz Fixed Frame is `odom`; the red sphere is the current virtual reference point, not the physical robot position.

## 5. Nominal single-pass test

Start only after the robot is in the intended position and heading:

```bash
ros2 service call /smc/start std_srvs/srv/Trigger "{}"
```

Expected sequence:
1. Controller acquires the initial odometry pose.
2. It creates a reference start point 0.50 m ahead of the robot's initial pose.
3. The robot drives to the trajectory entry point.
4. The SMC tracks one complete figure-eight.
5. The robot reaches the final reference pose and stops.

First complete this run without any deliberate perturbation. Confirm that the robot moves in the expected direction and that RViz and the CSV update. Stop immediately if odometry jumps or the robot behaves unexpectedly:

```bash
ros2 service call /smc/stop std_srvs/srv/Trigger "{}"
```

## 6. Physical disturbance and recovery test

The TurtleBot3 setup has no force/torque sensor. A hand-applied push is therefore an **unmeasured external disturbance**. The controller detects the resulting tracking error in odometry; it does not measure the applied force.

Only proceed after the nominal run succeeds:
1. Keep the robot at the configured low speed, on a level and clear surface.
2. Have an operator ready at the physical emergency stop.
3. During established tracking, call the annotation service immediately before a gentle lateral push on the top plate:

   ```bash
   ros2 service call /smc/mark_disturbance std_srvs/srv/Trigger "{}"
   ```

4. Apply a small, brief, lateral push that does not risk tipping the robot. Do not push near the wheels, sensors or cables.
5. Release the robot and observe the controller and RViz.

The marker service only marks a five-second window in the CSV. It does not apply a force and does not itself trigger recovery.

The current controller detects an automatic event at 0.05 m position error. Recovery starts at 0.06 m position error or 0.30 rad heading error. A puff of air or a very small push may not move the robot enough to cross these thresholds.

### Required controller log sequence

```text
ODOMETRY DISTURBANCE DETECTED
TRACKING -> RECOVERY
Recovery projection: lateral_distance=...
RECOVERY -> TRACKING
Recovery handoff complete
Trajectory completed and robot stopped
```

A timeout or a repeated recovery replan is not a successful recovery. If the robot cannot rejoin safely, it must stop and be inspected.

### Recovery logic

- Freeze the trajectory clock while the robot is displaced.
- Project the robot onto a bounded path window around the paused progress (0.35 m backward and 0.75 m forward).
- Use path progress and tangent direction to reduce incorrect branch selection at the figure-eight crossing.
- Approach a point 0.12 m ahead of the projection.
- Require position, heading and measured velocity to settle before resuming.
- Synchronize reference progress to measured forward speed after the handoff.
- Continue the remaining one-pass trajectory and stop at its endpoint.

The bounded projection is designed to avoid jumping to a distant loop, but it still requires testing under the actual displacement magnitudes and odometry quality.

## 7. Data and acceptance criteria

Each experiment writes a timestamped CSV in `ros2_ws/results/`. Preserve every raw file. New fields include:
- `experiment_time_s`: continuous wall-clock experiment timeline, including recovery pauses;
- `trajectory_time_s`: reference clock, which pauses during recovery;
- `phase`: acquisition, tracking or recovery;
- `recovery_attempt`, `recovery_target_s`, `recovery_distance_m`, `recovery_elapsed_s`;
- actual and reference poses, tracking errors, SMC surfaces, commands and measured velocities;
- disturbance marker and Gazebo service status.

SMC sliding-surface fields are NaN during geometric recovery because the SMC law is not the active recovery regulator. They must not be interpreted as zero.

A physical trial is accepted as a successful disturbance recovery only if all of these are observed:
1. Robot measurably deviates from the reference.
2. Controller enters `RECOVERY`.
3. Projection is on the correct local branch.
4. Robot returns within the configured path/heading tolerances.
5. Controller logs `RECOVERY -> TRACKING`.
6. Forward progress resumes without resetting to the beginning.
7. Robot completes the remaining trajectory once and stops at the endpoint.

A service response, a disturbance marker, or a successful software test is not sufficient evidence. Report the applied push as unmeasured unless a force sensor or calibrated fixture is used.

Analyze a run:

```bash
python3 src/smc_turtlebot3/analysis/analyze_results.py results/<experiment-file>.csv
```

## 8. Safety and limits

- Never enable Gazebo wrench injection on physical hardware.
- Never run two publishers that compete on `/cmd_vel`.
- Do not use a rigid obstacle or a push that could tip, stall or damage the robot.
- Keep a physical emergency stop within immediate reach.
- If the robot moves unexpectedly, stop it physically first.
- The configured recovery timeouts are safety bounds, not guaranteed convergence times.
- The controller uses Twist velocity setpoints, not direct motor torque.
- No physical performance claim should be made until the CSV and observed motion meet the acceptance criteria.
