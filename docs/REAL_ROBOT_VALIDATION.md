# Physical TurtleBot3 Burger deployment and validation

## What this launch does

The real_robot.launch.py entry point starts only the SMC controller. It does not start Gazebo, does not command a Gazebo wrench, and sets use_sim_time to false. It expects a physical TurtleBot3 bringup to be running and publishing odometry.

The physical configuration is intentionally conservative:
- trajectory speed scale: 0.60;
- maximum commanded linear speed: 0.14 m/s;
- maximum commanded angular speed: 0.80 rad/s;
- linear/angular acceleration limits: 0.30 m/s² and 1.20 rad/s²;
- initial trajectory offset: 0.30 m;
- 20% initial uncertainty bounds for the nominal dynamic coefficients.

The values for effective mass (1.145 kg) and yaw inertia (0.0215 kg m²) are initial model estimates, not measured physical parameters. Record the robot's actual payload and battery configuration and identify/calibrate the dynamics before making quantitative claims about model uncertainty or robustness.

## 1. Physical robot bringup

On the TurtleBot3's Raspberry Pi / SBC, use the same ROS 2 distribution and domain as the remote PC:

```bash
source /opt/ros/humble/setup.bash
export TURTLEBOT3_MODEL=burger
export ROS_DOMAIN_ID=0
ros2 launch turtlebot3_bringup robot.launch.py
```

The TurtleBot3 Humble Burger configuration uses a wheel radius of 0.033 m and wheel separation of 0.160 m. The controller therefore uses a half separation of 0.080 m. Check the actual robot configuration and firmware before the experiment.

On the remote PC, source ROS 2 and the project workspace, and use the same ROS_DOMAIN_ID:

```bash
source /opt/ros/humble/setup.bash
cd ~/Sliding-Mode-Control-for-Trajectory-Tracking-of-a-Turtlebot3-in-Presence-of-Uncertainties/ros2_ws
source install/setup.bash
export ROS_DOMAIN_ID=0
```

Before starting the controller, verify that the real robot is publishing odometry and that the velocity command topic has the expected type:

```bash
ros2 topic info /odom -v
ros2 topic echo /odom --once
ros2 topic info /cmd_vel -v
```

For ROS 2 Humble TurtleBot3 Burger, the standard bringup configuration uses geometry_msgs/msg/Twist on /cmd_vel. Do not run this controller if another controller, teleoperation node, or navigation stack is also publishing velocity commands.

## 2. Safe initial run (no deliberate perturbation)

Put the robot on a level, open floor with at least 5 m by 3 m of clear space for the figure-eight path, plus additional stopping clearance. Keep people, cables, stairs and fragile objects outside the test area. Keep an operator beside the hardware emergency stop.

Start the controller:

```bash
ros2 launch smc_turtlebot3 real_robot.launch.py trajectory:=figure_eight
```

The node must report that odometry has been acquired and that it is ready. Check that the actual pose, yaw, and measured velocities are sensible. Start only when the robot is in the intended initial position and heading:

```bash
ros2 service call /smc/start std_srvs/srv/Trigger "{}"
```

The robot first moves to the separate path entry point and then executes one figure-eight pass. Stop immediately if it moves in an unexpected direction, if odometry jumps, or if the safety area is compromised:

```bash
ros2 service call /smc/stop std_srvs/srv/Trigger "{}"
```

The physical emergency stop takes priority over ROS services.

## 3. Physical perturbation and recovery test

The robot has no force/torque sensor in this project. A hand-applied push or soft-foam contact is therefore an unmeasured external disturbance, not a calibrated force input. Do not report a force magnitude for it.

Only after the nominal run succeeds:
1. Use a soft, lightweight, removable foam obstacle or a gentle lateral push on the top plate. Never use a rigid wall, a sharp object, or a force that can tip the robot.
2. Keep the speed low and have a second person ready at the hardware emergency stop.
3. Immediately before the perturbation, mark its time window in the CSV:

   ```bash
   ros2 service call /smc/mark_disturbance std_srvs/srv/Trigger "{}"
   ```

   The marker lasts five seconds by default. It records that an external perturbation was applied; it does not apply a force and does not measure its magnitude.
4. If a soft obstacle blocks the robot, remove it completely after contact. Do not expect the controller to drive through a remaining obstruction.
5. Observe whether the robot pauses reference progression, projects onto the correct forward branch, reacquires the path, resumes motion and reaches the final point.
6. Save the CSV and note the perturbation type, marker time, obstacle location, battery/payload, floor and trial number.

Repeat with increasing perturbation severity only when the previous level is safe and the robot has recovered reliably. Do not deliberately tip, lift, stall or mechanically overload the robot.

## 4. Data and acceptance criteria

For every trial, preserve the original CSV. Report at least:
- position RMSE and maximum position error during nominal tracking;
- heading RMSE and maximum heading error;
- number of recovery entries;
- whether recovery reached the reference again;
- time spent in recovery;
- whether the full path was completed and the robot stopped at the final point;
- perturbation type and whether it was measured or only time-marked.

A trial is a successful recovery only if the robot returns to the correct branch, resumes forward progress, completes the remaining trajectory and stops within the configured final pose tolerance. A service response alone is not evidence that the physical disturbance was applied or that recovery succeeded.

## 5. Important limitations

- The stock TurtleBot3 OpenCR bringup is a velocity-command interface. This project sends bounded Twist velocity setpoints; it does not command direct wheel torque.
- The Gazebo ApplyLinkWrench disturbance is disabled in this launch. It must never be described as a real-robot force disturbance.
- A manually applied physical perturbation is not force-calibrated. A calibrated disturbance requires an instrumented fixture or force sensor.
- The current mass and yaw inertia are provisional estimates. Identify them for the actual robot, battery and payload before claiming quantitative model robustness.
- A single recovery episode is bounded to 60 s by default. If the path remains blocked or reacquisition is impossible, the controller commands zero velocity and requires the operator to inspect the robot before restarting.
- No physical result can be claimed until the experiment is run on the actual robot and its CSV is analyzed.
