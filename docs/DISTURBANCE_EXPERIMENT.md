# Physical Disturbance Experiment — 30 November 2026

## Project state

The ROS 2 Humble / Gazebo Classic TurtleBot3 Burger implementation tracks the paper figure-eight trajectory from a separate acquisition point and stops at the final pose. The nominal circle experiment previously achieved approximately 6.66 mm position RMSE. The figure-eight experiment with physical disturbances also completed and stopped correctly (latest reported final position error 0.014 m and heading error 0.008 rad).

The controller uses the stock Gazebo differential-drive velocity interface (`/cmd_vel`). Its SMC acceleration outputs are integrated into velocity setpoints. This is an actuator adaptation; it is not direct wheel torque control.

## What was learned from the first two disturbance attempts

1. A body-frame lateral force of 0.20 N for 1.50 s was accepted by Gazebo but did not produce a measurable tracking deviation.
2. A longitudinal force of 0.80 N for 1.50 s was also accepted by Gazebo. The robot still tracked with millimetre-scale errors.
3. Gazebo service acceptance proves the wrench request was accepted, not that the disturbance overcame the differential-drive plugin's velocity regulation. The plugin may reject the external load while maintaining commanded wheel speeds.
4. Therefore, the earlier trials do not by themselves prove robust disturbance rejection.

## Updated disturbance experiment

The controller now applies a pure world-frame yaw torque to `burger::base_link`:

- Start: 10.0 s after SMC tracking begins.
- Duration: 0.75 s.
- Force: Fx = Fy = Fz = 0 N.
- Torque: Tx = Ty = 0 N m; Tz = +0.12 N m.
- Wrench frame: `world`.
- Gazebo service: `/apply_link_wrench`.
- Clear service: `/clear_link_wrenches`.

The yaw torque directly excites the robot's rotational dynamics and the SMC angular channel. It is deliberately distinct from changing `/cmd_vel`; the disturbance is applied to the Gazebo rigid body.

## Measurement changes

The CSV now records:
- Disturbance force components.
- Disturbance torque components.
- Whether the disturbance is active and whether Gazebo accepted the service call.
- Measured odometry linear velocity and angular velocity.
- Reference and actual pose, tracking errors, sliding surfaces, SMC terms, and velocity commands.

The measured angular velocity is essential: it shows whether the external torque actually changes the physical simulated motion even when pose error remains small.

## Interpretation criteria

A successful robust-tracking demonstration requires all of the following:
1. Gazebo accepts the non-zero torque.
2. Measured `actual_angular_velocity` or heading error responds during the pulse.
3. The tracking error remains bounded.
4. After the pulse is cleared, the controller returns to the reference trajectory and completes the full path.

If the service accepts the torque but measured angular velocity remains essentially identical to its nominal value, the stock velocity-controlled differential-drive plugin is masking the external disturbance. In that case, increasing the wrench repeatedly is not a sound fix. A true disturbance-rejection experiment must move the actuation layer to wheel-joint effort/torque control (or otherwise expose wheel dynamics), rather than using a closed-loop velocity plugin that rejects external loads internally.

## Reproducible launch workflow

1. Window 1: Gazebo only.
2. Window 2: RViz2 live view.
3. Window 3: SMC controller and start/stop services.
4. Window 4: CSV monitor.

Controller build:
```bash
cd ~/Sliding-Mode-Control-for-Trajectory-Tracking-of-a-Turtlebot3-in-Presence-of-Uncertainties
git pull --ff-only origin main
cd ros2_ws
source /opt/ros/humble/setup.bash
source ~/turtlebot3_ws/install/setup.bash
colcon build --packages-select smc_turtlebot3 --symlink-install
source install/setup.bash
ros2 launch smc_turtlebot3 controller_only.launch.py trajectory:=figure_eight
```

Check active parameters before starting:
```bash
ros2 param get /smc_controller disturbance_torque_z
ros2 param get /smc_controller disturbance_duration
```
Expected values: 0.12 and 0.75.

Start:
```bash
ros2 service call /smc/start std_srvs/srv/Trigger "{}"
```

Stop:
```bash
ros2 service call /smc/stop std_srvs/srv/Trigger "{}"
```

Do not claim robust rejection solely from the Gazebo service response. Use the measured odometry and CSV to establish that the pulse changed the robot's motion and that the SMC recovered afterward.
