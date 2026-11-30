# Paper trajectory implementation

The trajectory geometries are reconstructed from Fig. 5 of Solea, Filipescu and Nunes. The article provides plots rather than source waypoints or numerical samples. Accordingly, the two paths and the velocity schedules in Fig. 6 are approximations digitized from the published figures, not exact original trajectory-generator outputs.

- `trajectory_1`: two-lobed closed curve, approximately spanning x=0..4 m and y=-1..1 m.
- `trajectory_2`: rounded closed loop, approximately spanning x=0..4 m and y=0..2 m.
- Speed schedules are piecewise-linear approximations of Fig. 6.
- Heading and angular velocity are computed from the geometric path and its curvature.
- The initial reference pose is aligned with the robot's measured heading. The robot is initialized 0.50 m forward of the reference along that heading, reproducing the error state in Fig. 8.

## Important platform adaptation

The paper commands dynamic torque combinations. Gazebo's TurtleBot3 differential-drive plugin accepts body velocity setpoints on `/cmd_vel`. The ROS node therefore integrates the SMC acceleration outputs into bounded velocity setpoints. This is a practical interface adapter, not an identical reproduction of the PatrolBot motor/PI-control architecture. The nominal coefficients currently use normalized acceleration-channel values (1.0); they are explicit tuning parameters, not identified Burger mass/inertia coefficients.

The controller parameters gamma1=0.75, gamma2=1.25, gamma0=0.5, q1=q2=0.01 and p1=p2=0.1 follow the paper. The signed robust gains are retained as written in Eq. (28); clipping them to non-negative values would suppress the reaching term for negative sliding variables.

## Run

```bash
ros2 launch smc_turtlebot3 smc_experiment.launch.py trajectory:=trajectory_1
ros2 launch smc_turtlebot3 smc_experiment.launch.py trajectory:=trajectory_2
```

The node writes a CSV file under `results/` (or the configured results_dir) with reference/actual poses, tracking errors, sliding variables, controller terms, velocity commands and a `disturbance_active` flag. The optional wrench event is scheduled at 10 s for 0.25 s by default.
