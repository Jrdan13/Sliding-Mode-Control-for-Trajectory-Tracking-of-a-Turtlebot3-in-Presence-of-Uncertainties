# Sliding-Mode Control for TurtleBot3 Trajectory Tracking

ROS 2 Humble / Gazebo Classic implementation of the sliding-mode trajectory-tracking method proposed by Solea, Filipescu and Nunes, adapted to a TurtleBot3 Burger.

## Active implementation

The ROS controller calls the paper-based `compute_smc()` law on every control cycle. The SMC acceleration channels are integrated into bounded velocity setpoints because the stock Gazebo Classic Burger differential-drive plugin accepts `geometry_msgs/Twist`, not motor torque. This is an actuator-interface adaptation; it is not direct wheel-torque actuation or an exact reproduction of the PatrolBot PI architecture.

The configured Burger model uses R=0.033 m, L=0.080 m, effective mass 1.145 kg and estimated yaw inertia 0.0215 kg m^2. The mass/inertia estimates must be checked against the exact SDF installed in the lab before final reporting.

## Build and software tests

```bash
cd ~/Sliding-Mode-Control-for-Trajectory-Tracking-of-a-Turtlebot3-in-Presence-of-Uncertainties
git pull origin main
cd ros2_ws
source /opt/ros/humble/setup.bash
source ~/turtlebot3_ws/install/setup.bash
colcon build --packages-select smc_turtlebot3 --symlink-install
source install/setup.bash
colcon test --packages-select smc_turtlebot3
colcon test-result --verbose
```

## Experiment matrix

Nominal SMC:

```bash
ros2 launch smc_turtlebot3 smc_experiment.launch.py trajectory:=figure_eight
```

Disturbance rejection (1 N for 0.25 s at 10 s; project extension):

```bash
ros2 launch smc_turtlebot3 smc_experiment.launch.py trajectory:=figure_eight enable_disturbance:=true
```

Uncertainty test: the nominal coefficients are printed when the controller starts. For the configured model they are approximately alpha=26.5 and beta=112.8. A 20% uncertainty-bound run is:

```bash
ros2 launch smc_turtlebot3 smc_experiment.launch.py trajectory:=figure_eight delta_alpha_max:=5.3 delta_beta_max:=22.5
```

Repeat nominal tracking with `trajectory:=circle` after trajectory 1 has been recorded.

## Live dashboard

In a second terminal:

```bash
ros2 run smc_turtlebot3 live_dashboard results
```

CSV rows are flushed immediately so the live dashboard can read samples during the run.

## Analyze results

```bash
python3 ros2_ws/src/smc_turtlebot3/analysis/analyze_results.py results/<experiment-file>.csv
```

## Scientific limitations

- The path geometry and velocity profiles are approximations reconstructed from the article's figures; the paper does not provide waypoint arrays.
- Paper controller parameters are retained: gamma1=0.75, gamma2=1.25, gamma0=0.5, q1=q2=0.01, p1=p2=0.1.
- The PatrolBot mass, wheel radius, wheel spacing and inertia are not reused.
- The SMC law is active in the feedback loop. The acceleration-to-Twist integrator and saturation limits are TurtleBot3/Gazebo interface adaptations.
- The disturbance test is a project extension, not a reproduction of a disturbance experiment in the paper.
- No tracking or robustness result should be claimed until the corresponding Gazebo run and CSV analysis are complete.

See `docs/PAPER_REFERENCE.md`, `docs/SMC_IMPLEMENTATION_NOTES.md` and `docs/SCIENTIFIC_METHOD.md`.


## Updated trajectory experiments

The controller now supports two explicit reference paths:
- `figure_eight`: reconstructed from Trajectory I in Fig. 5 of the paper.
- `circle`: additional circular experiment for the TurtleBot3 Burger.

After pulling and rebuilding, run one experiment at a time:

```bash
ros2 launch smc_turtlebot3 smc_experiment.launch.py trajectory:=figure_eight
```

```bash
ros2 launch smc_turtlebot3 smc_experiment.launch.py trajectory:=circle
```

The SMC switching correction has also been fixed so its direction changes with
the sign of each sliding surface, as required by the reaching law in Eq. (23).


## Two-stage simulation workflow

Launching an experiment opens Gazebo with the Burger held stationary and a
separate analytical dashboard showing the complete reference path, its start
point and the robot's initial point. The controller waits for an explicit
service call; it does not start moving automatically.

Start Gazebo and the figure-eight setup:

```bash
ros2 launch smc_turtlebot3 smc_experiment.launch.py trajectory:=figure_eight
```

Only after both windows are ready, start tracking:

```bash
ros2 service call /smc/start std_srvs/srv/Trigger "{}"
```

Stop the robot without closing Gazebo:

```bash
ros2 service call /smc/stop std_srvs/srv/Trigger "{}"
```

Use `trajectory:=circle` to prepare the circle instead. Each trajectory is executed once and the controller automatically commands zero velocity at the end. `/smc/stop` remains available for an early manual stop.
The analytical dashboard assumes the default Gazebo Burger spawn pose
(x=0, y=0, yaw=0) and the configured initial longitudinal offset.
