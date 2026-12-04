# Sliding-Mode Control for TurtleBot3 Trajectory Tracking

ROS 2 Humble / Gazebo Classic implementation of the sliding-mode trajectory-tracking method proposed by Solea, Filipescu and Nunes, adapted to a TurtleBot3 Burger.

## Active implementation

The ROS controller calls the paper-based `compute_smc()` law on every control cycle. The SMC acceleration channels are integrated into bounded velocity setpoints because the stock Gazebo Classic Burger differential-drive plugin accepts `geometry_msgs/Twist`, not motor torque. This is an actuator-interface adaptation; it is not direct wheel-torque actuation or an exact reproduction of the PatrolBot PI architecture.

The configured Burger model uses R=0.033 m, L=0.080 m, effective mass 1.145 kg and estimated yaw inertia 0.0215 kg m^2. The mass/inertia estimates must be checked against the exact SDF installed in the lab before final reporting.

## Build and software tests

```bash
cd ~/Sliding-Mode-Control-for-Trajectory-Tracking-of-a-Turtlebot3-in-Presence-of-Uncertainties
git fetch origin
git switch feature/smc-disturbance-recovery
git pull --ff-only origin feature/smc-disturbance-recovery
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

## Four-window experiment workflow

The experiment is deliberately split into four independent terminals. Gazebo, RViz2, the controller/commands, and CSV monitoring are not launched in one combined process.

### Window 1 — Gazebo only

```bash
source /opt/ros/humble/setup.bash
source ~/turtlebot3_ws/install/setup.bash
cd ~/Sliding-Mode-Control-for-Trajectory-Tracking-of-a-Turtlebot3-in-Presence-of-Uncertainties/ros2_ws
source install/setup.bash
ros2 launch smc_turtlebot3 gazebo_only.launch.py
```

This window contains only Gazebo and the Burger simulation.

### Window 2 — RViz2 live tracking only

```bash
source /opt/ros/humble/setup.bash
source ~/turtlebot3_ws/install/setup.bash
cd ~/Sliding-Mode-Control-for-Trajectory-Tracking-of-a-Turtlebot3-in-Presence-of-Uncertainties/ros2_ws
source install/setup.bash
ros2 launch smc_turtlebot3 live_view.launch.py
```

RViz2 displays the Gazebo robot from live TF/robot-description streams, the full reference path on `/smc/reference_path`, and the actual path built from live odometry on `/smc/actual_path`. It is not a post-run plot and does not read the CSV.

### Window 3 — Controller and experiment commands

Start the controller in the background so this terminal remains available for commands:

```bash
source /opt/ros/humble/setup.bash
source ~/turtlebot3_ws/install/setup.bash
cd ~/Sliding-Mode-Control-for-Trajectory-Tracking-of-a-Turtlebot3-in-Presence-of-Uncertainties/ros2_ws
source install/setup.bash
ros2 launch smc_turtlebot3 controller_only.launch.py trajectory:=figure_eight > /tmp/smc_controller.log 2>&1 &
```

Wait until the controller services are ready, then start the experiment:

```bash
until ros2 service list | grep -q '^/smc/start$'; do sleep 1; done
ros2 service call /smc/start std_srvs/srv/Trigger "{}"
```

Stop manually at any time:

```bash
ros2 service call /smc/stop std_srvs/srv/Trigger "{}"
```

For the circle, launch the controller with `trajectory:=circle` instead. Each reference path is intended to be executed once.

### Window 4 — CSV file updating live

```bash
cd ~/Sliding-Mode-Control-for-Trajectory-Tracking-of-a-Turtlebot3-in-Presence-of-Uncertainties/ros2_ws
watch -n 0.5 'f=$(ls -t results/*.csv 2>/dev/null | head -n1); if [ -n "$f" ]; then echo "FILE: $f"; tail -n 10 "$f"; else echo "Waiting for experiment..."; fi'
```

The CSV is written and flushed during the experiment. It is reserved for later numerical analysis; RViz2 does not use it.

`gazebo_only.launch.py`, `live_view.launch.py`, and `controller_only.launch.py` are the separate entry points for this workflow. The older combined `smc_experiment.launch.py` is retained for compatibility but is not used in the four-window workflow.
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


## Physical TurtleBot3 Burger deployment

The physical controller entry point is separate from Gazebo:

```bash
ros2 launch smc_turtlebot3 real_robot.launch.py trajectory:=figure_eight
```

Start the physical robot first on its SBC with TURTLEBOT3_MODEL=burger and ros2 launch turtlebot3_bringup robot.launch.py. The remote PC and robot must use the same ROS 2 domain. The real-robot launch uses wall time, conservative velocity/acceleration limits, a reduced trajectory speed profile, and disables Gazebo wrench services. Gazebo wrench injection is opt-in: the four-window `controller_only.launch.py` explicitly enables it, while the physical launch explicitly disables it. The combined legacy launch uses its separate disturbance node when `enable_disturbance:=true`, avoiding two simultaneous disturbance sources.

Before moving the robot, verify /odom and /cmd_vel, ensure there is no competing velocity publisher, and clear a large test area. The controller provides /smc/start, /smc/stop, and /smc/mark_disturbance. The last service only time-marks an externally applied perturbation in the CSV; it does not apply or measure a force.

Detailed bringup, safety procedure, perturbation protocol and acceptance criteria: docs/REAL_ROBOT_VALIDATION.md.

**Physical deployment is prepared but not validated until it is built and run on the actual TurtleBot3.** Mass and yaw inertia are provisional estimates; a manually applied push is an unmeasured disturbance. Do not report it as a calibrated force experiment.


## Physical TurtleBot3: one-launch live RViz workflow

The physical launch now starts the SMC controller and RViz2 together. Both path topics use reliable transient-local QoS, so RViz receives the latest reference path even if it subscribes after the controller publishes it. The actual path is sampled at 5 Hz and bounded to avoid repeatedly sending a very large Path message.

Default physical setup:
- figure-eight geometry scale: 0.40 (approximately 1.6 m × 0.8 m from the original 4 m × 2 m reference);
- reference speed scale: 0.45 (about 0.09 m/s peak before robot velocity limits);
- initial acquisition offset: 0.15 m;
- Gazebo wrench injection is disabled on physical hardware.

On the TurtleBot3 Raspberry Pi, start the hardware bringup and leave it running:

```bash
export ROS_DOMAIN_ID=30
export TURTLEBOT3_MODEL=burger
source /opt/ros/humble/setup.bash
source ~/turtlebot3_ws/install/setup.bash
ros2 launch turtlebot3_bringup robot.launch.py
```

On the remote PC, start the combined controller + RViz launch:

```bash
export ROS_DOMAIN_ID=30
export TURTLEBOT3_MODEL=burger
source /opt/ros/humble/setup.bash
source ~/turtlebot3_ws/install/setup.bash
cd ~/Sliding-Mode-Control-for-Trajectory-Tracking-of-a-Turtlebot3-in-Presence-of-Uncertainties/ros2_ws
source install/setup.bash
ros2 launch smc_turtlebot3 real_robot.launch.py trajectory:=figure_eight
```

In another PC terminal, verify the ROS graph before starting motion:

```bash
export ROS_DOMAIN_ID=30
source /opt/ros/humble/setup.bash
ros2 node list | grep -E 'smc_controller|smc_live_tracking_view'
ros2 topic info /smc/reference_path
ros2 topic info /smc/actual_path
ros2 topic hz /odom
```

Both path topics should report one publisher and one subscriber once RViz is connected. Start only after the robot is in a clear test area and an independent physical emergency stop is accessible:

```bash
ros2 service call /smc/start std_srvs/srv/Trigger "{}"
```

Stop at any time:

```bash
ros2 service call /smc/stop std_srvs/srv/Trigger "{}"
```

For a physical disturbance experiment, apply a small, brief manual push to the robot body while it is tracking, and mark the event in the CSV immediately before the push:

```bash
ros2 service call /smc/mark_disturbance std_srvs/srv/Trigger "{}"
```

This service records a five-second disturbance window; it does not generate or measure a physical force. The force columns remain zero for a manual push. The controller's recovery mode attempts to rejoin the forward branch of the reference path and continue to the final point. Start with a gentle push and increase only after reviewing the CSV and confirming the robot remains controllable. Never push near wheels, sensors, or cables.

## Gazebo disturbance experiment

The Gazebo controller configuration enables a scheduled world-frame lateral wrench (0.8 N for 0.35 s at 10 s of trajectory time) on `burger::base_link`. The controller retries while the Gazebo wrench service is not yet available and logs whether Gazebo accepted or rejected the request. Confirm the model/link name in the running Gazebo instance if the service rejects the request.

```bash
ros2 launch smc_turtlebot3 gazebo_only.launch.py
```

In a second terminal:

```bash
ros2 launch smc_turtlebot3 live_view.launch.py use_sim_time:=true
```

In a third terminal:

```bash
ros2 launch smc_turtlebot3 controller_only.launch.py trajectory:=figure_eight
```

Start the run after Gazebo, RViz and the controller are ready:

```bash
ros2 service call /smc/start std_srvs/srv/Trigger "{}"
```

The Gazebo disturbance is an external test input, not a physical-robot force command. Do not use the Gazebo disturbance configuration on the real TurtleBot3.
