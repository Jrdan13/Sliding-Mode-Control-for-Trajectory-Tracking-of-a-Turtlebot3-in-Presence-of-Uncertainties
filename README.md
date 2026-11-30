# Sliding-Mode Control for TurtleBot3 Trajectory Tracking

ROS 2 Humble / Gazebo Classic implementation of the sliding-mode trajectory-tracking method proposed by Solea, Filipescu and Nunes, adapted to a TurtleBot3 Burger.

## Implemented components

- Paper SMC core: body-frame tracking errors, sliding surfaces, equivalent control, robust signed gains and saturation boundary layer.
- Two reference paths reconstructed from Fig. 5: `trajectory_1` (two lobes) and `trajectory_2` (rounded closed loop).
- Piecewise-linear approximations of the velocity profiles plotted in Fig. 6.
- ROS 2 node subscribing to `/odom` and publishing bounded velocity setpoints to `/cmd_vel`.
- Initial longitudinal offset of 0.50 m, corresponding to the initial condition used in Fig. 8.
- CSV logging of reference/actual pose, tracking errors, sliding variables, controller terms and commands.
- Optional timed Gazebo body-wrench disturbance (project extension).
- CSV metrics utility.

## Build

```bash
cd ~/Sliding-Mode-Control-for-Trajectory-Tracking-of-a-Turtlebot3-in-Presence-of-Uncertainties/ros2_ws
source /opt/ros/humble/setup.bash
source ~/turtlebot3_ws/install/setup.bash
colcon build --packages-select smc_turtlebot3 --symlink-install
source install/setup.bash
```

## Run in an empty Gazebo world

Nominal trajectory I:

```bash
ros2 launch smc_turtlebot3 smc_experiment.launch.py trajectory:=trajectory_1
```

Trajectory II:

```bash
ros2 launch smc_turtlebot3 smc_experiment.launch.py trajectory:=trajectory_2
```

Optional physical disturbance (default trigger at 10 s, 1 N for 0.25 s):

```bash
ros2 launch smc_turtlebot3 smc_experiment.launch.py trajectory:=trajectory_1 enable_disturbance:=true
```

The disturbance is an extension experiment, not one of the paper's original reported tests. Its body link, force and duration can be changed through the disturbance node parameters.

## Live dashboard

Open a second terminal while the experiment runs:

```bash
cd ~/Sliding-Mode-Control-for-Trajectory-Tracking-of-a-Turtlebot3-in-Presence-of-Uncertainties
source /opt/ros/humble/setup.bash
source ~/turtlebot3_ws/install/setup.bash
source ros2_ws/install/setup.bash
ros2 run smc_turtlebot3 live_dashboard results
```

The window displays the reference/robot XY path, tracking errors, sliding surfaces, velocity commands and RMS errors, updating as CSV rows are written.

## Analyze a run

The controller creates a timestamped CSV in `results/` relative to its working directory. Analyze it with:

```bash
python3 ros2_ws/src/smc_turtlebot3/analysis/analyze_results.py results/<experiment-file>.csv
```

## Scientific notes and limitations

- The article publishes trajectory plots, not numerical waypoint arrays or exact velocity samples. The geometry and speed profiles are therefore documented approximations reconstructed from Figs. 5 and 6.
- The paper's parameters `gamma1=0.75`, `gamma2=1.25`, `gamma0=0.5`, `q1=q2=0.01`, `p1=p2=0.1` are retained.
- The paper's physical PatrolBot parameters are not reused as Burger parameters.
- The paper uses torque combinations and a motor PI layer. Gazebo's Burger plugin accepts body velocity setpoints. The ROS adapter integrates the controller's acceleration-channel outputs into bounded `/cmd_vel` setpoints. This is a platform adaptation, not an identical reproduction of the PatrolBot actuator architecture.
- The normalized nominal acceleration coefficients are configurable and are not claimed to be identified Burger mass/inertia parameters.
- No simulation result is claimed until the experiment is run and its CSV data analyzed.

See `docs/PAPER_REFERENCE.md`, `docs/PAPER_TRAJECTORIES.md` and `docs/SMC_IMPLEMENTATION_NOTES.md`.
