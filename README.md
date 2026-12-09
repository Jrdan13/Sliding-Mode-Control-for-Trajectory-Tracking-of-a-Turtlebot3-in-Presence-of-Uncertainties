# Sliding-Mode Control for TurtleBot3 Burger

ROS 2 Humble project for trajectory tracking with a sliding-mode controller (SMC), single-pass reference trajectories, disturbance detection, path reacquisition and recovery on a TurtleBot3 Burger.

## Media gallery

### Physical TurtleBot3 experiments

These two videos are the real-robot trials added to `media/`:

| Trial | Video |
|---|---|
| Nominal tracking — no intentional disturbance | [Watch `no_disturb.mp4`](media/no_disturb.mp4) |
| Tracking with an applied disturbance | [Watch `disturb.mp4`](media/disturb.mp4) |

The clips document the physical experiments. A successful disturbance-recovery claim must still be supported by the corresponding CSV logs showing the deviation, `TRACKING → RECOVERY → TRACKING` transitions, resumed progress and final stop.

### Physical-robot screenshots

The following captures are from the real TurtleBot3 test session:

https://github.com/Jrdan13/Sliding-Mode-Control-for-Trajectory-Tracking-of-a-Turtlebot3-in-Presence-of-Uncertainties/issues/5#issue-6892286559
https://github.com/Jrdan13/Sliding-Mode-Control-for-Trajectory-Tracking-of-a-Turtlebot3-in-Presence-of-Uncertainties/issues/4#issue-6892278302

| Capture | Screenshot |
|---|---|
| Test capture — 09:37:33 | ![Physical TurtleBot3 test screenshot 09:37:33](media/Screenshot%20from%202026-12-07%2009-37-33.png) |
| Test capture — 09:37:53 | ![Physical TurtleBot3 test screenshot 09:37:53](media/Screenshot%20from%202026-12-07%2009-37-53.png) |
| Test capture — 09:42:58 | ![Physical TurtleBot3 test screenshot 09:42:58](media/Screenshot%20from%202026-12-07%2009-42-58.png) |
| Test capture — 09:43:30 | ![Physical TurtleBot3 test screenshot 09:43:30](media/Screenshot%20from%202026-12-07%2009-43-30.png) |

### Gazebo simulation

[Watch the Gazebo simulation video](https://github.com/user-attachments/assets/fa02d80a-7546-406f-a040-41f84cc2f1f9).

[Open the simulation release](https://github.com/Jrdan13/Sliding-Mode-Control-for-Trajectory-Tracking-of-a-Turtlebot3-in-Presence-of-Uncertainties/releases/tag/simulation).

### Previous physical-robot photo

![Real TurtleBot3 figure-eight tracking experiment](https://github.com/user-attachments/assets/55b55e84-b231-40a9-aebc-59fd32354665)

This earlier photo documents nominal physical trajectory tracking; it is not evidence of disturbance-recovery performance.

> **Validation status:** GitHub Actions checks the Python logic and ROS 2 Humble package build/tests. Runtime behavior and physical disturbance recovery must be assessed from the actual experiment logs and supervised trials; a passing build or accepted disturbance request alone is not proof of successful recovery.

## Quick navigation

- [Build and automated tests](#6-get-the-project-and-build)
- [Gazebo simulation procedure](#7-gazebo-experiment)
- **[Real TurtleBot3 procedure — Raspberry Pi, PC, RViz, dashboard, physical push and safety stop](#8-physical-turtlebot3-experiment)**
- [CSV results and analysis](#9-results-and-analysis)

> **Working with the physical robot?** Go directly to [Section 8 — Physical TurtleBot3 experiment](#8-physical-turtlebot3-experiment). It contains separate, copy-paste commands for the Raspberry Pi and the PC. The Gazebo procedure in Section 7 is separate and must not be used to inject disturbances on the real robot.


## 1. Repository layout

```text
.
├── README.md
├── LICENSE
├── .github/
│   └── workflows/
│       ├── python-tests.yml
│       ├── smc-tests.yml
│       └── ros2-humble.yml
├── docs/
│   ├── README.md
│   ├── PROJECT_STATUS.md
│   ├── PAPER_REFERENCE.md
│   ├── SMC_IMPLEMENTATION_NOTES.md
│   ├── PAPER_TRAJECTORIES.md
│   ├── SCIENTIFIC_METHOD.md
│   ├── REAL_ROBOT_VALIDATION.md
│   ├── DISTURBANCE_EXPERIMENT.md
│   ├── ENVIRONMENT.md
│   └── IMPLEMENTATION_PLAN.md
├── media/
│   ├── README.md
│   ├── videos/README.md
│   ├── screenshots/README.md
│   └── plots/README.md
└── ros2_ws/
    └── src/
        └── smc_turtlebot3/
            ├── config/
            │   ├── real_robot.yaml
            │   └── ...
            ├── launch/
            │   ├── real_robot.launch.py
            │   ├── gazebo_only.launch.py
            │   ├── live_view.launch.py
            │   ├── controller_only.launch.py
            │   └── smc_experiment.launch.py
            ├── smc_turtlebot3/
            │   ├── smc_core.py
            │   ├── smc_controller_node.py
            │   ├── trajectory_generator.py
            │   ├── path_recovery.py
            │   ├── data_logger.py
            │   ├── live_dashboard.py
            │   └── disturbance_node.py
            ├── analysis/
            │   └── analyze_results.py
            └── test/
                ├── test_smc_core.py
                ├── test_trajectory_generator.py
                └── test_path_recovery.py
```

### Main modules

| Module | Responsibility |
|---|---|
| `smc_core.py` | Paper-based sliding surfaces, equivalent/robust control and SMC calculations |
| `trajectory_generator.py` | Single-pass figure-eight, circle and reconstructed paper trajectory |
| `smc_controller_node.py` | ROS 2 state feedback, SMC loop, velocity adapter, red moving follow-point marker, start/stop and recovery state machine |
| `path_recovery.py` | Bounded, progress-aware projection onto the active path branch |
| `disturbance_node.py` | Gazebo disturbance support |
| `data_logger.py` | Timestamped CSV logging |
| `live_dashboard.py` | Live path, error, sliding-surface and command plots |
| `analyze_results.py` | Offline CSV metrics and figures with recovery-aware phase accounting |
| `evaluate_experiment.py` | Detailed experiment metrics and trajectory/error/sliding-surface plots using continuous experiment time |

## 2. Controller and platform adaptation

The feedback controller implements the paper's sliding-mode law. Its acceleration channels are integrated into bounded `geometry_msgs/msg/Twist` commands because the standard TurtleBot3 Burger interface accepts velocity setpoints; this project does **not** command direct wheel torque.

The current nominal Burger model values are:
- mass estimate: 1.145 kg;
- yaw inertia estimate: 0.0215 kg m²;
- wheel radius: 0.033 m;
- half wheel separation: 0.080 m.

Mass and inertia are provisional lumped estimates, not experimentally identified parameters. See [SMC implementation notes](docs/SMC_IMPLEMENTATION_NOTES.md) and [paper reference](docs/PAPER_REFERENCE.md).

## 3. Trajectories and one-pass behavior

Supported trajectory names:
- `figure_eight` — reconstructed figure-eight path;
- `circle` — circular reference;
- `paper_trajectory_2` — second reconstructed path;
- aliases `trajectory_1` and `trajectory_2`.

The robot begins at a pose separate from the reference start, first acquires the entry point, tracks one complete pass, then stops at the final pose. It must not loop automatically.

Current physical defaults in `config/real_robot.yaml`:
- geometry scale: 0.50;
- reference speed scale: 0.50;
- initial acquisition offset: 0.50 m;
- max linear speed: 0.16 m/s;
- max angular speed: 0.85 rad/s.

The launch file exposes these as arguments, so explicit launch arguments override YAML values.

## 4. Disturbance detection and recovery

### Expected state sequence

```text
IDLE
  └─ /smc/start → ACQUIRING
                     └─ entry point reached → TRACKING
                                                   └─ tracking error threshold crossed
                                                        → RECOVERY
                                                             └─ path reacquired and settled
                                                                  → TRACKING
                                                                       └─ final pose reached
                                                                            → IDLE
```

During recovery:
1. The reference clock is paused; the controller does not let the reference run away while the robot is displaced.
2. The robot pose is projected onto a bounded section around the paused path progress. The current projection window permits up to 0.35 m of backtracking and 0.75 m forward search, reducing the risk of jumping to the wrong figure-eight branch.
3. The robot approaches a point 0.12 m ahead of the projection, aligns with the local path tangent and must remain settled before recovery is declared complete.
4. The trajectory clock is synchronized to the reacquired path distance. Reference progress is then synchronized with measured forward speed before normal SMC tracking resumes.
5. The remaining trajectory is followed once, and the robot stops at its final pose.

Current physical recovery thresholds:
- automatic disturbance event marker: position error ≥ 0.05 m;
- recovery trigger: position error ≥ 0.06 m or heading error ≥ 0.30 rad;
- position reacquisition tolerance: 0.035 m;
- heading tolerance: 0.12 rad;
- individual recovery approach timeout: 30 s;
- total recovery episode safety timeout: 90 s.

If recovery cannot be completed within the safety timeout, the controller commands zero velocity. It does not claim successful recovery.

### Two different disturbance methods — do not confuse them

**Gazebo:** an external body wrench can be injected through Gazebo's `/apply_link_wrench` service when the simulation launch explicitly enables it. The model and link name must exist in the running Gazebo world, and the controller log must confirm that Gazebo accepted the request. This is a simulation-only disturbance.

**Physical TurtleBot3:** a gentle lateral push is an unmeasured external disturbance. The robot has no force/torque sensor in this setup. `/smc/mark_disturbance` only adds a time marker to the CSV; it does not push the robot and does not trigger recovery by itself. Recovery is triggered from odometry tracking error. A push too small to produce the configured error thresholds will not trigger recovery.

Never enable Gazebo wrench injection on physical hardware.

## 5. Requirements

- Ubuntu 22.04;
- ROS 2 Humble;
- TurtleBot3 Burger ROS 2 packages;
- Gazebo Classic 11 for simulation;
- Python 3, Matplotlib and pytest/ament pytest for analysis and tests;
- PC and TurtleBot3 SBC on the same ROS domain for physical operation.

## 6. Get the project and build

```bash
cd ~/Sliding-Mode-Control-for-Trajectory-Tracking-of-a-Turtlebot3-in-Presence-of-Uncertainties
git fetch origin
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

Do not proceed to a physical disturbance trial if the build or tests fail.

## 7. Gazebo experiment

Use separate terminals.

**Terminal 1 — Gazebo**
```bash
source /opt/ros/humble/setup.bash
source ~/turtlebot3_ws/install/setup.bash
cd ~/Sliding-Mode-Control-for-Trajectory-Tracking-of-a-Turtlebot3-in-Presence-of-Uncertainties/ros2_ws
source install/setup.bash
ros2 launch smc_turtlebot3 gazebo_only.launch.py
```

**Terminal 2 — RViz**
```bash
source /opt/ros/humble/setup.bash
source ~/turtlebot3_ws/install/setup.bash
cd ~/Sliding-Mode-Control-for-Trajectory-Tracking-of-a-Turtlebot3-in-Presence-of-Uncertainties/ros2_ws
source install/setup.bash
ros2 launch smc_turtlebot3 live_view.launch.py use_sim_time:=true
```

**Terminal 3 — controller**
```bash
source /opt/ros/humble/setup.bash
source ~/turtlebot3_ws/install/setup.bash
cd ~/Sliding-Mode-Control-for-Trajectory-Tracking-of-a-Turtlebot3-in-Presence-of-Uncertainties/ros2_ws
source install/setup.bash
ros2 launch smc_turtlebot3 controller_only.launch.py trajectory:=figure_eight enable_disturbance:=true
```

**Terminal 4 — dashboard**
```bash
source /opt/ros/humble/setup.bash
cd ~/Sliding-Mode-Control-for-Trajectory-Tracking-of-a-Turtlebot3-in-Presence-of-Uncertainties/ros2_ws
source install/setup.bash
mkdir -p results
ros2 run smc_turtlebot3 live_dashboard "$PWD/results" figure_eight
```

After Gazebo, RViz, controller and dashboard are ready:
```bash
ros2 service call /smc/start std_srvs/srv/Trigger "{}"
```

The controller applies the scheduled Gazebo wrench through `/apply_link_wrench`; no second disturbance node is needed. Use `enable_disturbance:=false` for a nominal run. Confirm the model/link and service availability, then check the controller output for explicit Gazebo acceptance. A configured disturbance or accepted service request is not proof that the robot motion was measurably disturbed.

## 8. Physical TurtleBot3 experiment

The Raspberry Pi runs hardware bringup. The PC runs the SMC controller, RViz and dashboard. Both machines must use `ROS_DOMAIN_ID=30`.

**On the TurtleBot3 Raspberry Pi — leave this terminal running:**
```bash
export ROS_DOMAIN_ID=30
export TURTLEBOT3_MODEL=burger
export LDS_MODEL=LDS-02
source /opt/ros/humble/setup.bash
source ~/turtlebot3_ws/install/setup.bash
ros2 launch turtlebot3_bringup robot.launch.py
```

**On the PC — controller and RViz:**
```bash
export ROS_DOMAIN_ID=30
export TURTLEBOT3_MODEL=burger
source /opt/ros/humble/setup.bash
source ~/turtlebot3_ws/install/setup.bash
cd ~/Sliding-Mode-Control-for-Trajectory-Tracking-of-a-Turtlebot3-in-Presence-of-Uncertainties/ros2_ws
source install/setup.bash
ros2 launch smc_turtlebot3 real_robot.launch.py trajectory:=figure_eight
```

**On the PC — live analytical dashboard:**
```bash
export ROS_DOMAIN_ID=30
source /opt/ros/humble/setup.bash
source ~/turtlebot3_ws/install/setup.bash
cd ~/Sliding-Mode-Control-for-Trajectory-Tracking-of-a-Turtlebot3-in-Presence-of-Uncertainties/ros2_ws
source install/setup.bash
mkdir -p results
ros2 run smc_turtlebot3 live_dashboard "$PWD/results" figure_eight
```

Verify the ROS graph before motion:
```bash
export ROS_DOMAIN_ID=30
ros2 node list
ros2 topic info /cmd_vel --verbose
ros2 topic info /odom
ros2 topic info /smc/reference_path
ros2 topic info /smc/actual_path
ros2 topic hz /odom
```

There must be a live odometry publisher and exactly one intended controller publishing `/cmd_vel`. The two path topics should have the controller as publisher. Start only in a clear area with a hardware emergency stop accessible:
```bash
ros2 service call /smc/start std_srvs/srv/Trigger "{}"
```

After nominal tracking is stable, a gentle lateral push can be applied to the robot's top plate. Immediately before the push, mark the event:
```bash
ros2 service call /smc/mark_disturbance std_srvs/srv/Trigger "{}"
```

This marker is for experiment annotation only. The odometry error must cross the recovery threshold for the controller to enter `RECOVERY`. Keep the test slow, clear and supervised. Stop immediately if the robot behaves unexpectedly:
```bash
ros2 service call /smc/stop std_srvs/srv/Trigger "{}"
```

The ROS stop service is not a replacement for the hardware emergency stop. Detailed safety procedure: [physical validation protocol](docs/REAL_ROBOT_VALIDATION.md).

## 9. Results and analysis

The controller creates files such as `results/figure_eight_YYYYMMDD_HHMMSS.csv`. The CSV contains the trajectory time, continuous experiment time, phase, recovery attempt, path progress, projection distance, tracking errors, SMC variables, measured odometry velocities, commands and disturbance annotations. SMC surfaces are intentionally recorded as NaN during the geometric recovery controller; they are not falsely reported as zero.

Analyze one run:
```bash
python3 src/smc_turtlebot3/analysis/analyze_results.py results/figure_eight_<timestamp>.csv
```

For the detailed report and plots, run:
```bash
python3 src/smc_turtlebot3/analysis/evaluate_experiment.py results/figure_eight_<timestamp>.csv
```

The first tool writes a compact JSON metrics file beside the CSV. The detailed evaluator writes a metrics folder with trajectory, error, sliding-surface and velocity plots; it preserves recovery time on the continuous experiment clock and accepts intentionally undefined SMC surfaces during geometric recovery. Preserve raw CSVs and do not overwrite trial data.

A successful recovery trial must show all of the following:
- a measurable deviation from the reference;
- a `TRACKING -> RECOVERY` transition;
- a projection on the correct nearby path branch;
- a `RECOVERY -> TRACKING` transition;
- resumed forward progress;
- completion of the remaining single-pass path;
- a final stop within the configured position and heading tolerances.

A disturbance marker, a plot, or a successful ROS service call alone does not satisfy these criteria.

## Media

Demonstration videos, real-robot photographs, RViz screenshots and analytical plots belong in [`media/`](media/README.md). The media index distinguishes the currently available GitHub-hosted attachments from files that still need to be uploaded into the repository. See the [video guidelines](media/videos/README.md), [screenshot guidelines](media/screenshots/README.md) and [plot guidelines](media/plots/README.md). Only describe a physical disturbance-recovery run as successful when its video and CSV satisfy the acceptance criteria above.

For the documentation index and current repository/validation status, see [`docs/README.md`](docs/README.md) and [`docs/PROJECT_STATUS.md`](docs/PROJECT_STATUS.md).

## 10. Scientific limitations

- The path geometry and velocity profiles are reconstructed approximations because the paper does not provide waypoint arrays.
- The TurtleBot3 Twist interface requires a documented acceleration-to-velocity adapter; this is not direct torque control.
- The Gazebo disturbance is a project extension, not a reproduction of a specific paper experiment.
- A manual physical push is unmeasured unless an external force sensor or calibrated fixture is added.
- The robot mass and inertia are provisional estimates.
- Do not claim robustness or physical recovery beyond the trials actually completed and analyzed.

See [scientific method](docs/SCIENTIFIC_METHOD.md) and [implementation notes](docs/SMC_IMPLEMENTATION_NOTES.md).
