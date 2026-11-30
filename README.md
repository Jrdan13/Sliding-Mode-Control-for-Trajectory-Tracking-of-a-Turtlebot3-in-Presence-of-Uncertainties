# Sliding Mode Control for TurtleBot3 Trajectory Tracking

Research implementation of a sliding-mode trajectory-tracking controller for a differential-drive TurtleBot3, with Gazebo simulation and robustness experiments.

## Project goals

The implementation will be developed from scratch and validated incrementally.

1. Reproduce the mathematical controller described in the reference paper.
2. Adapt the controller interface and robot model to the TurtleBot3 Burger.
3. Start the robot near, but not on, the reference trajectory and verify autonomous convergence.
4. Apply a controlled external disturbance in Gazebo, observe the tracking deviation, and measure recovery.
5. Evaluate robustness under selected model uncertainties.
6. Save experiment data and generate reproducible plots and metrics.

## Target environment

The initial target is Ubuntu 22.04, ROS 2 Humble, TurtleBot3 Burger, and Gazebo Classic 11. The installed versions and packages must be verified before environment-specific launch files are finalized.

## Planned repository layout

```text
.
├── docs/                 # Methodology, equations, setup and experiment notes
├── src/                  # ROS 2 packages
├── config/               # Controller and robot parameters
├── launch/               # Simulation and experiment launch files
├── worlds/               # Gazebo worlds
├── scripts/              # Experiment and analysis utilities
├── results/              # Generated plots, CSV files and run metadata
└── README.md
```

## Experimental protocol

### A. Initial-condition convergence

The reference trajectory is generated independently of the robot's initial pose. The robot is spawned at a configurable nearby offset. The controller must drive the tracking errors toward zero and then continue tracking.

### B. Disturbance rejection

After nominal tracking has been established, a time-bounded external disturbance is applied to the simulated robot. The experiment records the reference pose, odometry, tracking errors, control commands, disturbance interval and recovery time.

### C. Model uncertainty

Selected physical/model parameters are varied in a controlled and documented manner. Results are compared against the nominal run.

## Scientific integrity

The mathematical implementation will be traced to the reference paper, with equation numbers documented in the source and methodology notes. Any adaptation required by the TurtleBot3 velocity-command interface will be explicitly identified rather than presented as an equation from the paper.

No experimental result will be described as validated until the corresponding simulation has actually been run and its data inspected.

## Status

Project initialized. Environment verification and scientific-method implementation are the next steps.
