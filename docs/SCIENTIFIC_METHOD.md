# Scientific method and experimental protocol

## Purpose

This project implements and evaluates a sliding-mode trajectory-tracking controller on a simulated differential-drive TurtleBot3. The implementation is to be developed from the reference publication, then adapted only where required by the robot model and ROS/Gazebo interfaces.

## Separation of reference and implementation

The publication's equations, assumptions, parameter definitions, and experimental settings must be transcribed from the paper itself and cited by equation, section, or figure number in the implementation notes. TurtleBot3-specific adaptations must be labelled as adaptations. Do not silently substitute a different controller.

Before coding the control law, create an equation-to-code traceability table containing:
- publication equation/section;
- mathematical expression and variable definitions;
- assumptions and required signals;
- corresponding source file/function;
- any TurtleBot3-specific adaptation and its justification.

## Experiment 1: initial-condition convergence

The reference trajectory generator and robot initial pose are independent.

The robot must spawn at a configurable pose close to, but not equal to, the initial reference pose. The initial tracking error must be nonzero and recorded. The controller starts without teleporting the robot onto the reference path. Success is assessed from the measured tracking errors and trajectory plots, not visual impression alone.

Record:
- reference pose and velocity;
- robot odometry pose and velocity;
- longitudinal, lateral, and heading tracking errors (as defined by the paper);
- controller surfaces and commands, where applicable;
- convergence time and steady-state error metrics.

## Experiment 2: external disturbance rejection

First allow nominal tracking to become established. Then apply a documented, time-bounded physical disturbance through the simulator. Do not simulate a disturbance by directly editing the robot pose or by changing the reference trajectory.

Record the disturbance start/end time, force direction and magnitude, robot deviation, peak tracking error, recovery time, and residual tracking error. Verify that the robot deviates and subsequently returns toward the reference trajectory under closed-loop control.

The exact Gazebo Classic mechanism for applying force will be selected after verifying the installed Gazebo and ROS integration versions.

## Experiment 3: model uncertainty

Vary selected model parameters or simulated conditions one at a time and document the nominal and perturbed values. Compare tracking error, control effort, and recovery behavior. Do not claim robustness beyond the tested uncertainty range.

## Reproducibility

Every run should save its configuration, random seed (if used), software versions, ROS bag or raw CSV data, and generated plots. Results are not considered validated until the simulation has actually run and the recorded data have been inspected.
