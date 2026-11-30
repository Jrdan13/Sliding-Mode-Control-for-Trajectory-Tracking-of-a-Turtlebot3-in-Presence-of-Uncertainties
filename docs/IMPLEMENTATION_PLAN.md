# Implementation plan

## Phase 0 — Environment audit
- Confirm Ubuntu release and ROS 2 distribution.
- Confirm Gazebo Classic version and ROS-Gazebo integration packages.
- Confirm TurtleBot3 model selection and simulation packages.
- Record exact versions in the repository.

## Phase 1 — Mathematical reconstruction
- Extract the exact model and controller equations from the reference paper.
- Define frames, signs, units, state variables, and assumptions.
- Build an equation-to-code traceability table.
- Validate the controller equations independently before ROS integration.

## Phase 2 — ROS 2 simulation baseline
- Create a colcon workspace and ROS 2 package structure.
- Launch TurtleBot3 Burger in Gazebo Classic.
- Verify odometry, TF, and velocity command topics.
- Verify safe velocity limits and simulation time handling.

## Phase 3 — Controller integration
- Implement reference generation.
- Implement tracking-error calculation.
- Implement the paper's sliding-mode controller.
- Implement and document the command-interface adaptation.
- Add logging and parameter configuration.

## Phase 4 — Experiments
- Initial offset convergence.
- External physical disturbance and recovery.
- Model uncertainty tests.

## Phase 5 — Analysis and publication-quality results
- Plot reference and actual trajectories.
- Plot tracking errors and sliding surfaces.
- Plot control commands and disturbance interval.
- Compute RMS, peak error, convergence and recovery times.
- Document limitations and reproducibility instructions.
