# Repository status

**Last checked:** 8 December 2026  
**Default branch:** `main`  
**Integrated revision:** live red follow-point marker and unified Gazebo disturbance launch.

## Branches and pull requests

- `main` is the integration branch and contains the current ROS 2 package, documentation and RViz configuration.
- The red moving reference marker is now integrated on `main`: the controller publishes `/smc/follow_point`, and the RViz configuration displays it as a red sphere.
- Pull request [#3 — Add live red moving reference point for SMC tracking](https://github.com/Jrdan13/Sliding-Mode-Control-for-Trajectory-Tracking-of-a-Turtlebot3-in-Presence-of-Uncertainties/pull/3) was superseded by the direct integration on `main` and has been closed without merging the stale branch.
- `feature/smc-disturbance-recovery` is not the integration target. Use `main` for current instructions.

## Code and launch corrections

- Both simulation launch entry points now route scheduled disturbances through the controller's Gazebo `/apply_link_wrench` client.
- `controller_only.launch.py` exposes `enable_disturbance` (default: `true`).
- `smc_experiment.launch.py` exposes the same option (default: `false`) and no longer starts a second, incompatible disturbance process.
- The standalone `smc_disturbance` executable has also been aligned with Gazebo's `ApplyLinkWrench` service.
- The ROS package declares the `visualization_msgs` dependency required by the marker publisher.
- The detailed CSV evaluator now tolerates intentionally undefined SMC surfaces during `recovery`/`finalizing` and plots against continuous `experiment_time_s`, while retaining path-clock duration separately.

## Automated validation

- Existing Python checks compile the source and run the ROS-independent controller, trajectory and recovery tests.
- A ROS 2 Humble GitHub Actions workflow has been added to resolve package dependencies, build the workspace with colcon and run package tests.
- A green ROS 2 workflow confirms build/test success in CI; it does not validate Gazebo runtime behavior, RViz rendering on the target machine or physical robot behavior.

## Media inventory

- The root README and simulation release contain GitHub-hosted attachment links for one Gazebo video and one physical TurtleBot3 photograph.
- The public repository tree currently contains only README placeholders under `media/videos/`, `media/screenshots/` and `media/plots/`; no video or image binary is committed inside those folders.
- The simulation release currently has no downloadable binary release assets.

See [media organization](../media/README.md) for the existing attachments and the intended folder structure.

## Validation criteria

A disturbance-recovery result must be supported by a matching video and CSV showing:
1. Measurable deviation after the external disturbance.
2. A `TRACKING -> RECOVERY` transition.
3. Reacquisition and a `RECOVERY -> TRACKING` transition.
4. Continued progress along the remaining reference.
5. Completion and final stop.

Gazebo service acceptance alone is not evidence that the external wrench changed robot motion. On hardware, the disturbance is an unmeasured manual push; `/smc/mark_disturbance` only annotates the CSV and does not trigger recovery by itself.
