# Project media

This directory stores visual evidence and demonstration material for the TurtleBot3 SMC project.

## Structure

- [videos/](videos/README.md) — simulation and physical-robot demonstration videos.
- [screenshots/](screenshots/README.md) — Gazebo, RViz2, dashboard and real-robot photographs.
- [plots/](plots/README.md) — analytical plots exported from experiment CSV files.


Only label a recording as a successful disturbance-recovery demonstration when the video and corresponding CSV show the deviation, RECOVERY transition, reacquisition, resumed tracking and final stop.

Keep original experiment CSV files in the experiment results archive; use `plots/` for exported figures. Avoid committing ROS bags or generated build folders here.
