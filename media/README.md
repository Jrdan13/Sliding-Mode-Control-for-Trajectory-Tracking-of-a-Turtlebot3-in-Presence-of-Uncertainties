# Project media

This directory stores visual evidence and demonstration material for the TurtleBot3 SMC project.

## Available demonstrations

These two GitHub-hosted attachments are currently embedded in the project README and the simulation release:

| Evidence | What it shows | Link |
|---|---|---|
| Gazebo simulation video | TurtleBot3 simulation demonstration | [Watch video](https://github.com/user-attachments/assets/fa02d80a-7546-406f-a040-41f84cc2f1f9) |
| Physical robot photograph | Figure-eight tracking without an intentionally applied disturbance | [View image](https://github.com/user-attachments/assets/55b55e84-b231-40a9-aebc-59fd32354665) |

**Important:** these are GitHub attachment URLs, not files stored under this repository's `media/` directory. The current `media/videos/`, `media/screenshots/` and `media/plots/` folders contain documentation placeholders only. The simulation release also has no downloadable binary assets.

## Repository structure

- [videos/](videos/README.md) — Gazebo and physical-robot recordings.
- [screenshots/](screenshots/README.md) — robot setup, Gazebo, RViz2 and dashboard images.
- [plots/](plots/README.md) — figures exported from experiment CSV files.

Recommended final organization:

```text
media/
├── videos/
│   ├── gazebo/
│   ├── real_robot/
│   └── disturbance_recovery/
├── screenshots/
│   ├── robot_setup/
│   ├── gazebo/
│   ├── rviz/
│   └── dashboard/
└── plots/
    ├── trajectories/
    ├── tracking_errors/
    ├── sliding_surfaces/
    └── control_inputs/
```

Only label a recording as a successful disturbance-recovery demonstration when the video and corresponding CSV show the deviation, `TRACKING -> RECOVERY` transition, reacquisition, resumed tracking and final stop.

Keep raw experiment CSV files in a separate results archive and use `plots/` for exported figures. Avoid committing ROS bags, generated build folders, or temporary files here. For large videos, use Git LFS or attach them to a GitHub Release.
