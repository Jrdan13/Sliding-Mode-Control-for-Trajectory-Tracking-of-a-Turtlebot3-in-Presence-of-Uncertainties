# Repository status

**Last checked:** 8 December 2026  
**Default branch:** `main`

This file records what is visible in the public GitHub repository. It is not a substitute for a fresh ROS build or a robot experiment.

## Branches and pull requests

- `main` is the current documentation and integration baseline.
- `feature/smc-disturbance-recovery` is behind `main` and contains no commits that are not already in `main`. Do not use it as the default checkout target.
- Pull request [#3 — Add live red moving reference point for SMC tracking](https://github.com/Jrdan13/Sliding-Mode-Control-for-Trajectory-Tracking-of-a-Turtlebot3-in-Presence-of-Uncertainties/pull/3) remains open and is currently reported as not mergeable. It adds the `/smc/follow_point` marker and RViz display, but its description says a ROS 2 build and Gazebo/RViz runtime validation are still required.
- The PR's two automated Python workflows completed successfully. These checks do not replace a ROS 2 colcon build or Gazebo/RViz runtime test.
- The feature has not been merged into `main`.

Do not merge or describe the red moving point as runtime-validated until the branch is reconciled with `main` and the ROS 2/Gazebo/RViz checks have been completed.

## Media inventory

- The root README embeds a Gazebo demonstration video and a photograph of nominal physical figure-eight tracking.
- Both are GitHub user-attachment URLs.
- The simulation release page contains those links in its description, but the release has **zero downloadable release assets**.
- The repository's `media/videos/`, `media/screenshots/` and `media/plots/` folders currently contain README guidance only. The attachments are not yet organized as files inside those folders.

See [media organization](../media/README.md) for the proposed directory structure and the evidence currently available.

## Validation status

- The repository contains ROS 2 package source, launch files, configuration, RViz configuration, analysis scripts and unit tests.
- A fresh build and test run against the current `main` commit has not been verified from this documentation review.
- Gazebo disturbance acceptance must be distinguished from a measured change in robot motion.
- A physical disturbance-recovery claim requires the actual deviation, `TRACKING -> RECOVERY`, reacquisition, `RECOVERY -> TRACKING`, continued path progress and final stop to be visible in the video and supported by the matching CSV.

## Next actions

1. Build and run the automated tests from `main` on a ROS 2 Humble machine.
2. Validate the red moving reference-point branch in Gazebo and RViz; then update or merge PR #3 only after successful checks.
3. Upload the original media files into the matching `media/` subfolders, or attach large videos to a release and link them from the media index.
4. Keep each experiment's original CSV and configuration/commit metadata with its analysis plots.
