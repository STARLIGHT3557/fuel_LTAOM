# Vendored FUEL

Source: https://github.com/HKUST-Aerial-Robotics/FUEL
Revision: `662dd23c7b52b258d3c4a0155ff6632118e8984f`.

The planning packages live directly in the catkin workspace under `src/fuel`.
This branch removes the upstream simulator, sample environments, media and
standalone demo launches. `UPSTREAM_MANIFEST.txt` preserves the original import
paths, modes and blob IDs; it is not a manifest of files retained in this branch.
The GPL-3.0 license and licenses of retained third-party code are preserved.

Local adaptations:

- ROS Noetic NLopt discovery, C++14 and generated-message build dependencies.
- MID360 spherical field of view, full mounting rotation and translated ray origin.
- Shared mounting parameters derived from the onboard Faster-LIO configuration.
- Configurable world frame for trajectories, task status, maps and visualization.
- Frontier detection ignores unknown neighbors outside the mission box and
  checks voxel indices before address conversion.
- Empty cube/sphere marker lists send DELETE only.
- Tasks start, stop and return from `mission_manager` on `/fuel/mission_command`;
  the task context is copied onto trajectories for the bridge and controller.
- Automatic startup motion is removed; stop cancels streaming.
- Return-home planning is added: A* rolling segments and a terminal B-spline
  that ends exactly at home, plus `GOAL_REACHED` and execution status reports.
- Safety handling follows upstream: no post-optimization exploration checks,
  upstream `checkTrajCollision` replanning and upstream `traj_server` replan
  truncation; no handover acknowledgement or braking.
- `traj_server` does not publish states before a trajectory's start time.
- Optional horizontal camera view crop (`view_crop/*`, azimuth relative to
  the heading) in `PerceptionUtils::insideFOV`, matching the map input that
  `fuel_bridge` crops during exploration.
- Per-replan console output (trajectory timing, kinodynamic search, optimizer
  iterations, yaw) is `ROS_DEBUG`. Planning failures no longer print at the
  100 Hz FSM rate; their concrete reason is sent in `PlannerStatus.detail`.
  An empty viewpoint set returns `FAIL` instead of continuing with an
  uninitialized goal.
- Unused demo executables remain excluded from the build; the linked LKH TSP
  solver library is retained.
- Removed the unused swarmtal_msgs dependency from poly_traj.

Further algorithm edits belong here. Run `bash compile_fuel.sh` from the root;
no build-time download or patch application is required.
