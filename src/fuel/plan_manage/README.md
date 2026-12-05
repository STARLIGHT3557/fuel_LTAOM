# Plan management

Trajectory planning libraries and `traj_server` used by the FUEL integration. The executor follows upstream FUEL (out-of-order rejection, replan truncation, endpoint hold), forwards the mission task context, reports each received trajectory as `ACTIVE`, and stops streaming when its task is stopped.

See the [integration README](../../fuel_bridge/README.md) for supported runtime interfaces. Standalone demo launches are removed from this branch.
