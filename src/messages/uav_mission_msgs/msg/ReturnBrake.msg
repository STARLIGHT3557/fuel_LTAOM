# Fallback for this executing return spline, in ROS time. The executor can
# continue streaming it even while the planner is busy finding a detour.
TaskContext context
uint64 trajectory_id
time start
float64 duration
