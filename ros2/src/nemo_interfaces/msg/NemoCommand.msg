# Command for one Nemo, real or simulated. Published on /nemoN/cmd at 10 to 20 Hz.
# No command for 0.5 s -> the robot sets thrust to 0. Body orientation is not commanded:
# it is fixed, motor 1 towards the top of the pool (yaw = 0 in map), held by the heading PID.
# The robot is holonomic: it moves in any direction without turning.

std_msgs/Header header   # stamp = when the command was issued, frame_id = "map"
float32 direction        # direction of travel, rad, map frame, counterclockwise, 0 = +x
float32 thrust           # 0.0 = no thrust, 1.0 = full thrust (clipped to [0, 1])
