# Target position of every foot at one instant of a step.
#
# positions holds one (x, y, z) triplet per leg, in millimetres, in the order of the `legs` parameter:
#   [leg0_x, leg0_y, leg0_z, leg1_x, leg1_y, leg1_z, ...]   size = n_legs * 3
# Each triplet is relative to that leg's origin (`leg.<name>.origin_mm`), with the axes of the body frame
# (x forward, y left, z up).
float32[] positions

# Time of this point, measured from the start of the step (same meaning as in trajectory_msgs).
builtin_interfaces/Duration time_from_start
