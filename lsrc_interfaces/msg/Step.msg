# One step: the foot positions between two instants where every foot is on the ground.
# The foot trajectory generator produces steps and the kinematic translator turns them into joint
# trajectories.
std_msgs/Header header

# Ordered points of the step.
StepPoint[] points

# True for steps that do not move the robot (standby, transitions, emotes).
bool no_movement

# If true, the kinematic translator rotates the body by body_rpy_offset (x = roll, y = pitch, z = yaw, rad)
# around the body origin while keeping the feet in place.
bool change_body_rpy
geometry_msgs/Vector3 body_rpy_offset

# Requested body height (mm, informative).
float32 body_height
