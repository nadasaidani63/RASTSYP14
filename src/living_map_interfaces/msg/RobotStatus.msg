string robot_id
string state
geometry_msgs/PoseStamped pose
builtin_interfaces/Time heartbeat
string detail
# Remaining battery charge in percent; negative when unknown.
float32 battery_percent
# True only after arrival at the robot's entrance/home pose.
bool at_entrance
# True when the post-mission return could not be completed.
bool return_failed
