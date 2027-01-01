# SI velocity proposal in base_link. Header is source ROS time at generation.
# Never copy SI values directly into the legacy normalized Twist input.
# The receiver validates source and translates the timestamp, never restamps from a heartbeat.
std_msgs/Header header
string run_id
string source_id
uint64 clock_epoch
uint64 permit_generation
uint64 sequence
# Strictly positive from generation. Zero means invalid.
builtin_interfaces/Duration ttl
string task_id
uint8 TELEOP=1
uint8 NAV=2
uint8 ALIGN=3
uint8 source_kind
float64 forward_mps
float64 yaw_rate_radps
