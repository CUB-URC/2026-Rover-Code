# Immutable reference in the onboard journal. Use a relative, allow-listed artifact key.
# Source ROS time at evidence event. Zero stamp is unknown.
std_msgs/Header header
string run_id
uint64 clock_epoch
string task_id
string event_id
string[] source_ids
string calibration_set
string profile_id
string kind
string artifact_key
string sha256
bool verified
string reason
