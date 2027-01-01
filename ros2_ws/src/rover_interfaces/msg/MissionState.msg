# State snapshot for observers, never authority to execute.
# Source ROS time at state snapshot. Zero stamp is unknown.
std_msgs/Header header
string run_id
uint64 clock_epoch
uint64 revision
string task_id
string mission
string step
string control_mode
string selected_target
string[] held_resources
bool stopped_observed
bool arrival_verified
string arrival_evidence_id
string blocking_reason
