# Read-only audit. Do not accept this topic as a command.
# Source ROS time at decision evaluation. Zero stamp is unknown.
std_msgs/Header header
string run_id
uint64 clock_epoch
uint64 permit_generation
uint64 decision_sequence
string task_id
string selected_source
uint64 source_sequence
string[] evidence_ids
uint8 BLOCKED=0
uint8 HELD=1
uint8 ELIGIBLE=2
uint8 state
string[] reasons
# Nonnegative bounds at evaluation. Unknown ages cannot establish freshness.
bool source_age_known
builtin_interfaces/Duration source_age_upper
bool coverage_age_known
builtin_interfaces/Duration coverage_age_upper
bool feedback_confirmed
