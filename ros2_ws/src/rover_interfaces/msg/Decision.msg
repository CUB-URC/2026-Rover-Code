# Read-only audit. Do not accept this topic as a command.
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
uint32 source_age_upper_ms
uint32 coverage_age_upper_ms
bool feedback_confirmed
