# One named quantity per sample. Separate requests, applied reports, estimates and observations.
# Source ROS time at quantity event (request, application report, estimate or measurement). Zero stamp is unknown.
std_msgs/Header header
string run_id
string device_id
string calibration_id
uint64 clock_epoch
uint64 sequence
string quantity
string unit
uint8 UNKNOWN=0
uint8 REQUESTED=1
uint8 APPLIED_REPORT=2
uint8 ESTIMATED=3
uint8 MEASURED=4
uint8 provenance
float64 value
float64 standard_uncertainty
bool valid
string reason
