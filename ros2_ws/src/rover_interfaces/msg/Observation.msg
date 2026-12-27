# Capture time and estimated pose in header.frame_id at capture, never time of receipt.
# A proposal only. Consumers need the current run, role, calibration and health.
std_msgs/Header header
string run_id
string sensor_id
uint64 clock_epoch
uint64 sequence
string observation_id
string calibration_id
string model_id
string role
string track_id
builtin_interfaces/Duration ttl
uint32 clock_uncertainty_ns
uint32 pair_skew_ns
uint8 INVALID=0
uint8 IMAGE_ONLY=1
uint8 METRIC_POSITION=2
uint8 METRIC_POSE=3
uint8 quality
geometry_msgs/PoseWithCovariance estimate
float32 detection_score
string reason
