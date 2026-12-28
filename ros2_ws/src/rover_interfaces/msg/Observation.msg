# Source ROS time at acquisition. Preserve the original image or metric frame.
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
# Strictly positive from acquisition. Zero means invalid.
builtin_interfaces/Duration ttl
# Bounds are unknown unless the corresponding flag is true.
bool clock_uncertainty_known
builtin_interfaces/Duration clock_uncertainty
bool pair_skew_known
builtin_interfaces/Duration pair_skew
uint8 INVALID=0
uint8 IMAGE_ONLY=1
uint8 METRIC_POSITION=2
uint8 METRIC_POSE=3
uint8 quality
# IMAGE_ONLY requires a class and an axis-aligned full-resolution pixel box.
# Origin top left, x right, y down. No pose is needed.
string class_id
float64 center_x_px
float64 center_y_px
float64 width_px
float64 height_px
# Empty for INVALID and IMAGE_ONLY, exactly one for METRIC_POSITION or METRIC_POSE.
geometry_msgs/PoseWithCovariance[<=1] estimate
float32 detection_score
string reason
