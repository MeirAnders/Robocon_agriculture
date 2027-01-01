# Advice only. Never execute stale, simulated or invalid data.
# Time is the estimated scan midpoint. Frame = scan frame, x forward and y left.
std_msgs/Header header
bool simulated
bool valid
string reason
uint32 track_id
# LEFT or RIGHT means turn only. FORWARD means aligned. HOLD means close enough.
# STOP on loss, unconfirmed detection, invalid calibration or bad timing.
string direction
float32 bearing_deg
float32 range_m
float32 x_m
float32 y_m
# Desired stand-off from the visible surface, not from the cup centre.
float32 standoff_m
float32 range_error_m
# Remaining translation along the aligned ray. Zero unless FORWARD.
float32 move_m
float32 score
float32 black_fraction
uint32 lidar_hits
# Absolute discrepancy between the measured camera Z and transformed laser Z.
float32 depth_error_m
float32 scan_rgb_ms
float32 rgb_depth_ms
