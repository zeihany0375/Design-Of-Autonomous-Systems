# Robot position on the track after camera correction.
# Track frame: x along the course from the start, y left, y = 0 at the centre of the rightmost lane.
std_msgs/Header header      # stamp of the newest odometry used
bool valid
float64 x_m
float64 y_m
float64 heading_rad
float64 speed_mps
float64 yaw_rate_radps
float64[9] covariance       # x, y, heading, row by row
int32 lane                  # most likely lane, 0 is the rightmost
float64[] lane_probability  # one value per lane
float64 distance_since_camera_m  # driven since the last accepted camera correction
uint32 camera_updates
uint32 camera_rejections
string reason
