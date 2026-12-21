# Occupancy of every lane. header.stamp is the scan time.
std_msgs/Header header
bool valid                  # false when the scan or the robot position is unusable
LaneStatus[] lanes          # index equals the lane number, right to left
string reason
