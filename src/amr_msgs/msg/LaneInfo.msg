# Lanes in one camera image. header.stamp is the image capture time.
std_msgs/Header header
bool valid                  # false means lanes is empty
float64 lookahead_m         # forward distance where the lanes were measured
LaneEstimate[] lanes        # ordered left to right
string reason               # why the result is invalid
