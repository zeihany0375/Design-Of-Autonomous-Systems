# How free one lane is ahead of the robot.
uint8 UNKNOWN=0
uint8 CLEAR=1
uint8 BLOCKED=2

int32 lane                  # 0 is the rightmost lane
uint8 state
float64 occupied_probability  # Bayes estimate over several scans
bool clearance_valid
float64 clearance_m         # front edge to the nearest obstacle in this lane, NaN if none
float64 clear_distance_m    # distance ahead that was actually observed to be free
