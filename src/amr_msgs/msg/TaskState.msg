uint8 WAITING=0             # not started, or localization not ready
uint8 FOLLOW=1
uint8 CHANGE=2
uint8 HOLD=3                # stopped for safety, resumes by itself
uint8 FINISHED=4

std_msgs/Header header
uint8 state
int32 lane                  # lane being followed
int32 target_lane           # differs from lane during a change
uint32 lane_changes
float64 distance_m
string reason
