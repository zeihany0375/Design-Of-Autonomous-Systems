# Path the controller follows, in the track frame.
# y moves smoothly from y_from_m to y_to_m between x_start_m and x_start_m + length_m.
# length_m = 0 means a straight line at y_to_m.
std_msgs/Header header
float64 x_start_m
float64 length_m
float64 y_from_m
float64 y_to_m
float64 speed_mps           # requested speed. 0 means stop
float64 x_stop_m            # come to rest here
