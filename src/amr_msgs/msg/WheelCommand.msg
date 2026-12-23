# Command for the ESP32 wheel-speed loops.
std_msgs/Header header
float64 left_radps          # positive drives forward
float64 right_radps
float64 left_feedforward_v  # expected motor voltage. 0 in speed_loop mode
float64 right_feedforward_v
