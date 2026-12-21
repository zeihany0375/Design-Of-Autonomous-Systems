# One lane seen by the camera, in the body frame (+x forward, +y left).
float64 left_y_m            # left tape at the look-ahead distance
float64 right_y_m           # right tape at the look-ahead distance
float64 center_y_m          # lane centre at the look-ahead distance, positive left
float64 heading_error_rad   # lane direction relative to the robot, positive counterclockwise
bool left_observed
bool right_observed
