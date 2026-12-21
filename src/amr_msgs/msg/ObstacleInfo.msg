# Corridor straight ahead of the robot. header.stamp is the scan time.
uint8 UNKNOWN=0
uint8 CLEAR=1
uint8 BLOCKED=2

std_msgs/Header header
uint8 corridor_state        # confirmed over several scans
uint8 instantaneous_state   # this scan alone
bool distance_valid
float64 nearest_clearance_m # front edge to the nearest confirmed return, NaN if none
bool uncertain_valid        # a weak return that is not confirmed yet
float64 uncertain_clearance_m
bool footprint_overlap
float64 unknown_gap_rad
string reason
