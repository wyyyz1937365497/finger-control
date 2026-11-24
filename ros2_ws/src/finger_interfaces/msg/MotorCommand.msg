# Joint-space command for J1..J4.
std_msgs/Header header
# "position" or "velocity".
string mode
float64[4] value
# Radians (position) or radians/second (velocity) cap.
float64 limit
