# One tag as seen in a single image.
std_msgs/Header header
int32 id
# TL, TR, BR, BL in pixels, same order OpenCV returns.
float64[8] corners_px
