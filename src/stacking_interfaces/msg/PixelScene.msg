# Original exposure time and camera frame. Separate source and stack observations.
std_msgs/Header header
uint32 width
uint32 height
bool grid_visible
PixelBlock[] blocks
# UNKNOWN, EMPTY or the visible label. Face identity alone cannot prove stack height.
string top_label
# CONSISTENT, UNSTABLE or UNKNOWN; visual evidence, not measured height.
string stack_check
