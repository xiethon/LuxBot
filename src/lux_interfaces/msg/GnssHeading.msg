# Dual-antenna RTK heading solution in local ENU frame (0 = +East/+X, CCW positive)
std_msgs/Header header

uint8 MODE_LOST=0
uint8 MODE_SINGLE=1
uint8 MODE_FIXED=4
uint8 MODE_FLOAT=5

uint8 rtk_mode             # Current RTK fix mode
bool heading_valid         # True when dual-antenna baseline & fix are valid
float64 heading_enu_rad    # Heading angle in ENU frame (rad)
float64 heading_std_rad    # Estimated heading standard deviation (rad)
float64 baseline_m         # Measured antenna baseline length (m)
