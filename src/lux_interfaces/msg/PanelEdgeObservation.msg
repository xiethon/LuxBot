# Structured vision observation of PV panel edges, gaps, and drop-offs (base_footprint frame)
std_msgs/Header header

bool left_edge_valid
float32 left_edge_dist_m          # Distance from base center to left aluminum frame (m)
bool right_edge_valid
float32 right_edge_dist_m         # Distance from base center to right aluminum frame (m)
float32 edge_yaw_err_rad          # Yaw error relative to panel frame line (rad)

bool front_dropoff_detected
float32 front_dropoff_dist_m      # Distance from robot front to array cliff edge (m)

bool gap_detected
float32 gap_dist_m                # Distance to next inter-panel gap (m)
float32 gap_width_m               # Estimated gap width (m)

float32 vision_health_score       # 0.0~1.0 overall visual confidence
uint8 DEGRADED_NONE=0
uint8 DEGRADED_GLARE=1
uint8 DEGRADED_DUST_OR_BLUR=2
uint8 DEGRADED_DARK=3
uint8 degraded_reason
