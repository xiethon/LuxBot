# Hardware-independent safety controller status (published by MCU or sim_safety_mcu_node)
std_msgs/Header header

bool estop_active          # True when any safety interlock is active
bool drop_fl_triggered     # Front-left drop sensor overhanging edge
bool drop_fr_triggered     # Front-right drop sensor overhanging edge
bool drop_rl_triggered     # Rear-left drop sensor overhanging edge
bool drop_rr_triggered     # Rear-right drop sensor overhanging edge
bool front_blocked         # Forward motion locked (FL or FR triggered)
bool rear_blocked          # Reverse motion locked (RL or RR triggered)
bool tilt_overlimit        # Pitch or roll exceeded safe threshold
bool watchdog_timeout      # Upper-level velocity command heartbeat timed out

float32 drop_fl_m          # Front-left 2D ToF minimum range (m)
float32 drop_fr_m          # Front-right 2D ToF minimum range (m)
float32 drop_rl_m          # Rear-left 2D ToF minimum range (m)
float32 drop_rr_m          # Rear-right 2D ToF minimum range (m)
float32 min_drop_range_m   # Minimum reading across all 4 drop sensors (m)
float32 max_drop_range_m   # Maximum reading across all 4 drop sensors (m)
float32 pitch_deg          # Current chassis pitch (deg)
float32 roll_deg           # Current chassis roll (deg)

string reason              # Human-readable reason ("OK", "FRONT_DROPOFF", "REAR_DROPOFF", "TILT", etc.)
