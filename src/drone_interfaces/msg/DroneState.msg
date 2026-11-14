std_msgs/Header header

# Flight status
string flight_mode
bool armed
bool connected

# Attitude
geometry_msgs/Quaternion orientation

# Battery
float32 battery_remaining_pct
float32 battery_voltage_v
float32 battery_current_a

# Local flight kinematics
float32 local_altitude_m
float32 horizontal_speed_mps
float32 vertical_speed_mps

# Arming checks
uint8 ARMING_CHECKS_UNKNOWN=0
uint8 ARMING_CHECKS_OK=1
uint8 ARMING_CHECKS_FAILED=2

uint8 arming_checks_status
string prearm_message