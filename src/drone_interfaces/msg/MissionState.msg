std_msgs/Header header

# Mission phases
uint8 INITIALIZATION=0
uint8 SYSTEM_CHECK=1
uint8 READY=2
uint8 ARMING=3
uint8 TAKEOFF=4
uint8 MISSION_ACTIVE=5
uint8 MISSION_TERMINATION=6
uint8 RECOVERY_DECISION=7
uint8 RETURN=8
uint8 ALTERNATE_LANDING=9
uint8 LANDING=10
uint8 COMPLETE=11

# Current mission state
uint8 phase

# Incremented whenever the state changes
uint64 state_revision

# Mission identification (empty until a mission is configured)
string mission_id

# Whether the actual mission is running
bool mission_active

# Human-readable information
string status_text
string transition_reason