# Hardware safety, electronic fence, and opponent anti-collision status
std_msgs/Header header

bool estop_pressed            # Physical/software E-Stop active (Rule 3.6 / 5.1)
bool match_stop_signal        # Referee end-of-match stop signal (Rule 4.3.10)
bool battery_ok               # Battery voltage <= 48V and within operating range (Rule 3.5)
bool pneumatic_ok             # Pressure <= 600kPa (Rule 3.5)
bool fence_violation_risk     # Approaching divider fence or opponent zone (Rule 2.1.4 / 4.6.1)
bool opponent_collision_risk  # Opponent detected within yield distance in yellow public zone (Rule 4.3.9)
float32 opponent_distance_m   # Nearest opponent distance in meters (<0 if not observed)
string diagnostic_message
