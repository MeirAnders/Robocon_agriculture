# Real-time match telemetry published by FSM lifecycle callbacks
std_msgs/Header header

string team_color             # "red" or "blue"
string current_phase          # e.g., "BOOT_AND_LAUNCH", "HARVEST_CYCLE", "DEPOSIT_AND_RETURN"
string current_state          # Active YASMIN state name
float32 match_elapsed_sec     # Elapsed time since referee start command (max 300.0s)
float32 match_remaining_sec   # Remaining time in 5-minute match

bool left_start_zone          # +5 pts (Rule 4.5.1)
uint8 detached_count          # +5 pts/vine (max 5)
uint8 wound_count             # +8 pts/vine (max 5)
uint8 deposited_count         # +7 pts/vine (max 5)
uint8 carrying_count          # Currently wound inside robot waiting for deposit
bool returned_start_zone      # +5 pts (Rule 4.5.1)
uint16 estimated_score_a      # Estimated on-field Score A (max 110)

bool retry_mode               # True if restarted after referee-approved retry (Rule 4.4)
uint8[] completed_vine_ids    # Vine IDs already deposited (preserved across retries)
