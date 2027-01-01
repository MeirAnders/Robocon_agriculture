# Single vine perception and physical state description (ROBOCON 长乐未秧)
# 5 vines per team hanging on the 800mm crossbar, fixed at bottom with 70-110N Velcro.

uint8 STATUS_UNKNOWN = 0
uint8 STATUS_HANGING = 1      # Naturally hanging on crossbar
uint8 STATUS_DROPPED = 2      # Fallen on ground (allowed to pick up per Rule 4.3.3)
uint8 STATUS_CARRIED = 3      # Detached and held/wound inside robot
uint8 STATUS_DEPOSITED = 4    # Fully placed inside team deposit box
uint8 STATUS_SKIPPED = 5      # Unrecoverable or already cleared before retry

uint8 vine_id                 # 1..5 along team planting bar
uint8 status
float32 confidence            # Vision detection confidence [0.0, 1.0]
geometry_msgs/PoseStamped stem_pose      # Target 5mm PVC main stem grasp pose
geometry_msgs/Point velcro_root_position # Estimated ground Velcro root position (m)
bool stem_intact              # False if main PVC stem is torn (Rule 2.6.3 / 4.6.1)
