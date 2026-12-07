std_msgs/Header header
string inspection_id
string camera_id
string rack_id

uint8 RACK_EMPTY=0
uint8 FULL_SINGLE=1
uint8 PARTIAL_SINGLE=2
uint8 FULL_MIXED=3
uint8 PARTIAL_MIXED=4
uint8 RACK_UNKNOWN=5
uint8 rack_class_id
string rack_class

uint8 SLOT_EMPTY=0
uint8 SLOT_RED=1
uint8 SLOT_BLUE=2
uint8 SLOT_UNKNOWN=3
uint8[12] slot_states
string slot_numbering

geometry_msgs/Pose rack_pose
bool pose_valid
bool yaw_valid
float32 yaw_deg
float32 yaw_rad
uint16 yaw_period_deg

uint8 red_count
uint8 blue_count
uint8 total_count
uint8 empty_count
uint8 unknown_count
uint8 capacity
string fill_state
string color_state
float32 fill_ratio
bool fill_ratio_valid
string result
string reason
