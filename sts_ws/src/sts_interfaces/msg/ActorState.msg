uint8 CLASS_UNKNOWN=0
uint8 CLASS_VEHICLE=1
uint8 CLASS_CYCLIST=2
uint8 CLASS_PEDESTRIAN=3

uint32 track_id
uint8 classification
geometry_msgs/Point position
float64 yaw_rad
geometry_msgs/Vector3 velocity
geometry_msgs/Vector3 size
bool yaw_valid
bool velocity_valid
bool size_valid
