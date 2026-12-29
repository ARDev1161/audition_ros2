# Explicit presence flags; a missing pose, bearing or covariance is not zero.
uint8 OBSERVER=0
uint8 BEARING=1
uint8 SOURCE=2
uint8 kind
bool available
std_msgs/Header header
string provider_id
string method
geometry_msgs/Point position_or_direction
geometry_msgs/Point bearing_origin
geometry_msgs/Quaternion orientation
bool covariance_known
float64[9] covariance
string zone_id
string zone_status
