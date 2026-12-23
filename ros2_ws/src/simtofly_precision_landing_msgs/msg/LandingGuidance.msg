# header.stamp is the original accepted measurement timestamp, never publish time.
# Consumers MUST ignore target_position/velocity whenever valid is false.
uint8 STATUS_UNINITIALIZED=0
uint8 STATUS_TRACKING=1
uint8 STATUS_OUTLIER_REJECTED=2
uint8 STATUS_PREDICTED=3
uint8 STATUS_LOST=4
uint8 STATUS_DEGRADED=5

std_msgs/Header header
bool valid
uint8 tracking_status
float64 measurement_age_sec
geometry_msgs/Point target_position
geometry_msgs/Vector3 target_velocity
string rejection_reason
string measurement_source
float64 measurement_quality
