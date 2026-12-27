# Independent estimate; never replaces VehiclePoseInput or its freshness semantics.
std_msgs/Header header
string source_id
uint64 sequence
string session_id
uint64 target_version
string map_id
string mode
string motion_start
string input_source
string reason
bool valid
bool qualified
float64 raw_remaining
float64 estimated_remaining
float64 feedback_speed
float64 uncertainty_m
float64 clock_uncertainty_s
float64 source_age_s
string qualification_id
# waiting: original dynamic ROI; tracking: qualified compensation; fault: latched.
string stage
float64 anchor_age_s
float64 window_displacement_m
float64 stopped_displacement_m
float64 timing_error_s
string map_time_basis
string wheel_time_basis
