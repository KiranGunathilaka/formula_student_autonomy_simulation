# Motion of the car between two lidar scans, from scan-to-map matching
# (falcon_localization/lidar_odometry_node.py), for the ESKF.
#
# header.stamp is the time of this scan; header.frame_id is base_footprint.
# delta is the motion from the previous scan to this one: its position is in the
# base_footprint frame at the previous scan, its orientation the rotation between them.
# information is the 6x6 information matrix (inverse covariance) of delta, row-major,
# order [tx ty tz rx ry rz]; t is in the previous scan's frame and r in this scan's frame.
# It can be singular: a flat empty lot measures tz, rx, ry only.

std_msgs/Header header
builtin_interfaces/Time prev_stamp
bool valid
geometry_msgs/Pose delta
float64[36] information
float64[6] eigenvalues          # of the information with rotation scaled by rot_length (1/m^2)
float64 rot_length              # m per rad used for the eigenvalues
float64[36] information_near    # the same from points closer than near_range only
float64[36] information_far     # and from points beyond it
float64 near_range              # m
uint32 points_in                # points in the scan
uint32 points_used              # after cropping, thinning and the repeat-sighting rule
uint32 points_dropped_dynamic   # dropped by the repeat-sighting rule
float64 fitness                 # mean squared residual of the match (m^2)
float64 time_ms                 # processing time of this scan
string status                   # ok | first | failed | no_guess
