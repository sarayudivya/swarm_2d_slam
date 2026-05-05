# Per-robot pose/velocity broadcast at ~10 Hz on /swarm/state
std_msgs/Header header
string                    robot_id
string                    session_id
geometry_msgs/PoseStamped pose          # in robot's own map frame
string                    map_frame     # e.g. ugv_01/map

# Advertised location of this robot's local map origin in the common world
# frame. Receivers compute the peer_offset that aligns the peer's keyframes
# into the receiver's local map as (peer.origin - my.origin).
#
# origin_known=false means the robot does not know its absolute location
# (no GPS, no hand-set spawn param, not in a shared map). Receivers should
# then fall back to merging at zero offset until a relative transform is
# learned another way (e.g. loop closure, visual co-observation).
float64 origin_x
float64 origin_y
float64 origin_yaw
bool    origin_known

float32 linear_vel
float32 angular_vel
