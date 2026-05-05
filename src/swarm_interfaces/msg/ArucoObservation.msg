# One robot-to-robot ArUco marker observation, broadcast on /swarm/observations.
#
# Produced by swarm_aruco/aruco_detector_node whenever it sees a marker
# belonging to another robot in its camera frame. Consumed by swarm_state
# to learn / refine this robot's origin in the common world frame, and by
# swarm_map_merger to bootstrap peer alignment before /swarm/state carries
# origin_known=true.
#
# Works identically in simulation and on real hardware: the producer only
# requires a rectified image + camera_info + a printed (or Webots-rendered)
# marker of known size on each peer.

std_msgs/Header header

# Who published this observation (the observer).
string  observer_robot_id
string  observer_session_id

# Which peer was seen (derived from marker_id via detector config).
string  observed_robot_id
uint32  marker_id

# Full 6-DoF pose of the observed marker in the OBSERVER's camera optical
# frame (child_frame_id in pose.header is the marker frame, frame_id is the
# camera). Receivers flatten to SE(2) for 2D mapping but we keep the full
# pose so future 3D extensions do not need a schema change.
geometry_msgs/PoseStamped marker_pose_in_camera

# Planar helpers — redundant with marker_pose_in_camera but cheap to carry
# and let subscribers skip any tf math:
#   distance_m: Euclidean distance from camera to marker centre (metres).
#   bearing_rad: angle of the marker centre in the camera's XY plane, +Z up
#                (0 = straight ahead, +pi/2 = camera left).
#   relative_yaw_rad: marker's orientation wrapped into the robot horizontal
#                    plane: observed_robot heading minus observer heading.
float32 distance_m
float32 bearing_rad
float32 relative_yaw_rad

# 6x6 row-major pose covariance (x, y, z, roll, pitch, yaw). Approximated
# from detection reprojection error; receivers typically use the (0,0),
# (1,1), and (5,5) diagonal entries.
float64[36] covariance
