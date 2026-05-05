# Compact summary of observer -> peer geometry, published locally on
#   /<observer_robot_id>/swarm/peer_distances
# at ~2 Hz by swarm_aruco. Aggregates the latest ArucoObservation for every
# peer currently visible; ideal for dashboards, collision avoidance, or
# formation controllers that don't need the full 6-DoF pose.

std_msgs/Header header
string observer_robot_id

string[] peer_robot_ids
float32[] distances_m        # parallel to peer_robot_ids
float32[] bearings_rad       # parallel to peer_robot_ids
float32[] relative_yaws_rad  # parallel to peer_robot_ids
float32[] ages_sec           # seconds since the underlying observation
