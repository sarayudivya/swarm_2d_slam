# SLAM keyframe shared on /swarm/<id>/keyframe
std_msgs/Header           header
string                    robot_id
string                    session_id
uint32                    keyframe_id
geometry_msgs/PoseStamped pose            # pose at scan time, in robot's own map frame
sensor_msgs/LaserScan     scan
float32[9]                covariance      # 3x3 row-major (x, y, theta)
