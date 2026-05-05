# While the publisher node runs: heartbeat=true and status=ALIVE on /<robot_id>/swarm/heartbeat
std_msgs/Header header
string  robot_id
string  session_id
bool    heartbeat
uint8   status

uint8 DEAD=0
uint8 ALIVE=1
