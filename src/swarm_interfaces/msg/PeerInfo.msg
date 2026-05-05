# Single peer entry inside PeerTable (minimal liveness view)
string  robot_id
string  session_id
uint8   status        # mirrors Heartbeat.status (e.g. ALIVE=1, DEAD=0)
