# Per-process self-report, published by every swarm_* node at ~1 Hz on
# /<id>/swarm/process_status. Used to verify that each node in the per-robot
# stack is alive even when its primary output topic is silent.
std_msgs/Header header
string robot_id
string node_name          # e.g. "swarm_keyframe", "swarm_map_merger"
string session_id         # process UUID
uint8  level              # 0 OK, 1 WARN, 2 ERROR, 3 STALE
string message            # short human description
float32 cpu_percent       # -1.0 if unknown
float32 mem_mb            # -1.0 if unknown
uint32  publish_count     # monotonic counter incremented every report
string[] keys             # parallel arrays of free-form key/value diagnostics
string[] values
uint8 LEVEL_OK=0
uint8 LEVEL_WARN=1
uint8 LEVEL_ERROR=2
uint8 LEVEL_STALE=3
