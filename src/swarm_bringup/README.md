# Decentralized 2D Swarm SLAM over Zenoh

Per-robot, peer-to-peer SLAM + Nav2 stack that layers on top of the existing
`webots_platform` simulator. No central server, no DDS broadcast storms — every
robot is identical, discovers peers over Zenoh, and merges peer keyframes into
its own occupancy grid for Nav2.

## Packages

| Package | Role | Process |
|---|---|---|
| `swarm_interfaces` | Msgs: `Heartbeat`, `RobotState`, `Keyframe`, `PeerInfo`, `PeerTable`, `NodeStatus` | (no node) |
| `swarm_common` | Python helpers: `StatusReporter`, `new_session_id` | (library) |
| `swarm_heartbeat` | Bool liveness publisher + peer subscriber / count | `heartbeat_publisher_node`, `peer_subscriber_node` |
| `swarm_state` | Pose sharing | `state_node` |
| `swarm_keyframe` | Keyframe builder | `keyframe_node` |
| `swarm_slam` | `slam_toolbox` wrapper (launch + config) | `slam_toolbox` |
| `swarm_map_merger` | Per-robot peer-keyframe fusion | `map_merger_node` |
| `swarm_navigation` | Per-robot Nav2 wrapper | `nav2_bringup` |
| `swarm_bringup` | Top-level launch composition + per-robot RViz | (orchestrator) |

Every node is its own OS process (independently launchable, independently
debuggable, independently respawnable via `respawn=True`).

## Cross-robot topics (carried by Zenoh)

| Topic | Type | Rate |
|---|---|---|
| `/swarm/heartbeat` | `swarm_interfaces/Heartbeat` | 1 Hz per robot |
| `/swarm/state` | `swarm_interfaces/RobotState` | 10 Hz per robot |
| `/swarm/keyframe` | `swarm_interfaces/Keyframe` | sparse (motion-driven) |

A single shared topic per type, with `robot_id` + `session_id` inside each
message — peers filter their own echoes on receive. This avoids the
unsupported `+`-wildcard subscription pattern.

## Per-robot local topics

| Topic | Type | Producer |
|---|---|---|
| `/<id>/swarm/heartbeat` | `swarm_interfaces/Heartbeat` | `heartbeat_publisher_node`; peers auto-discovered by `peer_subscriber_node` |
| `/<id>/swarm/peers` | `swarm_interfaces/PeerTable` | `peer_subscriber_node` |
| `/<id>/swarm/peers_alive_count` | `std_msgs/UInt32` | `peer_subscriber_node` (number of ALIVE peers) |
| `/<id>/swarm/events` | `std_msgs/String` | `peer_subscriber_node` (JOINED, ALIVE, DEAD) |
| `/<id>/swarm/peer_states` | `geometry_msgs/PoseArray` | `swarm_state` |
| `/<id>/swarm/process_status` | `swarm_interfaces/NodeStatus` | every node, ~1 Hz self-report |
| `/<id>/global_map` | `nav_msgs/OccupancyGrid` | `swarm_map_merger` |

## Per-process status reports

Every `swarm_*` node publishes `NodeStatus` on
`/<robot_id>/swarm/process_status` once per second. This makes node liveness
observable even when the node's primary output is silent (e.g.
`swarm_keyframe` not having moved yet, `swarm_map_merger` waiting for first
keyframe). Watch all status reports for one robot:

```bash
ros2 topic echo /ugv_01/swarm/process_status --field node_name --field level --field message
```

`NodeStatus.level` is `OK` / `WARN` / `ERROR` / `STALE`. `keys` and `values`
are parallel arrays of free-form diagnostic key/value pairs.

## Build

```bash
cd ~/swarm_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-up-to swarm_bringup
source install/setup.bash
```

## Run

### Option A — one command for everything (recommended)

```bash
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
ros2 run rmw_zenoh_cpp rmw_zenohd &        # one router per machine

ros2 launch swarm_bringup swarm_world_and_robots.launch.py
```

This auto-spawns Webots + robots (using `webots_platform`'s own
`robots.yaml` for the sim spawn only) and then launches the swarm stack
in **auto-discovery** mode — the swarm layer never reads the YAML.

### Option B — manual, per-component

```bash
# T0 — middleware (every terminal needs RMW_IMPLEMENTATION exported)
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
ros2 run rmw_zenoh_cpp rmw_zenohd

# T1 — Webots world + robots (existing webots_platform launches)
ros2 launch webots_platform world_simulation.launch.py
ros2 launch webots_platform robot_simulation.launch.py robot_name:=ugv_01 x:=0.0 y:=0.0
ros2 launch webots_platform robot_simulation.launch.py robot_name:=ugv_02 x:=0.0 y:=-2.0

# T2 — swarm stack for all robots (auto-discovers from the topic graph)
ros2 launch swarm_bringup swarm_all.launch.py
# explicit list (skips discovery)
ros2 launch swarm_bringup swarm_all.launch.py robots:=ugv_01,ugv_02
# one specific robot (real-world single-robot boot)
ros2 launch swarm_bringup swarm_robot.launch.py robot_name:=ugv_01
```

### Add or remove robots

The swarm layer has no fleet registry. Just bring a new robot up (Webots
spawn, or a real robot booting `swarm_robot.launch.py robot_name:=<new>`).
Every other robot's heartbeat / state / keyframe / map_merger / tf_bridge
sees it via Zenoh and adapts within ~1 scan cycle. Remove a robot by
stopping its process — peers detect the missing heartbeat and mark it
dead; the map it built so far is retained.

For simulation spawning, `webots_platform` still uses its own
`robots.yaml` to know what to place in the Webots world. That file is
internal to `webots_platform` and is NOT consulted by any `swarm_*`
package.

## Verify

```bash
ros2 topic list | grep /swarm                 # /swarm/heartbeat /state /keyframe
ros2 topic hz /swarm/heartbeat                # ~ N Hz where N = robot count
ros2 topic echo /ugv_01/swarm/peers           # PeerTable per robot
ros2 topic echo /ugv_01/swarm/process_status  # per-process self-reports
ros2 topic echo /ugv_01/swarm/events          # JOINED / DEAD / RESURRECTED
```

## RViz per robot

Open an RViz window pre-wired for one robot (TF tree, slam_toolbox map,
merged global map, local costmap, laser scan, global plan, swarm poses):

```bash
ros2 launch swarm_bringup rviz.launch.py robot_name:=ugv_01
```

Or bring up RViz for every robot alongside the stack (heavy, use sparingly):

```bash
ros2 launch swarm_bringup swarm_all.launch.py enable_rviz:=true
# or the combined world+robots+rviz one-shot
ros2 launch swarm_bringup swarm_world_and_robots.launch.py enable_rviz:=true
```

The config template lives at
`swarm_bringup/config/rviz/swarm_robot.rviz.template`. `ROBOT_NAME` is
substituted at launch; editing the template affects every robot.

## TF / SLAM sanity checklist

If Nav2 complains `Invalid frame ID "ugv_XX/map"` or slam_toolbox logs
`Message Filter dropping message: frame 'ugv_XX/lidar_2d' ... queue is full`,
slam_toolbox has not produced its first scan match yet. Check the chain
bottom-up:

```bash
# 1. Webots-side TF (odom is dynamic, lidar_2d is static from URDF)
ros2 run tf2_ros tf2_echo ugv_01/odom     ugv_01/base_link   # dynamic
ros2 run tf2_ros tf2_echo ugv_01/base_link ugv_01/lidar_2d   # static from URDF

# 2. Scan topic is alive and scan's frame_id matches the URDF leaf
ros2 topic hz  /ugv_01/scan
ros2 topic echo --once /ugv_01/scan --field header

# 3. slam_toolbox params actually got applied
ros2 param get /ugv_01/slam_toolbox odom_frame   # -> ugv_01/odom
ros2 param get /ugv_01/slam_toolbox base_frame   # -> ugv_01/base_link
ros2 param get /ugv_01/slam_toolbox map_frame    # -> ugv_01/map

# 4. slam_toolbox's map->odom publication (appears after first match)
ros2 run tf2_ros tf2_echo ugv_01/map ugv_01/odom
```

If step 2 shows the scan's frame_id is something other than
`ugv_01/lidar_2d`, the URDF and `slam_toolbox.yaml` are out of sync.
If step 3 shows bare `odom` / `map` / `base_link` (no prefix), the
`RewrittenYaml(root_key=robot_name)` wrap isn't active — rebuild
`swarm_slam`. If 1-3 are fine but 4 never appears, scans aren't being
matched (typical causes: first scan arrived before TF was ready, or lidar
frame is coincident with base_link so scan-matching degenerates).

In RViz: subscribe to `/ugv_01/global_map` (OccupancyGrid in frame
`ugv_01/map`); cells contributed by all live robots will appear there.

## Failure tolerance — quick tests

Other robots must keep working when one robot fails. Try these:

```bash
# Kill one node only — respawn=True restarts it; peers see brief gap
pkill -f 'swarm_keyframe.keyframe_node'

# Kill one robot's whole stack — peers mark it DEAD within ~3 s
pkill -f 'robot_name:=ugv_02'

# Restart it — peers emit RESURRECTED with a new session_id
ros2 launch swarm_bringup swarm_robot.launch.py robot_name:=ugv_02

# Pause Webots in the GUI — clock stops; no false DEAD events because
# heartbeat uses sim time
```

In every case, all other robots continue mapping and navigating.

## How the design enforces N-robot scalability

- `robot_id` is a launch parameter; never hard-coded.
- All cross-robot subscriptions use the SAME shared topic with `robot_id`
  inside each message. New peers appear automatically.
- Param YAMLs (`slam_toolbox.yaml`, `nav2_params.yaml`) use a `ROBOT_NAME`
  token that each launch substitutes at startup, so one YAML serves any N.
- `swarm_all.launch.py` discovers robots either from an explicit
  `robots:=` CSV or from the live topic graph (`/<ns>/tf_static`
  publishers), with a `stagger_sec` arg to avoid Nav2 lifecycle
  thundering-herd.
- Adding robot N+1 requires only booting its own stack; every other
  process picks it up via Zenoh with no config file updates.

## Phase 2 (deferred)

- `ScanDescriptor` + `LoopClosure` messages in `swarm_interfaces`.
- Scan Context place recognition node.
- NDT-2D inter-robot scan matching.
- GTSAM iSAM2 pose-graph optimizer feeding corrected poses to
  `swarm_map_merger`.
- GNC / PCM outlier rejection.
- Zenoh allow-list for bandwidth limiting beyond ~20 robots.
