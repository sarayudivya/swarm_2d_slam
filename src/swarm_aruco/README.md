# swarm_aruco

ArUco-marker based peer detection + initial-pose bootstrap for the swarm
stack. Runs unchanged in Webots simulation and on real hardware.

## What it does

* Every robot carries one ArUco marker of known size (physical sticker in
  real life, `Shape` with texture in Webots). Marker id `N` maps to
  `ugv_{N:02d}` by default (override with the `peer_marker_map`
  parameter).
* `aruco_detector_node` runs a camera subscriber on each robot. Whenever
  it sees another robot's marker it estimates the marker's 6-DoF pose
  in the camera frame and publishes:
  - `/swarm/observations` (`swarm_interfaces/ArucoObservation`, RELIABLE)
    – full 6-DoF pose + distance/bearing/yaw helpers.
  - `/<robot_id>/swarm/peer_distances`
    (`swarm_interfaces/PeerDistance`, ~2 Hz) – flat per-peer summary
    usable by dashboards, collision avoidance, formation controllers.
  - Optionally: `/<robot_id>/swarm/aruco/image_annotated` for RViz
    debug and a `marker_<id>` TF frame under the observer's camera.
* `swarm_state` subscribes to `/swarm/observations`, solves SE(2)
  composition against the observer's advertised origin, and fills in this
  robot's own `origin_{x,y,yaw}` even when `origin_known:=false` was
  passed at launch. After `origin_learn_min_fixes` consistent solutions
  (default 3) `origin_known` is promoted to `true` and
  `swarm_map_merger` starts integrating this robot's keyframes into the
  shared global map.

## Running it

The detector is enabled by default from `swarm_robot.launch.py`:

```bash
# Terminal 1 — anchor robot with a known origin. It does NOT need to see
# a marker; it advertises origin_known=true to the fleet.
ros2 launch swarm_bringup swarm_robot.launch.py \
    robot_name:=ugv_01 origin_known:=true \
    origin_x:=0.0 origin_y:=0.0 origin_yaw:=0.0

# Terminal 2 — peer robot with unknown origin.
# It learns (origin_x, origin_y, origin_yaw) as soon as ugv_01's
# camera sees its marker (or vice versa).
ros2 launch swarm_bringup swarm_robot.launch.py robot_name:=ugv_02
```

To disable the detector for a robot (e.g. no camera on the platform):

```bash
ros2 launch swarm_bringup swarm_robot.launch.py \
    robot_name:=ugv_05 enable_aruco:=false
```

To override the physical marker id (default: trailing digits of
`robot_name`):

```bash
ros2 launch swarm_bringup swarm_robot.launch.py \
    robot_name:=ugv_02 marker_id:=17
```

## Topics

| Topic                                           | Type                  | Direction          |
| ----------------------------------------------- | --------------------- | ------------------ |
| `/swarm/observations`                           | ArucoObservation      | per-robot -> swarm |
| `/<robot_id>/swarm/peer_distances`              | PeerDistance          | per-robot local    |
| `/<robot_id>/swarm/aruco/image_annotated`       | sensor_msgs/Image     | optional debug     |
| `/<robot_id>/camera/rgb/image_raw`              | sensor_msgs/Image     | input              |
| `/<robot_id>/camera/rgb/camera_info`            | sensor_msgs/CameraInfo| input              |

## Tuning

| Parameter                     | Purpose                                     | Default       |
| ----------------------------- | ------------------------------------------- | ------------- |
| `marker_size_m`               | Physical edge length of the markers.        | 0.15          |
| `aruco_dictionary`            | OpenCV dictionary name (`DICT_4X4_50` etc). | DICT_4X4_50   |
| `camera_forward_offset_m`     | Camera mount forward offset from base_link. | 0.0           |
| `marker_forward_offset_m`     | Our marker's mount offset from base_link.   | 0.0           |
| `origin_learn_min_fixes`      | Fixes required to promote origin_known.     | 3             |
| `origin_learn_xy_tol_m`       | XY agreement tolerance for a "good" fix.    | 0.30          |
| `origin_learn_yaw_tol_rad`    | Yaw agreement tolerance for a "good" fix.   | 10 deg        |
| `origin_ema_alpha`            | Smoothing factor for the running origin.    | 0.25          |

On real robots the camera and marker mount offsets usually are non-zero
— fill them in `swarm_aruco/config/aruco.yaml` and the overrides inside
`swarm_state` (`camera_forward_offset_m`, `marker_forward_offset_m`,
etc.) so the SE(2) composition reflects your hardware.

## Simulation notes

* Attach an ArUco marker texture to each UGV proto. A 15 cm square on
  the rear or top face is plenty. Match `marker_size_m` to whatever you
  print in Webots.
* `UGV_Driver.cpp` already publishes
  `/<robot_id>/camera/rgb/image_raw` and `camera_info` for the front
  camera, so no simulator changes are required beyond the texture.

## Real-hardware notes

* Print markers at the configured `marker_size_m` (verify with a ruler
  after printing – scaling drift will directly scale your range
  estimate).
* Calibrate each camera and make sure `camera_info` publishes real
  intrinsics – ArUco pose estimation is worthless with garbage `K`.
* If your camera is not mounted axially (e.g. tilted down), populate
  `camera_yaw_offset_rad` so the observation's bearing remains
  horizontal.
