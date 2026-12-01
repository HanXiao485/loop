# LIO Map Alignment

The `position_ctrl/lio_map_align` node publishes `map -> camera_init`
from `/mavros/local_position/odom` and `/Odometry`. The alignment node does not
publish flight commands. The waypoint publisher converts paths into map, and
the controller monitors alignment health before accepting or executing targets.

The transform is computed as:

```text
T_map_camera_init = T_map_base_link * T_base_link_body * inverse(T_camera_init_body)
```

`base_link_to_body_xyz` and `base_link_to_body_rpy` define the pose of `body`
in `base_link`; angles are radians in roll/pitch/yaw order. The launch file
defaults to coincident frames and emits a warning. Confirm the actual sensor
extrinsics before flight. No mounting calibration can be inferred from this bag.

## Run

```bash
source devel/setup.bash
roslaunch position_ctrl lio_map_align.launch
```

Defaults: `publish_mode:=dynamic`, `time_source:=header`, 100 initialization
pairs, maximum pairing difference 0.05 s. Initialization rejects windows whose
translation or rotation variation exceeds configured limits. Static mode freezes
the initial average on `/tf_static`; dynamic mode publishes each later pair on
`/tf`. Residual statistics always evaluate the previous transform before updating.
The private `/lio_map_align/aligned_pose` output is a diagnostic base_link pose
in map. In dynamic mode it uses the current fitted transform and is not an
independent accuracy measurement.

Both input headers must use the same clock. A difference greater than 10 s is
reported as an error. `time_source:=receipt` is an explicit approximate fallback,
not a clock calibration; transport delay and replay scheduling affect its result.
Do not run another broadcaster for the same TF link. This node supplies a
time-varying relationship between two estimators, not an absolute ground truth.

The configured `waypointslist_publisher` sets `output_frame_id: map` and
`require_alignment_ready: true`. It converts every pose before sampling xyz/yaw
into headerless `/waypointslist`; a failed transform rejects the entire path.
Empty pose frames, nonfinite positions and paths more than 2 s from ROS time
are rejected. Pending paths retry at 10 Hz to tolerate TF arrival delays.
The controller must receive map-frame xyz/yaw; the message itself cannot enforce
that contract for other publishers.

Dynamic alignment can move the map coordinates of a fixed camera_init target.
The publish-once policy deliberately freezes already published map waypoints.
Alignment loss cancels pending targets and requires selecting a target again.

## Online Time and Health

`bash sh/loop.sh` starts `livox_time_sync` before FAST_LIO. The localization
script selects `/livox/ros_time/lidar` and `/livox/ros_time/imu` through launch
arguments; the standalone FAST_LIO launch retains its raw topic defaults. Raw
topics remain available for other consumers and are not automatically normalized.

```bash
roslaunch position_ctrl livox_time_sync.launch mode:=receipt
```

`livox_time_sync` uses one fixed nanosecond offset for CustomMsg timebase,
header stamp and IMU header stamp; point offset_time values remain unchanged.
Default `mode:=receipt` anchors the first lidar timebase to ROS receipt time.
This includes transport latency and is approximate software synchronization,
not hardware synchronization or clock drift correction. `mode:=explicit` accepts
`explicit_offset_sec`; `mode:=passthrough` is for already synchronized input.
IMUs before the first lidar anchor are dropped. Device rollback greater than
0.5 s, invalid mapped time, or receipt/device divergence greater than 1 s latches
outputs off. Inspect the clock source, then restart the complete localization
chain when changing the offset or recovering from a reset.

`/lio_map_align/ready` is a latched Bool with a 10 Hz heartbeat. It is
false until initialization completes. No matched pair for 1 wall-clock second,
odometry timestamp rollback after initialization, or a dynamic residual above
0.5 m / 0.35 rad latches readiness false and stops new TF publication. Recovery
requires inspecting and restarting alignment. Existing TF buffers retain old
transforms, which is why consumers must check readiness as well as TF lookup.
Static mode remains an offline comparison mode: residuals are reported without
latching on drift. Do not use static mode for the online control chain.

`waypoint_navigator_loop` defaults `require_alignment_ready` to true. During AUTO,
loss of readiness cancels the mission and continuously publishes the captured
MAVROS map pose while OFFBOARD and fresh valid map feedback are available.
It does not arm or change modes for this recovery. If MAVROS feedback also fails,
the hold stream stops and the flight controller's configured failsafe applies.
This behavior requires SITL/bench validation before flight; the isolated checks
do not exercise flight dynamics or the controller's complete state machine.

RViz defaults to map. Native camera_init/body/sensor frames remain native;
TF performs coordinate conversion. `body -> livox_frame` and camera mounting
transforms still require verified mounting calibration if those frames are used.
No identity sensor transform is fabricated. The configured identity
`base_link -> body` assumption must also be checked against the actual mounting.

```bash
source devel/setup.bash
rostopic echo /lio_map_align/ready
rosrun tf2_ros tf2_echo map camera_init
```

## Isolated Validation

```bash
source devel/setup.bash
cmake --build build --target livox_time_sync lio_map_align waypoint_navigator_loop waypointslist_publisher -j2
python3 tools/verify_map_pipeline.py
```

The verifier starts both renamed launch files and the waypoint publisher on its
own loopback ROS master and cleans up its processes. It checks a shared clock
offset, preserved point offsets and IMU timing, clock rollback lockout, initial
readiness gating, TF translation and rotation, known map waypoints, dynamic jump
lockout, matched-input timeout and odometry timestamp rollback. It does not start
hardware or controller nodes and checks that no flight setpoint topics exist.

## Historical Bag Validation

The following measurements were recorded before the program rename, using
`rosbag/tq_2026-12-01-12-08-45.bag`. They are historical results, not a new bag
replay. The original bag was not modified. Only the two odometry topics were
replayed, never setpoints, arming, or mode commands. A temporary bag replaced
both odometry header stamps with their bag recording timestamps because their
original clocks differ: first LIO stamp 1930.080083717 s versus MAVROS
1796098125.8548567 s. This approximation does not compensate sensor latency and
does not prove that online header-based pairing is ready.

Measured with 100 initialization pairs and 891 subsequent validation pairs:

| Mode | Position RMS | Rotation RMS | TF messages |
| --- | --- | --- | --- |
| Dynamic, previous transform predicts next pair | 0.0209945 m | 0.560842 deg | 892 |
| Static, initial transform predicts later pairs | 2.31413 m | 8.89489 deg | 1 |

Both modes passed a real TF buffer lookup. The historical check also transformed
the three recorded `/waypointslist_viz` poses from camera_init into map at the
path timestamp. These are coordinate conversions, not independently measured
target positions.

The static model fails to maintain agreement over this recording. The dynamic
result measures short-term consistency under recording-time pairing and assumed
identity body extrinsics, not flight safety or absolute localization accuracy.