# Real-Time TF Waypoint Tracking Acceptance

Execution: `feature/rtk`, base `67c67421c2c913d1caebfa774d72b699d3e0f193`,
2026-12-02. No commit or push. Overall result: implementation, build and offline
verification completed; full acceptance remains BLOCKED by AC-06. Synthetic
tests do not establish flight safety.

Subsequent real-data verification is documented in the
[real-bag comparison](waypoint_navigator_loop_real_bag_comparison.md). It adds
actual `/clock` replay evidence and exposes full-run task-start and TF-freshness
blockers. The synthetic results and Git snapshot below describe the earlier
run; they are not a full real-data acceptance claim.

## A. Code Changes

Paths below are relative to `src/`. No file was restored wholesale from `dev`.
The original-frame publisher was compared with `dev` selectively; its corrected
continuous callback behavior, validation and current business fields were kept.

| File | Change and reason | Restored from dev? |
| --- | --- | --- |
| planning/waypointslist_publisher/src/waypointslist_publisher.cpp | Remove TF/ready/retry machinery; validate and resample original-frame geometry, bounded counts and continuous/reselect behavior | No; selective reference |
| planning/waypointslist_publisher/config/params.yaml | Empty expected frame, remove TF-only age/ready settings | No |
| planning/waypointslist_publisher/CMakeLists.txt | Explicit nav_msgs, remove unused visualization_msgs/tf2_ros | No |
| planning/waypointslist_publisher/package.xml | Matching dependency correction | No |
| planning/waypointslist_publisher/README.md | Original-frame contract and actual launch topic defaults | No |
| control/position_ctrl/src/waypoint_navigator_loop.cpp | One snapshot, inverse feedback, separate transformed outputs, fault/task gating, coherent planning history and holds; local state and invalid-grid fixes | No |
| control/position_ctrl/include/position_ctrl/waypoint_tf_cycle.hpp | Navigator-private validation, same-cycle geometry, mask semantics and continuity; only navigator/tests use it | New |
| control/position_ctrl/config/config.yaml | Frame, freshness, task-trigger and discontinuity limits | No |
| control/position_ctrl/CMakeLists.txt | Explicit MAVROS/tf2 dependencies and local regression executable | No |
| control/position_ctrl/package.xml | Matching dependencies | No |
| control/position_ctrl/test/waypoint_navigator_loop_tf/regression.cpp | Actual navigator/helper/state checks with controlled inputs and fake services | New |
| control/position_ctrl/test/waypoint_navigator_loop_tf/run_offline.py | Private ROS master, node/publisher integration, faults, timing and cleanup | New |
| control/position_ctrl/test/waypoint_navigator_loop_tf/.gitignore | Ignore runtime logs and Python cache | New |
| control/position_ctrl/test/waypoint_navigator_loop_tf/README.md | Exact repeat command, fixtures, limits and evidence locations | New |
| control/position_ctrl/test/waypoint_navigator_loop_tf/results/summary.json | Actual node measurements, run metadata and cleanup result | New |
| control/position_ctrl/test/waypoint_navigator_loop_tf/results/regression.txt | Actual 16-case C++ regression output | New |
| control/position_ctrl/test/waypoint_navigator_loop_tf/results/build.txt | Commands and concise observed compile/link evidence | New |
| control/position_ctrl/test/waypoint_navigator_loop_tf/results/git_scope.txt | Exact allowed paths, baseline exclusions and final Git audit | New |
| control/position_ctrl/doc/waypoint_navigator_loop_tf.md | This A-F acceptance report | New |

The private helper depends on existing ROS geometry/MAVROS messages, tf2,
tf2_geometry_msgs and roscpp. Shared `velocity_planner.hpp` and upstream nodes are
unchanged. Launch files needed no changes; existing controller launch input-mode
parameters are not consumed by this navigator and are not evidence of those inputs.

Necessary local behavior corrections include single-waypoint takeoff bounds,
nonblocking landing state, short RC handling, valid yaw/stop holds, subscriber
queue lifetime, and invalid obstacle-grid rejection before division/indexing.
Direct pose commands and takeoff now advance in planning coordinates at most
`min(default_velocity/control_rate, max_target_step/2)` each cycle. This avoids
rejecting normal distant goals as output jumps; it changes direct-command timing
but neither smooths TF nor bypasses the final outgoing discontinuity check.
Mode 0 history records its actual published planning target. The quintic
interpolation, tracking formulas and shared planner constraints remain unchanged.

## B. Coordinate Contract

Let `P=camera_init`, `C=map`, and `T_C_P=(R,t)` map planning to control coordinates:

```text
planning path -> original-frame WaypointList -> planning waypoint cache
raw control feedback -> inverse(T_C_P) -> planning feedback -> tracking/state
planning target -> same T_C_P -> separate control-frame publication copy

p_C = R p_P + t
p_P = inverse(R) (p_C - t)
q_C = q_C_P q_P
```

| Data | Frame |
| --- | --- |
| Original waypoints, sampled visualization | P |
| current_pose, last_waypoint_, arrival/yaw comparisons | P |
| target_pose, target_raw, last_target_raw_, task/yaw holds | P |
| smooth trajectory start/end/time, VelocityPlanner geometry | P |
| raw_control_pose_, captured alignment_hold_pose_ | C |
| PoseStamped/PositionTarget publication copies | C |

The navigator queries `lookupTransform(C,P,Time(0),Duration(0))` at most once per
cycle. A single validated snapshot supplies inverse feedback and forward target
conversion. No tracking function queries TF, changes cached waypoint coordinates,
or stores the transformed output as planning history. Lookup is nonblocking;
there is deliberately no effective `lookup_timeout` setting.

Headerless WaypointList coordinates/yaw must already use the configured planning
frame. `Waypoint.frame=31` is business encoding, not a TF identifier. Path frame
must be nonempty; empty pose frames inherit it and mismatches are rejected.
An optional publisher `output_frame_id` is an expected input frame only. Normal
selection authorizes one list for 3 wall seconds; an invalid/empty/accepted list
consumes the token. Repeated continuous lists cannot reset an active mission.
The interface cannot associate a delayed unrelated list with its selected id.

Read-only broadcaster audit:

```text
T_map_camera_init = T_map_base_link * T_base_link_body * inverse(T_camera_init_body)
TF parent=map, child=camera_init
```

Dynamic TF is broadcast per accepted matched odometry pair, not at a fixed
10 Hz. Static mode broadcasts once. TF stamps use localization/LIO odometry
time. Ready is latched plus a 10 Hz wall heartbeat; initialization defaults to
100 pairs with 0.05 s pair tolerance. Ready then missing accepted pairs for 1 s,
timestamp rollback, or dynamic residual above 0.5 m/0.35 rad latches a fault.
Static residuals warn; invalid inputs are dropped. A clock mismatch above 10 s
reports an error, not a standalone latch. Old TF can remain in the buffer after
a ready fault, so lookup success alone is insufficient.

Runtime validates the exact raw MAVROS feedback frame, finite XYZ, normalized
quaternion, nonzero/fresh ROS stamp, future skew and wall receipt age. It does
not assume an unknown frame is map. Configured defaults: TF age 0.2 s, ready
heartbeat 1.0 s, feedback age/stalled ROS clock 0.5 s, future skew 0.05 s,
translation step 0.5 m, rotation step 0.35 rad, final target step 0.75 m.
Thresholds are initial software settings, not flight-validated physical limits.
Static mode permits old/zero TF stamps but rejects any later movement above
1e-6; ready/feedback health still applies. TF disabled requires identical,
nonempty planning/control frames; ready may then be explicitly disabled.

Pose output uses full quaternion composition. Raw output preserves masks and
FRAME_LOCAL_NED, applies affine position, rotation-only vectors, and quaternion
yaw extraction. Partial-axis groups are rejected. Inactive fields are not
interpreted. Nonzero yaw rate with tilted alignment is rejected. ROS ENU to
MAVLink NED encoding belongs to MAVROS; this code does not duplicate it.
Installed MAVROS plugin behavior, actual hardware feedback headers and body
extrinsics were not verified by synthetic tests.

Shared VelocityPlanner supplies trajectory velocity feedforward, not measured
velocity feedback. Moving TF requires `dR/dt` and `dt/dtime` terms (and further
terms for acceleration), so rotating the vectors alone is insufficient. Active
raw feedforward establishes a fixed-transform baseline; later motion above
1e-6 refuses output with an explicit diagnostic. Fields are not silently dropped.
This deliberately blocks moving-TF `control_mode=1, mission_planner`.

Faults clear task authorization, waypoint queue/cache, trajectory, actions and
photo state before normal output. No recovery mode/arming requests are made.
A hold is captured once directly from valid control feedback, bypasses TF, and
stays fixed through healthy recovery. It is published only while feedback stays
valid and OFFBOARD is active. Invalid/stale feedback stops publication. A new
healthy selection plus a list is required to restart; fault recovery alone
cannot resume old tasks. ROS time handles message ages; wall time handles
heartbeat/progress and loop pacing, including stalled ROS time.

## C. Test Results

Final full run: `2026-12-02T12:14:22Z`, 45.049 s, isolated loopback master. All six
top-level phases passed, including expected refusals; C++ regression was 16/16.
Exact commands and concise actual build output are in
[build.txt](../test/waypoint_navigator_loop_tf/results/build.txt).
See [test instructions](../test/waypoint_navigator_loop_tf/README.md),
[regression output](../test/waypoint_navigator_loop_tf/results/regression.txt) and
[machine-readable result](../test/waypoint_navigator_loop_tf/results/summary.json).

| ID | Status | Evidence and limits |
| --- | --- | --- |
| AC-01 | PASS | Publisher works with no TF/ready, retains XYZ/yaw/business encoding, checks frames and invalid inputs, old stamps and both callback modes |
| AC-02 | PASS | Nonidentity inverse feedback and planning arrival; 3D roundtrip; actual navigator keeps planning caches/history; 2 m takeoff and direct pose targets |
| AC-03 | PASS, partial | Single-list moving translation+rotation outputs update in five supported combinations; raw moving feedforward blocked under AC-06 |
| AC-04 | PASS | One lookup path, immutable publication copy, repeated nonidentity output agrees with first output, raw/pose agree |
| AC-05 | PASS | Normal TF preserves planner pointer, segment time/endpoints/index; dwell start not reset; genuine task transitions reset only as needed |
| AC-06 | FAIL (BLOCKED) | All six combinations executed with fixed TF. Five support moving TF. Raw mission_planner active velocity feedforward explicitly refuses moving TF; dynamic derivative semantics unresolved within scope |
| AC-07 | PASS, partial | Independent faults, fixed valid-feedback hold, feedback failure stops output, no old restart, one-shot/expired/queued task checks; controlled-time helper/state tests cover zero/pause/rollback. Real-node /clock replay NOT TESTED |
| AC-08 | PASS, scoped | Original quintic and shared planner formulas/constraints unchanged. Actions/photo/dwell/completion, yaw, takeoff, landing, manual and obstacle/stop states exercised. Direct-command step policy is the documented necessary behavior adjustment; physical dynamics NOT TESTED |
| AC-09 | PASS | Both modified executables actually compiled and linked; waypoint_navigator, laserscan, map, velocity_limit, lio_map_align, livox_time_sync compatibility build passed |
| AC-10 | PASS | Exact existing-file allowlist and module-local additions checked against dirty baseline, staged empty, protected alignment hashes identical; see E |

Geometry tolerance: 1e-6 m/rad. Node serialized position tolerance: 0.02 m.
Reference `(2,1,0), yaw=pi/6` maps `(1,0,3)` to
`(2+sqrt(3)/2,1.5,3)`, yaw pi/6. 3D/angle-wrap cases compare composed quaternion
yaw. Dynamic X `0 -> 2 m` is subdivided into 0.25 m steps with rotation and one
unchanged waypoint list. Separate excessive TF/target-step checks still fail.
The existing quintic remains `10*tau^3-15*tau^4+6*tau^5`, with duration
`max(0.5,1.875*length/speed)`; no replacement planner was introduced.

Fault coverage includes missing/stale/zero/future/nonadvancing/backward TF,
invalid geometry/frames, translation/rotation and final output jumps, ready
false/heartbeat expiry, invalid/stale/missing feedback, static policy, yaw/action/
takeoff faults, and healthy recovery with/without a new task. Real node independent
loss detection measured 1.002 s for ready heartbeat, 0.224 s for TF publication,
and 0.020 s for wrong feedback frame. Polling and the 20 ms loop account for
threshold-to-observation latency. Wrong feedback frame produced no new hold.
Fake-service counts were OFFBOARD=1, arm(True)=2, AUTO.LAND=1, POSCTL=1;
later node/fault tests made no unexpected service calls.

## D. Performance

Actual machine: 8 logical CPUs, aarch64, Linux 5.10.104-tegra/glibc 2.29.
Load average start `(0.66,0.55,0.58)`, end `(0.53,0.52,0.56)`.
Configured loop 50 Hz; synthetic feeds about 100 Hz. Each row uses 100 measured
samples over about 1.98 s after moving-transform updates settle. The complete
run was 45.049 s. Times below are milliseconds, shown as mean / p95 / max.

| mode/tracking | Measured Hz | TF lookup | Feedback+output conversion and publish | Active loop including spinOnce |
| --- | --- | --- | --- | --- |
| 0/pure_pursuit | 49.9997 | .0097/.0137/.0239 | .0289/.0379/.0437 | .0987/.1244/.1296 |
| 0/mission_planner | 50.0097 | .0127/.0200/.0269 | .0371/.0459/.0544 | .1141/.1476/.1603 |
| 0/positon_planner | 50.0057 | .0099/.0136/.0276 | .0292/.0403/.0461 | .1012/.1263/.1451 |
| 1/pure_pursuit | 50.0031 | .0119/.0153/.0302 | .0363/.0428/.0516 | .1079/.1246/.1390 |
| 1/positon_planner | 49.9994 | .0133/.0184/.0307 | .0367/.0453/.0880 | .1177/.1422/.2321 |
| Missing TF (diagnostic frequency) | 50.0042 | .0656/.0858/.2473 | 0/0/0 | .1558/.2105/.7221 |

Supported-output rows had 100/100 lookup success; missing TF had 100/100 failure,
no normal raw output and no indefinite wait. No measured active loop exceeded
20 ms, and no output/diagnostic interval exceeded 30 ms. Normal interval maximum
was 21.184 ms; missing-TF maximum was 20.698 ms. Full JSON includes controlStep
and per-row interval mean/p95/max. Raw moving mission_planner has no valid output
frequency claim because it fails closed.

`~tf_timing.data` is `[lookup_ms, conversion_publish_ms, controlStep_ms,
lookup_attempted, lookup_failed, active_loop_ms]`. Conversion includes snapshot
validation/inverse feedback and forward output plus ROS publish, excludes lookup;
pure numerical transform cost is NOT TESTED separately. Active-loop time spans
spinOnce plus controlStep, including queued callbacks and any executed state
work, but excludes timing publication and WallRate sleep. Complete scheduled
period behavior is observed through output/diagnostic receipt intervals; exact
full-cycle instrumentation including the timing publish is NOT TESTED. Node
service blocking worst case and high-load/real-time scheduling are NOT TESTED.
These short synthetic results are measured budgets, not real-time guarantees.

## E. Git Changes

Branch remains `feature/rtk`, tracking `origin/feature/rtk`; HEAD remains
`67c67421c2c913d1caebfa774d72b699d3e0f193`. No commit, push, dev merge or branch
creation. `dev` was a read-only reference. `git diff --cached --stat` was empty.
The final tracked/untracked/stat audit is recorded alongside this report in
[git_scope.txt](../test/waypoint_navigator_loop_tf/results/git_scope.txt).

Pre-existing changes were preserved: dirty submodules at 3dparty/rocon_devices,
src/drivers/Livox-SDK, src/drivers/livox_ros_driver, src/localization/FAST-Calib,
src/localization/livox_camera_lidar_calibration and src/perception/rocon_devices;
cam_detection exposure remains 100000.0 us; loop_planner goal_position_bias_z
remains 1.0. These are not task changes. All task business edits are the exact
allowed existing files in A; all new helper/test/doc/evidence files are inside
the authorized modules. No shared VelocityPlanner or upstream edits were made.
The nine task-modified tracked files account for 335 insertions/201 deletions;
ten new files are excluded from tracked diff statistics. Including pre-existing
user changes, the worktree stat is 17 files, 337 insertions/203 deletions.

Protected file hashes match the initial baseline:

```text
doc/lio_map_align.md
a6af7d44c7dd3e2d4aa73f82a9b7b9947fbf1672
src/control/position_ctrl/launch/lio_map_align.launch
64d691c63a5505f3e3e8c5c670b7c830b2e77ad3
src/control/position_ctrl/src/lio_map_align.cpp
2f9cb57e134a95d5779612a1f4135455fdb213a7
```

## F. Remaining Risks

- AC-06: time-varying alignment with trajectory velocity/acceleration feedforward
  needs a defined derivative policy and broader planner/control validation.
  Default positon_planner uses position-only output; changing tracking mode can
  expose the explicit refusal. Static/disabled same-frame P+V is only synthetic.
- Headerless WaypointList cannot establish selection identity or its planning
  frame at runtime. A delayed unrelated list within a fresh selection's 3 s
  authorization window can still be accepted. Protocol identity/frame fields
  are needed to eliminate this limitation; current gating cannot prove provenance.
- Per-step limits detect jumps but not cumulative alignment drift. Small jitter
  and slow drift still move control targets; no alignment accuracy was measured.
  The upstream residual test has the same cumulative-drift limitation.
- Latest TF and latest feedback use one common snapshot but can differ in
  measurement time within age limits. Playback speed, delay and source clock
  alignment need real replay validation. Controlled helper time tests do not
  replace real-node /clock startup/pause/rollback tests.
- Direct takeoff/pose steps bound nominal command speed but do not limit
  acceleration. No limiter tracks achieved motion, so a stationary vehicle can
  accumulate position error while targets advance. No flight dynamics are tested.
- MAVROS ENU/NED conversion, actual feedback headers, base_link/body identity
  extrinsic, and physical sensor mounting remain installation assumptions.
  Arbitrary tilted raw yaw/yaw-rate semantics have explicit restrictions.
- Body obstacle grids keep the existing centered-grid and x-forward/y-left
  assumptions. Missing/invalid shape holds, but grid age/frame/extrinsics, unknown
  cells, obstacle perception and physical braking safety are not validated here.
- Existing shared VelocityPlanner uses differing projection origins for position
  and velocity; this external/shared behavior was observed but not refactored.
- Cached TF does not override readiness/age failure. Upstream latched faults may
  need upstream recovery/restart; this task does not alter that policy. Output
  stop relies on existing PX4 failsafe configuration, which was not changed.
- SITL, bench tests, hardware service latency, long/high-load runs, real landing
  and takeoff, and flight safety remain NOT TESTED. No physical arming/mode
  commands were issued by automated validation.