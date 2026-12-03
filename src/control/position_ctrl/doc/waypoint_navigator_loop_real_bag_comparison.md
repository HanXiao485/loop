# Real-Bag Comparison: Original vs Real-Time TF Tracking

Executed on 2026-12-02, branch `feature/rtk`, with no commit or push.
**Result: the recorded data confirms the frozen-map waypoint drift problem,
but the current refactor does not complete the recorded mission.** The full
replay rejects its first normal target; a separate task-window replay enters
execution and is then cancelled by real TF freshness failures. Neither result
establishes improved aircraft tracking accuracy.

## Inputs and Comparison Method

| Item | Actual value |
| --- | --- |
| Bag | `/home/nv/ROS1/ifc_plus/rosbag/tq_2026-12-02-14-46-52.bag` |
| Size and duration | 75,350,047,298 bytes; 163.708441 s |
| Original baseline | `67c67421c2c913d1caebfa774d72b699d3e0f193` |
| New version | Uncommitted worktree; source and binary SHA256 in each comparison JSON |
| Full run | 0-163.708441 s; started `2026-12-02T13:12:41Z` |
| Diagnostic window | 115.8-120.5 s; started `2026-12-02T13:09:59Z` |
| Tracking and output | `positon_planner`, `control_mode=1`, 50 Hz, 0.5 m/s |
| Frames | Planning `camera_init`; control/feedback `map` |
| Selection | ID 404 once, at 116.387049 s |

Original publisher/navigator sources and the original planner header were
extracted from Git and compiled separately, without replacing current nodes.
Both variants received the same recorded inputs on an isolated loopback ROS
master, using `/use_sim_time=true`, original message timestamps and 1x pacing.
Outputs were remapped and MAVROS services were fake. Both runs made zero mode
or arming service calls. Test-owned nodes and masters were stopped.

**Obstacle checking was explicitly disabled for both variants because the bag
contains no `/map_obstacle`.** All TF/feedback safety limits were retained:
TF age 0.2 s, feedback age 0.5 s, ready heartbeat 1.0 s, translation step 0.5 m,
rotation step 0.35 rad and outgoing position step 0.75 m. This is not obstacle
avoidance validation. Both navigators used the current YAML for common settings;
the old node ignores new TF parameters. Each publisher used its respective YAML,
with three samples and one publication per selection. Exact parameters are
recorded in the JSON evidence.

Only control records and paths were loaded, not images or point clouds. The
input contains 1633 `map -> camera_init` transforms, 4896 map-frame poses,
1635 ready messages (all true), and 870 selected planner paths of 40 poses each.
The recorded state changes from POSCTL to OFFBOARD around 121.4 s. Recorded
waypoint lists and setpoints were analysis references, never active replay
inputs. The original output header says `local`; its numbers are treated as
map-valued according to this pipeline, not as a separately validated TF frame.

This is an **open-loop command comparison**. The feedback is the original
aircraft's recorded motion and cannot respond to either program's replayed
commands. Mission state changes describe processing of that feedback, not
successful new flight control. Hardware, MAVROS ENU/NED installation behavior,
body extrinsics and alignment accuracy against independent ground truth remain
unverified.

## Measured Coordinate Effect

The alignment translation relative to its first value reaches **1.617197 m**;
rotation reaches **4.805184 degrees**. Successive translation changes reach
0.173225 m, below the 0.5 m jump limit, so cumulative drift matters even without
a single excessive transform step.

The original full-run publisher regenerated the recorded map waypoint XYZ
**exactly** (maximum absolute difference 0 m); recorded yaw values also agree.
Its map list stays frozen while later TF updates change where those points
appear relative to the planning scene. Comparing that list expressed through
each later inverse TF with the new publisher's cached planning list gives:

| Waypoint | Mean displacement | p95 | Maximum |
| --- | --- | --- | --- |
| 1 | 0.468397 m | 0.996623 m | 1.087324 m |
| 2 | 0.506650 m | 1.026996 m | 1.078023 m |
| 3 | 0.537652 m | 1.048225 m | 1.075905 m |

These use 467 later transforms and the **actual two publisher outputs**.
The publishers can consume slightly different path updates before publishing,
so this comparison includes that initial sampling difference. As a separate
transform-only reference, inferring the initial planning list from the recorded
map list gives maxima 1.081007, 1.072702 and 1.076052 m. Both calculations show
about 1.08 m of old waypoint displacement relative to the LIO scene.

The new publisher stores planning coordinates and visualizes them in
`camera_init`. The zero line in the drift figure means a fixed coordinate
cache, **not zero tracking error**. In the full replay the new controller never
publishes a normal tracking target, so this geometric result cannot establish
an improved flown trajectory.

## Full Replay: Task Startup Fails

| Observation | Original | New |
| --- | --- | --- |
| Waypoint publication | 116.630638 s, map-valued | 116.598991 s, planning-valued |
| Raw messages after selection | 2366 over 47.301273 s | 0 |
| Task state progression | Execute/action/complete, then wait at 156.513486 s | No normal state publications; early returns on gating/fault |
| Pose hold messages after selection | 0 | 2100, all at one fixed map position |
| First actual hold publication | None | 121.418088 s, after recorded OFFBOARD |

The first recorded new-node fault is at 0.176016 s:
`TF timestamp stale, zero or future`. An early wait/fault path captures a
control-frame hold and makes it the outgoing continuity baseline even though
the recorded vehicle is still in POSCTL, where that hold is not published.
The recorded vehicle then moves about 7.6 m before the task selection.

Selection is authorized at 116.393082 s. The task's first normal target, based
on the current feedback, is rejected at 116.619073 s with
`outgoing position target discontinuity`. `beginMission()` resets feedforward
history but retains the old outgoing position baseline. The new task clears
the prior hold flag, then rejection captures a fresh fixed hold near the task
start. When the recorded vehicle later enters OFFBOARD, the node publishes:

```text
map XYZ = (-6.8164777756, -0.6351210475, 3.3190994263)
hold extent in X/Y/Z = (0, 0, 0) m
```

Thus the full-run behavior is **FAIL for starting and completing the task**.
The safety rejection is observable, but retaining a never-published position
baseline across externally controlled movement blocks a legitimate new task.
No protection was relaxed and no production fix was applied in this comparison.

The original's largest raw position change is 7.607155 m. It occurs at
116.654225-116.672313 s, from an unstamped `(0,0,0)` waiting target to the
current vehicle position. It is an initialization discontinuity, not a steady
tracking step. Original p95 step after selection is 0.011003 m. These command
differences must not be presented as measured aircraft motion or a fair
steady-state tracking improvement.

## Diagnostic Window: Starts, Then TF Cancels

Both programs were newly started at 115.8 s and bootstrapped with the latest
original pre-window TF/state/pose/RC/ready/path messages, without retiming their
headers or injecting a selection. The one original selection was then replayed.
This deliberately removes earlier hold/fault history to discriminate the full
run's startup blocker; it does not replace the full-run result.

Input connections were confirmed before playback. An initial harness attempt
delivered RC too late and only produced waiting targets. Another attempt waited
for old-node state while `/clock` was frozen and timed out, because the old node
uses ROS-time sleeps. Those attempts are excluded from final evidence. In the
final run the original clock advances immediately after bootstrap, and new-node
logs confirm `Starting waypoint execution`, waypoint 0 reached, and movement
toward waypoint 1. State codes progress `1 -> 5 -> 3 -> 5 -> 2`:
WAIT, YAW, ACTION, YAW, EXECUTE.

The new node produces **86 map-frame raw commands over 1.697121 s**, with
maximum adjacent position step **0.008849 m** (p95 0.006850 m). At 118.294019 s
it cancels on `TF timestamp stale, zero or future`; the last raw command is at
118.275314 s. It does not resume the old task during the rest of the window.
No pose hold is published there because recorded state remains POSCTL.

The latest-available TF age reaches 0.209850 s in this window. In the full run,
301 of 8184 sampled ages exceed 0.2 s and sampled age reaches 0.549346 s.
These ages are reconstructed from bag TF availability at diagnostic receipt
time, not an extra field emitted by the navigator. TF bag-receipt minus header
delay itself reaches 0.915036 s, and ready remains true throughout. A queryable
cached TF and a fresh ready heartbeat therefore do not guarantee valid TF age.
Exact cancellation time can vary with callback scheduling near the 0.2 s limit.

The original window list differs from the recorded full-run list by up to
0.007344 m per XYZ component, due to the different startup TF/path availability;
only the full original replay has the exact-coordinate reproduction claim.

## Actual Runtime Measurements

Machine: aarch64, 8 logical CPUs, Linux 5.10.104-tegra, glibc 2.29. The load
average observed after these runs was `(0.33, 0.82, 0.89)`; load was not logged
continuously. Times below are milliseconds, shown as mean / p95 / maximum.

| New-node metric | Full run, 8184 samples | Task window, 234 samples |
| --- | --- | --- |
| Diagnostic frequency | 50.001199 Hz | 49.840025 Hz |
| Unique advancing-clock frequency | 50.001199 Hz | 49.626119 Hz |
| TF lookup | 0.016576 / 0.026496 / 0.135744 | 0.020446 / 0.029122 / 0.063200 |
| Feedback/output validation, conversion and publish | 0.006123 / 0.010235 / 0.130880 | 0.019540 / 0.048685 / 0.060192 |
| controlStep | 0.038014 / 0.069216 / 0.643424 | 0.059949 / 0.113606 / 0.400768 |
| Active loop, including spinOnce | 0.059666 / 0.096557 / 0.682208 | 0.084510 / 0.152930 / 0.409760 |
| Lookup attempts / exceptions | 8184 / 0 | 234 / 0 |
| Sampled active loops above 20 ms | 0 | 0 |

Lookup success does not include freshness acceptance. The full run mostly
exercises fault/wait behavior, not normal tracking computation. The original
binary has no equivalent timing instrumentation, so no CPU speedup claim is
made. Frequencies use diagnostic receipt ROS times; duplicate frozen bootstrap
times explain the window's two frequency definitions. Active-loop cost excludes
the diagnostic publish and wall-rate sleep. Pure numerical transform cost,
hard real-time guarantees and worst-case hardware service latency are untested.

## Evidence and Reproduction

| Evidence | Full run | Task window |
| --- | --- | --- |
| Figure | [PNG](../test/waypoint_navigator_loop_tf/results/real_bag_20261202_144652/comparison.png), [PDF](../test/waypoint_navigator_loop_tf/results/real_bag_20261202_144652/comparison.pdf) | [PNG](../test/waypoint_navigator_loop_tf/results/real_bag_20261202_144652_task_window/comparison.png), [PDF](../test/waypoint_navigator_loop_tf/results/real_bag_20261202_144652_task_window/comparison.pdf) |
| Metrics, state/status and hashes | [JSON](../test/waypoint_navigator_loop_tf/results/real_bag_20261202_144652/comparison.json) | [JSON](../test/waypoint_navigator_loop_tf/results/real_bag_20261202_144652_task_window/comparison.json) |
| Bag input analysis | [JSON](../test/waypoint_navigator_loop_tf/results/real_bag_20261202_144652/input_analysis.json) | Same whole-bag analysis |

Exact commands and dependencies are in the
[test README](../test/waypoint_navigator_loop_tf/README.md). The runner is
[run_bag_comparison.py](../test/waypoint_navigator_loop_tf/run_bag_comparison.py).
Both current targets were checked with the configured CMake build; original
nodes were compiled and linked independently during each replay. The script
has no editor diagnostics. PNG/PDF and JSON were regenerated from the same
completed outputs, excluding end-of-replay shutdown clock stalls. Runtime logs
and raw `outputs.json` remain in the two local output directories but are ignored
to keep compiler products and large traces out of the reviewable changes.

This round added the bag runner, artifact ignore rules, the two result sets and
this report, and updated module-local documentation. It did not change production
nodes, thresholds, the shared planner, alignment source/launch or upstream nodes.
Existing camera exposure, loop-planner height and dirty submodule changes were
preserved. The earlier synthetic report remains a historical result; its AC-06
moving-feedforward blocker remains unresolved. A zero replay exit code means
the experiment completed, not that the feature passed acceptance.

## Follow-Up Required

1. Correct the lifecycle of the outgoing continuity baseline and fixed hold at
   manual/POSCTL to OFFBOARD handover and fresh-task initialization. Validate the
   transition against commands actually published and current valid feedback;
   preserve rejection of genuine jumps and fault holds during active OFFBOARD.
   Do not simply increase 0.75 m or clear every baseline after a fault.
2. Investigate TF/LIO/MAVROS timing and publication delays using original stamps.
   Retain the 0.2 s freshness check while diagnosing why ready stays true during
   these stale intervals. Alignment implementation is outside this change scope.
3. Rerun the full bag after any controller fix, then exercise a closed-loop SITL
   scenario with verified frame semantics before assessing tracking improvement.
   Actual tracking error and flight safety remain NOT TESTED.