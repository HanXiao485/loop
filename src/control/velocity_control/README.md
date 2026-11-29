# velocity_control

This package forwards continuous velocity commands to the MAVROS velocity setpoint topic.

## Interfaces

- Input: `geometry_msgs/Twist`, default `/cmd_vel`
- Output: `geometry_msgs/TwistStamped`, default `/mavros/setpoint_velocity/cmd_vel`
- Default publish rate: 50 Hz
- Default command timeout: 0.5 seconds

The most recent command is republished until a newer command arrives. After the timeout,
the node publishes a zero velocity command. Set `command_timeout` to `0` to disable this
protection. The node does not arm the vehicle or change its flight mode.

## Start

```bash
source /opt/ros/noetic/setup.bash
source /home/han/loop/devel/setup.bash
roslaunch velocity_control velocity_control.launch
```

For example, publish a forward velocity of 0.5 m/s:

```bash
rostopic pub -r 50 /cmd_vel geometry_msgs/Twist \
  '{linear: {x: 0.5, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}'
```

Launch arguments can override the topics, rate, timeout, and frame ID:

```bash
roslaunch velocity_control velocity_control.launch \
  command_topic:=/my_cmd_vel publish_rate:=50 command_timeout:=0.5
```