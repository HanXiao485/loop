# siyi_gimbal_ros C++ edition

ROS1 C++ driver for SIYI ZR10/ZR30/ZT-series gimbal cameras using the SIYI SDK protocol over UDP or TTL UART.

This is the C++ rewrite of the Python `siyi_gimbal_ros_fixed_udp_ack` package. It keeps the same ROS interface names:

- Node: `/siyi_gimbal/driver`
- Topics: `/siyi_gimbal/attitude`, `/siyi_gimbal/status`, `/siyi_gimbal/zoom`, `/siyi_gimbal/feedback`, `/siyi_gimbal/connection_state`
- Commands: `/siyi_gimbal/cmd_vel`, `/siyi_gimbal/cmd_angle`
- Services: `/siyi_gimbal/center`, `/siyi_gimbal/set_angle`, `/siyi_gimbal/set_zoom`, `/siyi_gimbal/set_mode`, `/siyi_gimbal/manual_move`, `/siyi_gimbal/auto_focus`, `/siyi_gimbal/request_status`, `/siyi_gimbal/set_utc_now`, `/siyi_gimbal/take_photo`, `/siyi_gimbal/toggle_record`

Important compatibility behavior from the fixed Python version is preserved:

1. UDP ACK frames are matched by `SEQ` first, then by `CMD_ID` if the gimbal firmware does not echo the request `SEQ`.
2. Request/ACK transactions are serialized to avoid ACK stealing between background polling and service calls.
3. `CMD_ID 0x0A` config/status ACK accepts both 6-byte and 7-byte payloads.

## Build

Back up or remove the old Python package first if it has the same package name:

```bash
cd ~/ROS1/ifc_plus/src
mv siyi_gimbal_ros siyi_gimbal_ros_python_backup
unzip /path/to/siyi_gimbal_ros_cpp.zip

cd ~/ROS1/ifc_plus
source /opt/ros/noetic/setup.bash
catkin_make
source devel/setup.bash
```

Dependencies are normal ROS1 C++ dependencies:

```bash
sudo apt install ros-noetic-roscpp ros-noetic-std-msgs ros-noetic-std-srvs ros-noetic-geometry-msgs ros-noetic-message-generation ros-noetic-message-runtime
```

No `python3-serial` dependency is needed in this C++ version. UART is implemented using POSIX `termios`.

## Run

UDP:

```bash
roslaunch siyi_gimbal_ros siyi_gimbal_udp.launch udp_ip:=192.168.144.25 udp_port:=37260
```

Serial/UART:

```bash
roslaunch siyi_gimbal_ros siyi_gimbal_serial.launch serial_port:=/dev/ttyUSB0 baudrate:=115200
```

## Test

```bash
rostopic echo /siyi_gimbal/attitude
rosservice call /siyi_gimbal/request_status
rosservice call /siyi_gimbal/set_angle "yaw: 0.0
pitch: -10.0"
rosservice call /siyi_gimbal/center
```

Manual velocity control:

```bash
rostopic pub -1 /siyi_gimbal/cmd_vel geometry_msgs/Twist \
'{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 20.0, z: 0.0}}'

rostopic pub -1 /siyi_gimbal/cmd_vel geometry_msgs/Twist \
'{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}'
```

## Notes

- `set_angle` sends yaw/pitch absolute angle commands. Use `/siyi_gimbal/attitude` to confirm final arrival because the service response is an ACK/current-angle snapshot, not a guarantee that motion has settled.
- For precise landing/inspection tasks, use a simple closed loop: send target angle, monitor `/siyi_gimbal/attitude`, and proceed only when angle error and angular velocity are small.
- If service calls time out while `/siyi_gimbal/attitude` still publishes, enable debug:

```bash
roslaunch siyi_gimbal_ros siyi_gimbal_udp.launch debug:=true
```

If your launch file does not expose `debug` as an arg, edit the launch param directly.
