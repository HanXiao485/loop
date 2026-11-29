#!/bin/bash
source ~/ROS1/ifc_plus/devel/setup.sh
{
# mission_control
gnome-terminal -t "mavros" -x bash -c "roslaunch mission_control mission_control.launch ;exec bash"
sleep 3s
# tf_rviz
gnome-terminal -t "tf_rviz" -x bash -c "roslaunch mission_control tf_rviz.launch;exec bash"
sleep 3s
# flycar_joy
# rostopic pub -r 30 /flycar_joy mavros_msgs/OverrideRCIn "channels: [0, 0, 0, 0, 0, 0, 2000, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]"
# sleep 3s
# gps_to_map_state
# rostopic pub -1 /gps_to_map_state std_msgs/Int8 "data: 1"
}&

