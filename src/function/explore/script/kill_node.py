#!/usr/bin/env python

import rospy
from std_msgs.msg import Bool
import os


def kill_callback(data):
    if data.data:
        rospy.sleep(2)
        # Killing the explore node
        os.system("rosnode kill /explore /slam_gmapping /tf_main /rviz1 /base_to_laser")
        rospy.loginfo("explore node killed.")
        pub = rospy.Publisher("/explore_stop", Bool, queue_size=1)
        explore_stop = 1
        # pub.publish(explore_stop)

        # Wait for a short period to ensure the node is terminated
        rospy.sleep(2)


def start_callback(data):
    if data.data:
        os.system("roslaunch explore_lite explore_all.launch")
        rospy.loginfo("explore node started.")


def main():
    rospy.init_node("explore_controller", anonymous=True)
    rospy.set_param("/rosconsole/log_level", "info")

    # Subscribe to the /kill_explore topic
    # explore_stop_car kill_explore
    rospy.Subscriber("/explore_stop", Bool, kill_callback)
    rospy.Subscriber("/explore_start_car", Bool, start_callback)

    rospy.loginfo(
        "explore_controller node is now active, waiting for restart commands..."
    )
    rospy.spin()


if __name__ == "__main__":
    try:
        main()
    except rospy.ROSInterruptException:
        pass
