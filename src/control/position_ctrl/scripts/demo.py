#!/usr/bin/env python

import rospy
import math
import threading
import numpy as np
from mavros_msgs.msg import WaypointList, Waypoint, State, RCIn
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Int8
from mavros_msgs.srv import SetMode, CommandBool
from tf.transformations import euler_from_quaternion, quaternion_from_euler


class WaypointNavigator:
    def __init__(self):
        rospy.init_node("waypoint_navigator", anonymous=True)

        # 参数
        self.acceptance_radius = rospy.get_param(
            "~acceptance_radius", 0.2
        )  # 水平到达半径(米)
        self.altitude_acceptance_radius = rospy.get_param(
            "~altitude_acceptance_radius", 0.2
        )  # 高度到达半径(米)
        self.yaw_tolerance = rospy.get_param("~yaw_tolerance", 0.1)  # 航向容差(弧度)
        self.rc_channel_threshold = rospy.get_param(
            "~rc_channel_threshold", 1500
        )  # RC通道阈值

        # 变量
        self.waypoints = []
        self.current_state = State()
        self.current_pose = PoseStamped()
        self.rc_channels = [0] * 18  # 初始化RC通道值
        self.waypoints_received = False
        self.in_offboard = False
        self.mission_complete = False
        self.current_wp_index = 0
        self.wp_reached = False
        self.photo_done = False
        self.photo_in_progress = False
        self.offboard_allowed = False  # RC通道7是否允许offboard模式
        self.last_offboard_state = False  # 上一次offboard状态

        # 订阅者
        rospy.Subscriber("/waypointslist", WaypointList, self.waypoints_callback)
        rospy.Subscriber("/mavros/state", State, self.state_callback)
        rospy.Subscriber(
            "/mavros/local_position/pose", PoseStamped, self.local_position_callback
        )
        rospy.Subscriber("/photo_state", Int8, self.photo_state_callback)
        rospy.Subscriber("/mavros/rc/in", RCIn, self.rc_callback)

        # 发布者
        self.local_pos_pub = rospy.Publisher(
            "/mavros/setpoint_position/local", PoseStamped, queue_size=10
        )
        self.photo_mode_pub = rospy.Publisher("/photo_mode", Int8, queue_size=10)

        # 服务客户端
        rospy.wait_for_service("/mavros/set_mode")
        rospy.wait_for_service("/mavros/cmd/arming")
        self.set_mode_client = rospy.ServiceProxy("/mavros/set_mode", SetMode)
        self.arming_client = rospy.ServiceProxy("/mavros/cmd/arming", CommandBool)

        rospy.loginfo("Waypoint Navigator initialized with RC safety protection")

    def waypoints_callback(self, msg):
        self.waypoints = msg.waypoints
        self.waypoints_received = True
        rospy.loginfo("Received %d waypoints", len(self.waypoints))

    def state_callback(self, msg):
        self.current_state = msg
        self.in_offboard = self.current_state.mode == "OFFBOARD"

    def local_position_callback(self, msg):
        self.current_pose = msg

    def photo_state_callback(self, msg):
        if msg.data == 1 and self.photo_in_progress:
            self.photo_done = True
            self.photo_in_progress = False
            rospy.loginfo("Photo completed")

    def rc_callback(self, msg):
        # 更新RC通道值
        self.rc_channels = msg.channels

        # 检查RC通道7是否允许offboard模式
        # 通道索引从0开始，通道7是第8个通道
        if len(self.rc_channels) > 7:
            # 通道7值高于阈值表示允许offboard模式
            self.offboard_allowed = self.rc_channels[7] > self.rc_channel_threshold

            # 记录状态变化
            if self.offboard_allowed != self.last_offboard_state:
                if self.offboard_allowed:
                    rospy.loginfo("RC channel 7 HIGH - Offboard mode allowed")
                else:
                    rospy.loginfo("RC channel 7 LOW - Offboard mode disabled")
                    # 如果offboard不再允许，尝试切换回手动模式
                    if self.in_offboard:
                        self.set_mode("MANUAL")
                self.last_offboard_state = self.offboard_allowed

    def get_current_yaw(self):
        """从四元数姿态中提取当前偏航角"""
        orientation = self.current_pose.pose.orientation
        (roll, pitch, yaw) = euler_from_quaternion(
            [orientation.x, orientation.y, orientation.z, orientation.w]
        )
        return yaw

    def set_mode(self, mode):
        try:
            response = self.set_mode_client(0, mode)
            if response.mode_sent:
                rospy.loginfo("%s mode enabled", mode)
                return True
            else:
                rospy.logerr("Failed to set %s mode", mode)
                return False
        except rospy.ServiceException as e:
            rospy.logerr("Service call failed: %s", e)
            return False

    def arm_vehicle(self, arm):
        try:
            response = self.arming_client(arm)
            if response.success:
                rospy.loginfo("Vehicle %s", "armed" if arm else "disarmed")
                return True
            else:
                rospy.logerr("Failed to %s vehicle", "arm" if arm else "disarm")
                return False
        except rospy.ServiceException as e:
            rospy.logerr("Service call failed: %s", e)
            return False

    def check_waypoint_reached(self):
        """检查是否到达航点（包括位置和航向）"""
        if self.current_wp_index >= len(self.waypoints):
            return False

        wp = self.waypoints[self.current_wp_index]

        # 检查局部位置
        x_diff = abs(self.current_pose.pose.position.x - wp.x_lat)
        y_diff = abs(self.current_pose.pose.position.y - wp.y_long)
        z_diff = abs(self.current_pose.pose.position.z - wp.z_alt)

        horizontal_dist = math.sqrt(x_diff * x_diff + y_diff * y_diff)

        # 检查位置是否到达
        position_reached = (
            horizontal_dist < self.acceptance_radius
            and z_diff < self.altitude_acceptance_radius
        )

        # 检查航向是否到达（如果航点指定了航向）
        yaw_reached = True
        if wp.param4 != 0.0:  # param4包含目标航向
            current_yaw = self.get_current_yaw()
            yaw_diff = abs(current_yaw - wp.param4)
            # 处理角度环绕（0和2π是相同的）
            yaw_diff = min(yaw_diff, 2 * math.pi - yaw_diff)
            yaw_reached = yaw_diff < self.yaw_tolerance
            rospy.logdebug(
                "Current yaw: %.2f, Target yaw: %.2f, Diff: %.2f, Tolerance: %.2f",
                current_yaw,
                wp.param4,
                yaw_diff,
                self.yaw_tolerance,
            )

        return position_reached and yaw_reached

    def publish_setpoint(self):
        if self.current_wp_index >= len(self.waypoints):
            return

        wp = self.waypoints[self.current_wp_index]

        target = PoseStamped()
        target.header.stamp = rospy.Time.now()
        target.header.frame_id = "local"

        target.pose.position.x = wp.x_lat
        target.pose.position.y = wp.y_long
        target.pose.position.z = wp.z_alt

        # 设置偏航角
        if wp.param4 != 0.0:
            q = quaternion_from_euler(0, 0, wp.param4)
            target.pose.orientation.x = q[0]
            target.pose.orientation.y = q[1]
            target.pose.orientation.z = q[2]
            target.pose.orientation.w = q[3]
        else:
            target.pose.orientation.w = 1.0

        self.local_pos_pub.publish(target)

    def execute_waypoint_action(self, action_type, stay_time):
        if action_type == 1:  # 无动作
            rospy.loginfo("No action at waypoint %d", self.current_wp_index)
            rospy.sleep(stay_time)
            return True

        elif action_type == 2:  # 等待
            rospy.loginfo(
                "Waiting for %.1f seconds at waypoint %d",
                stay_time,
                self.current_wp_index,
            )
            rospy.sleep(stay_time)
            return True

        elif action_type == 3:  # 拍照
            rospy.loginfo("Taking picture at waypoint %d", self.current_wp_index)
            self.photo_in_progress = True
            self.photo_done = False

            # 发布拍照指令
            photo_cmd = Int8()
            photo_cmd.data = 1
            self.photo_mode_pub.publish(photo_cmd)

            # 等待拍照完成或超时
            timeout = rospy.Time.now() + rospy.Duration(stay_time)
            while (
                not self.photo_done
                and rospy.Time.now() < timeout
                and not rospy.is_shutdown()
            ):
                # 检查RC通道7是否仍然允许offboard
                if not self.offboard_allowed:
                    rospy.logwarn("Offboard disabled during photo operation")
                    return False
                rospy.sleep(0.1)

            if self.photo_done:
                rospy.loginfo("Photo completed successfully")
                return True
            else:
                rospy.logwarn("Photo timed out after %.1f seconds", stay_time)
                return False

        else:
            rospy.logwarn(
                "Unknown action type %d at waypoint %d",
                action_type,
                self.current_wp_index,
            )
            rospy.sleep(stay_time)
            return True

    def run(self):
        rate = rospy.Rate(20)  # 20 Hz

        # 等待FCU连接
        while not rospy.is_shutdown() and not self.current_state.connected:
            rate.sleep()

        # 发送一些初始设置点以启动OFFBOARD模式
        for i in range(100):
            if rospy.is_shutdown():
                return

            init_pos = PoseStamped()
            init_pos.header.stamp = rospy.Time.now()
            init_pos.pose.position = self.current_pose.pose.position
            init_pos.pose.orientation.w = 1.0
            self.local_pos_pub.publish(init_pos)
            rate.sleep()

        # 主循环
        while not rospy.is_shutdown():
            # 检查RC通道7是否允许offboard模式
            if not self.offboard_allowed:
                rospy.loginfo_throttle(
                    5, "Waiting for RC channel 7 to allow offboard mode..."
                )
                rate.sleep()
                continue

            if not self.waypoints_received:
                rospy.loginfo_throttle(5, "Waiting for waypoints...")
                rate.sleep()
                continue

            if len(self.waypoints) == 0:
                rospy.logwarn("Waypoints list is empty")
                rate.sleep()
                continue

            # 切换到OFFBOARD模式并解锁
            if not self.in_offboard:
                if self.set_mode("OFFBOARD") and self.arm_vehicle(True):
                    self.in_offboard = True

            # 检查任务是否完成
            if self.mission_complete:
                rospy.loginfo("Mission complete, landing...")
                self.set_mode("AUTO.LAND")
                rate.sleep()
                continue

            # 检查是否到达当前航点
            if not self.wp_reached and self.check_waypoint_reached():
                self.wp_reached = True
                wp = self.waypoints[self.current_wp_index]

                # 获取停留时间和动作类型
                stay_time = wp.param3  # param3包含停留时间
                action_type = wp.param1  # param1包含动作类型

                rospy.loginfo(
                    "Waypoint %d reached, executing action %d",
                    self.current_wp_index,
                    action_type,
                )

                # 在单独的线程中执行航点动作，以便继续发布设置点
                def action_thread():
                    success = self.execute_waypoint_action(action_type, stay_time)

                    # 动作完成后移动到下一个航点
                    if success:
                        self.current_wp_index += 1
                        self.wp_reached = False

                        if self.current_wp_index >= len(self.waypoints):
                            self.mission_complete = True
                            rospy.loginfo("All waypoints completed")
                        else:
                            rospy.loginfo(
                                "Moving to waypoint %d", self.current_wp_index
                            )

                # 启动动作线程
                thread = threading.Thread(target=action_thread)
                thread.daemon = True
                thread.start()

            # 发布当前目标位置
            self.publish_setpoint()

            rate.sleep()


if __name__ == "__main__":
    try:
        navigator = WaypointNavigator()
        navigator.run()
    except rospy.ROSInterruptException:
        pass
