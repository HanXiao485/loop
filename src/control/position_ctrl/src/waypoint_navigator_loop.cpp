#include "std_msgs/Bool.h"
#include <ros/ros.h>
#include <math.h>
#include <mavros_msgs/WaypointList.h>
#include <mavros_msgs/Waypoint.h>
#include <mavros_msgs/State.h>
#include <mavros_msgs/RCIn.h>
#include <mavros_msgs/PositionTarget.h>
#include <nav_msgs/OccupancyGrid.h>
#include <geometry_msgs/PoseStamped.h>
#include <std_msgs/Int8.h>
#include <std_msgs/Int32.h>
#include <std_msgs/String.h>
#include <std_msgs/Float64MultiArray.h>
#include <ros/callback_queue.h>
#include <tf2_ros/transform_listener.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/CommandBool.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <thread>
#include <functional>
#include <Eigen/Dense>
#include <cmath>
#include <algorithm>
#include <memory>
#include <vector>
#include "position_ctrl/velocity_planner.hpp"
#include "position_ctrl/waypoint_tf_cycle.hpp"

// 定义避障检测区域参数
struct ObstacleCheckArea
{
    double length;         // 检测区域长度（前方距离）
    double width;          // 检测区域宽度
    double safety_margin;  // 安全边界

    ObstacleCheckArea(double l = 0.8, double w = 0.5, double margin = 0.0)
        : length(l), width(w), safety_margin(margin)
    {
    }
};

class WaypointNavigator
{
public:
    double PI = 3.1415926;
    // 状态定义
    enum State
    {
        STATE_MANUAL = 0,
        STATE_AUTO_WAIT_WAYPOINTS = 1,
        STATE_AUTO_EXECUTE_WAYPOINT = 2,
        STATE_AUTO_PERFORM_ACTION = 3,
        STATE_AUTO_MISSION_COMPLETE = 4,
        YAW_ADJUST = 5,
        EMERGENCY_STOP = 6,
        WAYPOINT_REACHED = 7,
        TAKEOFF = 8,
        LAND = 9
    };

    // ROS节点句柄
    ros::NodeHandle nh;

    // 参数
    double acceptance_radius;
    double altitude_acceptance_radius;
    double yaw_tolerance;
    double yaw_setp;
    int rc_channel_threshold;
    bool is_land_;
    int control_mode_;
    double max_velocity_;
    double max_acceleration_;
    double max_deceleration_;
    double px4_kp_;
    int control_rate_;
    double default_velocity_;
    double check_width;
    double check_length;
    double check_safety_margin;
    double check_distance_margin;
    double rotate_angle_threshold;
    ObstacleCheckArea check_area;
    bool emergency_stop_switch;
    double distance_to_target_threshold_;
    std::string waypoint_tracking_mode_;
    double pure_pursuit_max_acceleration_;

    ros::CallbackQueue waypoint_queue_;

    // 订阅者
    ros::Subscriber waypoints_sub;
    ros::Subscriber state_sub;
    ros::Subscriber local_pos_sub;
    ros::Subscriber photo_state_sub;
    ros::Subscriber rc_sub;
    ros::Subscriber base_link_map_sub;
    ros::Subscriber alignment_sub_;
    bool require_alignment_ready_ = true;
    bool alignment_ready_ = false;
    bool alignment_hold_ = false;
    ros::WallTime alignment_wall_;
    geometry_msgs::PoseStamped alignment_hold_pose_;
    waypoint_tf::Cycle tf_cycle_;
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;
    ros::Subscriber selection_sub_;
    ros::Publisher tf_status_pub_;
    ros::Publisher tf_timing_pub_;
    geometry_msgs::PoseStamped raw_control_pose_;
    ros::WallTime feedback_wall_;
    bool control_healthy_ = false;
    bool mission_accepting_ = false;
    bool waypoint_authorized_ = false;
    ros::WallTime waypoint_authorized_wall_;
    bool planning_target_valid_ = false;
    double lookup_ms_ = 0.0;
    double conversion_ms_ = 0.0;
    bool lookup_attempted_ = false;
    bool lookup_failed_ = false;
    bool land_requested_ = false;

    // 发布者
    ros::Publisher local_pos_pub;
    ros::Publisher setpoint_raw_local_pub;
    ros::Publisher photo_mode_pub;
    ros::Publisher waypoint_stop_pub;
    ros::Publisher waypoint_map_pub;
    ros::Publisher nav_state_pub;

    // 服务客户端
    ros::ServiceClient set_mode_client;
    ros::ServiceClient arming_client;

    // 变量
    mavros_msgs::WaypointList waypoints;
    mavros_msgs::Waypoint last_waypoint_;
    mavros_msgs::State current_state;
    geometry_msgs::PoseStamped current_pose;
    geometry_msgs::PoseStamped target_pose;
    geometry_msgs::PoseStamped hover_pose;
    mavros_msgs::PositionTarget target_raw;
    mavros_msgs::PositionTarget last_target_raw_;
    nav_msgs::OccupancyGrid grid_map;
    int rc_channels;
    bool waypoints_received;
    bool in_offboard;
    int current_wp_index;
    bool wp_reached;
    bool photo_done;
    bool photo_in_progress;
    bool hover_flag;
    bool adjust_yaw = false;
    int8_t nav_state_;
    int8_t last_nav_state_;
    std::unique_ptr<VelocityPlanner> velocity_planner_ptr;
    bool waypoint_initialized_;
    bool smooth_traj_initialized_;
    int smooth_traj_wp_index_;
    ros::Time smooth_traj_start_time_;
    double smooth_traj_duration_;
    Eigen::Vector3d smooth_traj_start_pos_;
    Eigen::Vector3d smooth_traj_end_pos_;

    // 添加非阻塞式动作所需的状态变量
    bool action_in_progress;
    int current_action_type;
    float current_action_stay_time;
    ros::Time action_start_time;

    // 状态机变量
    State state, last_state_;
    bool auto_mode_requested;

public:
    WaypointNavigator(ros::NodeHandle nh_)
        : nh(nh_)
        , tf_listener_(tf_buffer_)
        , velocity_planner_ptr(nullptr)
        , acceptance_radius(0.2)
        , altitude_acceptance_radius(0.2)
        , yaw_tolerance(0.1)
        , yaw_setp(0.01)
        , rc_channel_threshold(1500)
        , waypoints_received(false)
        , in_offboard(false)
        , current_wp_index(0)
        , wp_reached(false)
        , photo_done(false)
        , photo_in_progress(false)
        , action_in_progress(false)
        , current_action_type(0)
        , current_action_stay_time(0.0)
        , state(STATE_MANUAL)
        , auto_mode_requested(false)
        , is_land_(false)
        , control_mode_(0)
        , max_velocity_(3.0)
        // , max_acceleration_(5.0)
        // , control_rate_(50)
        // , default_velocity_(1.0)
        , hover_flag(true)
        , smooth_traj_initialized_(false)  //防止轨迹短时出现二次规划
        , smooth_traj_wp_index_(-1)
        , smooth_traj_duration_(0.0)
        , waypoint_initialized_(false)
    {
        // 获取参数
        nh.param("acceptance_radius", acceptance_radius, 0.2);
        ROS_INFO("acceptance_radius: %f", acceptance_radius);
        nh.param("altitude_acceptance_radius", altitude_acceptance_radius, 0.2);
        ROS_INFO("altitude_acceptance_radius: %f", altitude_acceptance_radius);
        nh.param("yaw_tolerance", yaw_tolerance, 0.1);
        ROS_INFO("yaw_tolerance: %f", yaw_tolerance);
        nh.param("yaw_setp", yaw_setp, 0.1);
        ROS_INFO("yaw_setp: %f", yaw_setp);
        nh.param("rc_channel_threshold", rc_channel_threshold, 1700);
        ROS_INFO("rc_channel_threshold: %d", rc_channel_threshold);
        nh.param("is_land", is_land_, false);
        ROS_INFO("is_land: %d", is_land_);
        nh.param("control_mode", control_mode_, 0);
        ROS_INFO("control_mode: %d", control_mode_);
        nh.param("position_ctrl/max_velocity", max_velocity_, 3.0);
        ROS_INFO("position_ctrl/max_velocity: %f", max_velocity_);
        nh.param("position_ctrl/max_acceleration", max_acceleration_, 1.0);
        ROS_INFO("position_ctrl/max_acceleration: %f", max_acceleration_);
        nh.param("position_ctrl/max_deceleration", max_deceleration_, 1.0);
        ROS_INFO("position_ctrl/max_deceleration: %f", max_deceleration_);
        nh.param("position_ctrl/px4_kp", px4_kp_, 1.0);
        ROS_INFO("position_ctrl/px4_kp: %f", px4_kp_);
        nh.param("position_ctrl/control_rate", control_rate_, 50);
        ROS_INFO("position_ctrl/control_rate: %d", control_rate_);
        nh.param("position_ctrl/default_velocity", default_velocity_, 1.0);
        ROS_INFO("position_ctrl/default_velocity: %f", default_velocity_);
        nh.param("check_width", check_width, 0.8);
        ROS_INFO("check_width: %f", check_width);
        nh.param("check_length", check_length, 1.2);
        ROS_INFO("check_length: %f", check_length);
        nh.param("check_safety_margin", check_safety_margin, 0.0);
        ROS_INFO("check_safety_margin: %f", check_safety_margin);
        nh.param("check_distance_margin", check_distance_margin, 0.5);
        ROS_INFO("check_distance_margin: %f", check_distance_margin);
        nh.param("rotate_angle_threshold", rotate_angle_threshold, 0.1);
        ROS_INFO("rotate_angle_threshold: %f", rotate_angle_threshold);
        nh.param("emergency_stop_switch", emergency_stop_switch, true);
        ROS_INFO("emergency_stop_switch: %d", emergency_stop_switch);
        nh.param("distance_to_target_threshold", distance_to_target_threshold_, 0.5);
        ROS_INFO("distance_to_target_threshold: %f", distance_to_target_threshold_);
        nh.param("waypoint_tracking_mode", waypoint_tracking_mode_, std::string("pure_pursuit"));
        ROS_INFO("waypoint_tracking_mode: %s", waypoint_tracking_mode_.c_str());
        nh.param("position_ctrl/pure_pursuit_max_acceleration", pure_pursuit_max_acceleration_,
                 20.0);
        ROS_INFO("position_ctrl/pure_pursuit_max_acceleration: %f", pure_pursuit_max_acceleration_);

        check_area = ObstacleCheckArea(check_length, check_width, check_safety_margin);

        init_params();
        tf_cycle_.config.load(nh);
        require_alignment_ready_ = tf_cycle_.config.require_ready;
        if (control_rate_ <= 0 || !std::isfinite(default_velocity_) || default_velocity_ <= 0.0 ||
            (control_mode_ != 0 && control_mode_ != 1) ||
            (waypoint_tracking_mode_ != "pure_pursuit" &&
             waypoint_tracking_mode_ != "mission_planner" &&
             waypoint_tracking_mode_ != "positon_planner"))
            throw std::invalid_argument("invalid control rate or navigation mode");
        target_raw.header.frame_id = tf_cycle_.config.planning_frame;
        alignment_sub_ = nh.subscribe(tf_cycle_.config.ready_topic, 1,
                          &WaypointNavigator::alignmentCallback, this);
        selection_sub_ = nh.subscribe("/selected_cluster_id", 1,
                          &WaypointNavigator::selectionCallback, this);
        tf_status_pub_ = nh.advertise<std_msgs::String>("tf_status", 1, true);
        tf_timing_pub_ = nh.advertise<std_msgs::Float64MultiArray>("tf_timing", 10);

        // 初始化订阅者
        ros::NodeHandle waypoint_node(nh);
        waypoint_node.setCallbackQueue(&waypoint_queue_);
        waypoints_sub = waypoint_node.subscribe("/waypointslist", 1,
                                              &WaypointNavigator::waypointsCallback, this);
        state_sub = nh.subscribe("/mavros/state", 10, &WaypointNavigator::stateCallback, this);
        local_pos_sub = nh.subscribe("/mavros/local_position/pose", 10,
                                     &WaypointNavigator::localPositionCallback, this);
        photo_state_sub =
            nh.subscribe("/photo_state", 10, &WaypointNavigator::photoStateCallback, this);
        rc_sub = nh.subscribe("/mavros/rc/in", 10, &WaypointNavigator::rcCallback, this);
        base_link_map_sub =
            nh.subscribe("/map_obstacle", 10, &WaypointNavigator::baseLinkMapCallback, this);

        // 初始化发布者
        local_pos_pub =
            nh.advertise<geometry_msgs::PoseStamped>("/mavros/setpoint_position/local", 10);
        setpoint_raw_local_pub =
            nh.advertise<mavros_msgs::PositionTarget>("/mavros/setpoint_raw/local", 10);
        photo_mode_pub = nh.advertise<std_msgs::Int8>("/photo_mode", 10);
        waypoint_stop_pub = nh.advertise<std_msgs::Bool>("/waypoint_stop", 10);
        waypoint_map_pub = nh.advertise<nav_msgs::OccupancyGrid>("/map_waypoint", 10);
        nav_state_pub = nh.advertise<std_msgs::Int8>("/nav_state", 10);

        // 初始化服务客户端
        set_mode_client = nh.serviceClient<mavros_msgs::SetMode>("/mavros/set_mode");
        arming_client = nh.serviceClient<mavros_msgs::CommandBool>("/mavros/cmd/arming");

        nav_state_ = 0;  // MANUAL
        std_msgs::Int8 nav_state_pub_msg;
        nav_state_pub_msg.data = nav_state_;
        nav_state_pub.publish(nav_state_pub_msg);
        last_nav_state_ = nav_state_;
        ROS_INFO("Waypoint Navigator initialized with state machine");
    }

    ~WaypointNavigator() {}

    void init_params()
    {
        target_raw.coordinate_frame = mavros_msgs::PositionTarget::FRAME_LOCAL_NED;
        target_raw.header.frame_id = "local";
        target_raw.type_mask =
            mavros_msgs::PositionTarget::IGNORE_VX + mavros_msgs::PositionTarget::IGNORE_VY +
            mavros_msgs::PositionTarget::IGNORE_VZ + mavros_msgs::PositionTarget::IGNORE_AFX +
            mavros_msgs::PositionTarget::IGNORE_AFY + mavros_msgs::PositionTarget::IGNORE_AFZ +
            mavros_msgs::PositionTarget::FORCE + mavros_msgs::PositionTarget::IGNORE_YAW_RATE;
    }

    void waypointsCallback(const mavros_msgs::WaypointList::ConstPtr& msg)
    {
        const double trigger_age = (ros::WallTime::now() - waypoint_authorized_wall_).toSec();
        if (!control_healthy_ || !waypoint_authorized_ || waypoint_authorized_wall_.isZero() ||
            trigger_age < 0.0 || trigger_age > tf_cycle_.config.task_trigger_timeout)
        {
            waypoint_authorized_ = false;
            ROS_WARN("Rejecting waypoints: healthy control and a fresh selection are required");
            return;
        }
        waypoint_authorized_ = false;
        if (msg->waypoints.empty()) return;
        for (const auto& waypoint : msg->waypoints) {
            if (!std::isfinite(waypoint.x_lat) || !std::isfinite(waypoint.y_long) ||
                !std::isfinite(waypoint.z_alt) || !std::isfinite(waypoint.param4) ||
                !std::isfinite(waypoint.param1) || !std::isfinite(waypoint.param3)) return;
        }
        waypoints = *msg;
        mission_accepting_ = true;
        tf_cycle_.beginMission();
        current_wp_index = 0;
        smooth_traj_initialized_ = false;
        waypoint_initialized_ = false;
        velocity_planner_ptr.reset();
        action_in_progress = false;
        state = auto_mode_requested ? STATE_AUTO_WAIT_WAYPOINTS : STATE_MANUAL;
        // for (auto& waypoint : waypoints.waypoints)
        // {
        //     waypoint.x_lat = -waypoint.x_lat;
        //     waypoint.y_long = -waypoint.y_long;
        // }
        waypoints_received = true;
        ROS_INFO("Received %lu waypoints", waypoints.waypoints.size());

        // // 如果处于等待航点状态且有航点，切换到执行状态
        // if (state == STATE_AUTO_WAIT_WAYPOINTS && waypoints.waypoints.size() > 0)
        // {
        //     state = STATE_AUTO_EXECUTE_WAYPOINT_;
        //     ROS_INFO("Waypoints received, starting mission");
        // }
    }

    void stateCallback(const mavros_msgs::State::ConstPtr& msg)
    {
        current_state = *msg;
        in_offboard = (current_state.mode == "OFFBOARD");
    }

    bool alignmentHealthy() const
    {
        return !require_alignment_ready_ || (alignment_ready_ && !alignment_wall_.isZero() &&
            (ros::WallTime::now() - alignment_wall_).toSec() < tf_cycle_.config.max_alignment_age);
    }

    void selectionCallback(const std_msgs::Int32::ConstPtr& message)
    {
        if (message->data < 0 || !control_healthy_ || !alignmentHealthy()) return;
        waypoint_authorized_ = true;
        waypoint_authorized_wall_ = ros::WallTime::now();
        std_msgs::String status;
        status.data = "selection authorized";
        tf_status_pub_.publish(status);
    }

    void alignmentCallback(const std_msgs::Bool::ConstPtr& message)
    {
        alignment_ready_ = message->data;
        alignment_wall_ = ros::WallTime::now();
    }

    void localPositionCallback(const geometry_msgs::PoseStamped::ConstPtr& msg)
    {
        raw_control_pose_ = *msg;
        feedback_wall_ = ros::WallTime::now();
    }

    void photoStateCallback(const std_msgs::Int8::ConstPtr& msg)
    {
        if (msg->data == 1 && photo_in_progress)
        {
            photo_done = true;
            photo_in_progress = false;
            ROS_INFO("Photo completed");
        }
    }

    void rcCallback(const mavros_msgs::RCIn::ConstPtr& msg)
    {
        // 更新RC通道值
        if (msg->channels.size() < 8) return;
        rc_channels = msg->channels[7];

        // 通道7值高于阈值表示请求自动模式
        auto_mode_requested = rc_channels > rc_channel_threshold;
    }

    void baseLinkMapCallback(const nav_msgs::OccupancyGrid::ConstPtr& msg)
    {
        grid_map = *msg;
    }

    double getCurrentYaw()
    {
        // 从四元数姿态中提取当前偏航角
        tf2::Quaternion q(current_pose.pose.orientation.x, current_pose.pose.orientation.y,
                          current_pose.pose.orientation.z, current_pose.pose.orientation.w);
        tf2::Matrix3x3 m(q);
        double roll, pitch, yaw;
        m.getRPY(roll, pitch, yaw);
        return yaw;
    }

    bool setMode(const std::string& mode)
    {
        mavros_msgs::SetMode srv;
        srv.request.custom_mode = mode;

        if (set_mode_client.call(srv) && srv.response.mode_sent)
        {
            ROS_INFO("%s mode enabled", mode.c_str());
            return true;
        }
        else
        {
            ROS_ERROR("Failed to set %s mode", mode.c_str());
            return false;
        }
    }

    bool armVehicle(bool arm)
    {
        mavros_msgs::CommandBool srv;
        srv.request.value = arm;

        if (arming_client.call(srv) && srv.response.success)
        {
            ROS_INFO("Vehicle %s", arm ? "armed" : "disarmed");
            return true;
        }
        else
        {
            ROS_ERROR("Failed to %s vehicle", arm ? "arm" : "disarm");
            return false;
        }
    }
    void waypoint_stop(bool stop)
    {
        std_msgs::Bool stop_msg;
        stop_msg.data = stop;
        waypoint_stop_pub.publish(stop_msg);
    }
    bool checkWaypointReached()
    {
        // 检查是否到达航点（包括位置和航向）
        if (current_wp_index >= waypoints.waypoints.size())
        {
            return false;
        }

        mavros_msgs::Waypoint wp = waypoints.waypoints[current_wp_index];

        // 检查局部位置
        double x_diff = fabs(current_pose.pose.position.x - wp.x_lat);
        double y_diff = fabs(current_pose.pose.position.y - wp.y_long);
        double z_diff = fabs(current_pose.pose.position.z - wp.z_alt);

        double horizontal_dist = sqrt(x_diff * x_diff + y_diff * y_diff);

        // 检查位置是否到达
        bool position_reached =
            (horizontal_dist < acceptance_radius) && (z_diff < altitude_acceptance_radius);

        // 检查航向是否到达（如果航点指定了航向）
        bool yaw_reached = true;
        if (wp.param4 != 0.0)
        {  // param4包含目标航向
            double current_yaw = getCurrentYaw();
            double yaw_diff = fabs(current_yaw - wp.param4);
            // 处理角度环绕（0和2π是相同的）
            yaw_diff = std::min(yaw_diff, 2 * M_PI - yaw_diff);
            yaw_reached = yaw_diff < yaw_tolerance;
        }

        return position_reached && yaw_reached;
    }

    Eigen::Vector3d boundedDirectTarget(const Eigen::Vector3d& desired) const
    {
        const Eigen::Vector3d previous(last_target_raw_.position.x,
            last_target_raw_.position.y, last_target_raw_.position.z);
        const Eigen::Vector3d delta = desired - previous;
        const double step = std::min(default_velocity_ / control_rate_,
                                     tf_cycle_.config.max_target_step * 0.5);
        return previous + delta * std::min(1.0, step / std::max(delta.norm(), 1e-9));
    }

    void publishSetpoint()
    {
        // if (current_wp_index >= waypoints.waypoints.size())
        // {
        //     return;
        // }

        mavros_msgs::Waypoint wp = waypoints.waypoints[current_wp_index];

        geometry_msgs::PoseStamped target;
        target.header.stamp = ros::Time::now();
        target.header.frame_id = tf_cycle_.config.planning_frame;

        target.pose.position.x = wp.x_lat;
        target.pose.position.y = wp.y_long;
        target.pose.position.z = wp.z_alt;
        if (control_mode_ == 0) {
            const Eigen::Vector3d position = boundedDirectTarget(get_target_pos());
            target.pose.position.x = position.x();
            target.pose.position.y = position.y();
            target.pose.position.z = position.z();
        }

        // 设置偏航角
        if (wp.param4 != 0.0)
        {
            tf2::Quaternion q;
            q.setRPY(0, 0, wp.param4);
            target.pose.orientation = tf2::toMsg(q);
        }
        else
        {
            target.pose.orientation.w = 1.0;
        }

        // local_pos_pub.publish(target);
        target_pose = target;
    }

    void publishSetpoint(geometry_msgs::PoseStamped target)
    {
        geometry_msgs::PoseStamped output;
        if (tf_cycle_.outputPose(target, output, ros::Time::now())) local_pos_pub.publish(output);
        else cancelForFault();
    }

    void pub_setpoint_raw_local(mavros_msgs::PositionTarget target)
    {
        mavros_msgs::PositionTarget output;
        if (tf_cycle_.outputRaw(target, output, ros::Time::now())) setpoint_raw_local_pub.publish(output);
        else cancelForFault();
    }

    void pub_setpoint_raw_local()
    {
        mavros_msgs::Waypoint wp = waypoints.waypoints[current_wp_index];

        mavros_msgs::PositionTarget target;
        target.header.stamp = ros::Time::now();
        target.header.frame_id = "local";
        target.coordinate_frame = mavros_msgs::PositionTarget::FRAME_LOCAL_NED;

        // double current_yaw = getCurrentYaw();
        // double yaw_error = wp.param4 - current_yaw;
        // // ROS_INFO("yaw_error: %f", yaw_error);
        // // 将角度限制在0到2π之间
        // yaw_error = std::min(yaw_error, 2 * M_PI - yaw_error);
        // if (abs(yaw_error) > yaw_tolerance && !adjust_yaw)
        // {
        //     state = YAW_ADJUST;
        //     ROS_INFO("Starting YAW_ADJUST state");
        //     target = last_target_raw_;
        //     adjust_yaw = true;
        //
        // }
        // else
        {
            // ROS_INFO_THROTTLE(1.0, "22222");
            if (waypoint_tracking_mode_ == "pure_pursuit")
            {
                get_setpoint_s(target);
            }
            else if (waypoint_tracking_mode_ == "mission_planner")
            {
                get_setpoint_m(target);
            }
            else if (waypoint_tracking_mode_ == "positon_planner")
            {
                get_setpoint_p(target);
            }
            else
            {
                ROS_ERROR("Invalid waypoint_tracking_mode: %s", waypoint_tracking_mode_.c_str());
            }
        }

        target_raw = target;
    }

    double get_yaw_des(double yaw, bool error)
    {
        double des_yaw;
        if (error)
            des_yaw = yaw + yaw_setp;
        else
            des_yaw = yaw - yaw_setp;
        return des_yaw;
    }

    bool executeWaypointAction(int action_type, float stay_time)
    {
        // 如果动作尚未开始，初始化状态
        if (!action_in_progress)
        {
            action_in_progress = true;
            current_action_type = action_type;
            current_action_stay_time = stay_time;
            action_start_time = ros::Time::now();
            ROS_INFO("action_type: %d", action_type);

            // 根据动作类型执行初始化操作
            if (action_type == 0)
            {
                // 无动作
                action_in_progress = false;
                ROS_INFO("No action at waypoint %d", current_wp_index);
                return true;  // 立即完成
            }
            else if (action_type == 1)
            {
                // 等待动作初始化
                ROS_INFO("Start waiting for %.1f seconds at waypoint %d", stay_time,
                         current_wp_index);
                return false;  // 尚未完成
            }
            else if (action_type == 2)
            {
                // 拍照动作初始化
                ROS_INFO("Taking picture at waypoint %d", current_wp_index);
                photo_in_progress = true;
                photo_done = false;

                // 发布拍照指令
                std_msgs::Int8 photo_cmd;
                photo_cmd.data = 1;
                photo_mode_pub.publish(photo_cmd);
                return false;  // 尚未完成
            }
            else
            {
                // 未知动作类型
                action_in_progress = false;
                ROS_WARN("Unknown action type %d at waypoint %d", action_type, current_wp_index);
                return true;  // 尚未完成
            }
        }

        // 如果动作已经开始，检查是否完成
        ros::Time current_time = ros::Time::now();
        ros::Duration elapsed_time = current_time - action_start_time;

        if (current_action_type == 1)
        {
            // 等待动作检查
            ROS_INFO_THROTTLE(1, "Waiting for %.1f seconds at waypoint %d (%.1f elapsed)",
                              current_action_stay_time, current_wp_index, elapsed_time.toSec());

            if (elapsed_time.toSec() >= current_action_stay_time)
            {
                // 等待时间已到
                action_in_progress = false;
                return true;
            }
        }
        else if (current_action_type == 2)
        {
            // 拍照动作检查
            if (photo_done)
            {
                // 拍照完成
                ROS_INFO("Photo completed successfully");
                action_in_progress = false;
                return true;
            }
            else if (elapsed_time.toSec() >= current_action_stay_time)
            {
                // 拍照超时
                ROS_WARN("Photo timed out after %.1f seconds", current_action_stay_time);
                action_in_progress = false;
                photo_in_progress = false;
                return true;
            }
        }
        else
        {
            // 未知动作类型
            action_in_progress = false;
            ROS_WARN("Unknown action type %d at waypoint %d", action_type, current_wp_index);
            return true;
        }

        // 动作尚未完成
        return false;
    }

    /**
     * @brief 判断球体与线段是否相交，并计算最近点或交点
     * @param sphere_c 球心坐标 (3D向量)
     * @param sphere_r 球体半径
     * @param line_a 线段起点 (3D向量)
     * @param line_b 线段终点 (3D向量)
     * @param res 输出参数：交点或最近点
     * @return true 如果球体与线段相交，false 如果不相交
     */
    bool cross_sphere_line(const Eigen::Vector3d& sphere_c,
                           double sphere_r,
                           const Eigen::Vector3d& line_a,
                           const Eigen::Vector3d& line_b,
                           Eigen::Vector3d& res)
    {
        // 计算AB方向向量并归一化
        Eigen::Vector3d ab_norm = line_b - line_a;
        if (ab_norm.norm() < 1e-9) {
            res = line_b;
            return false;
        }
        ab_norm.normalize();  // Eigen自动处理零向量情况[7](@ref)

        /* 计算球心到线段的垂足点
         * 使用向量投影公式：d = line_a + ab_norm * ((sphere_c - line_a) · ab_norm)
         */
        Eigen::Vector3d ac = sphere_c - line_a;
        double projection = ac.dot(ab_norm);  // 点积计算投影长度[6,7](@ref)
        Eigen::Vector3d d = line_a + ab_norm * projection;

        /* 计算球心到垂足的距离 */
        Eigen::Vector3d cd = sphere_c - d;
        double cd_len = cd.norm();  // Eigen的norm()函数计算向量长度[7](@ref)

        /* 判断球体与线段是否相交 */
        if (sphere_r > cd_len)
        {
            /* 有两个交点，选择靠近B点的交点
             * 使用勾股定理：dx_len = sqrt(R² - cd_len²)
             */
            double dx_len = std::sqrt(sphere_r * sphere_r - cd_len * cd_len);
            res = d + ab_norm * dx_len;
            return true;
        }
        else
        {
            /* 没有交点，返回垂足点作为最近点 */
            res = d;
            return false;
        }
    }

    /**
     * @brief 计算并限制到临近点的速度，输出最终目标位置
     * @param current_pos 当前无人机位置 (3D向量)
     * @param nearest_point 计算得到的临近点（来自cross_sphere_line或其他路径跟踪算法）(3D向量)
     * @param max_speed 最大允许速度 (m/s)
     * @param rate 控制周期 (频率)
     * @return Eigen::Vector3d 经过速度限制后的最终目标位置
     */
    Eigen::Vector3d compute_velocity_limited_target(const Eigen::Vector3d& current_pos,
                                                    const Eigen::Vector3d& nearest_point,
                                                    double max_speed,
                                                    double rate)
    {
        // 计算期望的位移向量
        Eigen::Vector3d desired_displacement = nearest_point - current_pos;
        double desired_distance = desired_displacement.norm();  // 期望移动的距离

        // 如果期望移动的距离非常小，直接返回临近点以避免除以零等问题
        if (desired_distance < 1e-6)
        {
            return nearest_point;
        }

        // 计算不受限时所需的速度大小
        double desired_speed = desired_distance * rate;

        // 如果所需速度未超过最大速度，则直接返回临近点
        if (desired_speed <= max_speed)
        {
            return nearest_point;
        }

        // 如果所需速度超过最大速度，则进行限制
        // 计算最大允许在一个控制周期内移动的距离
        double max_allowed_distance = max_speed / rate;

        // 计算速度限制后的目标位置：
        // 从当前位置出发，沿着指向临近点的方向，移动最大允许的距离
        Eigen::Vector3d direction = desired_displacement / desired_distance;  // 单位方向向量
        Eigen::Vector3d limited_target = current_pos + direction * max_allowed_distance;

        return limited_target;
    }

    Eigen::Vector3d get_current_pos()
    {
        Eigen::Vector3d result;
        result << current_pose.pose.position.x, current_pose.pose.position.y,
            current_pose.pose.position.z;
        return result;
    }

    Eigen::Vector3d get_target_pos()
    {
        Eigen::Vector3d result;
        result << waypoints.waypoints[current_wp_index].x_lat,
            waypoints.waypoints[current_wp_index].y_long,
            waypoints.waypoints[current_wp_index].z_alt;
        return result;
    }

    double get_target_vel()
    {
        return waypoints.waypoints[current_wp_index].param3;
    }

    float get_target_yaw()
    {
        return waypoints.waypoints[current_wp_index].param4;
    }

    Eigen::Vector3d get_last_waypoint()
    {
        Eigen::Vector3d result;
        result << last_waypoint_.x_lat, last_waypoint_.y_long, last_waypoint_.z_alt;
        return result;
    }

    geometry_msgs::PoseStamped get_target_pose(Eigen::Vector3d target_pos, float yaw)
    {
        geometry_msgs::PoseStamped target_pose;
        target_pose.header.stamp = ros::Time::now();
        target_pose.header.frame_id = tf_cycle_.config.planning_frame;
        target_pose.pose.position.x = target_pos(0);
        target_pose.pose.position.y = target_pos(1);
        target_pose.pose.position.z = target_pos(2);
        if (yaw != 0.0)
        {
            tf2::Quaternion q;
            q.setRPY(0, 0, yaw);
            target_pose.pose.orientation = tf2::toMsg(q);
        }
        else
        {
            target_pose.pose.orientation.w = 1.0;
        }
        return target_pose;
    }

    mavros_msgs::PositionTarget get_target_raw(Eigen::Vector3d target_pos, float yaw)
    {
        mavros_msgs::PositionTarget target_raw;
        target_raw.header.stamp = ros::Time::now();
        target_raw.header.frame_id = tf_cycle_.config.planning_frame;
        target_raw.coordinate_frame = 1;
        target_raw.type_mask =
            mavros_msgs::PositionTarget::IGNORE_VX + mavros_msgs::PositionTarget::IGNORE_VY +
            mavros_msgs::PositionTarget::IGNORE_VZ + mavros_msgs::PositionTarget::IGNORE_AFX +
            mavros_msgs::PositionTarget::IGNORE_AFY + mavros_msgs::PositionTarget::IGNORE_AFZ +
            mavros_msgs::PositionTarget::FORCE + mavros_msgs::PositionTarget::IGNORE_YAW_RATE;
        target_raw.position.x = target_pos(0);
        target_raw.position.y = target_pos(1);
        target_raw.position.z = target_pos(2);
        target_raw.yaw = yaw;
        return target_raw;
    }

    mavros_msgs::PositionTarget get_target_raw_pva(Eigen::Vector3d target_pos,
                                                   Eigen::Vector3d target_vel,
                                                   Eigen::Vector3d target_acc,
                                                   float yaw)
    {
        mavros_msgs::PositionTarget target_raw;
        target_raw.header.stamp = ros::Time::now();
        target_raw.header.frame_id = tf_cycle_.config.planning_frame;
        target_raw.coordinate_frame = 1;
        target_raw.type_mask =
            // mavros_msgs::PositionTarget::IGNORE_VX + mavros_msgs::PositionTarget::IGNORE_VY +
            // mavros_msgs::PositionTarget::IGNORE_VZ +
            mavros_msgs::PositionTarget::IGNORE_AFX + mavros_msgs::PositionTarget::IGNORE_AFY +
            mavros_msgs::PositionTarget::IGNORE_AFZ + mavros_msgs::PositionTarget::FORCE +
            mavros_msgs::PositionTarget::IGNORE_YAW_RATE;
        target_raw.position.x = target_pos(0);
        target_raw.position.y = target_pos(1);
        target_raw.position.z = target_pos(2);
        target_raw.velocity.x = target_vel(0);
        target_raw.velocity.y = target_vel(1);
        target_raw.velocity.z = target_vel(2);
        // target_raw.acceleration_or_force.x = target_acc(0);
        // target_raw.acceleration_or_force.y = target_acc(1);
        // target_raw.acceleration_or_force.z = target_acc(2);
        target_raw.yaw = yaw;
        return target_raw;
    }

    void get_setpoint_s(mavros_msgs::PositionTarget& target)
    {
        Eigen::Vector3d current_pos = get_current_pos();
        Eigen::Vector3d next_waypoint = get_target_pos();

        // 计算到目标点的距离
        double distance_to_target = (current_pos - next_waypoint).norm();

        // 如果已经很接近目标点，直接使用目标点作为设定点
        if (distance_to_target < distance_to_target_threshold_)
        {
            // target_pose = get_target_pose(next_waypoint, get_target_yaw());
            target = get_target_raw(next_waypoint, get_target_yaw());
            nav_state_ = 7;  // waypoint_REACHED
            return;
        }

        Eigen::Vector3d last_waypoint = get_last_waypoint();
        Eigen::Vector3d nearest_point;
        double sphere_radius = std::min(1.0, distance_to_target);  // 动态调整球体半径
        bool intersects = cross_sphere_line(current_pos, sphere_radius, last_waypoint,
                                            next_waypoint, nearest_point);

        // double max_speed = 30.0;  // 最大加速度 (m/s)
        // double dt = 0.02;  // 控制周期 (秒)
        Eigen::Vector3d setpoint_pos = compute_velocity_limited_target(
            current_pos, nearest_point, pure_pursuit_max_acceleration_, control_rate_);

        // target_pose = get_target_pose(setpoint_pos, get_target_yaw());
        target = get_target_raw(setpoint_pos, get_target_yaw());
        nav_state_ = 2;  // STATE_AUTO_EXECUTE_WAYPOINT_
    }

    void get_setpoint_m(mavros_msgs::PositionTarget& target)
    {
        Eigen::Vector3d current_pos = get_current_pos();
        Eigen::Vector3d next_waypoint = get_target_pos();

        // // 计算到目标点的距离
        // double distance_to_target = (current_pos - next_waypoint).norm();

        // // 如果已经很接近目标点，直接使用目标点作为设定点
        // if (distance_to_target < distance_to_target_threshold_)
        // {
        //     target = get_target_raw(next_waypoint, get_target_yaw());
        //     nav_state_ = 7;  // waypoint_REACHED
        //     return;
        // }
        Eigen::Vector3d last_waypoint = get_last_waypoint();
        Eigen::Vector3d nearest_point;
        double sphere_radius;
        sphere_radius = default_velocity_ / control_rate_;

        bool intersects = cross_sphere_line(current_pos, sphere_radius, last_waypoint,
                                            next_waypoint, nearest_point);

        Eigen::Vector3d setpoint_pos, setpoint_vel, setpoint_acc;

        Point3D limited_target = velocity_planner_ptr->calculateLimitedTarget(
            Point3D(current_pos(0), current_pos(1), current_pos(2)),
            Point3D(nearest_point(0), nearest_point(1), nearest_point(2)));
        Point3D current_vel = velocity_planner_ptr->calculateVelocity(
            Point3D(current_pos(0), current_pos(1), current_pos(2)));
        Point3D current_acc = velocity_planner_ptr->calculateAcceleration(limited_target);

        setpoint_pos << limited_target.x, limited_target.y, limited_target.z;
        setpoint_vel << current_vel.x, current_vel.y, current_vel.z;
        setpoint_acc << current_acc.x, current_acc.y, current_acc.z;

        target = get_target_raw_pva(setpoint_pos, setpoint_vel, setpoint_acc, get_target_yaw());
        nav_state_ = 2;  // STATE_AUTO_EXECUTE_WAYPOINT_
    }

    void get_setpoint_p(mavros_msgs::PositionTarget& target)
    {
        double kMaxSpeed = get_target_vel();

        if (kMaxSpeed <= 0.1)
        {
            kMaxSpeed = default_velocity_;
        }

        constexpr double kMinDuration = 0.5;
        constexpr double kZeroThreshold = 1e-4;  //防止出现零除，不用更改

        bool need_initialize = (!smooth_traj_initialized_ && !waypoint_initialized_) ||
                               (smooth_traj_wp_index_ != current_wp_index);

        if (need_initialize)
        {
            smooth_traj_start_pos_ = get_last_waypoint();
            smooth_traj_end_pos_ = get_target_pos();
            double segment_length = (smooth_traj_end_pos_ - smooth_traj_start_pos_).norm();
            smooth_traj_start_time_ = ros::Time::now();
            smooth_traj_wp_index_ = current_wp_index;
            smooth_traj_duration_ = std::max(kMinDuration, 1.875 * segment_length / kMaxSpeed);
            smooth_traj_initialized_ = true;
            waypoint_initialized_ = true;
        }

        double elapsed = (ros::Time::now() - smooth_traj_start_time_).toSec();
        //当轨迹持续时间非常短（≤ 1e-4 秒）时，认为轨迹已经基本完成，直接设置 tau = 1.0
        double tau = smooth_traj_duration_ > kZeroThreshold ? elapsed / smooth_traj_duration_ : 1.0;
        tau = std::clamp(tau, 0.0, 1.0);
        //多项式差值轨迹
        double tau2 = tau * tau;
        double tau3 = tau2 * tau;
        double tau4 = tau3 * tau;
        double tau5 = tau4 * tau;
        double s = 10.0 * tau3 - 15.0 * tau4 + 6.0 * tau5;

        Eigen::Vector3d desired_pos =
            smooth_traj_start_pos_ + s * (smooth_traj_end_pos_ - smooth_traj_start_pos_);

        target = get_target_raw(desired_pos, get_target_yaw());
        nav_state_ = 2;
    }

    mavros_msgs::Waypoint init_last_waypoint()
    {
        mavros_msgs::Waypoint waypoint;
        waypoint.x_lat = current_pose.pose.position.x;
        waypoint.y_long = current_pose.pose.position.y;
        waypoint.z_alt = current_pose.pose.position.z;
        waypoint.param4 = getCurrentYaw();
        return waypoint;
    }

    void run()
    {
        ros::WallRate rate(control_rate_);  // 50 Hz

        // 等待FCU连接，系统初始化
        while (ros::ok() && !current_state.connected)
        {
            ROS_INFO_THROTTLE(1.0, "Waiting for FCU connection...");
            ROS_INFO_THROTTLE(1.0, "Current state: connected=%d, armed=%d, mode=%s",
                              current_state.connected, current_state.armed,
                              current_state.mode.c_str());
            ros::spinOnce();
            rate.sleep();
        }

        // 手动模式，等待切换
        ROS_INFO("MANUAL mode, waiting for AUTO mode request");
        // 主循环
        while (ros::ok())
        {
            const ros::WallTime cycle_started = ros::WallTime::now();
            ros::spinOnce();
            const ros::WallTime started = ros::WallTime::now();
            controlStep();
            std_msgs::Float64MultiArray timing;
            timing.data = {lookup_ms_, conversion_ms_,
                (ros::WallTime::now() - started).toSec() * 1000.0,
                lookup_attempted_ ? 1.0 : 0.0, lookup_failed_ ? 1.0 : 0.0,
                (ros::WallTime::now() - cycle_started).toSec() * 1000.0};
            tf_timing_pub_.publish(timing);
            rate.sleep();
        }
    }

    bool updateControlFrame()
    {
        geometry_msgs::TransformStamped snapshot;
        lookup_ms_ = 0.0;
        conversion_ms_ = 0.0;
        lookup_failed_ = false;
        lookup_attempted_ = false;
        if (tf_cycle_.config.enabled && alignmentHealthy()) {
            lookup_attempted_ = true;
            const ros::WallTime started = ros::WallTime::now();
            try {
                snapshot = tf_buffer_.lookupTransform(tf_cycle_.config.control_frame,
                    tf_cycle_.config.planning_frame, ros::Time(0), ros::Duration(0));
            } catch (const tf2::TransformException& exception) {
                lookup_failed_ = true;
                tf_cycle_.fail(exception.what());
            }
            lookup_ms_ = (ros::WallTime::now() - started).toSec() * 1000.0;
            if (lookup_failed_) return false;
        }
        const ros::WallTime started = ros::WallTime::now();
        const bool healthy = tf_cycle_.update(snapshot, raw_control_pose_, current_pose,
            alignment_ready_, alignment_wall_, feedback_wall_, ros::Time::now(), started);
        conversion_ms_ += (ros::WallTime::now() - started).toSec() * 1000.0;
        return healthy;
    }

    void publishFaultHold()
    {
        const bool feedback_valid = tf_cycle_.feedbackValid(raw_control_pose_, ros::Time::now(),
                                                           feedback_wall_, ros::WallTime::now());
        if (!alignment_hold_ && feedback_valid) {
            alignment_hold_pose_ = raw_control_pose_;
            alignment_hold_ = true;
            tf_cycle_.holdPosition(alignment_hold_pose_.pose.position);
        }
        if (alignment_hold_ && feedback_valid && in_offboard) {
            alignment_hold_pose_.header.stamp = ros::Time::now();
            local_pos_pub.publish(alignment_hold_pose_);
        }
    }

    void cancelForFault()
    {
        control_healthy_ = false;
        mission_accepting_ = false;
        waypoint_authorized_ = false;
        planning_target_valid_ = false;
        waypoint_queue_.clear();
        waypoints_received = false;
        waypoints.waypoints.clear();
        current_wp_index = 0;
        smooth_traj_initialized_ = false;
        waypoint_initialized_ = false;
        velocity_planner_ptr.reset();
        action_in_progress = false;
        photo_in_progress = false;
        photo_done = false;
        land_requested_ = false;
        if (state != STATE_MANUAL) {
            state = STATE_AUTO_WAIT_WAYPOINTS;
            waypoint_stop(true);
            publishFaultHold();
        }
        std_msgs::String status;
        status.data = tf_cycle_.error;
        tf_status_pub_.publish(status);
        ROS_ERROR_THROTTLE(1.0, "Control transform fault: %s; reselect target after recovery",
                           status.data.c_str());
    }

    void controlStep()
    {
            if (!updateControlFrame()) {
                cancelForFault();
                return;
            }
            control_healthy_ = true;
            waypoint_queue_.callAvailable(ros::WallDuration(0));
            // ROS_INFO("IN MAIN LOOP, current state: %d", state);
            // ROS_INFO("auto_mode_requested: %d", auto_mode_requested);
            // 处理状态切换
            if (auto_mode_requested && state == STATE_MANUAL)
            {
                ROS_INFO("RC channel 7 HIGH - Switching to AUTO mode");
                state = STATE_AUTO_WAIT_WAYPOINTS;
                last_waypoint_ = init_last_waypoint();
            }
            else if (!auto_mode_requested && state != STATE_MANUAL)
            {
                ROS_INFO("RC channel 7 LOW - Switching to MANUAL mode");
                state = STATE_MANUAL;
                // 切换回手动模式
                if (in_offboard)
                {
                    setMode("POSCTL");
                }
            }

            if (!mission_accepting_ && state != STATE_MANUAL) {
                publishFaultHold();
                return;
            }
            if (waypoints_received && alignment_hold_) {
                alignment_hold_ = false;
                last_waypoint_ = init_last_waypoint();
            }
            if (state != STATE_MANUAL && !planning_target_valid_) {
                target_raw = get_target_raw(get_current_pos(), getCurrentYaw());
                target_pose = current_pose;
                last_target_raw_ = target_raw;
                planning_target_valid_ = true;
            }

            // 计算控制位置
            // 使用switch-case处理状态
            switch (state)
            {
                case STATE_MANUAL:
                {
                    nav_state_ = 0;  // MANUAL
                    // 手动状态处理函数
                    // 手动模式，不执行任何操作
                    current_wp_index = 0;
                    waypoints_received = false;
                    waypoints.waypoints.clear();
                    waypoint_stop(true);
                    smooth_traj_initialized_ = false;
                    waypoint_initialized_ = false;
                    planning_target_valid_ = false;
                    break;
                }

                case STATE_AUTO_WAIT_WAYPOINTS:
                {
                    nav_state_ = 1;  // WAIT_WAYPOINTS
                    // 等待航点状态处理函数
                    if (!waypoints_received)
                    {
                        ROS_INFO_THROTTLE(5, "Waiting for waypoints...");
                        smooth_traj_initialized_ = false;
                    }
                    else if (waypoints.waypoints.size() == 0)
                    {
                        ROS_WARN("Waypoints list is empty");
                        waypoints_received = false;
                    }
                    else
                    {
                        // 如果还没有起飞，先切换到起飞状态
                        if (current_state.armed == false)
                        {
                            state = TAKEOFF;
                            ROS_INFO("Starting waypoint execution with takeoff");
                        }
                        else
                        {
                            // 有航点可用，切换到执行状态，先进行偏航检查
                            if (current_wp_index == 0)
                            {
                                last_target_raw_ =
                                    get_target_raw(get_current_pos(), getCurrentYaw());
                            }
                            state = YAW_ADJUST;
                            ROS_INFO("Starting waypoint execution");
                            target_raw = last_target_raw_;
                        }
                    }
                    break;
                }

                case STATE_AUTO_EXECUTE_WAYPOINT:
                {
                    // 执行航点状态处理函数
                    if (current_wp_index >= waypoints.waypoints.size())
                    {
                        // 所有航点已完成
                        state = STATE_AUTO_MISSION_COMPLETE;
                        break;
                    }

                    // 检查是否到达当前航点
                    if (checkWaypointReached())
                    {
                        // adjust_yaw = false;
                        ROS_INFO("Waypoint %d reached", current_wp_index);
                        state = STATE_AUTO_PERFORM_ACTION;
                        Eigen::Vector3d next_waypoint = get_target_pos();
                        target_raw = get_target_raw(next_waypoint, get_target_yaw());
                    }
                    else
                    {
                        // // 发布当前目标位置
                        // if (control_mode_ == 0)
                        publishSetpoint();
                        // else if (control_mode_ == 1)
                        pub_setpoint_raw_local();
                        // else
                        //     ROS_ERROR("control_mode_ error!");
                    }
                    break;
                }

                case STATE_AUTO_PERFORM_ACTION:
                {
                    nav_state_ = 3;  // PERFORM_ACTION
                    // 执行动作状态处理函数
                    mavros_msgs::Waypoint wp = waypoints.waypoints[current_wp_index];

                    // 获取停留时间和动作类型
                    float stay_time = 3;                            // 包含停留时间
                    int action_type = static_cast<int>(wp.param1);  // param1包含动作类型

                    // 执行航点动作
                    bool success = executeWaypointAction(action_type, stay_time);

                    // 动作完成后移动到下一个航点
                    if (success)
                    {
                        last_waypoint_ = waypoints.waypoints[current_wp_index];
                        current_wp_index++;

                        if (current_wp_index >= waypoints.waypoints.size())
                        {
                            state = STATE_AUTO_MISSION_COMPLETE;
                            ROS_INFO("All waypoints completed");
                        }
                        else
                        {
                            state = YAW_ADJUST;  // 有航点可用，切换到执行状态，先进行偏航检查
                            ROS_INFO("---------------------------------");
                        }
                    }
                    break;
                }

                case STATE_AUTO_MISSION_COMPLETE:
                {
                    nav_state_ = 4;  // MISSION_COMPLETE
                    ROS_INFO("is_land_: %d", is_land_);
                    if (is_land_)
                    {
                        state = LAND;
                        ROS_INFO("Mission complete, starting landing");
                    }
                    else
                    {
                        state = STATE_AUTO_WAIT_WAYPOINTS;
                        current_wp_index = 0;
                        waypoints_received = false;
                        waypoints.waypoints.clear();
                        waypoint_stop(true);
                    }
                    break;
                }

                case YAW_ADJUST:
                {
                    nav_state_ = 5;  // YAW_ADJUST_

                    mavros_msgs::Waypoint wp = waypoints.waypoints[current_wp_index];

                    mavros_msgs::PositionTarget target = get_target_raw(
                        Eigen::Vector3d(last_target_raw_.position.x, last_target_raw_.position.y,
                                        last_target_raw_.position.z), last_target_raw_.yaw);

                    double current_yaw = getCurrentYaw();
                    double yaw_error = wp.param4 - current_yaw;
                    if (abs(yaw_error) > yaw_tolerance)
                    {
                        // if (hover_flag)
                        // {
                        //     hover_pose.pose.position.x = current_pose.pose.position.x;
                        //     hover_pose.pose.position.y = current_pose.pose.position.y;
                        //     hover_pose.pose.position.z = current_pose.pose.position.z;
                        //     hover_flag = false;
                        // }
                        // target.position.x = hover_pose.pose.position.x;
                        // target.position.y = hover_pose.pose.position.y;
                        // target.position.z = hover_pose.pose.position.z;

                        target.position.x = last_target_raw_.position.x;
                        target.position.y = last_target_raw_.position.y;
                        target.position.z = last_target_raw_.position.z;
                        // 设置偏航角
                        if (yaw_error > 0 && yaw_error < PI)
                            target.yaw = get_yaw_des(current_yaw, true);
                        else if (yaw_error < -PI)
                            target.yaw = get_yaw_des(current_yaw, true);
                        else
                            target.yaw = get_yaw_des(current_yaw, false);

                        hover_pose = get_target_pose(get_current_pos(), target.yaw);
                        target_raw = target;
                    }
                    else
                    {
                        ROS_INFO("YAW_ADJUST complete, resuming waypoint execution");
                        ROS_INFO("Moving to waypoint %d", current_wp_index);
                        state = STATE_AUTO_EXECUTE_WAYPOINT;
                        target_raw = last_target_raw_;
                        velocity_planner_ptr = std::make_unique<VelocityPlanner>(
                            Point3D(last_waypoint_.x_lat, last_waypoint_.y_long,
                                    last_waypoint_.z_alt),
                            Point3D(current_pose.pose.position.x, current_pose.pose.position.y,
                                    current_pose.pose.position.z),
                            Point3D(waypoints.waypoints[current_wp_index].x_lat,
                                    waypoints.waypoints[current_wp_index].y_long,
                                    waypoints.waypoints[current_wp_index].z_alt),
                            max_acceleration_, max_deceleration_,
                            waypoints.waypoints[current_wp_index].param3 <= 0 ?
                                default_velocity_ :
                                waypoints.waypoints[current_wp_index].param3,
                            control_rate_);
                    }

                    break;
                }

                case EMERGENCY_STOP:
                {
                    nav_state_ = 6;  // EMERGENCY_STOP
                    // ROS_INFO_THROTTLE(1.0, "11111");
                    // if (hover_flag)
                    // {
                    //     hover_pose.pose.position.x = current_pose.pose.position.x;
                    //     hover_pose.pose.position.y = current_pose.pose.position.y;
                    //     hover_pose.pose.position.z = current_pose.pose.position.z;
                    //     hover_pose.pose.orientation = current_pose.pose.orientation;
                    //     hover_flag = false;
                    // }
                    // target.position.x = hover_pose.pose.position.x;
                    // target.position.y = hover_pose.pose.position.y;
                    // target.position.z = hover_pose.pose.position.z;
                    // target.yaw = getYaw(hover_pose);

                    break;
                }

                case WAYPOINT_REACHED:
                {
                    nav_state_ = 7;  // WAYPOINT_REACHED
                    break;
                }

                case TAKEOFF:
                {
                    nav_state_ = 8;  // TAKEOFF

                    // 起飞准备
                    // 切换到OFFBOARD模式并解锁
                    if (!in_offboard)
                    {
                        if (setMode("OFFBOARD") && armVehicle(true))
                        {
                            ROS_INFO("Switched to OFFBOARD mode and armed successfully");
                            in_offboard = true;
                        }
                    }

                    // 检查是否已解锁
                    if (current_state.armed == false)
                    {
                        armVehicle(true);
                    }

                    // 起飞状态处理函数
                    mavros_msgs::Waypoint wp = waypoints.waypoints[current_wp_index];

                    mavros_msgs::PositionTarget target = get_target_raw(
                        boundedDirectTarget(get_target_pos()), wp.param4);
                    target_raw = target;
                    if (current_pose.pose.position.z >= wp.z_alt - 0.1)
                    {
                        last_waypoint_ = waypoints.waypoints[current_wp_index];
                        current_wp_index++;
                        state = current_wp_index >= static_cast<int>(waypoints.waypoints.size()) ?
                            STATE_AUTO_MISSION_COMPLETE : STATE_AUTO_WAIT_WAYPOINTS;
                        last_target_raw_ = target_raw;
                        ROS_INFO("Takeoff complete, moving to STATE_AUTO_WAIT_WAYPOINTS");
                    }
                    ROS_INFO("Taking off, current altitude: %.2f m", current_pose.pose.position.z);
                    ROS_INFO("Taking off to altitude: %.2f m", wp.z_alt);
                    break;
                }

                case LAND:
                {
                    nav_state_ = 9;  // LAND
                    // 降落状态处理函数
                    ROS_INFO("Mission complete, landing...");
                    if (!land_requested_) land_requested_ = setMode("AUTO.LAND");
                    // 等待降落完成后回到等待航点状态
                    if (current_state.armed) break;
                    land_requested_ = false;

                    // 降落完成，切换回等待航点状态
                    state = STATE_AUTO_WAIT_WAYPOINTS;
                    current_wp_index = 0;
                    waypoints_received = false;
                    waypoints.waypoints.clear();
                    waypoint_stop(true);
                    break;
                }

                default: ROS_WARN("Unknown state: %d", state); break;
            }

            // 防撞急停检测
            geometry_msgs::PoseStamped next_waypoint;
            next_waypoint = target_pose;
            if (current_wp_index < static_cast<int>(waypoints.waypoints.size()))
                next_waypoint = get_target_pose(get_target_pos(), get_target_yaw());
            if (current_pose.pose.position.z > 0.5 && emergency_stop_switch &&
                checkObstacleOnPathBodyFrame(current_pose, next_waypoint, grid_map,
                                             rotate_angle_threshold, check_area))
            {
                target_raw = get_target_raw(Eigen::Vector3d(last_target_raw_.position.x,
                    last_target_raw_.position.y, last_target_raw_.position.z), last_target_raw_.yaw);
                target_pose = get_target_pose(Eigen::Vector3d(target_raw.position.x,
                    target_raw.position.y, target_raw.position.z), target_raw.yaw);
                ROS_INFO_THROTTLE(1.0, "emergency stop!");
                nav_state_ = 6;  // EMERGENCY_STOP
            }

            // 发布控制指令
            if (state != STATE_MANUAL && state != LAND && planning_target_valid_)
            {
                if (state != STATE_AUTO_EXECUTE_WAYPOINT || nav_state_ == 6)
                    target_pose = get_target_pose(Eigen::Vector3d(target_raw.position.x,
                        target_raw.position.y, target_raw.position.z), target_raw.yaw);
                const ros::WallTime started = ros::WallTime::now();
                // 发布当前目标位置
                if (control_mode_ == 0) {
                    publishSetpoint(target_pose);
                    if (control_healthy_)
                        target_raw = get_target_raw(Eigen::Vector3d(target_pose.pose.position.x,
                            target_pose.pose.position.y, target_pose.pose.position.z), getYaw(target_pose));
                }
                else if (control_mode_ == 1)
                    pub_setpoint_raw_local(target_raw);
                else
                    ROS_ERROR("control_mode_ error!");
                conversion_ms_ += (ros::WallTime::now() - started).toSec() * 1000.0;
            }

                    if (!control_healthy_) return;
            last_target_raw_ = target_raw;
            // if (nav_state_ != last_nav_state_)
            {
                std_msgs::Int8 nav_state_pub_msg;
                nav_state_pub_msg.data = nav_state_;
                nav_state_pub.publish(nav_state_pub_msg);
                last_nav_state_ = nav_state_;
            }

    }
    bool checkObstacleOnPathBodyFrame(const geometry_msgs::PoseStamped& current_pose,
                                      const geometry_msgs::PoseStamped& next_waypoint,
                                      const nav_msgs::OccupancyGrid& grid_map,
                                      const double& angle_threshold,
                                      const ObstacleCheckArea& check_area = ObstacleCheckArea())
    {
        if (!std::isfinite(grid_map.info.resolution) || grid_map.info.resolution <= 0.0 ||
            grid_map.info.width == 0 || grid_map.info.height == 0 ||
            static_cast<std::size_t>(grid_map.info.width) * grid_map.info.height != grid_map.data.size()) {
            ROS_WARN_THROTTLE(1.0, "Missing or invalid body obstacle grid; holding target");
            return true;
        }
        // ROS_INFO_THROTTLE(1.0, "---------------------------------");
        // 1. 计算到下一个航点的距离和方向（世界坐标系）
        double dx = next_waypoint.pose.position.x - current_pose.pose.position.x;
        double dy = next_waypoint.pose.position.y - current_pose.pose.position.y;
        double distance_to_wp = std::hypot(dx, dy);

        // 2. 计算航线方向角（世界坐标系）
        double path_angle_global = std::atan2(dy, dx);

        // 3. 获取当前机体航向角
        double current_heading = getYaw(current_pose);

        // 4. 计算航线方向相对于机体坐标系的角度
        double relative_path_angle = current_heading - path_angle_global;

        // 归一化到[-π, π]范围
        relative_path_angle = std::fmod(relative_path_angle, 2 * M_PI);
        if (relative_path_angle > M_PI)
            relative_path_angle -= 2 * M_PI;
        if (relative_path_angle < -M_PI)
            relative_path_angle += 2 * M_PI;

        // ROS_INFO_THROTTLE(1.0, "waypoint degree: %f", path_angle_global * 180.0 / M_PI);
        // ROS_INFO_THROTTLE(1.0, "body degree: %f", current_heading * 180.0 / M_PI);
        // ROS_INFO_THROTTLE(1.0, "output degree: %f", relative_path_angle * 180.0 / M_PI);
        // ROS_INFO_THROTTLE(1.0, "distance_to_wp: %f m", distance_to_wp);

        // 5. 如果角度差超过阈值，旋转栅格地图
        nav_msgs::OccupancyGrid rotated_map = grid_map;
        double angle_threshold_rad = angle_threshold * M_PI / 180.0;  // 转换为弧度

        if (std::abs(relative_path_angle) > angle_threshold_rad)
        {
            // ROS_INFO_THROTTLE(1.0, "rotate: %.2f", relative_path_angle * 180.0 / M_PI);

            rotated_map = rotateGridMap(grid_map, relative_path_angle);
        }
        else
        {
            // ROS_INFO_THROTTLE(1.0, "no rotate");
        }
        // 发布旋转后的地图用于调试
        waypoint_map_pub.publish(rotated_map);
        ObstacleCheckArea check_area_update(
            std::min(check_area.length, distance_to_wp + check_distance_margin), check_area.width,
            check_area.safety_margin);
        // 6. 在旋转后的地图中进行避障检测
        bool has_obstacle = checkObstacleInBodyFrame(rotated_map, check_area_update);

        // ROS_INFO_THROTTLE(1.0, "output: %s", has_obstacle ? "obstacle" : "safe");
        // ROS_INFO_THROTTLE(1.0, "---------------------------------");

        return has_obstacle;
    }

    double getYaw(const geometry_msgs::PoseStamped& pose)
    {
        // 从四元数姿态中提取当前偏航角
        tf2::Quaternion q(pose.pose.orientation.x, pose.pose.orientation.y, pose.pose.orientation.z,
                          pose.pose.orientation.w);
        tf2::Matrix3x3 m(q);
        double roll, pitch, yaw;
        m.getRPY(roll, pitch, yaw);
        return yaw;
    }

    // 栅格地图旋转函数
    nav_msgs::OccupancyGrid rotateGridMap(const nav_msgs::OccupancyGrid& input_map,
                                          double rotation_angle)
    {
        nav_msgs::OccupancyGrid output_map = input_map;

        // 获取地图参数
        double resolution = input_map.info.resolution;
        int width = input_map.info.width;
        int height = input_map.info.height;

        // 计算地图中心点（像素坐标）
        double center_x = width / 2.0;
        double center_y = height / 2.0;

        // 计算旋转角度的正弦和余弦值
        double cos_angle = std::cos(rotation_angle);
        double sin_angle = std::sin(rotation_angle);

        // 创建临时存储旋转后数据的向量
        std::vector<int8_t> rotated_data(width * height, -1);  // 初始化为未知值

        // 对每个输出像素进行反向映射和插值[1,3](@ref)
        for (int y = 0; y < height; ++y)
        {
            for (int x = 0; x < width; ++x)
            {
                // 将像素坐标转换到以中心为原点的坐标系
                double dx = x - center_x;
                double dy = y - center_y;

                // 应用逆旋转变换，找到在原始地图中对应的位置[5](@ref)
                double src_x = center_x + dx * cos_angle + dy * sin_angle;
                double src_y = center_y - dx * sin_angle + dy * cos_angle;

                // 计算最近的四个源像素位置（双线性插值）
                int x1 = static_cast<int>(std::floor(src_x));
                int y1 = static_cast<int>(std::floor(src_y));
                int x2 = x1 + 1;
                int y2 = y1 + 1;

                // 边界检查
                if (x1 < 0 || x2 >= width || y1 < 0 || y2 >= height)
                {
                    rotated_data[y * width + x] = -1;  // 边界外设为未知
                    continue;
                }

                // 计算插值权重[1](@ref)
                double wx2 = src_x - x1;
                double wx1 = 1.0 - wx2;
                double wy2 = src_y - y1;
                double wy1 = 1.0 - wy2;

                // 双线性插值计算目标像素值[3](@ref)
                double interpolated_value = 0.0;
                double total_weight = 0.0;
                int valid_count = 0;

                // 四个相邻像素的插值
                auto get_pixel_value = [&](int px, int py) -> double
                {
                    if (px >= 0 && px < width && py >= 0 && py < height)
                    {
                        int index = py * width + px;
                        if (input_map.data[index] >= 0)
                        {  // 只处理有效数据
                            return static_cast<double>(input_map.data[index]);
                        }
                    }
                    return -1.0;
                };

                double p11 = get_pixel_value(x1, y1);
                double p12 = get_pixel_value(x1, y2);
                double p21 = get_pixel_value(x2, y1);
                double p22 = get_pixel_value(x2, y2);

                // 进行加权平均
                if (p11 >= 0)
                {
                    interpolated_value += p11 * wx1 * wy1;
                    total_weight += wx1 * wy1;
                    valid_count++;
                }
                if (p12 >= 0)
                {
                    interpolated_value += p12 * wx1 * wy2;
                    total_weight += wx1 * wy2;
                    valid_count++;
                }
                if (p21 >= 0)
                {
                    interpolated_value += p21 * wx2 * wy1;
                    total_weight += wx2 * wy1;
                    valid_count++;
                }
                if (p22 >= 0)
                {
                    interpolated_value += p22 * wx2 * wy2;
                    total_weight += wx2 * wy2;
                    valid_count++;
                }

                if (valid_count > 0 && total_weight > 0)
                {
                    interpolated_value /= total_weight;
                    rotated_data[y * width + x] =
                        static_cast<int8_t>(std::round(interpolated_value));
                }
                else
                {
                    rotated_data[y * width + x] = -1;  // 无有效数据
                }
            }
        }

        output_map.data = rotated_data;
        return output_map;
    }

    // 在机体坐标系中检查避障区域
    bool checkObstacleInBodyFrame(const nav_msgs::OccupancyGrid& grid_map,
                                  const ObstacleCheckArea& check_area = ObstacleCheckArea(),
                                  int occupancy_threshold = 50)
    {
        // 获取地图参数
        double resolution = grid_map.info.resolution;
        int width = grid_map.info.width;
        int height = grid_map.info.height;

        // 计算检测区域在机体坐标系中的边界
        // 机体坐标系：x向前，y向左，z向上
        double min_x = 0;  // 从机体中心开始
        double max_x = check_area.length;
        double min_y = -check_area.width / 2;
        double max_y = check_area.width / 2;

        // 考虑安全边界
        min_x -= check_area.safety_margin;
        max_x += check_area.safety_margin;
        min_y -= check_area.safety_margin;
        max_y += check_area.safety_margin;

        // 将机体坐标系下的检测区域转换到栅格地图坐标系
        // 假设栅格地图原点在机体中心，x向前，y向左
        int start_x = static_cast<int>((min_x + width * resolution / 2) / resolution);
        int start_y = static_cast<int>((min_y + height * resolution / 2) / resolution);
        int end_x = static_cast<int>((max_x + width * resolution / 2) / resolution);
        int end_y = static_cast<int>((max_y + height * resolution / 2) / resolution);

        // 确保索引在有效范围内
        start_x = std::max(0, std::min(width - 1, start_x));
        start_y = std::max(0, std::min(height - 1, start_y));
        end_x = std::max(0, std::min(width - 1, end_x));
        end_y = std::max(0, std::min(height - 1, end_y));

        // 确保start小于end
        if (start_x > end_x)
            std::swap(start_x, end_x);
        if (start_y > end_y)
            std::swap(start_y, end_y);

        // ROS_INFO_THROTTLE(1.0, "margin: x[%.2f, %.2f], y[%.2f, %.2f]", min_x, max_x, min_y,
        // max_y); ROS_INFO_THROTTLE(1.0, "grid_index: x[%d, %d], y[%d, %d]", start_x, end_x,
        // start_y, end_y);

        // 检查区域内的每个栅格
        for (int x = start_x; x <= end_x; ++x)
        {
            for (int y = start_y; y <= end_y; ++y)
            {
                int index = y * width + x;
                if (index >= 0 && index < static_cast<int>(grid_map.data.size()))
                {
                    // 如果栅格被占据（值大于阈值），则认为有障碍物
                    if (grid_map.data[index] > occupancy_threshold)
                    {
                        // ROS_INFO_THROTTLE(1.0, "pose:(%d, %d),obstacle: %d", x, y,
                        // static_cast<int>(grid_map.data[index]));
                        return true;
                    }
                }
            }
        }
        return false;
    }
};

#ifndef WAYPOINT_NAVIGATOR_LOOP_NO_MAIN
int main(int argc, char** argv)
{
    ros::init(argc, argv, "waypoint_navigator");
    ros::NodeHandle nh("~");

    WaypointNavigator navigator(nh);
    navigator.run();

    return 0;
}
#endif
