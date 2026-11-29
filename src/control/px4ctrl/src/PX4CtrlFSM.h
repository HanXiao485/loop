#ifndef __PX4CTRLFSM_H
#define __PX4CTRLFSM_H

#include <ros/ros.h>
#include <ros/assert.h>

#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/Odometry.h>
#include "std_msgs/Int8.h"
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/CommandLong.h>
#include <mavros_msgs/CommandBool.h>

#include "input.h"
// #include "ThrustCurve.h"
#include "linear_controller.h"
#include "controller.h"
#include "ros/publisher.h"
#include "ros/subscriber.h"

struct AutoTakeoffLand_t
{
    bool landed{ true };
    ros::Time toggle_takeoff_land_time;
    std::pair<bool, ros::Time> delay_trigger{ std::pair<bool, ros::Time>(false, ros::Time(0)) };
    Eigen::Vector4d start_pose;

    static constexpr double MOTORS_SPEEDUP_TIME =
        3.0;  // motors idle running for 3 seconds before takeoff
    static constexpr double DELAY_TRIGGER_TIME =
        2.0;  // Time to be delayed when reach at target height
};

class PX4CtrlFSM
{
public:
    Parameter_t& param;

    double PI = 3.1415926;

    RC_Data_t rc_data;
    State_Data_t state_data;
    ExtendedState_Data_t extended_state_data;
    Odom_Data_t odom_data;
    Imu_Data_t imu_data;
    Command_Data_t cmd_data;
    Battery_Data_t bat_data;
    Takeoff_Land_Data_t takeoff_land_data;
    Fly_Goal_Data_t fly_goal_data;
    Waypoint_Yaw_Mode_Data_t waypoint_yaw_mode_data;

    LinearControl& controller;

    ros::Publisher traj_start_trigger_pub;
    ros::Publisher ctrl_FCU_pub;
    ros::Publisher debug_pub;  // debug
    ros::Publisher goal_pub;
    ros::Publisher waypoint_yaw_state_pub;
    ros::ServiceClient set_FCU_mode_srv;
    ros::ServiceClient arming_client_srv;
    ros::ServiceClient reboot_FCU_srv;

    quadrotor_msgs::Px4ctrlDebug debug_msg;  // debug

    Eigen::Vector4d hover_pose;
    ros::Time last_set_hover_pose_time;

    bool hover_triggered_ = false;

    // rxl
    ros::Publisher pub_fly_take_off_state;
    //

    enum State_t
    {
        MANUAL_CTRL = 1,  // px4ctrl is deactived. FCU is controled by the remote controller only
        AUTO_HOVER,  // px4ctrl is actived, it will keep the drone hover from odom measurments while
                     // waiting for commands from PositionCommand topic.
        CMD_CTRL,    // px4ctrl is actived, and controling the drone.
        YAW_ROTATION,
        WAYPOINT_YAW,
        AUTO_TAKEOFF,
        AUTO_LAND
    };

    PX4CtrlFSM(Parameter_t&, LinearControl&);
    void process();
    bool rc_is_received(const ros::Time& now_time);
    bool cmd_is_received(const ros::Time& now_time);
    bool odom_is_received(const ros::Time& now_time);
    bool imu_is_received(const ros::Time& now_time);
    bool bat_is_received(const ros::Time& now_time);
    bool goal_is_received(const ros::Time& now_time);
    bool waypoint_yaw_mode_is_received(const ros::Time& now_time);
    bool recv_new_odom();
    void set_hover_triggered(bool val)
    {
        hover_triggered_ = val;
    }
    State_t get_state()
    {
        return state;
    }
    bool get_landed()
    {
        return takeoff_land.landed;
    }

private:
    State_t state;  // Should only be changed in PX4CtrlFSM::process() function!
    AutoTakeoffLand_t takeoff_land;

    // ---- control related ----
    Desired_State_t get_hover_des();
    Desired_State_t get_cmd_des();
    Desired_State_t get_yaw_des(double yaw, bool error);

    // ---- auto takeoff/land ----
    void motors_idling(const Imu_Data_t& imu, Controller_Output_t& u);
    void land_detector(const State_t state,
                       const Desired_State_t& des,
                       const Odom_Data_t& odom);  // Detect landing
    void set_start_pose_for_takeoff_land(const Odom_Data_t& odom);
    Desired_State_t get_rotor_speed_up_des(const ros::Time now);
    Desired_State_t get_takeoff_land_des(const double speed);
    double calculate_point_yaw();

    // ---- tools ----
    void set_hov_with_odom();
    void set_hov_with_rc();

    bool toggle_offboard_mode(bool on_off);  // It will only try to toggle once, so not blocked.
    bool toggle_arm_disarm(bool arm);        // It will only try to toggle once, so not blocked.
    void reboot_FCU();

    void publish_bodyrate_ctrl(const Controller_Output_t& u, const ros::Time& stamp);
    void publish_attitude_ctrl(const Controller_Output_t& u, const ros::Time& stamp);
    void publish_trigger(const nav_msgs::Odometry& odom_msg);
};

#endif