#include <ros/ros.h>
#include <Eigen/Eigen>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/State.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/TwistStamped.h>
#include <quadrotor_msgs/TakeoffLand.h>
#include <uav_utils/converters.h>

using namespace Eigen;
using namespace std;

// 状态枚举
enum FlightState
{
    MANUAL_CTRL,   // 手动控制
    AUTO_HOVER,    // 自动悬停
    CMD_CTRL,      // 命令控制（自主飞行）
    AUTO_TAKEOFF,  // 自动起飞
    AUTO_LAND      // 自动降落
};

// 里程计数据结构
struct OdomData
{
    Vector3d p;       // 位置
    Vector3d v;       // 速度
    Quaterniond q;    // 姿态四元数
    ros::Time stamp;  // 时间戳
};

// 遥控器数据结构
struct RCData
{
    bool enter_hover_mode;    // 进入悬停模式
    bool is_hover_mode;       // 是否在悬停模式
    bool is_command_mode;     // 是否在命令模式
    bool enter_command_mode;  // 进入命令模式
    bool toggle_reboot;       // 重启标志
    Vector4d sticks;          // 摇杆数据
    ros::Time stamp;          // 时间戳

    // 检查摇杆是否居中
    bool check_centered() const
    {
        return sticks.norm() < 0.1;
    }
};

// 期望状态结构
struct DesiredState
{
    Vector3d p;
    Vector3d v;
    Vector3d a;
    double yaw;

    DesiredState() : p(Vector3d::Zero()), v(Vector3d::Zero()), a(Vector3d::Zero()), yaw(0.0) {}
    explicit DesiredState(const OdomData& odom)
        : p(odom.p), v(Vector3d::Zero()), a(Vector3d::Zero()), yaw(0.0)
    {
    }
};

// 控制器输出结构
struct ControllerOutput
{
    Vector3d force;
    double yaw_rate;
};

// 位置控制器类
class PositionController
{
private:
    // ROS相关
    ros::NodeHandle nh;
    ros::Subscriber state_sub;
    ros::Subscriber odom_sub;
    ros::Subscriber rc_sub;
    ros::Subscriber cmd_sub;
    ros::Subscriber takeoff_land_sub;

    ros::Publisher attitude_pub;
    ros::Publisher velocity_pub;

    ros::ServiceClient arming_client;
    ros::ServiceClient set_mode_client;

    // 状态变量
    FlightState state;
    OdomData odom_data;
    RCData rc_data;
    DesiredState hover_des;
    DesiredState cmd_des;
    ros::Time state_init_time;

    // 起飞降落相关
    quadrotor_msgs::TakeoffLand takeoff_land_data;
    OdomData takeoff_start_pose;
    OdomData land_start_pose;

    // 参数
    double hover_height;
    double max_vel;
    double max_acc;
    double takeoff_height;
    double land_speed;

    // 系统状态
    mavros_msgs::State current_state;
    mavros_msgs::State state_before_offboard;

public:
    PositionController()
        : state(MANUAL_CTRL)
        , hover_height(1.0)
        , max_vel(2.0)
        , max_acc(1.0)
        , takeoff_height(1.5)
        , land_speed(0.5)
    {
        // 初始化订阅者和发布者
        state_sub = nh.subscribe<mavros_msgs::State>("mavros/state", 10,
                                                     &PositionController::stateCallback, this);
        odom_sub =
            nh.subscribe<nav_msgs::Odometry>("odom", 10, &PositionController::odomCallback, this);
        rc_sub = nh.subscribe<sensor_msgs::Joy>("rc", 10, &PositionController::rcCallback, this);
        cmd_sub = nh.subscribe<geometry_msgs::PoseStamped>("command/pose", 10,
                                                           &PositionController::cmdCallback, this);
        takeoff_land_sub = nh.subscribe<quadrotor_msgs::TakeoffLand>(
            "takeoff_land", 10, &PositionController::takeoffLandCallback, this);

        attitude_pub =
            nh.advertise<geometry_msgs::PoseStamped>("mavros/setpoint_attitude/attitude", 10);
        velocity_pub =
            nh.advertise<geometry_msgs::TwistStamped>("mavros/setpoint_velocity/cmd_vel", 10);

        arming_client = nh.serviceClient<mavros_msgs::CommandBool>("mavros/cmd/arming");
        set_mode_client = nh.serviceClient<mavros_msgs::SetMode>("mavros/set_mode");

        // 初始化状态
        state_init_time = ros::Time::now();
        hover_des.p = Vector3d(0, 0, hover_height);
    }

    // 状态回调
    void stateCallback(const mavros_msgs::State::ConstPtr& msg)
    {
        current_state = *msg;
    }

    // 里程计回调
    void odomCallback(const nav_msgs::Odometry::ConstPtr& msg)
    {
        odom_data.p = Vector3d(msg->pose.pose.position.x, msg->pose.pose.position.y,
                               msg->pose.pose.position.z);
        odom_data.v = Vector3d(msg->twist.twist.linear.x, msg->twist.twist.linear.y,
                               msg->twist.twist.linear.z);
        odom_data.q = Quaterniond(msg->pose.pose.orientation.w, msg->pose.pose.orientation.x,
                                  msg->pose.pose.orientation.y, msg->pose.pose.orientation.z);
        odom_data.stamp = msg->header.stamp;
    }

    // 遥控器回调
    void rcCallback(const sensor_msgs::Joy::ConstPtr& msg)
    {
        // 简化处理，实际应根据遥控器通道映射
        rc_data.sticks = Vector4d(msg->axes[0], msg->axes[1], msg->axes[2], msg->axes[3]);
        rc_data.enter_hover_mode = (msg->buttons[0] == 1);
        rc_data.is_hover_mode = (msg->buttons[1] == 1);
        rc_data.is_command_mode = (msg->buttons[2] == 1);
        rc_data.enter_command_mode = (msg->buttons[3] == 1);
        rc_data.toggle_reboot = (msg->buttons[4] == 1);
        rc_data.stamp = ros::Time::now();
    }

    // 命令回调
    void cmdCallback(const geometry_msgs::PoseStamped::ConstPtr& msg)
    {
        cmd_des.p = Vector3d(msg->pose.position.x, msg->pose.position.y, msg->pose.position.z);
        // 可以添加更多命令处理逻辑
    }

    // 起飞降落回调
    void takeoffLandCallback(const quadrotor_msgs::TakeoffLand::ConstPtr& msg)
    {
        takeoff_land_data = *msg;
    }

    // 检查是否接收到里程计数据
    bool odomIsReceived(const ros::Time& now) const
    {
        return (now - odom_data.stamp).toSec() < 0.5;
    }

    // 检查是否接收到命令
    bool cmdIsReceived(const ros::Time& now) const
    {
        // 简化实现，实际应根据命令时间戳判断
        return (cmd_des.p.norm() > 0.1);
    }

    // 检查是否接收到遥控器信号
    bool rcIsReceived(const ros::Time& now) const
    {
        return (now - rc_data.stamp).toSec() < 0.5;
    }

    // 检查是否已着陆
    bool getLanded() const
    {
        // 简化实现，实际应根据高度和速度判断
        return (odom_data.p.z() < 0.1 && odom_data.v.norm() < 0.1);
    }

    // 设置悬停期望位置（基于里程计）
    void setHoverWithOdom()
    {
        hover_des.p = odom_data.p;
        hover_des.p.z() = hover_height;  // 保持悬停高度
    }

    // 设置悬停期望位置（基于遥控器）
    void setHoverWithRC()
    {
        // 根据遥控器输入微调悬停位置
        hover_des.p.x() += rc_data.sticks[0] * 0.1;
        hover_des.p.y() += rc_data.sticks[1] * 0.1;
        hover_des.p.z() = hover_height + rc_data.sticks[2] * 0.1;
    }

    // 设置起飞/降落的起始位置
    void setStartPoseForTakeoffLand(const OdomData& odom)
    {
        if (state == AUTO_TAKEOFF)
        {
            takeoff_start_pose = odom;
        }
        else if (state == AUTO_LAND)
        {
            land_start_pose = odom;
        }
    }

    // 获取悬停期望状态
    DesiredState getHoverDesired() const
    {
        return hover_des;
    }

    // 获取命令期望状态
    DesiredState getCmdDesired() const
    {
        return cmd_des;
    }

    // 切换offboard模式
    bool toggleOffboardMode(bool on_off)
    {
        mavros_msgs::SetMode offb_set_mode;
        if (on_off)
        {
            state_before_offboard = current_state;
            offb_set_mode.request.custom_mode = "OFFBOARD";
        }
        else
        {
            offb_set_mode.request.custom_mode = state_before_offboard.mode;
        }

        return set_mode_client.call(offb_set_mode) && offb_set_mode.response.mode_sent;
    }

    // 切换arm/disarm状态
    bool toggleArmDisarm(bool arm)
    {
        mavros_msgs::CommandBool arm_cmd;
        arm_cmd.request.value = arm;
        return arming_client.call(arm_cmd) && arm_cmd.response.success;
    }

    // 位置控制器
    ControllerOutput positionControl(const DesiredState& des, const OdomData& odom)
    {
        ControllerOutput u;

        // 简单的PD控制器
        Vector3d ep = des.p - odom.p;
        Vector3d ev = des.v - odom.v;

        // 计算期望加速度
        Vector3d ad(0, 0, 0);
        double kp = 0.5, kd = 0.8;
        ad = kp * ep + kd * ev + des.a;

        // 限制加速度
        double anorm = ad.norm();
        if (anorm > max_acc)
        {
            ad = ad * (max_acc / anorm);
        }

        // 转换为力和姿态（简化实现）
        // 实际应根据无人机模型计算
        u.force = ad;
        u.yaw_rate = 0.0;

        return u;
    }

    // 状态机处理
    void process()
    {
        ros::Time now = ros::Time::now();
        DesiredState des;
        bool state_changed = false;

        switch (state)
        {
            case MANUAL_CTRL:
                if (rc_data.enter_hover_mode && odomIsReceived(now))
                {
                    if (!cmdIsReceived(now) && odom_data.v.norm() < 3.0)
                    {
                        state = AUTO_HOVER;
                        setHoverWithOdom();
                        toggleOffboardMode(true);
                        state_changed = true;
                    }
                }
                else if (takeoff_land_data.triggered &&
                         takeoff_land_data.takeoff_land_cmd == quadrotor_msgs::TakeoffLand::TAKEOFF)
                {
                    if (odomIsReceived(now) && !cmdIsReceived(now) && odom_data.v.norm() < 0.1 &&
                        getLanded())
                    {
                        state = AUTO_TAKEOFF;
                        setStartPoseForTakeoffLand(odom_data);
                        toggleOffboardMode(true);

                        // 等待模式切换
                        ros::Duration(0.1).sleep();
                        toggleArmDisarm(true);

                        state_changed = true;
                    }
                }
                break;

            case AUTO_HOVER:
                if (!rc_data.is_hover_mode || !odomIsReceived(now))
                {
                    state = MANUAL_CTRL;
                    toggleOffboardMode(false);
                    state_changed = true;
                }
                else if (rc_data.is_command_mode && cmdIsReceived(now))
                {
                    if (current_state.mode == "OFFBOARD")
                    {
                        state = CMD_CTRL;
                        des = getCmdDesired();
                        state_changed = true;
                    }
                }
                else if (takeoff_land_data.triggered &&
                         takeoff_land_data.takeoff_land_cmd == quadrotor_msgs::TakeoffLand::LAND)
                {
                    state = AUTO_LAND;
                    setStartPoseForTakeoffLand(odom_data);
                    state_changed = true;
                }
                else
                {
                    setHoverWithRC();
                    des = getHoverDesired();
                }
                break;

            case CMD_CTRL:
                if (!rc_data.is_command_mode || !cmdIsReceived(now))
                {
                    state = AUTO_HOVER;
                    des = getHoverDesired();
                    state_changed = true;
                }
                else
                {
                    des = getCmdDesired();
                }
                break;

            case AUTO_TAKEOFF:
                if (!odomIsReceived(now))
                {
                    state = MANUAL_CTRL;
                    toggleOffboardMode(false);
                    state_changed = true;
                }
                else
                {
                    // 起飞轨迹生成
                    double takeoff_time = (now - state_init_time).toSec();
                    des.p = takeoff_start_pose.p;
                    des.p.z() =
                        takeoff_start_pose.p.z() + takeoff_height * (1 - exp(-takeoff_time));

                    // 检查是否到达目标高度
                    if (fabs(odom_data.p.z() - (takeoff_start_pose.p.z() + takeoff_height)) < 0.1)
                    {
                        state = AUTO_HOVER;
                        setHoverWithOdom();
                        state_changed = true;
                    }
                }
                break;

            case AUTO_LAND:
                if (!odomIsReceived(now))
                {
                    state = MANUAL_CTRL;
                    toggleOffboardMode(false);
                    state_changed = true;
                }
                else
                {
                    // 降落轨迹生成
                    double land_time = (now - state_init_time).toSec();
                    des.p = land_start_pose.p;
                    des.p.z() = land_start_pose.p.z() * exp(-land_time * land_speed);

                    // 检查是否着陆
                    if (getLanded())
                    {
                        toggleArmDisarm(false);
                        state = MANUAL_CTRL;
                        toggleOffboardMode(false);
                        state_changed = true;
                    }
                }
                break;
        }

        // 如果状态改变，重置状态时间
        if (state_changed)
        {
            state_init_time = now;
        }

        // 执行控制
        if (state != MANUAL_CTRL)
        {
            ControllerOutput u = positionControl(des, odom_data);

            // 发布控制指令
            if (state == CMD_CTRL)
            {
                // 使用速度控制
                geometry_msgs::TwistStamped vel_msg;
                vel_msg.header.stamp = now;
                vel_msg.twist.linear.x = u.force.x();
                vel_msg.twist.linear.y = u.force.y();
                vel_msg.twist.linear.z = u.force.z();
                vel_msg.twist.angular.z = u.yaw_rate;
                velocity_pub.publish(vel_msg);
            }
            else
            {
                // 使用姿态控制
                geometry_msgs::PoseStamped att_msg;
                att_msg.header.stamp = now;
                // 简化实现，实际应根据力向量计算姿态
                att_msg.pose.position.x = des.p.x();
                att_msg.pose.position.y = des.p.y();
                att_msg.pose.position.z = des.p.z();
                attitude_pub.publish(att_msg);
            }
        }
    }

    // 运行主循环
    void run()
    {
        ros::Rate rate(30);  // 30Hz

        while (ros::ok())
        {
            ros::spinOnce();
            process();
            rate.sleep();
        }
    }
};

int main(int argc, char** argv)
{
    ros::init(argc, argv, "px4_position_controller");
    PositionController controller;
    controller.run();
    return 0;
}