#include <mutex>

#include <geometry_msgs/Twist.h>
#include <geometry_msgs/TwistStamped.h>
#include <ros/ros.h>

class VelocityControlNode
{
public:
    VelocityControlNode()
        : nh_()
        , private_nh_("~")
        , command_received_(false)
        , last_command_time_(0.0)
    {
        private_nh_.param<std::string>("command_topic", command_topic_, "/cmd_vel");
        private_nh_.param<std::string>("output_topic", output_topic_,
                                       "/mavros/setpoint_velocity/cmd_vel");
        private_nh_.param<double>("publish_rate", publish_rate_, 50.0);
        private_nh_.param<double>("command_timeout", command_timeout_, 0.5);
        private_nh_.param<std::string>("frame_id", frame_id_, "base_link");

        if (publish_rate_ <= 0.0)
        {
            ROS_WARN("publish_rate must be positive; using 50 Hz");
            publish_rate_ = 50.0;
        }
        if (command_timeout_ < 0.0)
        {
            ROS_WARN("command_timeout cannot be negative; disabling timeout");
            command_timeout_ = 0.0;
        }

        command_sub_ = nh_.subscribe(command_topic_, 10,
                                     &VelocityControlNode::commandCallback, this);
        velocity_pub_ = nh_.advertise<geometry_msgs::TwistStamped>(output_topic_, 10);
        publish_timer_ = nh_.createTimer(ros::Duration(1.0 / publish_rate_),
                                         &VelocityControlNode::publishTimerCallback, this);

        ROS_INFO("Velocity control started: %s -> %s at %.1f Hz",
                 command_topic_.c_str(), output_topic_.c_str(), publish_rate_);
        ROS_INFO("Command timeout: %.2f s (0 disables timeout)", command_timeout_);
    }

private:
    void commandCallback(const geometry_msgs::Twist::ConstPtr& message)
    {
        std::lock_guard<std::mutex> lock(command_mutex_);
        last_command_ = *message;
        last_command_time_ = ros::Time::now();
        command_received_ = true;
    }

    void publishTimerCallback(const ros::TimerEvent&)
    {
        geometry_msgs::Twist command;
        bool publish_zero = false;
        const ros::Time now = ros::Time::now();

        {
            std::lock_guard<std::mutex> lock(command_mutex_);
            command = last_command_;

            const bool timed_out = command_timeout_ > 0.0 && command_received_ &&
                                   (now - last_command_time_).toSec() > command_timeout_;
            if (timed_out)
            {
                command = geometry_msgs::Twist();
                publish_zero = true;
            }
        }

        geometry_msgs::TwistStamped output;
        output.header.stamp = now;
        output.header.frame_id = frame_id_;
        output.twist = command;
        velocity_pub_.publish(output);

        if (publish_zero)
        {
            ROS_WARN_THROTTLE(1.0, "Velocity command timed out; publishing zero velocity");
        }
    }

    ros::NodeHandle nh_;
    ros::NodeHandle private_nh_;
    ros::Subscriber command_sub_;
    ros::Publisher velocity_pub_;
    ros::Timer publish_timer_;

    std::mutex command_mutex_;
    geometry_msgs::Twist last_command_;
    bool command_received_;
    ros::Time last_command_time_;

    std::string command_topic_;
    std::string output_topic_;
    std::string frame_id_ = "base_link";
    double publish_rate_;
    double command_timeout_;
};

int main(int argc, char** argv)
{
    ros::init(argc, argv, "velocity_control");
    VelocityControlNode node;
    ros::spin();
    return 0;
}
