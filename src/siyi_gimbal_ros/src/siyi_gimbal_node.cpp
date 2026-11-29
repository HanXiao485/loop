#include <algorithm>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>
#include <utility>

#include <geometry_msgs/Twist.h>
#include <geometry_msgs/Vector3.h>
#include <ros/ros.h>
#include <std_msgs/Float32.h>
#include <std_msgs/String.h>
#include <std_msgs/UInt8.h>
#include <std_srvs/Trigger.h>

#include <siyi_gimbal_ros/AutoFocus.h>
#include <siyi_gimbal_ros/GimbalAttitude.h>
#include <siyi_gimbal_ros/GimbalStatus.h>
#include <siyi_gimbal_ros/ManualMove.h>
#include <siyi_gimbal_ros/SetAngle.h>
#include <siyi_gimbal_ros/SetMode.h>
#include <siyi_gimbal_ros/SetZoom.h>
#include <siyi_gimbal_ros/client.hpp>

namespace siyi_gimbal_ros
{

class SiyiGimbalNode
{
public:
  SiyiGimbalNode() : nh_(), pnh_("~"), last_cmd_vel_time_(0.0), last_cmd_vel_pair_(0, 0)
  {
    pnh_.param<std::string>("frame_id", frame_id_, "siyi_gimbal");
    pnh_.param<double>("cmd_vel_timeout", cmd_vel_timeout_, 0.25);

    std::string transport_name;
    pnh_.param<std::string>("transport", transport_name, "udp");
    double timeout = 0.5;
    double transport_timeout = 0.05;
    bool debug = false;
    pnh_.param<double>("request_timeout", timeout, 0.5);
    pnh_.param<double>("transport_timeout", transport_timeout, 0.05);
    pnh_.param<bool>("debug", debug, false);

    std::unique_ptr<BaseTransport> transport;
    if (transport_name == "udp")
    {
      std::string udp_ip;
      std::string udp_bind_ip;
      int udp_port = 37260;
      int udp_bind_port = 0;
      pnh_.param<std::string>("udp_ip", udp_ip, "192.168.144.25");
      pnh_.param<int>("udp_port", udp_port, 37260);
      pnh_.param<std::string>("udp_bind_ip", udp_bind_ip, "");
      pnh_.param<int>("udp_bind_port", udp_bind_port, 0);
      transport.reset(new UdpTransport(udp_ip, udp_port, udp_bind_ip, udp_bind_port, transport_timeout));
    }
    else if (transport_name == "serial" || transport_name == "uart")
    {
      std::string serial_port;
      int baudrate = 115200;
      pnh_.param<std::string>("serial_port", serial_port, "/dev/ttyUSB0");
      pnh_.param<int>("baudrate", baudrate, 115200);
      transport.reset(new SerialTransport(serial_port, baudrate, transport_timeout));
    }
    else
    {
      throw std::runtime_error("~transport must be udp or serial");
    }

    client_.reset(new SiyiClient(std::move(transport), timeout, debug));
    client_->addCallback(CMD_ATTITUDE, [this](const SiyiFrame& frame) { onAttitudeFrame(frame); });
    client_->addCallback(CMD_FEEDBACK, [this](const SiyiFrame& frame) { onFeedbackFrame(frame); });

    att_pub_ = nh_.advertise<GimbalAttitude>("attitude", 20);
    status_pub_ = nh_.advertise<GimbalStatus>("status", 5);
    zoom_pub_ = nh_.advertise<std_msgs::Float32>("zoom", 5);
    feedback_pub_ = nh_.advertise<std_msgs::UInt8>("feedback", 10);
    connection_pub_ = nh_.advertise<std_msgs::String>("connection_state", 2, true);

    cmd_vel_sub_ = nh_.subscribe("cmd_vel", 10, &SiyiGimbalNode::onCmdVel, this);
    cmd_angle_sub_ = nh_.subscribe("cmd_angle", 10, &SiyiGimbalNode::onCmdAngle, this);

    center_srv_ = nh_.advertiseService("center", &SiyiGimbalNode::srvCenter, this);
    take_photo_srv_ = nh_.advertiseService("take_photo", &SiyiGimbalNode::srvTakePhoto, this);
    toggle_record_srv_ = nh_.advertiseService("toggle_record", &SiyiGimbalNode::srvToggleRecord, this);
    set_angle_srv_ = nh_.advertiseService("set_angle", &SiyiGimbalNode::srvSetAngle, this);
    set_zoom_srv_ = nh_.advertiseService("set_zoom", &SiyiGimbalNode::srvSetZoom, this);
    set_mode_srv_ = nh_.advertiseService("set_mode", &SiyiGimbalNode::srvSetMode, this);
    manual_move_srv_ = nh_.advertiseService("manual_move", &SiyiGimbalNode::srvManualMove, this);
    auto_focus_srv_ = nh_.advertiseService("auto_focus", &SiyiGimbalNode::srvAutoFocus, this);
    request_status_srv_ = nh_.advertiseService("request_status", &SiyiGimbalNode::srvRequestStatus, this);
    set_utc_now_srv_ = nh_.advertiseService("set_utc_now", &SiyiGimbalNode::srvSetUtcNow, this);
  }

  ~SiyiGimbalNode()
  {
    shutdown();
  }

  void start()
  {
    client_->open();
    publishConnection("open");

    bool use_stream = true;
    int stream_freq = 10;
    double attitude_poll_rate = 5.0;
    double status_poll_rate = 1.0;
    double zoom_poll_rate = 1.0;
    pnh_.param<bool>("use_stream", use_stream, true);
    pnh_.param<int>("attitude_stream_freq", stream_freq, 10);
    pnh_.param<double>("attitude_poll_rate", attitude_poll_rate, 5.0);
    pnh_.param<double>("status_poll_rate", status_poll_rate, 1.0);
    pnh_.param<double>("zoom_poll_rate", zoom_poll_rate, 1.0);

    if (use_stream)
    {
      try
      {
        client_->setGimbalStream(DATA_STREAM_ATTITUDE, stream_freq);
        ROS_INFO("SIYI attitude stream enabled at %d Hz", stream_freq);
      }
      catch (const std::exception& e)
      {
        ROS_WARN("Failed to enable SIYI attitude stream, falling back to polling: %s", e.what());
        use_stream = false;
      }
    }

    if (!use_stream && attitude_poll_rate > 0.0)
    {
      attitude_timer_ = nh_.createTimer(ros::Duration(1.0 / attitude_poll_rate), &SiyiGimbalNode::pollAttitude, this);
    }

    if (status_poll_rate > 0.0)
    {
      status_timer_ = nh_.createTimer(ros::Duration(1.0 / status_poll_rate), &SiyiGimbalNode::pollStatus, this);
    }

    if (zoom_poll_rate > 0.0)
    {
      zoom_timer_ = nh_.createTimer(ros::Duration(1.0 / zoom_poll_rate), &SiyiGimbalNode::pollZoom, this);
    }

    cmd_vel_watchdog_timer_ = nh_.createTimer(ros::Duration(0.05), &SiyiGimbalNode::cmdVelWatchdog, this);
  }

  void shutdown()
  {
    if (!client_)
    {
      return;
    }
    try
    {
      try
      {
        client_->setGimbalStream(DATA_STREAM_ATTITUDE, 0);
      }
      catch (...)
      {
      }
      client_->close();
      publishConnection("closed");
    }
    catch (...)
    {
    }
  }

private:
  void publishConnection(const std::string& state)
  {
    std_msgs::String msg;
    msg.data = state;
    connection_pub_.publish(msg);
  }

  void publishAttitude(const Attitude& att)
  {
    GimbalAttitude msg;
    msg.header.stamp = ros::Time::now();
    msg.header.frame_id = frame_id_;
    msg.yaw = att.yaw;
    msg.pitch = att.pitch;
    msg.roll = att.roll;
    msg.yaw_velocity = att.yaw_velocity;
    msg.pitch_velocity = att.pitch_velocity;
    msg.roll_velocity = att.roll_velocity;
    att_pub_.publish(msg);
  }

  void publishStatus(const ConfigStatus& st)
  {
    GimbalStatus msg;
    msg.header.stamp = ros::Time::now();
    msg.header.frame_id = frame_id_;
    msg.hdr_enabled = st.hdr_enabled;
    msg.record_status = st.record_status;
    msg.record_status_text = recordStatusText(st.record_status);
    msg.motion_mode = st.motion_mode;
    msg.motion_mode_text = modeText(st.motion_mode);
    msg.mounting_dir = st.mounting_dir;
    msg.mounting_dir_text = mountingDirText(st.mounting_dir);
    msg.video_output = st.video_output;
    msg.video_output_text = videoOutputText(st.video_output);
    status_pub_.publish(msg);
  }

  void onAttitudeFrame(const SiyiFrame& frame)
  {
    try
    {
      publishAttitude(SiyiClient::parseAttitude(frame.data));
    }
    catch (const std::exception& e)
    {
      ROS_WARN_THROTTLE(2.0, "Bad SIYI attitude frame: %s", e.what());
    }
  }

  void onFeedbackFrame(const SiyiFrame& frame)
  {
    if (!frame.data.empty())
    {
      std_msgs::UInt8 msg;
      msg.data = frame.data[0];
      feedback_pub_.publish(msg);
    }
  }

  void onCmdVel(const geometry_msgs::Twist::ConstPtr& msg)
  {
    const int yaw = static_cast<int>(std::lround(std::max(-100.0, std::min(100.0, msg->angular.z))));
    const int pitch = static_cast<int>(std::lround(std::max(-100.0, std::min(100.0, msg->angular.y))));
    {
      std::lock_guard<std::mutex> lock(cmd_vel_mutex_);
      last_cmd_vel_time_ = ros::Time::now().toSec();
      last_cmd_vel_pair_ = std::make_pair(yaw, pitch);
    }
    try
    {
      client_->turn(yaw, pitch);
    }
    catch (const std::exception& e)
    {
      ROS_WARN_THROTTLE(1.0, "cmd_vel turn failed: %s", e.what());
    }
  }

  void onCmdAngle(const geometry_msgs::Vector3::ConstPtr& msg)
  {
    try
    {
      auto res = client_->setAngle(msg->x, msg->y);
      ROS_DEBUG("set_angle -> yaw %.1f pitch %.1f roll %.1f", res.yaw, res.pitch, res.roll);
    }
    catch (const std::exception& e)
    {
      ROS_WARN_THROTTLE(1.0, "cmd_angle failed: %s", e.what());
    }
  }

  void cmdVelWatchdog(const ros::TimerEvent&)
  {
    std::pair<int, int> last_pair;
    double last_time = 0.0;
    {
      std::lock_guard<std::mutex> lock(cmd_vel_mutex_);
      last_time = last_cmd_vel_time_;
      last_pair = last_cmd_vel_pair_;
    }

    if (last_time <= 0.0)
    {
      return;
    }

    if (ros::Time::now().toSec() - last_time > cmd_vel_timeout_ && last_pair != std::make_pair(0, 0))
    {
      {
        std::lock_guard<std::mutex> lock(cmd_vel_mutex_);
        last_cmd_vel_pair_ = std::make_pair(0, 0);
      }
      try
      {
        client_->turn(0, 0);
      }
      catch (const std::exception& e)
      {
        ROS_WARN_THROTTLE(1.0, "cmd_vel stop failed: %s", e.what());
      }
    }
  }

  void pollAttitude(const ros::TimerEvent&)
  {
    try
    {
      publishAttitude(client_->getAttitude());
    }
    catch (const std::exception& e)
    {
      ROS_WARN_THROTTLE(2.0, "attitude poll failed: %s", e.what());
    }
  }

  void pollStatus(const ros::TimerEvent&)
  {
    try
    {
      publishStatus(client_->getConfig());
    }
    catch (const std::exception& e)
    {
      ROS_WARN_THROTTLE(5.0, "status poll failed: %s", e.what());
    }
  }

  void pollZoom(const ros::TimerEvent&)
  {
    try
    {
      std_msgs::Float32 msg;
      msg.data = client_->getCurrentZoom();
      zoom_pub_.publish(msg);
    }
    catch (const std::exception& e)
    {
      ROS_WARN_THROTTLE(5.0, "zoom poll failed: %s", e.what());
    }
  }

  bool srvCenter(std_srvs::Trigger::Request&, std_srvs::Trigger::Response& res)
  {
    try
    {
      const bool ok = client_->center();
      res.success = ok;
      res.message = ok ? "center sent" : "center rejected";
    }
    catch (const std::exception& e)
    {
      res.success = false;
      res.message = e.what();
    }
    return true;
  }

  bool srvTakePhoto(std_srvs::Trigger::Request&, std_srvs::Trigger::Response& res)
  {
    try
    {
      client_->takePhoto();
      res.success = true;
      res.message = "take_photo sent; listen on feedback topic for result";
    }
    catch (const std::exception& e)
    {
      res.success = false;
      res.message = e.what();
    }
    return true;
  }

  bool srvToggleRecord(std_srvs::Trigger::Request&, std_srvs::Trigger::Response& res)
  {
    try
    {
      client_->toggleRecord();
      res.success = true;
      res.message = "toggle_record sent; listen on status/feedback for result";
    }
    catch (const std::exception& e)
    {
      res.success = false;
      res.message = e.what();
    }
    return true;
  }

  bool srvSetAngle(SetAngle::Request& req, SetAngle::Response& res)
  {
    try
    {
      auto out = client_->setAngle(req.yaw, req.pitch);
      res.success = true;
      res.message = "set_angle accepted";
      res.current_yaw = out.yaw;
      res.current_pitch = out.pitch;
      res.current_roll = out.roll;
    }
    catch (const std::exception& e)
    {
      res.success = false;
      res.message = e.what();
      res.current_yaw = 0.0;
      res.current_pitch = 0.0;
      res.current_roll = 0.0;
    }
    return true;
  }

  bool srvSetZoom(SetZoom::Request& req, SetZoom::Response& res)
  {
    try
    {
      const bool ok = client_->absoluteZoom(req.zoom);
      res.success = ok;
      res.message = ok ? "set_zoom accepted" : "set_zoom rejected";
    }
    catch (const std::exception& e)
    {
      res.success = false;
      res.message = e.what();
    }
    return true;
  }

  bool srvSetMode(SetMode::Request& req, SetMode::Response& res)
  {
    try
    {
      client_->setMode(req.mode);
      res.success = true;
      res.message = "set_mode sent";
    }
    catch (const std::exception& e)
    {
      res.success = false;
      res.message = e.what();
    }
    return true;
  }

  bool srvManualMove(ManualMove::Request& req, ManualMove::Response& res)
  {
    try
    {
      const bool ok = client_->turn(req.yaw_speed, req.pitch_speed);
      res.success = ok;
      res.message = ok ? "manual_move accepted" : "manual_move rejected";
    }
    catch (const std::exception& e)
    {
      res.success = false;
      res.message = e.what();
    }
    return true;
  }

  bool srvAutoFocus(AutoFocus::Request& req, AutoFocus::Response& res)
  {
    try
    {
      const bool ok = client_->autoFocus(req.x, req.y);
      res.success = ok;
      res.message = ok ? "auto_focus accepted" : "auto_focus rejected";
    }
    catch (const std::exception& e)
    {
      res.success = false;
      res.message = e.what();
    }
    return true;
  }

  bool srvRequestStatus(std_srvs::Trigger::Request&, std_srvs::Trigger::Response& res)
  {
    try
    {
      publishStatus(client_->getConfig());
      res.success = true;
      res.message = "status published";
    }
    catch (const std::exception& e)
    {
      res.success = false;
      res.message = e.what();
    }
    return true;
  }

  bool srvSetUtcNow(std_srvs::Trigger::Request&, std_srvs::Trigger::Response& res)
  {
    try
    {
      const bool ok = client_->setUtcNow();
      res.success = ok;
      res.message = ok ? "UTC set" : "UTC rejected";
    }
    catch (const std::exception& e)
    {
      res.success = false;
      res.message = e.what();
    }
    return true;
  }

  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  std::string frame_id_;
  double cmd_vel_timeout_;
  std::unique_ptr<SiyiClient> client_;

  ros::Publisher att_pub_;
  ros::Publisher status_pub_;
  ros::Publisher zoom_pub_;
  ros::Publisher feedback_pub_;
  ros::Publisher connection_pub_;

  ros::Subscriber cmd_vel_sub_;
  ros::Subscriber cmd_angle_sub_;

  ros::ServiceServer center_srv_;
  ros::ServiceServer take_photo_srv_;
  ros::ServiceServer toggle_record_srv_;
  ros::ServiceServer set_angle_srv_;
  ros::ServiceServer set_zoom_srv_;
  ros::ServiceServer set_mode_srv_;
  ros::ServiceServer manual_move_srv_;
  ros::ServiceServer auto_focus_srv_;
  ros::ServiceServer request_status_srv_;
  ros::ServiceServer set_utc_now_srv_;

  ros::Timer attitude_timer_;
  ros::Timer status_timer_;
  ros::Timer zoom_timer_;
  ros::Timer cmd_vel_watchdog_timer_;

  std::mutex cmd_vel_mutex_;
  double last_cmd_vel_time_;
  std::pair<int, int> last_cmd_vel_pair_;
};

}  // namespace siyi_gimbal_ros

int main(int argc, char** argv)
{
  ros::init(argc, argv, "siyi_gimbal");
  try
  {
    siyi_gimbal_ros::SiyiGimbalNode node;
    node.start();
    ros::spin();
  }
  catch (const std::exception& e)
  {
    ROS_FATAL("SIYI gimbal node failed: %s", e.what());
    return 1;
  }
  return 0;
}
