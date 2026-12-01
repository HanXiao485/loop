#include <cmath>
#include <cstdint>
#include <limits>
#include <string>

#include <livox_ros_driver/CustomMsg.h>
#include <ros/ros.h>
#include <sensor_msgs/Imu.h>

namespace {

class LivoxTimeSync {
 public:
  LivoxTimeSync() : private_nh_("~") {
    private_nh_.param<std::string>("mode", mode_, "receipt");
    private_nh_.param<std::string>("lidar_input", lidar_input_, "/livox/lidar");
    private_nh_.param<std::string>("imu_input", imu_input_, "/livox/imu");
    private_nh_.param<std::string>("lidar_output", lidar_output_, "/livox/ros_time/lidar");
    private_nh_.param<std::string>("imu_output", imu_output_, "/livox/ros_time/imu");
    private_nh_.param("explicit_offset_sec", explicit_offset_sec_, 0.0);
    private_nh_.param("reset_tolerance_sec", reset_tolerance_sec_, 0.5);

    if (mode_ != "receipt" && mode_ != "explicit" && mode_ != "passthrough") {
      ROS_FATAL_STREAM("Unsupported clock normalization mode: " << mode_);
      ros::shutdown();
      return;
    }
    if (!std::isfinite(explicit_offset_sec_) || std::abs(explicit_offset_sec_) > 4e9 || reset_tolerance_sec_ < 0.0 ||
      reset_tolerance_sec_ > 3600.0 ||
        !std::isfinite(reset_tolerance_sec_)) {
      ROS_FATAL("Clock normalization parameters must be finite and reset_tolerance_sec non-negative");
      ros::shutdown();
      return;
    }

    reset_tolerance_ns_ = static_cast<uint64_t>(std::llround(reset_tolerance_sec_ * 1e9));
    if (mode_ == "explicit") {
      offset_ns_ = static_cast<int64_t>(std::llround(explicit_offset_sec_ * 1e9));
      offset_ready_ = true;
      ROS_INFO_STREAM("Livox clock normalization uses explicit fixed offset "
                      << explicit_offset_sec_ << " s");
    } else if (mode_ == "passthrough") {
      offset_ready_ = true;
      ROS_WARN("Livox time sync is in passthrough mode; timestamps are not changed");
    }

    lidar_pub_ = nh_.advertise<livox_ros_driver::CustomMsg>(lidar_output_, 10);
    imu_pub_ = nh_.advertise<sensor_msgs::Imu>(imu_output_, 200);
    lidar_sub_ = nh_.subscribe(lidar_input_, 10, &LivoxTimeSync::lidarCallback, this);
    imu_sub_ = nh_.subscribe(imu_input_, 200, &LivoxTimeSync::imuCallback, this);
  }

 private:
  bool observeDeviceTime(uint64_t device_ns, uint64_t& last_ns, bool& seen,
                         const char* stream_name) {
    if (faulted_) {
      return false;
    }
    if (seen && device_ns < last_ns && last_ns - device_ns > reset_tolerance_ns_) {
      faulted_ = true;
      ROS_FATAL_STREAM("Livox " << stream_name << " clock moved backward by "
                                 << (last_ns - device_ns) / 1e9
                                 << " s; clock normalization is latched off until node restart");
      return false;
    }
    if (!seen || device_ns > last_ns) {
      last_ns = device_ns;
    }
    seen = true;
    return true;
  }

  bool mapTime(uint64_t device_ns, uint64_t& ros_ns) const {
    if (mode_ == "passthrough") {
      ros_ns = device_ns;
      return true;
    }
    if (!offset_ready_) {
      return false;
    }
    const __int128 mapped = static_cast<__int128>(device_ns) + offset_ns_;
    if (mapped <= 0 || mapped > 4294967295999999999LL) {
      return false;
    }
    ros_ns = static_cast<uint64_t>(mapped);
    return true;
  }

  void lidarCallback(const livox_ros_driver::CustomMsg::ConstPtr& input) {
    const uint64_t device_ns = input->timebase;
    const ros::Time receipt = ros::Time::now();
    if (receipt.isZero() || device_ns == 0) {
      return;
    }
    if (!observeDeviceTime(device_ns, last_lidar_ns_, lidar_seen_, "lidar")) {
      return;
    }

    if (mode_ == "receipt" && !offset_ready_) {
      offset_ns_ = static_cast<int64_t>(receipt.toNSec()) - static_cast<int64_t>(device_ns);
      offset_ready_ = true;
      ROS_WARN_STREAM("Anchored Livox device clock to first lidar callback receipt with fixed offset "
                      << offset_ns_ / 1e9
                      << " s; this includes transport and callback latency and is not hardware sync");
    }

    uint64_t mapped_ns = 0;
    if (!mapTime(device_ns, mapped_ns)) {
      faulted_ = true;
      ROS_FATAL("Mapped lidar timestamp is outside the ROS time range; outputs are latched off");
      return;
    }
    if (mode_ == "receipt" && std::abs(receipt.toSec() - mapped_ns / 1e9) > 1.0) {
      faulted_ = true;
      ROS_FATAL("Device/ROS clocks diverged by more than 1 s; outputs latched off until restart");
      return;
    }

    livox_ros_driver::CustomMsg output = *input;
    output.timebase = mapped_ns;
    output.header.stamp.fromNSec(mapped_ns);
    lidar_pub_.publish(output);
  }

  void imuCallback(const sensor_msgs::Imu::ConstPtr& input) {
    const uint64_t device_ns = input->header.stamp.toNSec();
    if (!observeDeviceTime(device_ns, last_imu_ns_, imu_seen_, "IMU")) {
      return;
    }
    if (!offset_ready_) {
      ROS_WARN_THROTTLE(5.0, "Dropping Livox IMU until the first lidar anchors the shared clock offset");
      return;
    }

    uint64_t mapped_ns = 0;
    if (!mapTime(device_ns, mapped_ns)) {
      faulted_ = true;
      ROS_FATAL("Mapped IMU timestamp is outside the ROS time range; outputs are latched off");
      return;
    }

    sensor_msgs::Imu output = *input;
    output.header.stamp.fromNSec(mapped_ns);
    imu_pub_.publish(output);
  }

  ros::NodeHandle nh_;
  ros::NodeHandle private_nh_;
  ros::Subscriber lidar_sub_;
  ros::Subscriber imu_sub_;
  ros::Publisher lidar_pub_;
  ros::Publisher imu_pub_;
  std::string mode_;
  std::string lidar_input_;
  std::string imu_input_;
  std::string lidar_output_;
  std::string imu_output_;
  double explicit_offset_sec_ = 0.0;
  double reset_tolerance_sec_ = 0.5;
  int64_t offset_ns_ = 0;
  uint64_t reset_tolerance_ns_ = 0;
  uint64_t last_lidar_ns_ = 0;
  uint64_t last_imu_ns_ = 0;
  bool offset_ready_ = false;
  bool lidar_seen_ = false;
  bool imu_seen_ = false;
  bool faulted_ = false;
};

}  // namespace

int main(int argc, char** argv) {
  ros::init(argc, argv, "livox_time_sync");
  LivoxTimeSync time_sync;
  ros::spin();
  return 0;
}