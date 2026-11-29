#include <ros/ros.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/CompressedImage.h>
#include <std_msgs/Int8.h>
#include <cv_bridge/cv_bridge.h>

#include "photo_function/triaxial_dual_spectrum_sdk.h"
#include "photo_function/RotateGimbal.h"
#include "photo_function/CenterGimbal.h"
#include "photo_function/GetAttitude.h"
#include "photo_function/SetAngle.h"
#include "photo_function/SingleAxisControl.h"
#include "photo_function/ManualZoom.h"
#include "photo_function/TakePhoto.h"
#include "photo_function/StartRecording.h"
#include "photo_function/StopRecording.h"
#include "photo_function/SetUtcTime.h"
#include "photo_function/GetConnectionStatus.h"

class TriaxialDualSpectrumServiceNode
{
public:
    TriaxialDualSpectrumServiceNode() : nh_("~")
    {
        // Get camera parameters
        nh_.param("camera_ip", camera_ip_, std::string("192.168.42.114"));
        nh_.param("camera_port", camera_port_, 49125);
        nh_.param("enable_rtsp", enable_rtsp_, true);
        nh_.param("save_path", save_path_, std::string("/tmp/camera_data"));
        nh_.param("publish_image", publish_image_, true);
        nh_.param("image_topic", image_topic_, std::string("/camera_data"));
        nh_.param("frame_id", frame_id_, std::string("tcp_gimbal_cam"));
        nh_.param("publish_rate", publish_rate_, 30.0);

        ROS_INFO("Triaxial Dual Spectrum Camera parameters:");
        ROS_INFO("  - Camera IP: %s", camera_ip_.c_str());
        ROS_INFO("  - Camera Port: %d", camera_port_);
        ROS_INFO("  - Enable RTSP: %s", enable_rtsp_ ? "true" : "false");
        ROS_INFO("  - Save path: %s", save_path_.c_str());
        ROS_INFO("  - Publish image: %s", publish_image_ ? "true" : "false");
        if (publish_image_)
        {
            ROS_INFO("  - Image topic: %s", image_topic_.c_str());
            ROS_INFO("  - Frame ID: %s", frame_id_.c_str());
            ROS_INFO("  - Publish rate: %.1f Hz", publish_rate_);
        }

        // Initialize SDK
        sdk_ = std::make_unique<photo_function::TriaxialDualSpectrumSDK>(camera_ip_, camera_port_,
                                                                         save_path_, enable_rtsp_);

        // Initialize image publishers
        if (publish_image_ && enable_rtsp_)
        {
            image_pub_ = nh_.advertise<sensor_msgs::Image>(image_topic_, 1);
            compressed_pub_ =
                nh_.advertise<sensor_msgs::CompressedImage>(image_topic_ + "/compressed", 1);
            image_timer_ =
                nh_.createTimer(ros::Duration(1.0 / publish_rate_),
                                &TriaxialDualSpectrumServiceNode::imageTimerCallback, this);
        }

        // Initialize services
        initializeServices();

        // Initialize photo topics
        photo_mode_sub_ = nh_.subscribe("/photo_mode", 1,
                                        &TriaxialDualSpectrumServiceNode::photoModeCallback, this);
        photo_state_pub_ = nh_.advertise<std_msgs::Int8>("/photo_state", 1);

        ROS_INFO("Triaxial Dual Spectrum Service Node initialized");
    }

    ~TriaxialDualSpectrumServiceNode()
    {
        if (sdk_)
        {
            sdk_->Close();
        }
    }

private:
    void initializeServices()
    {
        // Gimbal control services
        rotate_gimbal_srv_ = nh_.advertiseService(
            "/camera/rotate_gimbal", &TriaxialDualSpectrumServiceNode::rotateGimbalCallback, this);
        center_gimbal_srv_ = nh_.advertiseService(
            "/camera/center_gimbal", &TriaxialDualSpectrumServiceNode::centerGimbalCallback, this);
        get_attitude_srv_ = nh_.advertiseService(
            "/camera/get_attitude", &TriaxialDualSpectrumServiceNode::getAttitudeCallback, this);
        set_angle_srv_ = nh_.advertiseService(
            "/camera/set_angle", &TriaxialDualSpectrumServiceNode::setAngleCallback, this);
        single_axis_control_srv_ =
            nh_.advertiseService("/camera/single_axis_control",
                                 &TriaxialDualSpectrumServiceNode::singleAxisControlCallback, this);

        // Camera control services
        manual_zoom_srv_ = nh_.advertiseService(
            "/camera/manual_zoom", &TriaxialDualSpectrumServiceNode::manualZoomCallback, this);
        take_photo_srv_ = nh_.advertiseService(
            "/camera/take_photo", &TriaxialDualSpectrumServiceNode::takePhotoCallback, this);
        start_recording_srv_ =
            nh_.advertiseService("/camera/start_recording",
                                 &TriaxialDualSpectrumServiceNode::startRecordingCallback, this);
        stop_recording_srv_ =
            nh_.advertiseService("/camera/stop_recording",
                                 &TriaxialDualSpectrumServiceNode::stopRecordingCallback, this);

        // System management services
        set_utc_time_srv_ = nh_.advertiseService(
            "/camera/set_utc_time", &TriaxialDualSpectrumServiceNode::setUtcTimeCallback, this);
        get_connection_status_srv_ = nh_.advertiseService(
            "/camera/get_connection_status",
            &TriaxialDualSpectrumServiceNode::getConnectionStatusCallback, this);
    }

    void imageTimerCallback(const ros::TimerEvent& event)
    {
        if (!publish_image_ || !enable_rtsp_)
            return;

        cv::Mat frame;
        if (sdk_->GetCurrentFrame(frame))
        {
            try
            {
                ros::Time timestamp = ros::Time::now();

                // Publish raw image
                sensor_msgs::ImagePtr msg =
                    cv_bridge::CvImage(std_msgs::Header(), "bgr8", frame).toImageMsg();
                msg->header.stamp = timestamp;
                msg->header.frame_id = frame_id_;
                image_pub_.publish(msg);

                // Publish compressed image
                sensor_msgs::CompressedImage compressed_msg;
                compressed_msg.header.stamp = timestamp;
                compressed_msg.header.frame_id = frame_id_;
                compressed_msg.format = "jpeg";

                std::vector<int> params = { cv::IMWRITE_JPEG_QUALITY, 80 };
                std::vector<uchar> buf;
                cv::imencode(".jpg", frame, buf, params);
                compressed_msg.data = buf;

                compressed_pub_.publish(compressed_msg);
            }
            catch (cv_bridge::Exception& e)
            {
                ROS_WARN_THROTTLE(5.0, "CvBridge error for raw image: %s", e.what());
            }
            catch (std::exception& e)
            {
                ROS_WARN_THROTTLE(5.0, "Error publishing image: %s", e.what());
            }
        }
    }

    // Gimbal control callbacks
    bool rotateGimbalCallback(photo_function::RotateGimbal::Request& req,
                              photo_function::RotateGimbal::Response& res)
    {
        // Convert speed to TCP protocol format (±100 range)
        int yaw_speed = static_cast<int>(req.yaw_speed * 2.8);
        int pitch_speed = static_cast<int>(req.pitch_speed * 2.8);

        yaw_speed = std::max(-100, std::min(100, yaw_speed));
        pitch_speed = std::max(-100, std::min(100, pitch_speed));

        bool yaw_result = sdk_->ControlGimbalYaw(yaw_speed);
        bool pitch_result = sdk_->ControlGimbalPitch(pitch_speed);

        res.success = yaw_result && pitch_result;
        return true;
    }

    bool centerGimbalCallback(photo_function::CenterGimbal::Request& req,
                              photo_function::CenterGimbal::Response& res)
    {
        res.success = sdk_->SetGimbalAngle(0, 0, 0);
        return true;
    }

    bool getAttitudeCallback(photo_function::GetAttitude::Request& req,
                             photo_function::GetAttitude::Response& res)
    {
        auto angle_data = sdk_->GetGimbalAngle();
        if (!angle_data.empty())
        {
            res.success = true;
            res.yaw = angle_data["yaw"];
            res.pitch = angle_data["pitch"];
            res.roll = angle_data["roll"];
            res.yaw_velocity = 0.0;  // TCP protocol doesn't provide velocity
            res.pitch_velocity = 0.0;
            res.roll_velocity = 0.0;
        }
        else
        {
            res.success = false;
            res.yaw = 0.0;
            res.pitch = 0.0;
            res.roll = 0.0;
            res.yaw_velocity = 0.0;
            res.pitch_velocity = 0.0;
            res.roll_velocity = 0.0;
        }
        return true;
    }

    bool setAngleCallback(photo_function::SetAngle::Request& req,
                          photo_function::SetAngle::Response& res)
    {
        // Convert angle to TCP protocol format (0.1 degree units)
        int yaw_angle = static_cast<int>(req.yaw_angle * 10);
        int pitch_angle = static_cast<int>(req.pitch_angle * 10);

        res.success = sdk_->SetGimbalAngle(pitch_angle, 0, yaw_angle);  // roll = 0
        return true;
    }

    bool singleAxisControlCallback(photo_function::SingleAxisControl::Request& req,
                                   photo_function::SingleAxisControl::Response& res)
    {
        // Convert angle to speed based on axis type
        int speed = static_cast<int>(req.angle * 2.8);
        speed = std::max(-100, std::min(100, speed));

        bool result = false;
        if (req.axis == 0)
        {  // Yaw axis
            result = sdk_->ControlGimbalYaw(speed);
        }
        else if (req.axis == 1)
        {  // Pitch axis
            result = sdk_->ControlGimbalPitch(speed);
        }
        else if (req.axis == 2)
        {  // Roll axis
            result = sdk_->ControlGimbalRoll(speed);
        }

        res.success = result;
        return true;
    }

    bool manualZoomCallback(photo_function::ManualZoom::Request& req,
                            photo_function::ManualZoom::Response& res)
    {
        bool result = false;
        if (req.direction > 0)
        {
            result = sdk_->ZoomIn();
        }
        else if (req.direction < 0)
        {
            result = sdk_->ZoomOut();
        }
        else
        {
            result = sdk_->ZoomStop();
        }

        res.success = result;
        return true;
    }

    bool takePhotoCallback(photo_function::TakePhoto::Request& req,
                           photo_function::TakePhoto::Response& res)
    {
        int success_count = 0;

        // Send photo command to device
        if (sdk_->TakePhoto())
        {
            ROS_INFO("Photo command sent to device successfully");
            success_count++;
        }
        else
        {
            ROS_WARN("Photo command to device failed");
        }

        // If RTSP enabled, also take photo from stream and save locally
        if (enable_rtsp_)
        {
            std::string result = sdk_->TakePhotoFromStream();
            if (!result.empty())
            {
                ROS_INFO("Photo taken from RTSP stream successfully: %s", result.c_str());
                success_count++;
            }
            else
            {
                ROS_WARN("Failed to take photo from RTSP stream");
            }
        }

        res.success = (success_count > 0);
        return true;
    }

    bool startRecordingCallback(photo_function::StartRecording::Request& req,
                                photo_function::StartRecording::Response& res)
    {
        int success_count = 0;

        // Send recording command to device
        if (sdk_->StartRecording())
        {
            ROS_INFO("Recording command sent to device successfully");
            success_count++;
        }
        else
        {
            ROS_WARN("Recording command to device failed");
        }

        // If RTSP enabled, also start local recording
        if (enable_rtsp_)
        {
            std::string result = sdk_->StartLocalRecording();
            if (!result.empty())
            {
                ROS_INFO("Local recording started successfully: %s", result.c_str());
                success_count++;
            }
            else
            {
                ROS_WARN("Failed to start local recording");
            }
        }

        res.success = (success_count > 0);
        return true;
    }

    bool stopRecordingCallback(photo_function::StopRecording::Request& req,
                               photo_function::StopRecording::Response& res)
    {
        int success_count = 0;

        // Send stop recording command to device
        if (sdk_->StopRecording())
        {
            ROS_INFO("Stop recording command sent to device successfully");
            success_count++;
        }
        else
        {
            ROS_WARN("Stop recording command to device failed");
        }

        // If RTSP enabled, also stop local recording
        if (enable_rtsp_)
        {
            // Add small delay to ensure recording thread has time to process
            ros::Duration(0.5).sleep();
            if (sdk_->StopLocalRecording())
            {
                ROS_INFO("Local recording stopped successfully");
                success_count++;
            }
            else
            {
                ROS_WARN("Failed to stop local recording or no recording in progress");
            }
        }

        res.success = (success_count > 0);
        return true;
    }

    bool setUtcTimeCallback(photo_function::SetUtcTime::Request& req,
                            photo_function::SetUtcTime::Response& res)
    {
        // Convert timestamp to year, month, day, hour, minute, second
        time_t timestamp = (req.timestamp != 0) ? req.timestamp : time(nullptr);
        struct tm* dt = localtime(&timestamp);

        res.success = sdk_->SyncDatetime(dt->tm_year + 1900, dt->tm_mon + 1, dt->tm_mday,
                                         dt->tm_hour, dt->tm_min, dt->tm_sec);
        return true;
    }

    bool getConnectionStatusCallback(photo_function::GetConnectionStatus::Request& req,
                                     photo_function::GetConnectionStatus::Response& res)
    {
        res.success = true;
        res.is_connected = sdk_->GetConnectionStatus();
        return true;
    }

    void photoModeCallback(const std_msgs::Int8::ConstPtr& msg)
    {
        if (msg->data == 1)
        {  // Execute photo
            int success_count = 0;

            // Send photo command to device
            if (sdk_->TakePhoto())
            {
                ROS_INFO("Photo command sent to device via topic successfully");
                success_count++;
            }
            else
            {
                ROS_WARN("Photo command to device via topic failed");
            }

            // If RTSP enabled, also take photo from stream
            if (enable_rtsp_)
            {
                std::string result = sdk_->TakePhotoFromStream();
                if (!result.empty())
                {
                    ROS_INFO("Photo taken from RTSP stream via topic successfully: %s",
                             result.c_str());
                    success_count++;
                }
                else
                {
                    ROS_WARN("Failed to take photo from RTSP stream via topic");
                }
            }

            // Publish state
            publishPhotoState(success_count > 0 ? 1 : 0);
        }
    }

    void publishPhotoState(int state)
    {
        std_msgs::Int8 state_msg;
        state_msg.data = state;
        photo_state_pub_.publish(state_msg);
    }

    ros::NodeHandle nh_;

    // Parameters
    std::string camera_ip_;
    int camera_port_;
    bool enable_rtsp_;
    std::string save_path_;
    bool publish_image_;
    std::string image_topic_;
    std::string frame_id_;
    double publish_rate_;

    // SDK
    std::unique_ptr<photo_function::TriaxialDualSpectrumSDK> sdk_;

    // Publishers and subscribers
    ros::Publisher image_pub_;
    ros::Publisher compressed_pub_;
    ros::Publisher photo_state_pub_;
    ros::Subscriber photo_mode_sub_;
    ros::Timer image_timer_;

    // Service servers
    ros::ServiceServer rotate_gimbal_srv_;
    ros::ServiceServer center_gimbal_srv_;
    ros::ServiceServer get_attitude_srv_;
    ros::ServiceServer set_angle_srv_;
    ros::ServiceServer single_axis_control_srv_;
    ros::ServiceServer manual_zoom_srv_;
    ros::ServiceServer take_photo_srv_;
    ros::ServiceServer start_recording_srv_;
    ros::ServiceServer stop_recording_srv_;
    ros::ServiceServer set_utc_time_srv_;
    ros::ServiceServer get_connection_status_srv_;
};

int main(int argc, char** argv)
{
    ros::init(argc, argv, "triaxial_dual_spectrum_service_node");

    try
    {
        TriaxialDualSpectrumServiceNode node;
        ros::spin();
    }
    catch (std::exception& e)
    {
        ROS_ERROR("Exception in Triaxial Dual Spectrum Service Node: %s", e.what());
        return 1;
    }

    return 0;
}
