#include <ros/ros.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/CompressedImage.h>
#include <std_msgs/Int8.h>
#include <cv_bridge/cv_bridge.h>

#include "photo_function/a8_mini_sdk.h"
#include "photo_function/GetFirmwareVersion.h"
#include "photo_function/GetHardwareId.h"
#include "photo_function/GetWorkMode.h"
#include "photo_function/GetGimbalConfig.h"
#include "photo_function/GetVideoEncodingParams.h"
#include "photo_function/RotateGimbal.h"
#include "photo_function/CenterGimbal.h"
#include "photo_function/GetAttitude.h"
#include "photo_function/SetAngle.h"
#include "photo_function/SingleAxisControl.h"
#include "photo_function/AutoFocus.h"
#include "photo_function/ManualZoom.h"
#include "photo_function/GetMaxZoom.h"
#include "photo_function/GetCurrentZoom.h"
#include "photo_function/TakePhoto.h"
#include "photo_function/StartRecording.h"
#include "photo_function/StopRecording.h"
#include "photo_function/SetUtcTime.h"
#include "photo_function/FormatSdCard.h"
#include "photo_function/Reboot.h"
#include "photo_function/GetConnectionStatus.h"

class A8MiniServiceNode
{
public:
    A8MiniServiceNode() : nh_("~")
    {
        // Get camera parameters
        nh_.param("camera_ip", camera_ip_, std::string("192.168.144.25"));
        nh_.param("enable_rtsp", enable_rtsp_, false);
        nh_.param("save_path", save_path_, std::string("/tmp/camera_data"));
        nh_.param("publish_image", publish_image_, false);
        nh_.param("image_topic", image_topic_, std::string("/camera_data"));
        nh_.param("frame_id", frame_id_, std::string("a8_mini_cam"));
        nh_.param("publish_rate", publish_rate_, 30.0);

        ROS_INFO("A8 Mini Camera parameters:");
        ROS_INFO("  - Camera IP: %s", camera_ip_.c_str());
        ROS_INFO("  - Enable RTSP: %s", enable_rtsp_ ? "true" : "false");
        ROS_INFO("  - Save path: %s", save_path_.c_str());
        ROS_INFO("  - Publish image: %s", publish_image_ ? "true" : "false");
        if (enable_rtsp_)
        {
            ROS_INFO("  - Image topic: %s", image_topic_.c_str());
            ROS_INFO("  - Frame ID: %s", frame_id_.c_str());
            ROS_INFO("  - Publish rate: %.1f Hz", publish_rate_);
        }

        // Initialize SDK
        sdk_ =
            std::make_unique<photo_function::SiyiA8MiniSdk>(camera_ip_, save_path_, enable_rtsp_);

        // Initialize image publishers
        if (publish_image_ && enable_rtsp_)
        {
            image_pub_ = nh_.advertise<sensor_msgs::Image>(image_topic_, 1);
            compressed_pub_ =
                nh_.advertise<sensor_msgs::CompressedImage>(image_topic_ + "/compressed", 1);
            image_timer_ = nh_.createTimer(ros::Duration(1.0 / publish_rate_),
                                           &A8MiniServiceNode::imageTimerCallback, this);
        }

        // Initialize all services
        initializeServices();

        // Initialize photo topics
        photo_mode_sub_ =
            nh_.subscribe("/photo_mode", 1, &A8MiniServiceNode::photoModeCallback, this);
        photo_state_pub_ = nh_.advertise<std_msgs::Int8>("/photo_state", 1);

        ROS_INFO("A8 Mini Service Node initialized");
    }

    ~A8MiniServiceNode()
    {
        if (sdk_)
        {
            sdk_->Close();
        }
    }

private:
    void initializeServices()
    {
        // Device information services
        get_firmware_version_srv_ = nh_.advertiseService(
            "/camera/get_firmware_version", &A8MiniServiceNode::getFirmwareVersionCallback, this);
        get_hardware_id_srv_ = nh_.advertiseService(
            "/camera/get_hardware_id", &A8MiniServiceNode::getHardwareIdCallback, this);
        get_work_mode_srv_ = nh_.advertiseService("/camera/get_work_mode",
                                                  &A8MiniServiceNode::getWorkModeCallback, this);
        get_gimbal_config_srv_ = nh_.advertiseService(
            "/camera/get_gimbal_config", &A8MiniServiceNode::getGimbalConfigCallback, this);
        get_video_encoding_params_srv_ =
            nh_.advertiseService("/camera/get_video_encoding_params",
                                 &A8MiniServiceNode::getVideoEncodingParamsCallback, this);

        // Gimbal control services
        rotate_gimbal_srv_ = nh_.advertiseService("/camera/rotate_gimbal",
                                                  &A8MiniServiceNode::rotateGimbalCallback, this);
        center_gimbal_srv_ = nh_.advertiseService("/camera/center_gimbal",
                                                  &A8MiniServiceNode::centerGimbalCallback, this);
        get_attitude_srv_ = nh_.advertiseService("/camera/get_attitude",
                                                 &A8MiniServiceNode::getAttitudeCallback, this);
        set_angle_srv_ =
            nh_.advertiseService("/camera/set_angle", &A8MiniServiceNode::setAngleCallback, this);
        single_axis_control_srv_ = nh_.advertiseService(
            "/camera/single_axis_control", &A8MiniServiceNode::singleAxisControlCallback, this);

        // Camera control services
        auto_focus_srv_ =
            nh_.advertiseService("/camera/auto_focus", &A8MiniServiceNode::autoFocusCallback, this);
        manual_zoom_srv_ = nh_.advertiseService("/camera/manual_zoom",
                                                &A8MiniServiceNode::manualZoomCallback, this);
        get_max_zoom_srv_ = nh_.advertiseService("/camera/get_max_zoom",
                                                 &A8MiniServiceNode::getMaxZoomCallback, this);
        get_current_zoom_srv_ = nh_.advertiseService(
            "/camera/get_current_zoom", &A8MiniServiceNode::getCurrentZoomCallback, this);
        take_photo_srv_ =
            nh_.advertiseService("/camera/take_photo", &A8MiniServiceNode::takePhotoCallback, this);
        start_recording_srv_ = nh_.advertiseService(
            "/camera/start_recording", &A8MiniServiceNode::startRecordingCallback, this);
        stop_recording_srv_ = nh_.advertiseService("/camera/stop_recording",
                                                   &A8MiniServiceNode::stopRecordingCallback, this);

        // System management services
        set_utc_time_srv_ = nh_.advertiseService("/camera/set_utc_time",
                                                 &A8MiniServiceNode::setUtcTimeCallback, this);
        format_sd_card_srv_ = nh_.advertiseService("/camera/format_sd_card",
                                                   &A8MiniServiceNode::formatSdCardCallback, this);
        reboot_srv_ =
            nh_.advertiseService("/camera/reboot", &A8MiniServiceNode::rebootCallback, this);
        get_connection_status_srv_ = nh_.advertiseService(
            "/camera/get_connection_status", &A8MiniServiceNode::getConnectionStatusCallback, this);
    }

    void imageTimerCallback(const ros::TimerEvent& event)
    {
        if (!publish_image_ || !enable_rtsp_)
            return;

        // Try to ensure connection before getting frame
        if (!sdk_->EnsureRtspConnection())
        {
            ROS_WARN_THROTTLE(10.0,
                              "A8 Mini RTSP connection not available, waiting for reconnection...");
            return;
        }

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
                ROS_WARN_THROTTLE(5.0, "A8 Mini CvBridge error: %s", e.what());
            }
            catch (std::exception& e)
            {
                ROS_WARN_THROTTLE(5.0, "A8 Mini error publishing image: %s", e.what());
            }
        }
        else
        {
            ROS_WARN_THROTTLE(5.0, "A8 Mini failed to get frame from RTSP stream");
        }
    }

    // Device information callbacks
    bool getFirmwareVersionCallback(photo_function::GetFirmwareVersion::Request& req,
                                    photo_function::GetFirmwareVersion::Response& res)
    {
        auto result = sdk_->GetFirmwareVersion();
        if (!result.empty())
        {
            res.success = true;
            res.camera_version = result["camera"];
            res.gimbal_version = result["gimbal"];
        }
        else
        {
            res.success = false;
            res.camera_version = "";
            res.gimbal_version = "";
        }
        return true;
    }

    bool getHardwareIdCallback(photo_function::GetHardwareId::Request& req,
                               photo_function::GetHardwareId::Response& res)
    {
        std::string result = sdk_->GetHardwareId();
        if (!result.empty())
        {
            res.success = true;
            res.hardware_id = result;
        }
        else
        {
            res.success = false;
            res.hardware_id = "";
        }
        return true;
    }

    bool getWorkModeCallback(photo_function::GetWorkMode::Request& req,
                             photo_function::GetWorkMode::Response& res)
    {
        int result = sdk_->GetWorkMode();
        if (result >= 0)
        {
            res.success = true;
            res.work_mode = result;
        }
        else
        {
            res.success = false;
            res.work_mode = 0;
        }
        return true;
    }

    bool getGimbalConfigCallback(photo_function::GetGimbalConfig::Request& req,
                                 photo_function::GetGimbalConfig::Response& res)
    {
        auto result = sdk_->GetGimbalConfig();
        if (!result.empty())
        {
            res.success = true;
            res.hdr_sta = result["hdr_sta"];
            res.record_sta = result["record_sta"];
            res.gimbal_motion_mode = result["gimbal_motion_mode"];
            res.gimbal_mounting_dir = result["gimbal_mounting_dir"];
        }
        else
        {
            res.success = false;
            res.hdr_sta = 0;
            res.record_sta = 0;
            res.gimbal_motion_mode = 0;
            res.gimbal_mounting_dir = 0;
        }
        return true;
    }

    bool getVideoEncodingParamsCallback(photo_function::GetVideoEncodingParams::Request& req,
                                        photo_function::GetVideoEncodingParams::Response& res)
    {
        auto result = sdk_->GetVideoEncodingParams(req.stream_type);
        if (!result.empty())
        {
            res.success = true;
            res.stream_type_resp = result["stream_type"];
            res.video_enc_type = result["video_enc_type"];
            res.resolution_l = result["resolution_L"];
            res.resolution_h = result["resolution_H"];
            res.video_bitrate = result["video_bitrate"];
            res.video_frame_rate = result["video_frame_rate"];
        }
        else
        {
            res.success = false;
        }
        return true;
    }

    // Gimbal control callbacks
    bool rotateGimbalCallback(photo_function::RotateGimbal::Request& req,
                              photo_function::RotateGimbal::Response& res)
    {
        res.success = sdk_->RotateGimbal(req.yaw_speed, req.pitch_speed);
        return true;
    }

    bool centerGimbalCallback(photo_function::CenterGimbal::Request& req,
                              photo_function::CenterGimbal::Response& res)
    {
        res.success = sdk_->CenterGimbal();
        return true;
    }

    bool getAttitudeCallback(photo_function::GetAttitude::Request& req,
                             photo_function::GetAttitude::Response& res)
    {
        auto result = sdk_->GetAttitude();
        if (!result.empty())
        {
            res.success = true;
            res.yaw = result["yaw"];
            res.pitch = result["pitch"];
            res.roll = result["roll"];
            res.yaw_velocity = result["yaw_velocity"];
            res.pitch_velocity = result["pitch_velocity"];
            res.roll_velocity = result["roll_velocity"];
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
        res.success = sdk_->SetAngle(req.yaw_angle, req.pitch_angle);
        return true;
    }

    bool singleAxisControlCallback(photo_function::SingleAxisControl::Request& req,
                                   photo_function::SingleAxisControl::Response& res)
    {
        res.success = sdk_->SingleAxisControl(req.axis, req.angle);
        return true;
    }

    // Camera control callbacks
    bool autoFocusCallback(photo_function::AutoFocus::Request& req,
                           photo_function::AutoFocus::Response& res)
    {
        res.success = sdk_->AutoFocus(req.x, req.y);
        return true;
    }

    bool manualZoomCallback(photo_function::ManualZoom::Request& req,
                            photo_function::ManualZoom::Response& res)
    {
        res.success = sdk_->ManualZoom(req.direction);
        return true;
    }

    bool getMaxZoomCallback(photo_function::GetMaxZoom::Request& req,
                            photo_function::GetMaxZoom::Response& res)
    {
        float result = sdk_->GetMaxZoom();
        if (result > 0.0f)
        {
            res.success = true;
            res.max_zoom = result;
        }
        else
        {
            res.success = false;
            res.max_zoom = 0.0f;
        }
        return true;
    }

    bool getCurrentZoomCallback(photo_function::GetCurrentZoom::Request& req,
                                photo_function::GetCurrentZoom::Response& res)
    {
        float result = sdk_->GetCurrentZoom();
        if (result > 0.0f)
        {
            res.success = true;
            res.current_zoom = result;
        }
        else
        {
            res.success = false;
            res.current_zoom = 0.0f;
        }
        return true;
    }

    bool takePhotoCallback(photo_function::TakePhoto::Request& req,
                           photo_function::TakePhoto::Response& res)
    {
        int success_count = 0;

        // Always send photo command to device (save to SD card)
        if (sdk_->TakePhoto())
        {
            ROS_INFO("A8 Mini photo command sent to device (saved to SD card)");
            success_count++;
        }
        else
        {
            ROS_WARN("A8 Mini photo command failed");
        }

        // If RTSP enabled, also take photo from stream and save locally
        if (enable_rtsp_)
        {
            std::string result = sdk_->TakePhotoFromStream();
            if (!result.empty())
            {
                ROS_INFO("A8 Mini photo taken from RTSP stream (saved locally): %s",
                         result.c_str());
                success_count++;
            }
            else
            {
                ROS_WARN("A8 Mini failed to take photo from RTSP stream");
            }
        }

        res.success = (success_count > 0);
        return true;
    }

    bool startRecordingCallback(photo_function::StartRecording::Request& req,
                                photo_function::StartRecording::Response& res)
    {
        int success_count = 0;

        // Always send recording command to device (save to SD card)
        if (sdk_->StartRecording())
        {
            ROS_INFO("A8 Mini recording command sent to device (saved to SD card)");
            success_count++;
        }
        else
        {
            ROS_WARN("A8 Mini recording command failed");
        }

        // If RTSP enabled, also start local recording
        if (enable_rtsp_)
        {
            std::string result = sdk_->StartLocalRecording();
            if (!result.empty())
            {
                ROS_INFO("A8 Mini local recording started (saved locally): %s", result.c_str());
                success_count++;
            }
            else
            {
                ROS_WARN("A8 Mini failed to start local recording");
            }
        }

        res.success = (success_count > 0);
        return true;
    }

    bool stopRecordingCallback(photo_function::StopRecording::Request& req,
                               photo_function::StopRecording::Response& res)
    {
        int success_count = 0;

        // Always send stop recording command to device
        if (sdk_->StopRecording())
        {
            ROS_INFO("A8 Mini stop recording command sent to device");
            success_count++;
        }
        else
        {
            ROS_WARN("A8 Mini stop recording command failed");
        }

        // If RTSP enabled, also stop local recording
        if (enable_rtsp_)
        {
            if (sdk_->StopLocalRecording())
            {
                ROS_INFO("A8 Mini local recording stopped");
                success_count++;
            }
            else
            {
                ROS_WARN("A8 Mini failed to stop local recording or no recording in progress");
            }
        }

        res.success = (success_count > 0);
        return true;
    }

    // System management callbacks
    bool setUtcTimeCallback(photo_function::SetUtcTime::Request& req,
                            photo_function::SetUtcTime::Response& res)
    {
        res.success = sdk_->SetUtcTime(req.timestamp != 0 ? req.timestamp : 0);
        return true;
    }

    bool formatSdCardCallback(photo_function::FormatSdCard::Request& req,
                              photo_function::FormatSdCard::Response& res)
    {
        res.success = sdk_->FormatSdCard();
        return true;
    }

    bool rebootCallback(photo_function::Reboot::Request& req, photo_function::Reboot::Response& res)
    {
        res.success = sdk_->Reboot(req.reboot_camera, req.reboot_gimbal);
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

            // Always send photo command to device
            if (sdk_->TakePhoto())
            {
                ROS_INFO("A8 Mini photo command sent via topic to device (saved to SD card)");
                success_count++;
            }
            else
            {
                ROS_WARN("A8 Mini photo command failed via topic");
            }

            // If RTSP enabled, also take photo from stream
            if (enable_rtsp_)
            {
                std::string result = sdk_->TakePhotoFromStream();
                if (!result.empty())
                {
                    ROS_INFO("A8 Mini photo taken via topic from RTSP (saved locally): %s",
                             result.c_str());
                    success_count++;
                }
                else
                {
                    ROS_WARN("A8 Mini photo failed via topic - RTSP stream issue");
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
    bool enable_rtsp_;
    std::string save_path_;
    bool publish_image_;
    std::string image_topic_;
    std::string frame_id_;
    double publish_rate_;

    // SDK
    std::unique_ptr<photo_function::SiyiA8MiniSdk> sdk_;

    // Publishers and subscribers
    ros::Publisher image_pub_;
    ros::Publisher compressed_pub_;
    ros::Publisher photo_state_pub_;
    ros::Subscriber photo_mode_sub_;
    ros::Timer image_timer_;

    // Service servers
    ros::ServiceServer get_firmware_version_srv_;
    ros::ServiceServer get_hardware_id_srv_;
    ros::ServiceServer get_work_mode_srv_;
    ros::ServiceServer get_gimbal_config_srv_;
    ros::ServiceServer get_video_encoding_params_srv_;
    ros::ServiceServer rotate_gimbal_srv_;
    ros::ServiceServer center_gimbal_srv_;
    ros::ServiceServer get_attitude_srv_;
    ros::ServiceServer set_angle_srv_;
    ros::ServiceServer single_axis_control_srv_;
    ros::ServiceServer auto_focus_srv_;
    ros::ServiceServer manual_zoom_srv_;
    ros::ServiceServer get_max_zoom_srv_;
    ros::ServiceServer get_current_zoom_srv_;
    ros::ServiceServer take_photo_srv_;
    ros::ServiceServer start_recording_srv_;
    ros::ServiceServer stop_recording_srv_;
    ros::ServiceServer set_utc_time_srv_;
    ros::ServiceServer format_sd_card_srv_;
    ros::ServiceServer reboot_srv_;
    ros::ServiceServer get_connection_status_srv_;
};

int main(int argc, char** argv)
{
    ros::init(argc, argv, "a8_mini_service_node");

    try
    {
        A8MiniServiceNode node;
        ros::spin();
    }
    catch (std::exception& e)
    {
        ROS_ERROR("Exception in A8 Mini Service Node: %s", e.what());
        return 1;
    }

    return 0;
}
