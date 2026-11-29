#include <ros/ros.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/CompressedImage.h>
#include <std_msgs/Int8.h>
#include <cv_bridge/cv_bridge.h>

#include "photo_function/usb_camera_sdk.h"
#include "photo_function/TakePhoto.h"
#include "photo_function/StartRecording.h"
#include "photo_function/StopRecording.h"

class USBCameraServiceNode
{
public:
    USBCameraServiceNode() : nh_("~")
    {
        // Get camera parameters
        nh_.param("camera_index", camera_index_, 0);
        nh_.param("image_width", image_width_, 1920);
        nh_.param("image_height", image_height_, 1080);
        nh_.param("fps", fps_, 30);
        nh_.param("save_path", save_path_, std::string("/tmp/camera_data"));

        // Image publishing parameters
        nh_.param("publish_image", publish_image_, true);
        nh_.param("image_topic", image_topic_, std::string("/usb_cam/image_raw"));
        nh_.param("frame_id", frame_id_, std::string("usb_cam"));
        nh_.param("publish_rate", publish_rate_, 10.0);

        ROS_INFO("USB Camera parameters:");
        ROS_INFO("  - Camera index: %d", camera_index_);
        ROS_INFO("  - Resolution: %dx%d", image_width_, image_height_);
        ROS_INFO("  - FPS: %d", fps_);
        ROS_INFO("  - Save path: %s", save_path_.c_str());
        ROS_INFO("  - Publish image: %s", publish_image_ ? "true" : "false");
        if (publish_image_)
        {
            ROS_INFO("  - Image topic: %s", image_topic_.c_str());
            ROS_INFO("  - Frame ID: %s", frame_id_.c_str());
            ROS_INFO("  - Publish rate: %.1f Hz", publish_rate_);
        }

        // Initialize SDK
        sdk_ = std::make_unique<photo_function::USBCameraSDK>(camera_index_, image_width_,
                                                              image_height_, fps_, save_path_);

        // Initialize image publishers
        if (publish_image_)
        {
            image_pub_ = nh_.advertise<sensor_msgs::Image>(image_topic_, 1);
            compressed_pub_ =
                nh_.advertise<sensor_msgs::CompressedImage>(image_topic_ + "/compressed", 1);
            image_timer_ = nh_.createTimer(ros::Duration(1.0 / publish_rate_),
                                           &USBCameraServiceNode::imageTimerCallback, this);
        }

        // Initialize services
        take_photo_srv_ = nh_.advertiseService("/camera/take_photo",
                                               &USBCameraServiceNode::takePhotoCallback, this);
        start_recording_srv_ = nh_.advertiseService(
            "/camera/start_recording", &USBCameraServiceNode::startRecordingCallback, this);
        stop_recording_srv_ = nh_.advertiseService(
            "/camera/stop_recording", &USBCameraServiceNode::stopRecordingCallback, this);

        // Initialize photo topics
        photo_mode_sub_ =
            nh_.subscribe("/photo_mode", 1, &USBCameraServiceNode::photoModeCallback, this);
        photo_state_pub_ = nh_.advertise<std_msgs::Int8>("/photo_state", 1);

        // Check camera connection status
        if (sdk_->GetConnectionStatus())
        {
            ROS_INFO("USB Camera Service Node initialized - Camera connected");
        }
        else
        {
            ROS_WARN("USB Camera Service Node initialized - Camera not connected (will try to "
                     "connect on demand)");
        }
    }

    ~USBCameraServiceNode()
    {
        if (sdk_)
        {
            sdk_->Close();
        }
    }

private:
    void imageTimerCallback(const ros::TimerEvent& event)
    {
        if (!publish_image_)
            return;

        cv::Mat frame;
        if (sdk_->GetCurrentFrame(frame))
        {
            try
            {
                // Publish raw image
                sensor_msgs::ImagePtr msg =
                    cv_bridge::CvImage(std_msgs::Header(), "bgr8", frame).toImageMsg();
                msg->header.stamp = ros::Time::now();
                msg->header.frame_id = frame_id_;
                image_pub_.publish(msg);

                // Publish compressed image
                sensor_msgs::CompressedImage compressed_msg;
                compressed_msg.header.stamp = msg->header.stamp;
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
                ROS_WARN_THROTTLE(5.0, "CvBridge error: %s", e.what());
            }
            catch (std::exception& e)
            {
                ROS_WARN_THROTTLE(5.0, "Error publishing image: %s", e.what());
            }
        }
    }

    bool takePhotoCallback(photo_function::TakePhoto::Request& req,
                           photo_function::TakePhoto::Response& res)
    {
        std::string result = sdk_->TakePhoto();
        if (!result.empty())
        {
            ROS_INFO("Photo taken successfully: %s", result.c_str());
            res.success = true;
        }
        else
        {
            ROS_ERROR("Failed to take photo - camera may not be connected or accessible");
            res.success = false;
        }
        return true;
    }

    bool startRecordingCallback(photo_function::StartRecording::Request& req,
                                photo_function::StartRecording::Response& res)
    {
        std::string result = sdk_->StartRecording();
        if (!result.empty())
        {
            ROS_INFO("Recording started successfully: %s", result.c_str());
            res.success = true;
        }
        else
        {
            ROS_ERROR("Failed to start recording - camera may not be connected or accessible");
            res.success = false;
        }
        return true;
    }

    bool stopRecordingCallback(photo_function::StopRecording::Request& req,
                               photo_function::StopRecording::Response& res)
    {
        if (sdk_->StopRecording())
        {
            ROS_INFO("Recording stopped successfully");
            res.success = true;
        }
        else
        {
            ROS_WARN("Failed to stop recording or no recording in progress");
            res.success = false;
        }
        return true;
    }

    void photoModeCallback(const std_msgs::Int8::ConstPtr& msg)
    {
        if (msg->data == 1)
        {  // Execute photo
            std::string result = sdk_->TakePhoto();
            if (!result.empty())
            {
                ROS_INFO("Photo taken via topic: %s", result.c_str());
                publishPhotoState(1);  // Photo completed
            }
            else
            {
                ROS_WARN("Photo failed via topic - camera may not be connected or accessible");
                publishPhotoState(0);  // Photo failed
            }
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
    int camera_index_;
    int image_width_;
    int image_height_;
    int fps_;
    std::string save_path_;
    bool publish_image_;
    std::string image_topic_;
    std::string frame_id_;
    double publish_rate_;

    // SDK
    std::unique_ptr<photo_function::USBCameraSDK> sdk_;

    // Publishers and subscribers
    ros::Publisher image_pub_;
    ros::Publisher compressed_pub_;
    ros::Publisher photo_state_pub_;
    ros::Subscriber photo_mode_sub_;
    ros::Timer image_timer_;

    // Service servers
    ros::ServiceServer take_photo_srv_;
    ros::ServiceServer start_recording_srv_;
    ros::ServiceServer stop_recording_srv_;
};

int main(int argc, char** argv)
{
    ros::init(argc, argv, "usb_camera_service_node");

    try
    {
        USBCameraServiceNode node;
        ros::spin();
    }
    catch (std::exception& e)
    {
        ROS_ERROR("Exception in USB Camera Service Node: %s", e.what());
        return 1;
    }

    return 0;
}
