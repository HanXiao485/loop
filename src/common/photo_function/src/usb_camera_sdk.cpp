#include "photo_function/usb_camera_sdk.h"
#include <sys/stat.h>
#include <sys/types.h>
#include <iostream>
#include <chrono>
#include <iomanip>
#include <sstream>

namespace photo_function
{
USBCameraSDK::USBCameraSDK(int camera_index,
                           int image_width,
                           int image_height,
                           int fps,
                           const std::string& save_path)
    : camera_index_(camera_index)
    , image_width_(image_width)
    , image_height_(image_height)
    , fps_(fps)
    , save_path_(save_path)
    , is_connected_(false)
    , is_recording_(false)
{
    EnsureSavePath();
    Connect();
}

USBCameraSDK::~USBCameraSDK()
{
    Close();
}

bool USBCameraSDK::EnsureSavePath()
{
    struct stat info;
    if (stat(save_path_.c_str(), &info) != 0)
    {
        // Directory doesn't exist, create it
        std::string command = "mkdir -p " + save_path_;
        if (system(command.c_str()) == 0)
        {
            return true;
        }
        else
        {
            std::cerr << "Failed to create save directory: " << save_path_ << std::endl;
            return false;
        }
    }
    return true;
}

bool USBCameraSDK::Connect()
{
    std::lock_guard<std::mutex> lock(camera_mutex_);

    // Release existing camera
    if (camera_.isOpened())
    {
        camera_.release();
    }

    // Try to open with V4L2 backend for better Linux compatibility
    camera_.open(camera_index_, cv::CAP_V4L2);

    if (!camera_.isOpened())
    {
        std::cerr << "Unable to open camera" << std::endl;
        is_connected_ = false;
        return false;
    }

    // Set MJPEG format first for better 1080p@30fps support
    camera_.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'));
    camera_.set(cv::CAP_PROP_FRAME_WIDTH, image_width_);
    camera_.set(cv::CAP_PROP_FRAME_HEIGHT, image_height_);
    camera_.set(cv::CAP_PROP_FPS, fps_);

    // Verify settings
    int actual_width = static_cast<int>(camera_.get(cv::CAP_PROP_FRAME_WIDTH));
    int actual_height = static_cast<int>(camera_.get(cv::CAP_PROP_FRAME_HEIGHT));
    double actual_fps = camera_.get(cv::CAP_PROP_FPS);

    std::cout << "USB Camera connected:" << std::endl;
    std::cout << "  - Device index: " << camera_index_ << std::endl;
    std::cout << "  - Resolution: " << actual_width << "x" << actual_height << std::endl;
    std::cout << "  - FPS: " << actual_fps << std::endl;
    std::cout << "  - Save path: " << save_path_ << std::endl;

    is_connected_ = true;
    return true;
}

bool USBCameraSDK::GetConnectionStatus()
{
    if (!is_connected_ || !camera_.isOpened())
    {
        return false;
    }
    return true;
}

bool USBCameraSDK::EnsureConnection()
{
    if (GetConnectionStatus())
    {
        return true;
    }

    std::cout << "Camera not connected, attempting to reconnect..." << std::endl;
    return Connect();
}

bool USBCameraSDK::GetCurrentFrame(cv::Mat& frame)
{
    if (!EnsureConnection())
    {
        return false;
    }

    std::lock_guard<std::mutex> lock(camera_mutex_);

    if (!camera_.read(frame))
    {
        // Try to reconnect
        is_connected_ = false;
        camera_mutex_.unlock();
        if (EnsureConnection())
        {
            camera_mutex_.lock();
            if (!camera_.read(frame))
            {
                return false;
            }
        }
        else
        {
            return false;
        }
    }

    return !frame.empty();
}

std::string USBCameraSDK::TakePhoto()
{
    if (!EnsureConnection())
    {
        std::cerr << "Camera connection failed, cannot take photo" << std::endl;
        return "";
    }

    cv::Mat frame;
    {
        std::lock_guard<std::mutex> lock(camera_mutex_);
        if (!camera_.read(frame))
        {
            std::cerr << "Failed to capture frame, trying to reconnect..." << std::endl;
            is_connected_ = false;
            camera_mutex_.unlock();
            if (EnsureConnection())
            {
                camera_mutex_.lock();
                if (!camera_.read(frame))
                {
                    std::cerr << "Still cannot capture frame after reconnection" << std::endl;
                    return "";
                }
            }
            else
            {
                std::cerr << "Reconnection failed" << std::endl;
                return "";
            }
        }
    }

    // Generate filename with timestamp
    auto now = std::chrono::system_clock::now();
    auto in_time_t = std::chrono::system_clock::to_time_t(now);
    std::stringstream ss;
    ss << save_path_ << "/photo_" << std::put_time(std::localtime(&in_time_t), "%Y%m%d_%H%M%S")
       << ".jpg";
    std::string filepath = ss.str();

    if (cv::imwrite(filepath, frame))
    {
        std::cout << "Photo taken successfully: " << filepath << std::endl;
        return filepath;
    }
    else
    {
        std::cerr << "Failed to save photo" << std::endl;
        return "";
    }
}

std::string USBCameraSDK::StartRecording()
{
    std::lock_guard<std::mutex> lock(recording_mutex_);

    if (is_recording_)
    {
        std::cerr << "Recording already in progress" << std::endl;
        return "";
    }

    if (!EnsureConnection())
    {
        std::cerr << "Camera connection failed, cannot start recording" << std::endl;
        return "";
    }

    // Generate filename with timestamp
    auto now = std::chrono::system_clock::now();
    auto in_time_t = std::chrono::system_clock::to_time_t(now);
    std::stringstream ss;
    ss << save_path_ << "/video_" << std::put_time(std::localtime(&in_time_t), "%Y%m%d_%H%M%S")
       << ".mp4";
    current_video_path_ = ss.str();

    // Initialize video writer
    int fourcc = cv::VideoWriter::fourcc('m', 'p', '4', 'v');
    video_writer_.open(current_video_path_, fourcc, fps_, cv::Size(image_width_, image_height_));

    if (!video_writer_.isOpened())
    {
        std::cerr << "Failed to initialize video writer" << std::endl;
        return "";
    }

    // Start recording thread
    is_recording_ = true;
    recording_thread_ = std::thread(&USBCameraSDK::RecordingLoop, this);

    std::cout << "Recording started: " << current_video_path_ << std::endl;
    return current_video_path_;
}

bool USBCameraSDK::StopRecording()
{
    std::lock_guard<std::mutex> lock(recording_mutex_);

    if (!is_recording_)
    {
        std::cerr << "No recording in progress" << std::endl;
        return false;
    }

    // Stop recording
    is_recording_ = false;

    // Wait for recording thread to finish
    if (recording_thread_.joinable())
    {
        recording_thread_.join();
    }

    // Release video writer
    if (video_writer_.isOpened())
    {
        video_writer_.release();
    }

    std::cout << "Recording stopped" << std::endl;
    return true;
}

void USBCameraSDK::RecordingLoop()
{
    int frame_count = 0;
    int reconnect_attempts = 0;
    const int max_reconnect_attempts = 3;

    while (is_recording_)
    {
        cv::Mat frame;
        {
            std::lock_guard<std::mutex> lock(camera_mutex_);
            if (camera_.read(frame) && video_writer_.isOpened())
            {
                video_writer_.write(frame);
                frame_count++;
                reconnect_attempts = 0;
            }
            else
            {
                std::cerr << "Failed to capture frame during recording" << std::endl;
                if (reconnect_attempts < max_reconnect_attempts)
                {
                    std::cout << "Attempting to reconnect camera (" << (reconnect_attempts + 1)
                              << "/" << max_reconnect_attempts << ")" << std::endl;
                    is_connected_ = false;
                    camera_mutex_.unlock();
                    if (Connect())
                    {
                        std::cout << "Camera reconnected successfully during recording"
                                  << std::endl;
                        reconnect_attempts++;
                        continue;
                    }
                    else
                    {
                        reconnect_attempts++;
                        std::this_thread::sleep_for(std::chrono::seconds(1));
                        continue;
                    }
                }
                else
                {
                    std::cerr << "Max reconnection attempts reached, stopping recording"
                              << std::endl;
                    break;
                }
            }
        }

        // Control frame rate
        std::this_thread::sleep_for(std::chrono::milliseconds(1000 / fps_));
    }

    std::cout << "Recording loop ended, " << frame_count << " frames recorded" << std::endl;
}

void USBCameraSDK::Close()
{
    // Stop recording if in progress
    if (is_recording_)
    {
        StopRecording();
    }

    // Release camera
    std::lock_guard<std::mutex> lock(camera_mutex_);
    if (camera_.isOpened())
    {
        camera_.release();
    }

    is_connected_ = false;
    std::cout << "USB camera connection closed" << std::endl;
}

}  // namespace photo_function
