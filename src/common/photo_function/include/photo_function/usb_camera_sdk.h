#ifndef USB_CAMERA_SDK_H
#define USB_CAMERA_SDK_H

#include <opencv2/opencv.hpp>
#include <string>
#include <thread>
#include <mutex>
#include <atomic>
#include <memory>

namespace photo_function
{
class USBCameraSDK
{
public:
    /**
     * @brief Constructor
     * @param camera_index Camera device index (default: 0)
     * @param image_width Image width (default: 1920)
     * @param image_height Image height (default: 1080)
     * @param fps Frame rate (default: 30)
     * @param save_path Save path (default: "/tmp/camera_data")
     */
    USBCameraSDK(int camera_index = 0,
                 int image_width = 1920,
                 int image_height = 1080,
                 int fps = 30,
                 const std::string& save_path = "/tmp/camera_data");

    ~USBCameraSDK();

    /**
     * @brief Get connection status
     * @return true if connected, false otherwise
     */
    bool GetConnectionStatus();

    /**
     * @brief Ensure camera connection
     * @return true if connected, false otherwise
     */
    bool EnsureConnection();

    /**
     * @brief Get current frame
     * @param frame Output frame
     * @return true if successful, false otherwise
     */
    bool GetCurrentFrame(cv::Mat& frame);

    /**
     * @brief Take photo
     * @return File path if successful, empty string otherwise
     */
    std::string TakePhoto();

    /**
     * @brief Start recording
     * @return File path if successful, empty string otherwise
     */
    std::string StartRecording();

    /**
     * @brief Stop recording
     * @return true if successful, false otherwise
     */
    bool StopRecording();

    /**
     * @brief Close camera connection
     */
    void Close();

private:
    // Camera parameters
    int camera_index_;
    int image_width_;
    int image_height_;
    int fps_;
    std::string save_path_;

    // Camera related
    cv::VideoCapture camera_;
    std::atomic<bool> is_connected_;
    std::mutex camera_mutex_;

    // Recording related
    cv::VideoWriter video_writer_;
    std::atomic<bool> is_recording_;
    std::thread recording_thread_;
    std::mutex recording_mutex_;
    std::string current_video_path_;

    /**
     * @brief Ensure save path exists
     * @return true if successful, false otherwise
     */
    bool EnsureSavePath();

    /**
     * @brief Connect to camera
     * @return true if successful, false otherwise
     */
    bool Connect();

    /**
     * @brief Recording loop (runs in separate thread)
     */
    void RecordingLoop();
};

}  // namespace photo_function

#endif  // USB_CAMERA_SDK_H
