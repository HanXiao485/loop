#ifndef A8_MINI_SDK_H
#define A8_MINI_SDK_H

#include <opencv2/opencv.hpp>
#include <string>
#include <thread>
#include <mutex>
#include <atomic>
#include <memory>
#include <map>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <cstdint>
#include <vector>

namespace photo_function
{
class SiyiA8MiniSdk
{
public:
    /**
     * @brief Constructor
     * @param ip Camera IP address (default: "192.168.144.25")
     * @param save_path Save path (default: "/tmp/camera_data")
     * @param enable_rtsp Enable RTSP stream (default: false)
     */
    SiyiA8MiniSdk(const std::string& ip = "192.168.144.25",
                  const std::string& save_path = "/tmp/camera_data",
                  bool enable_rtsp = false);

    ~SiyiA8MiniSdk();

    // Device information methods
    std::map<std::string, std::string> GetFirmwareVersion();
    std::string GetHardwareId();
    int GetWorkMode();
    std::map<std::string, int> GetGimbalConfig();
    std::map<std::string, int> GetVideoEncodingParams(int stream_type = 1);

    // Gimbal control methods
    bool RotateGimbal(int8_t yaw_speed, int8_t pitch_speed);
    bool CenterGimbal();
    std::map<std::string, float> GetAttitude();
    bool SetAngle(float yaw_angle, float pitch_angle);
    bool SingleAxisControl(int axis, float angle);

    // Camera control methods
    bool AutoFocus(uint16_t x, uint16_t y);
    bool ManualZoom(int8_t direction);
    float GetMaxZoom();
    float GetCurrentZoom();
    bool TakePhoto();
    bool StartRecording();
    bool StopRecording();

    // System management methods
    bool SetUtcTime(uint64_t timestamp = 0);
    bool FormatSdCard();
    bool Reboot(bool reboot_camera = true, bool reboot_gimbal = true);
    bool GetConnectionStatus();

    // RTSP stream methods
    bool GetRtspConnectionStatus();
    bool EnsureRtspConnection();
    bool GetCurrentFrame(cv::Mat& frame);
    std::string TakePhotoFromStream();
    std::string StartLocalRecording();
    bool StopLocalRecording();

    void Close();

private:
    // Constants
    static constexpr uint16_t kTcpPort = 37260;
    static constexpr uint8_t kStx1 = 0x55;
    static constexpr uint8_t kStx2 = 0x66;

    // Connection parameters
    std::string ip_;
    uint16_t seq_;
    int sock_fd_;
    std::atomic<bool> is_connected_;
    struct sockaddr_in server_addr_;
    std::mutex socket_mutex_;
    
    // TCP heartbeat
    std::thread heartbeat_thread_;
    std::atomic<bool> heartbeat_running_;

    // RTSP stream
    bool enable_rtsp_;
    std::string rtsp_url_;
    cv::VideoCapture rtsp_cap_;
    std::atomic<bool> rtsp_connected_;
    std::string save_path_;
    std::mutex rtsp_mutex_;
    std::chrono::steady_clock::time_point last_reconnect_attempt_;
    int consecutive_reconnect_failures_;

    // RTSP frame cache
    cv::Mat latest_frame_;
    std::mutex frame_mutex_;
    std::thread rtsp_read_thread_;
    std::atomic<bool> rtsp_thread_running_;

    // Local recording
    cv::VideoWriter local_video_writer_;
    std::atomic<bool> is_local_recording_;
    std::thread local_recording_thread_;
    std::mutex local_recording_mutex_;
    std::string current_local_video_path_;

    // Private methods
    bool EnsureSavePath();
    bool Connect();
    bool ConnectRtsp();
    bool CheckConnection();
    uint16_t Crc16(const std::vector<uint8_t>& data);
    std::vector<uint8_t> BuildPacket(uint8_t cmd_id, const std::vector<uint8_t>& data = {});
    std::vector<uint8_t>
    SendCommand(uint8_t cmd_id, const std::vector<uint8_t>& data = {}, bool expect_response = true);
    void LocalRecordingLoop();
    void RtspReadLoop();
    void HeartbeatLoop();
};

}  // namespace photo_function

#endif  // A8_MINI_SDK_H
