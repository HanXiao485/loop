#include "photo_function/triaxial_dual_spectrum_sdk.h"
#include <sys/stat.h>
#include <unistd.h>
#include <fcntl.h>
#include <cstring>
#include <iostream>
#include <chrono>
#include <iomanip>
#include <sstream>

namespace photo_function
{
TriaxialDualSpectrumSDK::TriaxialDualSpectrumSDK(const std::string& ip,
                                                 int port,
                                                 const std::string& save_path,
                                                 bool enable_rtsp)
    : ip_(ip)
    , port_(port)
    , sock_fd_(-1)
    , is_connected_(false)
    , enable_rtsp_(enable_rtsp)
    , rtsp_url_("rtsp://" + ip + "/liveRTSP/av4")
    , rtsp_connected_(false)
    , save_path_(save_path)
    , is_local_recording_(false)
{
    EnsureSavePath();
    Connect();

    if (enable_rtsp_)
    {
        ConnectRtsp();
    }
}

TriaxialDualSpectrumSDK::~TriaxialDualSpectrumSDK()
{
    Close();
}

bool TriaxialDualSpectrumSDK::EnsureSavePath()
{
    struct stat info;
    if (stat(save_path_.c_str(), &info) != 0)
    {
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

bool TriaxialDualSpectrumSDK::Connect()
{
    std::lock_guard<std::mutex> lock(socket_mutex_);

    if (sock_fd_ >= 0)
    {
        ::close(sock_fd_);
    }

    sock_fd_ = socket(AF_INET, SOCK_STREAM, 0);
    if (sock_fd_ < 0)
    {
        std::cerr << "Failed to create TCP socket" << std::endl;
        is_connected_ = false;
        return false;
    }

    // Set socket timeout
    struct timeval tv;
    tv.tv_sec = 5;
    tv.tv_usec = 0;
    setsockopt(sock_fd_, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    setsockopt(sock_fd_, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));

    // Setup server address
    memset(&server_addr_, 0, sizeof(server_addr_));
    server_addr_.sin_family = AF_INET;
    server_addr_.sin_port = htons(port_);
    inet_pton(AF_INET, ip_.c_str(), &server_addr_.sin_addr);

    // Connect to server
    if (::connect(sock_fd_, (struct sockaddr*)&server_addr_, sizeof(server_addr_)) < 0)
    {
        std::cerr << "Failed to connect to gimbal " << ip_ << ":" << port_ << std::endl;
        ::close(sock_fd_);
        sock_fd_ = -1;
        is_connected_ = false;
        return false;
    }

    is_connected_ = true;
    std::cout << "Connected to gimbal " << ip_ << ":" << port_ << std::endl;

    return true;
}

bool TriaxialDualSpectrumSDK::ConnectRtsp()
{
    std::lock_guard<std::mutex> lock(frame_mutex_);

    std::cout << "Connecting to RTSP stream: " << rtsp_url_ << std::endl;
    rtsp_cap_.open(rtsp_url_);

    if (rtsp_cap_.isOpened())
    {
        rtsp_connected_ = true;
        std::cout << "RTSP stream connected successfully" << std::endl;
        // Start RTSP reading thread
        rtsp_thread_ = std::thread(&TriaxialDualSpectrumSDK::RtspReadLoop, this);
        return true;
    }
    else
    {
        std::cerr << "RTSP stream connection failed" << std::endl;
        rtsp_connected_ = false;
        return false;
    }
}

void TriaxialDualSpectrumSDK::RtspReadLoop()
{
    while (rtsp_connected_ && rtsp_cap_.isOpened())
    {
        cv::Mat frame;
        if (rtsp_cap_.read(frame))
        {
            std::lock_guard<std::mutex> lock(frame_mutex_);
            current_frame_ = frame.clone();
        }
        else
        {
            std::cerr << "RTSP read failed, trying to reconnect..." << std::endl;
            std::this_thread::sleep_for(std::chrono::seconds(1));
            ReconnectRtsp();
        }
    }
}

void TriaxialDualSpectrumSDK::ReconnectRtsp()
{
    if (rtsp_cap_.isOpened())
    {
        rtsp_cap_.release();
    }

    rtsp_cap_.open(rtsp_url_);
    if (rtsp_cap_.isOpened())
    {
        rtsp_connected_ = true;
        std::cout << "RTSP reconnected successfully" << std::endl;
    }
    else
    {
        rtsp_connected_ = false;
        std::cerr << "RTSP reconnection failed" << std::endl;
    }
}

std::map<std::string, int> TriaxialDualSpectrumSDK::SendTcpCommand(int cmd, int option)
{
    if (!is_connected_)
    {
        Connect();
        if (!is_connected_)
        {
            return {};
        }
    }

    std::lock_guard<std::mutex> lock(socket_mutex_);

    // Build packet: cmd(4) + option(4) + checksum(4)
    uint32_t checksum = (cmd + option) & 0xFF;
    uint32_t packet[3] = { static_cast<uint32_t>(cmd), static_cast<uint32_t>(option), checksum };

    // Send packet
    ssize_t sent = send(sock_fd_, packet, sizeof(packet), 0);
    if (sent < 0)
    {
        std::cerr << "Failed to send TCP command" << std::endl;
        is_connected_ = false;
        return {};
    }

    // Receive response
    uint32_t response[2];
    ssize_t received = recv(sock_fd_, response, sizeof(response), 0);
    if (received < 8)
    {
        std::cerr << "Failed to receive TCP response or incomplete response" << std::endl;
        return {};
    }

    uint32_t resp_cmd = response[0];
    uint32_t resp_option = response[1];
    bool success = (resp_option == 0x00);

    return { { "cmd", static_cast<int>(resp_cmd) },
             { "option", static_cast<int>(resp_option) },
             { "success", success ? 1 : 0 } };
}

std::map<std::string, int>
TriaxialDualSpectrumSDK::SendPtzCommand(int cmd, int pitch, int roll, int yaw)
{
    if (!is_connected_)
    {
        Connect();
        if (!is_connected_)
        {
            return {};
        }
    }

    std::lock_guard<std::mutex> lock(socket_mutex_);

    // Build PTZ packet: cmd(4) + pitch(4) + roll(4) + yaw(4) + checksum(4)
    uint32_t checksum = (cmd + pitch + roll + yaw) & 0xFF;
    uint32_t packet[5] = { static_cast<uint32_t>(cmd), static_cast<uint32_t>(pitch),
                           static_cast<uint32_t>(roll), static_cast<uint32_t>(yaw), checksum };

    // Send packet
    ssize_t sent = send(sock_fd_, packet, sizeof(packet), 0);
    if (sent < 0)
    {
        std::cerr << "Failed to send PTZ command" << std::endl;
        is_connected_ = false;
        return {};
    }

    // Receive response
    uint32_t response[2];
    ssize_t received = recv(sock_fd_, response, sizeof(response), 0);
    if (received < 8)
    {
        return {};
    }

    uint32_t resp_cmd = response[0];
    uint32_t resp_option = response[1];
    bool success = (resp_option == 0x00);

    return { { "cmd", static_cast<int>(resp_cmd) },
             { "option", static_cast<int>(resp_option) },
             { "success", success ? 1 : 0 } };
}

// Camera control methods
bool TriaxialDualSpectrumSDK::TakePhoto()
{
    auto result = SendTcpCommand(TCP_Capture, 0);
    return !result.empty() && result["success"] == 1;
}

bool TriaxialDualSpectrumSDK::StartRecording()
{
    auto result = SendTcpCommand(TCP_Record, 0x01);
    return !result.empty() && result["success"] == 1;
}

bool TriaxialDualSpectrumSDK::StopRecording()
{
    auto result = SendTcpCommand(TCP_Record, 0x00);
    return !result.empty() && result["success"] == 1;
}

bool TriaxialDualSpectrumSDK::SetRecordResolution(int resolution)
{
    auto result = SendTcpCommand(TCP_RecordResolution, resolution);
    return !result.empty() && result["success"] == 1;
}

bool TriaxialDualSpectrumSDK::SetImageResolution(int resolution)
{
    auto result = SendTcpCommand(TCP_ImageResolution, resolution);
    return !result.empty() && result["success"] == 1;
}

bool TriaxialDualSpectrumSDK::GetRecordStatus()
{
    auto result = SendTcpCommand(TCP_RecordStatus, 0);
    if (!result.empty() && result["success"] == 1)
    {
        return result["option"] == 0x01;
    }
    return false;
}

// Gimbal control methods
bool TriaxialDualSpectrumSDK::ControlGimbalPitch(int speed)
{
    speed = std::max(-100, std::min(100, speed));
    auto result = SendTcpCommand(TCP_YTPitch, speed);
    return !result.empty() && result["success"] == 1;
}

bool TriaxialDualSpectrumSDK::ControlGimbalYaw(int speed)
{
    speed = std::max(-100, std::min(100, speed));
    auto result = SendTcpCommand(TCP_YTYaw, speed);
    return !result.empty() && result["success"] == 1;
}

bool TriaxialDualSpectrumSDK::ControlGimbalRoll(int speed)
{
    speed = std::max(-100, std::min(100, speed));
    auto result = SendTcpCommand(TCP_YTRoll, speed);
    return !result.empty() && result["success"] == 1;
}

bool TriaxialDualSpectrumSDK::SetGimbalAngle(int pitch, int roll, int yaw)
{
    // Limit angle ranges
    pitch = std::max(-1800, std::min(1800, pitch));  // ±180 degrees
    roll = std::max(-900, std::min(900, roll));      // ±90 degrees
    yaw = std::max(-900, std::min(900, yaw));        // ±90 degrees

    auto result = SendPtzCommand(TCP_YTSetAngle, pitch, roll, yaw);
    return !result.empty() && result["success"] == 1;
}

std::map<std::string, float> TriaxialDualSpectrumSDK::GetGimbalAngle()
{
    auto result = SendTcpCommand(TCP_GetPTZData, 0);
    // In real implementation, would parse response data
    // For now, return empty map as placeholder
    return {};
}

// Zoom control methods
bool TriaxialDualSpectrumSDK::ZoomIn()
{
    auto result = SendTcpCommand(TCP_SetZoom, 0x01);
    return !result.empty() && result["success"] == 1;
}

bool TriaxialDualSpectrumSDK::ZoomOut()
{
    auto result = SendTcpCommand(TCP_SetZoom, 0x02);
    return !result.empty() && result["success"] == 1;
}

bool TriaxialDualSpectrumSDK::ZoomStop()
{
    auto result = SendTcpCommand(TCP_SetZoom, 0x03);
    return !result.empty() && result["success"] == 1;
}

// System methods
bool TriaxialDualSpectrumSDK::SyncDatetime(int year,
                                           int month,
                                           int day,
                                           int hour,
                                           int minute,
                                           int second)
{
    int year_offset = year - 2023;
    uint32_t datetime_val = (year_offset & 0x3F) | ((month & 0x0F) << 6) | ((day & 0x1F) << 10) |
                            ((hour & 0x1F) << 15) | ((minute & 0x3F) << 20) |
                            ((second & 0x3F) << 26);

    auto result = SendTcpCommand(TCP_SyncDatetime, datetime_val);
    return !result.empty() && result["success"] == 1;
}

bool TriaxialDualSpectrumSDK::GetSdStatus()
{
    auto result = SendTcpCommand(TCP_SDStatus, 0);
    if (!result.empty() && result["success"] == 1)
    {
        return result["option"] == 0x01;
    }
    return false;
}

int TriaxialDualSpectrumSDK::GetSdInfo()
{
    auto result = SendTcpCommand(TCP_SDInfo, 0);
    if (!result.empty() && result["success"] == 1)
    {
        return result["option"];
    }
    return 0;
}

std::map<std::string, float> TriaxialDualSpectrumSDK::GetOsdData()
{
    auto result = SendTcpCommand(TCP_GetOSDChunk, 0);
    // In real implementation, would parse OSD data structure
    // For now, return empty map as placeholder
    return {};
}

// RTSP stream methods
bool TriaxialDualSpectrumSDK::GetCurrentFrame(cv::Mat& frame)
{
    std::lock_guard<std::mutex> lock(frame_mutex_);
    if (!current_frame_.empty())
    {
        frame = current_frame_.clone();
        return true;
    }
    return false;
}

std::string TriaxialDualSpectrumSDK::TakePhotoFromStream()
{
    if (!rtsp_connected_)
    {
        return "";
    }

    cv::Mat frame;
    {
        std::lock_guard<std::mutex> lock(frame_mutex_);
        if (current_frame_.empty())
        {
            return "";
        }
        frame = current_frame_.clone();
    }

    auto now = std::chrono::system_clock::now();
    auto in_time_t = std::chrono::system_clock::to_time_t(now);
    std::stringstream ss;
    ss << save_path_ << "/photo_" << std::put_time(std::localtime(&in_time_t), "%Y%m%d_%H%M%S")
       << ".jpg";
    std::string filepath = ss.str();

    if (cv::imwrite(filepath, frame))
    {
        std::cout << "Photo from stream saved: " << filepath << std::endl;
        return filepath;
    }

    std::cerr << "Failed to save photo from stream" << std::endl;
    return "";
}

std::string TriaxialDualSpectrumSDK::StartLocalRecording()
{
    if (!rtsp_connected_)
    {
        std::cerr << "RTSP not connected, cannot start local recording" << std::endl;
        return "";
    }

    std::lock_guard<std::mutex> lock(local_recording_mutex_);

    if (is_local_recording_)
    {
        std::cerr << "Local recording already in progress" << std::endl;
        return "";
    }

    // Get frame dimensions
    cv::Mat sample_frame;
    {
        std::lock_guard<std::mutex> lock(frame_mutex_);
        if (current_frame_.empty())
        {
            std::cerr << "No frame available for local recording" << std::endl;
            return "";
        }
        sample_frame = current_frame_.clone();
    }

    int width = sample_frame.cols;
    int height = sample_frame.rows;

    // Generate filename
    auto now = std::chrono::system_clock::now();
    auto in_time_t = std::chrono::system_clock::to_time_t(now);
    std::stringstream ss;
    ss << save_path_ << "/video_" << std::put_time(std::localtime(&in_time_t), "%Y%m%d_%H%M%S")
       << ".mp4";
    std::string filepath = ss.str();

    // Initialize video writer
    int fourcc = cv::VideoWriter::fourcc('m', 'p', '4', 'v');
    local_video_writer_.open(filepath, fourcc, 30.0, cv::Size(width, height));

    if (!local_video_writer_.isOpened())
    {
        std::cerr << "Failed to initialize local video writer" << std::endl;
        return "";
    }

    // Start recording thread
    is_local_recording_ = true;
    local_recording_thread_ = std::thread(&TriaxialDualSpectrumSDK::LocalRecordingLoop, this);

    std::cout << "Local recording started: " << filepath << std::endl;
    return filepath;
}

bool TriaxialDualSpectrumSDK::StopLocalRecording()
{
    std::lock_guard<std::mutex> lock(local_recording_mutex_);

    if (!is_local_recording_)
    {
        std::cout << "No local recording in progress" << std::endl;
        return false;
    }

    std::cout << "Stopping local recording..." << std::endl;
    is_local_recording_ = false;

    // Wait for recording thread to finish
    if (local_recording_thread_.joinable())
    {
        local_recording_thread_.join();
    }

    if (local_video_writer_.isOpened())
    {
        local_video_writer_.release();
    }

    std::cout << "Local recording stopped" << std::endl;
    return true;
}

void TriaxialDualSpectrumSDK::LocalRecordingLoop()
{
    int frame_count = 0;
    std::cout << "Local recording loop started" << std::endl;

    while (is_local_recording_)
    {
        cv::Mat frame;
        {
            std::lock_guard<std::mutex> lock(frame_mutex_);
            if (!current_frame_.empty() && local_video_writer_.isOpened())
            {
                if (local_video_writer_.isOpened())
                {
                    local_video_writer_.write(current_frame_);
                    frame_count++;
                }
                else
                {
                    std::cerr << "Video writer closed, stopping recording" << std::endl;
                    break;
                }
            }
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(33));  // 30 fps
    }

    std::cout << "Local recording loop ended, " << frame_count << " frames recorded" << std::endl;
}

bool TriaxialDualSpectrumSDK::GetConnectionStatus()
{
    return is_connected_;
}

void TriaxialDualSpectrumSDK::Close()
{
    // Stop local recording
    if (is_local_recording_)
    {
        StopLocalRecording();
    }

    // Close RTSP connection
    if (rtsp_cap_.isOpened())
    {
        rtsp_connected_ = false;
        if (rtsp_thread_.joinable())
        {
            rtsp_thread_.join();
        }
        rtsp_cap_.release();
    }

    // Close TCP socket
    if (sock_fd_ >= 0)
    {
        std::lock_guard<std::mutex> lock(socket_mutex_);
        ::close(sock_fd_);
        sock_fd_ = -1;
        is_connected_ = false;
    }

    std::cout << "Triaxial Dual Spectrum SDK connection closed" << std::endl;
}

}  // namespace photo_function
