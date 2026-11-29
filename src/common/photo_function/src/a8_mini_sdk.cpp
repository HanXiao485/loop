#include "photo_function/a8_mini_sdk.h"
#include <sys/stat.h>
#include <unistd.h>
#include <fcntl.h>
#include <cstring>
#include <cmath>
#include <iostream>
#include <chrono>
#include <iomanip>
#include <sstream>

namespace photo_function
{
// Define static constexpr members
constexpr uint16_t SiyiA8MiniSdk::kTcpPort;
constexpr uint8_t SiyiA8MiniSdk::kStx1;
constexpr uint8_t SiyiA8MiniSdk::kStx2;

SiyiA8MiniSdk::SiyiA8MiniSdk(const std::string& ip, const std::string& save_path, bool enable_rtsp)
    : ip_(ip)
    , seq_(0)
    , sock_fd_(-1)
    , is_connected_(false)
    , heartbeat_running_(false)
    , enable_rtsp_(enable_rtsp)
    , rtsp_url_("rtsp://" + ip + ":8554/main.264")
    , rtsp_connected_(false)
    , save_path_(save_path)
    , last_reconnect_attempt_(std::chrono::steady_clock::now())
    , consecutive_reconnect_failures_(0)
    , rtsp_thread_running_(false)
    , is_local_recording_(false)
{
    EnsureSavePath();
    
    if (Connect())
    {
        // Start TCP heartbeat thread
        heartbeat_running_ = true;
        heartbeat_thread_ = std::thread(&SiyiA8MiniSdk::HeartbeatLoop, this);
        std::cout << "TCP heartbeat thread started" << std::endl;
    }

    if (enable_rtsp_)
    {
        if (ConnectRtsp())
        {
            // Start background thread to continuously read RTSP stream
            rtsp_thread_running_ = true;
            rtsp_read_thread_ = std::thread(&SiyiA8MiniSdk::RtspReadLoop, this);
            std::cout << "RTSP background read thread started" << std::endl;
        }
    }
}

SiyiA8MiniSdk::~SiyiA8MiniSdk()
{
    Close();
}

bool SiyiA8MiniSdk::EnsureSavePath()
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

bool SiyiA8MiniSdk::Connect()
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
    tv.tv_sec = 1;
    tv.tv_usec = 0;
    setsockopt(sock_fd_, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    setsockopt(sock_fd_, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));

    // Setup server address
    memset(&server_addr_, 0, sizeof(server_addr_));
    server_addr_.sin_family = AF_INET;
    server_addr_.sin_port = htons(kTcpPort);
    inet_pton(AF_INET, ip_.c_str(), &server_addr_.sin_addr);

    // TCP needs connect
    if (connect(sock_fd_, (struct sockaddr*)&server_addr_, sizeof(server_addr_)) < 0)
    {
        std::cerr << "Failed to connect to gimbal " << ip_ << ":" << kTcpPort << std::endl;
        ::close(sock_fd_);
        sock_fd_ = -1;
        is_connected_ = false;
        return false;
    }

    is_connected_ = true;
    std::cout << "TCP connected to gimbal " << ip_ << ":" << kTcpPort << std::endl;

    return true;
}

bool SiyiA8MiniSdk::ConnectRtsp()
{
    std::lock_guard<std::mutex> lock(rtsp_mutex_);

    // Close existing connection
    if (rtsp_cap_.isOpened())
    {
        rtsp_cap_.release();
    }

    std::cout << "Connecting to RTSP stream: " << rtsp_url_ << std::endl;

    // Set OpenCV VideoCapture properties for better RTSP handling
    // CAP_PROP_BUFFERSIZE: reduce buffer to minimize latency and old frames
    rtsp_cap_.set(cv::CAP_PROP_BUFFERSIZE, 1);

    // Open with optimized backend
    rtsp_cap_.open(rtsp_url_, cv::CAP_FFMPEG);

    if (rtsp_cap_.isOpened())
    {
        // Additional settings after opening
        rtsp_cap_.set(cv::CAP_PROP_BUFFERSIZE, 1);  // Keep minimal buffer
        rtsp_cap_.set(cv::CAP_PROP_FPS, 25);        // Set expected FPS

        rtsp_connected_ = true;
        std::cout << "RTSP stream connected successfully" << std::endl;
        return true;
    }
    else
    {
        std::cerr << "RTSP stream connection failed" << std::endl;
        rtsp_connected_ = false;
        return false;
    }
}

uint16_t SiyiA8MiniSdk::Crc16(const std::vector<uint8_t>& data)
{
    uint16_t crc = 0;
    for (uint8_t b : data)
    {
        crc ^= (b << 8);
        for (int i = 0; i < 8; i++)
        {
            if (crc & 0x8000)
            {
                crc = (crc << 1) ^ 0x1021;
            }
            else
            {
                crc <<= 1;
            }
            crc &= 0xFFFF;
        }
    }
    return crc;
}

std::vector<uint8_t> SiyiA8MiniSdk::BuildPacket(uint8_t cmd_id, const std::vector<uint8_t>& data)
{
    seq_ = (seq_ + 1) % 65536;
    uint16_t data_len = data.size();

    std::vector<uint8_t> packet;
    packet.push_back(kStx1);
    packet.push_back(kStx2);
    packet.push_back(0x01);  // CTRL
    packet.push_back(data_len & 0xFF);
    packet.push_back((data_len >> 8) & 0xFF);
    packet.push_back(seq_ & 0xFF);
    packet.push_back((seq_ >> 8) & 0xFF);
    packet.push_back(cmd_id);

    // Add data
    packet.insert(packet.end(), data.begin(), data.end());

    // Calculate and add CRC
    uint16_t crc = Crc16(packet);
    packet.push_back(crc & 0xFF);
    packet.push_back((crc >> 8) & 0xFF);

    return packet;
}

std::vector<uint8_t>
SiyiA8MiniSdk::SendCommand(uint8_t cmd_id, const std::vector<uint8_t>& data, bool expect_response)
{
    if (sock_fd_ < 0 || !is_connected_)
    {
        std::cerr << "TCP not connected" << std::endl;
        return {};
    }

    std::vector<uint8_t> packet = BuildPacket(cmd_id, data);

    std::lock_guard<std::mutex> lock(socket_mutex_);

    // TCP uses send() instead of sendto()
    ssize_t sent = send(sock_fd_, packet.data(), packet.size(), 0);

    if (sent < 0)
    {
        std::cerr << "Failed to send command" << std::endl;
        is_connected_ = false;
        return {};
    }

    if (!expect_response)
    {
        return {};
    }

    uint8_t buffer[1024];

    // TCP uses recv() instead of recvfrom()
    ssize_t received = recv(sock_fd_, buffer, sizeof(buffer), 0);

    if (received < 0)
    {
        return {};
    }

    return std::vector<uint8_t>(buffer, buffer + received);
}

// Device information methods
std::map<std::string, std::string> SiyiA8MiniSdk::GetFirmwareVersion()
{
    std::vector<uint8_t> resp = SendCommand(0x01);
    if (resp.size() >= 16)
    {
        uint32_t cam, gimbal;
        memcpy(&cam, &resp[8], 4);
        memcpy(&gimbal, &resp[12], 4);

        auto ver = [](uint32_t v) {
            std::stringstream ss;
            ss << ((v >> 16) & 0xFF) << "." << ((v >> 8) & 0xFF) << "." << (v & 0xFF);
            return ss.str();
        };

        return { { "camera", ver(cam) }, { "gimbal", ver(gimbal) } };
    }
    return {};
}

std::string SiyiA8MiniSdk::GetHardwareId()
{
    std::vector<uint8_t> resp = SendCommand(0x02);
    if (resp.size() >= 20)
    {
        char id[13] = { 0 };
        memcpy(id, &resp[8], 12);
        return std::string(id);
    }
    return "";
}

int SiyiA8MiniSdk::GetWorkMode()
{
    std::vector<uint8_t> resp = SendCommand(0x19);
    if (resp.size() >= 9)
    {
        return resp[8];
    }
    return -1;
}

std::map<std::string, int> SiyiA8MiniSdk::GetGimbalConfig()
{
    std::vector<uint8_t> resp = SendCommand(0x0A);
    if (resp.size() >= 14)
    {
        return { { "hdr_sta", resp[9] },
                 { "record_sta", resp[11] },
                 { "gimbal_motion_mode", resp[12] },
                 { "gimbal_mounting_dir", resp[13] } };
    }
    return {};
}

std::map<std::string, int> SiyiA8MiniSdk::GetVideoEncodingParams(int stream_type)
{
    std::vector<uint8_t> data = { static_cast<uint8_t>(stream_type) };
    std::vector<uint8_t> resp = SendCommand(0x20, data);
    if (resp.size() >= 17)
    {
        uint16_t res_l, res_h, bitrate;
        memcpy(&res_l, &resp[10], 2);
        memcpy(&res_h, &resp[12], 2);
        memcpy(&bitrate, &resp[14], 2);

        return { { "stream_type", resp[8] },   { "video_enc_type", resp[9] },
                 { "resolution_L", res_l },    { "resolution_H", res_h },
                 { "video_bitrate", bitrate }, { "video_frame_rate", resp[16] } };
    }
    return {};
}

// Gimbal control methods
bool SiyiA8MiniSdk::RotateGimbal(int8_t yaw_speed, int8_t pitch_speed)
{
    std::vector<uint8_t> data = { static_cast<uint8_t>(yaw_speed),
                                  static_cast<uint8_t>(pitch_speed) };
    std::vector<uint8_t> resp = SendCommand(0x07, data);
    return !resp.empty();
}

bool SiyiA8MiniSdk::CenterGimbal()
{
    std::vector<uint8_t> data = { 0x01 };
    std::vector<uint8_t> resp = SendCommand(0x08, data);
    return !resp.empty();
}

std::map<std::string, float> SiyiA8MiniSdk::GetAttitude()
{
    std::vector<uint8_t> resp = SendCommand(0x0D);
    if (resp.size() >= 20)
    {
        int16_t yaw, pitch, roll, yaw_vel, pitch_vel, roll_vel;
        memcpy(&yaw, &resp[8], 2);
        memcpy(&pitch, &resp[10], 2);
        memcpy(&roll, &resp[12], 2);
        memcpy(&yaw_vel, &resp[14], 2);
        memcpy(&pitch_vel, &resp[16], 2);
        memcpy(&roll_vel, &resp[18], 2);

        return { { "yaw", yaw / 10.0f },
                 { "pitch", pitch / 10.0f },
                 { "roll", roll / 10.0f },
                 { "yaw_velocity", yaw_vel / 10.0f },
                 { "pitch_velocity", pitch_vel / 10.0f },
                 { "roll_velocity", roll_vel / 10.0f } };
    }
    return {};
}

bool SiyiA8MiniSdk::SetAngle(float yaw_angle, float pitch_angle)
{
    int16_t yaw = static_cast<int16_t>(yaw_angle * 10);
    int16_t pitch = static_cast<int16_t>(pitch_angle * 10);

    std::vector<uint8_t> data(4);
    memcpy(&data[0], &yaw, 2);
    memcpy(&data[2], &pitch, 2);

    std::vector<uint8_t> resp = SendCommand(0x0E, data);
    return !resp.empty();
}

bool SiyiA8MiniSdk::SingleAxisControl(int axis, float angle)
{
    int16_t angle_val = static_cast<int16_t>(angle * 10);

    std::vector<uint8_t> data(3);
    memcpy(&data[0], &angle_val, 2);
    data[2] = static_cast<uint8_t>(axis);

    std::vector<uint8_t> resp = SendCommand(0x41, data);
    return !resp.empty();
}

// Camera control methods
bool SiyiA8MiniSdk::AutoFocus(uint16_t x, uint16_t y)
{
    std::vector<uint8_t> data(5);
    data[0] = 0x01;
    memcpy(&data[1], &x, 2);
    memcpy(&data[3], &y, 2);

    std::vector<uint8_t> resp = SendCommand(0x04, data);
    return !resp.empty();
}

bool SiyiA8MiniSdk::ManualZoom(int8_t direction)
{
    if (direction < -1 || direction > 1)
    {
        std::cerr << "Invalid zoom direction: " << static_cast<int>(direction) << std::endl;
        return false;
    }

    std::vector<uint8_t> data = { static_cast<uint8_t>(direction) };
    std::vector<uint8_t> resp = SendCommand(0x05, data);
    return !resp.empty();
}

float SiyiA8MiniSdk::GetMaxZoom()
{
    std::vector<uint8_t> resp = SendCommand(0x16);
    if (resp.size() >= 10)
    {
        return resp[8] + resp[9] / 10.0f;
    }
    return 0.0f;
}

float SiyiA8MiniSdk::GetCurrentZoom()
{
    std::vector<uint8_t> resp = SendCommand(0x18);
    if (resp.size() >= 10)
    {
        return resp[8] + resp[9] / 10.0f;
    }
    return 0.0f;
}

bool SiyiA8MiniSdk::TakePhoto()
{
    std::vector<uint8_t> data = { 0x00 };
    SendCommand(0x0C, data, false);
    return true;
}

bool SiyiA8MiniSdk::StartRecording()
{
    std::vector<uint8_t> data = { 0x02 };
    SendCommand(0x0C, data, false);
    return true;
}

bool SiyiA8MiniSdk::StopRecording()
{
    std::vector<uint8_t> data = { 0x02 };
    SendCommand(0x0C, data, false);
    return true;
}

// System management methods
bool SiyiA8MiniSdk::SetUtcTime(uint64_t timestamp)
{
    if (timestamp == 0)
    {
        auto now = std::chrono::system_clock::now();
        auto duration = now.time_since_epoch();
        timestamp = std::chrono::duration_cast<std::chrono::microseconds>(duration).count();
    }

    std::vector<uint8_t> data(8);
    memcpy(data.data(), &timestamp, 8);

    std::vector<uint8_t> resp = SendCommand(0x30, data);
    return !resp.empty();
}

bool SiyiA8MiniSdk::FormatSdCard()
{
    std::vector<uint8_t> resp = SendCommand(0x48);
    return !resp.empty();
}

bool SiyiA8MiniSdk::Reboot(bool reboot_camera, bool reboot_gimbal)
{
    std::vector<uint8_t> data = { static_cast<uint8_t>(reboot_camera ? 1 : 0),
                                  static_cast<uint8_t>(reboot_gimbal ? 1 : 0) };
    std::vector<uint8_t> resp = SendCommand(0x80, data);
    return !resp.empty();
}

bool SiyiA8MiniSdk::GetConnectionStatus()
{
    return is_connected_;
}

// RTSP stream methods
bool SiyiA8MiniSdk::GetRtspConnectionStatus()
{
    return rtsp_connected_ && rtsp_cap_.isOpened();
}

bool SiyiA8MiniSdk::EnsureRtspConnection()
{
    if (GetRtspConnectionStatus() && rtsp_thread_running_)
    {
        // Reset failure counter on successful connection check
        consecutive_reconnect_failures_ = 0;
        return true;
    }

    if (!enable_rtsp_)
    {
        return false;
    }

    // Implement exponential backoff for reconnection attempts
    auto now = std::chrono::steady_clock::now();
    auto time_since_last_attempt =
        std::chrono::duration_cast<std::chrono::seconds>(now - last_reconnect_attempt_).count();

    // Calculate backoff delay: min(2^failures * 1, 30) seconds
    int backoff_delay =
        std::min(static_cast<int>(std::pow(2, consecutive_reconnect_failures_)), 30);

    if (time_since_last_attempt < backoff_delay)
    {
        // Too soon to retry, skip this attempt
        return false;
    }

    std::cout << "RTSP stream not connected, attempting to reconnect (attempt "
              << (consecutive_reconnect_failures_ + 1) << ", backoff: " << backoff_delay << "s)..."
              << std::endl;

    last_reconnect_attempt_ = now;

    // Stop existing read thread if running
    if (rtsp_thread_running_)
    {
        rtsp_thread_running_ = false;
        if (rtsp_read_thread_.joinable())
        {
            rtsp_read_thread_.join();
        }
    }

    if (ConnectRtsp())
    {
        consecutive_reconnect_failures_ = 0;

        // Restart read thread
        rtsp_thread_running_ = true;
        rtsp_read_thread_ = std::thread(&SiyiA8MiniSdk::RtspReadLoop, this);
        std::cout << "RTSP background read thread restarted" << std::endl;

        return true;
    }
    else
    {
        consecutive_reconnect_failures_++;
        return false;
    }
}

bool SiyiA8MiniSdk::GetCurrentFrame(cv::Mat& frame)
{
    if (!enable_rtsp_)
    {
        return false;
    }

    // Check if RTSP thread is running
    if (!rtsp_thread_running_)
    {
        return false;
    }

    // Get the latest frame from cache
    std::lock_guard<std::mutex> lock(frame_mutex_);

    if (latest_frame_.empty())
    {
        return false;
    }

    frame = latest_frame_.clone();
    return true;
}

std::string SiyiA8MiniSdk::TakePhotoFromStream()
{
    cv::Mat frame;
    if (!GetCurrentFrame(frame))
    {
        std::cerr << "Cannot get frame from RTSP stream" << std::endl;
        return "";
    }

    auto now = std::chrono::system_clock::now();
    auto in_time_t = std::chrono::system_clock::to_time_t(now);
    std::stringstream ss;
    ss << save_path_ << "/photo_" << std::put_time(std::localtime(&in_time_t), "%Y%m%d_%H%M%S")
       << ".jpg";
    std::string filepath = ss.str();

    if (cv::imwrite(filepath, frame))
    {
        std::cout << "Photo from RTSP stream saved: " << filepath << std::endl;
        return filepath;
    }

    std::cerr << "Failed to save RTSP photo" << std::endl;
    return "";
}

std::string SiyiA8MiniSdk::StartLocalRecording()
{
    if (!enable_rtsp_)
    {
        std::cerr << "RTSP not enabled, cannot start local recording" << std::endl;
        return "";
    }

    std::lock_guard<std::mutex> lock(local_recording_mutex_);

    if (is_local_recording_)
    {
        std::cerr << "Local recording already in progress" << std::endl;
        return "";
    }

    if (!EnsureRtspConnection())
    {
        std::cerr << "RTSP connection failed, cannot start local recording" << std::endl;
        return "";
    }

    // Get video parameters
    int width = static_cast<int>(rtsp_cap_.get(cv::CAP_PROP_FRAME_WIDTH));
    int height = static_cast<int>(rtsp_cap_.get(cv::CAP_PROP_FRAME_HEIGHT));
    double fps = rtsp_cap_.get(cv::CAP_PROP_FPS);
    if (fps <= 0)
        fps = 25;

    // Generate filename
    auto now = std::chrono::system_clock::now();
    auto in_time_t = std::chrono::system_clock::to_time_t(now);
    std::stringstream ss;
    ss << save_path_ << "/local_video_"
       << std::put_time(std::localtime(&in_time_t), "%Y%m%d_%H%M%S") << ".mp4";
    current_local_video_path_ = ss.str();

    // Initialize video writer
    int fourcc = cv::VideoWriter::fourcc('m', 'p', '4', 'v');
    local_video_writer_.open(current_local_video_path_, fourcc, fps, cv::Size(width, height));

    if (!local_video_writer_.isOpened())
    {
        std::cerr << "Failed to initialize local video writer" << std::endl;
        return "";
    }

    // Start recording thread
    is_local_recording_ = true;
    local_recording_thread_ = std::thread(&SiyiA8MiniSdk::LocalRecordingLoop, this);

    std::cout << "Local recording started: " << current_local_video_path_ << std::endl;
    return current_local_video_path_;
}

bool SiyiA8MiniSdk::StopLocalRecording()
{
    std::lock_guard<std::mutex> lock(local_recording_mutex_);

    if (!is_local_recording_)
    {
        std::cerr << "No local recording in progress" << std::endl;
        return false;
    }

    is_local_recording_ = false;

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

void SiyiA8MiniSdk::LocalRecordingLoop()
{
    int frame_count = 0;
    int consecutive_empty_frames = 0;
    const int max_empty_frames = 100;  // Stop after ~4 seconds of no frames

    while (is_local_recording_)
    {
        cv::Mat frame;

        // Get frame from cache (already being read by background thread)
        {
            std::lock_guard<std::mutex> lock(frame_mutex_);
            if (!latest_frame_.empty())
            {
                frame = latest_frame_.clone();
            }
        }

        if (!frame.empty() && local_video_writer_.isOpened())
        {
            local_video_writer_.write(frame);
            frame_count++;
            consecutive_empty_frames = 0;
        }
        else
        {
            consecutive_empty_frames++;
            if (consecutive_empty_frames >= max_empty_frames)
            {
                std::cerr << "No frames available for too long, stopping local recording"
                          << std::endl;
                break;
            }
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(40));  // 25 fps
    }

    std::cout << "Local recording loop ended, " << frame_count << " frames recorded" << std::endl;
}

void SiyiA8MiniSdk::RtspReadLoop()
{
    std::cout << "RTSP read loop started" << std::endl;

    int consecutive_failures = 0;
    const int max_consecutive_failures = 10;

    while (rtsp_thread_running_)
    {
        cv::Mat frame;
        bool success = false;

        {
            std::lock_guard<std::mutex> lock(rtsp_mutex_);
            if (rtsp_cap_.isOpened() && rtsp_cap_.read(frame))
            {
                if (!frame.empty())
                {
                    success = true;
                    consecutive_failures = 0;

                    // Update latest frame
                    std::lock_guard<std::mutex> frame_lock(frame_mutex_);
                    latest_frame_ = frame.clone();
                }
            }
        }

        if (!success)
        {
            consecutive_failures++;
            std::cerr << "RTSP read failed in background thread (failure " << consecutive_failures
                      << "/" << max_consecutive_failures << ")" << std::endl;

            if (consecutive_failures >= max_consecutive_failures)
            {
                std::cerr << "Too many consecutive failures, marking stream as disconnected"
                          << std::endl;
                rtsp_connected_ = false;
                consecutive_failures = 0;

                // Wait before retry
                std::this_thread::sleep_for(std::chrono::seconds(2));
            }
            else
            {
                // Short delay before retry
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
            }
        }
        else
        {
            // Normal operation, read at ~25-30 FPS
            std::this_thread::sleep_for(std::chrono::milliseconds(33));
        }
    }

    std::cout << "RTSP read loop ended" << std::endl;
}

void SiyiA8MiniSdk::HeartbeatLoop()
{
    std::cout << "TCP heartbeat loop started" << std::endl;
    
    // TCP heartbeat packet: 55 66 01 01 00 00 00 00 00 59 8B (CMD_ID: 0x00)
    const std::vector<uint8_t> heartbeat_packet = {
        0x55, 0x66, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x59, 0x8B
    };
    
    while (heartbeat_running_)
    {
        if (sock_fd_ >= 0 && is_connected_)
        {
            std::lock_guard<std::mutex> lock(socket_mutex_);
            
            ssize_t sent = send(sock_fd_, heartbeat_packet.data(), heartbeat_packet.size(), 0);
            
            if (sent < 0)
            {
                std::cerr << "Failed to send TCP heartbeat" << std::endl;
                is_connected_ = false;
            }
        }
        
        // Send heartbeat every 1 second
        std::this_thread::sleep_for(std::chrono::seconds(1));
    }
    
    std::cout << "TCP heartbeat loop ended" << std::endl;
}

void SiyiA8MiniSdk::Close()
{
    // Stop TCP heartbeat thread
    if (heartbeat_running_)
    {
        heartbeat_running_ = false;
        if (heartbeat_thread_.joinable())
        {
            heartbeat_thread_.join();
        }
        std::cout << "TCP heartbeat thread stopped" << std::endl;
    }

    // Stop RTSP read thread
    if (rtsp_thread_running_)
    {
        rtsp_thread_running_ = false;
        if (rtsp_read_thread_.joinable())
        {
            rtsp_read_thread_.join();
        }
        std::cout << "RTSP read thread stopped" << std::endl;
    }

    // Stop local recording
    if (is_local_recording_)
    {
        StopLocalRecording();
    }

    // Close TCP socket
    if (sock_fd_ >= 0)
    {
        std::lock_guard<std::mutex> lock(socket_mutex_);
        ::close(sock_fd_);
        sock_fd_ = -1;
        is_connected_ = false;
        std::cout << "Gimbal TCP connection closed" << std::endl;
    }

    // Close RTSP connection
    if (rtsp_cap_.isOpened())
    {
        std::lock_guard<std::mutex> lock(rtsp_mutex_);
        rtsp_cap_.release();
        rtsp_connected_ = false;
        std::cout << "RTSP stream connection closed" << std::endl;
    }
}

}  // namespace photo_function
