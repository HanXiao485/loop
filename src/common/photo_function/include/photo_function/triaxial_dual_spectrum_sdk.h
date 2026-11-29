#ifndef TRIAXIAL_DUAL_SPECTRUM_SDK_H
#define TRIAXIAL_DUAL_SPECTRUM_SDK_H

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
class TriaxialDualSpectrumSDK
{
public:
    /**
     * @brief Constructor
     * @param ip Camera IP address (default: "192.168.42.114")
     * @param port Camera port (default: 49125)
     * @param save_path Save path (default: "/tmp/camera_data")
     * @param enable_rtsp Enable RTSP stream (default: false)
     */
    TriaxialDualSpectrumSDK(const std::string& ip = "192.168.42.114",
                            int port = 49125,
                            const std::string& save_path = "/tmp/camera_data",
                            bool enable_rtsp = false);

    ~TriaxialDualSpectrumSDK();

    // Camera control methods
    bool TakePhoto();
    bool StartRecording();
    bool StopRecording();
    bool SetRecordResolution(int resolution);
    bool SetImageResolution(int resolution);
    bool GetRecordStatus();

    // Gimbal control methods
    bool ControlGimbalPitch(int speed);
    bool ControlGimbalYaw(int speed);
    bool ControlGimbalRoll(int speed);
    bool SetGimbalAngle(int pitch, int roll, int yaw);
    std::map<std::string, float> GetGimbalAngle();

    // Zoom control methods
    bool ZoomIn();
    bool ZoomOut();
    bool ZoomStop();

    // System methods
    bool SyncDatetime(int year, int month, int day, int hour, int minute, int second);
    bool GetSdStatus();
    int GetSdInfo();
    std::map<std::string, float> GetOsdData();

    // RTSP stream methods
    bool GetCurrentFrame(cv::Mat& frame);
    std::string TakePhotoFromStream();
    std::string StartLocalRecording();
    bool StopLocalRecording();

    bool GetConnectionStatus();
    void Close();

private:
    // Command IDs
    enum TCPMenuId
    {
        TCP_Record = 0,
        TCP_Capture = 1,
        TCP_RecordResolution = 2,
        TCP_ImageResolution = 3,
        TCP_RecordStatus = 4,
        TCP_OSDStatus = 5,
        TCP_LoopTime = 6,
        TCP_RTSPBitrate = 7,
        TCP_ISAutoRec = 8,
        TCP_SDStatus = 9,
        TCP_SDInfo = 10,
        TCP_PIPView = 11,
        TCP_YTPitch = 12,
        TCP_YTYaw = 13,
        TCP_YTRoll = 14,
        TCP_YTMode = 15,
        TCP_YTSetAngle = 16,
        TCP_SyncDatetime = 17,
        TCP_SetMirror = 18,
        TCP_SetFlip = 19,
        TCP_SetIRCamPIP = 20,
        TCP_SetIRCamColorMode = 21,
        TCP_GetOSDChunk = 22,
        TCP_SetCalibration = 23,
        TCP_SetVideoClickPos = 24,
        TCP_GetPTZData = 25,
        TCP_SetLDMIEnable = 26,
        TCP_GetLDMIData = 27,
        TCP_SetDetEnable = 28,
        TCP_SetTrackID = 29,
        TCP_GetTrackInfo = 30,
        TCP_SetZoom = 31,
        TCP_SetOSDChunk = 99,
        TCP_SWVersion = 100
    };

    // Connection parameters
    std::string ip_;
    int port_;
    int sock_fd_;
    std::atomic<bool> is_connected_;
    struct sockaddr_in server_addr_;
    std::mutex socket_mutex_;

    // RTSP stream
    bool enable_rtsp_;
    std::string rtsp_url_;
    cv::VideoCapture rtsp_cap_;
    std::atomic<bool> rtsp_connected_;
    std::string save_path_;
    cv::Mat current_frame_;
    std::mutex frame_mutex_;
    std::thread rtsp_thread_;

    // Local recording
    cv::VideoWriter local_video_writer_;
    std::atomic<bool> is_local_recording_;
    std::thread local_recording_thread_;
    std::mutex local_recording_mutex_;

    // Private methods
    bool EnsureSavePath();
    bool Connect();
    bool ConnectRtsp();
    void RtspReadLoop();
    void ReconnectRtsp();
    std::map<std::string, int> SendTcpCommand(int cmd, int option = 0);
    std::map<std::string, int> SendPtzCommand(int cmd, int pitch = 0, int roll = 0, int yaw = 0);
    void LocalRecordingLoop();
};

}  // namespace photo_function

#endif  // TRIAXIAL_DUAL_SPECTRUM_SDK_H
