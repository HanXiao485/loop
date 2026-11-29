#pragma once

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <siyi_gimbal_ros/protocol.hpp>
#include <siyi_gimbal_ros/transport.hpp>

namespace siyi_gimbal_ros
{

// Command IDs used by this ROS driver.
static constexpr uint8_t CMD_FIRMWARE_VERSION = 0x01;
static constexpr uint8_t CMD_HARDWARE_ID = 0x02;
static constexpr uint8_t CMD_CURRENT_MODE = 0x19;
static constexpr uint8_t CMD_AUTO_FOCUS = 0x04;
static constexpr uint8_t CMD_MANUAL_ZOOM = 0x05;
static constexpr uint8_t CMD_MANUAL_FOCUS = 0x06;
static constexpr uint8_t CMD_GIMBAL_TURN = 0x07;
static constexpr uint8_t CMD_CENTER = 0x08;
static constexpr uint8_t CMD_CONFIG = 0x0A;
static constexpr uint8_t CMD_FEEDBACK = 0x0B;
static constexpr uint8_t CMD_CAMERA_FUNC = 0x0C;
static constexpr uint8_t CMD_ATTITUDE = 0x0D;
static constexpr uint8_t CMD_SET_ANGLE = 0x0E;
static constexpr uint8_t CMD_ABSOLUTE_ZOOM = 0x0F;
static constexpr uint8_t CMD_ZOOM_MAX = 0x16;
static constexpr uint8_t CMD_ZOOM_CURRENT = 0x18;
static constexpr uint8_t CMD_SET_UTC = 0x30;
static constexpr uint8_t CMD_GIMBAL_STREAM = 0x25;

static constexpr uint8_t DATA_STREAM_ATTITUDE = 1;
static constexpr uint8_t DATA_STREAM_LASER = 2;

struct Attitude
{
  double yaw = 0.0;
  double pitch = 0.0;
  double roll = 0.0;
  double yaw_velocity = 0.0;
  double pitch_velocity = 0.0;
  double roll_velocity = 0.0;
};

struct ConfigStatus
{
  bool hdr_enabled = false;
  uint8_t record_status = 0;
  uint8_t motion_mode = 0;
  uint8_t mounting_dir = 0;
  uint8_t video_output = 255;
};

struct SetAngleResult
{
  double yaw = 0.0;
  double pitch = 0.0;
  double roll = 0.0;
};

std::string modeText(uint8_t mode);
std::string recordStatusText(uint8_t status);
std::string mountingDirText(uint8_t dir);
std::string videoOutputText(uint8_t output);

class PendingRequest
{
public:
  PendingRequest(uint16_t seq_in, uint8_t cmd_id_in) : seq(seq_in), cmd_id(cmd_id_in) {}
  uint16_t seq;
  uint8_t cmd_id;
  bool done = false;
  SiyiFrame frame;
  std::mutex mutex;
  std::condition_variable cv;
};

class SiyiClient
{
public:
  using Callback = std::function<void(const SiyiFrame&)>;

  SiyiClient(std::unique_ptr<BaseTransport> transport, double timeout_sec = 0.5, bool debug = false);
  ~SiyiClient();

  void open();
  void close();
  void addCallback(uint8_t cmd_id, Callback cb);

  uint16_t send(uint8_t cmd_id, const std::vector<uint8_t>& data = {}, bool need_ack = true);
  SiyiFrame request(uint8_t cmd_id, const std::vector<uint8_t>& data = {}, double timeout_sec = -1.0);

  Attitude getAttitude();
  ConfigStatus getConfig();
  int getCurrentMode();
  bool autoFocus(int x = -1, int y = -1);
  double manualZoom(int direction);
  bool absoluteZoom(double zoom);
  double getCurrentZoom();
  double getMaxZoom();
  bool manualFocus(int direction);
  bool turn(int yaw_speed, int pitch_speed);
  bool center();
  void cameraFunction(uint8_t func_type);
  void takePhoto();
  void toggleRecord();
  void setMode(uint8_t mode);
  SetAngleResult setAngle(double yaw_deg, double pitch_deg);
  int setGimbalStream(uint8_t data_type = DATA_STREAM_ATTITUDE, int freq_hz = 10);
  bool setUtcNow();

  static Attitude parseAttitude(const std::vector<uint8_t>& data);
  static SetAngleResult parseSetAngleAck(const std::vector<uint8_t>& data);
  static ConfigStatus parseConfig(const std::vector<uint8_t>& data);
  static bool parseU8Success(const std::vector<uint8_t>& data);
  static double parseZoom(const std::vector<uint8_t>& data);

  std::string lastRxHex() const;
  std::string lastTxHex() const;
  double lastFrameUnixTime() const;

private:
  uint16_t nextSeq();
  void readLoop();

  std::unique_ptr<BaseTransport> transport_;
  double timeout_sec_;
  bool debug_;
  FrameParser parser_;

  uint16_t seq_;
  mutable std::mutex seq_mutex_;

  // SIYI UDP firmware seen on ZR10/ZR-series may not echo request SEQ in ACK.
  // Serialize request/ACK transactions so fallback matching by CMD_ID cannot steal another request's ACK.
  std::mutex request_mutex_;

  std::map<uint16_t, std::shared_ptr<PendingRequest>> pending_;
  mutable std::mutex pending_mutex_;

  std::map<uint8_t, std::vector<Callback>> callbacks_;
  mutable std::mutex callbacks_mutex_;

  std::atomic<bool> running_;
  std::thread thread_;

  mutable std::mutex state_mutex_;
  double last_frame_unix_time_;
  std::string last_rx_hex_;
  std::string last_tx_hex_;
};

}  // namespace siyi_gimbal_ros
