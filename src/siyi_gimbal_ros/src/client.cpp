#include <siyi_gimbal_ros/client.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <ctime>
#include <cstdio>
#include <limits>
#include <iomanip>
#include <sstream>
#include <stdexcept>

namespace siyi_gimbal_ros
{
namespace
{
int16_t readLeI16(const std::vector<uint8_t>& d, size_t off)
{
  if (off + 1 >= d.size())
  {
    throw std::runtime_error("readLeI16 out of range");
  }
  const uint16_t u = static_cast<uint16_t>(d[off]) | (static_cast<uint16_t>(d[off + 1]) << 8);
  return static_cast<int16_t>(u);
}

uint16_t readLeU16(const std::vector<uint8_t>& d, size_t off)
{
  if (off + 1 >= d.size())
  {
    throw std::runtime_error("readLeU16 out of range");
  }
  return static_cast<uint16_t>(d[off]) | (static_cast<uint16_t>(d[off + 1]) << 8);
}

void appendU8(std::vector<uint8_t>& out, uint8_t v)
{
  out.push_back(v);
}

void appendI8(std::vector<uint8_t>& out, int8_t v)
{
  out.push_back(static_cast<uint8_t>(v));
}

void appendLeU16(std::vector<uint8_t>& out, uint16_t v)
{
  out.push_back(static_cast<uint8_t>(v & 0xFF));
  out.push_back(static_cast<uint8_t>((v >> 8) & 0xFF));
}

void appendLeI16(std::vector<uint8_t>& out, int16_t v)
{
  appendLeU16(out, static_cast<uint16_t>(v));
}

void appendLeU64(std::vector<uint8_t>& out, uint64_t v)
{
  for (int i = 0; i < 8; ++i)
  {
    out.push_back(static_cast<uint8_t>((v >> (8 * i)) & 0xFF));
  }
}

std::string timeoutMessage(uint8_t cmd_id, uint16_t seq)
{
  std::ostringstream oss;
  oss << "timeout waiting for cmd 0x" << std::uppercase << std::hex << std::setw(2) << std::setfill('0')
      << static_cast<int>(cmd_id) << std::dec << " seq " << seq;
  return oss.str();
}

uint8_t freqToCode(int freq_hz)
{
  switch (freq_hz)
  {
    case 0: return 0;
    case 2: return 1;
    case 4: return 2;
    case 5: return 3;
    case 10: return 4;
    case 20: return 5;
    case 50: return 6;
    case 100: return 7;
    default:
      throw std::runtime_error("freq_hz must be one of 0, 2, 4, 5, 10, 20, 50, 100");
  }
}
}  // namespace

std::string modeText(uint8_t mode)
{
  switch (mode)
  {
    case 0: return "lock";
    case 1: return "follow";
    case 2: return "fpv";
    default: return "unknown";
  }
}

std::string recordStatusText(uint8_t status)
{
  switch (status)
  {
    case 0: return "not_recording";
    case 1: return "recording";
    case 2: return "no_tf_card";
    case 3: return "recording_data_loss_check_tf_card";
    default: return "unknown";
  }
}

std::string mountingDirText(uint8_t dir)
{
  switch (dir)
  {
    case 0: return "reserved";
    case 1: return "normal";
    case 2: return "inverted";
    default: return "unknown";
  }
}

std::string videoOutputText(uint8_t output)
{
  switch (output)
  {
    case 0: return "hdmi_on_cvbs_off";
    case 1: return "hdmi_off_cvbs_on";
    case 255: return "not_reported";
    default: return "unknown";
  }
}

SiyiClient::SiyiClient(std::unique_ptr<BaseTransport> transport, double timeout_sec, bool debug)
  : transport_(std::move(transport)),
    timeout_sec_(timeout_sec),
    debug_(debug),
    seq_(0),
    running_(false),
    last_frame_unix_time_(0.0)
{
  if (!transport_)
  {
    throw std::runtime_error("SiyiClient requires a transport");
  }
}

SiyiClient::~SiyiClient()
{
  close();
}

void SiyiClient::open()
{
  transport_->open();
  running_.store(true);
  thread_ = std::thread(&SiyiClient::readLoop, this);
}

void SiyiClient::close()
{
  const bool was_running = running_.exchange(false);
  try
  {
    transport_->close();
  }
  catch (...)
  {
  }
  if (was_running && thread_.joinable())
  {
    thread_.join();
  }
  else if (thread_.joinable())
  {
    thread_.join();
  }
}

void SiyiClient::addCallback(uint8_t cmd_id, Callback cb)
{
  std::lock_guard<std::mutex> lock(callbacks_mutex_);
  callbacks_[cmd_id].push_back(std::move(cb));
}

uint16_t SiyiClient::nextSeq()
{
  std::lock_guard<std::mutex> lock(seq_mutex_);
  seq_ = static_cast<uint16_t>((seq_ + 1) & 0xFFFF);
  return seq_;
}

uint16_t SiyiClient::send(uint8_t cmd_id, const std::vector<uint8_t>& data, bool need_ack)
{
  const uint16_t seq = nextSeq();
  const auto packet = buildFrame(cmd_id, data, seq, need_ack);
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    last_tx_hex_ = hexBytes(packet);
  }
  if (debug_)
  {
    std::printf("SIYI TX: %s\n", hexBytes(packet).c_str());
  }
  transport_->send(packet);
  return seq;
}

SiyiFrame SiyiClient::request(uint8_t cmd_id, const std::vector<uint8_t>& data, double timeout_sec)
{
  // See client.hpp: this lock is important for firmware that does not echo request SEQ.
  std::lock_guard<std::mutex> tx_lock(request_mutex_);

  const uint16_t seq = nextSeq();
  auto pending = std::make_shared<PendingRequest>(seq, cmd_id);
  {
    std::lock_guard<std::mutex> lock(pending_mutex_);
    pending_[seq] = pending;
  }

  try
  {
    const auto packet = buildFrame(cmd_id, data, seq, true);
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      last_tx_hex_ = hexBytes(packet);
    }
    if (debug_)
    {
      std::printf("SIYI TX: %s\n", hexBytes(packet).c_str());
    }
    transport_->send(packet);

    const double wait_sec = timeout_sec < 0.0 ? timeout_sec_ : timeout_sec;
    std::unique_lock<std::mutex> lock(pending->mutex);
    const bool ok = pending->cv.wait_for(lock, std::chrono::duration<double>(wait_sec), [&pending]() { return pending->done; });
    if (!ok)
    {
      throw std::runtime_error(timeoutMessage(cmd_id, seq));
    }
    return pending->frame;
  }
  catch (...)
  {
    std::lock_guard<std::mutex> lock(pending_mutex_);
    pending_.erase(seq);
    throw;
  }
}

void SiyiClient::readLoop()
{
  while (running_.load())
  {
    std::vector<uint8_t> chunk;
    try
    {
      chunk = transport_->recv(4096);
    }
    catch (...)
    {
      if (running_.load())
      {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
      }
      continue;
    }

    if (chunk.empty())
    {
      continue;
    }

    for (const auto& frame : parser_.push(chunk))
    {
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        last_frame_unix_time_ = std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
        last_rx_hex_ = hexBytes(buildFrame(frame.cmd_id, frame.data, frame.seq, frame.needAck()));
      }

      if (debug_)
      {
        std::printf("SIYI RX: cmd=0x%02X seq=%u len=%zu data=%s\n", frame.cmd_id, frame.seq, frame.data.size(),
                    hexBytes(frame.data).c_str());
      }

      bool handled = false;
      {
        std::shared_ptr<PendingRequest> req;
        std::lock_guard<std::mutex> lock(pending_mutex_);
        auto it = pending_.find(frame.seq);
        if (it != pending_.end() && it->second->cmd_id == frame.cmd_id)
        {
          req = it->second;
        }
        else
        {
          for (const auto& kv : pending_)
          {
            if (kv.second->cmd_id == frame.cmd_id)
            {
              req = kv.second;
              break;
            }
          }
        }

        if (req)
        {
          {
            std::lock_guard<std::mutex> req_lock(req->mutex);
            req->frame = frame;
            req->done = true;
          }
          pending_.erase(req->seq);
          req->cv.notify_all();
          handled = true;
        }
      }

      if (!handled)
      {
        std::vector<Callback> cbs;
        {
          std::lock_guard<std::mutex> lock(callbacks_mutex_);
          auto it = callbacks_.find(frame.cmd_id);
          if (it != callbacks_.end())
          {
            cbs = it->second;
          }
        }
        for (const auto& cb : cbs)
        {
          try
          {
            cb(frame);
          }
          catch (...)
          {
          }
        }
      }
    }
  }
}

Attitude SiyiClient::parseAttitude(const std::vector<uint8_t>& data)
{
  if (data.size() < 12)
  {
    throw std::runtime_error("attitude ACK too short: " + std::to_string(data.size()) + " bytes");
  }
  Attitude att;
  att.yaw = readLeI16(data, 0) / 10.0;
  att.pitch = readLeI16(data, 2) / 10.0;
  att.roll = readLeI16(data, 4) / 10.0;
  att.yaw_velocity = readLeI16(data, 6) / 10.0;
  att.pitch_velocity = readLeI16(data, 8) / 10.0;
  att.roll_velocity = readLeI16(data, 10) / 10.0;
  return att;
}

SetAngleResult SiyiClient::parseSetAngleAck(const std::vector<uint8_t>& data)
{
  if (data.size() < 6)
  {
    throw std::runtime_error("set-angle ACK too short: " + std::to_string(data.size()) + " bytes");
  }
  SetAngleResult res;
  res.yaw = readLeI16(data, 0) / 10.0;
  res.pitch = readLeI16(data, 2) / 10.0;
  res.roll = readLeI16(data, 4) / 10.0;
  return res;
}

ConfigStatus SiyiClient::parseConfig(const std::vector<uint8_t>& data)
{
  if (data.size() < 6)
  {
    throw std::runtime_error("config ACK too short: " + std::to_string(data.size()) + " bytes");
  }
  ConfigStatus st;
  st.hdr_enabled = data[1] != 0;
  st.record_status = data[3];
  st.motion_mode = data[4];
  st.mounting_dir = data[5];
  st.video_output = data.size() >= 7 ? data[6] : 255;
  return st;
}

bool SiyiClient::parseU8Success(const std::vector<uint8_t>& data)
{
  return !data.empty() && data[0] == 1;
}

double SiyiClient::parseZoom(const std::vector<uint8_t>& data)
{
  if (data.size() < 2)
  {
    throw std::runtime_error("zoom ACK too short: " + std::to_string(data.size()) + " bytes");
  }
  return static_cast<double>(data[0]) + static_cast<double>(data[1]) / 10.0;
}

Attitude SiyiClient::getAttitude()
{
  return parseAttitude(request(CMD_ATTITUDE).data);
}

ConfigStatus SiyiClient::getConfig()
{
  return parseConfig(request(CMD_CONFIG).data);
}

int SiyiClient::getCurrentMode()
{
  const auto frame = request(CMD_CURRENT_MODE);
  if (frame.data.empty())
  {
    throw std::runtime_error("current-mode ACK empty");
  }
  return frame.data[0];
}

bool SiyiClient::autoFocus(int x, int y)
{
  std::vector<uint8_t> payload;
  appendU8(payload, 1);
  if (x >= 0 && y >= 0)
  {
    appendLeU16(payload, static_cast<uint16_t>(x));
    appendLeU16(payload, static_cast<uint16_t>(y));
  }
  return parseU8Success(request(CMD_AUTO_FOCUS, payload).data);
}

double SiyiClient::manualZoom(int direction)
{
  direction = std::max(-1, std::min(1, direction));
  std::vector<uint8_t> payload;
  appendI8(payload, static_cast<int8_t>(direction));
  const auto frame = request(CMD_MANUAL_ZOOM, payload);
  if (frame.data.size() >= 2)
  {
    return readLeU16(frame.data, 0) / 10.0;
  }
  return std::numeric_limits<double>::quiet_NaN();
}

bool SiyiClient::absoluteZoom(double zoom)
{
  zoom = std::max(1.0, std::min(30.9, zoom));
  int integer = static_cast<int>(std::floor(zoom));
  int decimal = static_cast<int>(std::round((zoom - integer) * 10.0));
  if (decimal >= 10)
  {
    ++integer;
    decimal = 0;
  }
  std::vector<uint8_t> payload;
  appendU8(payload, static_cast<uint8_t>(integer));
  appendU8(payload, static_cast<uint8_t>(decimal));
  return parseU8Success(request(CMD_ABSOLUTE_ZOOM, payload).data);
}

double SiyiClient::getCurrentZoom()
{
  return parseZoom(request(CMD_ZOOM_CURRENT).data);
}

double SiyiClient::getMaxZoom()
{
  return parseZoom(request(CMD_ZOOM_MAX).data);
}

bool SiyiClient::manualFocus(int direction)
{
  direction = std::max(-1, std::min(1, direction));
  std::vector<uint8_t> payload;
  appendI8(payload, static_cast<int8_t>(direction));
  return parseU8Success(request(CMD_MANUAL_FOCUS, payload).data);
}

bool SiyiClient::turn(int yaw_speed, int pitch_speed)
{
  yaw_speed = std::max(-100, std::min(100, yaw_speed));
  pitch_speed = std::max(-100, std::min(100, pitch_speed));
  std::vector<uint8_t> payload;
  appendI8(payload, static_cast<int8_t>(yaw_speed));
  appendI8(payload, static_cast<int8_t>(pitch_speed));
  return parseU8Success(request(CMD_GIMBAL_TURN, payload).data);
}

bool SiyiClient::center()
{
  std::vector<uint8_t> payload;
  appendU8(payload, 1);
  return parseU8Success(request(CMD_CENTER, payload).data);
}

void SiyiClient::cameraFunction(uint8_t func_type)
{
  std::vector<uint8_t> payload;
  appendU8(payload, func_type);
  send(CMD_CAMERA_FUNC, payload, true);
}

void SiyiClient::takePhoto()
{
  cameraFunction(0);
}

void SiyiClient::toggleRecord()
{
  cameraFunction(2);
}

void SiyiClient::setMode(uint8_t mode)
{
  if (mode > 2)
  {
    throw std::runtime_error("mode must be 0(lock), 1(follow), or 2(FPV)");
  }
  cameraFunction(static_cast<uint8_t>(mode + 3));
}

SetAngleResult SiyiClient::setAngle(double yaw_deg, double pitch_deg)
{
  const int16_t yaw_raw = static_cast<int16_t>(std::lround(yaw_deg * 10.0));
  const int16_t pitch_raw = static_cast<int16_t>(std::lround(pitch_deg * 10.0));
  std::vector<uint8_t> payload;
  appendLeI16(payload, yaw_raw);
  appendLeI16(payload, pitch_raw);
  return parseSetAngleAck(request(CMD_SET_ANGLE, payload).data);
}

int SiyiClient::setGimbalStream(uint8_t data_type, int freq_hz)
{
  std::vector<uint8_t> payload;
  appendU8(payload, data_type);
  appendU8(payload, freqToCode(freq_hz));
  const auto frame = request(CMD_GIMBAL_STREAM, payload);
  if (frame.data.empty())
  {
    throw std::runtime_error("stream ACK empty");
  }
  return frame.data[0];
}

bool SiyiClient::setUtcNow()
{
  const uint64_t timestamp_us = static_cast<uint64_t>(std::time(nullptr)) * 1000000ULL;
  std::vector<uint8_t> payload;
  appendLeU64(payload, timestamp_us);
  return parseU8Success(request(CMD_SET_UTC, payload).data);
}

std::string SiyiClient::lastRxHex() const
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  return last_rx_hex_;
}

std::string SiyiClient::lastTxHex() const
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  return last_tx_hex_;
}

double SiyiClient::lastFrameUnixTime() const
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  return last_frame_unix_time_;
}

}  // namespace siyi_gimbal_ros
