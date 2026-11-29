#include <siyi_gimbal_ros/protocol.hpp>

#include <algorithm>
#include <cstdio>
#include <iterator>
#include <sstream>
#include <stdexcept>

namespace siyi_gimbal_ros
{
namespace
{
uint16_t readLe16(const uint8_t* p)
{
  return static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
}

void appendLe16(std::vector<uint8_t>& out, uint16_t v)
{
  out.push_back(static_cast<uint8_t>(v & 0xFF));
  out.push_back(static_cast<uint8_t>((v >> 8) & 0xFF));
}
}  // namespace

uint16_t crc16CcittInit0(const uint8_t* data, size_t len)
{
  uint16_t crc = 0;
  for (size_t i = 0; i < len; ++i)
  {
    crc ^= static_cast<uint16_t>(data[i]) << 8;
    for (int bit = 0; bit < 8; ++bit)
    {
      if (crc & 0x8000)
      {
        crc = static_cast<uint16_t>((crc << 1) ^ 0x1021);
      }
      else
      {
        crc = static_cast<uint16_t>(crc << 1);
      }
    }
  }
  return crc;
}

uint16_t crc16CcittInit0(const std::vector<uint8_t>& data)
{
  return crc16CcittInit0(data.data(), data.size());
}

std::vector<uint8_t> buildFrame(uint8_t cmd_id, const std::vector<uint8_t>& data, uint16_t seq, bool need_ack)
{
  if (data.size() > MAX_DATA_LEN)
  {
    throw std::runtime_error("SIYI payload too large");
  }

  std::vector<uint8_t> out;
  out.reserve(8 + data.size() + 2);
  appendLe16(out, SIYI_STX);
  out.push_back(need_ack ? CTRL_NEED_ACK : 0x00);
  appendLe16(out, static_cast<uint16_t>(data.size()));
  appendLe16(out, seq);
  out.push_back(cmd_id);
  out.insert(out.end(), data.begin(), data.end());
  const uint16_t crc = crc16CcittInit0(out);
  appendLe16(out, crc);
  return out;
}

std::string hexBytes(const std::vector<uint8_t>& data)
{
  return hexBytes(data.data(), data.size());
}

std::string hexBytes(const uint8_t* data, size_t len)
{
  std::ostringstream oss;
  char buf[4];
  for (size_t i = 0; i < len; ++i)
  {
    std::snprintf(buf, sizeof(buf), "%02X", data[i]);
    if (i)
    {
      oss << ' ';
    }
    oss << buf;
  }
  return oss.str();
}

FrameParser::FrameParser(size_t max_data_len) : max_data_len_(max_data_len) {}

void FrameParser::clear()
{
  buffer_.clear();
}

std::vector<SiyiFrame> FrameParser::push(const std::vector<uint8_t>& data)
{
  return push(data.data(), data.size());
}

std::vector<SiyiFrame> FrameParser::push(const uint8_t* data, size_t len)
{
  std::vector<SiyiFrame> frames;
  if (data == nullptr || len == 0)
  {
    return frames;
  }

  buffer_.insert(buffer_.end(), data, data + len);

  while (true)
  {
    auto it = buffer_.end();
    for (auto scan = buffer_.begin(); scan != buffer_.end(); ++scan)
    {
      if (*scan == 0x55 && std::next(scan) != buffer_.end() && *std::next(scan) == 0x66)
      {
        it = scan;
        break;
      }
    }
    if (it == buffer_.end())
    {
      if (!buffer_.empty() && buffer_.back() == 0x55)
      {
        buffer_.assign(1, 0x55);
      }
      else
      {
        buffer_.clear();
      }
      break;
    }

    if (it != buffer_.begin())
    {
      buffer_.erase(buffer_.begin(), it);
    }

    if (buffer_.size() < 10)
    {
      break;
    }

    const uint16_t data_len = readLe16(&buffer_[3]);
    if (data_len > max_data_len_)
    {
      buffer_.erase(buffer_.begin());
      continue;
    }

    const size_t frame_len = 8 + static_cast<size_t>(data_len) + 2;
    if (buffer_.size() < frame_len)
    {
      break;
    }

    std::vector<uint8_t> raw(buffer_.begin(), buffer_.begin() + static_cast<std::ptrdiff_t>(frame_len));
    buffer_.erase(buffer_.begin(), buffer_.begin() + static_cast<std::ptrdiff_t>(frame_len));

    const uint16_t crc_rx = readLe16(&raw[frame_len - 2]);
    const uint16_t crc_calc = crc16CcittInit0(raw.data(), frame_len - 2);
    if (crc_rx != crc_calc)
    {
      continue;
    }

    SiyiFrame frame;
    frame.ctrl = raw[2];
    frame.seq = readLe16(&raw[5]);
    frame.cmd_id = raw[7];
    frame.data.assign(raw.begin() + 8, raw.end() - 2);
    frames.push_back(frame);
  }

  return frames;
}

}  // namespace siyi_gimbal_ros
