#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace siyi_gimbal_ros
{

static constexpr uint16_t SIYI_STX = 0x6655;
static constexpr uint8_t CTRL_NEED_ACK = 0x01;
static constexpr uint8_t CTRL_ACK_PACK = 0x02;
static constexpr size_t MAX_DATA_LEN = 2048;

struct SiyiFrame
{
  uint8_t ctrl = 0;
  uint16_t seq = 0;
  uint8_t cmd_id = 0;
  std::vector<uint8_t> data;

  bool needAck() const { return (ctrl & CTRL_NEED_ACK) != 0; }
  bool isAck() const { return (ctrl & CTRL_ACK_PACK) != 0; }
};

uint16_t crc16CcittInit0(const uint8_t* data, size_t len);
uint16_t crc16CcittInit0(const std::vector<uint8_t>& data);
std::vector<uint8_t> buildFrame(uint8_t cmd_id,
                                const std::vector<uint8_t>& data = {},
                                uint16_t seq = 0,
                                bool need_ack = true);
std::string hexBytes(const std::vector<uint8_t>& data);
std::string hexBytes(const uint8_t* data, size_t len);

class FrameParser
{
public:
  explicit FrameParser(size_t max_data_len = MAX_DATA_LEN);
  std::vector<SiyiFrame> push(const uint8_t* data, size_t len);
  std::vector<SiyiFrame> push(const std::vector<uint8_t>& data);
  void clear();

private:
  std::vector<uint8_t> buffer_;
  size_t max_data_len_;
};

}  // namespace siyi_gimbal_ros
