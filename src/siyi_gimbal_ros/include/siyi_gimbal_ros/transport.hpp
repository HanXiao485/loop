#pragma once

#include <cstdint>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

namespace siyi_gimbal_ros
{

class TransportError : public std::runtime_error
{
public:
  explicit TransportError(const std::string& what) : std::runtime_error(what) {}
};

class BaseTransport
{
public:
  virtual ~BaseTransport() = default;
  virtual void open() = 0;
  virtual void close() = 0;
  virtual void send(const std::vector<uint8_t>& data) = 0;
  virtual std::vector<uint8_t> recv(size_t max_bytes = 4096) = 0;
};

class UdpTransport : public BaseTransport
{
public:
  UdpTransport(std::string target_ip = "192.168.144.25",
               int target_port = 37260,
               std::string bind_ip = "",
               int bind_port = 0,
               double timeout_sec = 0.05);
  ~UdpTransport() override;

  void open() override;
  void close() override;
  void send(const std::vector<uint8_t>& data) override;
  std::vector<uint8_t> recv(size_t max_bytes = 4096) override;

private:
  std::string target_ip_;
  int target_port_;
  std::string bind_ip_;
  int bind_port_;
  double timeout_sec_;
  int fd_;
  std::mutex send_mutex_;
};

class SerialTransport : public BaseTransport
{
public:
  SerialTransport(std::string port = "/dev/ttyUSB0", int baudrate = 115200, double timeout_sec = 0.05);
  ~SerialTransport() override;

  void open() override;
  void close() override;
  void send(const std::vector<uint8_t>& data) override;
  std::vector<uint8_t> recv(size_t max_bytes = 4096) override;

private:
  static unsigned int toBaudConstant(int baudrate);

  std::string port_;
  int baudrate_;
  double timeout_sec_;
  int fd_;
  std::mutex send_mutex_;
};

}  // namespace siyi_gimbal_ros
