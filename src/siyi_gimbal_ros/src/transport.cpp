#include <siyi_gimbal_ros/transport.hpp>

#include <algorithm>
#include <cerrno>
#include <cstring>
#include <stdexcept>

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <termios.h>
#include <unistd.h>

namespace siyi_gimbal_ros
{
namespace
{
void setTimeout(int fd, double timeout_sec)
{
  timeval tv;
  tv.tv_sec = static_cast<int>(timeout_sec);
  tv.tv_usec = static_cast<int>((timeout_sec - tv.tv_sec) * 1000000.0);
  setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
}

std::string errnoString(const std::string& prefix)
{
  return prefix + ": " + std::strerror(errno);
}
}  // namespace

UdpTransport::UdpTransport(std::string target_ip, int target_port, std::string bind_ip, int bind_port, double timeout_sec)
  : target_ip_(std::move(target_ip)),
    target_port_(target_port),
    bind_ip_(std::move(bind_ip)),
    bind_port_(bind_port),
    timeout_sec_(timeout_sec),
    fd_(-1)
{
}

UdpTransport::~UdpTransport()
{
  close();
}

void UdpTransport::open()
{
  close();
  fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
  if (fd_ < 0)
  {
    throw TransportError(errnoString("socket(AF_INET, SOCK_DGRAM) failed"));
  }

  setTimeout(fd_, timeout_sec_);

  if (!bind_ip_.empty() || bind_port_ != 0)
  {
    sockaddr_in bind_addr{};
    bind_addr.sin_family = AF_INET;
    bind_addr.sin_port = htons(static_cast<uint16_t>(bind_port_));
    bind_addr.sin_addr.s_addr = bind_ip_.empty() ? htonl(INADDR_ANY) : inet_addr(bind_ip_.c_str());
    if (::bind(fd_, reinterpret_cast<sockaddr*>(&bind_addr), sizeof(bind_addr)) < 0)
    {
      const auto msg = errnoString("UDP bind failed");
      close();
      throw TransportError(msg);
    }
  }
}

void UdpTransport::close()
{
  if (fd_ >= 0)
  {
    ::close(fd_);
    fd_ = -1;
  }
}

void UdpTransport::send(const std::vector<uint8_t>& data)
{
  if (fd_ < 0)
  {
    throw TransportError("UDP socket is not open");
  }

  sockaddr_in target{};
  target.sin_family = AF_INET;
  target.sin_port = htons(static_cast<uint16_t>(target_port_));
  if (::inet_aton(target_ip_.c_str(), &target.sin_addr) == 0)
  {
    throw TransportError("invalid UDP target IP: " + target_ip_);
  }

  std::lock_guard<std::mutex> lock(send_mutex_);
  const ssize_t n = ::sendto(fd_, data.data(), data.size(), 0, reinterpret_cast<sockaddr*>(&target), sizeof(target));
  if (n < 0 || static_cast<size_t>(n) != data.size())
  {
    throw TransportError(errnoString("UDP sendto failed"));
  }
}

std::vector<uint8_t> UdpTransport::recv(size_t max_bytes)
{
  if (fd_ < 0)
  {
    throw TransportError("UDP socket is not open");
  }

  std::vector<uint8_t> buf(max_bytes);
  const ssize_t n = ::recvfrom(fd_, buf.data(), buf.size(), 0, nullptr, nullptr);
  if (n < 0)
  {
    if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)
    {
      return {};
    }
    throw TransportError(errnoString("UDP recvfrom failed"));
  }
  buf.resize(static_cast<size_t>(n));
  return buf;
}

SerialTransport::SerialTransport(std::string port, int baudrate, double timeout_sec)
  : port_(std::move(port)), baudrate_(baudrate), timeout_sec_(timeout_sec), fd_(-1)
{
}

SerialTransport::~SerialTransport()
{
  close();
}

unsigned int SerialTransport::toBaudConstant(int baudrate)
{
  switch (baudrate)
  {
    case 9600: return B9600;
    case 19200: return B19200;
    case 38400: return B38400;
    case 57600: return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
#ifdef B460800
    case 460800: return B460800;
#endif
#ifdef B921600
    case 921600: return B921600;
#endif
    default: return B115200;
  }
}

void SerialTransport::open()
{
  close();
  fd_ = ::open(port_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd_ < 0)
  {
    throw TransportError(errnoString("open serial port failed"));
  }

  termios tio{};
  if (tcgetattr(fd_, &tio) != 0)
  {
    const auto msg = errnoString("tcgetattr failed");
    close();
    throw TransportError(msg);
  }

  cfmakeraw(&tio);
  const speed_t baud = static_cast<speed_t>(toBaudConstant(baudrate_));
  cfsetispeed(&tio, baud);
  cfsetospeed(&tio, baud);

  tio.c_cflag |= (CLOCAL | CREAD);
  tio.c_cflag &= ~PARENB;
  tio.c_cflag &= ~CSTOPB;
  tio.c_cflag &= ~CSIZE;
  tio.c_cflag |= CS8;
  tio.c_cc[VMIN] = 0;
  tio.c_cc[VTIME] = std::max(1, static_cast<int>(timeout_sec_ * 10.0));

  if (tcsetattr(fd_, TCSANOW, &tio) != 0)
  {
    const auto msg = errnoString("tcsetattr failed");
    close();
    throw TransportError(msg);
  }

  tcflush(fd_, TCIOFLUSH);
}

void SerialTransport::close()
{
  if (fd_ >= 0)
  {
    ::close(fd_);
    fd_ = -1;
  }
}

void SerialTransport::send(const std::vector<uint8_t>& data)
{
  if (fd_ < 0)
  {
    throw TransportError("serial port is not open");
  }
  std::lock_guard<std::mutex> lock(send_mutex_);
  size_t written = 0;
  while (written < data.size())
  {
    const ssize_t n = ::write(fd_, data.data() + written, data.size() - written);
    if (n < 0)
    {
      if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)
      {
        continue;
      }
      throw TransportError(errnoString("serial write failed"));
    }
    written += static_cast<size_t>(n);
  }
  tcdrain(fd_);
}

std::vector<uint8_t> SerialTransport::recv(size_t max_bytes)
{
  if (fd_ < 0)
  {
    throw TransportError("serial port is not open");
  }

  fd_set rfds;
  FD_ZERO(&rfds);
  FD_SET(fd_, &rfds);
  timeval tv;
  tv.tv_sec = static_cast<int>(timeout_sec_);
  tv.tv_usec = static_cast<int>((timeout_sec_ - tv.tv_sec) * 1000000.0);

  const int ret = ::select(fd_ + 1, &rfds, nullptr, nullptr, &tv);
  if (ret <= 0)
  {
    return {};
  }

  std::vector<uint8_t> buf(max_bytes);
  const ssize_t n = ::read(fd_, buf.data(), buf.size());
  if (n < 0)
  {
    if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)
    {
      return {};
    }
    throw TransportError(errnoString("serial read failed"));
  }
  buf.resize(static_cast<size_t>(n));
  return buf;
}

}  // namespace siyi_gimbal_ros
