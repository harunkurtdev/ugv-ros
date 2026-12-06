#include "ugv_hoverboard_hardware/serial_port.hpp"

#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <stdexcept>

namespace ugv_hoverboard_hardware
{

namespace
{

speed_t to_speed(int baudrate)
{
  switch (baudrate) {
    case 9600: return B9600;
    case 19200: return B19200;
    case 38400: return B38400;
    case 57600: return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
    case 460800: return B460800;
    case 921600: return B921600;
    default:
      throw std::runtime_error("unsupported baudrate " + std::to_string(baudrate));
  }
}

}  // namespace

SerialPort::~SerialPort()
{
  close();
}

void SerialPort::open(const std::string & device, int baudrate)
{
  close();
  const speed_t speed = to_speed(baudrate);
  fd_ = ::open(device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd_ < 0) {
    throw std::runtime_error("cannot open " + device + ": " + std::strerror(errno) +
            (errno == EACCES ? " (add the user to the dialout group, or run as root)" : ""));
  }
  termios tio{};
  if (tcgetattr(fd_, &tio) != 0) {
    const std::string reason = std::strerror(errno);
    close();
    throw std::runtime_error("tcgetattr " + device + ": " + reason);
  }
  cfmakeraw(&tio);
  tio.c_cflag |= CLOCAL | CREAD;
  tio.c_cflag &= ~(CSTOPB | CRTSCTS | PARENB);
  tio.c_cc[VMIN] = 0;
  tio.c_cc[VTIME] = 0;
  cfsetispeed(&tio, speed);
  cfsetospeed(&tio, speed);
  if (tcsetattr(fd_, TCSANOW, &tio) != 0) {
    const std::string reason = std::strerror(errno);
    close();
    throw std::runtime_error("tcsetattr " + device + ": " + reason);
  }
  tcflush(fd_, TCIOFLUSH);
}

void SerialPort::close()
{
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

bool SerialPort::wait_readable(int timeout_ms) const
{
  if (fd_ < 0) {
    return false;
  }
  pollfd p{fd_, POLLIN, 0};
  return ::poll(&p, 1, timeout_ms) > 0 && (p.revents & POLLIN);
}

long SerialPort::read(uint8_t * buf, size_t len)
{
  if (fd_ < 0) {
    return -1;
  }
  const ssize_t n = ::read(fd_, buf, len);
  if (n < 0) {
    return (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) ? 0 : -1;
  }
  return static_cast<long>(n);
}

bool SerialPort::write(const uint8_t * buf, size_t len)
{
  if (fd_ < 0) {
    return false;
  }
  const ssize_t n = ::write(fd_, buf, len);
  return n == static_cast<ssize_t>(len);
}

}  // namespace ugv_hoverboard_hardware
