// Raw, non-blocking POSIX serial port (8N1, no flow control) for the mainboard.

#pragma once

#include <string>

#include "ugv_hoverboard_hardware/link.hpp"

namespace ugv_hoverboard_hardware
{

class SerialPort : public Port
{
public:
  SerialPort() = default;
  ~SerialPort() override;
  SerialPort(const SerialPort &) = delete;
  SerialPort & operator=(const SerialPort &) = delete;

  // Throws std::runtime_error with the reason (missing device, permissions, baud).
  void open(const std::string & device, int baudrate);
  void close();
  bool is_open() const {return fd_ >= 0;}
  // Waits up to timeout_ms for input; returns true if there is some.
  bool wait_readable(int timeout_ms) const;

  long read(uint8_t * buf, size_t len) override;
  bool write(const uint8_t * buf, size_t len) override;

private:
  int fd_ = -1;
};

}  // namespace ugv_hoverboard_hardware
