// uart.h - Raw serial port to the flight computer (Linux termios).
#pragma once
#include <cstddef>
#include <cstdint>
#include <string>

namespace vio {

class Uart {
 public:
  ~Uart() { close(); }
  bool open(const std::string& dev, int baud, std::string* err);
  void close();
  int fd() const { return fd_; }
  // Non-blocking: returns bytes read (0 = nothing), -1 on error.
  long read(uint8_t* buf, size_t cap);
  // Writes all of it (blocking briefly if the kernel buffer is full).
  bool write(const uint8_t* buf, size_t n);
  // Seconds per byte on the wire (10 bits per byte).
  double byteTime() const { return 10.0 / baud_; }

 private:
  int fd_ = -1;
  int baud_ = 460800;
};

}  // namespace vio
