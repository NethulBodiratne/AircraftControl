#include "uart.h"

#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>
#ifdef __linux__
#include <linux/serial.h>
#endif

namespace vio {

namespace {
speed_t speedOf(int baud) {
  switch (baud) {
    case 115200: return B115200;
    case 230400: return B230400;
#ifdef B460800
    case 460800: return B460800;
#endif
#ifdef B921600
    case 921600: return B921600;
#endif
    default: return 0;
  }
}
}  // namespace

bool Uart::open(const std::string& dev, int baud, std::string* err) {
  close();
  baud_ = baud;
  fd_ = ::open(dev.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  if (fd_ < 0) {
    if (err) *err = dev + ": " + std::strerror(errno);
    return false;
  }
  termios t;
  if (tcgetattr(fd_, &t) != 0) {
    // Not a terminal (a pipe in tests): use it as it is.
    return true;
  }
  cfmakeraw(&t);
  t.c_cflag |= CLOCAL | CREAD;
  t.c_cflag &= ~CRTSCTS;
  t.c_cc[VMIN] = 0;
  t.c_cc[VTIME] = 0;
  const speed_t sp = speedOf(baud);
  if (sp) {
    cfsetispeed(&t, sp);
    cfsetospeed(&t, sp);
  }
  tcsetattr(fd_, TCSANOW, &t);
#ifdef __linux__
  // Hand bytes over at once rather than after the FIFO timeout: lower,
  // steadier latency for the clock sync.
  serial_struct ss;
  if (ioctl(fd_, TIOCGSERIAL, &ss) == 0) {
    ss.flags |= ASYNC_LOW_LATENCY;
    ioctl(fd_, TIOCSSERIAL, &ss);
  }
#endif
  tcflush(fd_, TCIOFLUSH);
  return true;
}

void Uart::close() {
  if (fd_ >= 0) ::close(fd_);
  fd_ = -1;
}

long Uart::read(uint8_t* buf, size_t cap) {
  const ssize_t n = ::read(fd_, buf, cap);
  if (n < 0) return (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) ? 0 : -1;
  return n;
}

bool Uart::write(const uint8_t* buf, size_t n) {
  size_t done = 0;
  int spins = 0;
  while (done < n) {
    const ssize_t k = ::write(fd_, buf + done, n - done);
    if (k > 0) {
      done += static_cast<size_t>(k);
      continue;
    }
    if (k < 0 && errno != EAGAIN && errno != EINTR) return false;
    if (++spins > 50) return false;  // the link is stuck: drop the frame
    usleep(200);
  }
  return true;
}

}  // namespace vio
