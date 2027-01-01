#include "fan_robot_hal/serial.hpp"
#include <cerrno>
#include <fcntl.h>
#include <poll.h>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <system_error>
#include <termios.h>
#include <unistd.h>

namespace fan_robot_hal {
namespace {
void fail(const std::string &operation) {
  throw std::system_error(errno, std::generic_category(), operation);
}
speed_t speed(int baud) {
  switch (baud) {
    case 38400: return B38400;
    case 57600: return B57600;
    case 115200: return B115200;
    case 500000: return B500000;
    case 921600: return B921600;
    case 1000000: return B1000000;
    default: throw std::invalid_argument("unsupported serial baud");
  }
}
}
SerialPort::~SerialPort() { close(); }

void SerialPort::open(const std::string &device, int baud) {
  close();
  const auto baud_value = speed(baud);
  fd_ = ::open(device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  if (fd_ < 0) fail("open " + device);
  try {
    if (flock(fd_, LOCK_EX | LOCK_NB) < 0) fail("lock " + device);
    if (ioctl(fd_, TIOCEXCL) < 0) fail("exclusively open " + device);
    exclusive_ = true;
    termios tty{};
    if (tcgetattr(fd_, &tty) < 0) fail("tcgetattr " + device);
    cfmakeraw(&tty);
    tty.c_cflag |= CLOCAL | CREAD;
    tty.c_cflag &= ~(CSTOPB | CRTSCTS);
    tty.c_cc[VMIN] = 0;
    tty.c_cc[VTIME] = 0;
    if (cfsetispeed(&tty, baud_value) < 0 || cfsetospeed(&tty, baud_value) < 0 ||
        tcsetattr(fd_, TCSANOW, &tty) < 0 || tcflush(fd_, TCIOFLUSH) < 0)
      fail("configure " + device);
  } catch (...) { close(); throw; }
}

void SerialPort::close() noexcept {
  if (fd_ >= 0) {
    if (exclusive_) ioctl(fd_, TIOCNXCL);
    ::close(fd_);
    fd_ = -1;
    exclusive_ = false;
  }
}

void SerialPort::discard_input() {
  if (fd_ < 0) throw std::runtime_error("serial port is closed");
  if (tcflush(fd_, TCIFLUSH) < 0) fail("flush serial input");
}

bool SerialPort::wait(short events, Time deadline) {
  if (fd_ < 0) throw std::runtime_error("serial port is closed");
  while (Clock::now() < deadline) {
    const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
        deadline - Clock::now()).count();
    pollfd descriptor{fd_, events, 0};
    const int result = poll(&descriptor, 1, static_cast<int>(remaining + 1));
    if (result < 0 && errno == EINTR) continue;
    if (result < 0) fail("poll serial");
    if (result == 0) return false;
    if (descriptor.revents & (POLLERR | POLLHUP | POLLNVAL))
      throw std::runtime_error("serial device disconnected");
    if (descriptor.revents & events) return true;
  }
  return false;
}

void SerialPort::write_all(const std::uint8_t *data, std::size_t size, Time deadline) {
  std::size_t offset = 0;
  while (offset < size) {
    if (!wait(POLLOUT, deadline)) throw std::runtime_error("serial write timeout");
    const auto count = ::write(fd_, data + offset, size - offset);
    if (count < 0 && (errno == EINTR || errno == EAGAIN)) continue;
    if (count < 0) fail("serial write");
    if (count == 0) throw std::runtime_error("serial write made no progress");
    offset += static_cast<std::size_t>(count);
  }
}

std::size_t SerialPort::read_some(std::uint8_t *data, std::size_t size, Time deadline) {
  while (wait(POLLIN, deadline)) {
    const auto count = ::read(fd_, data, size);
    if (count < 0 && (errno == EINTR || errno == EAGAIN)) continue;
    if (count < 0) fail("serial read");
    if (count == 0) throw std::runtime_error("serial device reached EOF");
    return static_cast<std::size_t>(count);
  }
  return 0;
}
}
