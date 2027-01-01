#pragma once
#include <cstddef>
#include <cstdint>
#include <string>
#include "fan_robot_hal/communication.hpp"

namespace fan_robot_hal {
class SerialPort {
public:
  ~SerialPort();
  SerialPort() = default;
  SerialPort(const SerialPort &) = delete;
  SerialPort &operator=(const SerialPort &) = delete;
  void open(const std::string &device, int baud);
  void close() noexcept;
  void discard_input();
  void write_all(const std::uint8_t *data, std::size_t size, Time deadline);
  std::size_t read_some(std::uint8_t *data, std::size_t size, Time deadline);
private:
  bool wait(short events, Time deadline);
  int fd_{-1};
  bool exclusive_{};
};
}
