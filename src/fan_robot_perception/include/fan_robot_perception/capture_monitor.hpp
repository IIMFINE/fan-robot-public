#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace fan_robot_perception {

struct CaptureMonitorStatus {
  std::string title{"相机标定采集"};
  std::string phase{"starting"};
  std::string message{"正在启动采集"};
  int saved{};
  int target{};
  std::uint64_t save_sequence{};
  std::string last_saved_file;
  std::string device;
  int width{};
  int height{};
  int board_columns{};
  int board_rows{};
  std::string output;
  int remaining_seconds{};
  bool finished{};
  std::string error;
};

class CaptureMonitor {
public:
  explicit CaptureMonitor(CaptureMonitorStatus initial_status);
  ~CaptureMonitor();

  CaptureMonitor(const CaptureMonitor &) = delete;
  CaptureMonitor &operator=(const CaptureMonitor &) = delete;

  bool start(int port, std::string &error);
  void stop();
  void publish_status(const CaptureMonitorStatus &status);
  void publish_preview(std::vector<unsigned char> jpeg);
  CaptureMonitorStatus status() const;
  int port() const;

private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};

} // namespace fan_robot_perception
