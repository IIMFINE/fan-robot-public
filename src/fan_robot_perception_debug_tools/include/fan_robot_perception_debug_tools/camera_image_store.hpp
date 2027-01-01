#pragma once

#include <chrono>
#include <cstdint>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

namespace fan_robot_perception_debug_tools {

struct CameraImageSnapshot {
  std::vector<unsigned char> jpeg;
  std::uint64_t version{};
  std::uint64_t received_images{};
  std::uint64_t rejected_images{};
  std::optional<double> age_ms;
  std::string last_error;
};

class CameraImageStore {
public:
  using Clock = std::chrono::steady_clock;

  bool publish(std::vector<unsigned char> jpeg,
               Clock::time_point received_at = Clock::now());
  void record_error(std::string error);
  CameraImageSnapshot snapshot(Clock::time_point now = Clock::now()) const;

private:
  mutable std::mutex mutex_;
  std::vector<unsigned char> jpeg_;
  std::uint64_t version_{};
  std::uint64_t received_images_{};
  std::uint64_t rejected_images_{};
  std::optional<Clock::time_point> last_received_at_;
  std::string last_error_;
};

nlohmann::json camera_snapshot_json(const CameraImageSnapshot &snapshot);

} // namespace fan_robot_perception_debug_tools
