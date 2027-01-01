#pragma once

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include <nlohmann/json.hpp>

namespace fan_robot_perception_debug_tools {

struct HistoryPoint {
  std::uint64_t sequence{};
  std::array<double, 3> position{};
  bool observed{};
};

struct ObservationSnapshot {
  std::optional<nlohmann::json> latest;
  std::vector<HistoryPoint> history;
  std::uint64_t accepted_samples{};
  std::uint64_t rejected_samples{};
  double receive_rate_hz{};
  std::optional<double> transport_age_ms;
  std::string last_error;
};

class ObservationStore {
public:
  using Clock = std::chrono::steady_clock;

  explicit ObservationStore(std::size_t history_limit);

  bool ingest(std::string_view payload,
              Clock::time_point received_at = Clock::now());
  bool ingest_messagepack(std::string_view payload,
                          Clock::time_point received_at = Clock::now());
  ObservationSnapshot snapshot(Clock::time_point now = Clock::now()) const;

private:
  bool ingest_decoded(nlohmann::json message, Clock::time_point received_at);
  void record_rejection(const std::string &error);

  mutable std::mutex mutex_;
  std::size_t history_limit_;
  std::optional<nlohmann::json> latest_;
  std::deque<HistoryPoint> history_;
  std::uint64_t accepted_samples_{};
  std::uint64_t rejected_samples_{};
  double receive_rate_hz_{};
  std::optional<Clock::time_point> last_received_at_;
  std::string last_error_;
};

nlohmann::json snapshot_json(const ObservationSnapshot &snapshot,
                             double stale_after_ms, const std::string &key);

} // namespace fan_robot_perception_debug_tools
