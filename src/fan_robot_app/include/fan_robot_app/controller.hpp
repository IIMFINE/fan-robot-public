#pragma once

#include <mutex>
#include <optional>

#include "fan_robot_app/types.hpp"

namespace fan_robot_app {

// Owns the application lifecycle. Transport callbacks only cache validated
// samples; all state transitions and output arbitration happen in tick().
class AppController {
public:
  explicit AppController(AppConfig config, std::string stream_id = new_stream_id());

  bool submit(const Json &command, Time now);
  bool submit_hal_state(const Json &state, Time now);
  bool submit_perception_state(const Json &state, Time now);
  bool submit_observation(const Json &observation, Time now);
  bool request_state(std::string_view requested, Time now,
                     std::string *transition_id = nullptr);

  Json tick(Time now);
  Json perception_control(Time now) const;
  Json robot_state(Time now) const;
  Json snapshot(Time now) const;
  void invalidate();

private:
  enum class Phase { Startup, Activating, Ready, Tracking, Closing, Closed, Fault };

  static std::string phase_name(Phase phase);
  static Json empty_hal_command();
  static bool finite_age(const Json &message, std::string_view age_field,
                         std::chrono::milliseconds maximum, Time received,
                         Time now);
  bool cache_envelope(StreamGuard &guard, const Json &message, Time now,
                      bool require_enabled = true);
  bool hardware_ready(Time now) const;
  bool perception_ready(Time now) const;
  bool observation_ready(Time now);
  bool candidate_ready(Time now) const;
  Json center_command(bool low_fan) const;
  Json disabled_command() const;
  void begin_activation(Time now);
  void begin_closing(std::string reason, Time now);
  void clear_runtime_inputs();

  AppConfig config_;
  mutable std::mutex mutex_;
  StreamGuard input_;
  StreamGuard hal_input_;
  StreamGuard perception_input_;
  StreamGuard observation_input_;
  Json latest_candidate_;
  Json latest_hal_;
  Json latest_perception_;
  Json latest_observation_;
  std::optional<Time> candidate_received_;
  std::optional<Time> hal_received_;
  std::optional<Time> perception_received_;
  std::optional<Time> observation_received_;
  std::string stream_id_;
  std::string transition_id_{new_stream_id()};
  std::string requested_state_{"startup"};
  std::string state_{"startup"};
  std::string reason_{"waiting for activation request"};
  Phase phase_{Phase::Startup};
  std::optional<Time> phase_started_;
  std::int64_t sequence_{};
  std::size_t center_samples_{};
  std::size_t observation_samples_{};
  std::optional<std::uint64_t> last_counted_observation_sequence_;
  bool rl_enabled_{};
};

} // namespace fan_robot_app
