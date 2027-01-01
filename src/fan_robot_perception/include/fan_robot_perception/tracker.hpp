#pragma once

#include <optional>

#include <opencv2/video/tracking.hpp>

#include "fan_robot_perception/types.hpp"

namespace fan_robot_perception {

class ObjectTracker {
public:
  ObjectTracker(std::string object_id, FilterConfig config);

  TrackedObservation update(const std::optional<PoseMeasurement> &measurement,
                            SteadyClock::time_point now,
                            std::int64_t source_time_ns);
  void reset() noexcept;

private:
  void initialize(const PoseMeasurement &measurement,
                  SteadyClock::time_point now);
  void configure_transition_and_noise(double dt_seconds);
  void copy_state_to_observation(TrackedObservation &observation) const;

  std::string object_id_;
  FilterConfig config_;
  cv::KalmanFilter filter_;
  bool initialized_{};
  SteadyClock::time_point last_update_{};
  SteadyClock::time_point last_measurement_{};
  std::uint64_t sequence_{};
  double last_reprojection_error_px_{};
};

} // namespace fan_robot_perception
