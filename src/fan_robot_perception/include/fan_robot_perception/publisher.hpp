#pragma once

#include <memory>

#include "fan_robot_perception/types.hpp"

namespace fan_robot_perception {

class ObservationPublisher {
public:
  explicit ObservationPublisher(const ZenohConfig &config);
  ~ObservationPublisher();

  ObservationPublisher(const ObservationPublisher &) = delete;
  ObservationPublisher &operator=(const ObservationPublisher &) = delete;
  ObservationPublisher(ObservationPublisher &&) noexcept;
  ObservationPublisher &operator=(ObservationPublisher &&) noexcept;

  void publish(const TrackedObservation &observation);
  void update_camera_image(const cv::Mat &image);
  bool detection_enabled() const noexcept;
  void publish_state(bool camera_ready, std::string fault = {});

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

} // namespace fan_robot_perception
