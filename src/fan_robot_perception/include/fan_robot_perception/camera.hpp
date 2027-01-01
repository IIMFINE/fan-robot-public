#pragma once

#include <opencv2/videoio.hpp>

#include "fan_robot_perception/types.hpp"

namespace fan_robot_perception {

class Camera {
public:
  explicit Camera(const CameraConfig &config);

  bool read(Frame &frame);

private:
  cv::VideoCapture capture_;
};

std::int64_t system_time_ns();

} // namespace fan_robot_perception
