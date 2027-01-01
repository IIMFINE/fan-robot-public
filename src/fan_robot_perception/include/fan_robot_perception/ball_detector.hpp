#pragma once

#include <optional>

#include <opencv2/core.hpp>

#include "fan_robot_perception/types.hpp"

namespace fan_robot_perception {

class BallDetector {
public:
  BallDetector(BallDetectionConfig config, CalibrationData calibration);

  std::optional<BallDetection> detect(const cv::Mat &image) const;

private:
  BallDetectionConfig config_;
  cv::Mat undistort_map_x_;
  cv::Mat undistort_map_y_;
};

} // namespace fan_robot_perception
