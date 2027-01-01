#pragma once

#include <vector>

#include <opencv2/aruco.hpp>
#include <opencv2/core/mat.hpp>

#include "fan_robot_perception/types.hpp"

namespace fan_robot_perception {

class AprilTagDetector {
public:
  explicit AprilTagDetector(AprilTagConfig config = {});

  std::vector<AprilTagDetection> detect(const cv::Mat &image) const;

private:
  cv::aruco::ArucoDetector detector_;
};

} // namespace fan_robot_perception
