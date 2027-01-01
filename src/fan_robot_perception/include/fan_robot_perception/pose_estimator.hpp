#pragma once

#include <optional>
#include <unordered_map>

#include "fan_robot_perception/types.hpp"

namespace fan_robot_perception {

class PoseEstimator {
public:
  explicit PoseEstimator(const PerceptionConfig &config);

  std::optional<PoseMeasurement>
  estimate(const AprilTagDetection &detection) const;

private:
  CalibrationData calibration_;
  QualityConfig quality_;
  std::string target_object_id_;
  std::unordered_map<int, MarkerConfig> markers_by_id_;
};

class BallPoseEstimator {
public:
  explicit BallPoseEstimator(const PerceptionConfig &config);

  std::optional<PoseMeasurement>
  estimate(const BallDetection &detection) const;

private:
  CalibrationData calibration_;
  QualityConfig quality_;
  BallDetectionConfig ball_;
  std::string target_object_id_;
};

std::optional<cv::Vec3d>
estimate_ball_camera_position(const BallDetection &detection,
                              const CalibrationData &calibration,
                              double diameter_m);

} // namespace fan_robot_perception
