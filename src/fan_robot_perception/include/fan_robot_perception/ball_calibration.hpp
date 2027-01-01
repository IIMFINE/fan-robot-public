#pragma once

#include <cstddef>
#include <optional>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "fan_robot_perception/types.hpp"

namespace fan_robot_perception {

struct BallCalibrationSample {
  std::string label;
  cv::Mat image;
  cv::Vec3d expected_world_position_m{};
};

struct BallImageProjection {
  cv::Point2d center_px{};
  double radius_px{};
  cv::Vec3d camera_position_m{};
};

struct BallHsvRecommendation {
  cv::Vec3d lower{};
  cv::Vec3d upper{};
  std::size_t sampled_pixels{};
  bool hue_wrapped{};
};

struct BallCalibrationObservation {
  std::string label;
  cv::Vec3d expected_world_position_m{};
  std::optional<BallImageProjection> expected_projection;
  std::optional<BallDetection> detection;
  std::optional<cv::Vec3d> estimated_world_position_m;
  std::optional<cv::Vec3d> error_m;
  std::optional<double> effective_diameter_m;
};

struct BallCalibrationMetrics {
  std::size_t sample_count{};
  std::size_t detected_count{};
  double detection_rate{};
  cv::Vec3d rmse_m{};
  cv::Vec3d mean_absolute_error_m{};
  cv::Vec3d max_absolute_error_m{};
  double position_rmse_m{};
};

struct BallCalibrationResult {
  BallDetectionConfig recommended_config;
  std::optional<BallHsvRecommendation> hsv_recommendation;
  BallCalibrationMetrics metrics;
  std::vector<BallCalibrationObservation> observations;
};

std::optional<BallImageProjection>
project_ball_to_undistorted_image(const cv::Vec3d &world_position_m,
                                  const CalibrationData &calibration,
                                  double diameter_m);

BallCalibrationResult calibrate_ball_silhouette(
    const std::vector<BallCalibrationSample> &samples,
    const CalibrationData &calibration, const BallDetectionConfig &base_config,
    double measured_diameter_m, bool recommend_hsv = true);

} // namespace fan_robot_perception
