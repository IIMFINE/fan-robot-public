#include "fan_robot_perception/ball_calibration.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

#include "fan_robot_perception/ball_detector.hpp"
#include "fan_robot_perception/pose_estimator.hpp"
#include "fan_robot_perception/transforms.hpp"

namespace fan_robot_perception {
namespace {

double percentile(std::vector<unsigned char> values, double fraction) {
  if (values.empty()) {
    throw std::invalid_argument("cannot calculate an empty percentile");
  }
  const auto index = static_cast<std::size_t>(
      std::round(fraction * static_cast<double>(values.size() - 1)));
  std::nth_element(values.begin(), values.begin() + index, values.end());
  return values[index];
}

std::optional<std::pair<int, int>>
hue_interval(const std::array<std::size_t, 180> &histogram,
             std::size_t sample_count) {
  if (sample_count == 0) {
    return std::nullopt;
  }
  const std::size_t target = std::max<std::size_t>(
      1, static_cast<std::size_t>(std::ceil(sample_count * 0.98)));
  int best_start = 0;
  int best_length = 180;
  std::size_t covered = 0;
  int end = 0;
  for (int start = 0; start < 180; ++start) {
    while (end < start + 180 && covered < target) {
      covered += histogram[static_cast<std::size_t>(end % 180)];
      ++end;
    }
    if (covered >= target && end - start < best_length) {
      best_start = start;
      best_length = end - start;
    }
    covered -= histogram[static_cast<std::size_t>(start)];
    if (end < start + 1) {
      end = start + 1;
    }
  }
  constexpr int margin = 4;
  if (best_length + 2 * margin >= 180) {
    return std::pair<int, int>{0, 179};
  }
  const int lower = (best_start - margin + 180) % 180;
  const int upper = (best_start + best_length - 1 + margin) % 180;
  return std::pair<int, int>{lower, upper};
}

std::optional<BallHsvRecommendation>
recommend_hsv_range(const std::vector<BallCalibrationSample> &samples,
                    const CalibrationData &calibration, double diameter_m) {
  std::array<std::size_t, 180> hue_histogram{};
  std::vector<unsigned char> saturation;
  std::vector<unsigned char> value;
  std::size_t saturated_pixels = 0;

  for (const auto &sample : samples) {
    const auto projection = project_ball_to_undistorted_image(
        sample.expected_world_position_m, calibration, diameter_m);
    if (!projection || sample.image.empty() || sample.image.depth() != CV_8U ||
        sample.image.size() !=
            cv::Size(calibration.image_width, calibration.image_height)) {
      continue;
    }

    cv::Mat bgr;
    if (sample.image.channels() == 1) {
      cv::cvtColor(sample.image, bgr, cv::COLOR_GRAY2BGR);
    } else if (sample.image.channels() == 3) {
      bgr = sample.image;
    } else if (sample.image.channels() == 4) {
      cv::cvtColor(sample.image, bgr, cv::COLOR_BGRA2BGR);
    } else {
      continue;
    }
    cv::Mat undistorted;
    cv::undistort(bgr, undistorted, cv::Mat(calibration.camera_matrix),
                  cv::Mat(calibration.distortion_coefficients),
                  cv::Mat(calibration.camera_matrix));
    cv::Mat hsv;
    cv::cvtColor(undistorted, hsv, cv::COLOR_BGR2HSV);

    const double sample_radius = projection->radius_px * 0.55;
    const int min_x = std::max(
        0,
        static_cast<int>(std::floor(projection->center_px.x - sample_radius)));
    const int max_x = std::min(
        hsv.cols - 1,
        static_cast<int>(std::ceil(projection->center_px.x + sample_radius)));
    const int min_y = std::max(
        0,
        static_cast<int>(std::floor(projection->center_px.y - sample_radius)));
    const int max_y = std::min(
        hsv.rows - 1,
        static_cast<int>(std::ceil(projection->center_px.y + sample_radius)));
    for (int y = min_y; y <= max_y; ++y) {
      for (int x = min_x; x <= max_x; ++x) {
        const double dx = static_cast<double>(x) - projection->center_px.x;
        const double dy = static_cast<double>(y) - projection->center_px.y;
        if (dx * dx + dy * dy > sample_radius * sample_radius) {
          continue;
        }
        const cv::Vec3b pixel = hsv.at<cv::Vec3b>(y, x);
        saturation.push_back(pixel[1]);
        value.push_back(pixel[2]);
        if (pixel[1] >= 32) {
          ++hue_histogram[pixel[0]];
          ++saturated_pixels;
        }
      }
    }
  }

  if (value.empty()) {
    return std::nullopt;
  }

  BallHsvRecommendation result;
  result.sampled_pixels = value.size();
  const double lower_s = std::max(0.0, percentile(saturation, 0.01) - 15.0);
  const double upper_s = std::min(255.0, percentile(saturation, 0.99) + 15.0);
  const double lower_v = std::max(0.0, percentile(value, 0.01) - 20.0);
  const double upper_v = std::min(255.0, percentile(value, 0.99) + 20.0);

  int lower_h = 0;
  int upper_h = 179;
  if (saturated_pixels * 2 >= value.size()) {
    const auto interval = hue_interval(hue_histogram, saturated_pixels);
    if (interval) {
      lower_h = interval->first;
      upper_h = interval->second;
    }
  }
  result.lower = {static_cast<double>(lower_h), lower_s, lower_v};
  result.upper = {static_cast<double>(upper_h), upper_s, upper_v};
  result.hue_wrapped = lower_h > upper_h;
  return result;
}

BallCalibrationMetrics
calculate_metrics(const std::vector<BallCalibrationObservation> &observations) {
  BallCalibrationMetrics result;
  result.sample_count = observations.size();
  cv::Vec3d squared_error{};
  cv::Vec3d absolute_error{};
  double squared_position_error = 0.0;
  for (const auto &observation : observations) {
    if (!observation.error_m) {
      continue;
    }
    ++result.detected_count;
    for (int axis = 0; axis < 3; ++axis) {
      const double error = (*observation.error_m)[axis];
      squared_error[axis] += error * error;
      absolute_error[axis] += std::abs(error);
      result.max_absolute_error_m[axis] =
          std::max(result.max_absolute_error_m[axis], std::abs(error));
      squared_position_error += error * error;
    }
  }
  if (result.sample_count > 0) {
    result.detection_rate = static_cast<double>(result.detected_count) /
                            static_cast<double>(result.sample_count);
  }
  if (result.detected_count > 0) {
    const double count = static_cast<double>(result.detected_count);
    for (int axis = 0; axis < 3; ++axis) {
      result.rmse_m[axis] = std::sqrt(squared_error[axis] / count);
      result.mean_absolute_error_m[axis] = absolute_error[axis] / count;
    }
    result.position_rmse_m = std::sqrt(squared_position_error / count);
  }
  return result;
}

std::vector<BallCalibrationObservation>
evaluate_samples(const std::vector<BallCalibrationSample> &samples,
                 const CalibrationData &calibration,
                 const BallDetectionConfig &config) {
  BallDetector detector(config, calibration);
  std::vector<BallCalibrationObservation> observations;
  observations.reserve(samples.size());
  for (const auto &sample : samples) {
    BallCalibrationObservation observation;
    observation.label = sample.label;
    observation.expected_world_position_m = sample.expected_world_position_m;
    observation.expected_projection = project_ball_to_undistorted_image(
        sample.expected_world_position_m, calibration, config.diameter_m);
    observation.detection = detector.detect(sample.image);
    if (observation.detection) {
      const auto camera_position = estimate_ball_camera_position(
          *observation.detection, calibration, config.diameter_m);
      if (camera_position) {
        observation.estimated_world_position_m =
            transform_point(calibration.world_from_camera, *camera_position);
        observation.error_m = *observation.estimated_world_position_m -
                              sample.expected_world_position_m;
      }
      if (observation.expected_projection) {
        const double radius = observation.detection->radius_px;
        const double focal_x = calibration.camera_matrix(0, 0);
        const double z = observation.expected_projection->camera_position_m[2];
        observation.effective_diameter_m =
            2.0 * z / std::sqrt(std::pow(focal_x / radius, 2.0) + 1.0);
      }
    }
    observations.push_back(std::move(observation));
  }
  return observations;
}

} // namespace

std::optional<BallImageProjection>
project_ball_to_undistorted_image(const cv::Vec3d &world_position_m,
                                  const CalibrationData &calibration,
                                  double diameter_m) {
  if (!std::isfinite(diameter_m) || diameter_m <= 0.0 ||
      !is_rigid_transform(calibration.world_from_camera)) {
    return std::nullopt;
  }
  for (int axis = 0; axis < 3; ++axis) {
    if (!std::isfinite(world_position_m[axis])) {
      return std::nullopt;
    }
  }
  const cv::Vec3d camera_position = transform_point(
      invert_rigid_transform(calibration.world_from_camera), world_position_m);
  const double radius_m = diameter_m * 0.5;
  if (!std::isfinite(camera_position[2]) || camera_position[2] <= radius_m) {
    return std::nullopt;
  }
  const double focal_x = calibration.camera_matrix(0, 0);
  const double focal_y = calibration.camera_matrix(1, 1);
  if (!std::isfinite(focal_x) || !std::isfinite(focal_y) || focal_x <= 0.0 ||
      focal_y <= 0.0) {
    return std::nullopt;
  }
  const double radius_px =
      focal_x * radius_m /
      std::sqrt(camera_position[2] * camera_position[2] - radius_m * radius_m);
  const cv::Point2d center(focal_x * camera_position[0] / camera_position[2] +
                               calibration.camera_matrix(0, 2),
                           focal_y * camera_position[1] / camera_position[2] +
                               calibration.camera_matrix(1, 2));
  if (!std::isfinite(center.x) || !std::isfinite(center.y) ||
      !std::isfinite(radius_px) || radius_px <= 0.0) {
    return std::nullopt;
  }
  return BallImageProjection{center, radius_px, camera_position};
}

BallCalibrationResult
calibrate_ball_silhouette(const std::vector<BallCalibrationSample> &samples,
                          const CalibrationData &calibration,
                          const BallDetectionConfig &base_config,
                          double measured_diameter_m, bool recommend_hsv) {
  if (samples.empty()) {
    throw std::invalid_argument(
        "ball calibration requires at least one sample");
  }
  if (!calibration.intrinsics_calibrated || !calibration.world_calibrated) {
    throw std::invalid_argument(
        "ball calibration requires camera and world calibration");
  }
  if (!std::isfinite(measured_diameter_m) || measured_diameter_m <= 0.0) {
    throw std::invalid_argument("measured ball diameter must be positive");
  }

  BallCalibrationResult result;
  result.recommended_config = base_config;
  result.recommended_config.diameter_m = measured_diameter_m;
  if (recommend_hsv) {
    result.hsv_recommendation =
        recommend_hsv_range(samples, calibration, measured_diameter_m);
    if (result.hsv_recommendation) {
      result.recommended_config.hsv_lower = result.hsv_recommendation->lower;
      result.recommended_config.hsv_upper = result.hsv_recommendation->upper;
    }
  }

  double expected_min_radius = std::numeric_limits<double>::infinity();
  double expected_max_radius = 0.0;
  for (const auto &sample : samples) {
    const auto projection = project_ball_to_undistorted_image(
        sample.expected_world_position_m, calibration, measured_diameter_m);
    if (projection) {
      expected_min_radius =
          std::min(expected_min_radius, projection->radius_px);
      expected_max_radius =
          std::max(expected_max_radius, projection->radius_px);
    }
  }
  if (std::isfinite(expected_min_radius)) {
    result.recommended_config.min_radius_px =
        std::max(1.0, std::floor(expected_min_radius * 0.7));
    result.recommended_config.max_radius_px =
        std::ceil(expected_max_radius * 1.3);
  }

  BallDetectionConfig permissive_config = result.recommended_config;
  permissive_config.min_circularity =
      std::min(permissive_config.min_circularity, 0.3);
  const auto initial_observations =
      evaluate_samples(samples, calibration, permissive_config);
  double observed_min_radius = std::numeric_limits<double>::infinity();
  double observed_max_radius = 0.0;
  double observed_min_circularity = 1.0;
  for (const auto &observation : initial_observations) {
    if (!observation.detection) {
      continue;
    }
    observed_min_radius =
        std::min(observed_min_radius,
                 static_cast<double>(observation.detection->radius_px));
    observed_max_radius =
        std::max(observed_max_radius,
                 static_cast<double>(observation.detection->radius_px));
    observed_min_circularity =
        std::min(observed_min_circularity, observation.detection->circularity);
  }
  if (std::isfinite(observed_min_radius)) {
    result.recommended_config.min_radius_px = std::max(
        1.0,
        std::floor(std::min(observed_min_radius, expected_min_radius) * 0.8));
    result.recommended_config.max_radius_px =
        std::ceil(std::max(observed_max_radius, expected_max_radius) * 1.2);
    result.recommended_config.min_circularity =
        std::clamp(observed_min_circularity * 0.9, 0.3, 0.95);
  }

  result.observations =
      evaluate_samples(samples, calibration, result.recommended_config);
  result.metrics = calculate_metrics(result.observations);
  return result;
}

} // namespace fan_robot_perception
