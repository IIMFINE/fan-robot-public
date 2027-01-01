#include "fan_robot_perception/ball_detector.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

namespace fan_robot_perception {

BallDetector::BallDetector(BallDetectionConfig config,
                           CalibrationData calibration)
    : config_(config) {
  if (calibration.image_width <= 0 || calibration.image_height <= 0 ||
      calibration.camera_matrix(0, 0) <= 0.0 ||
      calibration.camera_matrix(1, 1) <= 0.0) {
    throw std::invalid_argument(
        "ball detector requires calibrated camera dimensions and intrinsics");
  }
  const cv::Mat distortion(calibration.distortion_coefficients);
  cv::initUndistortRectifyMap(
      cv::Mat(calibration.camera_matrix), distortion, cv::Mat(),
      cv::Mat(calibration.camera_matrix),
      cv::Size(calibration.image_width, calibration.image_height), CV_32FC1,
      undistort_map_x_, undistort_map_y_);
}

std::optional<BallDetection> BallDetector::detect(const cv::Mat &image) const {
  if (image.empty() || image.depth() != CV_8U || undistort_map_x_.empty() ||
      image.cols != undistort_map_x_.cols ||
      image.rows != undistort_map_x_.rows) {
    return std::nullopt;
  }

  cv::Mat bgr;
  switch (image.channels()) {
  case 1:
    cv::cvtColor(image, bgr, cv::COLOR_GRAY2BGR);
    break;
  case 3:
    bgr = image;
    break;
  case 4:
    cv::cvtColor(image, bgr, cv::COLOR_BGRA2BGR);
    break;
  default:
    return std::nullopt;
  }

  cv::Mat undistorted;
  cv::remap(bgr, undistorted, undistort_map_x_, undistort_map_y_,
            cv::INTER_LINEAR, cv::BORDER_CONSTANT);
  cv::Mat hsv;
  cv::cvtColor(undistorted, hsv, cv::COLOR_BGR2HSV);
  cv::Mat mask;
  if (config_.hsv_lower[0] <= config_.hsv_upper[0]) {
    cv::inRange(hsv,
                cv::Scalar(config_.hsv_lower[0], config_.hsv_lower[1],
                           config_.hsv_lower[2]),
                cv::Scalar(config_.hsv_upper[0], config_.hsv_upper[1],
                           config_.hsv_upper[2]),
                mask);
  } else {
    cv::Mat high_hue;
    cv::Mat low_hue;
    cv::inRange(hsv,
                cv::Scalar(config_.hsv_lower[0], config_.hsv_lower[1],
                           config_.hsv_lower[2]),
                cv::Scalar(179.0, config_.hsv_upper[1], config_.hsv_upper[2]),
                high_hue);
    cv::inRange(hsv,
                cv::Scalar(0.0, config_.hsv_lower[1], config_.hsv_lower[2]),
                cv::Scalar(config_.hsv_upper[0], config_.hsv_upper[1],
                           config_.hsv_upper[2]),
                low_hue);
    cv::bitwise_or(high_hue, low_hue, mask);
  }

  if (config_.morphology_kernel_size > 1) {
    const auto kernel = cv::getStructuringElement(
        cv::MORPH_ELLIPSE,
        cv::Size(config_.morphology_kernel_size,
                 config_.morphology_kernel_size));
    cv::morphologyEx(mask, mask, cv::MORPH_OPEN, kernel);
    cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, kernel);
  }

  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
  std::optional<BallDetection> best;
  double best_score = 0.0;
  for (const auto &contour : contours) {
    if (contour.size() < 5) {
      continue;
    }
    cv::Point2f center;
    float radius = 0.0F;
    cv::minEnclosingCircle(contour, center, radius);
    if (!std::isfinite(radius) || radius < config_.min_radius_px ||
        radius > config_.max_radius_px) {
      continue;
    }
    const double perimeter = cv::arcLength(contour, true);
    const double area = cv::contourArea(contour);
    if (!std::isfinite(perimeter) || !std::isfinite(area) || perimeter <= 1e-6 ||
        area <= 0.0) {
      continue;
    }
    const double circularity =
        4.0 * CV_PI * area / (perimeter * perimeter);
    if (!std::isfinite(circularity) ||
        circularity < config_.min_circularity) {
      continue;
    }
    const double score = area * circularity;
    if (best && score <= best_score) {
      continue;
    }
    best_score = score;
    best = BallDetection{center,
                         radius,
                         circularity,
                         std::max(0.1, static_cast<double>(radius) *
                                           (1.0 - circularity))};
  }
  return best;
}

} // namespace fan_robot_perception
