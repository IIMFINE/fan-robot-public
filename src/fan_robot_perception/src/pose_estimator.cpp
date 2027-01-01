#include "fan_robot_perception/pose_estimator.hpp"

#include <array>
#include <cmath>
#include <vector>

#include <opencv2/calib3d.hpp>

#include "fan_robot_perception/transforms.hpp"

namespace fan_robot_perception {

PoseEstimator::PoseEstimator(const PerceptionConfig &config)
    : calibration_(config.calibration), quality_(config.quality),
      target_object_id_(config.target_object_id) {
  for (const auto &marker : config.markers) {
    markers_by_id_.emplace(marker.marker_id, marker);
  }
}

BallPoseEstimator::BallPoseEstimator(const PerceptionConfig &config)
    : calibration_(config.calibration), quality_(config.quality),
      ball_(config.ball), target_object_id_(config.target_object_id) {}

std::optional<PoseMeasurement>
PoseEstimator::estimate(const AprilTagDetection &detection) const {
  const auto marker_iterator = markers_by_id_.find(detection.marker_id);
  if (marker_iterator == markers_by_id_.end() ||
      marker_iterator->second.object_id != target_object_id_) {
    return std::nullopt;
  }
  const MarkerConfig &marker = marker_iterator->second;
  const float half = static_cast<float>(marker.side_length_m * 0.5);
  const std::array<cv::Point3f, 4> object_points = {
      cv::Point3f{-half, half, 0.0F}, cv::Point3f{half, half, 0.0F},
      cv::Point3f{half, -half, 0.0F}, cv::Point3f{-half, -half, 0.0F}};

  cv::Mat rotation_vector;
  cv::Mat translation_vector;
  const bool solved = cv::solvePnP(
      object_points, detection.corners, cv::Mat(calibration_.camera_matrix),
      cv::Mat(calibration_.distortion_coefficients), rotation_vector,
      translation_vector, false, cv::SOLVEPNP_ITERATIVE);
  if (!solved || translation_vector.total() != 3) {
    return std::nullopt;
  }
  translation_vector.convertTo(translation_vector, CV_64F);
  if (translation_vector.at<double>(2) <= 0.0) {
    return std::nullopt;
  }

  std::vector<cv::Point2f> projected;
  cv::projectPoints(object_points, rotation_vector, translation_vector,
                    cv::Mat(calibration_.camera_matrix),
                    cv::Mat(calibration_.distortion_coefficients), projected);
  double squared_error = 0.0;
  for (std::size_t index = 0; index < projected.size(); ++index) {
    const cv::Point2f residual = projected[index] - detection.corners[index];
    squared_error += static_cast<double>(residual.dot(residual));
  }
  const double reprojection_error =
      std::sqrt(squared_error / static_cast<double>(projected.size()));
  if (!std::isfinite(reprojection_error) ||
      reprojection_error > quality_.max_reprojection_error_px) {
    return std::nullopt;
  }

  cv::Mat rotation_matrix;
  cv::Rodrigues(rotation_vector, rotation_matrix);
  rotation_matrix.convertTo(rotation_matrix, CV_64F);
  cv::Matx33d rotation;
  for (int row = 0; row < 3; ++row) {
    for (int column = 0; column < 3; ++column) {
      rotation(row, column) = rotation_matrix.at<double>(row, column);
    }
  }
  const cv::Vec3d translation(translation_vector.at<double>(0),
                              translation_vector.at<double>(1),
                              translation_vector.at<double>(2));
  const cv::Matx44d camera_from_marker =
      make_rigid_transform(rotation, translation);
  const cv::Matx44d world_from_object = calibration_.world_from_camera *
                                        camera_from_marker *
                                        marker.marker_from_object;
  const cv::Vec3d position = transform_translation(world_from_object);
  for (int axis = 0; axis < 3; ++axis) {
    if (!std::isfinite(position[axis]) ||
        position[axis] < quality_.workspace_min_m[axis] ||
        position[axis] > quality_.workspace_max_m[axis]) {
      return std::nullopt;
    }
  }
  return PoseMeasurement{marker.object_id, position, world_from_object,
                         reprojection_error};
}

std::optional<PoseMeasurement>
BallPoseEstimator::estimate(const BallDetection &detection) const {
  const auto camera_position =
      estimate_ball_camera_position(detection, calibration_, ball_.diameter_m);
  if (!camera_position) {
    return std::nullopt;
  }
  const cv::Vec3d world_position =
      transform_point(calibration_.world_from_camera, *camera_position);
  for (int axis = 0; axis < 3; ++axis) {
    if (!std::isfinite(world_position[axis]) ||
        world_position[axis] < quality_.workspace_min_m[axis] ||
        world_position[axis] > quality_.workspace_max_m[axis]) {
      return std::nullopt;
    }
  }

  const cv::Matx44d world_from_object =
      make_rigid_transform(cv::Matx33d::eye(), world_position);
  return PoseMeasurement{target_object_id_, world_position, world_from_object,
                         detection.contour_error_px, false};
}

std::optional<cv::Vec3d>
estimate_ball_camera_position(const BallDetection &detection,
                              const CalibrationData &calibration,
                              double diameter_m) {
  const double radius_px = detection.radius_px;
  const double object_radius_m = diameter_m * 0.5;
  const double focal_x = calibration.camera_matrix(0, 0);
  const double focal_y = calibration.camera_matrix(1, 1);
  if (!std::isfinite(radius_px) || radius_px <= 0.0 ||
      !std::isfinite(object_radius_m) || object_radius_m <= 0.0 ||
      !std::isfinite(focal_x) || !std::isfinite(focal_y) || focal_x <= 0.0 ||
      focal_y <= 0.0 || !std::isfinite(detection.center_px.x) ||
      !std::isfinite(detection.center_px.y)) {
    return std::nullopt;
  }

  // The exact pinhole projection of a sphere silhouette is used here. The
  // common far-field approximation z = f * R / r is recovered when z >> R.
  const double axial_depth =
      std::sqrt(std::pow(focal_x * object_radius_m / radius_px, 2.0) +
                object_radius_m * object_radius_m);
  const cv::Vec3d camera_position((static_cast<double>(detection.center_px.x) -
                                   calibration.camera_matrix(0, 2)) *
                                      axial_depth / focal_x,
                                  (static_cast<double>(detection.center_px.y) -
                                   calibration.camera_matrix(1, 2)) *
                                      axial_depth / focal_y,
                                  axial_depth);
  for (int axis = 0; axis < 3; ++axis) {
    if (!std::isfinite(camera_position[axis])) {
      return std::nullopt;
    }
  }
  return camera_position;
}

} // namespace fan_robot_perception
