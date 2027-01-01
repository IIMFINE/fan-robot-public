#include "fan_robot_perception/tracker.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include "fan_robot_perception/transforms.hpp"

namespace fan_robot_perception {

ObjectTracker::ObjectTracker(std::string object_id, FilterConfig config)
    : object_id_(std::move(object_id)), config_(config),
      filter_(6, 3, 0, CV_64F) {
  cv::setIdentity(filter_.measurementMatrix, cv::Scalar::all(0.0));
  for (int axis = 0; axis < 3; ++axis) {
    filter_.measurementMatrix.at<double>(axis, axis) = 1.0;
  }
  filter_.statePost = cv::Mat::zeros(6, 1, CV_64F);
  filter_.errorCovPost = cv::Mat::eye(6, 6, CV_64F);
  filter_.measurementNoiseCov = cv::Mat::eye(3, 3, CV_64F);
  filter_.processNoiseCov = cv::Mat::eye(6, 6, CV_64F);
  filter_.transitionMatrix = cv::Mat::eye(6, 6, CV_64F);
}

void ObjectTracker::reset() noexcept {
  initialized_ = false;
  last_update_ = {};
  last_measurement_ = {};
  last_reprojection_error_px_ = 0.0;
  filter_.statePost = cv::Mat::zeros(6, 1, CV_64F);
  filter_.errorCovPost = cv::Mat::eye(6, 6, CV_64F);
}

void ObjectTracker::initialize(const PoseMeasurement &measurement,
                               SteadyClock::time_point now) {
  filter_.statePost = cv::Mat::zeros(6, 1, CV_64F);
  for (int axis = 0; axis < 3; ++axis) {
    filter_.statePost.at<double>(axis) = measurement.position_m[axis];
  }
  filter_.errorCovPost = cv::Mat::zeros(6, 6, CV_64F);
  const double xy_variance =
      config_.measurement_std_xy_m * config_.measurement_std_xy_m;
  const double z_variance =
      config_.measurement_std_z_m * config_.measurement_std_z_m;
  const double velocity_variance =
      config_.initial_velocity_std_mps * config_.initial_velocity_std_mps;
  filter_.errorCovPost.at<double>(0, 0) = xy_variance;
  filter_.errorCovPost.at<double>(1, 1) = xy_variance;
  filter_.errorCovPost.at<double>(2, 2) = z_variance;
  for (int axis = 3; axis < 6; ++axis) {
    filter_.errorCovPost.at<double>(axis, axis) = velocity_variance;
  }
  initialized_ = true;
  last_update_ = now;
  last_measurement_ = now;
  last_reprojection_error_px_ = measurement.reprojection_error_px;
}

void ObjectTracker::configure_transition_and_noise(double dt_seconds) {
  const double dt = std::clamp(dt_seconds, 1e-4, 0.25);
  filter_.transitionMatrix = cv::Mat::eye(6, 6, CV_64F);
  for (int axis = 0; axis < 3; ++axis) {
    filter_.transitionMatrix.at<double>(axis, axis + 3) = dt;
  }

  filter_.processNoiseCov = cv::Mat::zeros(6, 6, CV_64F);
  const double variance =
      config_.acceleration_std_mps2 * config_.acceleration_std_mps2;
  const double q_position = 0.25 * dt * dt * dt * dt * variance;
  const double q_cross = 0.5 * dt * dt * dt * variance;
  const double q_velocity = dt * dt * variance;
  for (int axis = 0; axis < 3; ++axis) {
    filter_.processNoiseCov.at<double>(axis, axis) = q_position;
    filter_.processNoiseCov.at<double>(axis, axis + 3) = q_cross;
    filter_.processNoiseCov.at<double>(axis + 3, axis) = q_cross;
    filter_.processNoiseCov.at<double>(axis + 3, axis + 3) = q_velocity;
  }
}

void ObjectTracker::copy_state_to_observation(
    TrackedObservation &observation) const {
  for (int axis = 0; axis < 3; ++axis) {
    observation.position_m[axis] = filter_.statePost.at<double>(axis);
    observation.velocity_mps[axis] = filter_.statePost.at<double>(axis + 3);
  }
  for (int row = 0; row < 6; ++row) {
    for (int column = 0; column < 6; ++column) {
      observation.covariance(row, column) =
          filter_.errorCovPost.at<double>(row, column);
    }
  }
}

TrackedObservation
ObjectTracker::update(const std::optional<PoseMeasurement> &measurement,
                      SteadyClock::time_point now,
                      std::int64_t source_time_ns) {
  TrackedObservation observation;
  observation.sequence = sequence_++;
  observation.source_time_ns = source_time_ns;
  observation.object_id = object_id_;

  if (initialized_) {
    const double dt = std::chrono::duration<double>(now - last_update_).count();
    configure_transition_and_noise(dt);
    filter_.predict();
    filter_.statePre.copyTo(filter_.statePost);
    filter_.errorCovPre.copyTo(filter_.errorCovPost);
    last_update_ = now;
  }

  bool accepted_measurement = false;
  if (measurement && measurement->object_id == object_id_) {
    const bool expired =
        initialized_ && now - last_measurement_ > config_.max_prediction_age;
    if (!initialized_ || expired) {
      initialize(*measurement, now);
      accepted_measurement = true;
    } else {
      const cv::Vec3d predicted(filter_.statePost.at<double>(0),
                                filter_.statePost.at<double>(1),
                                filter_.statePost.at<double>(2));
      if (cv::norm(measurement->position_m - predicted) <=
          config_.max_position_jump_m) {
        const double error_scale =
            std::max(1.0, measurement->reprojection_error_px);
        const double xy_variance = config_.measurement_std_xy_m *
                                   config_.measurement_std_xy_m * error_scale;
        const double z_variance = config_.measurement_std_z_m *
                                  config_.measurement_std_z_m * error_scale;
        filter_.measurementNoiseCov = cv::Mat::zeros(3, 3, CV_64F);
        filter_.measurementNoiseCov.at<double>(0, 0) = xy_variance;
        filter_.measurementNoiseCov.at<double>(1, 1) = xy_variance;
        filter_.measurementNoiseCov.at<double>(2, 2) = z_variance;
        cv::Mat measured_position(3, 1, CV_64F);
        for (int axis = 0; axis < 3; ++axis) {
          measured_position.at<double>(axis) = measurement->position_m[axis];
        }
        filter_.correct(measured_position);
        last_measurement_ = now;
        last_reprojection_error_px_ = measurement->reprojection_error_px;
        accepted_measurement = true;
      }
    }
  }

  observation.observed = accepted_measurement;
  if (accepted_measurement) {
    if (measurement->orientation_valid) {
      observation.orientation_wxyz =
          transform_rotation_quaternion_wxyz(measurement->world_from_object);
      observation.orientation_valid = true;
    }
  }
  if (initialized_) {
    observation.measurement_age_ms =
        std::chrono::duration<double, std::milli>(now - last_measurement_)
            .count();
    observation.valid = now - last_measurement_ <= config_.max_prediction_age;
    observation.reprojection_error_px = last_reprojection_error_px_;
    copy_state_to_observation(observation);
  }
  return observation;
}

} // namespace fan_robot_perception
