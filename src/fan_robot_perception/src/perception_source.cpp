#include "fan_robot_perception/perception_source.hpp"

#include <limits>
#include <stdexcept>
#include <utility>

#include "fan_robot_perception/apriltag_detector.hpp"
#include "fan_robot_perception/ball_detector.hpp"
#include "fan_robot_perception/pose_estimator.hpp"

namespace fan_robot_perception {

class AprilTagPerceptionSource::AprilTagDetectorImpl {
public:
  explicit AprilTagDetectorImpl(const AprilTagConfig &config)
      : detector(config) {}

  AprilTagDetector detector;
};

class AprilTagPerceptionSource::PoseEstimatorImpl {
public:
  explicit PoseEstimatorImpl(const PerceptionConfig &config)
      : estimator(config) {}

  PoseEstimator estimator;
};

class BallSilhouettePerceptionSource::BallDetectorImpl {
public:
  explicit BallDetectorImpl(const PerceptionConfig &config)
      : detector(config.ball, config.calibration) {}

  BallDetector detector;
};

class BallSilhouettePerceptionSource::BallPoseEstimatorImpl {
public:
  explicit BallPoseEstimatorImpl(const PerceptionConfig &config)
      : estimator(config) {}

  BallPoseEstimator estimator;
};

AprilTagPerceptionSource::AprilTagPerceptionSource(
    const PerceptionConfig &config)
    : detector_(std::make_unique<AprilTagDetectorImpl>(config.apriltag)),
      estimator_(std::make_unique<PoseEstimatorImpl>(config)) {}

AprilTagPerceptionSource::~AprilTagPerceptionSource() = default;

std::optional<PoseMeasurement>
AprilTagPerceptionSource::measure(const cv::Mat &image) const {
  std::optional<PoseMeasurement> best_measurement;
  double best_error = std::numeric_limits<double>::infinity();
  for (const auto &detection : detector_->detector.detect(image)) {
    auto measurement = estimator_->estimator.estimate(detection);
    if (measurement && measurement->reprojection_error_px < best_error) {
      best_error = measurement->reprojection_error_px;
      best_measurement = std::move(measurement);
    }
  }
  return best_measurement;
}

BallSilhouettePerceptionSource::BallSilhouettePerceptionSource(
    const PerceptionConfig &config)
    : detector_(std::make_unique<BallDetectorImpl>(config)),
      estimator_(std::make_unique<BallPoseEstimatorImpl>(config)) {}

BallSilhouettePerceptionSource::~BallSilhouettePerceptionSource() = default;

std::optional<PoseMeasurement>
BallSilhouettePerceptionSource::measure(const cv::Mat &image) const {
  const auto detection = detector_->detector.detect(image);
  return detection ? estimator_->estimator.estimate(*detection)
                   : std::nullopt;
}

std::unique_ptr<PerceptionSource>
make_perception_source(const PerceptionConfig &config) {
  switch (config.method) {
  case PerceptionMethod::apriltag:
    return std::make_unique<AprilTagPerceptionSource>(config);
  case PerceptionMethod::ball_silhouette:
    return std::make_unique<BallSilhouettePerceptionSource>(config);
  }
  throw std::invalid_argument("unsupported perception method");
}

} // namespace fan_robot_perception
