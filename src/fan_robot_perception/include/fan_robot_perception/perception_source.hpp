#pragma once

#include <memory>
#include <optional>

#include <opencv2/core.hpp>

#include "fan_robot_perception/types.hpp"

namespace fan_robot_perception {

class PerceptionSource {
public:
  virtual ~PerceptionSource() = default;

  virtual std::optional<PoseMeasurement>
  measure(const cv::Mat &image) const = 0;
};

class AprilTagPerceptionSource final : public PerceptionSource {
public:
  explicit AprilTagPerceptionSource(const PerceptionConfig &config);
  ~AprilTagPerceptionSource() override;

  std::optional<PoseMeasurement>
  measure(const cv::Mat &image) const override;

private:
  class AprilTagDetectorImpl;
  class PoseEstimatorImpl;
  std::unique_ptr<AprilTagDetectorImpl> detector_;
  std::unique_ptr<PoseEstimatorImpl> estimator_;
};

class BallSilhouettePerceptionSource final : public PerceptionSource {
public:
  explicit BallSilhouettePerceptionSource(const PerceptionConfig &config);
  ~BallSilhouettePerceptionSource() override;

  std::optional<PoseMeasurement>
  measure(const cv::Mat &image) const override;

private:
  class BallDetectorImpl;
  class BallPoseEstimatorImpl;
  std::unique_ptr<BallDetectorImpl> detector_;
  std::unique_ptr<BallPoseEstimatorImpl> estimator_;
};

std::unique_ptr<PerceptionSource>
make_perception_source(const PerceptionConfig &config);

} // namespace fan_robot_perception
