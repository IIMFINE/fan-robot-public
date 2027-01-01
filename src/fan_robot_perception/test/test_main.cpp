#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>
#include <string_view>
#include <vector>

#include <nlohmann/json.hpp>
#include <toml++/toml.h>
#include <opencv2/aruco.hpp>
#include <opencv2/calib3d.hpp>

#include "fan_robot_perception/apriltag_detector.hpp"
#include "fan_robot_perception/ball_calibration.hpp"
#include "fan_robot_perception/ball_detector.hpp"
#include "fan_robot_perception/config.hpp"
#include "fan_robot_perception/observation.hpp"
#include "fan_robot_perception/perception_source.hpp"
#include "fan_robot_perception/pose_estimator.hpp"
#include "fan_robot_perception/tracker.hpp"
#include "fan_robot_perception/transforms.hpp"

namespace {

using namespace std::chrono_literals;

void check(bool condition, const char *expression) {
  if (!condition) {
    std::cerr << "check failed: " << expression << '\n';
    std::exit(1);
  }
}

#define CHECK(expression) check((expression), #expression)

void write_toml(const std::filesystem::path &path, const toml::table &root) {
  std::ofstream stream(path);
  stream.exceptions(std::ios::failbit | std::ios::badbit);
  stream << root;
}

bool near(double actual, double expected, double tolerance = 1e-5) {
  return std::abs(actual - expected) <= tolerance;
}

std::string_view byte_view(const std::vector<std::uint8_t> &payload) {
  return {reinterpret_cast<const char *>(payload.data()), payload.size()};
}

fan_robot_perception::PerceptionConfig make_config() {
  fan_robot_perception::PerceptionConfig config;
  config.calibration.intrinsics_calibrated = true;
  config.calibration.world_calibrated = true;
  config.calibration.image_width = 640;
  config.calibration.image_height = 480;
  config.calibration.camera_matrix = {800.0, 0.0, 320.0, 0.0, 800.0,
                                      240.0, 0.0, 0.0,   1.0};
  config.calibration.distortion_coefficients = {0.0, 0.0, 0.0, 0.0, 0.0};
  config.target_object_id = "ball-01";
  fan_robot_perception::MarkerConfig marker;
  marker.object_id = config.target_object_id;
  marker.marker_id = 1;
  marker.side_length_m = 0.04;
  config.markers.push_back(marker);
  config.quality.max_reprojection_error_px = 0.5;
  config.quality.workspace_min_m = {-1.0, -1.0, 0.0};
  config.quality.workspace_max_m = {1.0, 1.0, 2.0};
  return config;
}

void test_rigid_transform_round_trip() {
  const auto transform = fan_robot_perception::make_rigid_transform_rpy(
      {0.1, -0.2, 0.3}, {0.2, -0.1, 0.4});
  CHECK(fan_robot_perception::is_rigid_transform(transform));
  const cv::Matx44d identity =
      transform * fan_robot_perception::invert_rigid_transform(transform);
  for (int row = 0; row < 4; ++row) {
    for (int column = 0; column < 4; ++column) {
      CHECK(near(identity(row, column), row == column ? 1.0 : 0.0));
    }
  }
}

void test_pose_estimation_from_projected_corners() {
  const auto config = make_config();
  const float half = 0.02F;
  const std::array<cv::Point3f, 4> marker_points = {
      cv::Point3f{-half, half, 0.0F}, cv::Point3f{half, half, 0.0F},
      cv::Point3f{half, -half, 0.0F}, cv::Point3f{-half, -half, 0.0F}};
  const cv::Vec3d rotation_vector(0.10, -0.05, 0.02);
  const cv::Vec3d translation(0.02, -0.01, 0.50);
  std::vector<cv::Point2f> projected;
  cv::projectPoints(marker_points, rotation_vector, translation,
                    cv::Mat(config.calibration.camera_matrix),
                    cv::Mat(config.calibration.distortion_coefficients),
                    projected);
  fan_robot_perception::AprilTagDetection detection;
  detection.marker_id = config.markers.front().marker_id;
  std::copy(projected.begin(), projected.end(), detection.corners.begin());

  fan_robot_perception::PoseEstimator estimator(config);
  const auto measurement = estimator.estimate(detection);
  CHECK(measurement.has_value());
  CHECK(near(measurement->position_m[0], translation[0], 1e-4));
  CHECK(near(measurement->position_m[1], translation[1], 1e-4));
  CHECK(near(measurement->position_m[2], translation[2], 1e-4));
  CHECK(measurement->reprojection_error_px < 1e-3);

  detection.marker_id = 2;
  CHECK(!estimator.estimate(detection).has_value());
}

void test_apriltag_detector_decodes_configured_id() {
  const auto dictionary =
      cv::aruco::getPredefinedDictionary(cv::aruco::DICT_APRILTAG_36h11);
  cv::Mat marker;
  dictionary.generateImageMarker(1, 240, marker);
  cv::Mat image(480, 640, CV_8UC1, cv::Scalar(255));
  marker.copyTo(image(cv::Rect(80, 60, 240, 240)));

  fan_robot_perception::AprilTagDetector detector;
  const auto detections = detector.detect(image);
  CHECK(detections.size() == 1);
  CHECK(detections.front().marker_id == 1);

  fan_robot_perception::PoseEstimator estimator(make_config());
  const auto measurement = estimator.estimate(detections.front());
  CHECK(measurement.has_value());
  CHECK(measurement->position_m[2] > 0.0);
  CHECK(measurement->reprojection_error_px < 1e-3);

  const auto source =
      fan_robot_perception::make_perception_source(make_config());
  CHECK(source->measure(image).has_value());
}

void test_apriltag_detector_decodes_small_marker() {
  const auto dictionary =
      cv::aruco::getPredefinedDictionary(cv::aruco::DICT_APRILTAG_36h11);
  cv::Mat marker;
  dictionary.generateImageMarker(1, 16, marker);
  cv::Mat image(480, 640, CV_8UC1, cv::Scalar(255));
  marker.copyTo(image(cv::Rect(312, 232, 16, 16)));

  fan_robot_perception::AprilTagDetector detector;
  const auto detections = detector.detect(image);
  CHECK(detections.size() == 1);
  CHECK(detections.front().marker_id == 1);
}

void test_ball_detector_and_pose_estimator() {
  auto config = make_config();
  config.ball.hsv_lower = {0.0, 0.0, 180.0};
  config.ball.hsv_upper = {179.0, 80.0, 255.0};
  config.ball.min_radius_px = 20.0;
  config.ball.max_radius_px = 120.0;
  config.ball.min_circularity = 0.5;

  cv::Mat image(480, 640, CV_8UC3, cv::Scalar(0, 0, 0));
  cv::circle(image, cv::Point(400, 280), 80, cv::Scalar(255, 255, 255),
             cv::FILLED);
  fan_robot_perception::BallDetector detector(config.ball,
                                              config.calibration);
  const auto detection = detector.detect(image);
  CHECK(detection.has_value());
  CHECK(near(detection->center_px.x, 400.0, 1.0));
  CHECK(near(detection->center_px.y, 280.0, 1.0));
  CHECK(near(detection->radius_px, 80.0, 1.0));
  CHECK(detection->circularity >= config.ball.min_circularity);

  fan_robot_perception::BallPoseEstimator estimator(config);
  const auto measurement = estimator.estimate(*detection);
  CHECK(measurement.has_value());
  const double expected_z =
      std::sqrt(std::pow(800.0 * 0.02 / 80.0, 2.0) + 0.02 * 0.02);
  CHECK(near(measurement->position_m[0],
             (400.0 - 320.0) * expected_z / 800.0, 1e-3));
  CHECK(near(measurement->position_m[1],
             (280.0 - 240.0) * expected_z / 800.0, 1e-3));
  CHECK(near(measurement->position_m[2], expected_z, 1e-3));
  CHECK(!measurement->orientation_valid);

  config.method = fan_robot_perception::PerceptionMethod::ball_silhouette;
  const auto source = fan_robot_perception::make_perception_source(config);
  const auto source_measurement = source->measure(image);
  CHECK(source_measurement.has_value());
  CHECK(!source_measurement->orientation_valid);
}

void test_ball_calibration_from_known_positions() {
  auto config = make_config();
  config.ball.hsv_lower = {170.0, 150.0, 100.0};
  config.ball.hsv_upper = {10.0, 255.0, 255.0};
  const double radius_m = config.ball.diameter_m * 0.5;
  const double depth_m =
      std::sqrt(std::pow(800.0 * radius_m / 70.0, 2.0) + radius_m * radius_m);
  const std::array<cv::Vec3d, 3> positions = {
      cv::Vec3d{0.0, 0.0, depth_m},
      cv::Vec3d{0.025, -0.01, depth_m},
      cv::Vec3d{-0.02, 0.015, depth_m},
  };
  std::vector<fan_robot_perception::BallCalibrationSample> samples;
  for (std::size_t index = 0; index < positions.size(); ++index) {
    const auto projection =
        fan_robot_perception::project_ball_to_undistorted_image(
            positions[index], config.calibration, config.ball.diameter_m);
    CHECK(projection.has_value());
    cv::Mat image(480, 640, CV_8UC3, cv::Scalar(0, 0, 0));
    cv::circle(image, projection->center_px,
               static_cast<int>(std::lround(projection->radius_px)),
               cv::Scalar(0, 0, 255), cv::FILLED, cv::LINE_AA);
    samples.push_back({"sample-" + std::to_string(index), std::move(image),
                       positions[index]});
  }

  const auto result = fan_robot_perception::calibrate_ball_silhouette(
      samples, config.calibration, config.ball, config.ball.diameter_m);
  CHECK(result.hsv_recommendation.has_value());
  CHECK(result.hsv_recommendation->sampled_pixels > 1000);
  CHECK(near(result.recommended_config.diameter_m, config.ball.diameter_m));
  CHECK(result.recommended_config.hsv_lower[0] >
        result.recommended_config.hsv_upper[0]);
  CHECK(result.recommended_config.hsv_lower[2] > 200.0);
  CHECK(result.metrics.sample_count == samples.size());
  CHECK(result.metrics.detected_count == samples.size());
  CHECK(near(result.metrics.detection_rate, 1.0));
  CHECK(result.metrics.position_rmse_m < 0.003);
  for (const auto &observation : result.observations) {
    CHECK(observation.detection.has_value());
    CHECK(observation.error_m.has_value());
    CHECK(observation.effective_diameter_m.has_value());
    CHECK(
        near(*observation.effective_diameter_m, config.ball.diameter_m, 0.001));
  }
}

void test_ball_detector_accepts_wrapped_hue_range() {
  auto config = make_config();
  config.ball.hsv_lower = {170.0, 150.0, 100.0};
  config.ball.hsv_upper = {10.0, 255.0, 255.0};
  config.ball.min_radius_px = 10.0;
  config.ball.max_radius_px = 100.0;
  cv::Mat image(480, 640, CV_8UC3, cv::Scalar(0, 0, 0));
  cv::circle(image, cv::Point(320, 240), 50, cv::Scalar(0, 0, 255), cv::FILLED);
  fan_robot_perception::BallDetector detector(config.ball, config.calibration);
  CHECK(detector.detect(image).has_value());
}

void test_tracker_prediction_and_expiry() {
  fan_robot_perception::FilterConfig config;
  config.max_prediction_age = 80ms;
  fan_robot_perception::ObjectTracker tracker("ball-01", config);
  const auto start = fan_robot_perception::SteadyClock::time_point{};
  fan_robot_perception::PoseMeasurement first;
  first.object_id = "ball-01";
  first.position_m = {0.0, 0.0, 0.10};
  first.world_from_object = fan_robot_perception::make_rigid_transform_rpy(
      first.position_m, {0.0, 0.0, 0.4});
  first.reprojection_error_px = 0.5;
  const auto observed = tracker.update(first, start, 100);
  CHECK(observed.valid);
  CHECK(observed.observed);
  CHECK(observed.orientation_valid);
  CHECK(near(observed.orientation_wxyz[0], std::cos(0.2)));
  CHECK(near(observed.orientation_wxyz[3], std::sin(0.2)));

  fan_robot_perception::PoseMeasurement second = first;
  second.position_m = {0.002, 0.0, 0.10};
  const auto updated = tracker.update(second, start + 20ms, 200);
  CHECK(updated.valid);
  CHECK(updated.observed);
  CHECK(updated.orientation_valid);
  const auto predicted = tracker.update(std::nullopt, start + 60ms, 300);
  CHECK(predicted.valid);
  CHECK(!predicted.observed);
  CHECK(!predicted.orientation_valid);
  const auto expired = tracker.update(std::nullopt, start + 101ms, 400);
  CHECK(!expired.valid);
}

void test_observation_messagepack_contract() {
  fan_robot_perception::TrackedObservation observation;
  observation.sequence = 7;
  observation.source_time_ns = 123;
  observation.object_id = "ball-01";
  observation.valid = true;
  observation.observed = true;
  observation.orientation_valid = true;
  observation.position_m = {0.01, -0.02, 0.18};
  observation.velocity_mps = {0.0, 0.0, 0.01};
  const auto valid_payload =
      fan_robot_perception::serialize_observation(observation);
  CHECK(!valid_payload.empty());
  CHECK(valid_payload.front() != static_cast<std::uint8_t>('{'));
  const auto valid =
      fan_robot_perception::deserialize_observation(byte_view(valid_payload));
  CHECK(valid.sequence == 7);
  CHECK(valid.source_time_ns == 123);
  CHECK(valid.object_id == "ball-01");
  CHECK(valid.valid);
  CHECK(valid.observed);
  CHECK(valid.orientation_valid);
  CHECK(near(valid.position_m[0], 0.01));
  CHECK(near(valid.position_m[1], -0.02));
  CHECK(near(valid.position_m[2], 0.18));
  CHECK(near(valid.velocity_mps[2], 0.01));
  CHECK(near(valid.orientation_wxyz[0], 1.0));
  CHECK(near(valid.covariance(5, 5), 1.0));

  observation.valid = false;
  observation.orientation_valid = false;
  const auto invalid_payload =
      fan_robot_perception::serialize_observation(observation);
  const auto invalid =
      fan_robot_perception::deserialize_observation(byte_view(invalid_payload));
  CHECK(!invalid.valid);
  CHECK(!invalid.orientation_valid);

  bool rejected_json = false;
  try {
    static_cast<void>(fan_robot_perception::deserialize_observation(
        R"({"position":[0.01,-0.02,0.18]})"));
  } catch (const std::invalid_argument &) {
    rejected_json = true;
  }
  CHECK(rejected_json);

  const auto request =
      fan_robot_perception::serialize_jpeg_publication_request(true);
  CHECK(fan_robot_perception::deserialize_jpeg_publication_request(
      byte_view(request)));
  const auto state =
      fan_robot_perception::serialize_jpeg_publication_state(false);
  CHECK(!fan_robot_perception::deserialize_jpeg_publication_state(
      byte_view(state)));
}

void test_default_config_is_valid_but_uncalibrated() {
  const auto source_dir =
      std::filesystem::path(FAN_ROBOT_PERCEPTION_SOURCE_DIR);
  const auto temporary_home =
      std::filesystem::temp_directory_path() /
      ("fan_robot_perception_home_" +
       std::to_string(fan_robot_perception::SteadyClock::now()
                          .time_since_epoch()
                          .count()));
  std::filesystem::create_directories(temporary_home);

  const char *original_home_value = std::getenv("HOME");
  const bool had_original_home = original_home_value != nullptr;
  const std::string original_home =
      had_original_home ? original_home_value : "";
  CHECK(setenv("HOME", temporary_home.c_str(), 1) == 0);
  const auto calibration_path =
      fan_robot_perception::load_calibration_path_from_config(
          source_dir / "config/default.toml");
  CHECK(calibration_path == temporary_home / "calibration.toml");
  fan_robot_perception::save_calibration(
      calibration_path, fan_robot_perception::CalibrationData{});
  const auto config = fan_robot_perception::load_perception_config(
      source_dir / "config/default.toml");
  if (had_original_home) {
    CHECK(setenv("HOME", original_home.c_str(), 1) == 0);
  } else {
    CHECK(unsetenv("HOME") == 0);
  }

  CHECK(config.target_object_id == "ball-01");
  CHECK(config.camera.device == "/dev/350hz-camera");
  CHECK(near(config.camera.fps, 250.0));
  CHECK(near(config.camera.exposure, 10.0));
  CHECK(config.camera.auto_exposure);
  CHECK(!config.camera.disable_dynamic_framerate);
  CHECK(config.method == fan_robot_perception::PerceptionMethod::ball_silhouette);
  CHECK(config.apriltag.dictionary ==
        fan_robot_perception::AprilTagDictionary::tag36h11);
  CHECK(near(config.ball.diameter_m, 0.04));
  CHECK(config.markers.size() == 1);
  CHECK(config.markers.front().marker_id == 1);
  CHECK(near(config.markers.front().side_length_m, 0.01));
  CHECK(config.zenoh.image_service_key == "fan_robot/perception/debug/camera");
  CHECK(config.zenoh.image_jpeg_quality == 82);
  CHECK(!config.calibration.intrinsics_calibrated);
  CHECK(config.calibration.world_calibrated);
  CHECK(config.calibration.world_from_camera == cv::Matx44d::eye());
  CHECK(config.calibration_path == temporary_home / "calibration.toml");
  CHECK(config.ball_calibration_path ==
        temporary_home / "ball_calibration.toml");
  std::filesystem::remove_all(temporary_home);
}

void test_ball_method_is_selected_from_config() {
  const auto source_dir =
      std::filesystem::path(FAN_ROBOT_PERCEPTION_SOURCE_DIR);
  const auto temporary_dir =
      std::filesystem::temp_directory_path() /
      ("fan_robot_ball_method_" +
       std::to_string(fan_robot_perception::SteadyClock::now()
                          .time_since_epoch()
                          .count()));
  std::filesystem::create_directories(temporary_dir);
  const auto calibration_path = temporary_dir / "calibration.toml";
  const auto config_path = temporary_dir / "config.toml";
  fan_robot_perception::CalibrationData calibration;
  calibration.intrinsics_calibrated = true;
  calibration.image_width = 1280;
  calibration.image_height = 720;
  calibration.camera_matrix = {800.0, 0.0, 640.0, 0.0, 800.0,
                               360.0, 0.0, 0.0,   1.0};
  calibration.distortion_coefficients = {0.0, 0.0, 0.0, 0.0, 0.0};
  fan_robot_perception::save_calibration(calibration_path, calibration);

  auto root = toml::parse_file((source_dir / "config/default.toml").string());
  root.insert_or_assign("calibration_path", calibration_path.string());
  root.insert_or_assign("ball_calibration_path",
      (temporary_dir / "ball_calibration.toml").string());
  root["perception"].as_table()->insert_or_assign("method", "ball_silhouette");
  root["ball"].as_table()->insert_or_assign("hsv_lower", toml::array{170.0, 150.0, 100.0});
  root["ball"].as_table()->insert_or_assign("hsv_upper", toml::array{10.0, 255.0, 255.0});
  root.insert_or_assign("markers", toml::array{});
  write_toml(config_path, root);

  const auto config =
      fan_robot_perception::load_perception_config(config_path);
  CHECK(config.method == fan_robot_perception::PerceptionMethod::ball_silhouette);
  CHECK(near(config.ball.hsv_lower[0], 170.0));
  CHECK(near(config.ball.hsv_upper[0], 10.0));
  CHECK(config.markers.empty());
  const auto source_impl = fan_robot_perception::make_perception_source(config);
  CHECK(source_impl != nullptr);

  root["ball"].as_table()->insert_or_assign("hsv_lower", toml::array{180.0, 150.0, 100.0});
  write_toml(config_path, root);
  bool rejected_invalid_hue = false;
  try {
    static_cast<void>(
        fan_robot_perception::load_perception_config(config_path));
  } catch (const std::invalid_argument &) {
    rejected_invalid_hue = true;
  }
  CHECK(rejected_invalid_hue);
  std::filesystem::remove_all(temporary_dir);
}

void test_ball_calibration_config_is_minimal_overlay() {
  const auto source_dir =
      std::filesystem::path(FAN_ROBOT_PERCEPTION_SOURCE_DIR);
  const auto temporary_dir =
      std::filesystem::temp_directory_path() /
      ("fan_robot_ball_calibration_config_" +
       std::to_string(fan_robot_perception::SteadyClock::now()
                          .time_since_epoch()
                          .count()));
  std::filesystem::create_directories(temporary_dir);
  const auto camera_calibration_path = temporary_dir / "camera.toml";
  const auto ball_calibration_path = temporary_dir / "ball.toml";
  const auto config_path = temporary_dir / "config.toml";

  fan_robot_perception::CalibrationData camera_calibration;
  camera_calibration.intrinsics_calibrated = true;
  camera_calibration.image_width = 1280;
  camera_calibration.image_height = 720;
  camera_calibration.camera_matrix = {800.0, 0.0, 640.0, 0.0, 800.0,
                                      360.0, 0.0, 0.0,   1.0};
  camera_calibration.distortion_coefficients = {0.0, 0.0, 0.0, 0.0, 0.0};
  fan_robot_perception::save_calibration(camera_calibration_path,
                                         camera_calibration);

  auto root = toml::parse_file((source_dir / "config/default.toml").string());
  root.insert_or_assign("calibration_path", camera_calibration_path.string());
  root.insert_or_assign("ball_calibration_path", ball_calibration_path.string());
  root["perception"].as_table()->insert_or_assign("method", "ball_silhouette");
  root["ball"].as_table()->insert_or_assign("hsv_lower", toml::array{10.0, 20.0, 30.0});
  root["ball"].as_table()->insert_or_assign("hsv_upper", toml::array{40.0, 200.0, 220.0});
  root["ball"].as_table()->insert_or_assign("morphology_kernel_size", 5);
  write_toml(config_path, root);

  fan_robot_perception::BallDetectionConfig calibrated;
  calibrated.diameter_m = 0.0398;
  calibrated.hsv_lower = {35.0, 100.0, 120.0};
  calibrated.hsv_upper = {60.0, 230.0, 250.0};
  calibrated.morphology_kernel_size = 9;
  calibrated.min_radius_px = 12.0;
  calibrated.max_radius_px = 90.0;
  calibrated.min_circularity = 0.72;
  fan_robot_perception::save_ball_calibration_config(ball_calibration_path,
                                                     calibrated);

  const auto calibration_toml = toml::parse_file(ball_calibration_path.string());
  CHECK(calibration_toml.size() == 7);
  CHECK(calibration_toml["schema_version"].value<int>() == 1);
  CHECK(!calibration_toml.contains("ball"));
  CHECK(!calibration_toml.contains("perception"));
  CHECK(!calibration_toml.contains("morphology_kernel_size"));

  const auto config =
      fan_robot_perception::load_perception_config(config_path);
  CHECK(near(config.ball.diameter_m, calibrated.diameter_m));
  CHECK(config.ball.hsv_lower == calibrated.hsv_lower);
  CHECK(config.ball.hsv_upper == calibrated.hsv_upper);
  CHECK(config.ball.morphology_kernel_size == 5);
  CHECK(near(config.ball.min_radius_px, calibrated.min_radius_px));
  CHECK(near(config.ball.max_radius_px, calibrated.max_radius_px));
  CHECK(near(config.ball.min_circularity, calibrated.min_circularity));
  const auto base_config =
      fan_robot_perception::load_perception_config(config_path, false);
  CHECK(near(base_config.ball.diameter_m, 0.04));
  CHECK(base_config.ball.hsv_lower == cv::Vec3d(10.0, 20.0, 30.0));
  CHECK(base_config.ball.morphology_kernel_size == 5);
  CHECK(near(base_config.ball.min_radius_px, 3.0));

  fan_robot_perception::save_ball_calibration_config(ball_calibration_path,
                                                     calibrated, false);
  const auto no_hsv_toml = toml::parse_file(ball_calibration_path.string());
  CHECK(no_hsv_toml.size() == 5);
  CHECK(!no_hsv_toml.contains("hsv_lower"));
  CHECK(!no_hsv_toml.contains("hsv_upper"));
  const auto config_without_calibrated_hsv =
      fan_robot_perception::load_perception_config(config_path);
  CHECK(config_without_calibrated_hsv.ball.hsv_lower ==
        cv::Vec3d(10.0, 20.0, 30.0));
  CHECK(config_without_calibrated_hsv.ball.hsv_upper ==
        cv::Vec3d(40.0, 200.0, 220.0));

  std::filesystem::remove_all(temporary_dir);
}

void test_calibration_transform_toml_uses_xyz_wxyz() {
  const auto path = std::filesystem::temp_directory_path() /
                    ("fan_robot_calibration_" +
                     std::to_string(fan_robot_perception::SteadyClock::now()
                                        .time_since_epoch()
                                        .count()) +
                     ".toml");
  fan_robot_perception::CalibrationData calibration;
  calibration.world_from_camera =
      fan_robot_perception::make_rigid_transform_rpy({0.12, -0.34, 0.56},
                                                     {0.2, -0.1, 0.4});
  fan_robot_perception::save_calibration(path, calibration);

  const auto root = toml::parse_file(path.string());
  CHECK(root["schema_version"].value<int>() == 2);
  CHECK(root["world_from_camera"].is_array());
  CHECK(root["world_from_camera"].as_array()->size() == 7);
  CHECK(near(root["world_from_camera"][0].value<double>().value(), 0.12));
  CHECK(near(root["world_from_camera"][1].value<double>().value(), -0.34));
  CHECK(near(root["world_from_camera"][2].value<double>().value(), 0.56));
  CHECK(near(root["world_from_camera"][3].value<double>().value(),
             std::cos(0.1) * std::cos(-0.05) * std::cos(0.2) +
                 std::sin(0.1) * std::sin(-0.05) * std::sin(0.2),
             1e-5));

  const auto loaded = fan_robot_perception::load_calibration(path);
  for (int row = 0; row < 4; ++row) {
    for (int column = 0; column < 4; ++column) {
      CHECK(near(loaded.world_from_camera(row, column),
                 calibration.world_from_camera(row, column)));
    }
  }
  std::filesystem::remove(path);
}

void test_default_camera_calibration_config() {
  const auto source_dir =
      std::filesystem::path(FAN_ROBOT_PERCEPTION_SOURCE_DIR);
  const auto config = fan_robot_perception::load_camera_calibration_config(
      source_dir / "config/camera_calibration.toml");
  CHECK(config.board_columns == 9);
  CHECK(config.board_rows == 6);
  CHECK(near(config.square_size_m, 0.02));
}

} // namespace

int main() {
  test_rigid_transform_round_trip();
  test_apriltag_detector_decodes_configured_id();
  test_apriltag_detector_decodes_small_marker();
  test_ball_detector_and_pose_estimator();
  test_ball_calibration_from_known_positions();
  test_ball_detector_accepts_wrapped_hue_range();
  test_pose_estimation_from_projected_corners();
  test_tracker_prediction_and_expiry();
  test_observation_messagepack_contract();
  test_default_camera_calibration_config();
  test_default_config_is_valid_but_uncalibrated();
  test_ball_method_is_selected_from_config();
  test_ball_calibration_config_is_minimal_overlay();
  test_calibration_transform_toml_uses_xyz_wxyz();
  std::cout << "fan_robot_perception tests passed\n";
  return 0;
}
