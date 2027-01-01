#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

namespace fan_robot_perception {

using SteadyClock = std::chrono::steady_clock;

struct CameraConfig {
  std::string device{"/dev/350hz-camera"};
  std::string backend{"v4l2"};
  int width{1280};
  int height{720};
  double fps{250.0};
  std::string fourcc{"MJPG"};
  double exposure{10.0};
  bool auto_exposure{true};
  bool disable_dynamic_framerate{false};
};

struct CameraCalibrationConfig {
  int board_columns{9};
  int board_rows{6};
  double square_size_m{0.02};
};

struct CalibrationData {
  bool intrinsics_calibrated{};
  bool world_calibrated{true};
  int image_width{};
  int image_height{};
  cv::Matx33d camera_matrix{cv::Matx33d::eye()};
  std::vector<double> distortion_coefficients;
  cv::Matx44d world_from_camera{cv::Matx44d::eye()};
  double camera_rms_error_px{};
  double world_reprojection_error_px{};
};

enum class AprilTagDictionary {
  tag16h5,
  tag25h9,
  tag36h10,
  tag36h11,
};

enum class PerceptionMethod {
  apriltag,
  ball_silhouette,
};

struct AprilTagConfig {
  AprilTagDictionary dictionary{AprilTagDictionary::tag36h11};
  bool refine_corners{true};
};

struct BallDetectionConfig {
  double diameter_m{0.04};
  cv::Vec3d hsv_lower{0.0, 0.0, 140.0};
  cv::Vec3d hsv_upper{179.0, 160.0, 255.0};
  int morphology_kernel_size{3};
  double min_radius_px{3.0};
  double max_radius_px{300.0};
  double min_circularity{0.55};
};

struct BallCalibrationPreset {
  double diameter_m{0.04};
  AprilTagDictionary dictionary{AprilTagDictionary::tag36h11};
  int marker_id{1};
  double side_length_m{0.01};
  double max_reprojection_error_px{2.0};
  cv::Matx44d marker_from_ball{cv::Matx44d::eye()};
  double max_position_rmse_m{0.005};
  double max_position_error_m{0.01};
  int frames_per_pose{5};
  int minimum_pose_count{15};
};

struct MarkerConfig {
  std::string object_id;
  int marker_id{-1};
  double side_length_m{};
  cv::Matx44d marker_from_object{cv::Matx44d::eye()};
};

struct QualityConfig {
  double max_reprojection_error_px{2.0};
  cv::Vec3d workspace_min_m{-0.15, -0.15, 0.0};
  cv::Vec3d workspace_max_m{0.15, 0.15, 0.35};
};

struct FilterConfig {
  double acceleration_std_mps2{3.0};
  double measurement_std_xy_m{0.002};
  double measurement_std_z_m{0.005};
  double initial_velocity_std_mps{0.25};
  double max_position_jump_m{0.08};
  std::chrono::milliseconds max_prediction_age{80};
};

struct ZenohConfig {
  std::string key{"fan_robot/rl/eval/ball_position"};
  std::string control_key{"fan_robot/perception/control"};
  std::string state_key{"fan_robot/perception/state"};
  std::string image_service_key{"fan_robot/perception/debug/camera"};
  int image_jpeg_quality{82};
  int state_rate_hz{10};
  std::chrono::milliseconds control_timeout{300};
  std::string config_path;
  std::string mode{"peer"};
  std::string connect;
  std::string listen;
};

struct PerceptionConfig {
  CameraConfig camera;
  CalibrationData calibration;
  std::filesystem::path calibration_path;
  std::filesystem::path ball_calibration_path;
  PerceptionMethod method{PerceptionMethod::apriltag};
  AprilTagConfig apriltag;
  BallDetectionConfig ball;
  std::string target_object_id{"ball-01"};
  std::vector<MarkerConfig> markers;
  QualityConfig quality;
  FilterConfig filter;
  ZenohConfig zenoh;
};

struct Frame {
  cv::Mat image;
  std::int64_t source_time_ns{};
  SteadyClock::time_point captured_at;
};

struct AprilTagDetection {
  int marker_id{-1};
  std::array<cv::Point2f, 4> corners;
};

struct BallDetection {
  cv::Point2f center_px{};
  float radius_px{};
  double circularity{};
  double contour_error_px{};
};

struct PoseMeasurement {
  std::string object_id;
  cv::Vec3d position_m{};
  cv::Matx44d world_from_object{cv::Matx44d::eye()};
  double reprojection_error_px{};
  bool orientation_valid{true};
};

struct TrackedObservation {
  std::uint64_t sequence{};
  std::int64_t source_time_ns{};
  std::string frame_id{"fan_robot_world"};
  std::string object_id;
  cv::Vec3d position_m{};
  cv::Vec3d velocity_mps{};
  cv::Vec4d orientation_wxyz{1.0, 0.0, 0.0, 0.0};
  cv::Matx<double, 6, 6> covariance{cv::Matx<double, 6, 6>::eye()};
  bool observed{};
  bool valid{};
  bool orientation_valid{};
  double measurement_age_ms{-1.0};
  double reprojection_error_px{};
};

} // namespace fan_robot_perception
