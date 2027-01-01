#include <algorithm>
#include <array>
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <nlohmann/json.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "fan_robot_perception/apriltag_detector.hpp"
#include "fan_robot_perception/camera.hpp"
#include "fan_robot_perception/capture_monitor.hpp"
#include "fan_robot_perception/config.hpp"
#include "fan_robot_perception/transforms.hpp"

namespace {
using Json = nlohmann::json;
using namespace fan_robot_perception;

struct Arguments {
  std::filesystem::path config, preset, calibration, output{"calibration/ball"};
  std::string device;
  int count{}, web_port{8003};
};

std::string next_arg(int &index, int argc, char **argv,
                     const std::string &name) {
  if (index + 1 >= argc) throw std::invalid_argument("missing value for " + name);
  return argv[++index];
}

std::filesystem::path package_file(const std::string &name) {
  return std::filesystem::path(ament_index_cpp::get_package_share_directory(
             "fan_robot_perception")) /
         "config" / name;
}

Arguments parse_arguments(int argc, char **argv) {
  Arguments result;
  for (int index = 1; index < argc; ++index) {
    const std::string argument = argv[index];
    if (argument == "--config") result.config = next_arg(index, argc, argv, argument);
    else if (argument == "--preset") result.preset = next_arg(index, argc, argv, argument);
    else if (argument == "--calibration") result.calibration = next_arg(index, argc, argv, argument);
    else if (argument == "--output") result.output = next_arg(index, argc, argv, argument);
    else if (argument == "--device") result.device = next_arg(index, argc, argv, argument);
    else if (argument == "--count") result.count = std::stoi(next_arg(index, argc, argv, argument));
    else if (argument == "--web-port") result.web_port = std::stoi(next_arg(index, argc, argv, argument));
    else if (argument == "--help") { std::cout << "fan_robot_ball_capture [--config FILE] [--preset FILE] [--calibration FILE] [--output DIR] [--device DEV] [--web-port PORT] [--count N]\n"; std::exit(0); }
    else throw std::invalid_argument("unknown argument: " + argument);
  }
  if (result.config.empty()) result.config = package_file("default.toml");
  if (result.preset.empty()) result.preset = package_file("ball_calibration_preset.toml");
  if (result.count < 0 || result.web_port < 1 || result.web_port > 65535) throw std::invalid_argument("invalid capture arguments");
  return result;
}

std::array<cv::Point3f, 4> marker_points(double size) {
  const float half = static_cast<float>(size * 0.5);
  return {cv::Point3f{-half, half, 0.0F}, cv::Point3f{half, half, 0.0F},
          cv::Point3f{half, -half, 0.0F}, cv::Point3f{-half, -half, 0.0F}};
}

struct TagPose { cv::Matx44d camera_from_marker; double error_px{}; };

std::optional<TagPose> estimate_pose(const AprilTagDetection &detection,
                                     const CalibrationData &calibration,
                                     double marker_size) {
  const auto object = marker_points(marker_size);
  const std::vector<cv::Point2f> image(detection.corners.begin(), detection.corners.end());
  cv::Mat rvec, tvec;
  if (!cv::solvePnP(object, image, cv::Mat(calibration.camera_matrix),
                    cv::Mat(calibration.distortion_coefficients), rvec, tvec,
                    false, cv::SOLVEPNP_ITERATIVE)) return std::nullopt;
  std::vector<cv::Point2f> projected;
  cv::projectPoints(object, rvec, tvec, cv::Mat(calibration.camera_matrix),
                    cv::Mat(calibration.distortion_coefficients), projected);
  double squared = 0.0;
  for (std::size_t i = 0; i < projected.size(); ++i) {
    const cv::Point2f residual = projected[i] - image[i]; squared += residual.dot(residual);
  }
  cv::Mat rotation; cv::Rodrigues(rvec, rotation); rotation.convertTo(rotation, CV_64F);
  cv::Matx33d matrix;
  for (int row = 0; row < 3; ++row) for (int col = 0; col < 3; ++col) matrix(row, col) = rotation.at<double>(row, col);
  return TagPose{make_rigid_transform(matrix, cv::Vec3d{tvec.at<double>(0), tvec.at<double>(1), tvec.at<double>(2)}), std::sqrt(squared / projected.size())};
}

Json transform_json(const cv::Matx44d &transform) {
  const cv::Vec4d q = transform_rotation_quaternion_wxyz(transform);
  return {transform(0, 3), transform(1, 3), transform(2, 3), q[0], q[1], q[2], q[3]};
}

void write_meta(const std::filesystem::path &path, const Json &meta) {
  std::ofstream output(path);
  if (!output) throw std::runtime_error("cannot write metadata: " + path.string());
  output << meta.dump(2) << '\n';
}

void publish_preview(CaptureMonitor &monitor, const cv::Mat &image,
                     const AprilTagDetection *tag) {
  cv::Mat preview = image.clone();
  if (tag) for (const auto &corner : tag->corners) cv::circle(preview, corner, 5, {0, 255, 0}, 2);
  std::vector<unsigned char> jpeg;
  if (!cv::imencode(".jpg", preview, jpeg, {cv::IMWRITE_JPEG_QUALITY, 82})) throw std::runtime_error("cannot encode web preview as JPEG");
  monitor.publish_preview(std::move(jpeg));
}
} // namespace

int main(int argc, char **argv) {
  std::unique_ptr<CaptureMonitor> monitor; CaptureMonitorStatus status; bool monitor_started = false;
  try {
    const Arguments arguments = parse_arguments(argc, argv);
    const auto config = load_perception_config(arguments.config);
    const auto preset = load_ball_calibration_preset(arguments.preset);
    const auto calibration = load_calibration(arguments.calibration.empty() ? config.calibration_path : arguments.calibration);
    if (!calibration.intrinsics_calibrated) throw std::invalid_argument("camera intrinsics calibration is required");
    auto camera_config = config.camera; if (!arguments.device.empty()) camera_config.device = arguments.device;
    std::filesystem::create_directories(arguments.output);
    const int target_count = arguments.count > 0
                                 ? arguments.count
                                 : preset.frames_per_pose *
                                       preset.minimum_pose_count;
    status.title = "球体标定采集";
    status.target = target_count; status.device = camera_config.device; status.width = camera_config.width; status.height = camera_config.height; status.output = arguments.output.string(); status.message = "正在打开相机";
    monitor = std::make_unique<CaptureMonitor>(status); std::string listen_error;
    if (!monitor->start(arguments.web_port, listen_error)) {
      throw std::runtime_error(listen_error);
    }
    monitor_started = true;
    Camera camera(camera_config); AprilTagConfig tag_config; tag_config.dictionary = preset.dictionary; tag_config.refine_corners = true; AprilTagDetector detector(tag_config);
    Json meta = {{"schema_version", 2},
                 {"marker_id", preset.marker_id},
                 {"marker_size_m", preset.side_length_m},
                 {"samples", Json::object()}};
    const auto meta_path = arguments.output / "meta.json";
    write_meta(meta_path, meta);
    std::cout << "web capture: http://127.0.0.1:" << arguments.web_port << '\n';
    auto next_preview = SteadyClock::now(); int failures = 0;
    auto next_auto_capture = SteadyClock::now();
    while (status.saved < target_count) {
      Frame frame; if (!camera.read(frame)) { if (++failures > 100) throw std::runtime_error("camera stopped delivering frames"); continue; } failures = 0;
      const auto detections = detector.detect(frame.image); const auto found = std::find_if(detections.begin(), detections.end(), [&](const auto &d) { return d.marker_id == preset.marker_id; });
      const AprilTagDetection *tag = found == detections.end() ? nullptr : &*found; const auto pose = tag ? estimate_pose(*tag, calibration, preset.side_length_m) : std::nullopt;
      if (!tag) { status.phase = "tag_not_found"; status.message = "未检测到指定 AprilTag"; } else if (!pose) { status.phase = "invalid_pose"; status.message = "无法计算 AprilTag 位姿"; } else if (SteadyClock::now() < next_auto_capture) { status.phase = "interval_wait"; status.message = "已检测到治具，等待自动采集间隔"; } else { status.phase = "ready"; status.message = "已检测到治具，正在自动采集"; }
      if (pose && pose->error_px <= preset.max_reprojection_error_px && SteadyClock::now() >= next_auto_capture) {
          std::ostringstream filename; filename << "pose_" << std::setw(3) << std::setfill('0') << status.saved << ".png"; const auto path = arguments.output / filename.str();
          if (!cv::imwrite(path.string(), frame.image)) throw std::runtime_error("cannot write image: " + path.string());
          Json corners = Json::array(); for (const auto &corner : tag->corners) corners.push_back({corner.x, corner.y});
          meta["samples"][filename.str()] =
              {{"marker_id", preset.marker_id},
               {"tag_corners_px", corners},
               {"camera_from_marker", transform_json(pose->camera_from_marker)},
               {"tag_reprojection_error_px", pose->error_px},
               {"source_time_ns", frame.source_time_ns}};
          write_meta(meta_path, meta);
          ++status.saved; ++status.save_sequence; status.last_saved_file = filename.str(); status.phase = "saved"; status.message = "已保存 " + filename.str();
          next_auto_capture = SteadyClock::now() + std::chrono::milliseconds(200);
      }
      if (status.saved >= target_count) { status.phase = "completed"; status.message = "采集完成"; status.finished = true; }
      monitor->publish_status(status); if (SteadyClock::now() >= next_preview || status.finished) { publish_preview(*monitor, frame.image, tag); next_preview = SteadyClock::now() + std::chrono::milliseconds(100); }
    }
    monitor->publish_status(status); std::this_thread::sleep_for(std::chrono::seconds(2)); monitor->stop(); return 0;
  } catch (const std::exception &error) { std::cerr << "fan_robot_ball_capture: " << error.what() << '\n'; if (monitor_started) { status.phase = "error"; status.message = error.what(); status.error = error.what(); status.finished = true; monitor->publish_status(status); std::this_thread::sleep_for(std::chrono::seconds(2)); monitor->stop(); } return 1; }
}
