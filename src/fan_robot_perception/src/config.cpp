#include "fan_robot_perception/config.hpp"

#include <cmath>
#include <cstdlib>
#include <fstream>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>

#include <nlohmann/json.hpp>
#include <toml++/toml.h>

#include "fan_robot_perception/transforms.hpp"

namespace fan_robot_perception {
namespace {

using Json = nlohmann::json;

Json load_toml(const std::filesystem::path &path) {
  std::ostringstream contents;
  contents << toml::json_formatter{toml::parse_file(path.string())};
  return Json::parse(contents.str());
}

void save_toml(const std::filesystem::path &path, const toml::table &root) {
  if (!path.parent_path().empty()) std::filesystem::create_directories(path.parent_path());
  std::ofstream stream;
  stream.exceptions(std::ios::failbit | std::ios::badbit);
  stream.open(path);
  stream << root << '\n';
  stream.close();
}

std::filesystem::path expand_home(const std::filesystem::path &path,
                                  const std::string &name) {
  const std::string value = path.string();
  if (value != "~" && value.rfind("~/", 0) != 0) {
    if (!value.empty() && value.front() == '~') {
      throw std::invalid_argument(name +
                                  " only supports '~' for the current user");
    }
    return path;
  }

  const char *home = std::getenv("HOME");
  if (home == nullptr || *home == '\0') {
    throw std::invalid_argument(name + " uses '~' but HOME is not set");
  }
  return value == "~" ? std::filesystem::path(home)
                      : std::filesystem::path(home) / value.substr(2);
}

double finite_number(double result, const std::string &name) {
  if (!std::isfinite(result)) {
    throw std::invalid_argument(name + " must be finite");
  }
  return result;
}

double finite_number(const Json &value, const std::string &name) {
  return finite_number(value.get<double>(), name);
}

cv::Vec3d parse_vec3(const Json &value, const std::string &name) {
  if (!value.is_array() || value.size() != 3) {
    throw std::invalid_argument(name + " must contain three values");
  }
  return {finite_number(value.at(0), name), finite_number(value.at(1), name),
          finite_number(value.at(2), name)};
}

cv::Matx33d parse_matx33(const Json &value, const std::string &name) {
  if (!value.is_array() || value.size() != 3) {
    throw std::invalid_argument(name + " must be a 3x3 array");
  }
  cv::Matx33d result;
  for (int row = 0; row < 3; ++row) {
    if (!value.at(row).is_array() || value.at(row).size() != 3) {
      throw std::invalid_argument(name + " must be a 3x3 array");
    }
    for (int column = 0; column < 3; ++column) {
      result(row, column) = finite_number(value.at(row).at(column), name);
    }
  }
  return result;
}

cv::Matx44d parse_matx44(const Json &value, const std::string &name) {
  if (!value.is_array() || value.size() != 4) {
    throw std::invalid_argument(name + " must be a 4x4 array");
  }
  cv::Matx44d result;
  for (int row = 0; row < 4; ++row) {
    if (!value.at(row).is_array() || value.at(row).size() != 4) {
      throw std::invalid_argument(name + " must be a 4x4 array");
    }
    for (int column = 0; column < 4; ++column) {
      result(row, column) = finite_number(value.at(row).at(column), name);
    }
  }
  if (!is_rigid_transform(result)) {
    throw std::invalid_argument(name + " must be a rigid transform");
  }
  return result;
}

cv::Matx44d parse_transform_xyz_wxyz(const Json &value,
                                     const std::string &name) {
  if (!value.is_array() || value.size() != 7) {
    throw std::invalid_argument(
        name + " must contain [x, y, z, qw, qx, qy, qz]");
  }

  const cv::Vec3d translation(
      finite_number(value.at(0), name), finite_number(value.at(1), name),
      finite_number(value.at(2), name));
  cv::Vec4d quaternion(
      finite_number(value.at(3), name), finite_number(value.at(4), name),
      finite_number(value.at(5), name), finite_number(value.at(6), name));
  const double norm = std::sqrt(quaternion.dot(quaternion));
  if (!std::isfinite(norm) || norm <= 1e-12) {
    throw std::invalid_argument(name + " quaternion must be non-zero");
  }
  quaternion *= 1.0 / norm;

  const double w = quaternion[0];
  const double x = quaternion[1];
  const double y = quaternion[2];
  const double z = quaternion[3];
  const cv::Matx33d rotation(
      1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w),
      2.0 * (x * z + y * w), 2.0 * (x * y + z * w),
      1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w),
      2.0 * (x * z - y * w), 2.0 * (y * z + x * w),
      1.0 - 2.0 * (x * x + y * y));
  return make_rigid_transform(rotation, translation);
}

cv::Matx44d parse_rigid_transform(const Json &value, const std::string &name) {
  // Keep accepting the legacy matrix form while all written config uses the
  // compact xyz + wxyz representation.
  return value.is_array() && value.size() == 4
             ? parse_matx44(value, name)
             : parse_transform_xyz_wxyz(value, name);
}

toml::array matx33_toml(const cv::Matx33d &matrix) {
  toml::array result;
  for (int row = 0; row < 3; ++row) {
    result.push_back(toml::array{matrix(row, 0), matrix(row, 1), matrix(row, 2)});
  }
  return result;
}

toml::array transform_xyz_wxyz_toml(const cv::Matx44d &matrix) {
  const cv::Vec4d quaternion = transform_rotation_quaternion_wxyz(matrix);
  toml::array result;
  result.push_back(matrix(0, 3));
  result.push_back(matrix(1, 3));
  result.push_back(matrix(2, 3));
  result.push_back(quaternion[0]);
  result.push_back(quaternion[1]);
  result.push_back(quaternion[2]);
  result.push_back(quaternion[3]);
  return result;
}

void validate_calibration(const CalibrationData &calibration) {
  if (calibration.image_width < 0 || calibration.image_height < 0 ||
      !is_rigid_transform(calibration.world_from_camera)) {
    throw std::invalid_argument("calibration dimensions or transform invalid");
  }
  if (calibration.intrinsics_calibrated &&
      (calibration.image_width <= 0 || calibration.image_height <= 0 ||
       calibration.camera_matrix(0, 0) <= 0.0 ||
       calibration.camera_matrix(1, 1) <= 0.0)) {
    throw std::invalid_argument("calibrated intrinsics are invalid");
  }
  for (double coefficient : calibration.distortion_coefficients) {
    if (!std::isfinite(coefficient)) {
      throw std::invalid_argument(
          "distortion coefficients must contain finite values");
    }
  }
}

void overlay_ball_config(BallDetectionConfig &config, const Json &root,
                         bool include_morphology,
                         const std::string &name) {
  if (root.contains("diameter_m")) {
    config.diameter_m =
        finite_number(root.at("diameter_m"), name + ".diameter_m");
  }
  if (root.contains("hsv_lower")) {
    config.hsv_lower =
        parse_vec3(root.at("hsv_lower"), name + ".hsv_lower");
  }
  if (root.contains("hsv_upper")) {
    config.hsv_upper =
        parse_vec3(root.at("hsv_upper"), name + ".hsv_upper");
  }
  if (include_morphology && root.contains("morphology_kernel_size")) {
    config.morphology_kernel_size =
        root.at("morphology_kernel_size").get<int>();
  }
  if (root.contains("min_radius_px")) {
    config.min_radius_px =
        finite_number(root.at("min_radius_px"), name + ".min_radius_px");
  }
  if (root.contains("max_radius_px")) {
    config.max_radius_px =
        finite_number(root.at("max_radius_px"), name + ".max_radius_px");
  }
  if (root.contains("min_circularity")) {
    config.min_circularity = finite_number(root.at("min_circularity"),
                                            name + ".min_circularity");
  }
}

void validate_ball_config(const BallDetectionConfig &config) {
  if (config.diameter_m <= 0.0 || config.morphology_kernel_size < 0 ||
      (config.morphology_kernel_size > 1 &&
       config.morphology_kernel_size % 2 == 0) ||
      config.min_radius_px <= 0.0 ||
      config.max_radius_px <= config.min_radius_px ||
      config.min_circularity <= 0.0 || config.min_circularity > 1.0) {
    throw std::invalid_argument("ball configuration is invalid");
  }
  for (int axis = 0; axis < 3; ++axis) {
    const double maximum = axis == 0 ? 179.0 : 255.0;
    if (config.hsv_lower[axis] < 0.0 ||
        config.hsv_lower[axis] > maximum ||
        config.hsv_upper[axis] < 0.0 ||
        config.hsv_upper[axis] > maximum ||
        (axis > 0 && config.hsv_lower[axis] > config.hsv_upper[axis])) {
      throw std::invalid_argument("ball HSV bounds are invalid");
    }
  }
}

std::filesystem::path path_from_config(
    const Json &root, const std::filesystem::path &config_path,
    const std::string &name) {
  auto result = expand_home(root.at(name).get<std::string>(), name);
  if (result.is_relative()) {
    result = config_path.parent_path() / result;
  }
  return result;
}

} // namespace

namespace {

CameraConfig parse_camera_config(const Json &root) {
  const auto &camera = root.at("camera");
  CameraConfig config;
  config.device = camera.at("device").get<std::string>();
  config.backend = camera.value("backend", "v4l2");
  config.width = camera.at("width").get<int>();
  config.height = camera.at("height").get<int>();
  config.fps = finite_number(camera.at("fps"), "camera.fps");
  config.fourcc = camera.value("fourcc", "MJPG");
  config.exposure =
      finite_number(camera.value("exposure", -1.0), "camera.exposure");
  config.auto_exposure = camera.value("auto_exposure", true);
  config.disable_dynamic_framerate =
      camera.value("disable_dynamic_framerate", false);
  if (config.device.empty() || config.width <= 0 || config.height <= 0 ||
      config.fps <= 0.0 ||
      (config.backend != "v4l2" && config.backend != "any") ||
      (!config.fourcc.empty() && config.fourcc.size() != 4)) {
    throw std::invalid_argument("camera configuration is invalid");
  }
  return config;
}

} // namespace

PerceptionMethod parse_perception_method(const std::string &name) {
  if (name == "apriltag") {
    return PerceptionMethod::apriltag;
  }
  if (name == "ball_silhouette") {
    return PerceptionMethod::ball_silhouette;
  }
  throw std::invalid_argument(
      "perception.method must be apriltag or ball_silhouette");
}

AprilTagDictionary parse_apriltag_dictionary(const std::string &name) {
  if (name == "16h5") {
    return AprilTagDictionary::tag16h5;
  }
  if (name == "25h9") {
    return AprilTagDictionary::tag25h9;
  }
  if (name == "36h10") {
    return AprilTagDictionary::tag36h10;
  }
  if (name == "36h11") {
    return AprilTagDictionary::tag36h11;
  }
  throw std::invalid_argument(
      "apriltag.dictionary must be one of 16h5, 25h9, 36h10, or 36h11");
}

int apriltag_dictionary_marker_count(AprilTagDictionary dictionary) {
  switch (dictionary) {
  case AprilTagDictionary::tag16h5:
    return 30;
  case AprilTagDictionary::tag25h9:
    return 35;
  case AprilTagDictionary::tag36h10:
    return 2320;
  case AprilTagDictionary::tag36h11:
    return 587;
  }
  throw std::invalid_argument("unsupported AprilTag dictionary");
}

CalibrationData load_calibration(const std::filesystem::path &path) {
  const Json root = load_toml(path);
  CalibrationData calibration;
  calibration.intrinsics_calibrated =
      root.value("intrinsics_calibrated", false);
  calibration.world_calibrated =
      root.value("world_calibrated", calibration.world_calibrated);
  calibration.image_width = root.value("image_width", 0);
  calibration.image_height = root.value("image_height", 0);
  calibration.camera_matrix =
      parse_matx33(root.at("camera_matrix"), "camera_matrix");
  calibration.distortion_coefficients =
      root.at("distortion_coefficients").get<std::vector<double>>();
  calibration.world_from_camera = parse_rigid_transform(
      root.at("world_from_camera"), "world_from_camera");
  calibration.camera_rms_error_px = finite_number(
      root.value("camera_rms_error_px", 0.0), "camera_rms_error_px");
  calibration.world_reprojection_error_px =
      finite_number(root.value("world_reprojection_error_px", 0.0),
                    "world_reprojection_error_px");
  validate_calibration(calibration);
  return calibration;
}

void save_calibration(const std::filesystem::path &path,
                      const CalibrationData &calibration) {
  validate_calibration(calibration);
  toml::array distortion;
  for (double coefficient : calibration.distortion_coefficients)
    distortion.push_back(coefficient);
  toml::table root;
  root.insert("schema_version", 2);
  root.insert("intrinsics_calibrated", calibration.intrinsics_calibrated);
  root.insert("world_calibrated", calibration.world_calibrated);
  root.insert("image_width", calibration.image_width);
  root.insert("image_height", calibration.image_height);
  root.insert("camera_matrix", matx33_toml(calibration.camera_matrix));
  root.insert("distortion_coefficients", std::move(distortion));
  root.insert("world_from_camera",
              transform_xyz_wxyz_toml(calibration.world_from_camera));
  root.insert("camera_rms_error_px", calibration.camera_rms_error_px);
  root.insert("world_reprojection_error_px", calibration.world_reprojection_error_px);
  save_toml(path, root);
}

std::filesystem::path
load_calibration_path_from_config(const std::filesystem::path &path) {
  return path_from_config(load_toml(path), path, "calibration_path");
}

CameraCalibrationConfig
load_camera_calibration_config(const std::filesystem::path &path) {
  const Json root = load_toml(path);
  const auto &checkerboard = root.at("checkerboard");

  CameraCalibrationConfig config;
  config.board_columns = checkerboard.at("columns").get<int>();
  config.board_rows = checkerboard.at("rows").get<int>();
  config.square_size_m = finite_number(checkerboard.at("square_size_m"),
                                       "checkerboard.square_size_m");
  if (config.board_columns < 2 || config.board_rows < 2 ||
      config.square_size_m <= 0.0) {
    throw std::invalid_argument("checkerboard configuration is invalid");
  }
  return config;
}

CameraConfig load_camera_config(const std::filesystem::path &path) {
  return parse_camera_config(load_toml(path));
}

BallCalibrationPreset
load_ball_calibration_preset(const std::filesystem::path &path) {
  const Json root = load_toml(path);
  BallCalibrationPreset preset;
  const auto &ball = root.at("ball");
  preset.diameter_m =
      finite_number(ball.at("diameter_m"), "ball.diameter_m");
  const auto &apriltag = root.at("apriltag");
  preset.dictionary = parse_apriltag_dictionary(
      apriltag.value("dictionary", "36h11"));
  preset.marker_id = apriltag.at("marker_id").get<int>();
  preset.side_length_m = finite_number(apriltag.at("side_length_m"),
                                       "apriltag.side_length_m");
  preset.max_reprojection_error_px = finite_number(
      apriltag.at("max_reprojection_error_px"),
      "apriltag.max_reprojection_error_px");
  preset.marker_from_ball = parse_rigid_transform(
      apriltag.at("marker_from_ball"), "apriltag.marker_from_ball");
  const auto &validation = root.at("validation");
  preset.max_position_rmse_m = finite_number(
      validation.at("max_position_rmse_m"),
      "validation.max_position_rmse_m");
  preset.max_position_error_m = finite_number(
      validation.at("max_position_error_m"),
      "validation.max_position_error_m");
  const auto &capture = root.value("capture", Json::object());
  preset.frames_per_pose = capture.value("frames_per_pose", 5);
  preset.minimum_pose_count = capture.value("minimum_pose_count", 15);
  if (preset.diameter_m <= 0.0 || preset.marker_id < 0 ||
      preset.marker_id >= apriltag_dictionary_marker_count(preset.dictionary) ||
      preset.side_length_m <= 0.0 ||
      preset.max_reprojection_error_px <= 0.0 ||
      preset.max_position_rmse_m <= 0.0 ||
      preset.max_position_error_m <= 0.0 || preset.frames_per_pose <= 0 ||
      preset.minimum_pose_count <= 0) {
    throw std::invalid_argument("ball calibration preset is invalid");
  }
  return preset;
}

void save_ball_calibration_config(const std::filesystem::path &path,
                                  const BallDetectionConfig &config,
                                  bool include_hsv) {
  validate_ball_config(config);
  toml::table root;
  root.insert("schema_version", 1);
  root.insert("diameter_m", config.diameter_m);
  root.insert("min_radius_px", config.min_radius_px);
  root.insert("max_radius_px", config.max_radius_px);
  root.insert("min_circularity", config.min_circularity);
  if (include_hsv) {
    root.insert("hsv_lower", toml::array{config.hsv_lower[0], config.hsv_lower[1],
                                        config.hsv_lower[2]});
    root.insert("hsv_upper", toml::array{config.hsv_upper[0], config.hsv_upper[1],
                                        config.hsv_upper[2]});
  }
  save_toml(path, root);
}

PerceptionConfig load_perception_config(const std::filesystem::path &path,
                                        bool apply_ball_calibration) {
  const Json root = load_toml(path);
  PerceptionConfig config;

  config.camera = parse_camera_config(root);

  config.calibration_path = path_from_config(root, path, "calibration_path");
  config.ball_calibration_path =
      path_from_config(root, path, "ball_calibration_path");
  config.calibration = load_calibration(config.calibration_path);
  std::string method_name = root.value("perception_method", "apriltag");
  if (root.contains("perception")) {
    method_name = root.at("perception").value("method", method_name);
  }
  config.method = parse_perception_method(method_name);

  const auto apriltag = root.value("apriltag", Json::object());
  config.apriltag.dictionary = parse_apriltag_dictionary(
      apriltag.value("dictionary", "36h11"));
  config.apriltag.refine_corners = apriltag.value("refine_corners", true);

  overlay_ball_config(config.ball, root.value("ball", Json::object()), true,
                      "ball");
  if (apply_ball_calibration &&
      config.method == PerceptionMethod::ball_silhouette &&
      std::filesystem::is_regular_file(config.ball_calibration_path)) {
    const Json calibration_root = load_toml(config.ball_calibration_path);
    if (calibration_root.contains("schema_version") &&
        calibration_root.at("schema_version").get<int>() != 1) {
      throw std::invalid_argument(
          "ball calibration schema_version must be 1");
    }
    const Json &calibrated_ball = calibration_root.contains("ball")
                                      ? calibration_root.at("ball")
                                      : calibration_root;
    overlay_ball_config(config.ball, calibrated_ball, false,
                        "ball_calibration");
  }
  validate_ball_config(config.ball);

  config.target_object_id = root.at("target_object_id").get<std::string>();
  if (config.target_object_id.empty()) {
    throw std::invalid_argument("target_object_id must not be empty");
  }

  std::set<int> marker_ids;
  bool target_has_marker = false;
  for (const auto &marker_json :
       root.value("markers", Json::array())) {
    MarkerConfig marker;
    marker.object_id = marker_json.at("object_id").get<std::string>();
    marker.marker_id = marker_json.at("marker_id").get<int>();
    marker.side_length_m =
        finite_number(marker_json.at("side_length_m"), "markers.side_length_m");
    marker.marker_from_object = parse_rigid_transform(
        marker_json.at("marker_from_object"), "markers.marker_from_object");
    if (marker.object_id.empty() || marker.marker_id < 0 ||
        marker.marker_id >=
            apriltag_dictionary_marker_count(config.apriltag.dictionary) ||
        marker.side_length_m <= 0.0 ||
        !marker_ids.insert(marker.marker_id).second) {
      throw std::invalid_argument("marker configuration is invalid");
    }
    target_has_marker |= marker.object_id == config.target_object_id;
    config.markers.push_back(std::move(marker));
  }
  if (config.method == PerceptionMethod::apriltag && !target_has_marker) {
    throw std::invalid_argument("target object has no configured marker");
  }

  const auto &quality = root.at("quality");
  config.quality.max_reprojection_error_px =
      finite_number(quality.at("max_reprojection_error_px"),
                    "quality.max_reprojection_error_px");
  config.quality.workspace_min_m =
      parse_vec3(quality.at("workspace_min_m"), "quality.workspace_min_m");
  config.quality.workspace_max_m =
      parse_vec3(quality.at("workspace_max_m"), "quality.workspace_max_m");
  if (config.quality.max_reprojection_error_px <= 0.0) {
    throw std::invalid_argument("maximum reprojection error must be positive");
  }
  for (int axis = 0; axis < 3; ++axis) {
    if (config.quality.workspace_min_m[axis] >=
        config.quality.workspace_max_m[axis]) {
      throw std::invalid_argument("workspace bounds are invalid");
    }
  }

  const auto &filter = root.at("filter");
  config.filter.acceleration_std_mps2 = finite_number(
      filter.at("acceleration_std_mps2"), "filter.acceleration_std_mps2");
  config.filter.measurement_std_xy_m = finite_number(
      filter.at("measurement_std_xy_m"), "filter.measurement_std_xy_m");
  config.filter.measurement_std_z_m = finite_number(
      filter.at("measurement_std_z_m"), "filter.measurement_std_z_m");
  config.filter.initial_velocity_std_mps = finite_number(
      filter.at("initial_velocity_std_mps"), "filter.initial_velocity_std_mps");
  config.filter.max_position_jump_m = finite_number(
      filter.at("max_position_jump_m"), "filter.max_position_jump_m");
  const int max_prediction_ms = filter.at("max_prediction_ms").get<int>();
  config.filter.max_prediction_age =
      std::chrono::milliseconds(max_prediction_ms);
  if (config.filter.acceleration_std_mps2 <= 0.0 ||
      config.filter.measurement_std_xy_m <= 0.0 ||
      config.filter.measurement_std_z_m <= 0.0 ||
      config.filter.initial_velocity_std_mps <= 0.0 ||
      config.filter.max_position_jump_m <= 0.0 || max_prediction_ms <= 0) {
    throw std::invalid_argument("filter configuration values must be positive");
  }

  const auto &zenoh = root.at("zenoh");
  config.zenoh.key = zenoh.at("key").get<std::string>();
  config.zenoh.control_key = zenoh.value("control_key", config.zenoh.control_key);
  config.zenoh.state_key = zenoh.value("state_key", config.zenoh.state_key);
  config.zenoh.image_service_key = zenoh.value(
      "image_service_key", "fan_robot/perception/debug/camera");
  config.zenoh.image_jpeg_quality = zenoh.value("image_jpeg_quality", 82);
  config.zenoh.state_rate_hz = zenoh.value("state_rate_hz", config.zenoh.state_rate_hz);
  config.zenoh.control_timeout = std::chrono::milliseconds(
      zenoh.value("control_timeout_ms", config.zenoh.control_timeout.count()));
  config.zenoh.config_path = zenoh.value("config_path", "");
  config.zenoh.mode = zenoh.value("mode", "peer");
  config.zenoh.connect = zenoh.value("connect", "");
  config.zenoh.listen = zenoh.value("listen", "");
  if (config.zenoh.key.empty() || config.zenoh.control_key.empty() ||
      config.zenoh.state_key.empty() || config.zenoh.image_service_key.empty() ||
      config.zenoh.image_jpeg_quality < 1 ||
      config.zenoh.image_jpeg_quality > 100 ||
      config.zenoh.state_rate_hz < 1 || config.zenoh.control_timeout.count() < 10 ||
      (config.zenoh.mode != "peer" && config.zenoh.mode != "client") ||
      (config.zenoh.mode == "client" && !config.zenoh.listen.empty())) {
    throw std::invalid_argument("zenoh configuration is invalid");
  }

  return config;
}

} // namespace fan_robot_perception
