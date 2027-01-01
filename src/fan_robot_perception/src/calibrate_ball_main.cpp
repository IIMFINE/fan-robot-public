#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <ament_index_cpp/get_package_share_directory.hpp>

#include "fan_robot_perception/ball_calibration.hpp"
#include "fan_robot_perception/config.hpp"
#include "fan_robot_perception/transforms.hpp"

namespace {

using Json = nlohmann::json;

struct Arguments {
  std::filesystem::path config;
  std::filesystem::path preset;
  std::filesystem::path samples;
  std::filesystem::path output_config;
  std::filesystem::path report;
  std::filesystem::path preview_directory;
  double diameter_m{-1.0};
  bool recommend_hsv{true};
};

Json read_json(const std::filesystem::path &path) {
  std::ifstream stream(path);
  if (!stream) {
    throw std::runtime_error("cannot open JSON file: " + path.string());
  }
  Json root;
  stream >> root;
  return root;
}

void write_json(const std::filesystem::path &path, const Json &root) {
  if (!path.parent_path().empty()) {
    std::filesystem::create_directories(path.parent_path());
  }
  std::ofstream stream(path);
  if (!stream) {
    throw std::runtime_error("cannot write JSON file: " + path.string());
  }
  stream << root.dump(2) << '\n';
}

cv::Vec3d parse_vec3(const Json &value, const std::string &name) {
  if (!value.is_array() || value.size() != 3) {
    throw std::invalid_argument(name + " must contain three values");
  }
  cv::Vec3d result;
  for (int axis = 0; axis < 3; ++axis) {
    result[axis] = value.at(axis).get<double>();
    if (!std::isfinite(result[axis])) {
      throw std::invalid_argument(name + " values must be finite");
    }
  }
  return result;
}

cv::Matx44d parse_transform_xyz_wxyz(const Json &value,
                                     const std::string &name) {
  if (!value.is_array() || value.size() != 7) {
    throw std::invalid_argument(
        name + " must contain [x, y, z, qw, qx, qy, qz]");
  }
  const cv::Vec3d translation(value.at(0).get<double>(),
                              value.at(1).get<double>(),
                              value.at(2).get<double>());
  cv::Vec4d quaternion(value.at(3).get<double>(), value.at(4).get<double>(),
                       value.at(5).get<double>(), value.at(6).get<double>());
  const double norm = std::sqrt(quaternion.dot(quaternion));
  if (!std::isfinite(norm) || norm <= 1e-12) {
    throw std::invalid_argument(name + " quaternion is invalid");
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
  return fan_robot_perception::make_rigid_transform(rotation, translation);
}

Json vec3_json(const cv::Vec3d &value) {
  return Json::array({value[0], value[1], value[2]});
}

Arguments parse_arguments(int argc, char **argv) {
  Arguments arguments;
  for (int index = 1; index < argc; ++index) {
    const std::string argument = argv[index];
    const auto next_path = [&]() {
      if (index + 1 >= argc) {
        throw std::invalid_argument("missing value for " + argument);
      }
      return std::filesystem::path(argv[++index]);
    };
    if (argument == "--config") {
      arguments.config = next_path();
    } else if (argument == "--preset") {
      arguments.preset = next_path();
    } else if (argument == "--samples") {
      arguments.samples = next_path();
    } else if (argument == "--output-config") {
      arguments.output_config = next_path();
    } else if (argument == "--report") {
      arguments.report = next_path();
    } else if (argument == "--preview-dir") {
      arguments.preview_directory = next_path();
    } else if (argument == "--diameter-m") {
      if (index + 1 >= argc) {
        throw std::invalid_argument("missing value for " + argument);
      }
      arguments.diameter_m = std::stod(argv[++index]);
    } else if (argument == "--keep-config-hsv") {
      arguments.recommend_hsv = false;
    } else if (argument == "--help") {
      std::cout << "Usage: fan_robot_ball_calibration --config FILE "
                   "--preset FILE --samples FILE --diameter-m M --output-config FILE "
                   "[--report FILE] [--preview-dir DIR] "
                   "[--keep-config-hsv]\n";
      std::exit(0);
    } else {
      throw std::invalid_argument("unknown argument: " + argument);
    }
  }
  if (arguments.config.empty()) {
    arguments.config = std::filesystem::path(
                           ament_index_cpp::get_package_share_directory(
                               "fan_robot_perception")) /
                       "config" / "default.toml";
  }
  if (arguments.preset.empty()) {
    arguments.preset = std::filesystem::path(
                           ament_index_cpp::get_package_share_directory(
                               "fan_robot_perception")) /
                       "config" / "ball_calibration_preset.toml";
  }
  if (arguments.samples.empty() || !std::isfinite(arguments.diameter_m)) {
    throw std::invalid_argument("ball calibration arguments are invalid");
  }
  return arguments;
}

std::vector<fan_robot_perception::BallCalibrationSample>
load_samples(const std::filesystem::path &manifest_path,
             const fan_robot_perception::CalibrationData &calibration,
             const fan_robot_perception::BallCalibrationPreset &preset) {
  const Json root = read_json(manifest_path);
  const int schema_version = root.value("schema_version", 0);
  if (!root.contains("samples")) {
    throw std::invalid_argument("sample manifest must contain samples");
  }
  const bool legacy = schema_version == 1 && root.at("samples").is_array();
  const bool captured = schema_version == 2 && root.at("samples").is_object();
  if (!legacy && !captured) throw std::invalid_argument("sample manifest must use schema_version 1 or 2");
  std::vector<fan_robot_perception::BallCalibrationSample> result;
  const std::filesystem::path image_directory =
      root.value("image_directory", std::string("."));
  std::size_t index = 0;
  for (auto iterator = root.at("samples").begin(); iterator != root.at("samples").end(); ++iterator, ++index) {
    const std::string filename = legacy ? std::string() : iterator.key();
    const Json &entry = legacy ? root.at("samples").at(index) : iterator.value();
    std::filesystem::path image_path;
    if (!filename.empty()) {
      image_path = filename;
    } else if (entry.contains("image")) {
      image_path = entry.at("image").get<std::string>();
    } else if (entry.contains("file")) {
      image_path = image_directory / entry.at("file").get<std::string>();
    } else {
      throw std::invalid_argument("sample must contain image or file");
    }
    if (image_path.is_relative()) {
      image_path = manifest_path.parent_path() / image_path;
    }
    cv::Mat image = cv::imread(image_path.string(), cv::IMREAD_COLOR);
    if (image.empty()) {
      throw std::runtime_error("cannot read ball sample image: " +
                               image_path.string());
    }
    if (image.cols != calibration.image_width ||
        image.rows != calibration.image_height) {
      throw std::runtime_error(
          "ball sample image size differs from calibration: " +
          image_path.string());
    }
    const std::string fallback_label = image_path.filename().string();
    const std::string label = entry.value("label", fallback_label);
    if (label.empty()) {
      throw std::invalid_argument("ball sample label must not be empty");
    }
    cv::Vec3d position{};
    if (legacy) {
      position = parse_vec3(entry.at("world_position_m"),
                            "samples[" + std::to_string(index) + "].world_position_m");
    } else {
      const cv::Matx44d camera_from_marker = parse_transform_xyz_wxyz(
          entry.at("camera_from_marker"), "camera_from_marker");
      position = fan_robot_perception::transform_point(
          calibration.world_from_camera * camera_from_marker *
              fan_robot_perception::invert_rigid_transform(
                  preset.marker_from_ball),
          cv::Vec3d{});
    }
    result.push_back({label, std::move(image), position});
  }
  if (result.size() < 3) {
    throw std::invalid_argument(
        "ball calibration requires at least three known-position samples");
  }
  return result;
}

Json ball_config_json(const fan_robot_perception::BallDetectionConfig &config) {
  return {
      {"diameter_m", config.diameter_m},
      {"hsv_lower", vec3_json(config.hsv_lower)},
      {"hsv_upper", vec3_json(config.hsv_upper)},
      {"morphology_kernel_size", config.morphology_kernel_size},
      {"min_radius_px", config.min_radius_px},
      {"max_radius_px", config.max_radius_px},
      {"min_circularity", config.min_circularity},
  };
}

Json observation_json(
    const fan_robot_perception::BallCalibrationObservation &observation) {
  Json result = {
      {"label", observation.label},
      {"expected_world_position_m",
       vec3_json(observation.expected_world_position_m)},
      {"status", observation.error_m ? "detected" : "not_detected"},
  };
  if (observation.expected_projection) {
    result["expected_undistorted_image"] = {
        {"center_px",
         {observation.expected_projection->center_px.x,
          observation.expected_projection->center_px.y}},
        {"radius_px", observation.expected_projection->radius_px},
        {"camera_position_m",
         vec3_json(observation.expected_projection->camera_position_m)},
    };
  }
  if (observation.detection) {
    result["detection"] = {
        {"center_px",
         {observation.detection->center_px.x,
          observation.detection->center_px.y}},
        {"radius_px", observation.detection->radius_px},
        {"circularity", observation.detection->circularity},
        {"contour_error_px", observation.detection->contour_error_px},
    };
  }
  if (observation.estimated_world_position_m) {
    result["estimated_world_position_m"] =
        vec3_json(*observation.estimated_world_position_m);
  }
  if (observation.error_m) {
    result["error_m"] = vec3_json(*observation.error_m);
  }
  if (observation.effective_diameter_m) {
    result["diagnostic_effective_diameter_m"] =
        *observation.effective_diameter_m;
  }
  return result;
}

Json result_json(const Arguments &arguments,
                 const fan_robot_perception::BallCalibrationResult &result) {
  const auto &metrics = result.metrics;
  Json root = {
      {"schema_version", 1},
      {"measured_diameter_m", arguments.diameter_m},
      {"diameter_note", "diagnostic effective diameters are never written as "
                        "the measured diameter"},
      {"sample_count", metrics.sample_count},
      {"detected_count", metrics.detected_count},
      {"detection_rate", metrics.detection_rate},
      {"recommended_ball_config", ball_config_json(result.recommended_config)},
      {"samples", Json::array()},
  };
  if (metrics.detected_count > 0) {
    root["error_metrics"] = {
        {"axis_rmse_m", vec3_json(metrics.rmse_m)},
        {"axis_mean_absolute_error_m",
         vec3_json(metrics.mean_absolute_error_m)},
        {"axis_max_absolute_error_m", vec3_json(metrics.max_absolute_error_m)},
        {"position_rmse_m", metrics.position_rmse_m},
    };
  }
  if (result.hsv_recommendation) {
    root["hsv_recommendation"] = {
        {"lower", vec3_json(result.hsv_recommendation->lower)},
        {"upper", vec3_json(result.hsv_recommendation->upper)},
        {"sampled_pixels", result.hsv_recommendation->sampled_pixels},
        {"hue_wrapped", result.hsv_recommendation->hue_wrapped},
    };
  }
  for (const auto &observation : result.observations) {
    root["samples"].push_back(observation_json(observation));
  }
  return root;
}

void write_previews(
    const std::filesystem::path &directory,
    const std::vector<fan_robot_perception::BallCalibrationSample> &samples,
    const fan_robot_perception::CalibrationData &calibration,
    const fan_robot_perception::BallCalibrationResult &result) {
  std::filesystem::create_directories(directory);
  for (std::size_t index = 0; index < samples.size(); ++index) {
    cv::Mat preview;
    cv::undistort(samples[index].image, preview,
                  cv::Mat(calibration.camera_matrix),
                  cv::Mat(calibration.distortion_coefficients),
                  cv::Mat(calibration.camera_matrix));
    const auto &observation = result.observations.at(index);
    if (observation.expected_projection) {
      cv::circle(preview, observation.expected_projection->center_px,
                 static_cast<int>(
                     std::lround(observation.expected_projection->radius_px)),
                 cv::Scalar(0, 215, 255), 4, cv::LINE_AA);
    }
    if (observation.detection) {
      cv::circle(
          preview, observation.detection->center_px,
          static_cast<int>(std::lround(observation.detection->radius_px)),
          cv::Scalar(0, 200, 0), 2, cv::LINE_AA);
    }
    std::string caption = observation.label + "  not detected";
    if (observation.error_m) {
      const double error_mm = cv::norm(*observation.error_m) * 1000.0;
      std::ostringstream stream;
      stream << observation.label << "  error=" << std::fixed
             << std::setprecision(1) << error_mm << " mm";
      caption = stream.str();
    }
    cv::putText(preview, caption, cv::Point(16, 30), cv::FONT_HERSHEY_SIMPLEX,
                0.65, cv::Scalar(255, 255, 255), 3, cv::LINE_AA);
    cv::putText(preview, caption, cv::Point(16, 30), cv::FONT_HERSHEY_SIMPLEX,
                0.65, cv::Scalar(20, 20, 20), 1, cv::LINE_AA);
    std::ostringstream filename;
    filename << std::setw(3) << std::setfill('0') << index << ".png";
    if (!cv::imwrite((directory / filename.str()).string(), preview)) {
      throw std::runtime_error("cannot write ball calibration preview");
    }
  }
}

} // namespace

int main(int argc, char **argv) {
  try {
    Arguments arguments = parse_arguments(argc, argv);
    const auto config =
        fan_robot_perception::load_perception_config(arguments.config, false);
    const auto preset =
        fan_robot_perception::load_ball_calibration_preset(arguments.preset);
    if (arguments.diameter_m <= 0.0) {
      arguments.diameter_m = preset.diameter_m;
    }
    if (arguments.output_config.empty()) {
      arguments.output_config = config.ball_calibration_path;
    }
    if (arguments.report.empty()) {
      arguments.report = arguments.output_config;
      arguments.report.replace_extension(".report.json");
    }
    if (arguments.preview_directory.empty()) {
      arguments.preview_directory =
          arguments.report.parent_path() /
          (arguments.report.stem().string() + "_previews");
    }
    const auto samples =
        load_samples(arguments.samples, config.calibration, preset);
    for (const auto &sample : samples) {
      const auto projection =
          fan_robot_perception::project_ball_to_undistorted_image(
              sample.expected_world_position_m, config.calibration,
              arguments.diameter_m);
      if (!projection) {
        throw std::invalid_argument(
            "sample is not projectable with the calibrated world transform: " +
            sample.label);
      }
      if (projection->center_px.x - projection->radius_px < 0.0 ||
          projection->center_px.y - projection->radius_px < 0.0 ||
          projection->center_px.x + projection->radius_px >=
              config.calibration.image_width ||
          projection->center_px.y + projection->radius_px >=
              config.calibration.image_height) {
        throw std::invalid_argument(
            "sample's expected ball silhouette is not fully inside the image: " +
            sample.label);
      }
    }

    const auto result = fan_robot_perception::calibrate_ball_silhouette(
        samples, config.calibration, config.ball, arguments.diameter_m,
        arguments.recommend_hsv);
    write_json(arguments.report, result_json(arguments, result));
    write_previews(arguments.preview_directory, samples, config.calibration,
                   result);
    if (result.metrics.detected_count < 3) {
      std::cerr << "fan_robot_ball_calibration: only "
                << result.metrics.detected_count
                << " samples were detected; report and previews were written, "
                   "but no ball calibration config was produced\n";
      return 2;
    }
    fan_robot_perception::save_ball_calibration_config(
        arguments.output_config, result.recommended_config,
        arguments.recommend_hsv);
    std::cout << "detected " << result.metrics.detected_count << "/"
              << result.metrics.sample_count << " samples; position RMSE "
              << result.metrics.position_rmse_m * 1000.0 << " mm; wrote "
              << arguments.output_config << ", " << arguments.report << ", and "
              << arguments.preview_directory << '\n';
    return 0;
  } catch (const std::exception &error) {
    std::cerr << "fan_robot_ball_calibration: " << error.what() << '\n';
    return 1;
  }
}
