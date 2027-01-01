#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <ament_index_cpp/get_package_share_directory.hpp>

#include "fan_robot_perception/checkerboard.hpp"
#include "fan_robot_perception/config.hpp"

namespace {

struct Arguments {
  std::filesystem::path config;
  std::filesystem::path image_directory;
  std::filesystem::path output;
};

std::filesystem::path package_config_path(const std::filesystem::path &filename) {
  const auto path =
      std::filesystem::path(ament_index_cpp::get_package_share_directory(
          "fan_robot_perception")) /
      "config" / filename;
  if (!std::filesystem::is_regular_file(path)) {
    throw std::runtime_error("package config was not found: " + path.string());
  }
  return path;
}

Arguments parse_arguments(int argc, char **argv) {
  Arguments arguments;
  for (int index = 1; index < argc; ++index) {
    const std::string argument = argv[index];
    if (argument == "--config" && index + 1 < argc) {
      arguments.config = argv[++index];
    } else if (argument == "--images" && index + 1 < argc) {
      arguments.image_directory = argv[++index];
    } else if (argument == "--output" && index + 1 < argc) {
      arguments.output = argv[++index];
    } else if (argument == "--help") {
      std::cout << "Usage: fan_robot_camera_calibration [--config FILE] "
                   "--images DIR [--output FILE]\n";
      std::exit(0);
    } else {
      throw std::invalid_argument("unknown or incomplete argument: " +
                                  argument);
    }
  }
  if (arguments.image_directory.empty()) {
    throw std::invalid_argument("calibration arguments are invalid");
  }
  if (arguments.config.empty()) {
    arguments.config = package_config_path("camera_calibration.toml");
  }
  if (arguments.output.empty()) {
    arguments.output =
        fan_robot_perception::load_calibration_path_from_config(
            package_config_path("default.toml"));
  }
  return arguments;
}

bool supported_image(const std::filesystem::path &path) {
  std::string extension = path.extension().string();
  std::transform(extension.begin(), extension.end(), extension.begin(),
                 [](unsigned char character) {
                   return static_cast<char>(std::tolower(character));
                 });
  return extension == ".png" || extension == ".jpg" || extension == ".jpeg" ||
         extension == ".bmp";
}

std::vector<std::filesystem::path>
list_images(const std::filesystem::path &directory) {
  if (!std::filesystem::is_directory(directory)) {
    throw std::invalid_argument("image path is not a directory: " +
                                directory.string());
  }
  std::vector<std::filesystem::path> paths;
  for (const auto &entry : std::filesystem::directory_iterator(directory)) {
    if (entry.is_regular_file() && supported_image(entry.path())) {
      paths.push_back(entry.path());
    }
  }
  std::sort(paths.begin(), paths.end());
  return paths;
}

} // namespace

int main(int argc, char **argv) {
  try {
    const Arguments arguments = parse_arguments(argc, argv);
    const auto config =
        fan_robot_perception::load_camera_calibration_config(arguments.config);
    const auto image_paths = list_images(arguments.image_directory);
    const cv::Size board_size(config.board_columns, config.board_rows);
    std::vector<cv::Point3f> board_points;
    board_points.reserve(static_cast<std::size_t>(board_size.area()));
    for (int row = 0; row < config.board_rows; ++row) {
      for (int column = 0; column < config.board_columns; ++column) {
        board_points.emplace_back(
            static_cast<float>(column * config.square_size_m),
            static_cast<float>(row * config.square_size_m), 0.0F);
      }
    }

    cv::Size image_size;
    std::vector<std::vector<cv::Point2f>> image_points;
    std::vector<std::vector<cv::Point3f>> object_points;
    for (const auto &path : image_paths) {
      const cv::Mat image = cv::imread(path.string(), cv::IMREAD_GRAYSCALE);
      if (image.empty()) {
        std::cerr << "ignored unreadable image: " << path << '\n';
        continue;
      }
      if (image_size.area() == 0) {
        image_size = image.size();
      } else if (image.size() != image_size) {
        throw std::runtime_error("all calibration images must have one size");
      }
      std::vector<cv::Point2f> corners;
      if (!fan_robot_perception::find_complete_checkerboard(
              image, board_size, corners)) {
        std::cerr << "ignored image without complete board: " << path << '\n';
        continue;
      }
      image_points.push_back(std::move(corners));
      object_points.push_back(board_points);
    }
    if (image_points.size() < 10) {
      throw std::runtime_error(
          "at least ten usable calibration images are required");
    }

    cv::Mat camera_matrix = cv::Mat::eye(3, 3, CV_64F);
    cv::Mat distortion;
    std::vector<cv::Mat> rotation_vectors;
    std::vector<cv::Mat> translation_vectors;
    const double rms = cv::calibrateCamera(
        object_points, image_points, image_size, camera_matrix, distortion,
        rotation_vectors, translation_vectors);
    if (!std::isfinite(rms)) {
      throw std::runtime_error("camera calibration produced a non-finite RMS");
    }

    fan_robot_perception::CalibrationData calibration;
    calibration.intrinsics_calibrated = true;
    calibration.image_width = image_size.width;
    calibration.image_height = image_size.height;
    calibration.camera_rms_error_px = rms;
    for (int row = 0; row < 3; ++row) {
      for (int column = 0; column < 3; ++column) {
        calibration.camera_matrix(row, column) =
            camera_matrix.at<double>(row, column);
      }
    }
    distortion = distortion.reshape(1, 1);
    distortion.convertTo(distortion, CV_64F);
    calibration.distortion_coefficients.reserve(distortion.total());
    for (int index = 0; index < distortion.cols; ++index) {
      calibration.distortion_coefficients.push_back(
          distortion.at<double>(0, index));
    }
    fan_robot_perception::save_calibration(arguments.output, calibration);
    std::cout << "calibrated " << image_points.size() << " images; RMS " << rms
              << " px; wrote " << arguments.output << '\n';
    return 0;
  } catch (const std::exception &error) {
    std::cerr << "fan_robot_camera_calibration: " << error.what() << '\n';
    return 1;
  }
}
