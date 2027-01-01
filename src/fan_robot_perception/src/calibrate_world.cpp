#include <array>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>

#include "fan_robot_perception/config.hpp"
#include "fan_robot_perception/apriltag_detector.hpp"
#include "fan_robot_perception/transforms.hpp"

namespace {

struct Arguments {
  std::filesystem::path image;
  std::filesystem::path calibration;
  std::filesystem::path output;
  std::string dictionary{"36h11"};
  int marker_id{-1};
  double marker_size_m{};
  cv::Vec3d world_position_m{};
  cv::Vec3d world_rpy_rad{};
};

Arguments parse_arguments(int argc, char **argv) {
  Arguments arguments;
  for (int index = 1; index < argc; ++index) {
    const std::string argument = argv[index];
    const auto next_double = [&]() {
      if (index + 1 >= argc) {
        throw std::invalid_argument("missing value for " + argument);
      }
      return std::stod(argv[++index]);
    };
    const auto next_int = [&]() {
      if (index + 1 >= argc) {
        throw std::invalid_argument("missing value for " + argument);
      }
      return std::stoi(argv[++index]);
    };
    if (argument == "--image" && index + 1 < argc) {
      arguments.image = argv[++index];
    } else if (argument == "--calibration" && index + 1 < argc) {
      arguments.calibration = argv[++index];
    } else if (argument == "--output" && index + 1 < argc) {
      arguments.output = argv[++index];
    } else if (argument == "--dictionary" && index + 1 < argc) {
      arguments.dictionary = argv[++index];
    } else if (argument == "--marker-id") {
      arguments.marker_id = next_int();
    } else if (argument == "--marker-size-m") {
      arguments.marker_size_m = next_double();
    } else if (argument == "--world-x") {
      arguments.world_position_m[0] = next_double();
    } else if (argument == "--world-y") {
      arguments.world_position_m[1] = next_double();
    } else if (argument == "--world-z") {
      arguments.world_position_m[2] = next_double();
    } else if (argument == "--world-roll") {
      arguments.world_rpy_rad[0] = next_double();
    } else if (argument == "--world-pitch") {
      arguments.world_rpy_rad[1] = next_double();
    } else if (argument == "--world-yaw") {
      arguments.world_rpy_rad[2] = next_double();
    } else if (argument == "--help") {
      std::cout
          << "Usage: fan_robot_world_calibration --image FILE "
             "--calibration FILE --output FILE --marker-id ID "
             "[--dictionary 36h11] "
             "--marker-size-m M [--world-x M] [--world-y M] [--world-z M] "
             "[--world-roll RAD] [--world-pitch RAD] [--world-yaw RAD]\n";
      std::exit(0);
    } else {
      throw std::invalid_argument("unknown or incomplete argument: " +
                                  argument);
    }
  }
  if (arguments.image.empty() || arguments.calibration.empty() ||
      arguments.output.empty() || arguments.marker_id < 0 ||
      arguments.marker_size_m <= 0.0 ||
      arguments.marker_id >= fan_robot_perception::apriltag_dictionary_marker_count(
                                 fan_robot_perception::parse_apriltag_dictionary(
                                     arguments.dictionary))) {
    throw std::invalid_argument("world calibration arguments are invalid");
  }
  return arguments;
}

} // namespace

int main(int argc, char **argv) {
  try {
    const Arguments arguments = parse_arguments(argc, argv);
    auto calibration =
        fan_robot_perception::load_calibration(arguments.calibration);
    if (!calibration.intrinsics_calibrated) {
      throw std::runtime_error("camera intrinsics are not calibrated");
    }
    const cv::Mat image = cv::imread(arguments.image.string());
    if (image.empty()) {
      throw std::runtime_error("cannot read world calibration image");
    }
    if (image.cols != calibration.image_width ||
        image.rows != calibration.image_height) {
      throw std::runtime_error(
          "world calibration image size differs from camera calibration");
    }

    fan_robot_perception::AprilTagConfig apriltag;
    apriltag.dictionary =
        fan_robot_perception::parse_apriltag_dictionary(arguments.dictionary);
    fan_robot_perception::AprilTagDetector detector(apriltag);
    std::optional<fan_robot_perception::AprilTagDetection> reference;
    for (const auto &detection : detector.detect(image)) {
      if (detection.marker_id == arguments.marker_id) {
        reference = detection;
        break;
      }
    }
    if (!reference) {
      throw std::runtime_error("reference AprilTag ID was not detected");
    }

    const float half = static_cast<float>(arguments.marker_size_m * 0.5);
    const std::array<cv::Point3f, 4> marker_points = {
        cv::Point3f{-half, half, 0.0F}, cv::Point3f{half, half, 0.0F},
        cv::Point3f{half, -half, 0.0F}, cv::Point3f{-half, -half, 0.0F}};
    cv::Mat rotation_vector;
    cv::Mat translation_vector;
    if (!cv::solvePnP(marker_points, reference->corners,
                      cv::Mat(calibration.camera_matrix),
                      cv::Mat(calibration.distortion_coefficients),
                      rotation_vector, translation_vector, false,
                      cv::SOLVEPNP_ITERATIVE)) {
      throw std::runtime_error("reference AprilTag pose could not be estimated");
    }
    cv::Mat rotation_matrix;
    cv::Rodrigues(rotation_vector, rotation_matrix);
    rotation_matrix.convertTo(rotation_matrix, CV_64F);
    translation_vector.convertTo(translation_vector, CV_64F);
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
        fan_robot_perception::make_rigid_transform(rotation, translation);
    const cv::Matx44d world_from_marker =
        fan_robot_perception::make_rigid_transform_rpy(
            arguments.world_position_m, arguments.world_rpy_rad);
    calibration.world_from_camera =
        world_from_marker *
        fan_robot_perception::invert_rigid_transform(camera_from_marker);

    std::vector<cv::Point2f> projected;
    cv::projectPoints(marker_points, rotation_vector, translation_vector,
                      cv::Mat(calibration.camera_matrix),
                      cv::Mat(calibration.distortion_coefficients), projected);
    double squared_error = 0.0;
    for (std::size_t index = 0; index < projected.size(); ++index) {
      const cv::Point2f residual = projected[index] - reference->corners[index];
      squared_error += static_cast<double>(residual.dot(residual));
    }
    calibration.world_reprojection_error_px =
        std::sqrt(squared_error / static_cast<double>(projected.size()));
    calibration.world_calibrated = true;
    fan_robot_perception::save_calibration(arguments.output, calibration);
    std::cout << "world reprojection error "
              << calibration.world_reprojection_error_px << " px; wrote "
              << arguments.output << '\n';
    return 0;
  } catch (const std::exception &error) {
    std::cerr << "fan_robot_world_calibration: " << error.what() << '\n';
    return 1;
  }
}
