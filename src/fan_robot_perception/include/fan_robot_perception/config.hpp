#pragma once

#include <filesystem>

#include "fan_robot_perception/types.hpp"

namespace fan_robot_perception {

PerceptionMethod parse_perception_method(const std::string &name);
AprilTagDictionary parse_apriltag_dictionary(const std::string &name);
int apriltag_dictionary_marker_count(AprilTagDictionary dictionary);
CalibrationData load_calibration(const std::filesystem::path &path);
void save_calibration(const std::filesystem::path &path,
                      const CalibrationData &calibration);
std::filesystem::path
load_calibration_path_from_config(const std::filesystem::path &path);
CameraCalibrationConfig
load_camera_calibration_config(const std::filesystem::path &path);
CameraConfig load_camera_config(const std::filesystem::path &path);
BallCalibrationPreset
load_ball_calibration_preset(const std::filesystem::path &path);
void save_ball_calibration_config(const std::filesystem::path &path,
                                  const BallDetectionConfig &config,
                                  bool include_hsv = true);
PerceptionConfig load_perception_config(const std::filesystem::path &path,
                                        bool apply_ball_calibration = true);

} // namespace fan_robot_perception
