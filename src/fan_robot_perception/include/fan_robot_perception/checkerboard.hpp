#pragma once

#include <filesystem>
#include <vector>

#include <opencv2/core.hpp>

namespace fan_robot_perception {

bool find_complete_checkerboard(const cv::Mat &grayscale_image,
                                const cv::Size &board_size,
                                std::vector<cv::Point2f> &corners);

bool write_validated_checkerboard_png(const std::filesystem::path &path,
                                      const cv::Mat &image,
                                      const cv::Size &board_size);

} // namespace fan_robot_perception
