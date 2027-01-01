#include <chrono>
#include <filesystem>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "fan_robot_perception/checkerboard.hpp"

#define CHECK(condition)                                                        \
  do {                                                                          \
    if (!(condition)) {                                                         \
      throw std::runtime_error(std::string("check failed: ") + #condition);    \
    }                                                                           \
  } while (false)

namespace {

cv::Mat checkerboard_image() {
  constexpr int square_size = 60;
  constexpr int margin = 80;
  constexpr int square_columns = 10;
  constexpr int square_rows = 7;
  cv::Mat image(square_rows * square_size + 2 * margin,
                square_columns * square_size + 2 * margin, CV_8UC1,
                cv::Scalar(255));
  for (int row = 0; row < square_rows; ++row) {
    for (int column = 0; column < square_columns; ++column) {
      if ((row + column) % 2 == 0) {
        cv::rectangle(image,
                      cv::Rect(margin + column * square_size,
                               margin + row * square_size, square_size,
                               square_size),
                      cv::Scalar(0), cv::FILLED);
      }
    }
  }
  return image;
}

std::filesystem::path temporary_image_path() {
  return std::filesystem::temp_directory_path() /
         ("fan_robot_checkerboard_" +
          std::to_string(std::chrono::steady_clock::now()
                             .time_since_epoch()
                             .count()) +
          ".png");
}

} // namespace

int main() {
  const cv::Size board_size(9, 6);
  const cv::Mat board = checkerboard_image();
  std::vector<cv::Point2f> corners;
  CHECK(fan_robot_perception::find_complete_checkerboard(
      board, board_size, corners));
  CHECK(corners.size() == static_cast<std::size_t>(board_size.area()));

  cv::Mat color_board;
  cv::cvtColor(board, color_board, cv::COLOR_GRAY2BGR);
  const auto valid_path = temporary_image_path();
  CHECK(fan_robot_perception::write_validated_checkerboard_png(
      valid_path, color_board, board_size));
  CHECK(std::filesystem::is_regular_file(valid_path));
  const cv::Mat saved = cv::imread(valid_path.string(), cv::IMREAD_GRAYSCALE);
  CHECK(fan_robot_perception::find_complete_checkerboard(
      saved, board_size, corners));
  std::filesystem::remove(valid_path);

  const auto invalid_path = temporary_image_path();
  const cv::Mat blank(board.size(), CV_8UC3, cv::Scalar(255, 255, 255));
  CHECK(!fan_robot_perception::write_validated_checkerboard_png(
      invalid_path, blank, board_size));
  CHECK(!std::filesystem::exists(invalid_path));

  std::cout << "fan_robot checkerboard tests passed\n";
  return 0;
}
