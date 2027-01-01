#include "fan_robot_perception/checkerboard.hpp"

#include <fstream>
#include <stdexcept>
#include <system_error>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>

namespace fan_robot_perception {

bool find_complete_checkerboard(const cv::Mat &grayscale_image,
                                const cv::Size &board_size,
                                std::vector<cv::Point2f> &corners) {
  corners.clear();
  if (grayscale_image.empty() || grayscale_image.channels() != 1) {
    return false;
  }
  const bool found = cv::findChessboardCornersSB(
      grayscale_image, board_size, corners,
      cv::CALIB_CB_EXHAUSTIVE | cv::CALIB_CB_ACCURACY);
  if (!found || corners.size() != static_cast<std::size_t>(board_size.area())) {
    corners.clear();
    return false;
  }
  return true;
}

bool write_validated_checkerboard_png(const std::filesystem::path &path,
                                      const cv::Mat &image,
                                      const cv::Size &board_size) {
  std::vector<unsigned char> encoded;
  if (!cv::imencode(".png", image, encoded)) {
    throw std::runtime_error("cannot encode image: " + path.string());
  }

  const cv::Mat decoded = cv::imdecode(encoded, cv::IMREAD_GRAYSCALE);
  std::vector<cv::Point2f> corners;
  if (!find_complete_checkerboard(decoded, board_size, corners)) {
    return false;
  }

  auto pending_path = path;
  pending_path += ".tmp";
  std::ofstream stream(pending_path, std::ios::binary | std::ios::trunc);
  if (!stream.is_open()) {
    throw std::runtime_error("cannot write image: " + path.string());
  }
  stream.write(reinterpret_cast<const char *>(encoded.data()),
               static_cast<std::streamsize>(encoded.size()));
  stream.close();
  if (!stream) {
    std::error_code ignored;
    std::filesystem::remove(pending_path, ignored);
    throw std::runtime_error("cannot write image: " + path.string());
  }

  std::error_code error;
  std::filesystem::rename(pending_path, path, error);
  if (error) {
    std::error_code ignored;
    std::filesystem::remove(pending_path, ignored);
    throw std::runtime_error("cannot finalize image: " + path.string() + ": " +
                             error.message());
  }
  return true;
}

} // namespace fan_robot_perception
