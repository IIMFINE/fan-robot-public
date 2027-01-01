#include "fan_robot_perception/apriltag_detector.hpp"

#include <algorithm>
#include <stdexcept>
#include <utility>

#include <opencv2/imgproc.hpp>

namespace fan_robot_perception {
namespace {

cv::aruco::PredefinedDictionaryType
opencv_dictionary(AprilTagDictionary dictionary) {
  switch (dictionary) {
  case AprilTagDictionary::tag16h5:
    return cv::aruco::DICT_APRILTAG_16h5;
  case AprilTagDictionary::tag25h9:
    return cv::aruco::DICT_APRILTAG_25h9;
  case AprilTagDictionary::tag36h10:
    return cv::aruco::DICT_APRILTAG_36h10;
  case AprilTagDictionary::tag36h11:
    return cv::aruco::DICT_APRILTAG_36h11;
  }
  throw std::invalid_argument("unsupported AprilTag dictionary");
}

cv::aruco::DetectorParameters detector_parameters(const AprilTagConfig &config) {
  cv::aruco::DetectorParameters parameters;
  // The target marker becomes small in the image at the far end of the
  // workspace.  Keep candidate quads below OpenCV's conservative default
  // perimeter threshold and search a wider range of local threshold windows.
  parameters.minMarkerPerimeterRate = 0.01;
  parameters.adaptiveThreshWinSizeMax = 35;
  parameters.cornerRefinementMethod =
      config.refine_corners ? cv::aruco::CORNER_REFINE_SUBPIX
                            : cv::aruco::CORNER_REFINE_NONE;
  return parameters;
}

} // namespace

AprilTagDetector::AprilTagDetector(AprilTagConfig config)
    : detector_(cv::aruco::getPredefinedDictionary(
                    opencv_dictionary(config.dictionary)),
                detector_parameters(config)) {}

std::vector<AprilTagDetection>
AprilTagDetector::detect(const cv::Mat &image) const {
  if (image.empty() || image.depth() != CV_8U) {
    return {};
  }

  cv::Mat gray;
  switch (image.channels()) {
  case 1:
    gray = image;
    break;
  case 3:
    cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);
    break;
  case 4:
    cv::cvtColor(image, gray, cv::COLOR_BGRA2GRAY);
    break;
  default:
    return {};
  }

  std::vector<int> marker_ids;
  std::vector<std::vector<cv::Point2f>> marker_corners;
  detector_.detectMarkers(gray, marker_corners, marker_ids);

  std::vector<AprilTagDetection> detections;
  detections.reserve(marker_ids.size());
  for (std::size_t index = 0; index < marker_ids.size(); ++index) {
    if (marker_corners[index].size() != 4) {
      continue;
    }
    AprilTagDetection detection;
    detection.marker_id = marker_ids[index];
    std::copy(marker_corners[index].begin(), marker_corners[index].end(),
              detection.corners.begin());
    detections.push_back(std::move(detection));
  }
  return detections;
}

} // namespace fan_robot_perception
