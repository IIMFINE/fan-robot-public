#include "fan_robot_perception/camera.hpp"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <linux/videodev2.h>
#include <linux/v4l2-controls.h>
#include <stdexcept>
#include <string>
#include <sys/ioctl.h>
#include <unistd.h>

#ifndef V4L2_CID_EXPOSURE_DYNAMIC_FRAMERATE
#define V4L2_CID_EXPOSURE_DYNAMIC_FRAMERATE (V4L2_CID_CAMERA_CLASS_BASE + 3)
#endif

namespace fan_robot_perception {

namespace {

bool decimal_device(const std::string &device) {
  return !device.empty() &&
         std::all_of(device.begin(), device.end(), [](unsigned char character) {
           return std::isdigit(character) != 0;
         });
}

std::string v4l2_device_path(const std::string &device) {
  return decimal_device(device) ? "/dev/video" + device : device;
}

void disable_dynamic_framerate(const std::string &device) {
  const std::string path = v4l2_device_path(device);
  const int descriptor = open(path.c_str(), O_RDWR | O_NONBLOCK);
  if (descriptor < 0) {
    throw std::runtime_error("cannot open V4L2 controls for " + path + ": " +
                             std::strerror(errno));
  }

  v4l2_control control{};
  control.id = V4L2_CID_EXPOSURE_DYNAMIC_FRAMERATE;
  control.value = 0;
  const int result = ioctl(descriptor, VIDIOC_S_CTRL, &control);
  const int saved_errno = errno;
  close(descriptor);
  if (result < 0) {
    throw std::runtime_error(
        "cannot disable V4L2 exposure dynamic framerate for " + path + ": " +
        std::strerror(saved_errno));
  }
}

void set_auto_exposure(const std::string &device, bool enabled) {
  const std::string path = v4l2_device_path(device);
  const int descriptor = open(path.c_str(), O_RDWR | O_NONBLOCK);
  if (descriptor < 0) {
    throw std::runtime_error("cannot open V4L2 controls for " + path + ": " +
                             std::strerror(errno));
  }

  v4l2_control control{};
  control.id = V4L2_CID_EXPOSURE_AUTO;
  control.value = enabled ? V4L2_EXPOSURE_APERTURE_PRIORITY
                          : V4L2_EXPOSURE_MANUAL;
  const int result = ioctl(descriptor, VIDIOC_S_CTRL, &control);
  const int saved_errno = errno;
  close(descriptor);
  if (result < 0) {
    throw std::runtime_error(
        "cannot set V4L2 auto exposure for " + path + ": " +
        std::strerror(saved_errno));
  }
}

} // namespace

Camera::Camera(const CameraConfig &config) {
  const int backend = config.backend == "v4l2" ? cv::CAP_V4L2 : cv::CAP_ANY;
  const bool opened = decimal_device(config.device)
                          ? capture_.open(std::stoi(config.device), backend)
                          : capture_.open(config.device, backend);
  if (!opened) {
    throw std::runtime_error("cannot open camera: " + config.device);
  }
  if (!config.fourcc.empty()) {
    capture_.set(cv::CAP_PROP_FOURCC,
                 cv::VideoWriter::fourcc(config.fourcc[0], config.fourcc[1],
                                         config.fourcc[2], config.fourcc[3]));
  }
  capture_.set(cv::CAP_PROP_FRAME_WIDTH, config.width);
  capture_.set(cv::CAP_PROP_FRAME_HEIGHT, config.height);
  capture_.set(cv::CAP_PROP_FPS, config.fps);
  capture_.set(cv::CAP_PROP_BUFFERSIZE, 4.0);
  if (config.backend == "v4l2") {
    set_auto_exposure(config.device, config.auto_exposure);
  } else {
    capture_.set(cv::CAP_PROP_AUTO_EXPOSURE,
                 config.auto_exposure ? 3.0 : 1.0);
  }
  if (config.exposure >= 0.0) {
    capture_.set(cv::CAP_PROP_EXPOSURE, config.exposure);
  }
  if (config.backend == "v4l2" && config.disable_dynamic_framerate) {
    disable_dynamic_framerate(config.device);
  }
}

bool Camera::read(Frame &frame) {
  if (!capture_.read(frame.image) || frame.image.empty()) {
    return false;
  }
  frame.captured_at = SteadyClock::now();
  frame.source_time_ns = system_time_ns();
  return true;
}

std::int64_t system_time_ns() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
             std::chrono::system_clock::now().time_since_epoch())
      .count();
}

} // namespace fan_robot_perception
