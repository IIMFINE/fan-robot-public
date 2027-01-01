#include "fan_robot_perception_debug_tools/camera_image_store.hpp"

#include <utility>

namespace fan_robot_perception_debug_tools {
namespace {

constexpr std::size_t kMaximumJpegBytes = 16U * 1024U * 1024U;

bool is_jpeg(const std::vector<unsigned char> &data) {
  return data.size() >= 4 && data.size() <= kMaximumJpegBytes &&
         data[0] == 0xff && data[1] == 0xd8 &&
         data[data.size() - 2] == 0xff && data.back() == 0xd9;
}

} // namespace

bool CameraImageStore::publish(std::vector<unsigned char> jpeg,
                               Clock::time_point received_at) {
  if (!is_jpeg(jpeg)) {
    record_error("observation attachment contains invalid JPEG data");
    return false;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  jpeg_ = std::move(jpeg);
  ++version_;
  ++received_images_;
  last_received_at_ = received_at;
  last_error_.clear();
  return true;
}

void CameraImageStore::record_error(std::string error) {
  std::lock_guard<std::mutex> lock(mutex_);
  ++rejected_images_;
  last_error_ = std::move(error);
}

CameraImageSnapshot CameraImageStore::snapshot(Clock::time_point now) const {
  std::lock_guard<std::mutex> lock(mutex_);
  CameraImageSnapshot result;
  result.jpeg = jpeg_;
  result.version = version_;
  result.received_images = received_images_;
  result.rejected_images = rejected_images_;
  result.last_error = last_error_;
  if (last_received_at_) {
    result.age_ms =
        std::chrono::duration<double, std::milli>(now - *last_received_at_)
            .count();
  }
  return result;
}

nlohmann::json camera_snapshot_json(const CameraImageSnapshot &snapshot) {
  return {{"has_image", !snapshot.jpeg.empty()},
          {"version", snapshot.version},
          {"received_images", snapshot.received_images},
          {"rejected_images", snapshot.rejected_images},
          {"age_ms", snapshot.age_ms
                         ? nlohmann::json(*snapshot.age_ms)
                         : nlohmann::json(nullptr)},
          {"last_error", snapshot.last_error}};
}

} // namespace fan_robot_perception_debug_tools
