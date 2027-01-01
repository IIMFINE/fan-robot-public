#pragma once

#include <memory>
#include <string>

namespace fan_robot_perception_debug_tools {

class ObservationStore;
class CameraImageStore;

struct DebugServerConfig {
  std::string host{"0.0.0.0"};
  int port{8003};
  double stale_after_ms{500.0};
  std::string key{"fan_robot/rl/eval/ball_position"};
  std::string page;
};

class DebugServer {
public:
  DebugServer(ObservationStore &store, CameraImageStore &camera_store,
              DebugServerConfig config);
  ~DebugServer();

  DebugServer(const DebugServer &) = delete;
  DebugServer &operator=(const DebugServer &) = delete;

  bool start(std::string &error);
  void stop();

private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};

} // namespace fan_robot_perception_debug_tools
