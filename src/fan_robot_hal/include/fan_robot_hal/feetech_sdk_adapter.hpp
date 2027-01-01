#pragma once
#include "fan_robot_hal/servo.hpp"

namespace fan_robot_hal {
// Implementations are constructed, used and destroyed inside the SDK worker.
// This boundary also lets tests record thread IDs without exposing SDK types.
class FeetechSdkAdapter {
public:
  virtual ~FeetechSdkAdapter() = default;
  virtual void open(const HalConfig &) = 0;
  virtual ServoResult probe(const ServoRequest &) = 0;
  virtual ServoResult set_torque(const ServoRequest &) = 0;
  virtual ServoResult set_position(const ServoRequest &) = 0;
  virtual ServoResult set_positions(const std::vector<ServoRequest> &) = 0;
  virtual ServoResult read_feedback(const ServoRequest &) = 0;
  virtual void close() noexcept = 0;
};
using SdkAdapterFactory = std::function<std::unique_ptr<FeetechSdkAdapter>()>;
std::unique_ptr<FeetechSdkAdapter> make_feetech_sdk_adapter();
}
