#pragma once
#include "fan_robot_hal/feetech_sdk_adapter.hpp"
#include "fan_robot_hal/servo_registry.hpp"

namespace fan_robot_hal {
class FeetechSdkThread final : public ServoCommandPort {
public:
  FeetechSdkThread(HalConfig, ServoBusMode,
                   SdkAdapterFactory factory = make_feetech_sdk_adapter);
  ~FeetechSdkThread() override;
  FeetechSdkThread(const FeetechSdkThread &) = delete;
  FeetechSdkThread &operator=(const FeetechSdkThread &) = delete;
  void open(const std::vector<ServoEndpoint> &);
  CommandFuture submit(ServoRequest) override;
  // Returns whether the request was queued, not whether execution succeeded.
  bool open_loop_submit(ServoRequest) override;
  void cancel_pending() noexcept override;
  void close() noexcept;
private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}
