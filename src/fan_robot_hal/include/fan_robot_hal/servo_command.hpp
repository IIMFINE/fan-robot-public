#pragma once
#include <atomic>
#include <future>
#include "fan_robot_hal/communication.hpp"

namespace fan_robot_hal {
using ServoId = std::uint8_t;
using Tick = std::int16_t;
using Deadline = Time;
using CommandSequence = std::int64_t;
using BatchId = std::uint64_t;

enum class ServoOperation { Probe, SetTorque, SetPosition, ReadFeedback };
enum class ServoStatus { Accepted, DeviceError, Timeout, TransportError, Expired, Closed, Cancelled };
enum class ServoConfirmation { None, DeviceAck, FrameSent };
enum class TorqueState { Disabled, Enabled };

struct CommandOptions {
  CommandSequence sequence{};
  BatchId batch{};
  bool require_ack{};
  std::shared_ptr<std::atomic<bool>> cancelled;
};

struct ServoResult {
  ServoId id{};
  CommandSequence sequence{};
  ServoStatus status{ServoStatus::Accepted};
  ServoConfirmation confirmation{ServoConfirmation::None};
  int error_code{};
  std::string detail;
  std::optional<int> position_tick;
  std::optional<bool> torque_enabled;
  Time sampled_at{};
  bool accepted() const noexcept { return status == ServoStatus::Accepted; }
  std::string message() const;
};
using CommandFuture = std::future<ServoResult>;
class ServoState;

// Data only: no callbacks into devices or SDK objects.
struct ServoRequest {
  ServoId id{};
  ServoOperation operation{};
  Tick tick{};
  std::uint16_t speed{};
  std::uint8_t acceleration{};
  TorqueState torque{TorqueState::Disabled};
  Deadline deadline{};
  CommandOptions options;
  std::shared_ptr<ServoState> feedback_sink;
  std::shared_ptr<std::promise<ServoResult>> completion;
  std::shared_ptr<std::atomic<bool>> lifecycle_cancelled;
};

ServoResult result_for(const ServoRequest &, ServoStatus, std::string detail = {});
CommandFuture completed_command(ServoResult result);
ServoResult wait_for_command(CommandFuture &, Deadline, ServoId, CommandSequence = 0);

class ServoCommandPort {
public:
  virtual ~ServoCommandPort() = default;
  virtual CommandFuture submit(ServoRequest request) = 0;
  virtual bool open_loop_submit(ServoRequest request) = 0;
  virtual void cancel_pending() noexcept {}
};
}
