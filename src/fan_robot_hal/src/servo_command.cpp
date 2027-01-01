#include "fan_robot_hal/servo_command.hpp"

namespace fan_robot_hal {
std::string ServoResult::message() const {
  const char *status_name = "unknown";
  switch (status) {
    case ServoStatus::Accepted: status_name = "accepted"; break;
    case ServoStatus::DeviceError: status_name = "device_error"; break;
    case ServoStatus::Timeout: status_name = "timeout"; break;
    case ServoStatus::TransportError: status_name = "transport_error"; break;
    case ServoStatus::Expired: status_name = "expired"; break;
    case ServoStatus::Closed: status_name = "closed"; break;
    case ServoStatus::Cancelled: status_name = "cancelled"; break;
  }
  return "servo ID " + std::to_string(id) + " sequence " + std::to_string(sequence) +
      " " + status_name + " (code " + std::to_string(error_code) + "): " + detail;
}
ServoResult result_for(const ServoRequest &request, ServoStatus status, std::string detail) {
  ServoResult result;
  result.id = request.id;
  result.sequence = request.options.sequence;
  result.status = status;
  result.detail = std::move(detail);
  return result;
}
CommandFuture completed_command(ServoResult result) {
  std::promise<ServoResult> completion;
  auto future = completion.get_future();
  completion.set_value(std::move(result));
  return future;
}
ServoResult wait_for_command(CommandFuture &future, Deadline deadline, ServoId id,
                             CommandSequence sequence) {
  if (future.wait_until(deadline) == std::future_status::ready) return future.get();
  ServoRequest request;
  request.id = id;
  request.options.sequence = sequence;
  return result_for(request, ServoStatus::Timeout, "request completion deadline exceeded");
}
}
