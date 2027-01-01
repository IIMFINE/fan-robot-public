#include "fan_robot_hal/feetech_sdk_adapter.hpp"
#include "fan_robot_hal/serial.hpp"

#include <scservo/SCServo.h>
#include <algorithm>
#include <system_error>
#include <thread>

namespace fan_robot_hal {
namespace {
struct SdkFailure : std::runtime_error {
  ServoStatus status;
  int code;
  SdkFailure(ServoStatus status, std::string detail, int code = 0)
      : std::runtime_error(std::move(detail)), status(status), code(code) {}
};

// The pinned SDK drops write errors and restarts read timeouts indefinitely.
// Keep its protocol implementation, replacing only its virtual serial hooks
// with the HAL's exclusive, nonblocking UART and absolute transaction deadlines.
class BoundedSdk final : public SMS_STS {
public:
  bool begin(int baud, const char *device) override {
    serial_.open(device, baud);
    return true;
  }
  void end() noexcept override { serial_.close(); }
  void prepare(const ServoRequest &request) {
    request_deadline_ = request.deadline;
    expected_id_ = request.id;
    Error = 0;
    Err = 0;
    transmitted = 0;
  }
  std::size_t transmitted{};
private:
  int writeSCS(unsigned char *data, int size) override {
    if (size < 0 || tx_.size() + size > SCSERVO_BUFFER_SIZE)
      throw SdkFailure(ServoStatus::TransportError, "SDK transmit buffer overflow");
    tx_.insert(tx_.end(), data, data + size);
    return static_cast<int>(tx_.size());
  }
  int writeSCS(unsigned char byte) override { return writeSCS(&byte, 1); }
  void rFlushSCS() override {
    if (Clock::now() >= request_deadline_)
      throw SdkFailure(ServoStatus::Timeout, "SDK request deadline exceeded");
    io_deadline_ = std::min(request_deadline_, Clock::now() + std::chrono::milliseconds(IOTimeOut));
    tx_.clear();
    serial_.discard_input();
  }
  void wFlushSCS() override {
    serial_.write_all(tx_.data(), tx_.size(), io_deadline_);
    transmitted += tx_.size();
    tx_.clear();
  }
  int readSCS(unsigned char *data, int size) override {
    std::size_t received = 0;
    while (received < static_cast<std::size_t>(size)) {
      const auto count = serial_.read_some(data + received, size - received, io_deadline_);
      if (!count) throw SdkFailure(ServoStatus::Timeout, "SDK response timeout");
      received += count;
    }
    // The upstream Read implementation validates checksum but not reply ID.
    if (size < 6 || data[2] != expected_id_ || data[3] + 4 != size)
      throw SdkFailure(ServoStatus::TransportError, "SDK response ID/length mismatch");
    return size;
  }
  SerialPort serial_;
  Bytes tx_;
  Deadline request_deadline_{}, io_deadline_{};
  ServoId expected_id_{};
};

class Adapter final : public FeetechSdkAdapter {
public:
  Adapter() : owner_(std::this_thread::get_id()) {}
  ~Adapter() override { close(); }
  void open(const HalConfig &config) override {
    check_thread();
    sdk_.IOTimeOut = config.io_timeout_ms;
    sdk_.begin(config.servo_baud, config.servo_device.c_str());
  }
  ServoResult probe(const ServoRequest &request) override {
    return execute(request, [&] {
      if (sdk_.Ping(request.id) != request.id)
        throw SdkFailure(ServoStatus::DeviceError, "servo did not answer Ping");
      const auto mode = sdk_.readByte(request.id, SMS_STS_MODE);
      check(mode >= 0, "cannot read servo mode");
      if (mode != SMS_STS_MODE_SERVO)
        throw SdkFailure(ServoStatus::DeviceError, "servo must already be in position mode");
      return sample(request);
    });
  }
  ServoResult set_torque(const ServoRequest &request) override {
    return execute(request, [&] {
      const bool enabled = request.torque == TorqueState::Enabled;
      check(sdk_.EnableTorque(request.id, enabled ? 1 : 0) == 1, "failed to set servo torque");
      {
        const auto torque = sdk_.readByte(request.id, SMS_STS_TORQUE_ENABLE);
        check(torque >= 0, "failed to read servo torque");
        if (torque != (enabled ? 1 : 0))
          throw SdkFailure(ServoStatus::DeviceError, "servo torque readback mismatch");
      }
      auto result = result_for(request, ServoStatus::Accepted);
      result.confirmation = ServoConfirmation::DeviceAck;
      result.torque_enabled = enabled;
      result.sampled_at = Clock::now();
      return result;
    });
  }
  ServoResult set_position(const ServoRequest &request) override {
    return execute(request, [&] {
      check(sdk_.WritePosEx(request.id, request.tick, request.speed, request.acceleration) == 1,
            "position write failed");
      auto result = result_for(request, ServoStatus::Accepted);
      result.confirmation = ServoConfirmation::DeviceAck;
      return result;
    });
  }
  ServoResult set_positions(const std::vector<ServoRequest> &requests) override {
    auto first = requests.front();
    for (const auto &request : requests) first.deadline = std::min(first.deadline, request.deadline);
    return execute(first, [&] {
      std::vector<u8> ids, accelerations;
      std::vector<s16> positions;
      std::vector<u16> speeds;
      for (const auto &request : requests) {
        ids.push_back(request.id);
        positions.push_back(request.tick);
        speeds.push_back(request.speed);
        accelerations.push_back(request.acceleration);
      }
      sdk_.SyncWritePosEx(ids.data(), ids.size(), positions.data(), speeds.data(), accelerations.data());
      if (sdk_.transmitted != 8 + 8 * requests.size())
        throw SdkFailure(ServoStatus::TransportError, "incomplete SDK sync-write frame");
      auto result = result_for(first, ServoStatus::Accepted);
      result.confirmation = ServoConfirmation::FrameSent;
      return result;
    });
  }
  ServoResult read_feedback(const ServoRequest &request) override {
    return execute(request, [&] { return sample(request); });
  }
  void close() noexcept override { sdk_.end(); }
private:
  void check_thread() const {
    if (std::this_thread::get_id() != owner_)
      throw std::logic_error("Feetech SDK accessed outside its worker");
  }
  void check(bool success, const char *detail) {
    if (sdk_.Error) throw SdkFailure(ServoStatus::DeviceError, detail, sdk_.Error);
    if (!success) throw SdkFailure(ServoStatus::TransportError, detail);
  }
  ServoResult sample(const ServoRequest &request) {
    check(sdk_.FeedBack(request.id) == 1, "feedback read failed");
    const auto tick = sdk_.ReadPos(-1);
    if (tick < 0 || tick > 4095)
      throw SdkFailure(ServoStatus::DeviceError, "invalid servo position");
    const auto torque = sdk_.readByte(request.id, SMS_STS_TORQUE_ENABLE);
    check(torque >= 0, "torque feedback read failed");
    auto result = result_for(request, ServoStatus::Accepted);
    result.position_tick = tick;
    result.torque_enabled = torque != 0;
    result.sampled_at = Clock::now();
    return result;
  }
  template<class F> ServoResult execute(const ServoRequest &request, F operation) {
    check_thread();
    if (Clock::now() >= request.deadline)
      return result_for(request, ServoStatus::Expired, "request expired before SDK call");
    try {
      sdk_.prepare(request);
      auto result = operation();
      if (Clock::now() > request.deadline)
        return result_for(request, ServoStatus::Timeout, "SDK completion exceeded deadline");
      return result;
    } catch (const SdkFailure &error) {
      auto result = result_for(request, error.status, error.what());
      result.error_code = error.code;
      return result;
    } catch (const std::system_error &error) {
      auto result = result_for(request, ServoStatus::TransportError, error.what());
      result.error_code = error.code().value();
      return result;
    } catch (const std::exception &error) {
      const std::string detail = error.what();
      return result_for(request, detail == "serial write timeout" ? ServoStatus::Timeout :
                        ServoStatus::TransportError, detail);
    }
  }
  const std::thread::id owner_;
  BoundedSdk sdk_;
};
}
std::unique_ptr<FeetechSdkAdapter> make_feetech_sdk_adapter() { return std::make_unique<Adapter>(); }
}
