#include "fan_robot_hal/feetech_sdk_thread.hpp"
#include <algorithm>
#include <condition_variable>
#include <deque>
#include <thread>

namespace fan_robot_hal {
namespace {
// A lease rejects a second independent runtime, without hiding the runtime in
// a global singleton. Its lifetime includes close/reopen and failed startup.
class RuntimeLease {
public:
  RuntimeLease() {
    if (occupied_.exchange(true))
      throw std::logic_error("a Feetech SDK runtime already exists in this process");
  }
  ~RuntimeLease() { occupied_.store(false); }
private:
  static std::atomic<bool> occupied_;
};
std::atomic<bool> RuntimeLease::occupied_{false};

bool cancelled(const ServoRequest &request) {
  return (request.options.cancelled && request.options.cancelled->load()) ||
         (request.lifecycle_cancelled && request.lifecycle_cancelled->load());
}
void complete(ServoRequest &request, ServoResult result) {
  result.id = request.id;
  result.sequence = request.options.sequence;
  if (request.feedback_sink && result.status != ServoStatus::Cancelled &&
      (request.operation == ServoOperation::ReadFeedback ||
                               request.operation == ServoOperation::Probe ||
                               request.operation == ServoOperation::SetTorque || !result.accepted()))
    request.feedback_sink->update(result);
  if (request.completion) request.completion->set_value(std::move(result));
}
}

struct FeetechSdkThread::Impl {
  std::unique_ptr<RuntimeLease> lease;
  const HalConfig config;
  const ServoBusMode mode;
  const SdkAdapterFactory factory;
  std::mutex lifecycle, mutex;
  std::condition_variable condition;
  std::deque<ServoRequest> queue;
  std::shared_ptr<std::atomic<bool>> cancel_epoch{std::make_shared<std::atomic<bool>>(false)};
  std::vector<ServoEndpoint> endpoints;
  std::thread worker;
  bool opened{}, stopping{true};

  Impl(HalConfig config, ServoBusMode mode, SdkAdapterFactory factory)
      : config(std::move(config)), mode(mode), factory(std::move(factory)) {}

  std::optional<ServoResult> enqueue_error(const ServoRequest &request) const {
    // Caller holds the queue lock through validation and enqueue.
    if (!opened || stopping)
      return result_for(request, ServoStatus::Closed, "runtime closed");
    if (Clock::now() >= request.deadline)
      return result_for(request, ServoStatus::Expired, "request expired before enqueue");
    if (cancelled(request))
      return result_for(request, ServoStatus::Cancelled, "command cancelled");
    if (mode == ServoBusMode::ZeroCalibration &&
        (request.operation == ServoOperation::SetPosition ||
         (request.operation == ServoOperation::SetTorque && request.torque == TorqueState::Enabled)))
      return result_for(request, ServoStatus::Cancelled,
                        "motion/torque enable disabled during zero calibration");
    const auto endpoint = std::find_if(endpoints.begin(), endpoints.end(),
        [&](const auto &e) { return e.config.id == request.id && e.state == request.feedback_sink; });
    if (endpoint == endpoints.end())
      return result_for(request, ServoStatus::DeviceError, "unknown servo ID/state");
    if (queue.size() >= 256)
      return result_for(request, ServoStatus::Cancelled, "servo request queue full");
    return std::nullopt;
  }
  ServoRequest request_for(const ServoEndpoint &endpoint, ServoOperation operation) const {
    ServoRequest request;
    request.id = endpoint.config.id;
    request.operation = operation;
    request.feedback_sink = endpoint.state;
    request.deadline = Clock::now() + std::chrono::milliseconds(config.io_timeout_ms * 4 + 5);
    return request;
  }
  void invalidate(ServoStatus status) {
    for (const auto &endpoint : endpoints) endpoint.state->invalidate(status);
  }
  void cancel_queue(ServoStatus status, const std::string &detail) {
    // Caller holds the queue lock.
    for (auto &request : queue) complete(request, result_for(request, status, detail));
    queue.clear();
  }
  void fail(const ServoResult &result) {
    std::lock_guard lock(mutex);
    opened = false;
    stopping = true;
    cancel_queue(ServoStatus::Cancelled, result.message());
    invalidate(result.status);
  }
  void stop() noexcept {
    {
      std::lock_guard lock(mutex);
      cancel_epoch->store(true, std::memory_order_release);
      cancel_epoch = std::make_shared<std::atomic<bool>>(false);
      opened = false;
      stopping = true;
      cancel_queue(ServoStatus::Closed, "runtime closed before execution");
    }
    condition.notify_all();
    if (worker.joinable()) worker.join();
    invalidate(ServoStatus::Closed);
    lease.reset();
  }
  void initialize(FeetechSdkAdapter &adapter) {
    adapter.open(config);
    std::vector<const ServoEndpoint *> probed;
    try {
      for (const auto &endpoint : endpoints) {
        auto request = request_for(endpoint, ServoOperation::Probe);
        auto result = adapter.probe(request);
        complete(request, result);
        if (!result.accepted())
          throw std::runtime_error(result.message() + ": " + endpoint.config.name);
        probed.push_back(&endpoint);
      }
      for (const auto *endpoint : probed) {
        auto request = request_for(*endpoint, ServoOperation::SetTorque);
        // Startup always leaves the axes unloaded. App lifecycle commands are
        // the only path allowed to enable torque after probing.
        request.torque = TorqueState::Disabled;
        const auto result = adapter.set_torque(request);
        complete(request, result);
        if (!result.accepted())
          throw std::runtime_error(result.message() + ": " + endpoint->config.name);
      }
    } catch (...) {
      // A partial startup must still attempt to unload every axis that replied
      // to probing; one failed axis must not suppress the remaining attempts.
      for (const auto *endpoint : probed) {
        auto request = request_for(*endpoint, ServoOperation::SetTorque);
        request.torque = TorqueState::Disabled;
        (void)adapter.set_torque(request);
      }
      throw;
    }
    for (const auto &endpoint : endpoints) endpoint.state->set_ready(true);
  }
  bool compatible(const std::vector<ServoRequest> &group, const ServoRequest &next) const {
    const auto &first = group.front();
    return next.operation == ServoOperation::SetPosition && !next.options.require_ack &&
        !cancelled(next) && next.deadline > Clock::now() &&
        next.options.batch == first.options.batch && next.speed == first.speed &&
        next.acceleration == first.acceleration &&
        std::none_of(group.begin(), group.end(), [&](const auto &r) { return r.id == next.id; });
  }
  ServoResult execute(FeetechSdkAdapter &adapter, const ServoRequest &request) {
    switch (request.operation) {
      case ServoOperation::Probe: return adapter.probe(request);
      case ServoOperation::SetTorque: return adapter.set_torque(request);
      case ServoOperation::SetPosition: return adapter.set_position(request);
      case ServoOperation::ReadFeedback: return adapter.read_feedback(request);
    }
    return result_for(request, ServoStatus::DeviceError, "unknown operation");
  }
  void dispatch(FeetechSdkAdapter &adapter, std::vector<ServoRequest> &group) {
    // Recheck every member after the merge window, immediately before I/O.
    const auto invalid = std::find_if(group.begin(), group.end(), [](const auto &r) {
      return cancelled(r) || Clock::now() >= r.deadline;
    });
    if (invalid != group.end()) {
      for (auto &request : group) {
        const auto status = Clock::now() >= request.deadline ? ServoStatus::Expired : ServoStatus::Cancelled;
        complete(request, result_for(request, status, "batch cancelled or expired before SDK call"));
      }
      return;
    }
    ServoResult result;
    try {
      result = group.size() > 1 ? adapter.set_positions(group) : execute(adapter, group.front());
    } catch (const std::exception &error) {
      result = result_for(group.front(), ServoStatus::TransportError, error.what());
    }
    // Calibration must latch every SDK failure, including one on an axis whose
    // endpoints were already captured. Otherwise later good frames could hide
    // the failure before the operator confirms the next endpoint.
    // Control mode retains per-axis timeout/device-error recovery; transport
    // loss always invalidates the whole runtime.
    const bool fatal = !result.accepted() &&
        (mode == ServoBusMode::ZeroCalibration || result.status == ServoStatus::TransportError);
    if (fatal) fail(result);
    if (!result.accepted() && !fatal && group.front().operation != ServoOperation::ReadFeedback &&
        group.front().options.batch != 0) {
      std::lock_guard lock(mutex);
      for (auto it = queue.begin(); it != queue.end();) {
        if (it->options.batch == group.front().options.batch) {
          complete(*it, result_for(*it, ServoStatus::Cancelled,
                                  "cancelled after a previous servo request failed"));
          it = queue.erase(it);
        } else {
          ++it;
        }
      }
    }
    for (auto &request : group) complete(request, result);
  }
  void loop(FeetechSdkAdapter &adapter) {
    const auto period = std::chrono::nanoseconds(static_cast<std::int64_t>(1e9 / config.feedback_rate_hz));
    auto next_feedback = Clock::now() + period;
    std::size_t feedback_index = 0;
    while (true) {
      std::vector<ServoRequest> group;
      {
        std::unique_lock lock(mutex);
        condition.wait_until(lock, next_feedback, [&] { return stopping || !queue.empty(); });
        if (stopping) break;
        if (!queue.empty()) {
          auto selected = std::find_if(queue.begin(), queue.end(), [](const auto &r) {
            return r.operation != ServoOperation::ReadFeedback;
          });
          if (selected == queue.end()) selected = queue.begin();
          group.push_back(std::move(*selected));
          queue.erase(selected);
          if (group.front().operation == ServoOperation::SetPosition && !group.front().options.require_ack) {
            const auto merge_until = std::min(group.front().deadline,
                Clock::now() + std::chrono::milliseconds(1));
            // At most 1 ms, even when no other caller submits a position.
            condition.wait_until(lock, merge_until, [&] { return stopping; });
            while (!queue.empty() && group.size() < endpoints.size() && compatible(group, queue.front())) {
              group.push_back(std::move(queue.front()));
              queue.pop_front();
            }
          }
          if (stopping) {
            for (auto &request : group)
              complete(request, result_for(request, ServoStatus::Closed, "runtime closed before execution"));
            break;
          }
        } else {
          group.push_back(request_for(endpoints.at(feedback_index), ServoOperation::ReadFeedback));
          feedback_index = (feedback_index + 1) % endpoints.size();
          next_feedback = Clock::now() + period;
        }
      }
      dispatch(adapter, group);
    }
  }
  void run(std::promise<void> ready) noexcept {
    std::unique_ptr<FeetechSdkAdapter> adapter;
    bool announced = false;
    try {
      adapter = factory();
      initialize(*adapter);
      {
        std::lock_guard lock(mutex);
        if (stopping) throw std::runtime_error("servo startup cancelled");
        opened = true;
      }
      ready.set_value();
      announced = true;
      loop(*adapter);
    } catch (...) {
      ServoResult failure;
      failure.status = ServoStatus::TransportError;
      failure.detail = "SDK worker stopped";
      fail(failure);
      if (!announced) ready.set_exception(std::current_exception());
    }
    if (adapter) {
      // Also runs on partial startup, transport failure and orderly exit.
      // Each request has its own deadline so a failed axis cannot consume the
      // remaining axes' opportunity to unload.
      for (const auto &endpoint : endpoints) {
        try {
          auto request = request_for(endpoint, ServoOperation::SetTorque);
          request.torque = TorqueState::Disabled;
          auto result = adapter->set_torque(request);
          complete(request, result);
        } catch (...) {}
      }
      adapter->close();
    }
    invalidate(ServoStatus::Closed);
    // Adapter and its SMS_STS are destroyed on this thread as well.
  }
};

FeetechSdkThread::FeetechSdkThread(HalConfig config, ServoBusMode mode, SdkAdapterFactory factory)
    : impl_(std::make_unique<Impl>(std::move(config), mode, std::move(factory))) {}
FeetechSdkThread::~FeetechSdkThread() { close(); }
void FeetechSdkThread::open(const std::vector<ServoEndpoint> &endpoints) {
  std::lock_guard lifecycle(impl_->lifecycle);
  {
    std::lock_guard lock(impl_->mutex);
    if (impl_->opened) return;
  }
  impl_->stop();
  impl_->endpoints = endpoints;
  if (endpoints.empty()) throw std::invalid_argument("empty ServoRegistry");
  {
    std::lock_guard lock(impl_->mutex);
    impl_->stopping = false;
    impl_->lease = std::make_unique<RuntimeLease>();
  }
  std::promise<void> ready;
  auto future = ready.get_future();
  impl_->worker = std::thread([this, ready = std::move(ready)]() mutable { impl_->run(std::move(ready)); });
  const auto deadline = Clock::now() + std::chrono::milliseconds(
      endpoints.size() * impl_->config.io_timeout_ms * 8 + 100);
  try {
    if (future.wait_until(deadline) != std::future_status::ready)
      throw std::runtime_error("servo startup timeout");
    future.get();
  } catch (...) {
    impl_->stop();
    throw;
  }
}
CommandFuture FeetechSdkThread::submit(ServoRequest request) {
  std::lock_guard lock(impl_->mutex);
  if (request.operation == ServoOperation::SetPosition ||
      (request.operation == ServoOperation::SetTorque && request.torque == TorqueState::Enabled))
    request.lifecycle_cancelled = impl_->cancel_epoch;
  if (auto error = impl_->enqueue_error(request))
    return completed_command(std::move(*error));
  request.completion = std::make_shared<std::promise<ServoResult>>();
  auto future = request.completion->get_future();
  impl_->queue.push_back(std::move(request));
  impl_->condition.notify_one();
  return future;
}
bool FeetechSdkThread::open_loop_submit(ServoRequest request) {
  std::lock_guard lock(impl_->mutex);
  if (request.operation == ServoOperation::SetPosition ||
      (request.operation == ServoOperation::SetTorque && request.torque == TorqueState::Enabled))
    request.lifecycle_cancelled = impl_->cancel_epoch;
  if (impl_->enqueue_error(request)) return false;
  request.completion.reset();
  impl_->queue.push_back(std::move(request));
  impl_->condition.notify_one();
  return true;
}
void FeetechSdkThread::cancel_pending() noexcept {
  std::lock_guard lock(impl_->mutex);
  impl_->cancel_epoch->store(true, std::memory_order_release);
  impl_->cancel_epoch = std::make_shared<std::atomic<bool>>(false);
  for (auto it = impl_->queue.begin(); it != impl_->queue.end();) {
    if (cancelled(*it)) {
      complete(*it, result_for(*it, ServoStatus::Cancelled, "cancelled by lifecycle stop"));
      it = impl_->queue.erase(it);
    } else ++it;
  }
  impl_->condition.notify_all();
}
void FeetechSdkThread::close() noexcept {
  std::lock_guard lifecycle(impl_->lifecycle);
  impl_->stop();
}
}
