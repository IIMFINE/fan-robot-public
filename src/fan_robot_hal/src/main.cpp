#include "fan_robot_hal/controller.hpp"
#include <csignal>
#include <iostream>
#include <thread>

namespace {
volatile std::sig_atomic_t running = 1;
void stop(int) { running = 0; }
}

int main(int argc, char **argv) {
  using namespace fan_robot_hal;
  try {
    std::filesystem::path path;
    bool validate = false, mock_override = false;
    for (int i = 1; i < argc; ++i) {
      const std::string arg = argv[i];
      if (arg == "--config" && i + 1 < argc) path = argv[++i];
      else if (arg == "--validate-config") validate = true;
      else if (arg == "--mock") mock_override = true;
      else if (arg == "--help") {
        std::cout << "fan_robot_hal [--config PATH] [--validate-config] [--mock]\n"
                     "Select backend in the HAL config (real or mock); --mock overrides it.\n";
        return 0;
      } else throw std::invalid_argument("unknown/incomplete argument: " + arg);
    }
    auto config = load_hal_config(path);
    if (mock_override) config.backend = HardwareBackend::Mock;
    MessageCodec command("HalCommand"), state("HalState");
    if (validate) {
      std::cout << "backend: " << (config.backend == HardwareBackend::Mock ? "mock" : "real") << '\n';
      std::cout << "configuration valid; hardware zero calibration: "
                << (config.zero_calibrated ? "ready" : "not ready") << '\n';
      if (!config.zero_calibration_path.empty())
        std::cout << "zero_calibration_path: " << config.zero_calibration_path << '\n';
      return 0;
    }
    auto hardware = make_hardware(config);
    HalController controller(config, *hardware);
    std::signal(SIGINT, stop);
    std::signal(SIGTERM, stop);
    const bool started = controller.start(Clock::now());
    if (!started) std::cerr << "HAL startup failed: " << controller.state(Clock::now())["fault"] << '\n';
    const auto period = std::chrono::nanoseconds(static_cast<std::int64_t>(1e9 / config.rate_hz));
    const auto state_period = std::chrono::nanoseconds(static_cast<std::int64_t>(1e9 / config.state_rate_hz));
    // Reopening a network session never reopens a faulted device or restores motion targets.
    while (running) {
      try {
        Transport transport(config.zenoh_config_path);
        transport.subscribe(config.input_key, [&](const Bytes &payload) {
          const auto received = Clock::now();
          try { controller.submit(command.decode(payload), received); }
          catch (const std::exception &error) {
            controller.invalidate();
            std::cerr << "invalid HalCommand: " << error.what() << '\n';
          }
        });
        auto next = Clock::now(), next_state = next;
        while (running) {
          const auto now = Clock::now();
          controller.tick(now);
          if (now >= next_state) {
            transport.publish(config.state_key, state.encode(controller.state(now)));
            next_state = now + state_period;
          }
          pace(next, period);
        }
        transport.unsubscribe();
        controller.shutdown();
        transport.publish(config.state_key, state.encode(controller.state(Clock::now())));
      } catch (const std::exception &error) {
        controller.invalidate();
        controller.tick(Clock::now());
        std::cerr << "HAL transport unavailable: " << error.what() << '\n';
        for (int i = 0; i < 10 && running; ++i)
          std::this_thread::sleep_for(std::chrono::milliseconds(100));
      }
    }
    controller.shutdown();
    return controller.state(Clock::now())["state"] == "FAULT" ? 1 : 0;
  } catch (const std::exception &error) {
    std::cerr << "fan_robot_hal: " << error.what() << '\n';
    return 1;
  }
}
