#include "fan_robot_app/config.hpp"
#include "fan_robot_app/controller.hpp"
#include "fan_robot_app/web.hpp"

#include <csignal>
#include <iostream>
#include <thread>

namespace {
volatile std::sig_atomic_t running = 1;
void stop(int) { running = 0; }
}

int main(int argc, char **argv) {
  using namespace fan_robot_app;
  try {
    std::filesystem::path hal_path, app_path;
    bool validate = false, dry_run = false;
    for (int i = 1; i < argc; ++i) {
      const std::string arg = argv[i];
      if (arg == "--config" && i + 1 < argc) hal_path = argv[++i];
      else if (arg == "--app-config" && i + 1 < argc) app_path = argv[++i];
      else if (arg == "--validate-config") validate = true;
      else if (arg == "--dry-run") dry_run = true;
      else if (arg == "--help") {
        std::cout << "fan_robot_app [--config HAL_CONFIG] [--app-config APP_CONFIG] "
                     "[--validate-config] [--dry-run]\n";
        return 0;
      } else throw std::invalid_argument("unknown/incomplete argument: " + arg);
    }
    const auto config = fan_robot_app::load_app_config(hal_path, app_path);
    MessageCodec input("FanCommand"), output("HalCommand"), hal_state("HalState"),
        perception_state("PerceptionState"), observation("TrackedObservation"),
        perception_control_codec("PerceptionControl"), robot_state_codec("RobotState");
    if (validate) { std::cout << "configuration valid\n"; return 0; }
    fan_robot_app::AppController controller(config);
    fan_robot_app::WebServer web(controller, config.web_host, config.web_port);
    web.start();
    std::signal(SIGINT, stop);
    std::signal(SIGTERM, stop);
    const auto period = std::chrono::nanoseconds(static_cast<std::int64_t>(1e9 / config.rate_hz));
    while (running) {
      try {
        Transport transport(config.zenoh_config_path);
        transport.subscribe(config.input_key, [&](const Bytes &payload) {
          const auto received = Clock::now();
          try { controller.submit(input.decode(payload), received); }
          catch (const std::exception &error) {
            controller.invalidate();
            std::cerr << "invalid FanCommand: " << error.what() << '\n';
          }
        });
        transport.subscribe(config.hal_state_key, [&](const Bytes &payload) {
          try { controller.submit_hal_state(hal_state.decode(payload), Clock::now()); }
          catch (const std::exception &error) { std::cerr << "invalid HalState: " << error.what() << '\n'; }
        });
        transport.subscribe(config.perception_state_key, [&](const Bytes &payload) {
          try { controller.submit_perception_state(perception_state.decode(payload), Clock::now()); }
          catch (const std::exception &error) { std::cerr << "invalid PerceptionState: " << error.what() << '\n'; }
        });
        transport.subscribe(config.observation_key, [&](const Bytes &payload) {
          try { controller.submit_observation(observation.decode(payload), Clock::now()); }
          catch (const std::exception &error) { std::cerr << "invalid TrackedObservation: " << error.what() << '\n'; }
        });
        auto next = Clock::now();
        while (running) {
          auto command = controller.tick(Clock::now());
          const auto now = Clock::now();
          if (dry_run) std::cout << command.dump() << std::endl;
          else {
            transport.publish(config.output_key, output.encode(command));
            transport.publish(config.perception_control_key,
                              perception_control_codec.encode(controller.perception_control(now)));
            transport.publish(config.robot_state_key,
                              robot_state_codec.encode(controller.robot_state(now)));
          }
          pace(next, period);
        }
        transport.unsubscribe();
        controller.invalidate();
        if (!dry_run) transport.publish(config.output_key, output.encode(controller.tick(Clock::now())));
      } catch (const std::exception &error) {
        controller.invalidate();
        std::cerr << "App transport unavailable: " << error.what() << '\n';
        for (int i = 0; i < 10 && running; ++i)
          std::this_thread::sleep_for(std::chrono::milliseconds(100));
      }
    }
    web.stop();
    return 0;
  } catch (const std::exception &error) {
    std::cerr << "fan_robot_app: " << error.what() << '\n';
    return 1;
  }
}
