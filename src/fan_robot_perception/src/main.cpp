#include <atomic>
#include <csignal>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <opencv2/core/utility.hpp>

#include "fan_robot_perception/camera.hpp"
#include "fan_robot_perception/config.hpp"
#include "fan_robot_perception/observation.hpp"
#include "fan_robot_perception/perception_source.hpp"
#include "fan_robot_perception/publisher.hpp"
#include "fan_robot_perception/tracker.hpp"

namespace {

constexpr int kOpenCvThreadCount = 4;

std::atomic_bool running{true};

void stop(int) { running.store(false); }

void print_observation(
    const fan_robot_perception::TrackedObservation &observation) {
  std::cout << "sequence=" << observation.sequence
            << " valid=" << std::boolalpha << observation.valid
            << " observed=" << observation.observed;
  if (observation.valid) {
    std::cout << " position=[" << observation.position_m[0] << ", "
              << observation.position_m[1] << ", " << observation.position_m[2]
              << ']';
  }
  std::cout << '\n';
}

std::filesystem::path default_config_path() {
  const auto path =
      std::filesystem::path(ament_index_cpp::get_package_share_directory(
          "fan_robot_perception")) /
      "config/default.toml";
  if (!std::filesystem::is_regular_file(path)) {
    throw std::runtime_error("default perception config was not found: " +
                             path.string());
  }
  return path;
}

struct Arguments {
  std::filesystem::path config;
  bool validate_config{};
  bool no_zenoh{};
  std::uint64_t max_frames{};
};

Arguments parse_arguments(int argc, char **argv) {
  Arguments arguments;
  for (int index = 1; index < argc; ++index) {
    const std::string argument = argv[index];
    if (argument == "--config" && index + 1 < argc) {
      arguments.config = argv[++index];
    } else if (argument == "--validate-config") {
      arguments.validate_config = true;
    } else if (argument == "--no-zenoh") {
      arguments.no_zenoh = true;
    } else if (argument == "--max-frames" && index + 1 < argc) {
      arguments.max_frames = std::stoull(argv[++index]);
    } else if (argument == "--help") {
      std::cout << "Usage: fan_robot_perception [--config PATH] "
                   "[--validate-config] [--no-zenoh] [--max-frames N]\n";
      std::exit(0);
    } else {
      throw std::invalid_argument("unknown or incomplete argument: " +
                                  argument);
    }
  }
  if (arguments.config.empty()) {
    arguments.config = default_config_path();
  }
  return arguments;
}

} // namespace

int main(int argc, char **argv) {
  try {
    cv::setNumThreads(kOpenCvThreadCount);
    const Arguments arguments = parse_arguments(argc, argv);
    const auto config =
        fan_robot_perception::load_perception_config(arguments.config);
    if (arguments.validate_config) {
      std::cout << "configuration valid\n";
      return 0;
    }
    if (!config.calibration.intrinsics_calibrated ||
        !config.calibration.world_calibrated) {
      throw std::runtime_error(
          "camera intrinsics and world extrinsics must be calibrated");
    }
    if (config.calibration.image_width != config.camera.width ||
        config.calibration.image_height != config.camera.height) {
      throw std::runtime_error(
          "runtime image size must match the calibration image size");
    }

    fan_robot_perception::Camera camera(config.camera);
    const auto perception_source =
        fan_robot_perception::make_perception_source(config);
    fan_robot_perception::ObjectTracker tracker(config.target_object_id,
                                                config.filter);
    std::unique_ptr<fan_robot_perception::ObservationPublisher> publisher;
    if (!arguments.no_zenoh) {
      publisher = std::make_unique<fan_robot_perception::ObservationPublisher>(
          config.zenoh);
    }

    std::signal(SIGINT, stop);
    std::signal(SIGTERM, stop);
    std::uint64_t frames = 0;
    int consecutive_capture_failures = 0;
    bool detection_was_enabled = arguments.no_zenoh;
    auto next_state = fan_robot_perception::SteadyClock::now();
    while (running.load() &&
           (arguments.max_frames == 0 || frames < arguments.max_frames)) {
      fan_robot_perception::Frame frame;
      if (!camera.read(frame)) {
        if (++consecutive_capture_failures >= 10) {
          throw std::runtime_error("camera failed to provide ten frames");
        }
        continue;
      }
      consecutive_capture_failures = 0;

      const bool detection_enabled = arguments.no_zenoh || publisher->detection_enabled();
      if (detection_enabled != detection_was_enabled) {
        tracker.reset();
        detection_was_enabled = detection_enabled;
      }
      const auto measurement = detection_enabled
          ? perception_source->measure(frame.image)
          : std::optional<fan_robot_perception::PoseMeasurement>{};
      const auto observation = tracker.update(
          measurement, frame.captured_at, frame.source_time_ns);
      if (publisher) {
        publisher->update_camera_image(frame.image);
        publisher->publish(observation);
        if (frame.captured_at >= next_state) {
          publisher->publish_state(true);
          next_state = frame.captured_at +
              std::chrono::milliseconds(1000 / config.zenoh.state_rate_hz);
        }
      } else {
        print_observation(observation);
      }
      ++frames;
    }
    return 0;
  } catch (const std::exception &error) {
    std::cerr << "fan_robot_perception: " << error.what() << '\n';
    return 1;
  }
}
