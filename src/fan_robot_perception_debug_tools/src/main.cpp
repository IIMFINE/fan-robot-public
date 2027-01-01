#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <variant>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <nlohmann/json.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "fan_robot_perception_debug_tools/camera_image_store.hpp"
#include "fan_robot_perception_debug_tools/debug_server.hpp"
#include "fan_robot_perception_debug_tools/observation_store.hpp"
#include "fan_robot_perception_debug_tools/zenoh_messages.hpp"
#include "zenoh.hxx"

namespace {

using fan_robot_perception_debug_tools::CameraImageStore;
using fan_robot_perception_debug_tools::deserialize_jpeg_publication_state;
using fan_robot_perception_debug_tools::ObservationStore;
using fan_robot_perception_debug_tools::serialize_jpeg_publication_request;

std::atomic_bool running{true};
constexpr std::string_view kMessagePackEncoding = "application/msgpack";

void stop(int) { running.store(false); }

struct Arguments {
  std::string host{"0.0.0.0"};
  int port{8003};
  std::size_t history_size{600};
  double stale_after_ms{500.0};
  std::string key{"fan_robot/rl/eval/ball_position"};
  std::string image_service_key{"fan_robot/perception/debug/camera"};
  std::uint64_t image_timeout_ms{500};
  std::string zenoh_config_path;
  std::string zenoh_mode{"peer"};
  std::string zenoh_connect;
  std::string zenoh_listen;
  bool demo{};
};

long long strict_integer(const std::string &value, const char *name) {
  std::size_t consumed{};
  long long result{};
  try {
    result = std::stoll(value, &consumed);
  } catch (const std::exception &) {
    throw std::invalid_argument(std::string(name) + " must be an integer");
  }
  if (consumed != value.size()) {
    throw std::invalid_argument(std::string(name) + " must be an integer");
  }
  return result;
}

double strict_positive_number(const std::string &value, const char *name) {
  std::size_t consumed{};
  double result{};
  try {
    result = std::stod(value, &consumed);
  } catch (const std::exception &) {
    throw std::invalid_argument(std::string(name) + " must be a number");
  }
  if (consumed != value.size() || !std::isfinite(result) || result <= 0.0) {
    throw std::invalid_argument(std::string(name) +
                                " must be a positive finite number");
  }
  return result;
}

Arguments parse_arguments(int argc, char **argv) {
  Arguments arguments;
  for (int index = 1; index < argc; ++index) {
    const std::string argument = argv[index];
    const bool has_value = index + 1 < argc;
    if (argument == "--host" && has_value) {
      arguments.host = argv[++index];
    } else if (argument == "--port" && has_value) {
      const auto port = strict_integer(argv[++index], "--port");
      if (port < 1 || port > 65535) {
        throw std::invalid_argument("--port must be between 1 and 65535");
      }
      arguments.port = static_cast<int>(port);
    } else if (argument == "--history-size" && has_value) {
      const auto history_size = strict_integer(argv[++index], "--history-size");
      if (history_size < 1 || history_size > 100000) {
        throw std::invalid_argument(
            "--history-size must be between 1 and 100000");
      }
      arguments.history_size = static_cast<std::size_t>(history_size);
    } else if (argument == "--stale-after-ms" && has_value) {
      arguments.stale_after_ms =
          strict_positive_number(argv[++index], "--stale-after-ms");
    } else if (argument == "--key" && has_value) {
      arguments.key = argv[++index];
    } else if (argument == "--image-service-key" && has_value) {
      arguments.image_service_key = argv[++index];
    } else if (argument == "--image-timeout-ms" && has_value) {
      const auto timeout = strict_integer(argv[++index], "--image-timeout-ms");
      if (timeout < 1 || timeout > 10000) {
        throw std::invalid_argument(
            "--image-timeout-ms must be between 1 and 10000");
      }
      arguments.image_timeout_ms = static_cast<std::uint64_t>(timeout);
    } else if (argument == "--zenoh-config" && has_value) {
      arguments.zenoh_config_path = argv[++index];
    } else if (argument == "--zenoh-mode" && has_value) {
      arguments.zenoh_mode = argv[++index];
    } else if (argument == "--zenoh-connect" && has_value) {
      arguments.zenoh_connect = argv[++index];
    } else if (argument == "--zenoh-listen" && has_value) {
      arguments.zenoh_listen = argv[++index];
    } else if (argument == "--demo") {
      arguments.demo = true;
    } else if (argument == "--help") {
      std::cout
          << "Usage: fan_robot_perception_debug_tools [options]\n"
             "  --host HOST              HTTP listen address (default "
             "0.0.0.0)\n"
             "  --port PORT              HTTP listen port (default 8003)\n"
             "  --history-size N         Retained valid positions (default "
             "600)\n"
             "  --stale-after-ms MS      Mark stream stale after MS (default "
             "500)\n"
             "  --key KEY                Zenoh observation key\n"
             "  --image-service-key KEY  Zenoh JPEG publication switch key\n"
             "  --image-timeout-ms MS    Switch query timeout (default 500)\n"
             "  --zenoh-config PATH      Zenoh JSON5 configuration file\n"
             "  --zenoh-mode MODE        peer or client (default peer)\n"
             "  --zenoh-connect ENDPOINT Zenoh endpoint to connect to\n"
             "  --zenoh-listen ENDPOINT  Zenoh endpoint to listen on\n"
             "  --demo                    Show generated observations without "
             "Zenoh\n";
      std::exit(0);
    } else {
      throw std::invalid_argument("unknown or incomplete argument: " +
                                  argument);
    }
  }
  if (arguments.host.empty()) {
    throw std::invalid_argument("--host must not be empty");
  }
  if (arguments.key.empty()) {
    throw std::invalid_argument("--key must not be empty");
  }
  if (arguments.image_service_key.empty()) {
    throw std::invalid_argument("--image-service-key must not be empty");
  }
  if (arguments.zenoh_mode != "peer" && arguments.zenoh_mode != "client") {
    throw std::invalid_argument("--zenoh-mode must be peer or client");
  }
  if (arguments.zenoh_mode == "client" && !arguments.zenoh_listen.empty()) {
    throw std::invalid_argument("--zenoh-listen must be empty in client mode");
  }
  return arguments;
}

std::string load_page() {
  const auto path =
      std::filesystem::path(ament_index_cpp::get_package_share_directory(
          "fan_robot_perception_debug_tools")) /
      "web/index.html";
  std::ifstream stream(path);
  if (!stream) {
    throw std::runtime_error("cannot open web page: " + path.string());
  }
  std::ostringstream contents;
  contents << stream.rdbuf();
  return contents.str();
}

zenoh::Config make_zenoh_config(const Arguments &arguments) {
  auto config = arguments.zenoh_config_path.empty()
                    ? zenoh::Config::create_default()
                    : zenoh::Config::from_file(arguments.zenoh_config_path);
  config.insert_json5(Z_CONFIG_MODE_KEY,
                      nlohmann::json(arguments.zenoh_mode).dump());
  if (!arguments.zenoh_connect.empty()) {
    config.insert_json5(
        Z_CONFIG_CONNECT_KEY,
        nlohmann::json::array({arguments.zenoh_connect}).dump());
  }
  if (!arguments.zenoh_listen.empty()) {
    config.insert_json5(Z_CONFIG_LISTEN_KEY,
                        nlohmann::json::array({arguments.zenoh_listen}).dump());
  }
  return config;
}

std::vector<unsigned char>
demo_camera_image(const std::array<double, 3> &position,
                  const std::array<double, 3> &velocity) {
  cv::Mat image(720, 1280, CV_8UC3, cv::Scalar(28, 31, 29));
  for (int x = 0; x < image.cols; x += 80) {
    cv::line(image, {x, 0}, {x, image.rows}, cv::Scalar(44, 50, 45), 1);
  }
  for (int y = 0; y < image.rows; y += 80) {
    cv::line(image, {0, y}, {image.cols, y}, cv::Scalar(44, 50, 45), 1);
  }
  const cv::Point center(
      static_cast<int>(image.cols * (0.5 + position[0] / 0.36)),
      static_cast<int>(image.rows * (0.82 - position[2] / 0.42)));
  cv::circle(image, center, 34, cv::Scalar(230, 230, 230), cv::FILLED,
             cv::LINE_AA);
  cv::circle(image, center, 38, cv::Scalar(82, 199, 217), 3, cv::LINE_AA);
  const cv::Point velocity_end(center.x + static_cast<int>(velocity[0] * 500.0),
                               center.y -
                                   static_cast<int>(velocity[2] * 500.0));
  cv::arrowedLine(image, center, velocity_end, cv::Scalar(243, 185, 88), 4,
                  cv::LINE_AA, 0, 0.22);
  cv::putText(image, "DEMO CAMERA", {34, 54}, cv::FONT_HERSHEY_SIMPLEX, 1.0,
              cv::Scalar(97, 215, 141), 2, cv::LINE_AA);
  cv::putText(image, "AprilTag target simulation", {34, 92},
              cv::FONT_HERSHEY_SIMPLEX, 0.65, cv::Scalar(190, 196, 191), 1,
              cv::LINE_AA);
  std::vector<unsigned char> jpeg;
  if (!cv::imencode(".jpg", image, jpeg, {cv::IMWRITE_JPEG_QUALITY, 82})) {
    throw std::runtime_error("cannot encode demo camera image");
  }
  return jpeg;
}

void run_demo(ObservationStore &store, CameraImageStore &camera_store) {
  std::uint64_t sequence{};
  const auto started_at = ObservationStore::Clock::now();
  while (running.load()) {
    const auto now = ObservationStore::Clock::now();
    const double t = std::chrono::duration<double>(now - started_at).count();
    const std::array<double, 3> position{0.09 * std::sin(t * 1.1),
                                         0.075 * std::sin(t * 0.8 + 0.7),
                                         0.17 + 0.07 * std::sin(t * 1.5)};
    const std::array<double, 3> velocity{0.099 * std::cos(t * 1.1),
                                         0.06 * std::cos(t * 0.8 + 0.7),
                                         0.105 * std::cos(t * 1.5)};
    std::array<double, 36> covariance{};
    covariance[0] = 0.000004;
    covariance[7] = 0.000004;
    covariance[14] = 0.000025;
    covariance[21] = 0.0004;
    covariance[28] = 0.0004;
    covariance[35] = 0.0009;
    const auto source_time_ns =
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            now.time_since_epoch())
            .count();
    const nlohmann::json message = {{"schema_version", 2},
                                    {"sequence", sequence++},
                                    {"source_time_ns", source_time_ns},
                                    {"frame_id", "fan_robot_world"},
                                    {"object_id", "ball-01-demo"},
                                    {"observed", true},
                                    {"valid", true},
                                    {"orientation_valid", true},
                                    {"measurement_age_ms", 3.2},
                                    {"reprojection_error_px", 0.48},
                                    {"position", position},
                                    {"velocity", velocity},
                                    {"orientation", {1.0, 0.0, 0.0, 0.0}},
                                    {"covariance", covariance}};
    store.ingest(message.dump(), now);
    if (sequence % 3 == 0) {
      camera_store.publish(demo_camera_image(position, velocity), now);
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(33));
  }
}

bool set_jpeg_publication(zenoh::Session &session, const Arguments &arguments,
                          CameraImageStore &camera_store, bool enabled) {
  zenoh::Session::GetOptions options;
  options.target = Z_QUERY_TARGET_BEST_MATCHING;
  options.timeout_ms = arguments.image_timeout_ms;
  options.payload = zenoh::Bytes(serialize_jpeg_publication_request(enabled));
  options.encoding = zenoh::Encoding(kMessagePackEncoding);
  auto replies =
      session.get(zenoh::KeyExpr(arguments.image_service_key), "",
                  zenoh::channels::FifoChannel(1), std::move(options));
  auto result = replies.recv();
  if (!std::holds_alternative<zenoh::Reply>(result)) {
    camera_store.record_error("camera publication switch timed out");
    return false;
  }
  const auto &reply = std::get<zenoh::Reply>(result);
  if (!reply.is_ok()) {
    camera_store.record_error(reply.get_err().get_payload().as_string());
    return false;
  }
  try {
    const auto state_payload = reply.get_ok().get_payload().as_vector();
    const std::string_view bytes(
        reinterpret_cast<const char *>(state_payload.data()),
        state_payload.size());
    if (deserialize_jpeg_publication_state(bytes) != enabled) {
      throw std::runtime_error("camera switch returned an unexpected state");
    }
  } catch (const std::exception &error) {
    camera_store.record_error(std::string("invalid camera switch reply: ") +
                              error.what());
    return false;
  }
  return true;
}

void run_zenoh(const Arguments &arguments, ObservationStore &store,
               CameraImageStore &camera_store) {
  while (running.load()) {
    try {
      auto session = zenoh::Session::open(make_zenoh_config(arguments));
      auto subscriber = session.declare_subscriber(
          zenoh::KeyExpr(arguments.key),
          [&store, &camera_store](const zenoh::Sample &sample) {
            const auto received_at = ObservationStore::Clock::now();
            const auto payload = sample.get_payload().as_vector();
            const std::string_view text(
                reinterpret_cast<const char *>(payload.data()), payload.size());
            if (!store.ingest_messagepack(text, received_at)) {
              std::cerr << "ignored invalid observation: "
                        << store.snapshot().last_error << '\n';
            }
            const auto attachment = sample.get_attachment();
            if (attachment) {
              camera_store.publish(attachment->get().as_vector(), received_at);
            }
          },
          zenoh::closures::none);
      std::cout << "Zenoh subscription: " << arguments.key << '\n';
      std::cout << "Zenoh JPEG publication switch: "
                << arguments.image_service_key << '\n';
      bool switch_enabled{};
      auto next_switch_request = ObservationStore::Clock::now();
      while (running.load()) {
        const auto now = ObservationStore::Clock::now();
        if (now >= next_switch_request) {
          if (set_jpeg_publication(session, arguments, camera_store, true)) {
            switch_enabled = true;
          }
          next_switch_request = now + std::chrono::seconds(2);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
      }
      if (switch_enabled) {
        set_jpeg_publication(session, arguments, camera_store, false);
      }
    } catch (const zenoh::ZException &error) {
      if (!running.load()) {
        break;
      }
      std::cerr << "Zenoh unavailable, retrying in 1 s: " << error.what()
                << '\n';
      for (int wait = 0; wait < 10 && running.load(); ++wait) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
      }
    }
  }
}

} // namespace

int main(int argc, char **argv) {
  try {
    const auto arguments = parse_arguments(argc, argv);
    ObservationStore store(arguments.history_size);
    CameraImageStore camera_store;
    fan_robot_perception_debug_tools::DebugServer server(
        store, camera_store,
        {arguments.host, arguments.port, arguments.stale_after_ms,
         arguments.key, load_page()});
    std::string error;
    if (!server.start(error)) {
      throw std::runtime_error(error);
    }

    std::signal(SIGINT, stop);
    std::signal(SIGTERM, stop);
    std::cout << "observation viewer: http://127.0.0.1:" << arguments.port
              << '\n'
              << "remote access: http://<robot-ip>:" << arguments.port << '\n';
    if (arguments.demo) {
      std::cout << "input: generated demo observations\n";
      run_demo(store, camera_store);
    } else {
      run_zenoh(arguments, store, camera_store);
    }
    server.stop();
    return 0;
  } catch (const std::exception &error) {
    std::cerr << "fan_robot_perception_debug_tools: " << error.what() << '\n';
    return 1;
  }
}
