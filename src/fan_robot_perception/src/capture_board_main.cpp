#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <ament_index_cpp/get_package_share_directory.hpp>

#include "fan_robot_perception/camera.hpp"
#include "fan_robot_perception/capture_monitor.hpp"
#include "fan_robot_perception/checkerboard.hpp"
#include "fan_robot_perception/config.hpp"

namespace {

using fan_robot_perception::CaptureMonitorStatus;
using fan_robot_perception::SteadyClock;

struct Arguments {
  std::filesystem::path config;
  std::filesystem::path board_config;
  std::filesystem::path output{"calibration/camera"};
  std::string device;
  int count{20};
  int min_interval_ms{700};
  double min_shift_px{40.0};
  int timeout_s{300};
  int web_port{8002};
  bool skip_board_check{};
};

std::filesystem::path package_config_path(const std::filesystem::path &filename) {
  const auto path =
      std::filesystem::path(ament_index_cpp::get_package_share_directory(
          "fan_robot_perception")) /
      "config" / filename;
  if (!std::filesystem::is_regular_file(path)) {
    throw std::runtime_error("package config was not found: " + path.string());
  }
  return path;
}

long long strict_integer(const std::string &value, const std::string &name) {
  std::size_t consumed = 0;
  long long parsed = 0;
  try {
    parsed = std::stoll(value, &consumed);
  } catch (const std::exception &) {
    throw std::invalid_argument(name + " must be an integer");
  }
  if (consumed != value.size()) {
    throw std::invalid_argument(name + " must be an integer");
  }
  return parsed;
}

int positive_integer(const std::string &value, const std::string &name) {
  const long long parsed = strict_integer(value, name);
  if (parsed <= 0 || parsed > std::numeric_limits<int>::max()) {
    throw std::invalid_argument(name + " must be a positive integer");
  }
  return static_cast<int>(parsed);
}

int web_port(const std::string &value) {
  const long long parsed = strict_integer(value, "--web-port");
  if (parsed < 1 || parsed > 65535) {
    throw std::invalid_argument("--web-port must be between 1 and 65535");
  }
  return static_cast<int>(parsed);
}

Arguments parse_arguments(int argc, char **argv) {
  Arguments arguments;
  for (int index = 1; index < argc; ++index) {
    const std::string argument = argv[index];
    const bool has_value = index + 1 < argc;
    if (argument == "--config" && has_value) {
      arguments.config = argv[++index];
    } else if (argument == "--board-config" && has_value) {
      arguments.board_config = argv[++index];
    } else if (argument == "--output" && has_value) {
      arguments.output = argv[++index];
    } else if (argument == "--device" && has_value) {
      arguments.device = argv[++index];
    } else if (argument == "--count" && has_value) {
      arguments.count = positive_integer(argv[++index], "--count");
    } else if (argument == "--min-interval-ms" && has_value) {
      arguments.min_interval_ms =
          positive_integer(argv[++index], "--min-interval-ms");
    } else if (argument == "--min-shift-px" && has_value) {
      arguments.min_shift_px = std::stod(argv[++index]);
    } else if (argument == "--timeout-s" && has_value) {
      arguments.timeout_s = positive_integer(argv[++index], "--timeout-s");
    } else if (argument == "--web-port" && has_value) {
      arguments.web_port = web_port(argv[++index]);
    } else if (argument == "--no-board-check") {
      arguments.skip_board_check = true;
    } else if (argument == "--help") {
      std::cout
          << "Usage: fan_robot_capture_board [--config FILE] "
             "[--board-config FILE] [--output DIR] [--device DEV]\n"
             "                              [--count N] "
             "[--min-interval-ms MS] [--min-shift-px PX]\n"
             "                              [--timeout-s S] [--web-port PORT] "
             "[--no-board-check]\n";
      std::exit(0);
    } else {
      throw std::invalid_argument("unknown or incomplete argument: " + argument);
    }
  }
  if (!std::isfinite(arguments.min_shift_px) ||
      arguments.min_shift_px < 0.0) {
    throw std::invalid_argument(
        "--min-shift-px must be a finite non-negative number");
  }
  if (arguments.config.empty()) {
    arguments.config = package_config_path("default.toml");
  }
  if (arguments.board_config.empty()) {
    arguments.board_config = package_config_path("camera_calibration.toml");
  }
  return arguments;
}

double mean_shift_px(const std::vector<cv::Point2f> &current,
                     const std::vector<cv::Point2f> &previous) {
  if (previous.empty() || current.size() != previous.size()) {
    return std::numeric_limits<double>::infinity();
  }
  double total = 0.0;
  for (std::size_t index = 0; index < current.size(); ++index) {
    total += cv::norm(current[index] - previous[index]);
  }
  return total / static_cast<double>(current.size());
}

std::filesystem::path image_path(const std::filesystem::path &directory,
                                 int index) {
  std::ostringstream name;
  name << std::setw(3) << std::setfill('0') << index << ".png";
  return directory / name.str();
}

int remaining_seconds(SteadyClock::time_point deadline) {
  const auto remaining = deadline - SteadyClock::now();
  return std::max(0, static_cast<int>(
                         std::chrono::duration_cast<std::chrono::seconds>(remaining)
                             .count()));
}

std::string overlay_phase(const std::string &phase) {
  if (phase == "board_not_found") {
    return "Board not found";
  }
  if (phase == "interval_wait") {
    return "Waiting for interval";
  }
  if (phase == "shift_too_small") {
    return "Move or tilt board";
  }
  if (phase == "ready") {
    return "Ready";
  }
  if (phase == "saved") {
    return "Saved";
  }
  if (phase == "completed") {
    return "Completed";
  }
  if (phase == "error") {
    return "Error";
  }
  return "Starting";
}

void publish_preview(fan_robot_perception::CaptureMonitor &monitor,
                     const cv::Mat &original,
                     const std::vector<cv::Point2f> &corners,
                     const cv::Size &board_size,
                     const CaptureMonitorStatus &status) {
  cv::Mat preview = original.clone();
  if (!corners.empty()) {
    cv::drawChessboardCorners(preview, board_size, corners, true);
  }
  const int line_height = std::max(24, preview.rows / 24);
  const double scale = std::max(0.55, preview.cols / 1280.0);
  const int thickness = std::max(1, preview.cols / 640);
  const auto draw_line = [&](const std::string &text, int line,
                             const cv::Scalar &color) {
    const cv::Point origin(14, line_height * line);
    cv::putText(preview, text, origin, cv::FONT_HERSHEY_SIMPLEX, scale,
                cv::Scalar(0, 0, 0), thickness + 3, cv::LINE_AA);
    cv::putText(preview, text, origin, cv::FONT_HERSHEY_SIMPLEX, scale, color,
                thickness, cv::LINE_AA);
  };
  draw_line(overlay_phase(status.phase), 1,
            status.phase == "error" ? cv::Scalar(80, 80, 255)
                                      : cv::Scalar(80, 255, 120));
  draw_line("Saved " + std::to_string(status.saved) + "/" +
                std::to_string(status.target),
            2, cv::Scalar(255, 255, 255));
  if (!status.last_saved_file.empty()) {
    draw_line("Last: " + status.last_saved_file, 3,
              cv::Scalar(255, 255, 255));
  }

  std::vector<unsigned char> jpeg;
  if (!cv::imencode(".jpg", preview, jpeg,
                    {cv::IMWRITE_JPEG_QUALITY, 82})) {
    throw std::runtime_error("cannot encode web preview as JPEG");
  }
  monitor.publish_preview(std::move(jpeg));
}

} // namespace

int main(int argc, char **argv) {
  std::unique_ptr<fan_robot_perception::CaptureMonitor> monitor;
  CaptureMonitorStatus status;
  bool monitor_started = false;
  try {
    const Arguments arguments = parse_arguments(argc, argv);
    auto camera_config = fan_robot_perception::load_camera_config(arguments.config);
    if (!arguments.device.empty()) {
      camera_config.device = arguments.device;
    }
    const auto board = fan_robot_perception::load_camera_calibration_config(
        arguments.board_config);
    const cv::Size board_size(board.board_columns, board.board_rows);

    std::filesystem::create_directories(arguments.output);
    status.target = arguments.count;
    status.device = camera_config.device;
    status.width = camera_config.width;
    status.height = camera_config.height;
    status.board_columns = board.board_columns;
    status.board_rows = board.board_rows;
    status.output = arguments.output.string();
    status.remaining_seconds = arguments.timeout_s;
    status.message = arguments.skip_board_check
                         ? "已禁用棋盘检测，按最小时间间隔自动保存"
                         : "正在打开相机";
    monitor = std::make_unique<fan_robot_perception::CaptureMonitor>(status);
    std::string listen_error;
    if (!monitor->start(arguments.web_port, listen_error)) {
      throw std::runtime_error(listen_error);
    }
    monitor_started = true;

    fan_robot_perception::Camera camera(camera_config);
    std::cout << "capturing from " << camera_config.device << " at "
              << camera_config.width << "x" << camera_config.height << "; board "
              << board_size.width << "x" << board_size.height << "; target "
              << arguments.count << " images into " << arguments.output << '\n'
              << "web monitor: http://127.0.0.1:" << arguments.web_port << '\n'
              << "remote access: http://<robot-ip>:" << arguments.web_port << '\n';

    const auto deadline = SteadyClock::now() +
                          std::chrono::seconds(arguments.timeout_s);
    auto next_accept_at = SteadyClock::now();
    auto next_preview_at = SteadyClock::now();
    std::vector<cv::Point2f> accepted_corners;
    cv::Size image_size;
    int read_failures = 0;

    while (status.saved < arguments.count) {
      const auto now = SteadyClock::now();
      status.remaining_seconds = remaining_seconds(deadline);
      if (now >= deadline) {
        throw std::runtime_error("capture timed out after " +
                                 std::to_string(arguments.timeout_s) + " s with " +
                                 std::to_string(status.saved) + " images");
      }
      fan_robot_perception::Frame frame;
      if (!camera.read(frame)) {
        if (++read_failures > 100) {
          throw std::runtime_error("camera stopped delivering frames");
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        continue;
      }
      read_failures = 0;
      if (image_size.area() == 0) {
        image_size = frame.image.size();
        status.width = image_size.width;
        status.height = image_size.height;
      } else if (frame.image.size() != image_size) {
        throw std::runtime_error("camera changed frame size during capture");
      }

      std::vector<cv::Point2f> corners;
      bool board_found = arguments.skip_board_check;
      if (!arguments.skip_board_check) {
        cv::Mat gray;
        if (frame.image.channels() == 1) {
          gray = frame.image;
        } else {
          cv::cvtColor(frame.image, gray, cv::COLOR_BGR2GRAY);
        }
        board_found = fan_robot_perception::find_complete_checkerboard(
            gray, board_size, corners);
      }

      bool should_save = false;
      if (!board_found) {
        status.phase = "board_not_found";
        status.message = "调整棋盘位置，使其完整进入画面";
      } else if (now < next_accept_at) {
        status.phase = "interval_wait";
        status.message = arguments.skip_board_check
                             ? "已禁用棋盘检测，等待下一次自动保存"
                             : "棋盘已检测，等待最小保存间隔";
      } else if (!arguments.skip_board_check &&
                 mean_shift_px(corners, accepted_corners) <
                     arguments.min_shift_px) {
        status.phase = "shift_too_small";
        status.message = "增大棋盘平移、倾斜或距离变化";
      } else {
        status.phase = "ready";
        status.message = arguments.skip_board_check ? "准备自动保存当前帧"
                                                     : "当前棋盘姿态可以保存";
        should_save = true;
      }

      if (should_save) {
        const auto path = image_path(arguments.output, status.saved);
        bool image_written = false;
        if (arguments.skip_board_check) {
          image_written = cv::imwrite(path.string(), frame.image);
          if (!image_written) {
            throw std::runtime_error("cannot write image: " + path.string());
          }
        } else {
          image_written = fan_robot_perception::write_validated_checkerboard_png(
              path, frame.image, board_size);
        }
        if (!image_written) {
          corners.clear();
          should_save = false;
          status.phase = "board_not_found";
          status.message = "PNG 复检未检测到完整棋盘，请保持棋盘稳定";
        } else {
          accepted_corners = corners;
          ++status.saved;
          ++status.save_sequence;
          status.last_saved_file = path.filename().string();
          next_accept_at = SteadyClock::now() +
                           std::chrono::milliseconds(arguments.min_interval_ms);
          status.phase = "saved";
          status.message = "已保存 " + status.last_saved_file;
          std::cout << "saved " << status.saved << "/" << arguments.count << ": "
                    << path << '\n'
                    << std::flush;
        }
      }

      if (status.saved >= arguments.count) {
        status.phase = "completed";
        status.message = "采集完成";
        status.finished = true;
      }
      monitor->publish_status(status);
      if (now >= next_preview_at || should_save || status.finished) {
        publish_preview(*monitor, frame.image, corners, board_size, status);
        next_preview_at = now + std::chrono::milliseconds(100);
      }
    }

    std::cout << "captured " << status.saved << " images at " << image_size.width
              << "x" << image_size.height << " into " << arguments.output << '\n';
    std::this_thread::sleep_for(std::chrono::seconds(3));
    monitor->stop();
    return 0;
  } catch (const std::exception &error) {
    std::cerr << "fan_robot_capture_board: " << error.what() << '\n';
    if (monitor_started) {
      status.phase = "error";
      status.message = error.what();
      status.error = error.what();
      status.finished = true;
      monitor->publish_status(status);
      std::this_thread::sleep_for(std::chrono::seconds(3));
      monitor->stop();
    }
    return 1;
  }
}
