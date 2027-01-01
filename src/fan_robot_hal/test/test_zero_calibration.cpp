#include "fan_robot_hal/zero_calibration.hpp"
#include <toml++/toml.h>
#include <algorithm>
#include <cstdlib>
#include <fstream>
#include <iostream>

using namespace fan_robot_hal;
#define CHECK(x) do { if (!(x)) throw std::runtime_error("check failed: " #x); } while (false)
template<class F> void rejects(F f) {
  bool rejected = false;
  try { f(); } catch (const std::exception &) { rejected = true; }
  CHECK(rejected);
}
struct TempDirectory {
  std::filesystem::path path = std::filesystem::temp_directory_path() /
      ("fan-robot-zero-" + new_stream_id());
  TempDirectory() { std::filesystem::create_directories(path); }
  ~TempDirectory() { std::error_code error; std::filesystem::remove_all(path, error); }
};
void write_toml(const std::filesystem::path &path, const toml::table &value) {
  std::ofstream stream(path);
  stream.exceptions(std::ios::failbit | std::ios::badbit);
  stream << value;
}
struct SampleServos : ServoBus {
  bool opened{}, moving{}, disconnected{}, invalid{}, frozen{}, duplicate{};
  int reads{}, endpoint_reads{}, position{};
  FeedbackSnapshot cached;
  void position_at_endpoint(const AxisConfig &axis, bool second) {
    // Reverse the stop order for even IDs, independent of installation direction.
    position = 2060 + axis.motor_id + ((second != (axis.motor_id % 2 == 0)) ? 1000 : -1000);
    endpoint_reads = 0;
  }
  void open() override { opened = true; }
  void close() noexcept override { opened = false; }
  void write_positions(const std::vector<ServoTarget> &) override {
    throw std::runtime_error("calibration must not move any joint");
  }
  int read_position(std::uint8_t id) override {
    CHECK(opened);
    if (disconnected) throw std::runtime_error("injected disconnect");
    if (invalid) return 4096;
    (void)id;
    ++reads;
    const auto sample = endpoint_reads++;
    return position + (moving ? sample * 4 : sample % 3 - 1);
  }
  FeedbackSnapshot feedback(std::uint8_t id) override {
    if (frozen || (duplicate && duplicate_reads++ % 2 == 0)) return cached;
    cached = ServoBus::feedback(id);
    return cached;
  }
  int duplicate_reads{1};
};

int main() {
  try {
    TempDirectory temporary;
    const auto path = temporary.path / "hal.toml";
    auto root = toml::parse_file(resolve_config_path("fan_robot_hal").string());
    root.insert_or_assign("zero_calibrated", true);
    root.insert_or_assign("zero_calibration_path", "calibration/axes_zero.toml");
    for (auto &axis : *root["axes"].as_array()) {
      CHECK(!axis.as_table()->contains("zero_tick"));
      CHECK(!axis.as_table()->contains("min_tick"));
      CHECK(!axis.as_table()->contains("max_tick"));
    }
    write_toml(path, root);
    auto config = load_hal_config(path);
    CHECK(config.zero_calibration_path == temporary.path / "calibration/axes_zero.toml");
    CHECK(!config.zero_calibrated);  // A missing file cannot be bypassed by the legacy flag.
    for (const auto &axis : config.axes) CHECK(axis.zero_tick == 2048);

    SampleServos servos;
    servos.open();
    const auto position = [&](const AxisConfig &axis, bool second) {
      servos.position_at_endpoint(axis, second);
    };
    const auto capture = [&](const HalConfig &settings) {
      return capture_zero_calibration(settings, servos, false, position);
    };
    const auto calibration = capture(config);
    CHECK(servos.reads == 120);
    CHECK(calibration["method"] == "axis_reference");
    CHECK(calibration["axes"][0]["min_tick"] == 1061);
    CHECK(calibration["axes"][0]["max_tick"] == 3061);
    CHECK(calibration["axes"][0]["zero_tick"] == 1061);
    CHECK(calibration["axes"][5]["zero_tick"] == 2066);
    CHECK(calibration["mock"] == false);
    save_zero_calibration(config.zero_calibration_path, calibration);
    const auto calibration_toml = toml::parse_file(config.zero_calibration_path.string());
    auto loaded = load_hal_config(path);
    CHECK(loaded.zero_calibrated);
    CHECK(loaded.axes[0].zero_tick == 1061);
    CHECK(loaded.axes[0].min_tick == 1061);
    CHECK(loaded.axes[0].max_tick == 1974);
    DeviceRegistry registry(loaded);
    CHECK(registry.servo_target(0, 0).tick == 1061);
    CHECK(registry.angle(0, 1061) == 0);
    CHECK(std::abs(registry.angle(0, 1974) - 1.4) < 0.002);

    auto narrow_travel = calibration;
    narrow_travel["axes"][0]["min_tick"] = 1961;
    narrow_travel["axes"][0]["max_tick"] = 2161;
    narrow_travel["axes"][0]["zero_tick"] = 1961;
    auto constrained = config;
    apply_zero_calibration(constrained, narrow_travel);
    CHECK(constrained.axes[0].min_tick == 1961);
    CHECK(constrained.axes[0].max_tick == 2161);
    rejects([&] { validate_axis_limits(constrained); });
    rejects([&] { DeviceRegistry(constrained).servo_target(0, 0.5); });

    // Preserve per-axis provenance across disk round trips. Switching a mocked
    // axis back to real must require a new physical zero capture.
    auto mixed_config = config;
    mixed_config.axes[0].mock = true;
    servos.duplicate = true;
    const auto reads_before = servos.reads;
    const auto mixed = capture(mixed_config);
    CHECK(servos.reads == reads_before + 100);  // Cached duplicates never count as new frames.
    CHECK(mixed["axes"][0]["zero_tick"] == mixed_config.axes[0].min_tick);
    servos.duplicate = false;
    CHECK(mixed["axes"][0]["mock"] == true);
    CHECK(mixed["axes"][1]["mock"] == false);
    save_zero_calibration(config.zero_calibration_path, mixed);
    const auto mixed_file = load_config("fan_robot_hal", config.zero_calibration_path);
    apply_zero_calibration(mixed_config, mixed_file);
    CHECK(mixed_config.zero_calibrated);
    mixed_config.axes[0].mock = false;
    apply_zero_calibration(mixed_config, mixed_file);
    CHECK(!mixed_config.zero_calibrated);
    auto legacy = calibration;
    legacy["method"] = "range_midpoint";
    for (auto &axis : legacy["axes"]) {
      axis["zero_tick"] = (axis["min_tick"].get<int>() + axis["max_tick"].get<int>() + 1) / 2;
      axis.erase("angle_reference");
    }
    for (bool with_method : {true, false}) {
      if (!with_method) legacy.erase("method");
      save_zero_calibration(config.zero_calibration_path, legacy);
      const auto reused = load_hal_config(path);
      CHECK(reused.zero_calibrated);
      CHECK(reused.axes[0].zero_tick == 1061);
      CHECK(reused.axes[0].angle_reference == AxisAngleReference::MinAngle);
      CHECK(reused.axes[1].zero_tick == 2062);
      CHECK(DeviceRegistry(reused).servo_target(0, 0).tick == 1061);
      CHECK(DeviceRegistry(reused).servo_target(1, 0).tick == 2062);
    }
    auto zero_only = legacy;
    for (auto &axis : zero_only["axes"]) {
      axis.erase("mock");
      axis.erase("min_tick");
      axis.erase("max_tick");
    }
    save_zero_calibration(config.zero_calibration_path, zero_only);
    const auto zero_only_loaded = load_hal_config(path);
    CHECK(zero_only_loaded.axes[0].zero_tick == 2061);
    CHECK(zero_only_loaded.axes[0].angle_reference == AxisAngleReference::Zero);
    apply_zero_calibration(mixed_config, zero_only);
    CHECK(mixed_config.zero_calibrated);

    // Match by name and ID, independently of file ordering.
    auto reversed = calibration;
    std::reverse(reversed["axes"].begin(), reversed["axes"].end());
    save_zero_calibration(config.zero_calibration_path, reversed);
    CHECK(load_hal_config(path).axes[0].zero_tick == 1061);
    CHECK(!load_config("fan_robot_hal", path)["axes"][0].contains("zero_tick"));

    for (int failure = 0; failure < 13; ++failure) {
      auto bad = calibration_toml;
      auto &axes = *bad["axes"].as_array();
      if (failure == 0) axes.erase(axes.cbegin());
      if (failure == 1) *axes[5].as_table() = *axes[0].as_table();
      if (failure == 2) axes[5].as_table()->insert_or_assign("name", "unknown");
      if (failure == 3) axes[5].as_table()->insert_or_assign("motor_id", 42);
      if (failure == 4) axes[5].as_table()->insert_or_assign("zero_tick", 4096);
      if (failure == 5) axes[5].as_table()->insert_or_assign("zero_tick", 2048.5);
      if (failure == 6) bad.insert_or_assign("schema_version", 2);
      if (failure == 7) bad.erase("mock");
      if (failure == 8) axes[5].as_table()->erase("min_tick");
      if (failure == 9) axes[5].as_table()->insert_or_assign("zero_tick", 2067);
      if (failure == 10) axes[5].as_table()->insert_or_assign("max_tick", 1966);
      if (failure == 11) axes[5].as_table()->insert_or_assign("max_tick", 4095);
      if (failure == 12) {
        // An unknown method must not fall back to legacy zero-only loading.
        bad.insert_or_assign("method", "unknown");
        for (auto &axis : axes) {
          axis.as_table()->erase("min_tick");
          axis.as_table()->erase("max_tick");
        }
      }
      write_toml(config.zero_calibration_path, bad);
      auto unchanged = config;
      rejects([&] { apply_zero_calibration(unchanged,
          load_config("fan_robot_hal", config.zero_calibration_path)); });
      CHECK(unchanged.axes[0].zero_tick == 2048);
      CHECK(!unchanged.zero_calibrated);
      rejects([&] { load_hal_config(path); });
      CHECK(load_hal_config(path, false).axes[0].zero_tick == 2048);
    }

    auto mock = calibration;
    mock["mock"] = true;
    save_zero_calibration(config.zero_calibration_path, mock);
    CHECK(!load_hal_config(path).zero_calibrated);
    CHECK(load_hal_config(path).axes[0].zero_tick == 1061);

    // The raw tick range is derived from the angle range after applying the
    // measured zero; it is no longer an independently configured field.
    CHECK(load_hal_config(path).axes[0].min_tick == 1061);
    CHECK(load_hal_config(path, false).axes[0].min_tick == 2048);

    // Motion, invalid feedback and communication failures leave the previous file untouched.
    const auto previous = load_config("fan_robot_hal", config.zero_calibration_path);
    servos.moving = true;
    rejects([&] {
      save_zero_calibration(config.zero_calibration_path,
                            capture(config));
    });
    servos.moving = false;
    servos.invalid = true;
    rejects([&] { capture(config); });
    servos.invalid = false;
    servos.disconnected = true;
    rejects([&] { capture(config); });
    servos.disconnected = false;
    servos.frozen = true;
    servos.cached = {2061, true, Clock::now(), ServoStatus::Accepted};
    rejects([&] { capture(config); });  // A valid but unchanging timestamp must fail.
    servos.frozen = false;
    rejects([&] { capture_zero_calibration(config, servos, false, {}); });

    auto mock_config = config;
    for (auto &axis : mock_config.axes) {
      axis.min_tick = 0;
      axis.max_tick = 101;
    }
    auto rounded = capture_zero_calibration(mock_config, servos, true, {});
    CHECK(rounded["axes"][0]["zero_tick"] == 0);
    for (const auto limits : {std::array<int, 2>{2000, 2000}, {2000, 2006}, {100, 4000}}) {
      mock_config.axes[0].min_tick = limits[0];
      mock_config.axes[0].max_tick = limits[1];
      rejects([&] { capture_zero_calibration(mock_config, servos, true, {}); });
    }
    CHECK(load_config("fan_robot_hal", config.zero_calibration_path) == previous);

    // Parse errors are not treated as a missing calibration, but recalibration can recover them.
    { std::ofstream truncated(config.zero_calibration_path); truncated << "{"; }
    rejects([&] { load_hal_config(path); });
    CHECK(load_hal_config(path, false).axes[0].zero_tick == 2048);
    save_zero_calibration(config.zero_calibration_path, calibration);
    CHECK(load_hal_config(path).zero_calibrated);

    root.insert_or_assign("zero_calibration_path", config.zero_calibration_path.string());
    write_toml(path, root);
    CHECK(load_hal_config(path).zero_calibrated);
    root.insert_or_assign("zero_calibration_path", "~/" + temporary.path.filename().string() + ".toml");
    write_toml(path, root);
    CHECK(load_hal_config(path).zero_calibration_path ==
          std::filesystem::path(std::getenv("HOME")) / (temporary.path.filename().string() + ".toml"));
    root.insert_or_assign("zero_calibration_path", "./hal.toml");
    write_toml(path, root);
    rejects([&] { load_hal_config(path, false); });

    // Obsolete inline zeros and flags cannot replace a hardware calibration file.
    root.erase("zero_calibration_path");
    root["axes"][0].as_table()->insert_or_assign("zero_tick", 1000);
    write_toml(path, root);
    CHECK(!load_hal_config(path).zero_calibrated);
    CHECK(load_hal_config(path).axes[0].zero_tick == 2048);
    root.insert_or_assign("zero_calibration_path", config.zero_calibration_path.string());
    write_toml(path, root);
    CHECK(load_hal_config(path).zero_calibrated);
    CHECK(load_hal_config(path).axes[0].zero_tick == 1061);

    const auto blocked = temporary.path / "directory.toml";
    std::filesystem::create_directory(blocked);
    rejects([&] { save_zero_calibration(blocked, calibration); });
    CHECK(std::filesystem::is_directory(blocked));
    for (const auto &entry : std::filesystem::directory_iterator(temporary.path))
      CHECK(entry.path().filename().string().find(".tmp-") == std::string::npos);
    std::cout << "Zero calibration: endpoint references, fresh stable capture, paths, mapping and failures passed\n";
  } catch (const std::exception &error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
