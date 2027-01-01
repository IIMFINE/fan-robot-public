#include <chrono>
#include <cstdlib>
#include <iostream>
#include <string>
#include <string_view>

#include <nlohmann/json.hpp>

#include "fan_robot_perception_debug_tools/camera_image_store.hpp"
#include "fan_robot_perception_debug_tools/observation_store.hpp"

namespace {

int failures{};

#define CHECK(condition)                                                       \
  do {                                                                         \
    if (!(condition)) {                                                        \
      std::cerr << __FILE__ << ':' << __LINE__                                 \
                << ": CHECK failed: " << #condition << '\n';                   \
      ++failures;                                                              \
    }                                                                          \
  } while (false)

nlohmann::json observation(std::uint64_t sequence, bool valid = true) {
  nlohmann::json result = {
      {"schema_version", 2},
      {"sequence", sequence},
      {"source_time_ns", 123456},
      {"frame_id", "fan_robot_world"},
      {"object_id", "ball-01"},
      {"observed", true},
      {"valid", valid},
      {"orientation_valid", valid},
      {"measurement_age_ms", valid ? 3.5 : -1.0},
      {"reprojection_error_px", 0.4},
  };
  if (valid) {
    result["position"] = {0.01 * sequence, -0.02, 0.18};
    result["velocity"] = {0.1, 0.0, -0.01};
    result["orientation"] = {1.0, 0.0, 0.0, 0.0};
    result["covariance"] = std::vector<double>(36, 0.0);
  }
  return result;
}

void test_empty_snapshot() {
  fan_robot_perception_debug_tools::ObservationStore store(3);
  const auto snapshot = store.snapshot();
  CHECK(!snapshot.latest);
  CHECK(snapshot.history.empty());
  CHECK(!snapshot.transport_age_ms);

  const auto json = fan_robot_perception_debug_tools::snapshot_json(
      snapshot, 500.0, "test/key");
  CHECK(!json.at("has_observation").get<bool>());
  CHECK(json.at("latest").is_null());
  CHECK(json.at("stale").get<bool>());
  CHECK(json.at("key") == "test/key");
}

void test_valid_and_invalid_observations() {
  using Store = fan_robot_perception_debug_tools::ObservationStore;
  Store store(3);
  const auto received_at = Store::Clock::time_point(std::chrono::seconds(10));
  CHECK(store.ingest(observation(7).dump(), received_at));

  auto snapshot = store.snapshot(received_at + std::chrono::milliseconds(25));
  CHECK(snapshot.accepted_samples == 1);
  CHECK(snapshot.rejected_samples == 0);
  CHECK(snapshot.latest->at("sequence").get<int>() == 7);
  CHECK(snapshot.history.size() == 1);
  CHECK(snapshot.history[0].position[2] == 0.18);
  CHECK(snapshot.transport_age_ms && *snapshot.transport_age_ms == 25.0);

  CHECK(store.ingest(observation(8, false).dump(),
                     received_at + std::chrono::milliseconds(30)));
  snapshot = store.snapshot(received_at + std::chrono::milliseconds(40));
  CHECK(snapshot.accepted_samples == 2);
  CHECK(!snapshot.latest->at("valid").get<bool>());
  CHECK(snapshot.history.size() == 1);
  CHECK(snapshot.transport_age_ms && *snapshot.transport_age_ms == 10.0);
  CHECK(snapshot.receive_rate_hz > 33.3 && snapshot.receive_rate_hz < 33.4);
}

void test_messagepack_transport() {
  using Store = fan_robot_perception_debug_tools::ObservationStore;
  Store store(2);
  const auto payload = nlohmann::json::to_msgpack(observation(9));
  const std::string_view bytes(reinterpret_cast<const char *>(payload.data()),
                               payload.size());
  CHECK(store.ingest_messagepack(bytes));
  auto snapshot = store.snapshot();
  CHECK(snapshot.latest->at("sequence").get<int>() == 9);
  CHECK(snapshot.history.size() == 1);

  CHECK(!store.ingest_messagepack(observation(10).dump()));
  snapshot = store.snapshot();
  CHECK(snapshot.accepted_samples == 1);
  CHECK(snapshot.rejected_samples == 1);
}

void test_rejects_malformed_payloads() {
  fan_robot_perception_debug_tools::ObservationStore store(2);
  CHECK(!store.ingest("not-json"));
  auto invalid = observation(1);
  invalid["position"] = {1.0, 2.0};
  CHECK(!store.ingest(invalid.dump()));
  invalid = observation(2);
  invalid["schema_version"] = 1;
  CHECK(!store.ingest(invalid.dump()));

  auto snapshot = store.snapshot();
  CHECK(snapshot.rejected_samples == 3);
  CHECK(snapshot.accepted_samples == 0);
  CHECK(!snapshot.latest);
  CHECK(!snapshot.last_error.empty());

  CHECK(store.ingest(observation(3).dump()));
  snapshot = store.snapshot();
  CHECK(snapshot.accepted_samples == 1);
  CHECK(snapshot.last_error.empty());
}

void test_history_is_bounded_and_serialized() {
  fan_robot_perception_debug_tools::ObservationStore store(2);
  CHECK(store.ingest(observation(1).dump()));
  CHECK(store.ingest(observation(2).dump()));
  auto predicted = observation(3);
  predicted["observed"] = false;
  CHECK(store.ingest(predicted.dump()));

  const auto snapshot = store.snapshot();
  CHECK(snapshot.history.size() == 2);
  CHECK(snapshot.history[0].sequence == 2);
  CHECK(snapshot.history[1].sequence == 3);
  CHECK(!snapshot.history[1].observed);

  const auto json = fan_robot_perception_debug_tools::snapshot_json(
      snapshot, -1.0, "test/key");
  CHECK(json.at("history").size() == 2);
  CHECK(json.at("history")[1].at("observed") == false);
  CHECK(json.at("stale").get<bool>());
}

void test_camera_image_store() {
  using Store = fan_robot_perception_debug_tools::CameraImageStore;
  Store store;
  const auto received_at = Store::Clock::time_point(std::chrono::seconds(5));
  CHECK(!store.publish({0x00, 0x01, 0x02}, received_at));
  auto snapshot = store.snapshot(received_at);
  CHECK(snapshot.rejected_images == 1);
  CHECK(snapshot.jpeg.empty());

  CHECK(store.publish({0xff, 0xd8, 0x01, 0xff, 0xd9}, received_at));
  snapshot = store.snapshot(received_at + std::chrono::milliseconds(12));
  CHECK(snapshot.version == 1);
  CHECK(snapshot.received_images == 1);
  CHECK(snapshot.rejected_images == 1);
  CHECK(snapshot.age_ms && *snapshot.age_ms == 12.0);
  CHECK(snapshot.last_error.empty());

  store.record_error("service unavailable");
  snapshot = store.snapshot(received_at + std::chrono::milliseconds(20));
  CHECK(snapshot.rejected_images == 2);
  CHECK(snapshot.last_error == "service unavailable");
  const auto json =
      fan_robot_perception_debug_tools::camera_snapshot_json(snapshot);
  CHECK(json.at("has_image").get<bool>());
  CHECK(json.at("version").get<int>() == 1);
}

} // namespace

int main() {
  test_empty_snapshot();
  test_valid_and_invalid_observations();
  test_messagepack_transport();
  test_rejects_malformed_payloads();
  test_history_is_bounded_and_serialized();
  test_camera_image_store();
  if (failures != 0) {
    std::cerr << failures << " test(s) failed\n";
    return EXIT_FAILURE;
  }
  std::cout << "all tests passed\n";
  return EXIT_SUCCESS;
}
