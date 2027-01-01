#include "fan_robot_perception/publisher.hpp"

#include <algorithm>
#include <atomic>
#include <cstdint>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <nlohmann/json.hpp>
#include <opencv2/imgcodecs.hpp>

#include "fan_robot_perception/observation.hpp"
#include "zenoh.hxx"

namespace fan_robot_perception {

namespace {

constexpr std::string_view kMessagePackEncoding = "application/msgpack";

zenoh::Config make_zenoh_config(const ZenohConfig &config) {
  auto result = config.config_path.empty()
                    ? zenoh::Config::create_default()
                    : zenoh::Config::from_file(config.config_path);
  result.insert_json5(Z_CONFIG_MODE_KEY, nlohmann::json(config.mode).dump());
  if (!config.connect.empty()) {
    result.insert_json5(Z_CONFIG_CONNECT_KEY,
                        nlohmann::json::array({config.connect}).dump());
  }
  if (!config.listen.empty()) {
    result.insert_json5(Z_CONFIG_LISTEN_KEY,
                        nlohmann::json::array({config.listen}).dump());
  }
  return result;
}

std::string_view byte_view(const std::vector<std::uint8_t> &payload) {
  return {reinterpret_cast<const char *>(payload.data()), payload.size()};
}

} // namespace

struct ObservationPublisher::Impl {
  explicit Impl(const ZenohConfig &config)
      : session(zenoh::Session::open(make_zenoh_config(config))),
        key(config.key), control_key(config.control_key), state_key(config.state_key),
        image_service_key(config.image_service_key),
        image_jpeg_quality(config.image_jpeg_quality), control_timeout(config.control_timeout),
        stream_id("perception-" + std::to_string(reinterpret_cast<std::uintptr_t>(this))) {
    control_subscriber.emplace(session.declare_subscriber(
        zenoh::KeyExpr(control_key),
        [this](const zenoh::Sample &sample) { receive_control(sample); },
        zenoh::closures::none));
    zenoh::Session::QueryableOptions options;
    options.complete = true;
    image_queryable.emplace(session.declare_queryable(
        zenoh::KeyExpr(image_service_key),
        [this](zenoh::Query &query) { control_jpeg_publication(query); },
        zenoh::closures::none, std::move(options)));
  }

  void receive_control(const zenoh::Sample &sample) {
    try {
      const auto message = deserialize_perception_control(
          byte_view(sample.get_payload().as_vector()));
      std::lock_guard<std::mutex> lock(control_mutex);
      if (message.stream_id == accepted_stream_id && message.sequence <= accepted_sequence)
        return;
      if (!accepted_stream_id.empty() && message.stream_id != accepted_stream_id)
        retired_stream_ids.push_back(accepted_stream_id);
      if (std::find(retired_stream_ids.begin(), retired_stream_ids.end(), message.stream_id) !=
          retired_stream_ids.end()) return;
      accepted_stream_id = message.stream_id;
      accepted_sequence = message.sequence;
      accepted_transition_id = message.transition_id;
      last_control_ns.store(std::chrono::duration_cast<std::chrono::nanoseconds>(
          SteadyClock::now().time_since_epoch()).count(), std::memory_order_release);
      detection_enabled_flag.store(message.enabled, std::memory_order_release);
      if (!message.enabled) {
        std::lock_guard<std::mutex> image_lock(image_mutex);
        latest_image.release();
      }
    } catch (const std::exception &) {
      // Malformed controls are ignored; the timeout path will turn detection off.
    }
  }

  void control_jpeg_publication(zenoh::Query &query) {
    try {
      const auto request = query.get_payload();
      if (!request) {
        throw std::invalid_argument(
            "camera switch requires a JpegPublicationRequest payload");
      }
      const auto request_payload = request->get().as_vector();
      const bool enabled =
          deserialize_jpeg_publication_request(byte_view(request_payload));
      jpeg_enabled.store(enabled, std::memory_order_release);
      if (!enabled) {
        std::lock_guard<std::mutex> lock(image_mutex);
        latest_image.release();
      }
      zenoh::Query::ReplyOptions options;
      options.encoding = zenoh::Encoding(kMessagePackEncoding);
      query.reply(zenoh::KeyExpr(image_service_key),
                  zenoh::Bytes(serialize_jpeg_publication_state(enabled)),
                  std::move(options));
    } catch (const std::exception &error) {
      try {
        query.reply_err(zenoh::Bytes(error.what()));
      } catch (const std::exception &) {
      }
    }
  }

  void update_camera_image(const cv::Mat &image) {
    if (!jpeg_enabled.load(std::memory_order_acquire)) {
      return;
    }
    auto copy = image.clone();
    std::lock_guard<std::mutex> lock(image_mutex);
    if (jpeg_enabled.load(std::memory_order_relaxed)) {
      latest_image = std::move(copy);
    }
  }

  void publish(const TrackedObservation &observation) {
    zenoh::Session::PutOptions options;
    options.encoding = zenoh::Encoding(kMessagePackEncoding);
    cv::Mat image;
    if (jpeg_enabled.load(std::memory_order_acquire)) {
      std::lock_guard<std::mutex> lock(image_mutex);
      image = latest_image;
    }
    if (!image.empty()) {
      try {
        std::vector<unsigned char> jpeg;
        if (cv::imencode(".jpg", image, jpeg,
                         {cv::IMWRITE_JPEG_QUALITY, image_jpeg_quality})) {
          options.attachment = zenoh::Bytes(std::move(jpeg));
        }
      } catch (const cv::Exception &) {
      }
    }
    session.put(zenoh::KeyExpr(key),
                zenoh::Bytes(serialize_observation(observation)),
                std::move(options));
  }

  bool detection_enabled() const noexcept {
    const auto now = std::chrono::duration_cast<std::chrono::nanoseconds>(
        SteadyClock::now().time_since_epoch()).count();
    const auto last = last_control_ns.load(std::memory_order_acquire);
    if (last == 0 || now < last || now - last >=
        std::chrono::duration_cast<std::chrono::nanoseconds>(control_timeout).count()) {
      detection_enabled_flag.store(false, std::memory_order_release);
      return false;
    }
    return detection_enabled_flag.load(std::memory_order_acquire);
  }

  void publish_state(bool camera_ready, std::string fault) {
    PerceptionStateMessage state;
    state.stream_id = stream_id;
    state.sequence = state_sequence++;
    state.source_time_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
        SteadyClock::now().time_since_epoch()).count();
    {
      std::lock_guard<std::mutex> lock(control_mutex);
      state.accepted_stream_id = accepted_stream_id;
      state.accepted_sequence = accepted_sequence;
      state.transition_id = accepted_transition_id;
    }
    state.detection_enabled = detection_enabled();
    state.camera_ready = camera_ready;
    state.fault = std::move(fault);
    zenoh::Session::PutOptions options;
    options.encoding = zenoh::Encoding(kMessagePackEncoding);
    session.put(zenoh::KeyExpr(state_key), zenoh::Bytes(serialize_perception_state(state)),
                std::move(options));
  }

  zenoh::Session session;
  std::string key;
  std::string control_key;
  std::string state_key;
  std::string image_service_key;
  int image_jpeg_quality;
  std::chrono::milliseconds control_timeout;
  std::string stream_id;
  mutable std::atomic_bool detection_enabled_flag{};
  std::atomic<std::int64_t> last_control_ns{};
  std::mutex control_mutex;
  std::string accepted_stream_id;
  std::int64_t accepted_sequence{-1};
  std::string accepted_transition_id;
  std::vector<std::string> retired_stream_ids;
  std::int64_t state_sequence{};
  std::atomic_bool jpeg_enabled{};
  std::mutex image_mutex;
  cv::Mat latest_image;
  std::optional<zenoh::Subscriber<void>> control_subscriber;
  std::optional<zenoh::Queryable<void>> image_queryable;
};

ObservationPublisher::ObservationPublisher(const ZenohConfig &config)
    : impl_(std::make_unique<Impl>(config)) {}

ObservationPublisher::~ObservationPublisher() = default;
ObservationPublisher::ObservationPublisher(ObservationPublisher &&) noexcept =
    default;
ObservationPublisher &
ObservationPublisher::operator=(ObservationPublisher &&) noexcept = default;

void ObservationPublisher::publish(const TrackedObservation &observation) {
  impl_->publish(observation);
}

void ObservationPublisher::update_camera_image(const cv::Mat &image) {
  impl_->update_camera_image(image);
}

bool ObservationPublisher::detection_enabled() const noexcept {
  return impl_->detection_enabled();
}

void ObservationPublisher::publish_state(bool camera_ready, std::string fault) {
  impl_->publish_state(camera_ready, std::move(fault));
}

} // namespace fan_robot_perception
