#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <variant>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>

#include "fan_robot_perception/observation.hpp"
#include "fan_robot_perception/publisher.hpp"
#include "zenoh.hxx"

namespace {

constexpr std::string_view kMessagePackEncoding = "application/msgpack";

std::string_view byte_view(const std::vector<std::uint8_t> &payload) {
  return {reinterpret_cast<const char *>(payload.data()), payload.size()};
}

bool set_jpeg_enabled(zenoh::Session &session, const std::string &key,
                      bool enabled) {
  zenoh::Session::GetOptions options;
  options.target = Z_QUERY_TARGET_BEST_MATCHING;
  options.timeout_ms = 1000;
  options.payload = zenoh::Bytes(
      fan_robot_perception::serialize_jpeg_publication_request(enabled));
  options.encoding = zenoh::Encoding(kMessagePackEncoding);
  auto replies =
      session.get(zenoh::KeyExpr(key), "", zenoh::channels::FifoChannel(1),
                  std::move(options));
  auto result = replies.recv();
  if (!std::holds_alternative<zenoh::Reply>(result)) {
    std::cerr << "JPEG publication switch did not return a reply\n";
    return false;
  }
  const auto &reply = std::get<zenoh::Reply>(result);
  if (!reply.is_ok()) {
    std::cerr << "JPEG publication switch returned an error: "
              << reply.get_err().get_payload().as_string() << '\n';
    return false;
  }
  if (reply.get_ok().get_encoding().as_string() != kMessagePackEncoding) {
    std::cerr << "JPEG publication switch reply is not MessagePack\n";
    return false;
  }
  const auto state_payload = reply.get_ok().get_payload().as_vector();
  return fan_robot_perception::deserialize_jpeg_publication_state(
             byte_view(state_payload)) == enabled;
}

template <typename Subscriber>
std::optional<zenoh::Sample> receive_sample(Subscriber &subscriber) {
  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds(2);
  while (std::chrono::steady_clock::now() < deadline) {
    auto result = subscriber.handler().try_recv();
    if (std::holds_alternative<zenoh::Sample>(result)) {
      return std::get<zenoh::Sample>(std::move(result));
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  return std::nullopt;
}

} // namespace

int main() {
  try {
    fan_robot_perception::ZenohConfig config;
    config.key = "fan_robot/test/observation";
    config.image_service_key = "fan_robot/test/camera_image";
    config.mode = "peer";
    config.image_jpeg_quality = 82;

    fan_robot_perception::ObservationPublisher publisher(config);
    auto session = zenoh::Session::open(zenoh::Config::create_default());
    auto subscriber = session.declare_subscriber(
        zenoh::KeyExpr(config.key), zenoh::channels::FifoChannel(4));
    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    fan_robot_perception::TrackedObservation observation;
    observation.sequence = 1;
    observation.object_id = "test-object";

    cv::Mat image(32, 32, CV_8UC3, cv::Scalar(20, 80, 140));
    publisher.update_camera_image(image);
    publisher.publish(observation);
    auto sample = receive_sample(subscriber);
    if (!sample || sample->get_attachment()) {
      std::cerr << "disabled JPEG switch added an attachment\n";
      return EXIT_FAILURE;
    }

    if (!set_jpeg_enabled(session, config.image_service_key, true)) {
      std::cerr << "could not enable JPEG publication\n";
      return EXIT_FAILURE;
    }
    publisher.update_camera_image(image);
    image.setTo(cv::Scalar(240, 230, 220));
    observation.sequence = 2;
    publisher.publish(observation);
    sample = receive_sample(subscriber);
    if (!sample) {
      std::cerr << "enabled JPEG publication was not received\n";
      return EXIT_FAILURE;
    }
    if (sample->get_encoding().as_string() != kMessagePackEncoding) {
      std::cerr << "observation publication is not MessagePack\n";
      return EXIT_FAILURE;
    }
    const auto observation_payload = sample->get_payload().as_vector();
    const auto message = fan_robot_perception::deserialize_observation(
        byte_view(observation_payload));
    if (message.sequence != 2) {
      std::cerr << "observation payload changed when JPEG was enabled\n";
      return EXIT_FAILURE;
    }
    const auto attachment = sample->get_attachment();
    if (!attachment) {
      std::cerr << "enabled JPEG publication has no attachment\n";
      return EXIT_FAILURE;
    }
    const auto jpeg = attachment->get().as_vector();
    const auto decoded = cv::imdecode(jpeg, cv::IMREAD_COLOR);
    if (decoded.empty() || cv::norm(decoded.at<cv::Vec3b>(16, 16),
                                    cv::Vec3b(20, 80, 140)) > 10.0) {
      std::cerr << "JPEG attachment did not retain the camera frame\n";
      return EXIT_FAILURE;
    }

    if (!set_jpeg_enabled(session, config.image_service_key, false)) {
      std::cerr << "could not disable JPEG publication\n";
      return EXIT_FAILURE;
    }
    observation.sequence = 3;
    publisher.publish(observation);
    sample = receive_sample(subscriber);
    if (!sample || sample->get_attachment()) {
      std::cerr << "disabled JPEG switch kept publishing attachments\n";
      return EXIT_FAILURE;
    }

    std::cout << "JPEG publication switch attached " << jpeg.size()
              << " bytes only while enabled\n";
    return EXIT_SUCCESS;
  } catch (const std::exception &error) {
    std::cerr << "JPEG publication switch test failed: " << error.what()
              << '\n';
    return EXIT_FAILURE;
  }
}
