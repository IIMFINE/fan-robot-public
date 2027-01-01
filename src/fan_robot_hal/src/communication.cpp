#include "fan_robot_hal/communication.hpp"
#include <toml++/toml.h>

#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <random>
#include <sstream>
#include <stdexcept>
#include <thread>
#include <zenoh.hxx>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <fan_robot_idl/interpreter.h>

namespace fan_robot_hal {
namespace {
using Schema = std::unique_ptr<fan_robot_idl_schema_t, decltype(&fan_robot_idl_schema_free)>;
using Message = std::unique_ptr<fan_robot_idl_message_t, decltype(&fan_robot_idl_message_free)>;
using Buffer = std::unique_ptr<fan_robot_idl_bytes_t, decltype(&fan_robot_idl_bytes_free)>;
using Error = std::unique_ptr<fan_robot_idl_error_t, decltype(&fan_robot_idl_error_free)>;

void check(fan_robot_idl_status status, fan_robot_idl_error_t *error) {
  Error owned(error, fan_robot_idl_error_free);
  if (status == FAN_ROBOT_IDL_STATUS_SUCCESS) return;
  const auto view = fan_robot_idl_error_message(error);
  throw std::invalid_argument(error ? std::string(
      reinterpret_cast<const char *>(view.data), view.len) : "IDL operation failed");
}
}

std::filesystem::path resolve_config_path(const std::string &package,
                                          std::filesystem::path path) {
  if (path.empty()) {
    path = std::filesystem::path(ament_index_cpp::get_package_share_directory(package)) /
           "config/default.toml";
  }
  return std::filesystem::absolute(path).lexically_normal();
}

Json load_config(const std::string &package, std::filesystem::path path) {
  path = resolve_config_path(package, std::move(path));
  std::ostringstream contents;
  contents << toml::json_formatter{toml::parse_file(path.string())};
  return Json::parse(contents.str());
}

double number(const Json &value, double low, double high, const std::string &label) {
  if (!value.is_number()) throw std::invalid_argument(label + " must be numeric");
  const double result = value.get<double>();
  if (!std::isfinite(result) || result < low || result > high)
    throw std::invalid_argument(label + " is outside its finite range");
  return result;
}

std::int64_t integer(const Json &value, std::int64_t low, std::int64_t high,
                     const std::string &label) {
  if (!value.is_number_integer() ||
      (value.is_number_unsigned() && value.get<std::uint64_t>() >
       static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max())))
    throw std::invalid_argument(label + " must be an int64");
  const auto result = value.get<std::int64_t>();
  if (result < low || result > high) throw std::invalid_argument(label + " is out of range");
  return result;
}

std::string name(const Json &value) {
  const auto result = value.get<std::string>();
  if (result.empty() || result.size() > 128)
    throw std::invalid_argument("name must contain 1..128 characters");
  return result;
}

void validate_envelope(const Json &command) {
  name(command.at("stream_id"));
  integer(command.at("sequence"), 0, INT64_MAX, "sequence");
  integer(command.at("source_time_ns"), 0, INT64_MAX, "source_time_ns");
  if (!command.at("enabled").is_boolean()) throw std::invalid_argument("enabled must be boolean");
}

std::string new_stream_id() {
  std::random_device random;
  std::ostringstream stream;
  stream << std::hex << std::setfill('0');
  for (int i = 0; i < 4; ++i) stream << std::setw(8) << random();
  return stream.str();
}

std::int64_t timestamp_ns(Time now) {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(now.time_since_epoch()).count();
}

std::chrono::milliseconds watchdog(const Json &control) {
  return std::chrono::milliseconds(integer(control.at("watchdog_ms"), 1, 99, "watchdog_ms"));
}

double rate_hz(const Json &control) {
  const double rate = number(control.at("rate_hz"), 1, 1000, "rate_hz");
  if (1000.0 / rate >= watchdog(control).count())
    throw std::invalid_argument("control period must be shorter than watchdog_ms");
  return rate;
}

void pace(Time &next, std::chrono::nanoseconds period) {
  next += period;
  const auto now = Clock::now();
  if (next <= now) next = now + period;
  std::this_thread::sleep_until(next);
}

struct MessageCodec::Impl {
  Schema schema{nullptr, fan_robot_idl_schema_free};
};

MessageCodec::MessageCodec(const std::string &schema_name) : impl_(std::make_unique<Impl>()) {
  const auto path = (std::filesystem::path(
      ament_index_cpp::get_package_share_directory("fan_robot_msg")) /
      "msg" / (schema_name + ".idl")).string();
  fan_robot_idl_schema_t *schema = nullptr;
  fan_robot_idl_error_t *error = nullptr;
  const auto status = fan_robot_idl_parse_file(
      reinterpret_cast<const std::uint8_t *>(path.data()), path.size(), &schema, &error);
  check(status, error);
  impl_->schema.reset(schema);
}

MessageCodec::~MessageCodec() = default;

Bytes MessageCodec::canonicalize(const Bytes &payload) const {
  if (payload.size() > 65536) throw std::invalid_argument("command exceeds 64 KiB");
  fan_robot_idl_message_t *decoded = nullptr;
  fan_robot_idl_error_t *error = nullptr;
  auto status = fan_robot_idl_message_decode_msgpack(
      impl_->schema.get(), payload.data(), payload.size(), &decoded, &error);
  check(status, error);
  Message message(decoded, fan_robot_idl_message_free);
  fan_robot_idl_bytes_t *encoded = nullptr;
  error = nullptr;
  status = fan_robot_idl_message_encode_msgpack(message.get(), &encoded, &error);
  check(status, error);
  Buffer buffer(encoded, fan_robot_idl_bytes_free);
  const auto view = fan_robot_idl_bytes_view(buffer.get());
  return Bytes(view.data, view.data + view.len);
}

Json MessageCodec::decode(const Bytes &payload) const {
  return Json::from_msgpack(canonicalize(payload));
}

Bytes MessageCodec::encode(const Json &message) const {
  // JSON is an in-process value container. The final wire bytes are encoded by IDL.
  return canonicalize(Json::to_msgpack(message));
}

bool StreamGuard::fresh(Time now) const {
  return received_ && now >= *received_ && now - *received_ < timeout_;
}

bool StreamGuard::can_accept(const Json &command, Time now) const {
  validate_envelope(command);
  const auto id = command.at("stream_id").get<std::string>();
  const auto sequence = command.at("sequence").get<std::int64_t>();
  if (retired_.count(id)) return false;
  if (id == stream_) return sequence > sequence_;
  return !fresh(now);
}

void StreamGuard::accept(const Json &command, Time now) {
  const auto id = command.at("stream_id").get<std::string>();
  if (!stream_.empty() && id != stream_) retired_.insert(stream_);
  stream_ = id;
  sequence_ = command.at("sequence").get<std::int64_t>();
  received_ = now;
}

namespace {
zenoh::Config configuration(const std::string &path) {
  if (!path.empty()) return zenoh::Config::from_file(path);
  auto config = zenoh::Config::create_default();
  config.insert_json5(Z_CONFIG_MODE_KEY, "\"peer\"");
  return config;
}
}

struct Transport::Impl {
  explicit Impl(const std::string &path)
      : session(zenoh::Session::open(configuration(path))) {}
  zenoh::Session session;
  std::optional<zenoh::Subscriber<void>> subscriber;
};

Transport::Transport(const std::string &path) : impl_(std::make_unique<Impl>(path)) {}
Transport::~Transport() = default;

void validate_key(const std::string &key) {
  if (key.empty() || key.find('*') != std::string::npos)
    throw std::invalid_argument("control keys must be concrete nonempty key expressions");
  (void)zenoh::KeyExpr(key);
}

void Transport::subscribe(const std::string &key, std::function<void(const Bytes &)> callback) {
  if (impl_->subscriber) throw std::logic_error("subscriber already declared");
  impl_->subscriber.emplace(impl_->session.declare_subscriber(
      zenoh::KeyExpr(key), [callback = std::move(callback)](const zenoh::Sample &sample) {
        callback(sample.get_payload().as_vector());
      }, zenoh::closures::none));
}

void Transport::publish(const std::string &key, Bytes payload) {
  zenoh::Session::PutOptions options;
  options.encoding = zenoh::Encoding("application/msgpack");
  options.congestion_control = Z_CONGESTION_CONTROL_DROP;
  impl_->session.put(zenoh::KeyExpr(key), zenoh::Bytes(std::move(payload)), std::move(options));
}

void Transport::unsubscribe() { impl_->subscriber.reset(); }

} // namespace fan_robot_hal
