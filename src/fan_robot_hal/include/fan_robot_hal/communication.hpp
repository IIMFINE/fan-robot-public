#pragma once

#include <chrono>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <vector>

#include <nlohmann/json.hpp>

namespace fan_robot_hal {

using Json = nlohmann::json;
using Clock = std::chrono::steady_clock;
using Time = Clock::time_point;
using Bytes = std::vector<std::uint8_t>;

std::filesystem::path resolve_config_path(const std::string &package,
                                          std::filesystem::path path = {});
Json load_config(const std::string &package, std::filesystem::path path = {});
double number(const Json &value, double low, double high, const std::string &name);
std::int64_t integer(const Json &value, std::int64_t low, std::int64_t high,
                     const std::string &name);
std::string name(const Json &value);
void validate_key(const std::string &key);
void validate_envelope(const Json &command);
std::string new_stream_id();
std::int64_t timestamp_ns(Time now);
std::chrono::milliseconds watchdog(const Json &control);
double rate_hz(const Json &control);
void pace(Time &next, std::chrono::nanoseconds period);

class MessageCodec {
public:
  explicit MessageCodec(const std::string &schema_name);
  ~MessageCodec();
  MessageCodec(const MessageCodec &) = delete;
  MessageCodec &operator=(const MessageCodec &) = delete;
  Json decode(const Bytes &payload) const;
  Bytes encode(const Json &message) const;
private:
  Bytes canonicalize(const Bytes &payload) const;
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

// Call can_accept before expensive validation, then accept only a complete valid command.
// A timeout never resets a stream's sequence; restarted publishers must use a new ID.
class StreamGuard {
public:
  explicit StreamGuard(std::chrono::milliseconds timeout) : timeout_(timeout) {}
  bool can_accept(const Json &command, Time now) const;
  void accept(const Json &command, Time now);
  bool fresh(Time now) const;
  const std::string &stream() const { return stream_; }
  std::int64_t sequence() const { return sequence_; }
private:
  std::chrono::milliseconds timeout_;
  std::string stream_;
  std::int64_t sequence_{-1};
  std::optional<Time> received_;
  std::set<std::string> retired_;
};

class Transport {
public:
  explicit Transport(const std::string &config_path = {});
  ~Transport();
  Transport(const Transport &) = delete;
  Transport &operator=(const Transport &) = delete;
  void subscribe(const std::string &key, std::function<void(const Bytes &)> callback);
  void publish(const std::string &key, Bytes payload);
  void unsubscribe();
private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

} // namespace fan_robot_hal
