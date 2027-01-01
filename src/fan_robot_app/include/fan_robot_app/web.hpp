#pragma once

#include <memory>

#include "fan_robot_app/controller.hpp"

namespace fan_robot_app {

class WebServer {
public:
  WebServer(AppController &controller, std::string host, int port);
  ~WebServer();
  WebServer(const WebServer &) = delete;
  WebServer &operator=(const WebServer &) = delete;
  void start();
  void stop();

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

} // namespace fan_robot_app
