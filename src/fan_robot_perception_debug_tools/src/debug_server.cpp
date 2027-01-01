#include "fan_robot_perception_debug_tools/debug_server.hpp"

#include <thread>
#include <utility>

#include <httplib.h>

#include "fan_robot_perception_debug_tools/camera_image_store.hpp"
#include "fan_robot_perception_debug_tools/observation_store.hpp"

namespace fan_robot_perception_debug_tools {

class DebugServer::Impl {
public:
  Impl(ObservationStore &store, CameraImageStore &camera_store,
       DebugServerConfig config)
      : store_(store), camera_store_(camera_store), config_(std::move(config)) {
    server_.set_read_timeout(5, 0);
    server_.set_write_timeout(5, 0);
    server_.set_payload_max_length(1024);

    server_.Get("/", [this](const httplib::Request &,
                            httplib::Response &response) {
      response.set_header("Cache-Control", "no-store");
      response.set_content(config_.page, "text/html; charset=utf-8");
    });
    server_.Get("/api/observation",
                [this](const httplib::Request &,
                       httplib::Response &response) {
                  response.set_header("Cache-Control", "no-store");
                  auto body = snapshot_json(store_.snapshot(),
                                            config_.stale_after_ms,
                                            config_.key);
                  body["camera"] =
                      camera_snapshot_json(camera_store_.snapshot());
                  response.set_content(body.dump(),
                      "application/json; charset=utf-8");
                });
    server_.Get("/api/camera.jpg",
                [this](const httplib::Request &,
                       httplib::Response &response) {
                  response.set_header("Cache-Control", "no-store");
                  const auto image = camera_store_.snapshot();
                  if (image.jpeg.empty()) {
                    response.status = 503;
                    response.set_content("Camera image unavailable\n",
                                         "text/plain; charset=utf-8");
                    return;
                  }
                  response.set_header("X-Frame-Version",
                                      std::to_string(image.version));
                  if (image.age_ms) {
                    response.set_header("X-Frame-Age-Ms",
                                        std::to_string(*image.age_ms));
                  }
                  response.set_content(
                      reinterpret_cast<const char *>(image.jpeg.data()),
                      image.jpeg.size(), "image/jpeg");
                });
    server_.Get("/api/health", [](const httplib::Request &,
                                  httplib::Response &response) {
      response.set_header("Cache-Control", "no-store");
      response.set_content("{\"status\":\"ok\"}",
                           "application/json; charset=utf-8");
    });
    server_.set_error_handler([](const httplib::Request &request,
                                 httplib::Response &response) {
      response.set_header("Cache-Control", "no-store");
      if (request.method != "GET") {
        response.status = 405;
        response.set_header("Allow", "GET");
        response.set_content("Method Not Allowed\n",
                             "text/plain; charset=utf-8");
      } else if (response.status == 404) {
        response.set_content("Not Found\n", "text/plain; charset=utf-8");
      }
    });
  }

  ~Impl() { stop(); }

  bool start(std::string &error) {
    if (thread_.joinable()) {
      error = "HTTP server is already running";
      return false;
    }
    if (!server_.bind_to_port(config_.host, config_.port)) {
      error = "cannot listen on " + config_.host + ":" +
              std::to_string(config_.port);
      return false;
    }
    thread_ = std::thread([this] { server_.listen_after_bind(); });
    return true;
  }

  void stop() {
    server_.stop();
    if (thread_.joinable()) {
      thread_.join();
    }
  }

private:
  ObservationStore &store_;
  CameraImageStore &camera_store_;
  DebugServerConfig config_;
  httplib::Server server_;
  std::thread thread_;
};

DebugServer::DebugServer(ObservationStore &store,
                         CameraImageStore &camera_store,
                         DebugServerConfig config)
    : impl_(std::make_unique<Impl>(store, camera_store, std::move(config))) {}
DebugServer::~DebugServer() = default;
bool DebugServer::start(std::string &error) { return impl_->start(error); }
void DebugServer::stop() { impl_->stop(); }

} // namespace fan_robot_perception_debug_tools
