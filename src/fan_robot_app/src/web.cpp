#include "fan_robot_app/web.hpp"

#include <httplib.h>
#include <nlohmann/json.hpp>

#include <atomic>
#include <stdexcept>
#include <thread>

namespace fan_robot_app {
namespace {

constexpr const char *kPage = R"HTML(<!doctype html>
<html lang="zh-CN"><meta charset="utf-8"><title>fan robot</title>
<style>body{font-family:sans-serif;max-width:900px;margin:2rem auto}button{font-size:1.1rem;margin-right:.5rem;padding:.5rem 1rem}pre{background:#f4f4f4;padding:1rem;white-space:pre-wrap}</style>
<h1>Fan Robot</h1><button onclick="setState('active')">激活</button><button onclick="setState('closed')">关闭</button><pre id="state">loading</pre>
<script>async function setState(state){await fetch('/api/state',{method:'POST',headers:{'content-type':'application/json'},body:JSON.stringify({state})}); await refresh()} async function refresh(){const r=await fetch('/api/state',{cache:'no-store'});document.querySelector('#state').textContent=JSON.stringify(await r.json(),null,2)} setInterval(refresh,500);refresh()</script>
</html>)HTML";

} // namespace

struct WebServer::Impl {
  Impl(AppController &controller, std::string host, int port)
      : controller(controller), host(std::move(host)), port(port) {}
  AppController &controller;
  std::string host;
  int port;
  httplib::Server server;
  std::thread thread;
  std::atomic_bool running{};
};

WebServer::WebServer(AppController &controller, std::string host, int port)
    : impl_(std::make_unique<Impl>(controller, std::move(host), port)) {
  impl_->server.Get("/", [](const httplib::Request &, httplib::Response &response) {
    response.set_content(kPage, "text/html; charset=UTF-8");
  });
  impl_->server.Get("/api/state", [this](const httplib::Request &, httplib::Response &response) {
    response.set_header("Cache-Control", "no-store");
    response.set_content(impl_->controller.snapshot(Clock::now()).dump(),
                         "application/json");
  });
  impl_->server.Post("/api/state", [this](const httplib::Request &request,
                                           httplib::Response &response) {
    try {
      const auto body = nlohmann::json::parse(request.body);
      const auto requested = body.at("state").get<std::string>();
      std::string transition_id;
      if (!impl_->controller.request_state(requested, Clock::now(), &transition_id)) {
        response.status = 409;
        response.set_content(R"({"error":"close is still in progress"})",
                             "application/json");
        return;
      }
      const auto snapshot = impl_->controller.snapshot(Clock::now());
      response.status = snapshot.value("phase", "") == requested ? 200 : 202;
      response.set_content(nlohmann::json{{"request_id", transition_id},
                                          {"state", snapshot}}.dump(),
                           "application/json");
    } catch (const std::exception &error) {
      response.status = 400;
      response.set_content(nlohmann::json{{"error", error.what()}}.dump(),
                           "application/json");
    }
  });
}

WebServer::~WebServer() { stop(); }

void WebServer::start() {
  if (impl_->running.exchange(true)) return;
  if (!impl_->server.bind_to_port(impl_->host, impl_->port)) {
    impl_->running.store(false);
    throw std::runtime_error("failed to bind web server to " + impl_->host + ":" +
                             std::to_string(impl_->port));
  }
  impl_->thread = std::thread([this] {
    impl_->server.listen_after_bind();
    impl_->running.store(false);
  });
}

void WebServer::stop() {
  if (!impl_) return;
  const bool was_running = impl_->running.exchange(false);
  if (was_running) impl_->server.stop();
  if (impl_->thread.joinable()) impl_->thread.join();
}

} // namespace fan_robot_app
