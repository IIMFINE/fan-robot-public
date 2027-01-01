#include "fan_robot_perception/capture_monitor.hpp"

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <mutex>
#include <sstream>
#include <thread>
#include <utility>

#include <httplib.h>
#include <nlohmann/json.hpp>

namespace fan_robot_perception {
namespace {

constexpr const char *kBoundary = "fan_robot_capture_frame";

const char *kPage = R"HTML(<!doctype html>
<html lang="zh-CN">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>相机标定采集</title>
  <style>
    :root { color-scheme: dark; font-family: system-ui, sans-serif; }
    * { box-sizing: border-box; }
    body { margin: 0; background: #0b1220; color: #e5e7eb; }
    .notice { position: fixed; z-index: 3; top: 0; left: 50%; transform: translate(-50%, -120%); padding: .75rem 1.25rem; border-radius: 0 0 .6rem .6rem; background: #15803d; font-weight: 700; transition: transform .18s ease; }
    .notice.show { transform: translate(-50%, 0); }
    main { width: min(1100px, calc(100% - 2rem)); margin: 2rem auto; display: grid; gap: 1rem; }
    .card { padding: 1rem; border: 1px solid #273449; border-radius: .8rem; background: #111b2e; box-shadow: 0 8px 24px #0004; }
    header { display: flex; flex-wrap: wrap; align-items: center; justify-content: space-between; gap: .75rem; }
    h1 { margin: 0; font-size: 1.3rem; }
    .phase { font-weight: 700; color: #93c5fd; }
    .connection { font-size: .9rem; color: #86efac; }
    .connection.offline { color: #fca5a5; }
    .progress-label { display: flex; justify-content: space-between; margin: 1rem 0 .4rem; }
    .track { height: .65rem; overflow: hidden; border-radius: 1rem; background: #273449; }
    .bar { height: 100%; width: 0; background: #22c55e; transition: width .2s ease; }
    .preview { padding: .4rem; border: 3px solid transparent; border-radius: .8rem; background: #050a12; transition: border-color .1s; }
    .preview.flash { border-color: #22c55e; }
    img { display: block; width: 100%; min-height: 240px; max-height: 70vh; object-fit: contain; }
    dl { display: grid; grid-template-columns: max-content 1fr; gap: .55rem 1rem; margin: 0; }
    dt { color: #94a3b8; }
    dd { margin: 0; overflow-wrap: anywhere; }
    .error { color: #fca5a5; }
  </style>
</head>
<body>
  <div id="notice" class="notice"></div>
  <main>
    <section class="card">
      <header><div><h1 id="title">相机标定采集</h1><div id="phase" class="phase">正在连接…</div></div><div id="connection" class="connection offline">状态连接中断</div></header>
      <p id="message">等待采集程序状态</p>
      <div class="progress-label"><span>保存进度</span><strong id="progressText">0 / 0</strong></div>
      <div class="track"><div id="progress" class="bar"></div></div>
    </section>
    <section id="preview" class="preview"><img src="/stream.mjpg" alt="相机实时预览"></section>
    <section class="card"><dl>
      <dt>相机</dt><dd id="camera">—</dd>
      <dt>棋盘</dt><dd id="board">—</dd>
      <dt>输出目录</dt><dd id="output">—</dd>
      <dt>最近保存</dt><dd id="lastSaved">—</dd>
      <dt>剩余时间</dt><dd id="remaining">—</dd>
      <dt>错误</dt><dd id="error" class="error">—</dd>
    </dl></section>
  </main>
  <script>
    const labels = {starting:'正在启动', board_not_found:'未检测到完整棋盘', tag_not_found:'未检测到指定 AprilTag', invalid_pose:'无法计算 AprilTag 位姿', interval_wait:'等待自动保存间隔', shift_too_small:'棋盘姿态变化不足', ready:'正在自动采集', saved:'图片已保存', completed:'采集完成', error:'采集失败'};
    let lastSequence = null;
    let noticeTimer;
    async function update() {
      const connection = document.getElementById('connection');
      try {
        const response = await fetch('/api/status', {cache: 'no-store'});
        if (!response.ok) throw new Error(`HTTP ${response.status}`);
        const state = await response.json();
        connection.textContent = '状态连接正常'; connection.classList.remove('offline');
        document.title = state.title; document.getElementById('title').textContent = state.title;
        document.getElementById('phase').textContent = labels[state.phase] || state.phase;
        document.getElementById('message').textContent = state.message;
        document.getElementById('progressText').textContent = `${state.saved} / ${state.target}`;
        document.getElementById('progress').style.width = `${state.target ? Math.min(100, 100 * state.saved / state.target) : 0}%`;
        document.getElementById('camera').textContent = `${state.device} · ${state.width}×${state.height}`;
        document.getElementById('board').textContent = `${state.board_columns}×${state.board_rows} 内角点`;
        document.getElementById('output').textContent = state.output;
        document.getElementById('lastSaved').textContent = state.last_saved_file || '—';
        document.getElementById('remaining').textContent = `${state.remaining_seconds} 秒`;
        document.getElementById('error').textContent = state.error || '—';
        if (lastSequence === null) lastSequence = state.save_sequence;
        else if (state.save_sequence > lastSequence) {
          lastSequence = state.save_sequence;
          const notice = document.getElementById('notice');
          notice.textContent = `已保存 ${state.last_saved_file}（${state.saved}/${state.target}）`;
          notice.classList.add('show');
          const preview = document.getElementById('preview'); preview.classList.add('flash');
          clearTimeout(noticeTimer); noticeTimer = setTimeout(() => notice.classList.remove('show'), 2000);
          setTimeout(() => preview.classList.remove('flash'), 500);
        }
      } catch (error) {
        connection.textContent = '状态连接中断'; connection.classList.add('offline');
      } finally { setTimeout(update, 200); }
    }
    update();
  </script>
</body>
</html>)HTML";

nlohmann::json status_json(const CaptureMonitorStatus &status) {
  return {{"title", status.title},
          {"phase", status.phase},
          {"message", status.message},
          {"saved", status.saved},
          {"target", status.target},
          {"save_sequence", status.save_sequence},
          {"last_saved_file", status.last_saved_file},
          {"device", status.device},
          {"width", status.width},
          {"height", status.height},
          {"board_columns", status.board_columns},
          {"board_rows", status.board_rows},
          {"output", status.output},
          {"remaining_seconds", status.remaining_seconds},
          {"finished", status.finished},
          {"error", status.error}};
}

} // namespace

class CaptureMonitor::Impl {
public:
  explicit Impl(CaptureMonitorStatus initial_status)
      : status_(std::move(initial_status)) {
    server_.set_read_timeout(5, 0);
    server_.set_write_timeout(5, 0);
    server_.set_payload_max_length(1024);

    server_.Get("/", [](const httplib::Request &, httplib::Response &response) {
      response.set_header("Cache-Control", "no-store");
      response.set_content(kPage, "text/html; charset=utf-8");
    });
    server_.Get("/api/status", [this](const httplib::Request &,
                                      httplib::Response &response) {
      response.set_header("Cache-Control", "no-store");
      response.set_content(status_json(status()).dump(),
                           "application/json; charset=utf-8");
    });
    server_.Get("/stream.mjpg", [this](const httplib::Request &,
                                        httplib::Response &response) {
      response.set_header("Cache-Control", "no-store");
      response.set_chunked_content_provider(
          std::string("multipart/x-mixed-replace; boundary=") + kBoundary,
          [this, version = std::uint64_t{}](std::size_t,
                                            httplib::DataSink &sink) mutable {
            std::vector<unsigned char> jpeg;
            {
              std::unique_lock<std::mutex> lock(mutex_);
              frame_condition_.wait_for(lock, std::chrono::seconds(1), [this, version] {
                return stopping_ || frame_version_ != version;
              });
              if (stopping_) {
                sink.done();
                return true;
              }
              if (frame_version_ == version || jpeg_.empty()) {
                return true;
              }
              jpeg = jpeg_;
              version = frame_version_;
            }
            std::ostringstream header;
            header << "--" << kBoundary << "\r\nContent-Type: image/jpeg\r\n"
                   << "Content-Length: " << jpeg.size() << "\r\n\r\n";
            const std::string prefix = header.str();
            if (!sink.write(prefix.data(), prefix.size()) ||
                !sink.write(reinterpret_cast<const char *>(jpeg.data()), jpeg.size()) ||
                !sink.write("\r\n", 2)) {
              return false;
            }
            return true;
          });
    });
    server_.set_error_handler([](const httplib::Request &request,
                                 httplib::Response &response) {
      response.set_header("Cache-Control", "no-store");
      if (request.method != "GET") {
        response.status = 405;
        response.set_header("Allow", "GET");
        response.set_content("Method Not Allowed\n", "text/plain; charset=utf-8");
      } else if (response.status == 404) {
        response.set_content("Not Found\n", "text/plain; charset=utf-8");
      }
    });
  }

  ~Impl() { stop(); }

  bool start(int port, std::string &error) {
    if (thread_.joinable()) {
      error = "HTTP 服务已经启动";
      return false;
    }
    if (!server_.bind_to_port("0.0.0.0", port)) {
      error = "无法监听 0.0.0.0:" + std::to_string(port);
      return false;
    }
    port_ = port;
    stopping_ = false;
    thread_ = std::thread([this] { server_.listen_after_bind(); });
    return true;
  }

  void stop() {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stopping_ = true;
    }
    frame_condition_.notify_all();
    server_.stop();
    if (thread_.joinable()) {
      thread_.join();
    }
  }

  void publish_status(const CaptureMonitorStatus &status) {
    std::lock_guard<std::mutex> lock(mutex_);
    status_ = status;
  }

  void publish_preview(std::vector<unsigned char> jpeg) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      jpeg_ = std::move(jpeg);
      ++frame_version_;
    }
    frame_condition_.notify_all();
  }

  CaptureMonitorStatus status() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return status_;
  }

  int port() const { return port_; }

private:
  mutable std::mutex mutex_;
  std::condition_variable frame_condition_;
  CaptureMonitorStatus status_;
  std::vector<unsigned char> jpeg_;
  std::uint64_t frame_version_{};
  bool stopping_{};
  int port_{};
  httplib::Server server_;
  std::thread thread_;
};

CaptureMonitor::CaptureMonitor(CaptureMonitorStatus initial_status)
    : impl_(std::make_unique<Impl>(std::move(initial_status))) {}
CaptureMonitor::~CaptureMonitor() = default;
bool CaptureMonitor::start(int port, std::string &error) {
  return impl_->start(port, error);
}
void CaptureMonitor::stop() { impl_->stop(); }
void CaptureMonitor::publish_status(const CaptureMonitorStatus &status) {
  impl_->publish_status(status);
}
void CaptureMonitor::publish_preview(std::vector<unsigned char> jpeg) {
  impl_->publish_preview(std::move(jpeg));
}
CaptureMonitorStatus CaptureMonitor::status() const { return impl_->status(); }
int CaptureMonitor::port() const { return impl_->port(); }

} // namespace fan_robot_perception
