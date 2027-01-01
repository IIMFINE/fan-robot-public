"""实时 eval 可视化服务。

使用 tornado 提供一个轻量 Web 服务：
- ``/``        返回静态 HTML 页面，浏览器打开后显示三视图（iso/top/side）。
- ``/ws``      WebSocket 端点，按帧推送小球状态、目标、风扇推力等数据。
- ``/scene``   返回静态场景信息（风扇位置、工作区边界等），便于前端绘制底图。

服务被设计为"边跑边推"：eval 主循环每仿真出一帧就调用 :meth:`LiveEvalServer.publish`，
消息会立即扇出到所有连接的浏览器；新连接自动收到最近一次完整帧，避免空白。
"""

from __future__ import annotations

import asyncio
import json
import logging
import threading
import time
from importlib import resources
from pathlib import Path
from typing import Any

import tornado.ioloop
import tornado.web
import tornado.websocket

LOGGER = logging.getLogger(__name__)


class _IndexHandler(tornado.web.RequestHandler):
    def initialize(self, html_bytes: bytes) -> None:
        self._html_bytes = html_bytes

    def get(self) -> None:
        self.set_header("Content-Type", "text/html; charset=utf-8")
        self.set_header("Cache-Control", "no-store")
        self.write(self._html_bytes)


class _SceneHandler(tornado.web.RequestHandler):
    def initialize(self, server: "LiveEvalServer") -> None:
        self._server = server

    def get(self) -> None:
        self.set_header("Content-Type", "application/json")
        self.set_header("Cache-Control", "no-store")
        self.write(json.dumps(self._server.scene))


class _StreamHandler(tornado.websocket.WebSocketHandler):
    def initialize(self, server: "LiveEvalServer") -> None:
        self._server = server

    def check_origin(self, origin: str) -> bool:  # noqa: D401 - tornado API
        return True

    def open(self) -> None:  # noqa: D401 - tornado API
        self._server.register_client(self)
        # 先发上一帧，让画布立刻有内容；再补发最近一次控制事件（paused / episode_end）
        snapshot = self._server.last_frame
        event = self._server.last_event
        for payload in (snapshot, event):
            if payload is None:
                continue
            try:
                self.write_message(payload)
            except tornado.websocket.WebSocketClosedError:
                return

    def on_message(self, message: str | bytes) -> None:  # noqa: D401 - tornado API
        """前端 -> 后端：目前仅支持 ``set_target``，由仿真主循环按需消费。"""
        try:
            payload = json.loads(message)
        except (TypeError, ValueError):
            return
        if not isinstance(payload, dict):
            return
        if payload.get("type") == "set_target":
            target = payload.get("target")
            if isinstance(target, (list, tuple)) and len(target) == 3:
                try:
                    coords = (float(target[0]), float(target[1]), float(target[2]))
                except (TypeError, ValueError):
                    return
                self._server.set_user_target(coords)
        elif payload.get("type") == "clear_target":
            self._server.set_user_target(None)
        elif payload.get("type") == "reset":
            self._server.trigger_reset()

    def on_close(self) -> None:  # noqa: D401 - tornado API
        self._server.unregister_client(self)


def _load_index_html() -> bytes:
    """读取打包随源码安装的 HTML 模板。"""
    package = "fan_robot_rl_eval.visualization.templates"
    try:
        return resources.files(package).joinpath("live_eval.html").read_bytes()
    except (FileNotFoundError, ModuleNotFoundError):
        # 开发期源码尚未安装包数据时的兜底：直接读取相对文件
        fallback = Path(__file__).with_name("templates") / "live_eval.html"
        return fallback.read_bytes()


class LiveEvalServer:
    """在后台线程中跑 tornado IOLoop，并暴露线程安全的 publish 接口。"""

    def __init__(
        self,
        host: str = "0.0.0.0",
        port: int = 8989,
        scene: dict[str, Any] | None = None,
    ) -> None:
        self._host = host
        self._port = port
        self.scene: dict[str, Any] = scene or {}
        self._clients: set[_StreamHandler] = set()
        self._last_frame: str | None = None
        # 与 last_frame 分开缓存最近一次的 episode_end / paused 等控制消息，
        # 新客户端连接时两者都会下发，避免 paused 把 frame 覆盖掉，造成"画布空白"。
        self._last_event: str | None = None
        self._lock = threading.Lock()
        # 前端通过 WebSocket 设置的"用户目标"，仿真主循环每步读取一次；
        # None 表示用户没指定，沿用 reset_env 自身采样到的 target。
        self._user_target: tuple[float, float, float] | None = None
        # episode 失败后，仿真线程在 wait_for_reset 上阻塞，等前端发 reset 信号
        self._reset_event = threading.Event()
        # 标记服务即将关停，让 wait_for_reset 也能立刻退出
        self._shutdown_event = threading.Event()
        self._loop: asyncio.AbstractEventLoop | None = None
        self._thread: threading.Thread | None = None
        self._ready = threading.Event()
        self._stopped = threading.Event()

    # ---------------- 线程内：tornado runtime ----------------
    def _run(self) -> None:
        self._loop = asyncio.new_event_loop()
        asyncio.set_event_loop(self._loop)

        html_bytes = _load_index_html()
        app = tornado.web.Application(
            [
                (r"/", _IndexHandler, {"html_bytes": html_bytes}),
                (r"/scene", _SceneHandler, {"server": self}),
                (r"/ws", _StreamHandler, {"server": self}),
            ]
        )
        app.listen(self._port, address=self._host)
        LOGGER.info("Live eval server listening on http://%s:%d", self._host, self._port)
        self._ready.set()
        try:
            self._loop.run_forever()
        finally:
            self._loop.close()
            self._stopped.set()

    def start(self) -> None:
        if self._thread is not None:
            return
        self._thread = threading.Thread(target=self._run, name="live-eval-tornado", daemon=True)
        self._thread.start()
        self._ready.wait(timeout=5.0)

    def stop(self) -> None:
        if self._loop is None:
            return
        loop = self._loop

        def _shutdown() -> None:
            for client in list(self._clients):
                try:
                    client.close()
                except Exception:
                    pass
            loop.stop()

        # 让阻塞在 wait_for_reset 的仿真线程也能退出
        self._shutdown_event.set()
        self._reset_event.set()
        loop.call_soon_threadsafe(_shutdown)
        self._stopped.wait(timeout=3.0)

    # ---------------- 客户端管理（IOLoop 内） ----------------
    def register_client(self, client: _StreamHandler) -> None:
        self._clients.add(client)

    def unregister_client(self, client: _StreamHandler) -> None:
        self._clients.discard(client)

    @property
    def last_frame(self) -> str | None:
        with self._lock:
            return self._last_frame

    @property
    def last_event(self) -> str | None:
        with self._lock:
            return self._last_event

    @property
    def client_count(self) -> int:
        return len(self._clients)

    # ---------------- 用户目标（前端 -> 仿真主循环） ----------------
    def set_user_target(self, target: tuple[float, float, float] | None) -> None:
        """记录前端最新目标；传 ``None`` 表示让仿真回到自动采样模式。"""
        with self._lock:
            self._user_target = target

    def get_user_target(self) -> tuple[float, float, float] | None:
        with self._lock:
            return self._user_target

    # ---------------- Reset 信号（前端 -> 仿真主循环） ----------------
    def wait_for_reset(self) -> bool:
        """阻塞调用线程直到前端按 Reset 或服务被关停。

        返回 ``True`` 表示收到 reset 信号，``False`` 表示服务正在退出。
        """
        while not self._shutdown_event.is_set():
            if self._reset_event.wait(timeout=0.2):
                self._reset_event.clear()
                return True
        return False

    def trigger_reset(self) -> None:
        self._reset_event.set()

    # ---------------- 主线程 -> tornado：消息发布 ----------------
    def publish(self, payload: dict[str, Any]) -> None:
        """供 eval 主线程调用：把一帧数据广播给所有客户端。"""
        message = json.dumps(payload, separators=(",", ":"))
        # frame 帧持续高频更新，单独缓存最新一帧给新连接做"打底"；
        # episode_end / paused / meta 等是低频控制事件，独立缓存避免被 frame 冲掉。
        kind = payload.get("type", "frame")
        with self._lock:
            if kind == "frame":
                self._last_frame = message
            else:
                self._last_event = message
        if self._loop is None:
            return
        self._loop.call_soon_threadsafe(self._broadcast, message)

    def _broadcast(self, message: str) -> None:
        dead: list[_StreamHandler] = []
        for client in self._clients:
            try:
                client.write_message(message)
            except tornado.websocket.WebSocketClosedError:
                dead.append(client)
            except Exception:  # pragma: no cover - 防御性兜底
                LOGGER.exception("failed to deliver frame to client")
                dead.append(client)
        for client in dead:
            self._clients.discard(client)

    def wait_for_clients(self, *, timeout: float | None = None) -> bool:
        """阻塞主线程直到至少一个浏览器接入，便于本地调试时对齐起点。"""
        deadline = None if timeout is None else time.monotonic() + timeout
        while True:
            if self._clients:
                return True
            if deadline is not None and time.monotonic() > deadline:
                return False
            if self._stopped.wait(timeout=0.1):
                return False
