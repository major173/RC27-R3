"""网页与 ROS 共用一份状态。HTTP 只监听本机，只读，永远接触不到 UDP 发送对象。"""
from __future__ import annotations

from dataclasses import asdict
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from threading import Thread
import time

from r3_link import Command, Telemetry

from . import workbench


def telemetry_data(t: Telemetry) -> dict:
    data = asdict(t)
    del data["received"]
    for key in ("mode", "phase", "result", "fault"):
        data[key] = getattr(t, key).name
    return data


class State:
    def __init__(self, source: str, replay: list | None = None):
        self.source = source
        self.replay = replay
        self._sample = (None, "MONITOR", "", None)

    def update(self, t: Telemetry | None, stage="MONITOR", reason="", command: Command | None = None):
        prev = self._sample[0]
        if t is None or (prev and t.uptime_ms == prev.uptime_ms and t.session == prev.session):
            t = prev  # 相同控制快照即使由网口重复发，也不更新接收时间。
        self._sample = (t, stage, reason, command)

    def snapshot(self, now: float) -> dict:
        if self.source == "replay" and self.replay:
            return dict(self.replay[0], source="replay", fresh=True, age_ms=0)
        t, stage, reason, command = self._sample
        return {
            "source": self.source,
            "fresh": t is not None and t.fresh(now),
            "age_ms": max(0, int((now - t.received) * 1000)) if t else None,
            "stage": stage,
            "reason": reason,
            "command": asdict(command) if command else None,
            "telemetry": telemetry_data(t) if t else None,
        }


def serve(state: State, port: int, model: dict | None = None) -> ThreadingHTTPServer:
    # 仅页面使用录制文件。实车状态和 /api/state 始终取自当前会话。
    frames = state.replay if state.source == "replay" else workbench.load_recording()
    html = workbench.page(model or workbench.load_model(), frames or [], source=state.source)
    files = {
        "/": ("text/html", html.encode()),
        "/style.css": ("text/css", workbench.styles().encode()),
        "/app.js": ("text/javascript", workbench.scripts().encode()),
    }
    if state.source == "replay" and frames:
        files["/api/replay"] = ("application/json", json.dumps(frames, ensure_ascii=False, allow_nan=False).encode())

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            path = self.path.partition("?")[0]
            content_type = "application/json"
            if path == "/api/state":
                body = json.dumps(state.snapshot(time.monotonic()), ensure_ascii=False, allow_nan=False).encode()
            elif path in files:
                content_type, body = files[path]
            else:
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header("Content-Type", content_type + "; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.send_header("Content-Security-Policy", "default-src 'self'; img-src 'self' data:; frame-ancestors 'none'")
            self.end_headers()
            try:
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def log_message(self, *args):
            pass  # 不把网页轮询刷到操作终端。

    server = ThreadingHTTPServer(("127.0.0.1", port), Handler)
    Thread(target=server.serve_forever, daemon=True).start()
    return server
