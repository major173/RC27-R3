"""网页与 ROS 共用一份状态。HTTP 只监听本机，只读，永远接触不到 UDP 发送对象。"""
from __future__ import annotations

from dataclasses import asdict
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
from threading import Thread
import time

from r3_link import Command, Telemetry

WEB = Path(__file__).with_name("web")
FILES = {
    "/": ("index.html", "text/html"),
    "/style.css": ("style.css", "text/css"),
    "/app.js": ("app.js", "text/javascript"),
}


def telemetry_data(t: Telemetry) -> dict:
    data = asdict(t)
    del data["received"]
    for key in ("mode", "phase", "result", "fault"):
        data[key] = getattr(t, key).name
    return data


def replay_page(frames: list) -> str:
    """把回放数据和网页装到一个文件里，离开开发电脑也能看。"""
    page = (WEB / "index.html").read_text(encoding="utf-8")
    css = (WEB / "style.css").read_text(encoding="utf-8")
    js = (WEB / "app.js").read_text(encoding="utf-8")
    data = json.dumps(frames, ensure_ascii=False, allow_nan=False).replace("<", r"\u003c")
    page = page.replace('<link rel="stylesheet" href="/style.css">', f"<style>{css}</style>")
    page = page.replace('<script src="/app.js" defer></script>', "")
    inline = f'<script type="application/json" id="frames">{data}</script><script>{js}</script>'
    return page.replace("</body>", inline + "</body>")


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
        if self.replay:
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


def serve(state: State, port: int) -> ThreadingHTTPServer:
    replay = json.dumps(state.replay, ensure_ascii=False, allow_nan=False).encode() if state.replay else None

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            path = self.path.partition("?")[0]
            content_type = "application/json"
            if path == "/api/state":
                body = json.dumps(state.snapshot(time.monotonic()), ensure_ascii=False, allow_nan=False).encode()
            elif path == "/api/replay" and replay is not None:
                body = replay
            elif path in FILES:
                name, content_type = FILES[path]
                body = (WEB / name).read_bytes()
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
