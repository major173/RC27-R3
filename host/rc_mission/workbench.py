"""R3 工作台。离线包和本机服务共用一份页面和脚本。"""
from __future__ import annotations

import json
from pathlib import Path
import re
from tempfile import TemporaryDirectory

from .court import validate
from .court_obj import write_obj
from .court_view import scene_data

MODULE = Path(__file__).parent
WEB = MODULE / "web"
ASSETS = MODULE.parent / "court"
BUILD = ASSETS.parents[1] / "build"
REPLAY = BUILD / "tests/mission.json"
SHOT_COLUMNS = ["方位_deg", "车心X_m", "车心Y_m", "车头_deg", "出手X_m", "出手Y_m",
                "出手距筐_m", "篮高_mm", "离线余量_m", "出手高度_m", "仰角_deg", "标定表_rpm",
                "目标_rpm", "A实测_rpm", "B实测_rpm", "球速_m_s", "长短_cm", "左右_cm", "进球", "备注"]


def load_model(path: Path = ASSETS / "model.json") -> dict:
    cfg = json.loads(path.read_text(encoding="utf-8-sig"))
    try:
        validate(cfg)
    except (TypeError, KeyError, OverflowError) as exc:
        raise ValueError(f"请检查模型参数。{exc}") from exc
    return cfg


def load_recording(path: Path = REPLAY) -> list:
    """回放只用于显示。刚拉取仓库或没有完整录制时仍能进入场地和监视页。"""
    if not path.is_file():
        return []
    try:
        frames = json.loads(path.read_text(encoding="utf-8-sig"))
        if isinstance(frames, list) and all(isinstance(frame, dict) for frame in frames):
            json.dumps(frames, allow_nan=False)
            return frames
    except (OSError, ValueError):
        pass
    return []


def _text(path: Path) -> str:
    return path.read_text(encoding="utf-8")


def styles() -> str:
    return "\n".join(_text(path) for path in (
        ASSETS / "style.css", ASSETS / "viewer.css", WEB / "telemetry.css", WEB / "workbench.css"))


def scripts() -> str:
    return "\n;\n".join(_text(path) for path in (
        ASSETS / "geometry.js", ASSETS / "viewer.js", ASSETS / "app.js",
        WEB / "telemetry.js", WEB / "workbench.js"))


def _data(name: str, data) -> str:
    payload = json.dumps(data, ensure_ascii=False, allow_nan=False).replace("<", r"\u003c")
    return f'<script type="application/json" id="{name}">{payload}</script>'


def page(cfg: dict, frames: list, *, source: str = "offline", folder: Path | None = None) -> str:
    if source not in ("offline", "replay", "monitor", "ros"):
        raise ValueError("未知的工作台数据来源")
    if folder is None:
        # 启动只读网站时不依赖 build 产物，也不覆盖用户已导出的模型。
        with TemporaryDirectory() as tmp:
            write_obj(Path(tmp), cfg)
            mesh = scene_data(Path(tmp), cfg)
    else:
        mesh = scene_data(folder, cfg)
    inline = source == "offline"
    parts = {
        "SOURCE": source,
        "COURT": _text(ASSETS / "playground.html"),
        "SCENE": _text(ASSETS / "viewer.html"),
        "TELEMETRY": _text(WEB / "telemetry.html"),
        "DATA": "\n".join((_data("model", cfg), _data("columns", SHOT_COLUMNS),
                            _data("mesh", mesh), _data("frames", frames))),
        "STYLE": f"<style>{styles()}</style>" if inline else '<link rel="stylesheet" href="/style.css">',
        "SCRIPT": f"<script>{scripts()}</script>" if inline else '<script src="/app.js"></script>',
    }
    # 一次替换模板，避免把用户备注或录制内容里的标记再当模板解析。
    return re.sub(r"\{\{([A-Z]+)\}\}", lambda m: parts[m[1]], _text(WEB / "workbench.html"))
