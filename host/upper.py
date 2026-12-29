#!/usr/bin/env python3
"""R3 上位机。默认只回放 PC 测试，monitor 只收遥测，ros --live 才能下发动作。"""
from __future__ import annotations

import argparse
from contextlib import ExitStack
import json
from pathlib import Path
import sys
import threading

from mission import Mission
from r3_link import Link
from rc_mission.control import Controller, read_table
from rc_mission.odometry import Odometry
from rc_mission.web_server import State, serve

REPLAY = Path(__file__).resolve().parents[1] / "build/tests/mission.json"


def arguments(argv):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", nargs="?", choices=("replay", "monitor", "ros"), default="replay")
    parser.add_argument("--port", type=int, default=8765, help="只读页面的本机端口")
    parser.add_argument("--no-web", action="store_true", help="ROS 模式下不启动网页")
    parser.add_argument("--live", action="store_true", help="允许 ROS 操作员输入控制整车")
    parser.add_argument("--table", type=Path, help="当前篮高的实测投篮表 JSON")
    parser.add_argument("--navigate", action="store_true", help="开始双拍前先接收导航速度，等待到位确认")
    parser.add_argument("--geometry", type=float, nargs=2, metavar=("RADIUS_M", "ARM_M"),
                        help="实测轮半径和车中心到轮心距离，填写后发布里程计")
    split = argv.index("--ros-args") if "--ros-args" in argv else len(argv)
    args = parser.parse_args(argv[:split])
    args.ros_args = argv[split:]
    if not 1 <= args.port <= 65535:
        parser.error("本机端口应为 1 到 65535")
    if args.mode != "ros" and (args.live or args.geometry or args.no_web or args.ros_args):
        parser.error("回放和监视模式只接受 --port")
    if args.live != bool(args.table) or (args.navigate and not args.live):
        parser.error("控制整车需要 ros --live --table 实测表路径，导航另加 --navigate")
    return args


def run(args):
    replay = None
    if args.mode == "replay":
        if not REPLAY.is_file():
            raise ValueError("还没有回放文件。请在仓库根目录运行 python tests/check.py")
        replay = json.loads(REPLAY.read_text(encoding="utf-8"))
        if not replay:
            raise ValueError("没有可回放的帧，请重跑离线测试")
    if args.mode == "ros":
        from rc_mission.ros_bridge import spin
        import rclpy  # noqa: F401 绑定网卡前检查 ROS 环境
    table = read_table(args.table) if args.table else None
    odom = Odometry(*args.geometry) if args.geometry else None
    state = State(args.mode, replay)
    with ExitStack() as stack:
        if not args.no_web:
            server = stack.enter_context(serve(state, args.port))
            stack.callback(server.shutdown)
            print(f"整车遥测  http://127.0.0.1:{args.port}/  按 Ctrl+C 退出", flush=True)
        if replay:
            threading.Event().wait()
            return
        link = Link()
        stack.callback(link.close)
        if args.mode == "monitor":
            while True:
                t = link.receive()
                if t:
                    state.update(t)
        control = None
        if table:
            control = Controller(Mission(link.session, table, navigate=args.navigate))
            print(f"整车控制会话 {link.session}，等待遥控授权和操作员输入", flush=True)
        else:
            print("ROS 只收遥测，未订阅控制指令", flush=True)
        spin(link, state, control, odom, args.ros_args)


if __name__ == "__main__":
    try:
        run(arguments(sys.argv[1:]))
    except KeyboardInterrupt:
        pass
    except ImportError as exc:
        sys.exit(f"请先加载 ROS 2 环境并检查消息包。{exc}")
    except (OSError, ValueError) as exc:
        sys.exit(str(exc))
