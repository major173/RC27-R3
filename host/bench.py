"""固定发射台单次标定。默认仅检查参数，不建立 UDP 连接。Windows 实机点检需 --live。"""
from __future__ import annotations

import argparse
from dataclasses import replace
import time

from r3_link import (
    MAX_RANGE_M, MAX_RPM, TELEMETRY_TIMEOUT_S, Action, Command, Flags, Link, Mode, Phase,
    Power, Ready, Result, Status, Telemetry,
)

# 空格确认才会在下行帧置有球位。此前必须恰好满足其余七项条件。
BENCH_READY = Ready.ALL & ~Ready.BALL
SHOT_ID = 1


class BenchShot:
    """只接收固定台架固件，不允许在装车模式下跳过视觉。每个实例只投一次。"""

    def __init__(self, session: int, distance: float, hoop_mm: int, rpm: float):
        if not (0 < distance <= MAX_RANGE_M and 0 < hoop_mm <= 65535 and 0 < rpm <= MAX_RPM):
            raise ValueError("距离、篮高和机械转速必须有效")
        self.session = session
        self.preview = Command(Flags.RUN, range_m=distance, hoop_mm=hoop_mm, launch_rpm=rpm)
        self.synced = False
        self.requested = False
        self.finished = False
        self.reason = ""

    def _stop(self, reason):
        self.finished = True
        self.reason = reason
        return Command()

    def step(self, t: Telemetry, now: float, confirm: bool = False) -> Command:
        if self.finished:
            return Command()
        if not t.fresh(now):
            return self._stop("遥测过期")
        if t.power != Power.LAUNCH or not t.flags & Status.FIXED_RIG:
            return self._stop("仅允许 fixed_rig 且只使能发射组的固件")
        if not self.synced:
            if t.session != self.session:
                return Command()
            self.synced = True
        if t.session != self.session or t.mode == Mode.FAULT:
            return self._stop("会话变化或故障 " + t.fault.name)
        if self.requested:
            finished = t.result in (Result.DONE, Result.REJECTED, Result.ABORTED)
            if t.action_id == SHOT_ID and finished:
                return self._stop(f"{t.result.name} {t.fault.name} G1 rpm={t.gate_rpm}")
            if t.mode != Mode.AUTO:
                return self._stop("已撤销本地许可")
        else:
            ready = t.mode == Mode.AUTO and t.phase == Phase.IDLE and t.ready == BENCH_READY
            if not confirm or not ready:
                return self.preview
            self.requested = True

        return replace(self.preview, flags=Flags.RUN | Flags.BALL,
                       action=Action.SHOOT, action_id=SHOT_ID)


def run(args):
    bench = BenchShot(1, args.distance, args.hoop_mm, args.rpm)
    if not args.live:
        print("离线预览，不发包。", bench.preview)
        return
    import msvcrt  # Windows 非阻塞键盘输入，避免等按键时心跳中断

    link = Link()
    bench.session = link.session
    print("确认固定台架、待发球和净空。先松开 SD，SE 自动，SA 释放，再按住 SD。")
    print(f"ready={BENCH_READY:02x} 后按空格确认单发，Q 取消。松开 SD 可撤销许可。")
    last = 0.0
    try:
        while not bench.finished:
            t = link.receive(TELEMETRY_TIMEOUT_S)
            if t is None:
                print("遥测超时，退出")
                break
            key = msvcrt.getwch() if msvcrt.kbhit() else ""
            if key.lower() == "q":
                break
            now = time.monotonic()
            command = bench.step(t, now, confirm=key == " ")
            if bench.finished:
                print(bench.reason)
                break
            link.send(command)
            if now - last > 0.2:
                print(t.summary())
                last = now
    finally:
        try:
            if bench.synced:
                link.send(Command())
        finally:
            link.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--distance", type=float, required=True, help="投篮水平距离，米")
    parser.add_argument("--hoop-mm", type=int, required=True, help="篮圈高度，毫米")
    parser.add_argument("--rpm", type=float, required=True, help="已核准的机械转速")
    parser.add_argument("--live", action="store_true", help="接入独立固定台架，仍需遥控许可和按键确认")
    run(parser.parse_args())
