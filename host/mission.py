"""上位机参考流程。调用方提供相机/定位结果与操作员确认，本模块不直接操作网卡。"""
from __future__ import annotations

from bisect import bisect_left
from dataclasses import dataclass, replace
from enum import Enum, auto
import math

from r3_link import (
    MAX_RANGE_M, MAX_RPM, Action, Command, Flags, Mode, Phase, Power, Ready, Result, Telemetry,
)

# 每个心跳可以复用同一条不可变命令，打包时另加 session 和 tx_seq。
RUN = Command(Flags.RUN)
STOP = Command()
MAX_FRAME_AGE_S = 0.075
MAX_SHOT_AGE_MS = 80
ACTION_TIMEOUT_S = 10
YAW_DEADBAND_RAD = 0.012
YAW_GAIN = 1.5
MAX_TURN_RAD_S = 0.4


@dataclass(frozen=True)
class Observation:
    frame: int           # 只在拿到新的有效观测时增加
    captured: float      # 拍摄时刻，采用 time.monotonic() 所在时钟
    range_m: float       # 发射参考点到篮圈中心的水平距离
    yaw_error_rad: float  # 目标偏左为正，已扣除相机与发射轴的安装偏角

    def fresh(self, now: float) -> bool:
        return 0 < self.frame <= 0xFFFFFFFF and 0 <= now - self.captured <= MAX_FRAME_AGE_S


@dataclass(frozen=True)
class ShotTable:
    hoop_mm: int
    points: tuple[tuple[float, float], ...]  # (实测距离 m，命中的机械 rpm)

    def __post_init__(self):
        if self.hoop_mm <= 0 or len(self.points) < 2:
            raise ValueError("填写篮高和至少两个经过验证的标定点")
        last = 0.0
        for distance, rpm in self.points:
            if not last < distance <= MAX_RANGE_M or not 0 < rpm <= MAX_RPM:
                raise ValueError("距离必须严格递增，转速须在协议范围内")
            last = distance

    def lookup(self, distance: float) -> float | None:
        if not self.points[0][0] <= distance <= self.points[-1][0]:
            return None  # 禁止外推
        i = max(1, bisect_left(self.points, (distance,)))
        x0, y0 = self.points[i - 1]
        x1, y1 = self.points[i]
        return y0 + (y1 - y0) * (distance - x0) / (x1 - x0)


class Stage(Enum):
    SYNC = auto()
    WAIT = auto()
    DRIBBLE = auto()
    LOAD = auto()
    AIM = auto()
    SHOOT = auto()
    DONE = auto()
    STOPPED = auto()


class Mission:
    """单次两运一投。每个会话创建一个实例，由应用以 50～100 Hz 调用 step。"""

    def __init__(self, session: int, table: ShotTable):
        self.session = session
        self.table = table
        self.stage = Stage.SYNC
        self.reason = ""
        self._command = STOP
        self._since = 0.0
        self._fire = False
        self._start = False

    def stop(self, reason: str) -> Command:
        self.reason = reason
        self.stage = Stage.STOPPED
        return STOP

    def step(self, now: float, t: Telemetry | None, obs: Observation | None = None, *,
             start=False, ball=False, fire=False, cancel=False) -> Command:
        """start 和 fire 各要求一次新按压。丢失反馈后必须用新会话重新开始。"""
        start_edge = start and not self._start
        fire_edge = fire and not self._fire
        self._start, self._fire = start, fire
        if cancel:
            return self.stop("operator cancel")
        if self.stage in (Stage.DONE, Stage.STOPPED):
            return STOP

        if not t or t.session != self.session or not t.fresh(now):
            if self.stage == Stage.SYNC:
                return STOP
            return self.stop("telemetry expired or session changed")

        # 启动前可以等待遥控授权。任务开始后，一旦失去授权必须停止。
        authorized = t.mode == Mode.AUTO and t.power == Power.ALL
        if self.stage in (Stage.SYNC, Stage.WAIT):
            self.stage = Stage.WAIT
            if start_edge and authorized and t.phase == Phase.IDLE:
                return self._issue(Stage.DRIBBLE, Action.DOUBLE_DRIBBLE, 1, now)
            return RUN
        if not authorized:
            return self.stop("control transferred or outputs disabled")

        if self.stage == Stage.AIM:
            command = self._aim(obs, now, ball)
            aligned = bool(command.flags & Flags.TARGET) and command.wz == 0
            ready = t.phase == Phase.IDLE and t.ready == Ready.ALL
            if fire_edge and ball and aligned and ready:
                return self._issue(Stage.SHOOT, Action.SHOOT, 3, now, command)
            return command
        return self._await_result(t, now, ball)

    def _issue(self, stage: Stage, action: Action, number: int, now: float,
               base: Command = RUN) -> Command:
        self.stage = stage
        self._since = now
        self._command = replace(base, action=action, action_id=number)
        return self._command

    def _await_result(self, t: Telemetry, now: float, ball: bool) -> Command:
        """仅消费当前动作的回执。上一动作的 DONE 不能推动本动作完成。"""
        elapsed = now - self._since
        if elapsed >= ACTION_TIMEOUT_S:
            return self.stop("action timeout")

        acknowledged = t.action_id == self._command.action_id
        if acknowledged and t.result in (Result.REJECTED, Result.ABORTED):
            return self.stop(t.fault.name)
        if acknowledged and t.result == Result.DONE:
            return self._advance(t, now)

        if self.stage != Stage.SHOOT:
            return self._command
        if acknowledged and t.result == Result.RUNNING:
            return RUN

        # 发射重试必须沿用原观测时间和动作号。收到 RUNNING 后只发心跳。
        age_ms = self._command.age_ms + math.ceil(elapsed * 1000)
        if age_ms > MAX_SHOT_AGE_MS or not ball:
            return self.stop("shot was not accepted within the observation window")
        return replace(self._command, age_ms=age_ms)

    def _advance(self, t: Telemetry, now: float) -> Command:
        if self.stage == Stage.DRIBBLE:
            if t.bounces != 2:
                return self.stop("unexpected dribble count")
            return self._issue(Stage.LOAD, Action.LOAD, 2, now)
        if self.stage == Stage.LOAD:
            self.stage = Stage.AIM
            return RUN
        self.stage = Stage.DONE
        return STOP

    def _aim(self, obs: Observation | None, now: float, ball: bool) -> Command:
        if not obs or not obs.fresh(now):
            return RUN
        rpm = self.table.lookup(obs.range_m)
        if rpm is None or not abs(obs.yaw_error_rad) <= math.pi:
            return RUN

        wz = 0.0
        if abs(obs.yaw_error_rad) > YAW_DEADBAND_RAD:
            wz = max(-MAX_TURN_RAD_S, min(MAX_TURN_RAD_S, YAW_GAIN * obs.yaw_error_rad))
        flags = Flags.RUN | Flags.TARGET
        if ball:
            flags |= Flags.BALL
        return Command(
            flags, observation_id=obs.frame, age_ms=math.ceil((now - obs.captured) * 1000),
            hoop_mm=self.table.hoop_mm, range_m=obs.range_m, yaw_error_rad=obs.yaw_error_rad,
            launch_rpm=rpm, wz=wz,
        )
