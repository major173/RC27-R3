"""把异步的导航、视觉、操作员输入交给同一个 100 Hz 任务。"""
from __future__ import annotations

from dataclasses import dataclass
import json
import math
from pathlib import Path

from mission import MAX_FRAME_AGE_S, NAV_TIMEOUT_S, STOP, Mission, Observation, ShotTable, Stage, Velocity
from r3_link import MAX_RANGE_M, TELEMETRY_TIMEOUT_S, Command, Mode, Status, Telemetry

PERIOD_S = 0.01
OPERATOR_TIMEOUT_S = 0.1


def number(value) -> bool:
    return type(value) is int or (type(value) is float and math.isfinite(value))


def read_table(path: Path) -> ShotTable:
    """只接受专门核准过的表。试投日志还含没进的球，不能自动拿来插值。"""
    data = json.loads(path.read_text(encoding="utf-8-sig"))
    if (not isinstance(data, dict) or data.keys() != {"hoop_mm", "points"} or
            not isinstance(data["points"], list)):
        raise ValueError("投篮表需要 hoop_mm 和 points")
    points = []
    for pair in data["points"]:
        if not isinstance(pair, list) or len(pair) != 2 or not all(map(number, pair)):
            raise ValueError("每个标定点应为 [水平距离米, 机械转速]")
        points.append(tuple(pair))
    return ShotTable(data["hoop_mm"], tuple(points))


def newer(value: int, old: int) -> bool:
    return 0 < ((value - old) & 0xFFFFFFFF) < 0x80000000


@dataclass(frozen=True)
class Operator:
    captured: float
    start: bool
    arrived: bool
    ball: bool
    fire: bool
    cancel: bool


class Controller:
    """由同一个线程接收输入、推进任务。任何回调都不能直接把动作发给车。"""

    def __init__(self, mission: Mission):
        self.mission = mission
        self.operator: Operator | None = None
        self.target: Observation | None = None
        self.velocity: Velocity | None = None
        self.report: Telemetry | None = None
        self._tick: float | None = None
        self._ack_at = 0.0
        self._armed = False
        self._released = False

    def _stop(self, reason: str) -> Command:
        if self.mission.stage not in (Stage.DONE, Stage.STOPPED):
            self.mission.stop(reason)
        return STOP

    def set_operator(self, op: Operator):
        if op.cancel:
            self._stop("操作员取消")
            return
        if self.operator:
            gap = op.captured - self.operator.captured
            if gap <= 0:
                return
            if gap >= OPERATOR_TIMEOUT_S:
                self._released = False
                if self._started():
                    self._stop("操作员心跳中断")
        self.operator = op

    def set_target(self, obs: Observation):
        if self.target:
            # 同一张图改了时间戳也不能当新图，跨回绕时跳过 0。
            if not newer(obs.frame, self.target.frame) or obs.captured <= self.target.captured:
                return
        self.target = obs

    def set_velocity(self, velocity: Velocity):
        if self.mission.stage != Stage.NAVIGATE:
            return
        if self.velocity:
            gap = velocity.captured - self.velocity.captured
            if gap <= 0:
                return
            if gap >= NAV_TIMEOUT_S:
                self._stop("导航速度中断")
        self.velocity = velocity

    def _started(self) -> bool:
        return self.mission.stage not in (Stage.SYNC, Stage.WAIT, Stage.STOPPED, Stage.DONE)

    def _accept(self, t: Telemetry):
        prev = self.report
        if prev and self.mission.stage != Stage.SYNC:
            if t.session != self.mission.session:
                self._stop("主板会话已切换")
            if not prev.fresh(t.received):
                self._stop("主板反馈中断")
            if t.received - self._ack_at >= TELEMETRY_TIMEOUT_S:
                self._stop("主板未确认新的指令")
            if t.uptime_ms == prev.uptime_ms:
                return  # 网络任务仍可能给同一份控制快照分配新的发包序号。
            if not newer(t.uptime_ms, prev.uptime_ms):
                self._stop("主板时间回退")
            if newer(t.rx_seq, prev.rx_seq):
                self._ack_at = t.received
            elif t.rx_seq != prev.rx_seq:
                self._stop("主板回执序号回退")
        else:
            self._ack_at = t.received
        self.report = t

    def step(self, now: float, report: Telemetry | None) -> Command:
        """report 只传本次新收的回包。没有新包时沿用原采样时刻。"""
        m = self.mission
        if self._tick is not None and not 0 <= now - self._tick < TELEMETRY_TIMEOUT_S:
            return self._stop("上位机控制周期中断")
        self._tick = now
        if report is not None:
            self._accept(report)
        if m.stage in (Stage.DONE, Stage.STOPPED):
            return STOP
        t = self.report
        if m.stage != Stage.SYNC and now - self._ack_at >= TELEMETRY_TIMEOUT_S:
            return self._stop("主板未确认新的指令")
        if t and t.session == m.session:
            if t.flags & (Status.FIXED_RIG | Status.AIR_CHECKOUT):
                return self._stop("当前固件为台架或气路点检模式")
            if t.mode == Mode.FAULT or (self._armed and t.mode != Mode.AUTO):
                return self._stop("失去自动授权或主板故障 " + t.fault.name)
            self._armed = t.mode == Mode.AUTO

        op = self.operator
        if not op or not 0 <= now - op.captured < OPERATOR_TIMEOUT_S:
            self._released = False
            if self._started():
                return self._stop("操作员心跳超时")
            return m.step(now, t)
        # 自动授权后先看到按键释放，防止订阅时按住的按钮触发动作。
        if self._armed and not (op.start or op.arrived or op.fire):
            self._released = True
        return m.step(now, t, self.target, velocity=self.velocity, ball=op.ball,
                      start=self._released and op.start, arrived=self._released and op.arrived,
                      fire=self._released and op.fire)


def parse_input(topic: str, payload: str, session: int, wall_ns: int, now: float):
    """ROS 系统时间只在入口处转换一次。队列中耽搁的时间和图像处理耗时都算进年龄。"""
    data = json.loads(payload)
    if not isinstance(data, dict) or type(data.get("session")) is not int or data["session"] != session:
        raise ValueError("消息缺少当前会话号")
    stamp = data.get("stamp_ns")
    if type(stamp) is not int or stamp <= 0 or stamp > wall_ns:
        raise ValueError("stamp_ns 应为采样时的 Unix 纳秒时间戳")
    age = (wall_ns - stamp) / 1e9
    captured = now - age
    keys = data.keys() - {"session", "stamp_ns"}
    if topic == "operator":
        if (keys != {"start", "arrived", "ball", "fire", "cancel"} or
                any(type(data[k]) is not bool for k in keys) or age >= OPERATOR_TIMEOUT_S):
            raise ValueError("操作员输入过期或按键类型错误")
        return Operator(captured, **{k: data[k] for k in keys})
    if topic == "target" and keys == {"frame", "range_m", "yaw_error_rad"}:
        frame, distance, yaw = data["frame"], data["range_m"], data["yaw_error_rad"]
        if (age <= MAX_FRAME_AGE_S and type(frame) is int and 0 < frame <= 0xFFFFFFFF and
                number(distance) and 0 < distance <= MAX_RANGE_M and number(yaw) and abs(yaw) <= math.pi):
            return Observation(frame, captured, distance, yaw)
    raise ValueError("篮筐观测过期或字段错误")
