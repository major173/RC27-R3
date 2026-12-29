"""R3 v1 UDP 接口。直接运行只监听遥测，依赖 Python 3.10+ 标准库。"""
from __future__ import annotations

from dataclasses import dataclass, field
from enum import IntEnum, IntFlag
import math
import secrets
import select
import socket
import struct
import time

BOARD = ("192.168.10.20", 9001)
PC = ("192.168.10.10", 9002)
VERSION = 1
COMMAND_HEAD = 0xA357
TELEMETRY_HEAD = 0x53AC
DOWN = struct.Struct("<HBBIIIIHBBHH6f")
UP = struct.Struct("<HBB5I2H8B4H2I12f")
MAX_RPM = 2800
MAX_RANGE_M = 30
TELEMETRY_TIMEOUT_S = 0.1
SEQUENCE_TIMEOUT_S = 0.15
WHEELS_AND_IMU = 0x87  # online 位 0、1、2、7


# v1 数值与下位机显式对齐，新增枚举不能改变已有编号。
class Action(IntEnum):
    NONE = 0
    HOME = 1
    EXTEND = 2
    DRIBBLE = 3
    DOUBLE_DRIBBLE = 4
    LOAD = 5
    SHOOT = 6
    PASS = 7


class Flags(IntFlag):
    RUN = 1
    TARGET = 2
    BALL = 4


class Power(IntFlag):
    DRIVE = 1
    REACH = 2
    AIR = 4
    LAUNCH = 8
    ALL = DRIVE | REACH | AIR | LAUNCH


class Status(IntFlag):
    RC_ONLINE = 1
    AUTO_SWITCH = 2
    PAUSED = 4
    PERMIT = 8
    TAKEOVER = 16
    HOST_ONLINE = 32
    AIR_READY = 64
    FIXED_RIG = 128
    AIR_CHECKOUT = 256


class Ready(IntFlag):
    PAIR = 1
    HOME = 2
    CLEAR = 4
    STILL = 8
    AIM = 16
    BALL = 32
    SPEED = 64
    LOCAL = 128
    ALL = PAIR | HOME | CLEAR | STILL | AIM | BALL | SPEED | LOCAL


class Result(IntEnum):
    NONE = 0
    RUNNING = 1
    DONE = 2
    REJECTED = 3
    ABORTED = 4


class Mode(IntEnum):
    SAFE = 0
    MANUAL = 1
    AUTO = 2
    FAULT = 3


class Phase(IntEnum):
    IDLE = 0
    RETRACT = 1
    EXTEND = 2
    SETTLE = 3
    PUSH = 4
    CATCH = 5
    GAP = 6
    RELEASE = 7
    CLEAR = 8
    OUTWARD = 9
    BRAKE = 10  # C++ Phase::ReverseWait
    RETURN = 11
    STOPPING = 12
    AIR_CHECK = 13


class Fault(IntEnum):
    NONE = 0
    DISARMED = 1
    LINK_LOST = 2
    RC_LOST = 3
    MOTOR_OFFLINE = 4
    LIMITS = 5
    TIMEOUT = 6
    TRAVEL = 7
    AIR = 8
    AIM = 9
    NOT_READY = 10
    DESYNC = 11
    CAN_TX = 12
    DISABLED = 13
    BUSY = 14
    DIRECTION = 15
    CONTROL_LATE = 16


@dataclass(frozen=True)
class Command:
    """重发动作时保留 action_id，每个心跳使用新的 seq。"""

    flags: Flags = Flags(0)
    action: Action = Action.NONE
    action_id: int = 0
    observation_id: int = 0
    age_ms: int = 0
    hoop_mm: int = 0
    vx: float = 0
    vy: float = 0
    wz: float = 0
    range_m: float = 0
    yaw_error_rad: float = 0
    launch_rpm: float = 0

    def pack(self, session: int, seq: int) -> bytes:
        velocity = self.vx, self.vy, self.wz
        target = self.range_m, self.yaw_error_rad, self.launch_rpm
        known = int(Flags.RUN | Flags.TARGET | Flags.BALL)
        if not session or int(self.flags) & ~known or not all(map(math.isfinite, velocity + target)):
            raise ValueError("Invalid command fields")
        if (self.action == Action.NONE) != (self.action_id == 0):
            raise ValueError("An action needs a non-zero id")
        if not self.flags & Flags.RUN and (self.flags or self.action_id or any(velocity)):
            raise ValueError("Stopped packet cannot carry motion")
        if self.flags & Flags.TARGET and (not self.observation_id or self.range_m <= 0):
            raise ValueError("Missing observation id or range")
        if (abs(self.vx) > 5 or abs(self.vy) > 5 or abs(self.wz) > 10 or
                not 0 <= self.range_m <= MAX_RANGE_M or abs(self.yaw_error_rad) > 3.142 or
                not 0 <= self.launch_rpm <= MAX_RPM):
            raise ValueError("Value outside wire limits")
        return DOWN.pack(
            COMMAND_HEAD, VERSION, self.flags, session, seq, self.action_id, self.observation_id,
            self.age_ms, Action(self.action), 0, self.hoop_mm, 0, *velocity, *target,
        )


@dataclass(frozen=True)
class Telemetry:
    power: int
    session: int
    tx_seq: int
    rx_seq: int
    uptime_ms: int
    action_id: int
    flags: int
    ready: int
    mode: Mode
    phase: Phase
    result: Result
    fault: Fault
    online: int
    limits: int
    bounces: int
    air_state: int
    air_requested: int
    air_actual: int
    air_faults: int
    air_timeout_ms: int
    gate_out_count: int
    gate_home_count: int
    wheels: tuple[float, ...]
    launch: tuple[float, ...]
    target_rpm: float
    travel_m: float
    reach_rad: float
    yaw: float
    gyro: float
    gate_rpm: tuple[float, ...]
    received: float = field(default_factory=time.monotonic)

    @classmethod
    def unpack(cls, data: bytes) -> Telemetry:
        if len(data) != UP.size:
            raise ValueError("Telemetry size")
        # 与 DownToUpPacket 的声明顺序一致，最后 12 个 float 是机械反馈和目标。
        (head, version, power, session, tx_seq, rx_seq, uptime_ms, action_id, flags, ready,
         mode, phase, result, fault, online, limits, bounces, air_state,
         requested, actual, faults, timeout_ms, out_count, home_count, *values) = UP.unpack(data)
        if (head, version) != (TELEMETRY_HEAD, VERSION) or not all(map(math.isfinite, values)):
            raise ValueError("Telemetry header or data")

        front, left, right, a, b, target, travel, reach, yaw, gyro, gate_a, gate_b = values
        return cls(
            power, session, tx_seq, rx_seq, uptime_ms, action_id, flags, ready,
            Mode(mode), Phase(phase), Result(result), Fault(fault), online, limits, bounces,
            air_state, requested, actual, faults, timeout_ms, out_count, home_count,
            (front, left, right), (a, b), target, travel, reach, yaw, gyro, (gate_a, gate_b),
        )

    def fresh(self, now: float) -> bool:
        """任务控制只使用同一单调时钟下收到且尚未过期的遥测。"""
        return 0 <= now - self.received < TELEMETRY_TIMEOUT_S

    def summary(self) -> str:
        return (f"{self.uptime_ms:9}ms  power={self.power:01x} online={self.online:02x} "
                f"in={self.limits:02x} ready={self.ready:02x} {self.mode.name} {self.phase.name} "
                f"#{self.action_id}:{self.result.name} {self.fault.name} "
                f"air={self.air_requested:03x}/{self.air_actual:03x} "
                f"stroke={self.travel_m:.4f}m rpm={self.target_rpm:.0f}/{self.launch[0]:.0f}/{self.launch[1]:.0f}")


class Link:
    """只有 send() 会发包，不会自动重试动作。"""

    def __init__(self, local=PC, board=BOARD):
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.socket.bind(local)
        self.board = board
        self.session = secrets.randbits(32) or 1
        self.seq = 0
        self._last: Telemetry | None = None

    def close(self):
        self.socket.close()

    def send(self, command: Command):
        self.seq = (self.seq + 1) & 0xFFFFFFFF
        self.socket.sendto(command.pack(self.session, self.seq), self.board)

    def _read_packet(self) -> Telemetry | None:
        data, peer = self.socket.recvfrom(2048)
        if peer != self.board:
            return None
        try:
            packet = Telemetry.unpack(data)
        except ValueError:
            return None

        # 允许 32 位序号回绕。失联后从新收到的序号重新同步。
        if self._last and packet.received - self._last.received < SEQUENCE_TIMEOUT_S:
            delta = (packet.tx_seq - self._last.tx_seq) & 0xFFFFFFFF
            if not 0 < delta < 0x80000000:
                return None
        self._last = packet
        return packet

    def receive(self, timeout: float = 0.05) -> Telemetry | None:
        """等到首个有效包后排空积压，避免低频规划器逐渐落后于 200 Hz 遥测。"""
        deadline = time.monotonic() + timeout
        newest = None
        for _ in range(128):
            remaining = 0.0 if newest else max(0.0, deadline - time.monotonic())
            if not select.select([self.socket], [], [], remaining)[0]:
                return newest
            packet = self._read_packet()
            if packet is not None:
                newest = packet
        # 收包量异常时不使用可能仍落后于控制器的报文。
        return None


if __name__ == "__main__":
    link = Link()
    last = 0.0
    print("R3 passive monitor on 192.168.10.10:9002. Ctrl+C to exit.")
    try:
        while True:
            report = link.receive(1.0)
            if report is None:
                print("No valid telemetry in the last second")
            elif report.received - last >= 0.1:
                print(report.summary())
                last = report.received
    except KeyboardInterrupt:
        pass
    finally:
        link.close()
